export module bricksim.physx.physics_graph;

import std;
import bricksim.core.parts;
import bricksim.core.topology_types;
import bricksim.core.connection_bundles;
import bricksim.core.topology_storage;
import bricksim.core.topology_graph;
import bricksim.core.topology_capabilities;
import bricksim.core.connections;
import bricksim.core.component_index;
import bricksim.physx.assembly;
import bricksim.physx.interface_overlap_detection;
import bricksim.physx.constraint_scheduler;
import bricksim.physx.filtering_reset;
import bricksim.physx.shape_mapping;
import bricksim.physx.physics_graph_storage;
import bricksim.physx.weld_constraint;
import bricksim.physx.scene_binding;
import bricksim.physx.contact_callbacks;
import bricksim.physx.breakage;
import bricksim.physx.breakage_selector;
import bricksim.utils.type_list;
import bricksim.utils.transforms;
import bricksim.utils.conversions;
import bricksim.utils.metric_system;
import bricksim.utils.eigen_format;
import bricksim.utils.logging;
import bricksim.vendor;

namespace bricksim {

constexpr bool EnableBreakage = true;

using PartValidationQueue = std::unordered_set<PartId>;

struct PartRigidInfo {
	physx::PxVec3 com_pos{physx::PxZero};
	physx::PxQuat body_rot{physx::PxIdentity};
	physx::PxVec3 linear_velocity{physx::PxZero};
	physx::PxVec3 angular_velocity{physx::PxZero};
	physx::PxVec3 linear_impulse{physx::PxZero};
	physx::PxVec3 angular_impulse{physx::PxZero};
};

using PartRigidInfoMap = std::unordered_map<PartId, PartRigidInfo>;

physx::PxVec3 compute_linear_momentum(physx::PxRigidDynamic *rb) {
	return rb->getLinearVelocity() * rb->getMass();
}

physx::PxVec3 compute_angular_momentum(physx::PxRigidDynamic *rb) {
	physx::PxQuat q_WA = rb->getGlobalPose().q;
	physx::PxQuat q_AM = rb->getCMassLocalPose().q;
	physx::PxQuat q_WM = q_WA * q_AM;
	physx::PxVec3 omega_W = rb->getAngularVelocity();
	physx::PxVec3 omega_M = q_WM.rotateInv(omega_W);
	return q_WM.rotate(rb->getMassSpaceInertiaTensor().multiply(omega_M));
}

export struct PhysicsStepProfiling {
	std::int64_t sim_time{};
	double step_time{};

	void reset() {
		*this = {};
	}

	class PhysicsStepProfilingCounter {
	  private:
		PhysicsStepProfiling *p;
		std::chrono::time_point<std::chrono::high_resolution_clock> start_time;

	  public:
		PhysicsStepProfilingCounter(PhysicsStepProfiling *p)
		    : p(p), start_time(std::chrono::high_resolution_clock::now()) {}
		~PhysicsStepProfilingCounter() {
			auto end_time = std::chrono::high_resolution_clock::now();
			p->step_time +=
			    std::chrono::duration<double>(end_time - start_time).count();
		}
	};

	PhysicsStepProfilingCounter counter() {
		return PhysicsStepProfilingCounter(this);
	}
};

export template <class Ps, class Hooks> class PhysicsGraph;

export template <PartLike... Ps, class Hooks>
class PhysicsGraph<type_list<Ps...>, Hooks> {
  private:
	class TopologyHooks;

  public:
	using TopologyGraph =
	    LegoGraph<type_list<Ps...>, PhysicsPartWrapper,
	              type_list<physx::PxRigidDynamic *>,
	              type_list<std::hash<physx::PxRigidDynamic *>>,
	              type_list<std::equal_to<>>, PhysicsConnectionSegmentWrapper,
	              type_list<>, type_list<>, type_list<>,
	              PhysicsConnectionBundleWrapper, TopologyHooks>;
	using TopologyGraphView = TopologyView<TopologyGraph>;
	using ConstTopologyGraphView = TopologyView<const TopologyGraph>;
	// clang-format off
	using ConstraintSchedulingPolicy = CombinedSchedulingPolicy<TreeOnlySchedulingPolicy, RandomRegularGraphSchedulingPolicy>;
	// using ConstraintSchedulingPolicy = CombinedSchedulingPolicy<FullGraphSchedulingPolicy, RandomRegularGraphSchedulingPolicy>;
	// using ConstraintSchedulingPolicy = RandomRegularGraphSchedulingPolicy;
	// using ConstraintSchedulingPolicy = CombinedSchedulingPolicy<FullGraphSchedulingPolicy, ExponentialSkipSchedulingPolicy>;
	// using ConstraintSchedulingPolicy = FullGraphSchedulingPolicy;
	// using ConstraintSchedulingPolicy = ExponentialSkipSchedulingPolicy;
	// using ConstraintSchedulingPolicy = TreeOnlySchedulingPolicy;
	// clang-format on
	using PhysicsConstraintScheduler =
	    ConstraintScheduler<physx::PxConstraint *,
	                        std::function<physx::PxConstraint *(
	                            PartId, PartId, const Transformd &)>,
	                        std::function<void(physx::PxConstraint *)>>;
	using PhysicsShapeMapping = ShapeMapping<ConstTopologyGraphView>;

	static constexpr bool HasOnAssembledHook =
	    requires(Hooks &hooks, ConnSegId csid, const ConnSegRef &csref,
	             const ConnectionSegment &conn_seg) {
		    {
			    // Called after a new connection segment is assembled
			    hooks.on_assembled(csid, csref, conn_seg)
		    } -> std::same_as<void>;
	    };

	static constexpr bool HasOnDisassembledHook =
	    requires(Hooks &hooks, ConnSegId csid, const ConnSegRef &csref,
	             const ConnectionSegment &conn_seg) {
		    { // Called after a connection segment is disassembled
			    hooks.on_disassembled(csid, csref, conn_seg)
		    } -> std::same_as<void>;
	    };

  private:
	class TopologyHooks {
	  private:
		using G = TopologyGraph;

		// Reference to owner's fields
		PhysicsShapeMapping &shape_mapping_;
		PhysicsComponentIndex &component_index_;
		PhysicsConstraintScheduler &constraint_scheduler_;
		FilteringResetAggregator &filtering_reset_;
		PartValidationQueue &parts_to_validate_;
		bool &in_simulation_step_;

		void check_not_in_simulation_step() const {
			if (in_simulation_step_) {
				throw std::runtime_error(
				    "Topology modification not allowed during simulation step");
			}
		}

	  public:
		TopologyHooks(PhysicsGraph *owner)
		    : shape_mapping_{owner->shape_mapping_},
		      component_index_{owner->component_index_},
		      constraint_scheduler_{owner->constraint_scheduler_},
		      filtering_reset_{owner->filtering_reset_},
		      parts_to_validate_{owner->parts_to_validate_},
		      in_simulation_step_{owner->in_simulation_step_} {}

		~TopologyHooks() = default;
		TopologyHooks(const TopologyHooks &) = delete;
		TopologyHooks &operator=(const TopologyHooks &) = delete;
		TopologyHooks(TopologyHooks &&) = delete;
		TopologyHooks &operator=(TopologyHooks &&) = delete;

		void on_part_added(G::PartEntry entry) {
			check_not_in_simulation_step();
			PartId pid = entry.template key<PartId>();
			parts_to_validate_.emplace(pid);
			shape_mapping_.add_part(pid);
			component_index_.mark_dirty_topological(pid);
			constraint_scheduler_.notify_part_added(pid);
		}

		void on_part_removing(G::PartEntry entry) {
			check_not_in_simulation_step();
			PartId pid = entry.template key<PartId>();
			parts_to_validate_.erase(pid);
			shape_mapping_.remove_part(pid);
		}

		void on_part_removed(PartId pid) {
			// Do this after removed so we schedule constraints on the updated graph
			component_index_.mark_removed(pid);
			constraint_scheduler_.notify_part_removed(pid);
			filtering_reset_.mark_removed(pid);
		}

		void on_bundle_created(G::ConnBundleEntry cb_entry) {
			auto [pid_a, pid_b] = cb_entry.first;

			// One vertex is enough because both parts are in the same CC
			component_index_.mark_dirty_topological(pid_a);

			constraint_scheduler_.notify_connected(pid_a, pid_b);

			// Reset filtering for all parts in the merged connected component
			filtering_reset_.mark_for_reset(pid_a);
		}

		void on_bundle_removed(const ConnectionBundleKey &key) {
			auto [pid_a, pid_b] = key;

			// Mark both parts as dirty
			component_index_.mark_dirty_topological(pid_a);
			component_index_.mark_dirty_topological(pid_b);

			// Do this after removed so the scheduler sees the updated graph
			constraint_scheduler_.notify_disconnected(pid_a, pid_b);

			// Reset filtering for BOTH (needed for correctness in vertex-deletion case)
			filtering_reset_.mark_for_reset(pid_a);
			filtering_reset_.mark_for_reset(pid_b);
		}

		void on_connected(G::ConnSegEntry cs_entry,
		                  [[maybe_unused]] G::ConnBundleEntry cb_entry,
		                  [[maybe_unused]] const InterfaceSpec &stud_spec,
		                  [[maybe_unused]] const InterfaceSpec &hole_spec) {
			check_not_in_simulation_step();
			const auto &[stud_if_ref, hole_if_ref] =
			    cs_entry.template key<ConnSegRef>();
			const auto &[stud_pid, stud_ifid] = stud_if_ref;
			const auto &[hole_pid, hole_ifid] = hole_if_ref;
			component_index_.mark_dirty_data_by_part(stud_pid);
			component_index_.mark_dirty_data_by_part(hole_pid);
		}

		void on_disconnected([[maybe_unused]] ConnSegId csid,
		                     const ConnSegRef &csref) {
			check_not_in_simulation_step();
			const auto &[stud_if_ref, hole_if_ref] = csref;
			const auto &[stud_pid, stud_ifid] = stud_if_ref;
			const auto &[hole_pid, hole_ifid] = hole_if_ref;
			component_index_.mark_dirty_data_by_part(stud_pid);
			component_index_.mark_dirty_data_by_part(hole_pid);
		}
	};

  public:
	explicit PhysicsGraph(const MetricSystem &metrics, physx::PxPhysics *px,
	                      Hooks *hooks = nullptr,
	                      AssemblyThresholds assembly_thresholds = {},
	                      BreakageThresholds breakage_thresholds = {},
	                      bool collect_assembly_debug_info = true)
	    : metrics_{metrics}, px_{px}, hooks_{hooks},
	      collect_assembly_debug_info_{collect_assembly_debug_info},
	      topology_{}, assembly_checker_{assembly_thresholds},
	      breakage_checker_{breakage_thresholds},
	      shape_mapping_{ConstTopologyGraphView{topology_}},
	      constraint_scheduler_{
	          std::bind_front(&PhysicsGraph::create_constraint, this),
	          std::bind_front(&PhysicsGraph::release_constraint, this)},
	      topology_hooks_{this} {
		topology_.set_hooks(&topology_hooks_);
	}
	~PhysicsGraph() {
		unbind_physx_scene();

		// Release constraints
		constraint_scheduler_.clear();
	}
	PhysicsGraph(const PhysicsGraph &) = delete;
	PhysicsGraph &operator=(const PhysicsGraph &) = delete;
	PhysicsGraph(PhysicsGraph &&) = delete;
	PhysicsGraph &operator=(PhysicsGraph &&) = delete;

	TopologyGraph &topology() {
		return topology_;
	}

	const TopologyGraph &topology() const {
		return topology_;
	}

	AssemblyChecker &assembly_checker() {
		return assembly_checker_;
	}

	const AssemblyChecker &assembly_checker() const {
		return assembly_checker_;
	}

	bool collect_assembly_debug_info() const noexcept {
		return collect_assembly_debug_info_;
	}

	void set_collect_assembly_debug_info(bool enabled) {
		if (in_simulation_step_) {
			throw std::runtime_error(
			    "Assembly debug collection cannot be changed during a "
			    "simulation step");
		}
		collect_assembly_debug_info_ = enabled;
	}

	BreakageChecker &breakage_checker() {
		return breakage_checker_;
	}

	const BreakageChecker &breakage_checker() const {
		return breakage_checker_;
	}

	std::vector<AssemblyDetectionDebugInfo> get_assembly_debug_infos() const {
		return detection_buffer_.get_assembly_debug_infos();
	}

	void do_pre_step() {
		current_step_profiling_.reset();
		current_step_profiling_.sim_time = sim_time_;
		auto _ = current_step_profiling_.counter();

		for (PartId pid : parts_to_validate_) {
			validate_part_actor(pid);
		}
		parts_to_validate_.clear();
		shape_mapping_.commit();
		prepare_rigid_info_map();
		component_index_.commit(
		    ConstTopologyGraphView{topology_},
		    std::bind_front(&PhysicsGraph::build_cc_data, this),
		    std::bind_front(&PhysicsGraph::update_cc_data, this));
		constraint_scheduler_.commit(ConstTopologyGraphView{topology_},
		                             ConstraintSchedulingPolicy{});
		filtering_reset_.commit(ConstTopologyGraphView{topology_});

		// Do not check in_simulation_step_ here because sometimes do_post_step is not called,
		// e.g. when Isaaclab is resumed from pause
		in_simulation_step_ = true;
	}

	void do_post_step() {
		if (!in_simulation_step_) {
			throw std::runtime_error(
			    "do_post_step called without matching do_pre_step");
		}
		{
			auto _ = current_step_profiling_.counter();

			auto pending_assemblies = detection_buffer_.consume_assemblies();
			detection_buffer_.swap_debug_info_buffers();
			populate_rigid_info_map();
			in_simulation_step_ = false;
			auto pending_disassemblies = compute_breakages();

			if constexpr (EnableBreakage) {
				for (ConnSegId csid : pending_disassemblies) {
					const auto *cs_entry =
					    topology_.connection_segments().find(csid);
					ConnSegRef csref = cs_entry->template key<ConnSegRef>();
					ConnectionSegment conn_seg = cs_entry->value().wrapped();
					bool disconnected = topology_.disconnect(csid).has_value();
					if (disconnected) {
						if constexpr (HasOnDisassembledHook) {
							if (hooks_) {
								hooks_->on_disassembled(csid, csref, conn_seg);
							}
						}
					}
				}
			}
			for (const auto &seed : pending_assemblies) {
				for (const auto &induced : compute_assembly_closure(seed)) {
					const auto &[csref, conn_seg] = induced;
					const auto &[stud_ifref, hole_ifref] = csref;
					const auto &[stud_pid, stud_ifid] = stud_ifref;
					const auto &[hole_pid, hole_ifid] = hole_ifref;
					auto csid =
					    topology_.connect(stud_ifref, hole_ifref, conn_seg);
					if (!csid.has_value()) {
						log_error("Failed to connect {} #{} to {} #{} during "
						          "assembly",
						          stud_pid, stud_ifid, hole_pid, hole_ifid);
						continue;
					}
					if constexpr (HasOnAssembledHook) {
						if (hooks_) {
							hooks_->on_assembled(*csid, csref, conn_seg);
						}
					}
				}
			}
			last_step_profiling_ = current_step_profiling_;
			sim_time_++;
		}
	}

	bool bind_physx_scene(physx::PxScene *px_scene) {
		if (contact_callbacks_) {
			return false;
		}
		contact_callbacks_ = std::make_unique<AssemblyContactCallbacks>(
		    px_scene, component_index_, metrics_,
		    shape_mapping_.committed_view(), assembly_checker_,
		    collect_assembly_debug_info_, detection_buffer_);
		return true;
	}

	bool unbind_physx_scene() {
		if (!contact_callbacks_) {
			return false;
		}
		contact_callbacks_.reset();
		return true;
	}

	Hooks *get_hooks() noexcept {
		return hooks_;
	}

	void set_hooks(Hooks *hooks) noexcept {
		hooks_ = hooks;
	}

	std::int64_t sim_time() const noexcept {
		return sim_time_;
	}

	PhysicsStepProfiling last_step_profiling() const {
		return last_step_profiling_;
	}

  private:
	MetricSystem metrics_;
	physx::PxPhysics *px_;
	Hooks *hooks_;
	bool collect_assembly_debug_info_;

	TopologyGraph topology_;
	AssemblyChecker assembly_checker_;
	BreakageChecker breakage_checker_;
	PhysicsShapeMapping shape_mapping_;
	PhysicsComponentIndex component_index_;
	PhysicsConstraintScheduler constraint_scheduler_;
	FilteringResetAggregator filtering_reset_;
	AssemblyDetectionBuffer detection_buffer_;
	PartValidationQueue parts_to_validate_;
	PartRigidInfoMap part_rigid_info_map_;

	TopologyHooks topology_hooks_;
	std::unique_ptr<AssemblyContactCallbacks> contact_callbacks_;

	bool in_simulation_step_{false};
	std::int64_t sim_time_{};

	PhysicsStepProfiling current_step_profiling_{};
	PhysicsStepProfiling last_step_profiling_{};

	void validate_part_actor(PartId pid) {
		typename TopologyGraph::PartConstEntry entry =
		    topology_.part_entry_at(pid);
		physx::PxRigidDynamic *actor =
		    entry.template key<physx::PxRigidDynamic *>();
		auto [mass, com, inertia_tensor] = entry.visit([](const auto &pw) {
			const auto &part = pw.wrapped();
			return std::make_tuple(part.mass(), part.com(),
			                       part.inertia_tensor());
		});
		double px_mass = actor->getMass();
		if (px_mass <= 0.0 || std::abs(px_mass - mass) > 1e-6) {
			log_error("PhysicsGraph::validate_part_actor: mass mismatch "
			          "for {} (expected {:.6e}, got {:.6e})",
			          pid, mass, px_mass);
		}
		physx::PxTransform Tcm = actor->getCMassLocalPose();
		Eigen::Vector3d px_com = as<Eigen::Vector3d>(Tcm.p);
		if ((px_com - com).norm() > 1e-6) {
			log_error("PhysicsGraph::validate_part_actor: center of mass "
			          "mismatch for {} (expected {:.6e}, got {:.6e})",
			          pid, com, px_com);
		}
		physx::PxVec3 I_diag = actor->getMassSpaceInertiaTensor();
		physx::PxMat33 I_mass{physx::PxVec3{I_diag.x, 0, 0},
		                      physx::PxVec3{0, I_diag.y, 0},
		                      physx::PxVec3{0, 0, I_diag.z}};
		physx::PxMat33 R(Tcm.q);
		physx::PxMat33 I_actor = R * I_mass * R.getTranspose();
		Eigen::Matrix3d px_inertia_tensor = as<Eigen::Matrix3d>(I_actor);
		if ((px_inertia_tensor - inertia_tensor).norm() > 1e-6) {
			log_error("PhysicsGraph::validate_part_actor: inertia tensor "
			          "mismatch for {} (expected {:.6e}, got {:.6e})",
			          pid, inertia_tensor, px_inertia_tensor);
		}
	}

	physx::PxConstraint *create_constraint(PartId a_id, PartId b_id,
	                                       const Transformd &T_a_b) {
		// PxConstraint shader uses body frames (COM frames) bA2w/bB2w.
		// Our T_a_b (from Python) is defined between actor-local origins (bottom centers).
		// Convert to COM-local frames so the weld aligns the intended anchor points.
		//
		// parentLocal (A_com -> B_com) = (A_com -> A_orig) * (A_orig -> B_orig) * (B_orig -> B_com)
		// childLocal is identity so cB2w = bB2w (B_com).
		physx::PxRigidDynamic *actor_a =
		    topology_.parts().template key_of<physx::PxRigidDynamic *>(a_id);
		physx::PxRigidDynamic *actor_b =
		    topology_.parts().template key_of<physx::PxRigidDynamic *>(b_id);
		Transformd T_a_acom =
		    metrics_.to_m(as<Transformd>(actor_a->getCMassLocalPose()));
		Transformd T_b_bcom =
		    metrics_.to_m(as<Transformd>(actor_b->getCMassLocalPose()));
		Transformd T_acom_a = inverse(T_a_acom);
		Transformd parent_local = T_acom_a * T_a_b * T_b_bcom;
		physx::PxTransform parent_local_px =
		    as<physx::PxTransform>(metrics_.from_m(parent_local));
		return createWeldConstraint(
		    *px_, actor_a, actor_b,
		    WeldConstraintData{
		        .parentLocal = parent_local_px,
		        .childLocal = physx::PxTransform{physx::PxIdentity},
		    });
	}

	void release_constraint(physx::PxConstraint *constraint) {
		constraint->release();
	}

	PhysicsComponentData build_cc_data(ComponentId cc_id, PartId rep) {
		PhysicsComponentData data;
		data.representative = rep;
		initialize_cc_data(cc_id, data);
		return data;
	}

	void update_cc_data(ComponentId cc_id, PhysicsComponentData &data) {
		initialize_cc_data(cc_id, data);
	}

	void initialize_cc_data(ComponentId cc_id, PhysicsComponentData &cc_data) {
		if (component_index_.cc_sizes().at(cc_id) <= 1) {
			cc_data.breakage_system = nullptr;
			cc_data.breakage_state = nullptr;
			return;
		}
		auto topology_view = TopologyView{topology_};
		cc_data.breakage_system =
		    std::make_unique<BreakageSystem>(breakage_checker_.build_system(
		        topology_view, cc_data.representative));
		BreakageInitialInput initial_input =
		    prepare_breakage_input<BreakageInitialInput>(cc_data);
		cc_data.breakage_state = std::make_unique<BreakageState>(
		    breakage_checker_.build_initial_state(*cc_data.breakage_system,
		                                          initial_input));
		cc_data.updated_at = sim_time_;
	}

	std::vector<ConnSegId> compute_breakages() {
		std::vector<ConnSegId> result;
		TopologyView topology_view{topology_};
		for (const auto &[cc_id, _] : component_index_.data()) {
			PhysicsComponentData &cc_data = component_index_.data_at(cc_id);
			if (!cc_data.breakage_system || !cc_data.breakage_state) {
				continue;
			}
			BreakageSystem &sys = *cc_data.breakage_system;
			BreakageState &state = *cc_data.breakage_state;
			BreakageInput in = prepare_breakage_input<BreakageInput>(cc_data);
			BreakageSolution sol = breakage_checker_.solve(sys, in, state);
			if (sol.utilization.size() == 0) {
				continue;
			}
			for (int i = 0; i < sol.utilization.size(); ++i) {
				ConnSegId csid = sys.clutch_ids()[i];
				auto &csw = topology_.connection_segment_at(csid);
				csw.set_utilization(sol.utilization(i));
			}
			int break_cooldown_timesteps = std::round(
			    breakage_checker_.thresholds.BreakageCooldownTime / in.dt);
			if (sim_time_ < cc_data.updated_at + break_cooldown_timesteps) {
				continue;
			}
			std::vector<ConnSegId> to_break = select_conns_to_break(
			    topology_view, *cc_data.breakage_system, sol);
			result.append_range(to_break);
		}
		return result;
	}

	template <class T>
	    requires std::same_as<T, BreakageInitialInput> ||
	             std::same_as<T, BreakageInput>
	T prepare_breakage_input(const PhysicsComponentData &cc_data) {
		T input{};
		const BreakageSystem &sys = *cc_data.breakage_system;
		int num_parts = sys.num_parts();
		input.w.resize(num_parts, 3);
		input.v.resize(num_parts, 3);
		input.q.resize(num_parts, 4);
		input.c.resize(num_parts, 3);
		if constexpr (std::same_as<T, BreakageInput>) {
			input.J.resize(num_parts, 3);
			input.H.resize(num_parts, 3);
			physx::PxRigidDynamic *actor_rep =
			    topology_.parts().template key_of<physx::PxRigidDynamic *>(
			        cc_data.representative);
			physx::PxScene *px_scene = actor_rep->getScene();
			input.dt = getPxSceneElapsedTime(px_scene);
		}

		for (int index = 0; index < num_parts; ++index) {
			PartId pid = sys.part_ids().at(index);
			PartRigidInfo info = part_rigid_info_map_.at(pid);
			input.w.row(index) =
			    metrics_.to_rps(as<Eigen::Vector3d>(info.angular_velocity));
			input.v.row(index) =
			    metrics_.to_mps(as<Eigen::Vector3d>(info.linear_velocity));
			input.q.row(index) =
			    as<Eigen::Quaterniond>(info.body_rot).normalized().coeffs();
			input.c.row(index) =
			    metrics_.to_m(as<Eigen::Vector3d>(info.com_pos));
			if constexpr (std::same_as<T, BreakageInput>) {
				input.J.row(index) =
				    metrics_.to_Ns(as<Eigen::Vector3d>(info.linear_impulse));
				input.H.row(index) =
				    metrics_.to_Nms(as<Eigen::Vector3d>(info.angular_impulse));
			}
		}
		return input;
	}

	void prepare_rigid_info_map() {
		part_rigid_info_map_.clear();
		topology_.parts().for_each([&](const auto &keys) {
			PartId pid = std::get<PartId>(keys);
			physx::PxRigidDynamic *actor =
			    std::get<physx::PxRigidDynamic *>(keys);
			PartRigidInfo info;
			physx::PxTransform pose = actor->getGlobalPose();
			info.body_rot = pose.q;
			info.com_pos = pose.transform(actor->getCMassLocalPose().p);
			info.linear_velocity = actor->getLinearVelocity();
			info.angular_velocity = actor->getAngularVelocity();
			// Pre-fill impulses with negative momentum
			info.linear_impulse = -compute_linear_momentum(actor);
			info.angular_impulse = -compute_angular_momentum(actor);
			part_rigid_info_map_.emplace(pid, info);
		});
	}

	void populate_rigid_info_map() {
		topology_.parts().for_each([&](const auto &keys) {
			PartId pid = std::get<PartId>(keys);
			physx::PxRigidDynamic *actor =
			    std::get<physx::PxRigidDynamic *>(keys);
			PartRigidInfo &info = part_rigid_info_map_.at(pid);
			physx::PxTransform pose = actor->getGlobalPose();
			info.body_rot = pose.q;
			info.com_pos = pose.transform(actor->getCMassLocalPose().p);
			info.linear_velocity = actor->getLinearVelocity();
			info.angular_velocity = actor->getAngularVelocity();
			info.linear_impulse += compute_linear_momentum(actor);
			info.angular_impulse += compute_angular_momentum(actor);
		});
		for (const auto &[edge, handle] : constraint_scheduler_.constraints()) {
			const auto &[constraint, T] = handle;
			physx::PxU32 typeID = physx::PxConstraintExtIDs::eINVALID_ID;
			const WeldConstraintData *weld_data =
			    reinterpret_cast<const WeldConstraintData *>(
			        constraint->getExternalReference(typeID));
			if (!weld_data || typeID != kWeldConstraintExtID) {
				log_error("PhysicsGraph::populate_rigid_info_map: "
				          "unexpected constraint external reference");
				continue;
			}
			physx::PxRigidActor *actor_a = nullptr;
			physx::PxRigidActor *actor_b = nullptr;
			constraint->getActors(actor_a, actor_b);
			if (!actor_a || !actor_b) {
				log_error("PhysicsGraph::populate_rigid_info_map: "
				          "constraint has null actors");
				continue;
			}
			physx::PxRigidDynamic *rb_a = actor_a->is<physx::PxRigidDynamic>();
			physx::PxRigidDynamic *rb_b = actor_b->is<physx::PxRigidDynamic>();
			if (!rb_a || !rb_b) {
				log_error("PhysicsGraph::populate_rigid_info_map: "
				          "constraint actors are not RigidDynamic");
				continue;
			}
			auto [pid_a, pid_b] = edge;
			PartRigidInfo &info_a = part_rigid_info_map_.at(pid_a);
			PartRigidInfo &info_b = part_rigid_info_map_.at(pid_b);
			physx::PxReal dt = getPxSceneElapsedTime(constraint->getScene());
			physx::PxTransform bA2w =
			    rb_a->getGlobalPose() * rb_a->getCMassLocalPose();
			physx::PxTransform bB2w =
			    rb_b->getGlobalPose() * rb_b->getCMassLocalPose();
			physx::PxVec3 F0_W, tau0_W_atP;
			constraint->getForce(F0_W, tau0_W_atP);
			physx::PxVec3 P_W = bB2w.transform(weld_data->childLocal).p;
			physx::PxVec3 com0_W = bA2w.p;
			physx::PxVec3 r0_W = P_W - com0_W;
			physx::PxVec3 tau0_W_atCOM0 = tau0_W_atP + r0_W.cross(F0_W);
			physx::PxVec3 F1_W = -F0_W;
			physx::PxVec3 tau1_W_atP = -tau0_W_atP;
			physx::PxVec3 com1_W = bB2w.p;
			physx::PxVec3 r1_W = P_W - com1_W;
			physx::PxVec3 tau1_W_atCOM1 = tau1_W_atP + r1_W.cross(F1_W);
			info_a.linear_impulse -= F0_W * dt;
			info_a.angular_impulse -= tau0_W_atCOM0 * dt;
			info_b.linear_impulse -= F1_W * dt;
			info_b.angular_impulse -= tau1_W_atCOM1 * dt;
		}
	}

	std::vector<PendingAssembly>
	compute_assembly_closure(const PendingAssembly &seed) {
		const auto &[stud_if, hole_if] = seed.csref;
		const auto &[stud_pid, stud_iface] = stud_if;
		const auto &[hole_pid, hole_iface] = hole_if;
		auto topology_view = TopologyView{topology_};
		if (topology_view.is_connected(stud_pid, hole_pid)) {
			// Already connected, skip
			return {};
		}
		InterfaceBinMap bin_a;
		bin_a.add_component(topology_view, stud_pid);
		InterfaceBinMap bin_b;
		bin_b.add_component(topology_view, hole_pid);
		Transformd T_a_b = seed.conn_seg.compute_transform(
		    topology_view.interface_spec_at(stud_if),
		    topology_view.interface_spec_at(hole_if));
		std::vector<PendingAssembly> closure;
		bool seed_found = false;
		bin_a.for_each_induced_between(
		    bin_b, T_a_b, [&](const CandidateConnection &conn) {
			    auto csref = conn.conn_seg_ref();
			    if (csref == seed.csref && conn.conn_seg == seed.conn_seg) {
				    seed_found = true;
			    }
			    if (topology_view.connection_segments().contains(csref)) {
				    return;
			    }
			    closure.emplace_back(csref, conn.conn_seg);
		    });
		if (!seed_found) {
			log_error("PhysicsGraph::compute_assembly_closure: seed "
			          "connection not found in induced connection closure");
			return {};
		}
		return closure;
	}

	static_assert(TopologyGraph::HasOnPartAddedHook);
	static_assert(TopologyGraph::HasOnPartRemovingHook);
	static_assert(TopologyGraph::HasOnPartRemovedHook);
	static_assert(TopologyGraph::HasOnBundleCreatedHook);
	static_assert(TopologyGraph::HasOnBundleRemovedHook);
	static_assert(TopologyGraph::HasOnConnectedHook);
	static_assert(TopologyGraph::HasOnDisconnectedHook);
};

} // namespace bricksim
