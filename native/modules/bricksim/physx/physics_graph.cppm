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
import bricksim.physx.breakage_monitor;
import bricksim.physx.weld_constraint;
import bricksim.physx.contact_callbacks;
import bricksim.physx.breakage;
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
			shape_mapping_.add_part(entry);
			component_index_.mark_dirty_topological(pid);
			constraint_scheduler_.notify_part_added(pid);
		}

		void on_part_removing(G::PartEntry entry) {
			check_not_in_simulation_step();
			PartId pid = entry.template key<PartId>();
			parts_to_validate_.erase(pid);
			shape_mapping_.remove_part(entry);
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
	      breakage_monitor_{metrics_, component_index_, breakage_checker_},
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
		TopologyView topology_view{topology_};
		breakage_monitor_.capture_pre_step_state(topology_view);
		component_index_.commit(
		    topology_view,
		    [&](ComponentId component_id, PartId representative) {
			    PhysicsComponentData component_data;
			    component_data.representative = representative;
			    breakage_monitor_.rebuild_component_data(
			        topology_view, component_id, component_data, sim_time_);
			    return component_data;
		    },
		    [&](ComponentId component_id,
		        PhysicsComponentData &component_data) {
			    breakage_monitor_.rebuild_component_data(
			        topology_view, component_id, component_data, sim_time_);
		    });
		constraint_scheduler_.commit(topology_view,
		                             ConstraintSchedulingPolicy{});
		filtering_reset_.commit(topology_view);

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
			TopologyView topology_view{topology_};
			breakage_monitor_.capture_post_step_state(
			    topology_view, constraint_scheduler_.constraints());
			in_simulation_step_ = false;
			auto pending_disassemblies =
			    breakage_monitor_.compute_breakages(topology_view, sim_time_);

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
	PhysicsBreakageMonitor breakage_monitor_;
	PhysicsConstraintScheduler constraint_scheduler_;
	FilteringResetAggregator filtering_reset_;
	AssemblyDetectionBuffer detection_buffer_;
	PartValidationQueue parts_to_validate_;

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

	std::vector<PendingAssembly>
	compute_assembly_closure(const PendingAssembly &seed) {
		const auto &[stud_if, hole_if] = seed.csref;
		const auto &[stud_pid, stud_iface] = stud_if;
		const auto &[hole_pid, hole_iface] = hole_if;
		TopologyView topology_view{topology_};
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
