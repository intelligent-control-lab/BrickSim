export module bricksim.physx.breakage_monitor;

import std;
import bricksim.core.parts;
import bricksim.core.topology_types;
import bricksim.core.topology_capabilities;
import bricksim.core.component_index;
import bricksim.physx.breakage;
import bricksim.physx.breakage_selector;
import bricksim.physx.breakage_solver;
import bricksim.physx.physics_graph_storage;
import bricksim.physx.scene_binding;
import bricksim.physx.weld_constraint;
import bricksim.utils.conversions;
import bricksim.utils.metric_system;
import bricksim.utils.logging;
import bricksim.vendor;

namespace bricksim {

// Captures one part's rigid state in PhysX/stage units across a simulation
// step. Values are converted to SI only when constructing breakage inputs.
struct PartRigidInfo {
	// Retain the mass frame used by solver preparation before poses advance.
	physx::PxTransform pre_step_mass_pose{physx::PxIdentity};
	physx::PxVec3 com_pos{physx::PxZero};
	physx::PxQuat body_rot{physx::PxIdentity};
	physx::PxVec3 linear_velocity{physx::PxZero};
	physx::PxVec3 angular_velocity{physx::PxZero};
	physx::PxVec3 linear_impulse{physx::PxZero};
	physx::PxVec3 angular_impulse{physx::PxZero};
};

using PartRigidInfoMap = std::unordered_map<PartId, PartRigidInfo>;

// Returns the actor's linear momentum in PhysX/stage units.
physx::PxVec3 compute_linear_momentum(physx::PxRigidDynamic *rb) {
	return rb->getLinearVelocity() * rb->getMass();
}

// Returns the actor's angular momentum in world coordinates and PhysX/stage
// units.
physx::PxVec3 compute_angular_momentum(physx::PxRigidDynamic *rb) {
	physx::PxQuat q_WA = rb->getGlobalPose().q;
	physx::PxQuat q_AM = rb->getCMassLocalPose().q;
	physx::PxQuat q_WM = q_WA * q_AM;
	physx::PxVec3 omega_W = rb->getAngularVelocity();
	physx::PxVec3 omega_M = q_WM.rotateInv(omega_W);
	return q_WM.rotate(rb->getMassSpaceInertiaTensor().multiply(omega_M));
}

// A topology view whose part keys include managed PhysX rigid actors.
template <class View>
concept PhysicsTopologyView =
    TopologyViewCapability<View> &&
    std::remove_cvref_t<View>::PartKeys::template contains<
        physx::PxRigidDynamic *>;

// Tracks the physics state needed for breakage evaluation while borrowing
// graph-owned configuration and connected-component state.
export class PhysicsBreakageMonitor {
  public:
	explicit PhysicsBreakageMonitor(const MetricSystem &metrics,
	                                PhysicsComponentIndex &component_index,
	                                BreakageChecker &checker)
	    : metrics_{metrics}, component_index_{component_index},
	      checker_{checker} {}

	// Starts one step's impulse measurement by recording rigid state and
	// negative momentum in PhysX/stage units for every managed part.
	void capture_pre_step_state(const PhysicsTopologyView auto &view) {
		part_rigid_info_map_.clear();
		view.parts().for_each([&](const auto &keys) {
			PartId pid = std::get<PartId>(keys);
			physx::PxRigidDynamic *actor =
			    std::get<physx::PxRigidDynamic *>(keys);
			PartRigidInfo info;
			physx::PxTransform pose = actor->getGlobalPose();
			info.pre_step_mass_pose = pose * actor->getCMassLocalPose();
			info.body_rot = pose.q;
			info.com_pos = info.pre_step_mass_pose.p;
			info.linear_velocity = actor->getLinearVelocity();
			info.angular_velocity = actor->getAngularVelocity();
			// Pre-fill impulses with negative momentum
			info.linear_impulse = -compute_linear_momentum(actor);
			info.angular_impulse = -compute_angular_momentum(actor);
			part_rigid_info_map_.emplace(pid, info);
		});
	}

	// Rebuilds the breakage system and solver state for one committed connected
	// component. Singleton components carry no breakage state.
	void rebuild_component_data(const PhysicsTopologyView auto &view,
	                            ComponentId component_id,
	                            PhysicsComponentData &component_data,
	                            std::int64_t sim_time) {
		if (component_index_.cc_sizes().at(component_id) <= 1) {
			component_data.breakage_system = nullptr;
			component_data.breakage_state = nullptr;
			return;
		}
		component_data.breakage_system = std::make_unique<BreakageSystem>(
		    checker_.build_system(view, component_data.representative));
		BreakageInitialInput initial_input =
		    prepare_breakage_input<BreakageInitialInput>(view, component_data);
		component_data.breakage_state =
		    std::make_unique<BreakageState>(checker_.build_initial_state(
		        *component_data.breakage_system, initial_input));
		component_data.updated_at = sim_time;
	}

	// Rebuilds the breakage system of every component whose contact model
	// differs from the checker's, so that parameter changes reach existing
	// assemblies. The state is kept and the warm start dropped. Runs after the
	// component index is committed, when the topology is the one the systems
	// were built from.
	void update_contact_models(const PhysicsTopologyView auto &view) {
		BreakageContactModel model = checker_.contact_model();
		for (const auto &[cc_id, _] : component_index_.data()) {
			PhysicsComponentData &cc_data = component_index_.data_at(cc_id);
			if (!cc_data.breakage_system ||
			    cc_data.breakage_system->contact_model() == model) {
				continue;
			}
			*cc_data.breakage_system =
			    checker_.build_system(view, cc_data.representative);
			cc_data.breakage_state->clear_solver_state();
		}
	}

	void
	capture_post_step_state(const PhysicsTopologyView auto &view,
	                        const std::ranges::input_range auto &constraints) {
		view.parts().for_each([&](const auto &keys) {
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
		for (const auto &[edge, handle] : constraints) {
			const auto &[constraint, T] = handle;
			physx::PxU32 typeID = physx::PxConstraintExtIDs::eINVALID_ID;
			const WeldConstraintData *weld_data =
			    reinterpret_cast<const WeldConstraintData *>(
			        constraint->getExternalReference(typeID));
			if (!weld_data || typeID != kWeldConstraintExtID) {
				log_error("PhysicsBreakageMonitor::capture_post_step_state: "
				          "unexpected constraint external reference");
				continue;
			}
			physx::PxRigidActor *actor_a = nullptr;
			physx::PxRigidActor *actor_b = nullptr;
			constraint->getActors(actor_a, actor_b);
			if (!actor_a || !actor_b) {
				log_error("PhysicsBreakageMonitor::capture_post_step_state: "
				          "constraint has null actors");
				continue;
			}
			physx::PxRigidDynamic *rb_a = actor_a->is<physx::PxRigidDynamic>();
			physx::PxRigidDynamic *rb_b = actor_b->is<physx::PxRigidDynamic>();
			if (!rb_a || !rb_b) {
				log_error("PhysicsBreakageMonitor::capture_post_step_state: "
				          "constraint actors are not RigidDynamic");
				continue;
			}
			auto [pid_a, pid_b] = edge;
			PartRigidInfo &info_a = part_rigid_info_map_.at(pid_a);
			PartRigidInfo &info_b = part_rigid_info_map_.at(pid_b);
			physx::PxReal dt = getPxSceneElapsedTime(constraint->getScene());
			const physx::PxTransform &bA2w = info_a.pre_step_mass_pose;
			const physx::PxTransform &bB2w = info_b.pre_step_mass_pose;
			physx::PxVec3 F0_W, tau0_W_atP;
			constraint->getForce(F0_W, tau0_W_atP);
			// Raw writeback uses preparation geometry. Keep post-step body state
			// above for the breakage solver, but translate with the original mass
			// poses.
			// Like the solver, form levers from world anchor points.
			const physx::PxVec3 parent_anchor =
			    bA2w.transform(weld_data->parentLocal.p);
			const physx::PxVec3 child_anchor =
			    bB2w.transform(weld_data->childLocal.p);
			physx::PxVec3 tau0_W_atCOM0 =
			    tau0_W_atP + (child_anchor - bA2w.p).cross(F0_W);
			physx::PxVec3 F1_W = -F0_W;
			// Each actor has its own anchor; the anchors can differ during drift
			// correction. A shared world point would invent a couple on body 1.
			// tau1 = -tau0 + (rA - rB) x F = -reported + (gap - rB) x F, where
			// gap = parent anchor - child anchor. Using the small gap avoids
			// cancelling large float32 moments about body 0.
			physx::PxVec3 tau1_W_atCOM1 =
			    -tau0_W_atP +
			    (parent_anchor - child_anchor - (child_anchor - bB2w.p))
			        .cross(F0_W);
			info_a.linear_impulse -= F0_W * dt;
			info_a.angular_impulse -= tau0_W_atCOM0 * dt;
			info_b.linear_impulse -= F1_W * dt;
			info_b.angular_impulse -= tau1_W_atCOM1 * dt;
		}
	}

	template <PhysicsTopologyView View>
	    requires MutableTopologyViewCapability<View>
	std::vector<ConnSegId> compute_breakages(const View &view,
	                                         std::int64_t sim_time) {
		std::vector<ConnSegId> result;
		last_solves_.clear();
		for (const auto &[cc_id, _] : component_index_.data()) {
			PhysicsComponentData &cc_data = component_index_.data_at(cc_id);
			if (!cc_data.breakage_system || !cc_data.breakage_state) {
				continue;
			}
			auto t0 = std::chrono::steady_clock::now();
			BreakageSystem &sys = *cc_data.breakage_system;
			BreakageState &state = *cc_data.breakage_state;
			BreakageInput in =
			    prepare_breakage_input<BreakageInput>(view, cc_data);
			BreakageSolution sol = checker_.solve(sys, in, state);
			if (!checker_.parameters.Enabled) {
				continue;
			}
			BreakageSolveRecord &record =
			    last_solves_.emplace_back(BreakageSolveRecord{
			        .num_parts = sys.num_parts(),
			        .num_clutches = sys.num_clutches(),
			        .info = sol.info,
			        .load_norm = sol.load_norm,
			        .unbalanced_fraction = sol.unbalanced_fraction,
			        .elapsed = std::chrono::steady_clock::now() - t0,
			    });
			if (!sol.info.converged) {
				continue;
			}
			record.max_relaxation = sol.relaxation.maxCoeff();
			record.max_utilization = sol.utilization.maxCoeff();
			for (int i = 0; i < sol.utilization.size(); ++i) {
				ConnSegId csid = sys.clutch_ids()[i];
				auto &csw = view.connection_segment_at(csid);
				csw.set_utilization(sol.utilization(i));
			}
			int break_cooldown_timesteps =
			    std::round(checker_.parameters.BreakageCooldownTime / in.dt);
			if (sim_time < cc_data.updated_at + break_cooldown_timesteps) {
				record.cooling_down = true;
				continue;
			}
			std::vector<ConnSegId> to_break =
			    select_conns_to_break(view, *cc_data.breakage_system, sol);
			record.num_breaks = static_cast<int>(to_break.size());
			result.append_range(to_break);
		}
		return result;
	}

	// Solves of the last compute_breakages call, one per component with
	// breakage state; empty while breakage is disabled
	const std::vector<BreakageSolveRecord> &last_solves() const noexcept {
		return last_solves_;
	}

  private:
	const MetricSystem &metrics_;
	PhysicsComponentIndex &component_index_;
	BreakageChecker &checker_;
	PartRigidInfoMap part_rigid_info_map_;
	std::vector<BreakageSolveRecord> last_solves_;

	// Constructs one row-per-part breakage input in SI units. Step inputs also
	// include the accumulated impulses and PhysX scene elapsed time.
	template <class T>
	    requires std::same_as<T, BreakageInitialInput> ||
	             std::same_as<T, BreakageInput>
	T prepare_breakage_input(const PhysicsTopologyView auto &view,
	                         const PhysicsComponentData &cc_data) {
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
			    view.parts().template key_of<physx::PxRigidDynamic *>(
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
};

} // namespace bricksim
