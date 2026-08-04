export module bricksim.physx.contact_callbacks;

import std;
import bricksim.core.parts;
import bricksim.core.topology_types;
import bricksim.core.connections;
import bricksim.core.component_index;
import bricksim.physx.assembly;
import bricksim.physx.contact_ranges;
import bricksim.physx.shape_mapping;
import bricksim.physx.physics_graph_storage;
import bricksim.physx.scene_binding;
import bricksim.utils.transforms;
import bricksim.utils.conversions;
import bricksim.utils.metric_system;
import bricksim.vendor;

namespace bricksim {

export struct PendingAssembly {
	ConnSegRef csref;
	ConnectionSegment conn_seg;
};

// Buffers assembly detections and diagnostics between contact callbacks and
// graph post-step processing.
export class AssemblyDetectionBuffer {
  private:
	std::vector<PendingAssembly> pending_assemblies_;
	std::vector<AssemblyDetectionDebugInfo> assembly_debug_infos_cur_;
	std::vector<AssemblyDetectionDebugInfo> assembly_debug_infos_prev_;

  public:
	void enqueue_assembly(auto &&...args) {
		pending_assemblies_.emplace_back(std::forward<decltype(args)>(args)...);
	}

	void enqueue_assembly_debug_info(auto &&...args) {
		assembly_debug_infos_cur_.emplace_back(
		    std::forward<decltype(args)>(args)...);
	}

	std::vector<PendingAssembly> consume_assemblies() {
		std::vector<PendingAssembly> res = std::move(pending_assemblies_);
		pending_assemblies_.clear();
		return res;
	}

	std::vector<AssemblyDetectionDebugInfo> get_assembly_debug_infos() const {
		return assembly_debug_infos_prev_;
	}

	void swap_debug_info_buffers() {
		assembly_debug_infos_prev_ = std::move(assembly_debug_infos_cur_);
		assembly_debug_infos_cur_.clear();
	}
};

export class AssemblyContactCallbacks : private PxSimulationFilterPatch,
                                        private PxSimulationEventPatch {
  public:
	explicit AssemblyContactCallbacks(
	    physx::PxScene *px_scene, const PhysicsComponentIndex &component_index,
	    const MetricSystem &metrics, const ShapeMap &shape_map,
	    const AssemblyChecker &assembly_checker,
	    const bool &collect_assembly_debug_info,
	    AssemblyDetectionBuffer &detection_buffer)
	    : PxSimulationFilterPatch{px_scene}, PxSimulationEventPatch{px_scene},
	      component_index_{component_index}, metrics_{metrics},
	      shape_map_{shape_map}, assembly_checker_{assembly_checker},
	      collect_assembly_debug_info_{collect_assembly_debug_info},
	      detection_buffer_{detection_buffer}, px_scene_{px_scene} {}
	~AssemblyContactCallbacks() override = default;
	AssemblyContactCallbacks(const AssemblyContactCallbacks &) = delete;
	AssemblyContactCallbacks &
	operator=(const AssemblyContactCallbacks &) = delete;
	AssemblyContactCallbacks(AssemblyContactCallbacks &&) = delete;
	AssemblyContactCallbacks &operator=(AssemblyContactCallbacks &&) = delete;

	// Thread safety:
	// PxSimulationFilterCallbackProxy (pairFound, ...) is called on PhysX/worker threads (multiple)
	// PxSimulationEventCallbackProxy (onContact, ...) is called on PhysX/stepper thread (single)

	virtual physx::PxFilterFlags pairFound(
	    physx::PxU64 pairID, physx::PxFilterObjectAttributes attributes0,
	    physx::PxFilterData filterData0, const physx::PxActor *ca0,
	    const physx::PxShape *cs0, physx::PxFilterObjectAttributes attributes1,
	    physx::PxFilterData filterData1, const physx::PxActor *ca1,
	    const physx::PxShape *cs1, physx::PxPairFlags &pairFlags) override {
		using namespace physx;

		PxFilterFlags result = PxSimulationFilterPatch::pairFound(
		    pairID, attributes0, filterData0, ca0, cs0, attributes1,
		    filterData1, ca1, cs1, pairFlags);

		const ComponentId *cc0 = lookup_component_id(ca0);
		const ComponentId *cc1 = lookup_component_id(ca1);

		if (cc0 == nullptr && cc1 == nullptr) {
			// Non-lego vs. non-lego contact
			return result;
		} else if (cc0 != nullptr && cc1 != nullptr) {
			// Lego vs. lego contact
			if (*cc0 == *cc1) {
				// Same connected component
				return PxFilterFlag::eKILL;
			} else {
				// Different connected components
				// Fallthrough
			}
		} else {
			// Lego vs. non-lego contact
			// Fallthrough
		}

		pairFlags |= PxPairFlag::eSOLVE_CONTACT;
		pairFlags |= PxPairFlag::eNOTIFY_TOUCH_FOUND;
		pairFlags |= PxPairFlag::eNOTIFY_TOUCH_LOST;
		pairFlags |= PxPairFlag::eNOTIFY_TOUCH_PERSISTS;
		pairFlags |= PxPairFlag::eNOTIFY_TOUCH_CCD;
		pairFlags |= PxPairFlag::eNOTIFY_CONTACT_POINTS;
		pairFlags |= PxPairFlag::eDETECT_DISCRETE_CONTACT;
		pairFlags |= PxPairFlag::eDETECT_CCD_CONTACT;
		pairFlags |= PxPairFlag::eCONTACT_EVENT_POSE;

		return result;
	}

	virtual void onContact(const physx::PxContactPairHeader &header,
	                       const physx::PxContactPair *pairs,
	                       physx::PxU32 pair_count) override {
		PxSimulationEventPatch::onContact(header, pairs, pair_count);
		process_assembly_contacts(header);
	}

  private:
	const PhysicsComponentIndex &component_index_;
	const MetricSystem &metrics_;
	const ShapeMap &shape_map_;
	const AssemblyChecker &assembly_checker_;
	const bool &collect_assembly_debug_info_;
	AssemblyDetectionBuffer &detection_buffer_;
	physx::PxScene *px_scene_;

	// Returns the managed component ID for a dynamic actor, or null when the
	// actor is not dynamic or is unmanaged.
	const ComponentId *lookup_component_id(const physx::PxActor *actor) const {
		if (const physx::PxRigidDynamic *dynamic_actor =
		        actor->is<physx::PxRigidDynamic>()) {
			return component_index_.ids().find_value(
			    const_cast<physx::PxRigidDynamic *>(dynamic_actor));
		}
		return nullptr;
	}

	void process_assembly_contacts(const physx::PxContactPairHeader &header) {
		using namespace physx;

		// Removed actor pointers must not be dereferenced.
		if (header.flags.isSet(PxContactPairHeaderFlag::eREMOVED_ACTOR_0)) {
			return;
		}
		if (header.flags.isSet(PxContactPairHeaderFlag::eREMOVED_ACTOR_1)) {
			return;
		}

		const ComponentId *cc0 = lookup_component_id(header.actors[0]);
		const ComponentId *cc1 = lookup_component_id(header.actors[1]);
		if (cc0 == nullptr || cc1 == nullptr) {
			return;
		}
		if (*cc0 == *cc1) {
			return;
		}

		// Lego vs. lego contact, different connected components
		PxRigidDynamic *actor0 = header.actors[0]->is<PxRigidDynamic>();
		PxRigidDynamic *actor1 = header.actors[1]->is<PxRigidDynamic>();
		if (actor0 == nullptr || actor1 == nullptr) {
			return;
		}
		double step_duration_s = getPxSceneElapsedTime(px_scene_);
		for (ContactItemSetView contact_item_set :
		     ContactItemSetsView{header}) {
			if (contact_item_set.event_pose == nullptr) {
				continue;
			}
			const PxTransform &actor0_pose =
			    contact_item_set.event_pose->globalPose[0];
			const PxTransform &actor1_pose =
			    contact_item_set.event_pose->globalPose[1];

			for (const PxContactPair &contact_pair : contact_item_set.pairs) {
				// For each contact pair in each CCD pass
				const PxContactPairFlags pair_flags = contact_pair.flags;
				if (pair_flags.isSet(PxContactPairFlag::eREMOVED_SHAPE_0) ||
				    pair_flags.isSet(PxContactPairFlag::eREMOVED_SHAPE_1) ||
				    !pair_flags.isSet(
				        PxContactPairFlag::eINTERNAL_HAS_IMPULSES) ||
				    contact_pair.contactPatches == nullptr) {
					continue;
				}

				const auto &[actor0_shape, actor1_shape] = contact_pair.shapes;
				const InterfaceSpec *actor0_iface_spec =
				    shape_map_.find_value(ActorShapePair{actor0, actor0_shape});
				const InterfaceSpec *actor1_iface_spec =
				    shape_map_.find_value(ActorShapePair{actor1, actor1_shape});
				if (!actor0_iface_spec || !actor1_iface_spec) {
					continue;
				}

				// Assembly detection expects stud first and hole second.
				bool swap_order;
				if (actor0_iface_spec->type == InterfaceType::Stud &&
				    actor1_iface_spec->type == InterfaceType::Hole) {
					swap_order = false;
				} else if (actor0_iface_spec->type == InterfaceType::Hole &&
				           actor1_iface_spec->type == InterfaceType::Stud) {
					swap_order = true;
				} else {
					continue;
				}

				// Sum up contact impulses
				PxVec3 actor0_impulse_px{0, 0, 0};
				for (const PxContactPatch &contact_patch :
				     contact_patches(contact_pair)) {
					PxReal patch_normal_impulse_px = 0;
					for (PxReal contact_normal_impulse_px :
					     contact_impulses(contact_pair, contact_patch)) {
						patch_normal_impulse_px += contact_normal_impulse_px;
					}
					actor0_impulse_px +=
					    contact_patch.normal * patch_normal_impulse_px;
				}

				if (swap_order) {
					process_assembly_contact(
					    actor1, actor1_shape, *actor1_iface_spec, actor1_pose,
					    actor0, actor0_shape, *actor0_iface_spec, actor0_pose,
					    -actor0_impulse_px, step_duration_s);
				} else {
					process_assembly_contact(
					    actor0, actor0_shape, *actor0_iface_spec, actor0_pose,
					    actor1, actor1_shape, *actor1_iface_spec, actor1_pose,
					    actor0_impulse_px, step_duration_s);
				}
			}
		}
	}

	void process_assembly_contact(physx::PxRigidDynamic *stud_actor,
	                              physx::PxShape *stud_shape,
	                              const InterfaceSpec &stud_iface_spec,
	                              const physx::PxTransform &stud_pose_px,
	                              physx::PxRigidDynamic *hole_actor,
	                              physx::PxShape *hole_shape,
	                              const InterfaceSpec &hole_iface_spec,
	                              const physx::PxTransform &hole_pose_px,
	                              const physx::PxVec3 &stud_impulse_px,
	                              physx::PxReal step_duration_s) {

		// Metric conversion
		Transformd stud_pose_m = metrics_.to_m(as<Transformd>(stud_pose_px));
		Transformd hole_pose_m = metrics_.to_m(as<Transformd>(hole_pose_px));
		Eigen::Vector3d stud_impulse_Ns =
		    metrics_.to_Ns(as<Eigen::Vector3d>(stud_impulse_px));
		Eigen::Vector3d stud_force_N =
		    stud_impulse_Ns / static_cast<double>(step_duration_s);

		AssemblyDebugInfo check;
		AssemblyDebugInfo *check_ptr;
		if (collect_assembly_debug_info_) {
			check_ptr = &check;
		} else {
			check_ptr = nullptr;
		}

		std::optional<ConnectionSegment> result =
		    assembly_checker_.detect_assembly(stud_iface_spec, hole_iface_spec,
		                                      stud_pose_m, hole_pose_m,
		                                      stud_force_N, check_ptr);

		if (collect_assembly_debug_info_) {
			const InterfaceRef *stud_iface_ref =
			    shape_map_.template find_key<InterfaceRef>(
			        ActorShapePair{stud_actor, stud_shape});
			const InterfaceRef *hole_iface_ref =
			    shape_map_.template find_key<InterfaceRef>(
			        ActorShapePair{hole_actor, hole_shape});
			if (stud_iface_ref && hole_iface_ref) {
				detection_buffer_.enqueue_assembly_debug_info(
				    AssemblyDetectionDebugInfo{
				        .csref = {*stud_iface_ref, *hole_iface_ref},
				        .check = std::move(check),
				    });
			}
		}

		if (!result.has_value()) {
			return;
		}

		const InterfaceRef &stud_iface_ref =
		    shape_map_.template key_of<InterfaceRef>(
		        ActorShapePair{stud_actor, stud_shape});
		const InterfaceRef &hole_iface_ref =
		    shape_map_.template key_of<InterfaceRef>(
		        ActorShapePair{hole_actor, hole_shape});

		detection_buffer_.enqueue_assembly(
		    ConnSegRef{stud_iface_ref, hole_iface_ref}, *result);
	}
};

} // namespace bricksim
