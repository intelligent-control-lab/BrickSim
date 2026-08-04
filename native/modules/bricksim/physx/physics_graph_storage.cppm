export module bricksim.physx.physics_graph_storage;

import std;
import bricksim.core.parts;
import bricksim.core.topology_types;
import bricksim.core.connection_bundles;
import bricksim.core.topology_storage;
import bricksim.core.connections;
import bricksim.core.component_index;
import bricksim.physx.breakage;
import bricksim.physx.shape_mapping;
import bricksim.utils.type_list;
import bricksim.vendor;

namespace bricksim {

export struct PhysicsComponentData {
	PartId representative;
	std::unique_ptr<BreakageSystem> breakage_system;
	std::unique_ptr<BreakageState> breakage_state;
	std::int64_t updated_at{};
};

export using PhysicsComponentIndex =
    ComponentIndex<type_list<PartId, physx::PxRigidDynamic *>,
                   PhysicsComponentData>;

export template <PartLike P> struct PhysicsPartWrapper : SimplePartWrapper<P> {
	template <class... Args>
	explicit PhysicsPartWrapper(
	    std::vector<InterfaceShapePair> interface_shapes, Args &&...args)
	    : SimplePartWrapper<P>(std::forward<Args>(args)...),
	      interface_shapes_{std::move(interface_shapes)} {}

	std::span<const InterfaceShapePair> interface_shapes() const {
		return interface_shapes_;
	}

  private:
	std::vector<InterfaceShapePair> interface_shapes_;
};

export struct PhysicsConnectionSegmentWrapper
    : SimpleWrapper<ConnectionSegment> {
	template <class... Args>
	explicit PhysicsConnectionSegmentWrapper(Args &&...args)
	    : SimpleWrapper(std::forward<Args>(args)...) {}

	double utilization() const {
		return utilization_;
	}

	void set_utilization(double utilization) {
		utilization_ = utilization;
	}

  private:
	double utilization_{-1.0};
};

export using PhysicsConnectionBundleWrapper = SimpleWrapper<ConnectionBundle>;

} // namespace bricksim
