export module bricksim.core.pose_capabilities;

import std;
import bricksim.core.topology_types;
import bricksim.utils.transforms;

namespace bricksim {

// EnvLocal may be implemented as World by backends without env-local pose.
export enum class Frame { World, EnvLocal };

template <class V, Frame F>
concept PoseReadCapabilityFor = requires(const V &v, PartId pid) {
	{ v.template part_pose<F>(pid) } -> std::same_as<Transformd>;
};

export template <class V>
concept PoseReadCapability = PoseReadCapabilityFor<V, Frame::World> &&
                             PoseReadCapabilityFor<V, Frame::EnvLocal>;

template <class V, Frame F>
concept PoseWriteCapabilityFor =
    requires(V &v, PartId pid, const Transformd &pose) {
	    { v.template set_part_pose<F>(pid, pose) } -> std::same_as<void>;
	    { v.template set_component_pose<F>(pid, pose) } -> std::same_as<void>;
    };

export template <class V>
concept PoseWriteCapability = PoseWriteCapabilityFor<V, Frame::World> &&
                              PoseWriteCapabilityFor<V, Frame::EnvLocal>;

} // namespace bricksim
