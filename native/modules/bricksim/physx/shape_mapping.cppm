export module bricksim.physx.shape_mapping;

import std;
import bricksim.core.parts;
import bricksim.core.topology_types;
import bricksim.core.topology_storage;
import bricksim.utils.pair;
import bricksim.utils.concepts;
import bricksim.utils.type_list;
import bricksim.utils.multi_key_map;
import bricksim.vendor;

namespace bricksim {

export using InterfaceShapePair = std::pair<InterfaceId, physx::PxShape *>;

export using ActorShapePair =
    std::pair<physx::PxRigidDynamic *, physx::PxShape *>;

export using ActorShapePairHash =
    PairHash<physx::PxRigidDynamic *, std::hash<physx::PxRigidDynamic *>,
             physx::PxShape *, std::hash<physx::PxShape *>>;

template <class T>
concept PartWrapperWithShape = PartWrapperLike<T> && requires(const T &pw) {
	{ pw.interface_shapes() } -> range_of<InterfaceShapePair>;
};

// The topology part-entry requirements specific to PhysicsShapeMapping's
// add/remove lifecycle operations, not a general physics-part capability.
template <class Entry>
concept PartEntryForShapeMapping = requires(const Entry &entry) {
	entry.template key<PartId>();
	entry.template key<physx::PxRigidDynamic *>();
	entry.visit([](const PartWrapperWithShape auto &) {});
};

export using ShapeMap =
    MultiKeyMap<type_list<InterfaceRef, ActorShapePair>, InterfaceSpec,
                type_list<InterfaceRefHash, ActorShapePairHash>>;

export class PhysicsShapeMapping {
  public:
	const ShapeMap &committed_view() const {
		return map_;
	}

	// Find in both committed and uncommitted changes
	std::optional<std::tuple<const ActorShapePair &, const InterfaceSpec &>>
	find(const InterfaceRef &ifref) const {
		auto it_to_add = to_add_.find(ifref);
		if (it_to_add != to_add_.end()) {
			const auto &[actor_shape, iface] = it_to_add->second;
			return {{actor_shape, iface}};
		}
		if (to_remove_.contains(ifref)) {
			return std::nullopt;
		}
		auto entry_committed = map_.find(ifref);
		if (!entry_committed) {
			return std::nullopt;
		}
		const auto &actor_shape =
		    entry_committed->template key<ActorShapePair>();
		const auto &iface = entry_committed->value();
		return {{actor_shape, iface}};
	}

	void add_part(const PartEntryForShapeMapping auto &entry) {
		PartId pid = entry.template key<PartId>();
		physx::PxRigidDynamic *actor =
		    entry.template key<physx::PxRigidDynamic *>();
		entry.visit([&](const PartWrapperWithShape auto &pw) {
			for (const auto &[ifid, shape] : pw.interface_shapes()) {
				if (shape == nullptr) {
					throw std::runtime_error(std::format(
					    "Interface {} of part {} has null PxShape", ifid, pid));
				}
				auto iface_opt = pw.wrapped().get_interface(ifid);
				if (!iface_opt) {
					throw std::runtime_error(std::format(
					    "Interface {} of part {} not found", ifid, pid));
				}
				auto [_, inserted] = to_add_.emplace(
				    InterfaceRef{pid, ifid},
				    std::make_tuple(ActorShapePair{actor, shape},
				                    std::move(*iface_opt)));
				if (!inserted) {
					throw std::runtime_error(std::format(
					    "Shape for part {} interface {} already in add queue",
					    pid, ifid));
				}
			}
		});
	}

	void remove_part(const PartEntryForShapeMapping auto &entry) {
		PartId pid = entry.template key<PartId>();
		entry.visit([&](const PartWrapperWithShape auto &pw) {
			for (const auto &[if_id, shape] : pw.interface_shapes()) {
				InterfaceRef ifref{pid, if_id};
				if (to_add_.erase(ifref)) {
					// Was going to add, but now removed before commit
				} else {
					// Already in map, so mark for removal
					auto [_, inserted] = to_remove_.emplace(ifref);
					if (!inserted) {
						throw std::runtime_error(
						    std::format("Shape for part {} interface {} "
						                "already in remove queue",
						                pid, if_id));
					}
				}
			}
		});
	}

	void commit() {
		for (const InterfaceRef &ifref : to_remove_) {
			const auto &[pid, ifid] = ifref;
			if (!map_.erase(ifref)) {
				throw std::runtime_error(
				    std::format("Shape mapping for interface ({}, {}) not "
				                "found when removing",
				                pid, ifid));
			}
		}
		to_remove_.clear();

		for (auto &&[ifref, payload] : to_add_) {
			const auto &[pid, ifid] = ifref;
			auto &&[actor_shape, iface] = payload;
			if (!map_.emplace(ifref, std::move(actor_shape),
			                  std::move(iface))) {
				throw std::runtime_error(
				    std::format("Shape mapping for interface ({}, {}) already "
				                "exists when adding",
				                pid, ifid));
			}
		}
		to_add_.clear();
	}

  private:
	ShapeMap map_;

	std::unordered_map<InterfaceRef, std::tuple<ActorShapePair, InterfaceSpec>,
	                   InterfaceRefHash>
	    to_add_;
	std::unordered_set<InterfaceRef, InterfaceRefHash> to_remove_;
};

} // namespace bricksim
