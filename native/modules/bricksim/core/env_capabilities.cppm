export module bricksim.core.env_capabilities;

import std;
import bricksim.core.topology;
import bricksim.core.topology_capabilities;
import bricksim.core.topology_selection;
import bricksim.utils.concepts;
import bricksim.utils.transforms;

namespace bricksim {

// Environment IDs are nonnegative except for the root-environment sentinel.
export using EnvId = std::int64_t;
export constexpr EnvId RootEnvId = -1;

export template <class V>
concept EnvIdCapability =
    requires(const V &v, PartId pid, ConnSegId csid, EnvId env_id) {
	    // Convention: should also support all other PartKeys
	    { v.part_env_id(pid) } -> std::same_as<EnvId>;
	    // Convention: should also support all other ConnSegKeys
	    { v.conn_env_id(csid) } -> std::same_as<EnvId>;
	    { v.parts_in_env(env_id) } -> range_of<PartId>;
	    { v.conns_in_env(env_id) } -> range_of<ConnSegId>;
    };

export template <class V>
concept EnvOriginCapability = requires(const V &v, EnvId env) {
	{ v.env_origin(env) } -> std::same_as<Transformd>;
};

export struct EnvSelection {
	EnvId env_id;
};

export template <class V>
    requires TopologyViewCapability<V> && EnvIdCapability<V>
class BoundedTopologySelection<EnvSelection, V> {
  public:
	BoundedTopologySelection(V view, EnvSelection selection) noexcept
	    : view_{std::forward<V>(view)}, env_id_{selection.env_id} {}

	auto part_ids() const {
		return view_.parts_in_env(env_id_);
	}

	auto part_entries() const {
		return std::ranges::transform_view{
		    part_ids(), [view = view_](PartId pid) -> decltype(auto) {
			    return view.part_entry_at(pid);
		    }};
	}

	auto connection_segment_ids() const {
		return view_.conns_in_env(env_id_);
	}

	auto connection_segment_entries() const {
		return std::ranges::transform_view{
		    connection_segment_ids(),
		    [view = view_](ConnSegId csid) -> decltype(auto) {
			    return view.connection_segment_entry_at(csid);
		    }};
	}

	std::generator<PartId> roots(this const BoundedTopologySelection self) {
		std::unordered_set<PartId> visited;
		for (PartId pid : self.part_ids()) {
			auto [_, inserted] = visited.insert(pid);
			if (!inserted) {
				continue;
			}
			co_yield pid;
			for (PartId pid : self.view_.component_view(pid).vertices()) {
				visited.insert(pid);
			}
		}
	}

	bool contains_part(PartId pid) const {
		return view_.parts().contains(pid) && view_.part_env_id(pid) == env_id_;
	}

	bool contains_connection(ConnSegId csid) const {
		return view_.connection_segments().contains(csid) &&
		       view_.conn_env_id(csid) == env_id_;
	}

  private:
	V view_;
	EnvId env_id_;
};

} // namespace bricksim
