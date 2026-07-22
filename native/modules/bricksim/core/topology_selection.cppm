export module bricksim.core.topology_selection;

import std;
import bricksim.core.topology;
import bricksim.core.topology_capabilities;
import bricksim.utils.concepts;

namespace bricksim {

// - TopologySelection must be component-closed.
// - roots() yields exactly one selected PartId per selected connected component.
// - The topology must outlive every bound selection and every range obtained
//   from one. Modifying the topology invalidates all of them; subsequent calls,
//   iteration, or element access are undefined behavior. No invalidation checks
//   are performed.
// - Ranges returned by part_ids(), part_entries(), connection_segment_ids(), and
//   connection_segment_entries() own the selection state needed for iteration
//   and may outlive the bound selection, but not the topology.
// - A range returned by roots() may borrow the bound selection and must not
//   outlive it.

export template <class S, class V> class BoundedTopologySelection;

export template <class S, class V>
concept TopologySelectionFor =
    TopologyViewCapability<V> &&
    requires(V &&v, S &&s,
             const BoundedTopologySelection<std::remove_cvref_t<S>,
                                            std::remove_cvref_t<V>>
                 x) {
	    BoundedTopologySelection<std::remove_cvref_t<S>,
	                             std::remove_cvref_t<V>>{
	        std::forward<V>(v),
	        std::forward<S>(s),
	    };
	    { x.part_ids() } -> range_of<PartId>;
	    {
		    x.part_entries()
	    } -> range_of<typename std::remove_cvref_t<V>::PartConstEntry>;
	    { x.connection_segment_ids() } -> range_of<ConnSegId>;
	    {
		    x.connection_segment_entries()
	    } -> range_of<typename std::remove_cvref_t<V>::ConnSegConstEntry>;
	    { x.roots() } -> range_of<PartId>;
	    { x.contains_part(std::declval<PartId>()) } -> std::same_as<bool>;
	    {
		    x.contains_connection(std::declval<ConnSegId>())
	    } -> std::same_as<bool>;
    } &&
    (!MutableTopologyViewCapability<std::remove_cvref_t<V>> ||
     requires(BoundedTopologySelection<std::remove_cvref_t<S>,
                                       std::remove_cvref_t<V>> const x) {
	     {
		     x.part_entries()
	     } -> range_of<typename std::remove_cvref_t<V>::PartEntry>;
	     {
		     x.connection_segment_entries()
	     } -> range_of<typename std::remove_cvref_t<V>::ConnSegEntry>;
     });

export template <TopologyViewCapability V, TopologySelectionFor<V> S>
BoundedTopologySelection<std::remove_cvref_t<S>, std::remove_cvref_t<V>>
operator|(V &&v, S &&s) {
	return BoundedTopologySelection<std::remove_cvref_t<S>,
	                                std::remove_cvref_t<V>>{std::forward<V>(v),
	                                                        std::forward<S>(s)};
}

export struct AllSelection {};

export template <TopologyViewCapability V>
class BoundedTopologySelection<AllSelection, V> {
  public:
	BoundedTopologySelection(V view, AllSelection) noexcept
	    : view_{std::forward<V>(view)} {}

	auto part_ids() const {
		return std::ranges::transform_view{
		    view_.parts().keys_view(),
		    [](const auto &keys) { return std::get<PartId>(keys); }};
	}

	auto part_entries() const {
		return std::ranges::transform_view{
		    part_ids(), [view = view_](PartId pid) -> decltype(auto) {
			    return view.part_entry_at(pid);
		    }};
	}

	auto connection_segment_ids() const {
		return std::ranges::transform_view{
		    view_.connection_segments().view(),
		    [](const auto &entry) { return entry.template key<ConnSegId>(); }};
	}

	auto connection_segment_entries() const
	    requires(MutableTopologyViewCapability<V>)
	{
		return std::ranges::transform_view{
		    connection_segment_ids(),
		    [view = view_](ConnSegId csid) -> decltype(auto) {
			    return view.connection_segment_entry_at(csid);
		    }};
	}

	auto connection_segment_entries() const
	    requires(!MutableTopologyViewCapability<V>)
	{
		return view_.connection_segments().view();
	}

	auto roots() const {
		return std::ranges::transform_view{
		    view_.components(), [](const auto &cc) { return cc.root(); }};
	}

	bool contains_part(PartId pid) const {
		return view_.parts().contains(pid);
	}

	bool contains_connection(ConnSegId csid) const {
		return view_.connection_segments().contains(csid);
	}

  private:
	V view_;
};

export template <class Id = PartId> struct ComponentSelection {
	Id root;
};

export template <class Id> ComponentSelection(Id) -> ComponentSelection<Id>;

export template <class Id, TopologyViewCapability V>
    requires(std::remove_cvref_t<V>::PartKeys::template contains<Id>)
class BoundedTopologySelection<ComponentSelection<Id>, V> {
  public:
	BoundedTopologySelection(V view, const ComponentSelection<Id> &selection)
	    : view_{std::forward<V>(view)},
	      root_{view_.parts().template key_of<PartId>(selection.root)} {}

	auto part_ids() const {
		return view_.component_view(root_).vertices();
	}

	auto part_entries() const {
		return view_.component_view(root_).parts();
	}

	auto connection_segment_ids() const {
		return view_.component_view(root_).connection_segment_ids();
	}

	auto connection_segment_entries() const {
		return view_.component_view(root_).connection_segments();
	}

	std::ranges::single_view<PartId> roots() const {
		return std::ranges::single_view<PartId>{root_};
	}

	bool contains_part(PartId pid) const {
		return view_.parts().contains(pid) && view_.is_connected(root_, pid);
	}

	bool contains_connection(ConnSegId csid) const {
		const auto *entry = view_.connection_segments().find(csid);
		if (!entry) {
			return false;
		}
		const auto &[stud_ref, hole_ref] = entry->template key<ConnSegRef>();
		const PartId stud_pid = stud_ref.first;
		const PartId hole_pid = hole_ref.first;
		return contains_part(stud_pid) && contains_part(hole_pid);
	}

  private:
	V view_;
	PartId root_;
};

export template <class Id = PartId> struct MultiComponentSelection {
	std::vector<Id> seeds;
};

export template <class Id>
MultiComponentSelection(std::vector<Id>) -> MultiComponentSelection<Id>;

export template <class Id, TopologyViewCapability V>
    requires(std::remove_cvref_t<V>::PartKeys::template contains<Id>)
class BoundedTopologySelection<MultiComponentSelection<Id>, V> {
  public:
	BoundedTopologySelection(V view,
	                         const MultiComponentSelection<Id> &selection)
	    : view_{std::forward<V>(view)} {
		roots_.reserve(selection.seeds.size());
		std::unordered_set<PartId> visited;
		for (const Id &seed : selection.seeds) {
			PartId root = view_.parts().template key_of<PartId>(seed);
			if (visited.contains(root)) {
				continue;
			}
			roots_.emplace_back(root);
			for (PartId pid : view_.component_view(root).vertices()) {
				visited.insert(pid);
			}
		}
	}

	auto part_ids() const {
		return std::views::join(std::views::transform(
		    std::vector<PartId>{roots_}, [view = view_](PartId root) {
			    return view.component_view(root).vertices();
		    }));
	}

	auto part_entries() const {
		return std::views::join(std::views::transform(
		    std::vector<PartId>{roots_}, [view = view_](PartId root) {
			    return view.component_view(root).parts();
		    }));
	}

	auto connection_segment_ids() const {
		return std::views::join(std::views::transform(
		    std::vector<PartId>{roots_}, [view = view_](PartId root) {
			    return view.component_view(root).connection_segment_ids();
		    }));
	}

	auto connection_segment_entries() const {
		return std::views::join(std::views::transform(
		    std::vector<PartId>{roots_}, [view = view_](PartId root) {
			    return view.component_view(root).connection_segments();
		    }));
	}

	std::span<const PartId> roots() const noexcept {
		return roots_;
	}

	bool contains_part(PartId pid) const {
		if (!view_.parts().contains(pid)) {
			return false;
		}
		for (PartId root : roots_) {
			if (view_.is_connected(root, pid)) {
				return true;
			}
		}
		return false;
	}

	bool contains_connection(ConnSegId csid) const {
		const auto *entry = view_.connection_segments().find(csid);
		if (!entry) {
			return false;
		}
		const auto &[stud_ref, hole_ref] = entry->template key<ConnSegRef>();
		return contains_part(stud_ref.first) && contains_part(hole_ref.first);
	}

  private:
	V view_;
	std::vector<PartId> roots_;
};

} // namespace bricksim
