export module bricksim.core.topology_capabilities;

import std;
import bricksim.core.connection_bundles;
import bricksim.core.topology_storage;
import bricksim.core.parts;
import bricksim.core.topology_types;
import bricksim.utils.dynamic_graph;
import bricksim.utils.memory;
import bricksim.utils.transforms;

namespace bricksim {

// TopologyView is a whole-topology view.
// It does not represent a filtered or scoped graph.
// Use TopologySelection for subsets.
export template <class V>
concept TopologyViewCapability = requires {
	std::remove_cvref_t<V>::HasTopologyViewCapability;
} && std::remove_cvref_t<V>::HasTopologyViewCapability;

export template <class V>
concept MutableTopologyViewCapability =
    TopologyViewCapability<V> &&
    requires(const std::remove_cvref_t<V> &v, PartId pid, ConnSegId csid,
             ConnectionBundleKey bundle_key) {
	    typename std::remove_cvref_t<V>::PartEntry;
	    typename std::remove_cvref_t<V>::ConnSegEntry;
	    typename std::remove_cvref_t<V>::ConnBundleEntry;
	    // Convention: should also support all other PartKeys
	    {
		    v.part_entry_at(pid)
	    } -> std::same_as<typename std::remove_cvref_t<V>::PartEntry>;
	    // Convention: should also support all other ConnSegKeys
	    {
		    v.connection_segment_at(csid)
	    } -> std::same_as<typename std::remove_cvref_t<V>::WrappedConnSeg &>;
	    // Convention: should also support all other ConnSegKeys
	    {
		    v.connection_segment_entry_at(csid)
	    } -> std::same_as<typename std::remove_cvref_t<V>::ConnSegEntry>;
	    // Convention: should also support all other ConnBundleKeys
	    {
		    v.connection_bundle_at(bundle_key)
	    } -> std::same_as<typename std::remove_cvref_t<V>::WrappedConnBundle &>;
    };

export template <class G> class TopologyView;
export template <class G> TopologyView(G &) -> TopologyView<G>;

export template <class X> class TopologyViewDefaults;

export template <class V> class DefaultComponentView {
  public:
	template <class Id = PartId>
	[[nodiscard]] Id root() const
	    requires(V::PartKeys::template contains<Id>)
	{
		if constexpr (std::same_as<Id, PartId>) {
			return root_;
		} else {
			return view_.parts().template key_of<Id>(root_);
		}
	}

	[[nodiscard]] std::size_t size() const {
		DgVertexId dgid = view_.parts().template key_of<DgVertexId>(root_);
		return view_.dynamic_graph_().component_view(dgid.value()).size();
	}

	// Yields part keys in the component
	template <class Id = PartId>
	auto vertices(this const DefaultComponentView self)
	    requires(V::PartKeys::template contains<Id>)
	{
		DgVertexId root_dgid =
		    self.view_.parts().template key_of<DgVertexId>(self.root_);

		return std::ranges::transform_view{
		    self.view_.dynamic_graph_()
		        .component_view(root_dgid.value())
		        .vertices(),
		    [view = self.view_](vertex_id vid) {
			    return view.parts().template key_of<Id>(DgVertexId{vid});
		    }};
	}

	auto parts(this const DefaultComponentView self) {
		DgVertexId root_dgid =
		    self.view_.parts().template key_of<DgVertexId>(self.root_);

		return std::ranges::transform_view{
		    self.view_.dynamic_graph_()
		        .component_view(root_dgid.value())
		        .vertices(),
		    [view = self.view_](vertex_id vid) -> decltype(auto) {
			    return view.part_entry_at(DgVertexId{vid});
		    }};
	}

	// Yields pairs of part keys representing edges in the component
	template <class Id = PartId>
	auto edges(this const DefaultComponentView self)
	    requires(V::PartKeys::template contains<Id>)
	{
		DgVertexId root_dgid =
		    self.view_.parts().template key_of<DgVertexId>(self.root_);
		return std::ranges::transform_view{
		    self.view_.dynamic_graph_()
		        .component_view(root_dgid.value())
		        .edges(),
		    [view = self.view_](std::pair<vertex_id, vertex_id> edge) {
			    auto [u_vid, v_vid] = edge;
			    return std::pair<Id, Id>{
			        view.parts().template key_of<Id>(DgVertexId{u_vid}),
			        view.parts().template key_of<Id>(DgVertexId{v_vid}),
			    };
		    }};
	}

	// Yields pairs of part keys representing spanning-tree edges in the component
	template <class Id = PartId>
	auto tree_edges(this const DefaultComponentView self)
	    requires(V::PartKeys::template contains<Id>)
	{
		DgVertexId root_dgid =
		    self.view_.parts().template key_of<DgVertexId>(self.root_);
		return std::ranges::transform_view{
		    self.view_.dynamic_graph_()
		        .component_view(root_dgid.value())
		        .tree_edges(),
		    [view = self.view_](std::pair<vertex_id, vertex_id> edge) {
			    auto [u_vid, v_vid] = edge;
			    return std::pair<Id, Id>{
			        view.parts().template key_of<Id>(DgVertexId{u_vid}),
			        view.parts().template key_of<Id>(DgVertexId{v_vid}),
			    };
		    }};
	}

	// Calculates topology-induced transforms by traversing the HLT spanning tree.
	// Complexity: O(N) where N is component size. No cycle checks needed.
	template <class Id = PartId>
	aligned_generator<std::pair<Id, Transformd>>
	topology_transforms(this const DefaultComponentView self)
	    requires(V::PartKeys::template contains<Id>)
	{
		DgVertexId root_dgid =
		    self.view_.parts().template key_of<DgVertexId>(self.root_);

		// 1. Yield Identity for root
		Transformd identity = SE3d{}.identity();
		if constexpr (std::same_as<Id, PartId>) {
			co_yield {self.root_, identity};
		} else {
			co_yield {self.view_.parts().template key_of<Id>(self.root_),
			          identity};
		}

		// 2. Cache for calculated transforms relative to root
		std::unordered_map<PartId, Transformd> cache;
		cache.reserve(self.size()); // Hint size
		cache.emplace(self.root_, identity);

		// 3. Traverse the Spanning Tree (F0) from DynamicGraph
		//    tree_edges() is guaranteed to yield edges {parent, child} in a BFS/traversal order
		//    stemming from the view's root.
		auto view =
		    self.view_.dynamic_graph_().component_view(root_dgid.value());
		for (auto [parent_vid, child_vid] : view.tree_edges()) {
			PartId parent_id = self.view_.parts().template key_of<PartId>(
			    DgVertexId{parent_vid});
			PartId child_id = self.view_.parts().template key_of<PartId>(
			    DgVertexId{child_vid});
			const Transformd &T_root_parent = cache.at(parent_id);

			// Retrieve connection transform T_parent_child
			const auto &cbw =
			    self.view_.connection_bundle_at({parent_id, child_id});
			const ConnectionBundle &bundle = cbw.wrapped();
			const Transformd &T_parent_child =
			    (parent_id < child_id) ? bundle.T_a_b : bundle.T_b_a;

			// Compose: T_root_child = T_root_parent * T_parent_child
			Transformd T_root_child = T_root_parent * T_parent_child;

			// Yield and Cache
			cache.emplace(child_id, T_root_child);
			if constexpr (std::same_as<Id, PartId>) {
				co_yield {child_id, T_root_child};
			} else {
				co_yield {self.view_.parts().template key_of<Id>(child_id),
				          T_root_child};
			}
		}
	}

	auto connection_segment_ids(this const DefaultComponentView self) {
		DgVertexId root_dgid =
		    self.view_.parts().template key_of<DgVertexId>(self.root_);

		auto incoming_ids = std::ranges::transform_view{
		    self.view_.dynamic_graph_()
		        .component_view(root_dgid.value())
		        .vertices(),
		    [view = self.view_](vertex_id vid) -> decltype(auto) {
			    return view.parts().visit(DgVertexId{vid},
			                              [](const auto &pw) -> decltype(auto) {
				                              return pw.incomings();
			                              });
		    }};
		return std::ranges::join_view{std::move(incoming_ids)};
	}

	auto connection_segments(this const DefaultComponentView self) {
		return std::ranges::transform_view{
		    self.connection_segment_ids(),
		    [view = self.view_](ConnSegId csid) -> decltype(auto) {
			    return view.connection_segment_entry_at(csid);
		    }};
	}

  private:
	V view_;
	PartId root_;

	DefaultComponentView(V view, PartId root) noexcept
	    : view_{std::move(view)}, root_{root} {}

	friend class TopologyViewDefaults<V>;
};

export template <class X> class TopologyViewDefaults {
  public:
	static constexpr bool HasTopologyViewCapability = true;

	using ComponentView = DefaultComponentView<X>;

  protected:
	constexpr TopologyViewDefaults() noexcept {
		static_assert(check_topology_view_primitives_());
	}

  public:
	// Requires u and v are valid
	template <class Id = PartId>
	bool is_connected(this const X &self, const Id &u, const Id &v)
	    requires(X::PartKeys::template contains<Id>)
	{
		DgVertexId u_dgid = self.parts().template key_of<DgVertexId>(u);
		DgVertexId v_dgid = self.parts().template key_of<DgVertexId>(v);
		return self.dynamic_graph_().connected(u_dgid.value(), v_dgid.value());
	}

	// Requires u and v are valid
	template <class InputId = PartId, class OutputId = InputId>
	auto part_path(this const X &self, const InputId &u, const InputId &v)
	    requires(X::PartKeys::template contains<InputId> &&
	             X::PartKeys::template contains<OutputId>)
	{
		DgVertexId u_dgid = self.parts().template key_of<DgVertexId>(u);
		DgVertexId v_dgid = self.parts().template key_of<DgVertexId>(v);
		return std::ranges::transform_view{
		    self.dynamic_graph_().path(u_dgid.value(), v_dgid.value()),
		    [view = self](std::pair<vertex_id, vertex_id> edge) {
			    auto [p_vid, q_vid] = edge;
			    return std::pair<OutputId, OutputId>{
			        view.parts().template key_of<OutputId>(DgVertexId{p_vid}),
			        view.parts().template key_of<OutputId>(DgVertexId{q_vid}),
			    };
		    }};
	}

	// Requires u and v are valid
	template <class Id = PartId>
	std::optional<Transformd>
	lookup_topology_transform(this const X &self, const Id &u, const Id &v)
	    requires(X::PartKeys::template contains<Id>)
	{
		Transformd T = SE3d{}.identity();
		bool has_path = false;
		for (auto [a_pid, b_pid] : self.template part_path<Id, PartId>(u, v)) {
			const auto &cbw = self.connection_bundle_at({a_pid, b_pid});
			const ConnectionBundle &bundle = cbw.wrapped();
			const Transformd &T_a_b =
			    a_pid < b_pid ? bundle.T_a_b : bundle.T_b_a;
			T = T * T_a_b;
			has_path = true;
		}
		if (has_path || u == v) {
			return T;
		}
		return std::nullopt;
	}

	// Requires root is valid
	template <class Id = PartId>
	ComponentView component_view(this const X &self, const Id &root)
	    requires(X::PartKeys::template contains<Id>)
	{
		const PartId *pid = self.parts().template find_key<PartId>(root);
		if (!pid) {
			throw std::out_of_range("TopologyViewDefaults::component_view: "
			                        "root part key not found");
		}
		return ComponentView{self, *pid};
	}

	auto components(this const X &self) {
		return std::ranges::transform_view{
		    self.dynamic_graph_().components(),
		    [view = self](const auto &dg_view) {
			    PartId root_pid = view.parts().template key_of<PartId>(
			        DgVertexId{dg_view.root()});
			    return ComponentView{view, root_pid};
		    }};
	}

	std::optional<InterfaceSpec> find_interface_spec(this const X &self,
	                                                 const InterfaceRef &iref) {
		const auto &[part_id, interface_id] = iref;
		std::optional<std::optional<InterfaceSpec>> res =
		    self.parts().try_visit(part_id, [&](const auto &pw) {
			    return pw.wrapped().get_interface(interface_id);
		    });
		if (res) {
			return std::move(*res);
		} else {
			return std::nullopt;
		}
	}

	// Throws if not found
	InterfaceSpec interface_spec_at(this const X &self,
	                                const InterfaceRef &iref) {
		const auto &[part_id, interface_id] = iref;
		return self.parts().visit(part_id, [&](const auto &pw) {
			auto iface = pw.wrapped().get_interface(interface_id);
			if (!iface) {
				throw std::out_of_range(
				    "TopologyViewDefaults::interface_spec_at: "
				    "interface id not found");
			}
			return std::move(*iface);
		});
	}

  private:
	static consteval bool check_topology_view_primitives_();
};

template <class X>
consteval bool TopologyViewDefaults<X>::check_topology_view_primitives_() {
	static_assert(requires(const X &view, PartId pid, DgVertexId dgid,
	                       ConnSegId csid, ConnSegRef csref,
	                       ConnectionBundleKey bundle_key) {
		typename X::PartTypeList;
		typename X::WrappedPartList;
		typename X::PartExtraKeys;
		typename X::PartKeys;
		typename X::PartKeysHash;
		typename X::PartKeysEq;
		typename X::PartStore;
		typename X::PartConstEntry;

		typename X::WrappedConnSeg;
		typename X::ConnSegExtraKeys;
		typename X::ConnSegKeys;
		typename X::ConnSegKeysHash;
		typename X::ConnSegKeysEq;
		typename X::ConnSegStore;
		typename X::ConnSegConstEntry;

		typename X::WrappedConnBundle;
		typename X::ConnBundleStore;
		typename X::ConnBundleConstEntry;
		typename X::DynamicGraph;

		requires X::PartKeys::template contains<PartId>;
		requires X::PartKeys::template contains<DgVertexId>;
		requires X::ConnSegKeys::template contains<ConnSegId>;
		requires X::ConnSegKeys::template contains<ConnSegRef>;

		{ view.parts() } -> std::same_as<const typename X::PartStore &>;

		// Convention: should also support all other PartKeys
		{
			view.part_entry_at(pid)
		} -> std::convertible_to<typename X::PartConstEntry>;
		{
			view.part_entry_at(dgid)
		} -> std::convertible_to<typename X::PartConstEntry>;

		// Convention: should also support all other ConnSegKeys
		{
			view.connection_segments()
		} -> std::same_as<const typename X::ConnSegStore &>;
		{
			view.connection_segment_at(csid)
		} -> std::convertible_to<const typename X::WrappedConnSeg &>;
		{
			view.connection_segment_at(csref)
		} -> std::convertible_to<const typename X::WrappedConnSeg &>;
		{
			view.connection_segment_entry_at(csid)
		} -> std::convertible_to<typename X::ConnSegConstEntry>;
		{
			view.connection_segment_entry_at(csref)
		} -> std::convertible_to<typename X::ConnSegConstEntry>;

		// Convention: should also support all other ConnBundleKeys
		{
			view.connection_bundles()
		} -> std::same_as<const typename X::ConnBundleStore &>;
		{
			view.connection_bundle_at(bundle_key)
		} -> std::convertible_to<const typename X::WrappedConnBundle &>;

		{
			view.dynamic_graph_()
		} -> std::same_as<const typename X::DynamicGraph &>;
	});
	return true;
}

} // namespace bricksim
