export module bricksim.core.topology_graph;

import std;
import bricksim.core.parts;
import bricksim.core.connections;
import bricksim.core.topology_types;
import bricksim.core.connection_bundles;
import bricksim.core.connection_edit_capabilities;
import bricksim.core.part_edit_capabilities;
import bricksim.core.topology_capabilities;
import bricksim.core.topology_selection;
import bricksim.core.topology_storage;
import bricksim.utils.type_list;
import bricksim.utils.poly_store;
import bricksim.utils.multi_key_map;
import bricksim.utils.dynamic_graph;
import bricksim.utils.transforms;
import bricksim.utils.memory;

namespace bricksim {

export struct NoHooks {};

export template <
    class Ps, template <class> class PartWrapper = SimplePartWrapper,
    class PartExtraKeys = type_list<>, class PartExtraKeysHash = type_list<>,
    class PartExtraKeysEq = type_list<>,
    class ConnSegWrapper = SimpleWrapper<ConnectionSegment>,
    class ConnSegExtraKeys = type_list<>,
    class ConnSegExtraKeysHash = type_list<>,
    class ConnSegExtraKeysEq = type_list<>,
    class ConnBundleWrapper = SimpleWrapper<ConnectionBundle>,
    class Hooks = NoHooks, class DynamicGraphType = HolmDeLichtenbergThorup>
class LegoGraph;

export template <class... Ps, template <class> class PartWrapper, class... PEKs,
                 class... PEKHs, class... PEKEqs, class ConnSegWrapper,
                 class... CSEKs, class... CSEKHs, class... CSEKEqs,
                 class ConnBundleWrapper, class Hooks, class DynamicGraphType>
class LegoGraph<type_list<Ps...>, PartWrapper, type_list<PEKs...>,
                type_list<PEKHs...>, type_list<PEKEqs...>, ConnSegWrapper,
                type_list<CSEKs...>, type_list<CSEKHs...>,
                type_list<CSEKEqs...>, ConnBundleWrapper, Hooks,
                DynamicGraphType> {
	static_assert((PartLike<Ps> && ...),
	              "LegoGraph: all Ps... must satisfy PartLike concept");
	static_assert(unique_types<Ps...>,
	              "LegoGraph: part types Ps... must be unique");
	static_assert(sizeof...(Ps) >= 1,
	              "LegoGraph: at least one part type required");
	static_assert((PartWrapperLike<PartWrapper<Ps>> && ...),
	              "LegoGraph: PartWrapper<T> must satisfy PartWrapperLike "
	              "concept for all part types T");
	static_assert(ConnSegWrapperLike<ConnSegWrapper>,
	              "LegoGraph: ConnSegWrapper must satisfy "
	              "ConnSegWrapperLike concept");
	static_assert(
	    DynamicGraphLike<DynamicGraphType>,
	    "LegoGraph: DynamicGraphType must satisfy DynamicGraphLike concept");
	static_assert(std::is_class_v<Hooks>,
	              "LegoGraph: Hooks must be a class type");

  public:
	static constexpr bool IsLegoGraph = true;

	using DynamicGraph = DynamicGraphType;
	using PartTypeList = PartList<Ps...>;
	using WrappedPartList = type_list<PartWrapper<Ps>...>;
	using PartExtraKeys = type_list<PEKs...>;
	using PartKeys = type_list<PartId, DgVertexId, PEKs...>;
	using PartKeysHash =
	    type_list<std::hash<PartId>, std::hash<DgVertexId>, PEKHs...>;
	using PartKeysEq = type_list<std::equal_to<>, std::equal_to<>, PEKEqs...>;
	using PartStore =
	    PolyStore<PartKeys, WrappedPartList, PartKeysHash, PartKeysEq>;
	using WrappedConnSeg = ConnSegWrapper;
	using ConnSegExtraKeys = type_list<CSEKs...>;
	using ConnSegKeys = type_list<ConnSegId, ConnSegRef, CSEKs...>;
	using ConnSegKeysHash =
	    type_list<std::hash<ConnSegId>, ConnSegRefHash, CSEKHs...>;
	using ConnSegKeysEq =
	    type_list<std::equal_to<>, std::equal_to<>, CSEKEqs...>;
	using ConnSegStore = MultiKeyMap<ConnSegKeys, ConnSegWrapper,
	                                 ConnSegKeysHash, ConnSegKeysEq>;
	using WrappedConnBundle = ConnBundleWrapper;
	using ConnBundleStore =
	    std::unordered_map<ConnectionBundleKey, ConnBundleWrapper>;
	using PartEntry = PartStore::entry_reference;
	using PartConstEntry = PartStore::const_entry_reference;
	using ConnSegEntry = ConnSegStore::entry_type &;
	using ConnSegConstEntry = const ConnSegStore::entry_type &;
	using ConnBundleEntry = ConnBundleStore::value_type &;
	using ConnBundleConstEntry = const ConnBundleStore::value_type &;

	static constexpr bool HasOnPartAddedHook =
	    requires(Hooks &hooks, PartEntry entry) {
		    {
			    // Called after a new part is added
			    hooks.on_part_added(entry)
		    } -> std::same_as<void>;
	    };

	static constexpr bool HasOnPartRemovingHook =
	    requires(Hooks &hooks, PartEntry entry) {
		    {
			    // Called before a part is removed.
			    // All connections involving this part are still present.
			    hooks.on_part_removing(entry)
		    } -> std::same_as<void>;
	    };

	static constexpr bool HasOnPartRemovedHook =
	    requires(Hooks &hooks, PartId pid) {
		    {
			    // Called after a part is removed.
			    // All connections involving this part have been removed.
			    // The part isself is also gone.
			    hooks.on_part_removed(pid)
		    } -> std::same_as<void>;
	    };

	static constexpr bool HasOnConnectedHook = requires(
	    Hooks &hooks, ConnSegEntry cs_entry, ConnBundleEntry cb_entry,
	    const InterfaceSpec &stud_spec, const InterfaceSpec &hole_spec) {
		{
			// Called after a new connection segment is created.
			hooks.on_connected(cs_entry, cb_entry, stud_spec, hole_spec)
		} -> std::same_as<void>;
	};

	static constexpr bool HasOnDisconnectingHook = requires(
	    Hooks &hooks, ConnSegEntry cs_entry, ConnBundleEntry cb_entry) {
		{
			// Called before a connection segment is removed.
			// When called from explicit disconnect,
			// the connection segment is still present in the graph and in cbw.
			// When called from part removal,
			// all connection segments involving the part are still present in
			// the graph and in cbw,
			// and this is called for each such connection segment,
			// and it's called before on_part_removing for that part.
			hooks.on_disconnecting(cs_entry, cb_entry)
		} -> std::same_as<void>;
	};

	static constexpr bool HasOnDisconnectedHook =
	    requires(Hooks &hooks, ConnSegId csid, const ConnSegRef &csref) {
		    {
			    // Called after a connection segment is removed.
			    // When called from explicit disconnect,
			    // the connection segment is already gone from the graph and from cbw.
			    // When called from part removal,
			    // all connection segments involving the part,
			    // and the part itself, are already gone from the graph and from cbw.
			    // This is called for each such connection segment.
			    // And this is called before on_part_removed for that part.
			    hooks.on_disconnected(csid, csref)
		    } -> std::same_as<void>;
	    };

	static constexpr bool HasOnBundleCreatedHook =
	    requires(Hooks &hooks, ConnBundleEntry cb_entry) {
		    {
			    // Called after a new connection bundle is created.
			    // The connection segment causing the bundle creation is added to graph
			    // and in cbw. cbw's transform has been set up.
			    // This is called before on_connected.
			    hooks.on_bundle_created(cb_entry)
		    } -> std::same_as<void>;
	    };

	static constexpr bool HasOnBundleRemovingHook =
	    requires(Hooks &hooks, ConnBundleEntry cb_entry) {
		    {
			    // Called before a connection bundle is removed.
			    // If this is caused by a single disconnection, that connection segment
			    // is still present in the graph and in cbw,
			    // and it's called after on_disconnecting.
			    // If this is caused by part removal, the part and all relevant
			    // connection segments are still present in the graph and in cbw,
			    // and it's called before on_part_removing for that part.
			    hooks.on_bundle_removing(cb_entry)
		    } -> std::same_as<void>;
	    };

	static constexpr bool HasOnBundleRemovedHook =
	    requires(Hooks &hooks, const ConnectionBundleKey &key) {
		    {
			    // Called after a connection bundle is removed.
			    // If this is caused by a single disconnection, that connection segment
			    // is already gone from the graph and from cbw.
			    // If this is caused by part removal, the part and all relevant
			    // connection segments/bundles are already gone from the graph and from cbw.
			    hooks.on_bundle_removed(key)
		    } -> std::same_as<void>;
	    };

  public:
	// The owner graph must outlive this value. Structural topology mutation
	// between preparation and commit violates the commit precondition.
	class PreparedConnection {
	  public:
		PreparedConnection(const PreparedConnection &) = delete;
		PreparedConnection &operator=(const PreparedConnection &) = delete;

		PreparedConnection(PreparedConnection &&other)
		    : graph_{other.graph_}, wrapper_{std::move(other.wrapper_)},
		      conn_seg_ref_{other.conn_seg_ref_},
		      stud_spec_{std::move(other.stud_spec_)},
		      hole_spec_{std::move(other.hole_spec_)},
		      stud_hole_transform_{std::move(other.stud_hole_transform_)},
		      bundle_key_{other.bundle_key_},
		      bundle_existed_{other.bundle_existed_},
		      parts_already_connected_{other.parts_already_connected_},
		      conn_seg_id_{other.conn_seg_id_} {
			other.graph_ = nullptr;
			other.wrapper_.reset();
		}

		PreparedConnection &operator=(PreparedConnection &&) = delete;

		bool parts_already_connected() const noexcept {
			return parts_already_connected_;
		}

		const Transformd &stud_hole_transform() const noexcept {
			return stud_hole_transform_;
		}

		// Returns KeyCollision only when a caller-supplied extra connection key
		// is already in use. A KeyCollision leaves this value valid for retry.
		template <class... ExtraKeys>
		    requires(sizeof...(ExtraKeys) == sizeof...(CSEKs) &&
		             type_list<ExtraKeys...>::template convertible_to<CSEKs...>)
		std::expected<ConnSegId, ConnectError>
		commit(ExtraKeys &&...extra_keys) {
			if (graph_ == nullptr || !wrapper_.has_value()) [[unlikely]] {
				throw std::logic_error("PreparedConnection::commit: connection "
				                       "is no longer valid");
			}

			LegoGraph &graph = *graph_;
			const auto &[stud_if, hole_if] = conn_seg_ref_;
			const auto &[stud_pid, stud_ifid] = stud_if;
			const auto &[hole_pid, hole_ifid] = hole_if;
			if (!graph.parts_.contains(stud_pid) ||
			    !graph.parts_.contains(hole_pid)) [[unlikely]] {
				throw std::logic_error("PreparedConnection::commit: endpoint "
				                       "part no longer exists");
			}
			if (graph.conn_segs_.contains(conn_seg_ref_)) [[unlikely]] {
				throw std::logic_error("PreparedConnection::commit: connection "
				                       "reference is now in use");
			}

			auto conn_bundle_it = graph.conn_bundles_.find(bundle_key_);
			bool bundle_exists = conn_bundle_it != graph.conn_bundles_.end();
			if (bundle_exists != bundle_existed_) [[unlikely]] {
				throw std::logic_error("PreparedConnection::commit: connection "
				                       "bundle state changed");
			}
			if (graph.next_conn_seg_id_ != conn_seg_id_ ||
			    graph.conn_segs_.contains(conn_seg_id_)) [[unlikely]] {
				throw std::logic_error("PreparedConnection::commit: generated "
				                       "connection id changed");
			}

			std::tuple<CSEKs...> extra_key_values{
			    std::forward<ExtraKeys>(extra_keys)...};
			bool extra_key_collision = false;
			if constexpr (sizeof...(CSEKs) > 0) {
				extra_key_collision = std::apply(
				    [&graph](const CSEKs &...keys) {
					    return (graph.conn_segs_.contains(keys) || ...);
				    },
				    extra_key_values);
			}
			if (extra_key_collision) {
				return std::unexpected{ConnectError::KeyCollision};
			}

			auto keys =
			    std::tuple_cat(std::make_tuple(conn_seg_id_, conn_seg_ref_),
			                   std::move(extra_key_values));
			if (!graph.conn_segs_.emplace(std::move(keys),
			                              std::move(wrapper_.value())))
			    [[unlikely]] {
				throw std::logic_error(
				    "PreparedConnection::commit: checked insertion failed");
			}
			graph.next_conn_seg_id_++;

			if (!bundle_exists) {
				auto [new_it, _] = graph.conn_bundles_.emplace(
				    bundle_key_, ConnBundleWrapper{});
				conn_bundle_it = new_it;
				ConnectionBundle &bundle = conn_bundle_it->second.wrapped();
				if (stud_pid < hole_pid) {
					bundle.T_a_b = stud_hole_transform_;
					bundle.T_b_a = inverse(stud_hole_transform_);
				} else {
					bundle.T_b_a = stud_hole_transform_;
					bundle.T_a_b = inverse(stud_hole_transform_);
				}

				DgVertexId stud_dgid =
				    graph.parts_.template key_of<DgVertexId>(stud_pid);
				DgVertexId hole_dgid =
				    graph.parts_.template key_of<DgVertexId>(hole_pid);
				graph.dynamic_graph_.add_edge(stud_dgid.value(),
				                              hole_dgid.value());
			}

			ConnectionBundle &bundle = conn_bundle_it->second.wrapped();
			bundle.conn_seg_ids.add(conn_seg_id_);
			graph.parts_.visit(stud_pid, [&](auto &stud_pw) {
				stud_pw.outgoings().add(conn_seg_id_);
				stud_pw.neighbor_parts().add(hole_pid);
			});
			graph.parts_.visit(hole_pid, [&](auto &hole_pw) {
				hole_pw.incomings().add(conn_seg_id_);
				hole_pw.neighbor_parts().add(stud_pid);
			});

			graph_ = nullptr;
			wrapper_.reset();

			if constexpr (HasOnBundleCreatedHook) {
				if (!bundle_exists && graph.hooks_) {
					graph.hooks_->on_bundle_created(*conn_bundle_it);
				}
			}
			if constexpr (HasOnConnectedHook) {
				if (graph.hooks_) {
					graph.hooks_->on_connected(
					    graph.conn_segs_.entry_of(conn_seg_id_),
					    *conn_bundle_it, stud_spec_, hole_spec_);
				}
			}
			return conn_seg_id_;
		}

	  private:
		LegoGraph *graph_;
		std::optional<ConnSegWrapper> wrapper_;
		ConnSegRef conn_seg_ref_;
		InterfaceSpec stud_spec_;
		InterfaceSpec hole_spec_;
		Transformd stud_hole_transform_;
		ConnectionBundleKey bundle_key_;
		bool bundle_existed_;
		bool parts_already_connected_;
		ConnSegId conn_seg_id_;

		PreparedConnection(LegoGraph *graph, ConnSegWrapper wrapper,
		                   ConnSegRef conn_seg_ref, InterfaceSpec stud_spec,
		                   InterfaceSpec hole_spec,
		                   Transformd stud_hole_transform,
		                   ConnectionBundleKey bundle_key, bool bundle_existed,
		                   bool parts_already_connected, ConnSegId conn_seg_id)
		    : graph_{graph}, wrapper_{std::move(wrapper)},
		      conn_seg_ref_{std::move(conn_seg_ref)},
		      stud_spec_{std::move(stud_spec)},
		      hole_spec_{std::move(hole_spec)},
		      stud_hole_transform_{std::move(stud_hole_transform)},
		      bundle_key_{std::move(bundle_key)},
		      bundle_existed_{bundle_existed},
		      parts_already_connected_{parts_already_connected},
		      conn_seg_id_{conn_seg_id} {}

		friend class LegoGraph;
	};

	explicit LegoGraph(Hooks *hooks = nullptr) : hooks_{hooks} {}

	const PartStore &parts() const noexcept {
		return parts_;
	}

	decltype(auto) part_entry_at(this auto &&self, const auto &key)
	    requires(
	        PartKeys::template contains<std::remove_cvref_t<decltype(key)>>)
	{
		return self.parts_.entry_of(key);
	}

	const ConnSegStore &connection_segments() const noexcept {
		return conn_segs_;
	}

	decltype(auto) connection_segment_at(this auto &&self, const auto &key)
	    requires(
	        ConnSegKeys::template contains<std::remove_cvref_t<decltype(key)>>)
	{
		return self.conn_segs_.value_of(key);
	}

	template <class Key>
	ConnSegEntry connection_segment_entry_at(const Key &key)
	    requires(ConnSegKeys::template contains<std::remove_cvref_t<Key>>)
	{
		return conn_segs_.entry_of(key);
	}

	template <class Key>
	ConnSegConstEntry connection_segment_entry_at(const Key &key) const
	    requires(ConnSegKeys::template contains<std::remove_cvref_t<Key>>)
	{
		return conn_segs_.entry_of(key);
	}

	const ConnBundleStore &connection_bundles() const noexcept {
		return conn_bundles_;
	}

	decltype(auto) connection_bundle_at(this auto &&self,
	                                    const ConnectionBundleKey &key) {
		return self.conn_bundles_.at(key);
	}

	const DynamicGraph &dynamic_graph() const noexcept {
		return dynamic_graph_;
	}

	template <in_pack<Ps...> P, class... Args>
	    requires(sizeof...(Args) >= sizeof...(PEKs) &&
	             type_list<Args...>::template take_front<
	                 sizeof...(PEKs)>::template convertible_to<PEKs...> &&
	             type_list<Args...>::template drop_front<
	                 sizeof...(PEKs)>::template can_construct<PartWrapper<P>>)
	std::optional<PartId> add_part(Args &&...args) {
		PartId id = next_part_id_;
		DgVertexId dgid{dynamic_graph_.add_vertex()};
		if (!parts_.template emplace<PartWrapper<P>>(
		        id, dgid, std::forward<Args>(args)...)) {
			// rollback
			dynamic_graph_.erase_vertex(dgid.value());
			return std::nullopt;
		}
		next_part_id_++;

		if constexpr (HasOnPartAddedHook) {
			if (hooks_) {
				hooks_->on_part_added(this->part_entry_at(id));
			}
		}

		return id;
	}

	// Returns nullopt if part not found
	template <class PK>
	    requires(PartKeys::template contains<PK>)
	std::optional<PartId> remove_part(const PK &key) {
		auto entry_opt = parts_.find(key);
		if (!entry_opt) {
			return std::nullopt;
		}
		PartEntry entry = *entry_opt;
		PartId pid = entry.template key<PartId>();

		std::optional<std::vector<std::tuple<ConnSegId, ConnSegRef>>>
		    removed_cs;
		if constexpr (HasOnDisconnectedHook) {
			if (hooks_) {
				removed_cs.emplace();
			}
		}

		std::optional<std::vector<ConnectionBundleKey>> removed_bundles;
		if constexpr (HasOnBundleRemovedHook) {
			if (hooks_) {
				removed_bundles.emplace();
			}
		}

		// Remove connections
		entry.visit([&]<PartLike P>(PartWrapper<P> &pw) {
			// Call disconnecting for all connection segments involving this part
			if constexpr (HasOnDisconnectingHook) {
				if (hooks_) {
					auto call_disconnecting = [this](ConnSegId csid) {
						ConnSegEntry cs_entry = conn_segs_.entry_of(csid);
						const auto &[stud_if_ref, hole_if_ref] =
						    cs_entry.template key<ConnSegRef>();
						const auto &[stud_pid, stud_ifid] = stud_if_ref;
						const auto &[hole_pid, hole_ifid] = hole_if_ref;
						ConnectionBundleKey key{stud_pid, hole_pid};
						ConnBundleEntry cb_entry = *conn_bundles_.find(key);
						hooks_->on_disconnecting(cs_entry, cb_entry);
					};
					for (ConnSegId csid : pw.incomings()) {
						call_disconnecting(csid);
					}
					for (ConnSegId csid : pw.outgoings()) {
						call_disconnecting(csid);
					}
				}
			}

			// Call bundle removing for all bundles involving this part
			if constexpr (HasOnBundleRemovingHook) {
				if (hooks_) {
					for (PartId npid : pw.neighbor_parts()) {
						ConnectionBundleKey key{pid, npid};
						ConnBundleEntry cb_entry = *conn_bundles_.find(key);
						hooks_->on_bundle_removing(cb_entry);
					}
				}
			}

			// Call part removing hook
			if constexpr (HasOnPartRemovingHook) {
				if (hooks_) {
					hooks_->on_part_removing(entry);
				}
			}

			for (ConnSegId csid : pw.incomings()) {
				// Delete from the other side
				// This is hole, so other side is stud
				ConnSegRef csref = conn_segs_.template key_of<ConnSegRef>(csid);
				const auto &[stud_if_ref, hole_if_ref] = csref;
				const auto &[stud_pid, stud_ifid] = stud_if_ref;
				parts_.visit(stud_pid, [&](auto &stud_pw) {
					stud_pw.outgoings().remove(csid);
				});
				conn_segs_.erase(csid);
				if (removed_cs) {
					removed_cs->emplace_back(csid, std::move(csref));
				}
			}
			for (ConnSegId csid : pw.outgoings()) {
				// Delete from the other side
				// This is stud, so other side is hole
				ConnSegRef csref = conn_segs_.template key_of<ConnSegRef>(csid);
				const auto &[stud_if_ref, hole_if_ref] = csref;
				const auto &[hole_pid, hole_ifid] = hole_if_ref;
				parts_.visit(hole_pid, [&](auto &hole_pw) {
					hole_pw.incomings().remove(csid);
				});
				conn_segs_.erase(csid);
				if (removed_cs) {
					removed_cs->emplace_back(csid, std::move(csref));
				}
			}
			for (PartId npid : pw.neighbor_parts()) {
				parts_.visit(
				    npid, [&](auto &npw) { npw.neighbor_parts().remove(pid); });
				conn_bundles_.erase({pid, npid});
				if (removed_bundles) {
					removed_bundles->emplace_back(pid, npid);
				}
			}
		});

		// Remove from dynamic graph
		DgVertexId dgid = entry.template key<DgVertexId>();
		dynamic_graph_.erase_vertex(dgid.value());

		// Finally remove the part itself
		parts_.erase(pid);
		// entry is now invalid

		// Call hooks
		if constexpr (HasOnDisconnectedHook) {
			if (removed_cs) {
				for (const auto &[csid, csref] : *removed_cs) {
					hooks_->on_disconnected(csid, csref);
				}
			}
		}
		if constexpr (HasOnBundleRemovedHook) {
			if (removed_bundles) {
				for (const auto &ep : *removed_bundles) {
					hooks_->on_bundle_removed(ep);
				}
			}
		}
		if constexpr (HasOnPartRemovedHook) {
			if (hooks_) {
				hooks_->on_part_removed(pid);
			}
		}

		return pid;
	}

	// Returns only AlreadyConnected, NoSuchEndpoint, IncompatibleInterfaces,
	// SelfConnectionDisallowed, NoOverlap, or InconsistentTransform.
	template <class... WrapperArgs>
	    requires std::constructible_from<ConnSegWrapper, WrapperArgs...>
	std::expected<PreparedConnection, ConnectError>
	prepare_connect(const InterfaceRef &stud_if, const InterfaceRef &hole_if,
	                WrapperArgs &&...wrapper_args) {
		ConnSegRef csref{stud_if, hole_if};
		if (conn_segs_.contains(csref)) {
			return std::unexpected{ConnectError::AlreadyConnected};
		}
		TopologyView<LegoGraph> view(*this);
		std::optional<InterfaceSpec> stud_spec =
		    view.find_interface_spec(stud_if);
		std::optional<InterfaceSpec> hole_spec =
		    view.find_interface_spec(hole_if);
		if (!stud_spec || !hole_spec) {
			return std::unexpected{ConnectError::NoSuchEndpoint};
		}
		if (!(stud_spec->type == InterfaceType::Stud &&
		      hole_spec->type == InterfaceType::Hole)) {
			return std::unexpected{ConnectError::IncompatibleInterfaces};
		}

		const auto &[stud_pid, stud_ifid] = stud_if;
		const auto &[hole_pid, hole_ifid] = hole_if;
		if (stud_pid == hole_pid) {
			return std::unexpected{ConnectError::SelfConnectionDisallowed};
		}

		ConnSegWrapper csw{std::forward<WrapperArgs>(wrapper_args)...};

		if (!csw.wrapped().compute_overlap(*stud_spec, *hole_spec).is_valid()) {
			return std::unexpected{ConnectError::NoOverlap};
		}

		Transformd new_transform = SE3d{}.project(
		    csw.wrapped().compute_transform(*stud_spec, *hole_spec));

		ConnectionBundleKey bundle_key{stud_pid, hole_pid};
		auto conn_bundle_it = conn_bundles_.find(bundle_key);
		bool bundle_exists = conn_bundle_it != conn_bundles_.end();
		if (bundle_exists) {
			auto &bundle = conn_bundle_it->second.wrapped();
			Transformd existent_direct_transform =
			    stud_pid < hole_pid ? bundle.T_a_b : bundle.T_b_a;
			if (!SE3d{}.almost_equal(existent_direct_transform,
			                         new_transform)) {
				return std::unexpected{ConnectError::InconsistentTransform};
			}
		}
		auto existent_transform =
		    view.lookup_topology_transform(stud_pid, hole_pid);
		if (existent_transform) {
			if (!SE3d{}.almost_equal(*existent_transform, new_transform)) {
				return std::unexpected{ConnectError::InconsistentTransform};
			}
		}

		return PreparedConnection{
		    this,
		    std::move(csw),
		    std::move(csref),
		    std::move(stud_spec.value()),
		    std::move(hole_spec.value()),
		    std::move(new_transform),
		    std::move(bundle_key),
		    bundle_exists,
		    existent_transform.has_value(),
		    next_conn_seg_id_,
		};
	}

	template <class... Args>
	    requires(sizeof...(Args) >= sizeof...(CSEKs) &&
	             type_list<Args...>::template take_front<
	                 sizeof...(CSEKs)>::template convertible_to<CSEKs...> &&
	             type_list<Args...>::template drop_front<
	                 sizeof...(CSEKs)>::template can_construct<ConnSegWrapper>)
	std::expected<ConnSegId, ConnectError> connect(const InterfaceRef &stud_if,
	                                               const InterfaceRef &hole_if,
	                                               Args &&...args) {
		using ArgsList = type_list<Args...>;
		auto prepared = select_invoke<
		    typename ArgsList::template drop_front_seq<sizeof...(CSEKs)>>(
		    [this, &stud_if,
		     &hole_if]<class... WrapperArgs>(WrapperArgs &&...wrapper_args) {
			    return this->prepare_connect(
			        stud_if, hole_if,
			        std::forward<WrapperArgs>(wrapper_args)...);
		    },
		    std::forward<Args>(args)...);
		if (!prepared) {
			return std::unexpected{prepared.error()};
		}
		return select_invoke<
		    typename ArgsList::template front_seq<sizeof...(CSEKs)>>(
		    [&prepared]<class... ExtraKeys>(ExtraKeys &&...extra_keys) {
			    return prepared->commit(std::forward<ExtraKeys>(extra_keys)...);
		    },
		    std::forward<Args>(args)...);
	}

	// Returns only NoSuchConnection.
	template <class ConnId>
	    requires(ConnSegKeys::template contains<ConnId>)
	std::expected<void, DisconnectError> disconnect(const ConnId &conn_id) {
		auto *cs_entry_ptr = conn_segs_.find(conn_id);
		if (!cs_entry_ptr) {
			return std::unexpected{DisconnectError::NoSuchConnection};
		}
		ConnSegEntry cs_entry = *cs_entry_ptr;
		ConnSegId csid = cs_entry.template key<ConnSegId>();
		ConnSegRef csref = cs_entry.template key<ConnSegRef>();

		const auto &[stud_if_ref, hole_if_ref] = csref;
		const auto &[stud_pid, stud_ifid] = stud_if_ref;
		const auto &[hole_pid, hole_ifid] = hole_if_ref;
		PartEntry stud_entry = this->part_entry_at(stud_pid);
		PartEntry hole_entry = this->part_entry_at(hole_pid);

		ConnectionBundleKey bundle_key{stud_pid, hole_pid};
		ConnBundleEntry cb_entry = *conn_bundles_.find(bundle_key);
		ConnectionBundle &bundle = cb_entry.second.wrapped();

		if constexpr (HasOnDisconnectingHook) {
			if (hooks_) {
				hooks_->on_disconnecting(cs_entry, cb_entry);
			}
		}

		bool part_disconnected = bundle.conn_seg_ids.size() == 1;
		if (part_disconnected) {
			if constexpr (HasOnBundleRemovingHook) {
				if (hooks_) {
					hooks_->on_bundle_removing(cb_entry);
				}
			}
		}

		bundle.conn_seg_ids.remove(csid);

		if (part_disconnected) {
			conn_bundles_.erase(bundle_key);
			auto stud_dgid = stud_entry.template key<DgVertexId>();
			auto hole_dgid = hole_entry.template key<DgVertexId>();
			dynamic_graph_.erase_edge(stud_dgid.value(), hole_dgid.value());
		}

		stud_entry.visit([&](auto &stud_pw) {
			stud_pw.outgoings().remove(csid);
			if (part_disconnected) {
				stud_pw.neighbor_parts().remove(hole_pid);
			}
		});

		hole_entry.visit([&](auto &hole_pw) {
			hole_pw.incomings().remove(csid);
			if (part_disconnected) {
				hole_pw.neighbor_parts().remove(stud_pid);
			}
		});

		conn_segs_.erase(csid);

		// Call hooks
		if constexpr (HasOnDisconnectedHook) {
			if (hooks_) {
				hooks_->on_disconnected(csid, csref);
			}
		}
		if constexpr (HasOnBundleRemovedHook) {
			if (hooks_ && part_disconnected) {
				hooks_->on_bundle_removed(bundle_key);
			}
		}
		return {};
	}

	Hooks *get_hooks() noexcept {
		return hooks_;
	}

	void set_hooks(Hooks *hooks) noexcept {
		hooks_ = hooks;
	}

  private:
	PartStore parts_;
	PartId next_part_id_ = 0;
	ConnSegStore conn_segs_;
	ConnSegId next_conn_seg_id_ = 0;
	ConnBundleStore conn_bundles_;
	Hooks *hooks_;
	DynamicGraph dynamic_graph_;
};

export template <class G>
    requires(!std::is_reference_v<G> && std::remove_cv_t<G>::IsLegoGraph)
class TopologyView<G> : public TopologyViewDefaults<TopologyView<G>> {
  public:
	using PartTypeList = typename G::PartTypeList;
	using WrappedPartList = typename G::WrappedPartList;
	using PartExtraKeys = typename G::PartExtraKeys;
	using PartKeys = typename G::PartKeys;
	using PartKeysHash = typename G::PartKeysHash;
	using PartKeysEq = typename G::PartKeysEq;
	using PartStore = typename G::PartStore;
	using PartEntry = typename G::PartEntry;
	using PartConstEntry = typename G::PartConstEntry;
	using WrappedConnSeg = typename G::WrappedConnSeg;
	using ConnSegExtraKeys = typename G::ConnSegExtraKeys;
	using ConnSegKeys = typename G::ConnSegKeys;
	using ConnSegKeysHash = typename G::ConnSegKeysHash;
	using ConnSegKeysEq = typename G::ConnSegKeysEq;
	using ConnSegStore = typename G::ConnSegStore;
	using ConnSegEntry = typename G::ConnSegEntry;
	using ConnSegConstEntry = typename G::ConnSegConstEntry;
	using WrappedConnBundle = typename G::WrappedConnBundle;
	using ConnBundleStore = typename G::ConnBundleStore;
	using ConnBundleEntry = typename G::ConnBundleEntry;
	using ConnBundleConstEntry = typename G::ConnBundleConstEntry;
	using DynamicGraph = typename G::DynamicGraph;

	explicit TopologyView(G &g) noexcept : g_{&g} {}

	const PartStore &parts() const noexcept {
		return g_->parts();
	}

	template <class Key>
	PartEntry part_entry_at(const Key &key) const
	    requires(!std::is_const_v<G> &&
	             PartKeys::template contains<std::remove_cvref_t<Key>>)
	{
		return g_->part_entry_at(key);
	}

	template <class Key>
	PartConstEntry part_entry_at(const Key &key) const
	    requires(std::is_const_v<G> &&
	             PartKeys::template contains<std::remove_cvref_t<Key>>)
	{
		return g_->part_entry_at(key);
	}

	const ConnSegStore &connection_segments() const noexcept {
		return g_->connection_segments();
	}

	template <class Key>
	WrappedConnSeg &connection_segment_at(const Key &key) const
	    requires(!std::is_const_v<G> &&
	             ConnSegKeys::template contains<std::remove_cvref_t<Key>>)
	{
		return g_->connection_segment_at(key);
	}

	template <class Key>
	const WrappedConnSeg &connection_segment_at(const Key &key) const
	    requires(std::is_const_v<G> &&
	             ConnSegKeys::template contains<std::remove_cvref_t<Key>>)
	{
		return g_->connection_segment_at(key);
	}

	template <class Key>
	ConnSegEntry connection_segment_entry_at(const Key &key) const
	    requires(!std::is_const_v<G> &&
	             ConnSegKeys::template contains<std::remove_cvref_t<Key>>)
	{
		return g_->connection_segment_entry_at(key);
	}

	template <class Key>
	ConnSegConstEntry connection_segment_entry_at(const Key &key) const
	    requires(std::is_const_v<G> &&
	             ConnSegKeys::template contains<std::remove_cvref_t<Key>>)
	{
		return g_->connection_segment_entry_at(key);
	}

	const ConnBundleStore &connection_bundles() const noexcept {
		return g_->connection_bundles();
	}

	WrappedConnBundle &
	connection_bundle_at(const ConnectionBundleKey &key) const
	    requires(!std::is_const_v<G>)
	{
		return g_->connection_bundle_at(key);
	}

	const WrappedConnBundle &
	connection_bundle_at(const ConnectionBundleKey &key) const
	    requires(std::is_const_v<G>)
	{
		return g_->connection_bundle_at(key);
	}

	std::expected<ConnSegId, ConnectError>
	connect(const InterfaceRef &stud_if, const InterfaceRef &hole_if,
	        const ConnectionSegment &conn_seg, AlignPolicy) const
	    requires(
	        !std::is_const_v<G> && ConnSegExtraKeys::size == 0 &&
	        std::constructible_from<WrappedConnSeg, const ConnectionSegment &>)
	{
		return g_->connect(stud_if, hole_if, conn_seg);
	}

	// Returns only NoSuchConnection.
	std::expected<void, DisconnectError> disconnect(ConnSegId csid) const
	    requires(!std::is_const_v<G>)
	{
		return g_->disconnect(csid);
	}

	// Returns only NoSuchPart.
	std::expected<void, ReleasePartError> release_part(PartId pid) const
	    requires(!std::is_const_v<G>)
	{
		if (!g_->remove_part(pid)) {
			return std::unexpected{ReleasePartError::NoSuchPart};
		}
		return {};
	}

  private:
	G *g_;

	const DynamicGraph &dynamic_graph_() const noexcept {
		return g_->dynamic_graph();
	}

	friend class TopologyViewDefaults<TopologyView>;
	friend class DefaultComponentView<TopologyView>;
	friend class PartProvisioner<TopologyView<G>, AllSelection>;
};

// Provision is available when the graph needs no caller-supplied part key and
// accepts the part value. Provisioning an embedded graph does not replace its
// outer owner's bookkeeping.
export template <class G>
    requires(!std::is_reference_v<G> && std::remove_cv_t<G>::IsLegoGraph &&
             !std::is_const_v<G>)
class PartProvisioner<TopologyView<G>, AllSelection> {
  public:
	PartProvisioner(const TopologyView<G> &view, AllSelection) noexcept
	    : g_{view.g_} {}

	template <class P>
	    requires(
	        G::PartExtraKeys::size == 0 &&
	        G::PartTypeList::template contains<std::remove_cvref_t<P>> &&
	        std::constructible_from<
	            typename G::WrappedPartList::template at<
	                G::PartTypeList::template index_of<std::remove_cvref_t<P>>>,
	            P>)
	std::expected<PartId, ProvisionPartError> provision_part(P &&part) const {
		std::optional<PartId> pid =
		    g_->template add_part<std::remove_cvref_t<P>>(
		        std::forward<P>(part));
		if (!pid) [[unlikely]] {
			throw std::logic_error(
			    "PartProvisioner::provision_part: graph insertion failed");
		}
		return *pid;
	}

  private:
	G *g_;
};

} // namespace bricksim
