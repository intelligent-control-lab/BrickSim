export module bricksim.usd.usd_graph;

import std;
import bricksim.core.parts;
import bricksim.core.topology_types;
import bricksim.core.connection_bundles;
import bricksim.core.connection_edit_capabilities;
import bricksim.core.env_capabilities;
import bricksim.core.part_edit_capabilities;
import bricksim.core.pose_capabilities;
import bricksim.core.topology_storage;
import bricksim.core.topology_graph;
import bricksim.core.topology_capabilities;
import bricksim.core.connections;
import bricksim.usd.allocator;
import bricksim.usd.author;
import bricksim.usd.parse;
import bricksim.usd.interface_colliders;
import bricksim.utils.conversions;
import bricksim.utils.metric_system;
import bricksim.usd.sdf_specs;
import bricksim.usd.sdf_path_map;
import bricksim.utils.transforms;
import bricksim.utils.type_list;
import bricksim.utils.unique_set;
import bricksim.usd.env_paths;
import bricksim.vendor;

namespace bricksim {

struct UsdConnEndpoint {
	pxr::SdfPath part_path;
	InterfaceId interface_id;

	bool operator==(const UsdConnEndpoint &) const = default;
};

struct UsdConnPayload {
	UsdConnEndpoint stud;
	UsdConnEndpoint hole;
	ConnectionSegment segment;

	// Stores one directly specified graph connection payload.
	UsdConnPayload(UsdConnEndpoint stud, UsdConnEndpoint hole,
	               ConnectionSegment segment)
	    : stud{std::move(stud)}, hole{std::move(hole)},
	      segment{std::move(segment)} {}

	// Consumes one successful composed-prim parse into stored graph state.
	explicit UsdConnPayload(ConnectionPrimParseResult &&parsed)
	    : stud{std::move(parsed.stud_path), parsed.stud_interface},
	      hole{std::move(parsed.hole_path), parsed.hole_interface},
	      segment{std::move(parsed.conn_seg)} {}

	bool operator==(const UsdConnPayload &) const = default;
};

struct UsdPartRecord {
	std::optional<PartId> pid;
	OrderedVecSet<pxr::SdfPath> unrealized_connections;
};

struct UsdConnRecord {
	std::optional<ConnSegId> csid;
	UsdConnPayload payload;
};

// Returns whether a composed prim has the same active, loaded, defined, and
// non-abstract eligibility used by default USD traversal.
bool is_projection_eligible(const pxr::UsdPrim &prim) {
	return prim && prim.IsActive() && prim.IsLoaded() && prim.IsDefined() &&
	       !prim.IsAbstract();
}

// Reads the default-time transform from `prim` into `ancestor` as rigid
// {}^ancestor T_prim in SI meters. USD matrices use row-vector composition and
// stage-unit translation. Every local xform is checked independently so scale
// or shear cannot be hidden by a cancelling descendant transform.
std::optional<Transformd>
try_compute_rigid_relative_transform(const pxr::UsdPrim &prim,
                                     const pxr::UsdPrim &ancestor,
                                     const MetricSystem &metrics) {
	constexpr double tolerance = 1e-6;
	pxr::GfMatrix4d relative{1.0};
	pxr::UsdPrim current = prim;
	for (; current && current != ancestor; current = current.GetParent()) {
		pxr::UsdGeomXformable xformable{current};
		if (!xformable) {
			continue;
		}

		pxr::GfMatrix4d local{1.0};
		bool resets_xform_stack = false;
		if (!xformable.GetLocalTransformation(&local, &resets_xform_stack,
		                                      pxr::UsdTimeCode::Default()) ||
		    resets_xform_stack) {
			return std::nullopt;
		}
		const std::span<const double, 16> local_values{local.data(), 16};
		Transformd local_rigid = SE3d{}.project(as<Transformd>(local));
		pxr::GfMatrix4d reconstructed =
		    as<pxr::GfTransform>(local_rigid.first, local_rigid.second)
		        .GetMatrix();
		const std::span<const double, 16> reconstructed_values{
		    reconstructed.data(), 16};
		for (std::size_t i = 0; i < local_values.size(); ++i) {
			double error = std::abs(local_values[i] - reconstructed_values[i]);
			if (!(error <= tolerance)) {
				return std::nullopt;
			}
		}
		relative *= local;
	}
	if (current != ancestor) {
		return std::nullopt;
	}
	return metrics.to_m(SE3d{}.project(as<Transformd>(relative)));
}

// Projects independent part and connection roots. Caller-owned Sdf change
// blocks may combine graph calls, but raw edits to metrics, environment or
// transform ancestry, or affected graph objects must reach the graph through a
// completed notice before dependent graph calls. Nesting one recognized
// graph-object root beneath another is unsupported.
//
// Graph authoring supports ordinary local session/root sublayers. The current
// edit target must be a local layer with no stronger same-path spec; composition
// arcs, layer muting, and reordered or expression-based sublayers are
// unsupported.
//
// For each authored part type, its author and matching parser must round-trip
// the supplied part value and returned collider locators in the same order. A
// newly authored part root must compose to a rigid identity transform at
// default time without resetting the xform stack; use set_part_pose() for
// placement. These requirements preserve immediate projection, including
// within a caller-owned SdfChangeBlock.
export template <class Parts, class PartAuthors, class PartParsers,
                 class Hooks = NoHooks>
class UsdGraph;

export template <PartLike P> struct UsdPartWrapper : SimplePartWrapper<P> {
	template <class... Args>
	explicit UsdPartWrapper(std::vector<InterfaceColliderPair> colliders,
	                        Transformd T_env_parent, Transformd T_parent_part,
	                        Args &&...args)
	    : SimplePartWrapper<P>(std::forward<Args>(args)...),
	      colliders_{std::move(colliders)},
	      T_env_parent_{std::move(T_env_parent)},
	      T_parent_part_{std::move(T_parent_part)} {}

	std::span<const InterfaceColliderPair> colliders() const {
		return colliders_;
	}

  private:
	std::vector<InterfaceColliderPair> colliders_;
	Transformd T_env_parent_;
	Transformd T_parent_part_;

	template <class, class, class, class> friend class UsdGraph;
};

template <class T> using PartTypeOf = T::PartType;

export template <class... Ps, class... PAs, class... PPs, class Hooks>
class UsdGraph<type_list<Ps...>, type_list<PAs...>, type_list<PPs...>, Hooks> {
  public:
	static constexpr bool IsUsdGraph = true;

	using PartTypes = type_list<Ps...>;
	using PartAuthorList = type_list<PAs...>;
	using PartParserList = type_list<PPs...>;
	static_assert((PartAuthor<PAs> && ...),
	              "UsdGraph: all PAs... must satisfy PartAuthor concept");
	using AuthoredPartTypes = PartAuthorList::template map<PartTypeOf>;
	static_assert(AuthoredPartTypes::unique,
	              "UsdGraph: all PAs... must have unique PartType");
	static_assert((PartParser<PPs> && ...),
	              "UsdGraph: all PPs... must satisfy PartParser concept");
	using ParsedPartTypes = PartParserList::template map<PartTypeOf>;
	static_assert(ParsedPartTypes::unique,
	              "UsdGraph: all PPs... must have unique PartType");
	static_assert(AuthoredPartTypes::template is_subset_of<PartTypes>,
	              "UsdGraph: authored part types must belong to Parts");
	static_assert(ParsedPartTypes::template is_subset_of<PartTypes>,
	              "UsdGraph: parsed part types must belong to Parts");
	static_assert(AuthoredPartTypes::template is_subset_of<ParsedPartTypes>,
	              "UsdGraph: every authored part type requires a parser");

	using TopologyGraph =
	    LegoGraph<type_list<Ps...>, UsdPartWrapper, type_list<pxr::SdfPath>,
	              type_list<pxr::SdfPath::Hash>, type_list<std::equal_to<>>,
	              SimpleWrapper<ConnectionSegment>, type_list<pxr::SdfPath>,
	              type_list<pxr::SdfPath::Hash>, type_list<std::equal_to<>>,
	              SimpleWrapper<ConnectionBundle>, Hooks>;

	static constexpr bool HasOnPartAddedHook =
	    TopologyGraph::HasOnPartAddedHook;
	static constexpr bool HasOnPartRemovingHook =
	    TopologyGraph::HasOnPartRemovingHook;
	static constexpr bool HasOnBundleCreatedHook =
	    TopologyGraph::HasOnBundleCreatedHook;
	static constexpr bool HasOnBundleRemovingHook =
	    TopologyGraph::HasOnBundleRemovingHook;
	static constexpr bool HasOnConnectedHook =
	    TopologyGraph::HasOnConnectedHook;
	static constexpr bool HasOnDisconnectingHook =
	    TopologyGraph::HasOnDisconnectingHook;

	template <PartLike P>
	    requires AuthoredPartTypes::template
	contains<P> using PartAuthorFor =
	    PartAuthorList::template at<AuthoredPartTypes::template index_of<P>>;

	explicit UsdGraph(pxr::UsdStageRefPtr stage)
	    : stage_{std::move(stage)}, allocator_{stage_}, metrics_{stage_},
	      notice_sink_{this} {
		initialize_from_stage();
		notice_sink_.connect();
	}

	UsdGraph(const UsdGraph &) = delete;
	UsdGraph &operator=(const UsdGraph &) = delete;
	UsdGraph(UsdGraph &&) = delete;
	UsdGraph &operator=(UsdGraph &&) = delete;

	pxr::UsdStageRefPtr stage() const {
		return stage_;
	}

	const TopologyGraph &topology() const {
		return topology_;
	}

	LegoAllocator &allocator() noexcept {
		return allocator_;
	}

	// Returns endpoint paths retained only by unrealized connection records.
	std::vector<pxr::SdfPath> unresolved_endpoint_paths() const {
		std::vector<pxr::SdfPath> paths;
		for (const auto &[path, record] : part_records_) {
			if (!record.pid) {
				paths.push_back(path);
			}
		}
		return paths;
	}

	// Returns paths of parsed connections without topology IDs.
	std::vector<pxr::SdfPath> unrealized_connection_paths() const {
		std::vector<pxr::SdfPath> paths;
		for (const auto &[path, record] : conn_records_) {
			if (!record.csid) {
				paths.push_back(path);
			}
		}
		return paths;
	}

	Hooks *get_hooks() noexcept {
		return topology_.get_hooks();
	}

	// Hooks observe LegoGraph's topology transition phases. They may inspect their
	// callback arguments and topology state for that phase, but must not query
	// record-backed UsdGraph state, reenter this graph, query downstream Usd state,
	// or throw.
	void set_hooks(Hooks *hooks) noexcept {
		topology_.set_hooks(hooks);
	}

	// Authors and immediately projects one managed part at identity
	// environment-local pose.
	template <PartLike P>
	    requires AuthoredPartTypes::template
	contains<P> std::optional<PartId> add_part(EnvId env_id, P part) {
		if (!env_records_.contains(env_id)) {
			return std::nullopt;
		}

		pxr::SdfChangeBlock _changes;
		auto [path, colliders] =
		    allocator_.template allocate_part_managed<PartAuthorFor<P>>(env_id,
		                                                                part);
		UsdPartRecord &record = part_records_[path];
		if (record.pid) {
			throw std::logic_error(
			    "UsdGraph::add_part: generated path already exists");
		}

		std::optional<PartId> pid = topology_.template add_part<P>(
		    path, std::move(colliders), SE3d{}.identity(), SE3d{}.identity(),
		    std::move(part));
		if (!pid) {
			throw std::logic_error(
			    "UsdGraph::add_part: topology insertion failed");
		}

		record.pid = *pid;
		OrderedVecSet<pxr::SdfPath> connection_paths =
		    record.unrealized_connections;
		for (const pxr::SdfPath &conn_path : connection_paths) {
			UsdConnRecord &conn_record = conn_records_.at(conn_path);
			const UsdConnPayload &payload = conn_record.payload;
			std::optional<EnvId> conn_env = env_id_from_path(conn_path);
			if (!conn_env ||
			    env_id_from_path(payload.stud.part_path) != conn_env ||
			    env_id_from_path(payload.hole.part_path) != conn_env) {
				continue;
			}

			UsdPartRecord &stud_part = part_records_.at(payload.stud.part_path);
			UsdPartRecord &hole_part = part_records_.at(payload.hole.part_path);
			if (!stud_part.pid || !hole_part.pid) {
				continue;
			}

			InterfaceRef stud_ref{*stud_part.pid, payload.stud.interface_id};
			InterfaceRef hole_ref{*hole_part.pid, payload.hole.interface_id};
			auto prepared =
			    topology_.prepare_connect(stud_ref, hole_ref, payload.segment);
			if (!prepared) {
				if (prepared.error() == ConnectError::AlreadyConnected ||
				    prepared.error() == ConnectError::InconsistentTransform) {
					conns_blocked_by_topo_.insert(conn_path);
				}
				continue;
			}

			conn_record.csid = prepared->commit(conn_path).value();
			stud_part.unrealized_connections.remove(conn_path);
			hole_part.unrealized_connections.remove(conn_path);
		}
		return pid;
	}

	// Removes one realized managed part. Managed incident connections are
	// deallocated; unmanaged incident connections remain unrealized.
	bool remove_part(PartId pid) {
		const pxr::SdfPath *path_ptr =
		    topology_.parts().template find_key<pxr::SdfPath>(pid);
		if (!path_ptr) {
			return false;
		}
		pxr::SdfPath path = *path_ptr;
		pxr::SdfChangeBlock _changes;
		if (!allocator_.deallocate_managed_part(path)) {
			return false;
		}

		UsdPartRecord &part_record = part_records_.at(path);
		if (part_record.pid != pid) {
			throw std::logic_error(
			    "UsdGraph::remove_part: part record does not match topology");
		}
		std::set<pxr::SdfPath> incident_connections{
		    part_record.unrealized_connections.begin(),
		    part_record.unrealized_connections.end()};
		topology_.parts().visit(pid, [&](const auto &wrapper) {
			for (ConnSegId csid : wrapper.incomings()) {
				incident_connections.insert(
				    topology_.connection_segments()
				        .template key_of<pxr::SdfPath>(csid));
			}
			for (ConnSegId csid : wrapper.outgoings()) {
				incident_connections.insert(
				    topology_.connection_segments()
				        .template key_of<pxr::SdfPath>(csid));
			}
		});

		if (!topology_.remove_part(pid)) {
			throw std::logic_error(
			    "UsdGraph::remove_part: topology part is absent");
		}
		part_record.pid.reset();

		for (const pxr::SdfPath &conn_path : incident_connections) {
			auto conn_it = conn_records_.find(conn_path);
			if (conn_it == conn_records_.end()) {
				throw std::logic_error(
				    "UsdGraph::remove_part: connection record is absent");
			}
			bool was_realized = conn_it->second.csid.has_value();
			const UsdConnPayload &payload = conn_it->second.payload;
			conns_blocked_by_topo_.erase(conn_path);
			if (allocator_.deallocate_managed_conn(conn_path)) {
				if (!was_realized) {
					for (const pxr::SdfPath *endpoint_path :
					     {&payload.stud.part_path, &payload.hole.part_path}) {
						auto endpoint = part_records_.find(*endpoint_path);
						if (endpoint == part_records_.end()) {
							continue;
						}
						endpoint->second.unrealized_connections.remove(
						    conn_path);
						if (*endpoint_path != path && !endpoint->second.pid &&
						    endpoint->second.unrealized_connections.empty()) {
							part_records_.erase(endpoint);
						}
					}
				}
				conn_records_.erase(conn_it);
			} else {
				if (was_realized) {
					conn_it->second.csid.reset();
					part_records_.at(payload.stud.part_path)
					    .unrealized_connections.add(conn_path);
					part_records_.at(payload.hole.part_path)
					    .unrealized_connections.add(conn_path);
				}
			}
		}

		auto removed_part = part_records_.find(path);
		if (removed_part != part_records_.end() && !removed_part->second.pid &&
		    removed_part->second.unrealized_connections.empty()) {
			part_records_.erase(removed_part);
		}
		return true;
	}

  private:
	class UsdNoticeSink : public pxr::TfWeakBase {
	  public:
		explicit UsdNoticeSink(UsdGraph *owner) : owner_{owner} {}

		~UsdNoticeSink() {
			if (objects_key_) {
				pxr::TfNotice::Revoke(objects_key_);
			}
		}
		UsdNoticeSink(const UsdNoticeSink &) = delete;
		UsdNoticeSink &operator=(const UsdNoticeSink &) = delete;
		UsdNoticeSink(UsdNoticeSink &&) = delete;
		UsdNoticeSink &operator=(UsdNoticeSink &&) = delete;

		// Registers only after the owner's initial projection is coherent.
		void connect() {
			pxr::TfWeakPtr<UsdNoticeSink> weak_this =
			    pxr::TfCreateWeakPtr(this);
			objects_key_ = pxr::TfNotice::Register(
			    weak_this, &UsdNoticeSink::on_objects_changed, owner_->stage_);
		}

		void on_objects_changed(
		    const pxr::UsdNotice::ObjectsChanged &notice,
		    [[maybe_unused]] const pxr::UsdStageWeakPtr &sender) {
			owner_->sync_from_notice(notice.GetResyncedPaths(),
			                         notice.GetChangedInfoOnlyPaths());
		}

	  private:
		UsdGraph *owner_;
		pxr::TfNotice::Key objects_key_;
	};

	pxr::UsdStageRefPtr stage_;
	TopologyGraph topology_;
	LegoAllocator allocator_;

	MetricSystem metrics_;
	std::unordered_map<EnvId, Transformd> env_records_;
	std::map<pxr::SdfPath, UsdPartRecord> part_records_;
	std::map<pxr::SdfPath, UsdConnRecord> conn_records_;
	std::set<pxr::SdfPath> conns_blocked_by_topo_;

	// Declared last so notice revocation precedes callback-state destruction.
	UsdNoticeSink notice_sink_;

	friend class TopologyView<UsdGraph>;
	friend class TopologyView<const UsdGraph>;

	// Builds the empty topology projection from the composed stage before
	// notice registration: environments, parts, then connections.
	void initialize_from_stage() {
		pxr::UsdPrim world_prim = stage_->GetPrimAtPath(WorldPath);
		if (is_projection_eligible(world_prim)) {
			env_records_.emplace(RootEnvId, SE3d{}.identity());
			pxr::UsdPrim env_roots_prim = stage_->GetPrimAtPath(EnvRootsPath);
			if (is_projection_eligible(env_roots_prim)) {
				for (const pxr::UsdPrim &env_prim :
				     env_roots_prim.GetChildren()) {
					std::optional<EnvId> env_id =
					    env_id_from_path(env_prim.GetPath());
					if (!env_id ||
					    env_prim.GetPath() != path_for_env(*env_id)) {
						continue;
					}
					if (auto T_world_env = try_compute_rigid_relative_transform(
					        env_prim, world_prim, metrics_)) {
						env_records_.emplace(*env_id, std::move(*T_world_env));
					}
				}
			}
		}

		for (const pxr::UsdPrim &prim : stage_->Traverse()) {
			const pxr::SdfPath &part_path = prim.GetPath();
			std::optional<EnvId> env_id = env_id_from_path(part_path);
			if (env_id && env_records_.contains(*env_id) &&
			    part_path != path_for_env(*env_id)) {
				(void)([&]<PartParser PP>(PP parser) -> bool {
					auto result = parser(prim);
					if (!result) {
						return false;
					}

					pxr::UsdPrim env_prim =
					    stage_->GetPrimAtPath(path_for_env(*env_id));
					pxr::UsdPrim parent_prim = prim.GetParent();
					std::optional<Transformd> T_env_parent =
					    try_compute_rigid_relative_transform(
					        parent_prim, env_prim, metrics_);
					std::optional<Transformd> T_parent_part =
					    try_compute_rigid_relative_transform(prim, parent_prim,
					                                         metrics_);
					if (!T_env_parent || !T_parent_part) {
						return true;
					}

					using P = typename PP::PartType;
					auto [part, colliders] = std::move(*result);
					std::optional<PartId> pid = topology_.template add_part<P>(
					    part_path, std::move(colliders), *T_env_parent,
					    *T_parent_part, std::move(part));
					if (!pid) {
						throw std::logic_error(
						    "UsdGraph: initial part insertion failed");
					}
					part_records_[part_path].pid = *pid;
					return true;
				}(PPs{}) || ...);
			}

			auto parsed = parse_connection_prim(prim);
			if (!parsed) {
				continue;
			}
			pxr::SdfPath conn_path = prim.GetPath();
			auto conn_it =
			    conn_records_
			        .emplace(conn_path,
			                 UsdConnRecord{
			                     .csid = std::nullopt,
			                     .payload = UsdConnPayload{std::move(*parsed)}})
			        .first;
			const UsdConnPayload &payload = conn_it->second.payload;
			part_records_[payload.stud.part_path].unrealized_connections.add(
			    conn_path);
			part_records_[payload.hole.part_path].unrealized_connections.add(
			    conn_path);
		}

		for (auto &[conn_path, conn_record] : conn_records_) {
			const UsdConnPayload &payload = conn_record.payload;
			std::optional<EnvId> conn_env = env_id_from_path(conn_path);
			if (!conn_env ||
			    env_id_from_path(payload.stud.part_path) != conn_env ||
			    env_id_from_path(payload.hole.part_path) != conn_env) {
				continue;
			}
			UsdPartRecord &stud_part = part_records_.at(payload.stud.part_path);
			UsdPartRecord &hole_part = part_records_.at(payload.hole.part_path);
			if (!stud_part.pid || !hole_part.pid) {
				continue;
			}

			InterfaceRef stud_ref{*stud_part.pid, payload.stud.interface_id};
			InterfaceRef hole_ref{*hole_part.pid, payload.hole.interface_id};
			auto prepared =
			    topology_.prepare_connect(stud_ref, hole_ref, payload.segment);
			if (!prepared) {
				if (prepared.error() == ConnectError::AlreadyConnected ||
				    prepared.error() == ConnectError::InconsistentTransform) {
					conns_blocked_by_topo_.insert(conn_path);
				}
				continue;
			}

			conn_record.csid = prepared->commit(conn_path).value();
			stud_part.unrealized_connections.remove(conn_path);
			hole_part.unrealized_connections.remove(conn_path);
		}
	}

	// Applies one composed-stage notice in metric/environment, part,
	// connection-record, and final topology-connection order.
	void sync_from_notice(
	    pxr::UsdNotice::ObjectsChanged::PathRange resynced_paths,
	    pxr::UsdNotice::ObjectsChanged::PathRange changed_info_only_paths) {
		pxr::SdfPathVector resync_roots;
		std::set<pxr::SdfPath> changed_paths;
		for (const pxr::SdfPath &path : resynced_paths) {
			resync_roots.push_back(path.GetPrimPath());
		}
		for (const pxr::SdfPath &path : changed_info_only_paths) {
			changed_paths.insert(path.GetPrimPath());
		}
		pxr::SdfPath::RemoveDescendentPaths(&resync_roots);

		std::set<pxr::SdfPath> notice_paths{resync_roots.begin(),
		                                    resync_roots.end()};
		notice_paths.insert_range(changed_paths);

		MetricSystem next_metrics{stage_};
		bool metrics_changed = next_metrics.mpu() != metrics_.mpu();
		metrics_ = std::move(next_metrics);

		bool sync_all_environments = metrics_changed;
		std::set<EnvId> environment_candidates;
		for (const pxr::SdfPath &path : notice_paths) {
			if (path == pxr::SdfPath::AbsoluteRootPath() || path == WorldPath ||
			    path == EnvRootsPath) {
				sync_all_environments = true;
			} else if (std::optional<EnvId> env_id = env_id_from_path(path);
			           env_id && path == path_for_env(*env_id)) {
				environment_candidates.insert(*env_id);
			}
		}
		if (sync_all_environments) {
			environment_candidates.insert(RootEnvId);
			for (const auto &entry : env_records_) {
				environment_candidates.insert(entry.first);
			}
			pxr::UsdPrim env_roots_prim = stage_->GetPrimAtPath(EnvRootsPath);
			if (is_projection_eligible(env_roots_prim)) {
				for (const pxr::UsdPrim &env_prim :
				     env_roots_prim.GetChildren()) {
					std::optional<EnvId> env_id =
					    env_id_from_path(env_prim.GetPath());
					if (env_id && env_prim.GetPath() == path_for_env(*env_id)) {
						environment_candidates.insert(*env_id);
					}
				}
			}
		}

		std::set<EnvId> environments_with_presence_changes;
		pxr::UsdPrim world_prim = stage_->GetPrimAtPath(WorldPath);
		bool world_is_eligible = is_projection_eligible(world_prim);
		for (EnvId env_id : environment_candidates) {
			bool existed = env_records_.contains(env_id);
			std::optional<Transformd> observed;
			if (env_id == RootEnvId) {
				if (world_is_eligible) {
					observed = SE3d{}.identity();
				}
			} else if (world_is_eligible) {
				pxr::UsdPrim env_prim =
				    stage_->GetPrimAtPath(path_for_env(env_id));
				if (is_projection_eligible(env_prim)) {
					if (auto T_world_env = try_compute_rigid_relative_transform(
					        env_prim, world_prim, metrics_)) {
						observed = std::move(*T_world_env);
					}
				}
			}

			bool is_present = observed.has_value();
			if (observed) {
				env_records_.insert_or_assign(env_id, std::move(*observed));
			} else {
				env_records_.erase(env_id);
			}
			if (existed != is_present) {
				environments_with_presence_changes.insert(env_id);
			}
		}

		pxr::SdfPathVector part_roots;
		if (metrics_changed) {
			part_roots.push_back(WorldPath);
		}
		for (EnvId env_id : environments_with_presence_changes) {
			part_roots.push_back(path_for_env(env_id));
		}
		for (const pxr::SdfPath &path : resync_roots) {
			if (path == pxr::SdfPath::AbsoluteRootPath()) {
				part_roots.push_back(WorldPath);
			} else if (path.HasPrefix(WorldPath)) {
				part_roots.push_back(path);
			}
		}
		for (const pxr::SdfPath &path : changed_paths) {
			if (path == pxr::SdfPath::AbsoluteRootPath()) {
				part_roots.push_back(WorldPath);
				continue;
			}
			std::optional<EnvId> env_id = env_id_from_path(path);
			bool is_environment_root = env_id && path == path_for_env(*env_id);
			if (path.HasPrefix(WorldPath) && path != EnvRootsPath &&
			    !is_environment_root) {
				part_roots.push_back(path);
			}
		}
		pxr::SdfPath::RemoveDescendentPaths(&part_roots);

		std::set<pxr::SdfPath> part_paths;
		for (const pxr::SdfPath &root : part_roots) {
			for (const auto &[path, record] :
			     subtree_range(part_records_, root)) {
				if (record.pid) {
					part_paths.insert(path);
				}
			}
			pxr::UsdPrim root_prim = stage_->GetPrimAtPath(root);
			if (is_projection_eligible(root_prim)) {
				for (const pxr::UsdPrim &prim : pxr::UsdPrimRange{root_prim}) {
					part_paths.insert(prim.GetPath());
				}
			}
		}

		std::set<pxr::SdfPath> connection_candidates;

		// Removes one realized part from topology and converts its realized
		// incident connections into endpoint-indexed unrealized records.
		auto remove_part_from_topology = [&](const pxr::SdfPath &part_path) {
			auto part_it = part_records_.find(part_path);
			if (part_it == part_records_.end() || !part_it->second.pid) {
				return;
			}

			PartId pid = *part_it->second.pid;
			std::vector<pxr::SdfPath> realized_connections;
			topology_.parts().visit(pid, [&](const auto &wrapper) {
				for (ConnSegId csid : wrapper.incomings()) {
					realized_connections.push_back(
					    topology_.connection_segments()
					        .template key_of<pxr::SdfPath>(csid));
				}
				for (ConnSegId csid : wrapper.outgoings()) {
					realized_connections.push_back(
					    topology_.connection_segments()
					        .template key_of<pxr::SdfPath>(csid));
				}
			});
			if (!topology_.remove_part(pid)) {
				throw std::logic_error("UsdGraph: notice part removal failed");
			}
			part_it->second.pid.reset();
			for (const pxr::SdfPath &conn_path : realized_connections) {
				UsdConnRecord &conn_record = conn_records_.at(conn_path);
				conn_record.csid.reset();
				part_records_.at(conn_record.payload.stud.part_path)
				    .unrealized_connections.add(conn_path);
				part_records_.at(conn_record.payload.hole.part_path)
				    .unrealized_connections.add(conn_path);
			}
		};

		// Synchronizes one named possible part path without inspecting its
		// ancestors; unchanged identity preserves the topology part ID.
		auto sync_part_from_stage = [&](const pxr::SdfPath &part_path) {
			pxr::UsdPrim prim = stage_->GetPrimAtPath(part_path);
			bool projected = false;
			if (is_projection_eligible(prim)) {
				std::optional<EnvId> env_id = env_id_from_path(part_path);
				if (env_id && env_records_.contains(*env_id) &&
				    part_path != path_for_env(*env_id)) {
					(void)([&]<PartParser PP>(PP parser) -> bool {
						auto result = parser(prim);
						if (!result) {
							return false;
						}

						pxr::UsdPrim env_prim =
						    stage_->GetPrimAtPath(path_for_env(*env_id));
						pxr::UsdPrim parent_prim = prim.GetParent();
						std::optional<Transformd> T_env_parent =
						    try_compute_rigid_relative_transform(
						        parent_prim, env_prim, metrics_);
						std::optional<Transformd> T_parent_part =
						    try_compute_rigid_relative_transform(
						        prim, parent_prim, metrics_);
						if (!T_env_parent || !T_parent_part) {
							return true;
						}

						using P = typename PP::PartType;
						auto [part, colliders] = std::move(*result);
						auto part_it = part_records_.find(part_path);
						if (part_it != part_records_.end() &&
						    part_it->second.pid) {
							auto entry =
							    topology_.part_entry_at(*part_it->second.pid);
							if (entry.template is<UsdPartWrapper<P>>()) {
								auto &wrapper =
								    entry.template value<UsdPartWrapper<P>>();
								if (wrapper.wrapped() == part &&
								    wrapper.colliders_ == colliders) {
									wrapper.T_env_parent_ = *T_env_parent;
									wrapper.T_parent_part_ = *T_parent_part;
									projected = true;
									return true;
								}
							}
							remove_part_from_topology(part_path);
						}

						UsdPartRecord &record = part_records_[part_path];
						std::optional<PartId> pid =
						    topology_.template add_part<P>(
						        part_path, std::move(colliders),
						        std::move(*T_env_parent),
						        std::move(*T_parent_part), std::move(part));
						if (!pid) {
							throw std::logic_error(
							    "UsdGraph: notice part insertion failed");
						}
						record.pid = *pid;
						connection_candidates.insert_range(
						    record.unrealized_connections);
						projected = true;
						return true;
					}(PPs{}) || ...);
				}
			}

			if (!projected) {
				remove_part_from_topology(part_path);
				auto part_it = part_records_.find(part_path);
				if (part_it != part_records_.end() && !part_it->second.pid &&
				    part_it->second.unrealized_connections.empty()) {
					part_records_.erase(part_it);
				}
			}
		};

		for (const pxr::SdfPath &part_path : part_paths) {
			sync_part_from_stage(part_path);
		}

		std::map<pxr::SdfPath, std::optional<UsdConnPayload>>
		    connection_observations;
		for (const pxr::SdfPath &root : resync_roots) {
			if (root == pxr::SdfPath::AbsoluteRootPath()) {
				for (const auto &entry : conn_records_) {
					connection_observations.try_emplace(entry.first,
					                                    std::nullopt);
				}
				for (const pxr::UsdPrim &prim : stage_->Traverse()) {
					auto parsed = parse_connection_prim(prim);
					if (!parsed) {
						continue;
					}
					connection_observations.insert_or_assign(
					    prim.GetPath(), UsdConnPayload{std::move(*parsed)});
				}
				continue;
			}

			for (const auto &entry : subtree_range(conn_records_, root)) {
				connection_observations.try_emplace(entry.first, std::nullopt);
			}
			pxr::UsdPrim root_prim = stage_->GetPrimAtPath(root);
			if (!is_projection_eligible(root_prim)) {
				continue;
			}
			for (const pxr::UsdPrim &prim : pxr::UsdPrimRange{root_prim}) {
				auto parsed = parse_connection_prim(prim);
				if (!parsed) {
					continue;
				}
				connection_observations.insert_or_assign(
				    prim.GetPath(), UsdConnPayload{std::move(*parsed)});
			}
		}

		for (const pxr::SdfPath &path : changed_paths) {
			bool covered = std::ranges::any_of(
			    resync_roots,
			    [&](const pxr::SdfPath &root) { return path.HasPrefix(root); });
			if (covered) {
				continue;
			}
			pxr::UsdPrim prim = stage_->GetPrimAtPath(path);
			std::optional<ConnectionPrimParseResult> parsed;
			if (is_projection_eligible(prim)) {
				parsed = parse_connection_prim(prim);
			}
			if (parsed) {
				connection_observations.insert_or_assign(
				    path, UsdConnPayload{std::move(*parsed)});
			} else if (conn_records_.contains(path)) {
				connection_observations.try_emplace(path, std::nullopt);
			}
		}

		for (auto &[conn_path, observed] : connection_observations) {
			auto current = conn_records_.find(conn_path);
			if (current == conn_records_.end()) {
				if (!observed) {
					continue;
				}
				auto inserted = conn_records_.emplace(
				    conn_path, UsdConnRecord{.csid = std::nullopt,
				                             .payload = std::move(*observed)});
				const UsdConnPayload &payload = inserted.first->second.payload;
				part_records_[payload.stud.part_path]
				    .unrealized_connections.add(conn_path);
				part_records_[payload.hole.part_path]
				    .unrealized_connections.add(conn_path);
				connection_candidates.insert(conn_path);
				continue;
			}
			if (observed && current->second.payload == *observed) {
				continue;
			}

			const UsdConnPayload &old_payload = current->second.payload;
			bool was_realized = current->second.csid.has_value();
			bool endpoints_changed =
			    !observed ||
			    old_payload.stud.part_path != observed->stud.part_path ||
			    old_payload.hole.part_path != observed->hole.part_path;
			if (was_realized) {
				if (!topology_.disconnect(*current->second.csid)) {
					throw std::logic_error(
					    "UsdGraph: notice connection removal failed");
				}
			} else if (endpoints_changed) {
				for (const pxr::SdfPath *endpoint_path :
				     {&old_payload.stud.part_path,
				      &old_payload.hole.part_path}) {
					auto endpoint = part_records_.find(*endpoint_path);
					if (endpoint == part_records_.end()) {
						continue;
					}
					endpoint->second.unrealized_connections.remove(conn_path);
					if (!endpoint->second.pid &&
					    endpoint->second.unrealized_connections.empty()) {
						part_records_.erase(endpoint);
					}
				}
			}

			if (!observed) {
				conn_records_.erase(current);
				continue;
			}

			current->second.csid.reset();
			current->second.payload = std::move(*observed);
			if (was_realized || endpoints_changed) {
				part_records_[current->second.payload.stud.part_path]
				    .unrealized_connections.add(conn_path);
				part_records_[current->second.payload.hole.part_path]
				    .unrealized_connections.add(conn_path);
			}
			connection_candidates.insert(conn_path);
		}

		connection_candidates.insert_range(conns_blocked_by_topo_);
		conns_blocked_by_topo_.clear();
		for (const pxr::SdfPath &conn_path : connection_candidates) {
			auto conn_it = conn_records_.find(conn_path);
			if (conn_it == conn_records_.end()) {
				continue;
			}

			const UsdConnPayload &payload = conn_it->second.payload;
			std::optional<EnvId> conn_env = env_id_from_path(conn_path);
			if (!conn_env ||
			    env_id_from_path(payload.stud.part_path) != conn_env ||
			    env_id_from_path(payload.hole.part_path) != conn_env) {
				continue;
			}
			UsdPartRecord &stud_part = part_records_.at(payload.stud.part_path);
			UsdPartRecord &hole_part = part_records_.at(payload.hole.part_path);
			if (!stud_part.pid || !hole_part.pid) {
				continue;
			}

			InterfaceRef stud_ref{*stud_part.pid, payload.stud.interface_id};
			InterfaceRef hole_ref{*hole_part.pid, payload.hole.interface_id};
			auto prepared =
			    topology_.prepare_connect(stud_ref, hole_ref, payload.segment);
			if (!prepared) {
				if (prepared.error() == ConnectError::AlreadyConnected ||
				    prepared.error() == ConnectError::InconsistentTransform) {
					conns_blocked_by_topo_.insert(conn_path);
				}
				continue;
			}

			conn_it->second.csid = prepared->commit(conn_path).value();
			stud_part.unrealized_connections.remove(conn_path);
			hole_part.unrealized_connections.remove(conn_path);
		}
	}

	// Returns a part's cached rigid environment-local pose without stage reads.
	Transformd part_pose_env(PartId pid) const {
		auto entry = topology_.parts().find(pid);
		if (!entry) {
			throw std::out_of_range(
			    std::format("UsdGraph: unknown part ID {}", pid));
		}
		return entry->visit([](const auto &wrapper) {
			return wrapper.T_env_parent_ * wrapper.T_parent_part_;
		});
	}

	// Authors and caches one rigid T_env_part in SI metres in the strongest
	// local edit layer while preserving the part's cached parent transform.
	void set_part_pose_env(PartId pid, const Transformd &T_env_part) {
		const pxr::SdfPath *part_path =
		    topology_.parts().template find_key<pxr::SdfPath>(pid);
		if (!part_path) {
			throw std::out_of_range(
			    std::format("UsdGraph: unknown part ID {}", pid));
		}
		(void)validate_prim_authoring(stage_, *part_path);
		AuthoringContext context{stage_};
		pxr::SdfChangeBlock _changes;
		topology_.part_entry_at(pid).visit([&](auto &wrapper) {
			Transformd T_parent_part = SE3d{}.project(
			    inverse(wrapper.T_env_parent_) * SE3d{}.project(T_env_part));
			Transformd T_parent_part_stage =
			    context.metrics.from_m(T_parent_part);
			pxr::SdfPrimSpecHandle prim_spec =
			    context.layer->GetPrimAtPath(*part_path);
			if (!prim_spec) {
				prim_spec =
				    pxr::SdfCreatePrimInLayer(context.layer, *part_path);
			}
			SetAttr<pxr::GfVec3d>(prim_spec, xformOpTranslate,
			                      T_parent_part_stage.second);
			SetAttr<pxr::GfQuatd>(prim_spec, xformOpOrient,
			                      T_parent_part_stage.first);
			SetAttr<pxr::GfVec3f>(prim_spec, xformOpScale, {1.0F, 1.0F, 1.0F});
			SetAttr<pxr::VtTokenArray>(
			    prim_spec, pxr::UsdGeomTokens->xformOpOrder,
			    {xformOpTranslate, xformOpOrient, xformOpScale});
			wrapper.T_parent_part_ = std::move(T_parent_part);
		});
	}

	// Authors one connected component from rigid T_env_anchor in SI metres; the
	// outer change block coalesces the nested per-part authoring notices.
	void set_component_pose_env(PartId anchor, const Transformd &T_env_anchor) {
		pxr::SdfChangeBlock _changes;
		Transformd T_env_anchor_rigid = SE3d{}.project(T_env_anchor);
		TopologyView topology_view{topology_};
		for (auto [pid, T_anchor_part] :
		     topology_view.component_view(anchor)
		         .template topology_transforms<PartId>()) {
			set_part_pose_env(pid, T_env_anchor_rigid * T_anchor_part);
		}
	}

	// Validates, optionally aligns, authors, and commits one managed connection.
	std::expected<ConnSegId, ConnectError>
	connect(const InterfaceRef &stud_if, const InterfaceRef &hole_if,
	        const ConnectionSegment &segment, AlignPolicy align_policy) {
		const auto &[stud_pid, stud_ifid] = stud_if;
		const auto &[hole_pid, hole_ifid] = hole_if;
		const pxr::SdfPath *stud_path =
		    topology_.parts().template find_key<pxr::SdfPath>(stud_pid);
		const pxr::SdfPath *hole_path =
		    topology_.parts().template find_key<pxr::SdfPath>(hole_pid);
		if (!stud_path || !hole_path) {
			return std::unexpected{ConnectError::NoSuchEndpoint};
		}
		if (env_id_from_path(*stud_path).value() !=
		    env_id_from_path(*hole_path).value()) {
			return std::unexpected{ConnectError::InconsistentEnv};
		}
		auto prepared = topology_.prepare_connect(stud_if, hole_if, segment);
		if (!prepared) {
			return std::unexpected{prepared.error()};
		}

		pxr::SdfChangeBlock _changes;
		if (!prepared->parts_already_connected() &&
		    align_policy != AlignPolicy::None) {
			const Transformd &T_stud_hole = prepared->stud_hole_transform();
			if (align_policy == AlignPolicy::MoveStudComponent) {
				set_component_pose_env(stud_pid, part_pose_env(hole_pid) *
				                                     inverse(T_stud_hole));
			} else if (align_policy == AlignPolicy::MoveHoleComponent) {
				set_component_pose_env(hole_pid,
				                       part_pose_env(stud_pid) * T_stud_hole);
			} else {
				throw std::logic_error("UsdGraph: unknown alignment policy");
			}
		}

		pxr::SdfPath conn_path = allocator_.allocate_conn_managed(
		    *stud_path, stud_ifid, *hole_path, hole_ifid, segment);
		ConnSegId csid = prepared->commit(conn_path).value();
		UsdConnPayload payload{
		    {*stud_path, stud_ifid}, {*hole_path, hole_ifid}, segment};
		bool inserted =
		    conn_records_
		        .emplace(
		            conn_path,
		            UsdConnRecord{.csid = csid, .payload = std::move(payload)})
		        .second;
		if (!inserted) {
			throw std::logic_error("UsdGraph::connect: generated connection "
			                       "path already recorded");
		}
		return csid;
	}

	// Authors composed removal for one managed realized connection without
	// retrying others; the ensuing USD notice owns topology-blocked retries.
	// Returns NoSuchConnection when the ID is absent and NotOwned when the
	// realized connection cannot be deauthored by the current edit target.
	std::expected<void, DisconnectError> disconnect(ConnSegId csid) {
		const pxr::SdfPath *conn_path_ptr =
		    topology_.connection_segments().template find_key<pxr::SdfPath>(
		        csid);
		if (!conn_path_ptr) {
			return std::unexpected{DisconnectError::NoSuchConnection};
		}
		pxr::SdfPath conn_path = *conn_path_ptr;
		pxr::SdfChangeBlock _changes;
		if (!allocator_.deallocate_managed_conn(conn_path)) {
			return std::unexpected{DisconnectError::NotOwned};
		}
		if (!topology_.disconnect(csid)) {
			throw std::logic_error(
			    "UsdGraph::disconnect: topology connection is absent");
		}
		if (conn_records_.erase(conn_path) != 1) {
			throw std::logic_error(
			    "UsdGraph::disconnect: connection record is absent");
		}
		return {};
	}
};

export template <class G>
    requires(!std::is_reference_v<G> && std::remove_cv_t<G>::IsUsdGraph)
class TopologyView<G>
    : public TopologyView<const typename std::remove_cv_t<G>::TopologyGraph> {
  public:
	explicit TopologyView(G &g) noexcept
	    : TopologyView<const typename std::remove_cv_t<G>::TopologyGraph>{
	          g.topology()},
	      g_{&g} {}

	// Returns the exact environment of a realized topology part.
	EnvId part_env_id(PartId pid) const {
		const pxr::SdfPath *path =
		    g_->topology_.parts().template find_key<pxr::SdfPath>(pid);
		if (!path) {
			throw std::out_of_range(
			    std::format("UsdGraph: unknown part ID {}", pid));
		}
		return env_id_from_path(*path).value();
	}

	// Returns the exact environment of a realized topology connection.
	EnvId conn_env_id(ConnSegId csid) const {
		const pxr::SdfPath *path =
		    g_->topology_.connection_segments().template find_key<pxr::SdfPath>(
		        csid);
		if (!path) {
			throw std::out_of_range(
			    std::format("UsdGraph: unknown connection ID {}", csid));
		}
		return env_id_from_path(*path).value();
	}

	// Lazily enumerates realized parts in one exact environment in Sdf-path
	// order without retaining the TopologyView object.
	auto parts_in_env(EnvId env_id) const {
		return std::ranges::transform_view{
		    std::ranges::filter_view{
		        subtree_range(std::as_const(g_->part_records_),
		                      path_for_env(env_id)),
		        [env_id](const auto &entry) {
			        const auto &[path, record] = entry;
			        return record.pid && env_id_from_path(path) == env_id;
		        }},
		    [](const auto &entry) { return *entry.second.pid; }};
	}

	// Lazily enumerates realized connections in one exact environment in
	// Sdf-path order without retaining the TopologyView object.
	auto conns_in_env(EnvId env_id) const {
		return std::ranges::transform_view{
		    std::ranges::filter_view{
		        subtree_range(std::as_const(g_->conn_records_),
		                      path_for_env(env_id)),
		        [env_id](const auto &entry) {
			        const auto &[path, record] = entry;
			        return record.csid && env_id_from_path(path) == env_id;
		        }},
		    [](const auto &entry) { return *entry.second.csid; }};
	}

	// Returns the cached rigid world-relative origin of one environment.
	Transformd env_origin(EnvId env_id) const {
		auto env_it = g_->env_records_.find(env_id);
		if (env_it == g_->env_records_.end()) {
			throw std::out_of_range(
			    std::format("UsdGraph: unknown environment {}", env_id));
		}
		return env_it->second;
	}

	template <Frame F> Transformd part_pose(PartId pid) const {
		Transformd T_env_part = g_->part_pose_env(pid);
		if constexpr (F == Frame::EnvLocal) {
			return T_env_part;
		} else {
			return env_origin(part_env_id(pid)) * T_env_part;
		}
	}

	template <Frame F>
	void set_part_pose(PartId pid, const Transformd &pose) const
	    requires(!std::is_const_v<G>)
	{
		Transformd T_env_part = pose;
		if constexpr (F == Frame::World) {
			T_env_part = inverse(env_origin(part_env_id(pid))) * pose;
		}
		g_->set_part_pose_env(pid, T_env_part);
	}

	template <Frame F>
	void set_component_pose(PartId pid, const Transformd &pose) const
	    requires(!std::is_const_v<G>)
	{
		Transformd T_env_part = pose;
		if constexpr (F == Frame::World) {
			T_env_part = inverse(env_origin(part_env_id(pid))) * pose;
		}
		g_->set_component_pose_env(pid, T_env_part);
	}

	std::expected<ConnSegId, ConnectError>
	connect(const InterfaceRef &stud_if, const InterfaceRef &hole_if,
	        const ConnectionSegment &conn_seg,
	        AlignPolicy align_policy = AlignPolicy::MoveHoleComponent) const
	    requires(!std::is_const_v<G>)
	{
		return g_->connect(stud_if, hole_if, conn_seg, align_policy);
	}

	std::expected<void, DisconnectError> disconnect(ConnSegId csid) const
	    requires(!std::is_const_v<G>)
	{
		return g_->disconnect(csid);
	}

  private:
	G *g_;

	friend class PartEditor<TopologyView<G>, EnvSelection>;
};

// The environment selection binds authoring scope once; provision and release
// remain environment-free operations.
export template <class G>
    requires(!std::is_reference_v<G> && std::remove_cv_t<G>::IsUsdGraph &&
             !std::is_const_v<G>)
class PartEditor<TopologyView<G>, EnvSelection> {
  public:
	// Throws if the selection does not identify an existing environment.
	PartEditor(const TopologyView<G> &view, EnvSelection selection)
	    : g_{view.g_}, env_id_{selection.env_id} {
		(void)view.env_origin(env_id_);
	}

	template <class P>
	    requires(
	        G::AuthoredPartTypes::template contains<std::remove_cvref_t<P>> &&
	        std::constructible_from<std::remove_cvref_t<P>, P>)
	std::expected<PartId, ProvisionPartError> provision_part(P &&part) const {
		std::optional<PartId> pid =
		    g_->add_part(env_id_, std::forward<P>(part));
		if (!pid) [[unlikely]] {
			throw std::logic_error("PartEditor::provision_part: "
			                       "bound environment no longer exists");
		}
		return *pid;
	}

	// Returns NoSuchPart, OutOfScope, or NotOwned.
	std::expected<void, ReleasePartError> release_part(PartId pid) const {
		const pxr::SdfPath *path =
		    g_->topology().parts().template find_key<pxr::SdfPath>(pid);
		if (!path) {
			return std::unexpected{ReleasePartError::NoSuchPart};
		}
		if (env_id_from_path(*path).value() != env_id_) {
			return std::unexpected{ReleasePartError::OutOfScope};
		}
		if (!g_->remove_part(pid)) {
			return std::unexpected{ReleasePartError::NotOwned};
		}
		return {};
	}

  private:
	G *g_;
	EnvId env_id_;
};

} // namespace bricksim
