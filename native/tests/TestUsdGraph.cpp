import std;
import bricksim.core.parts;
import bricksim.core.brick_part;
import bricksim.core.units;
import bricksim.core.topology;
import bricksim.core.connections;
import bricksim.core.connection_bundles;
import bricksim.core.connection_edit_capabilities;
import bricksim.core.part_edit_capabilities;
import bricksim.core.env_capabilities;
import bricksim.core.pose_capabilities;
import bricksim.core.topology_storage;
import bricksim.core.topology_graph;
import bricksim.core.topology_capabilities;
import bricksim.core.topology_selection;
import bricksim.usd.arrange;
import bricksim.usd.usd_graph;
import bricksim.usd.author;
import bricksim.usd.allocator;
import bricksim.usd.parse;
import bricksim.usd.tokens;
import bricksim.utils.transforms;
import bricksim.utils.type_list;
import bricksim.utils.usd_envs;
import bricksim.utils.sdf;
import bricksim.utils.conversions;
import bricksim.utils.metric_system;
import bricksim.utils.bbox;
import bricksim.vendor;

#include <cassert>

using namespace bricksim;

namespace {

using Parts = PartList<BrickPart>;
using PartAuthors = type_list<PrototypeBrickAuthor>;
using PartParsers = type_list<BrickParser>;
using G = UsdGraph<Parts, PartAuthors, PartParsers>;

struct ReorderingBrickParser {
	using PartType = BrickPart;

	std::optional<PartPrimParseResult<BrickPart>>
	operator()(const pxr::UsdPrim &prim) {
		auto parsed = BrickParser{}(prim);
		if (!parsed) {
			return std::nullopt;
		}
		bool reverse_colliders = false;
		prim.GetAttribute(pxr::TfToken("test:reverseColliders"))
		    .Get(&reverse_colliders);
		if (reverse_colliders) {
			std::ranges::reverse(parsed->second);
		}
		return parsed;
	}
};

using ColliderIdentityGraph =
    UsdGraph<Parts, type_list<>, type_list<ReorderingBrickParser>>;

std::map<pxr::SdfPath, std::size_t> parser_observations;

struct ObservingBrickParser {
	using PartType = BrickPart;

	std::optional<PartPrimParseResult<BrickPart>>
	operator()(const pxr::UsdPrim &prim) {
		++parser_observations[prim.GetPath()];
		return BrickParser{}(prim);
	}
};

using ObservingGraph = UsdGraph<Parts, type_list<PrototypeBrickAuthor>,
                                type_list<ObservingBrickParser>>;

template <class ViewArg, class Graph>
concept TopologyViewConstructibleFrom =
    requires(Graph &g) { TopologyView<ViewArg>{g}; };

using V = TopologyView<G>;
using CV = TopologyView<const G>;

static_assert(TopologyViewCapability<V>);
static_assert(TopologyViewConstructibleFrom<G, G>);
static_assert(TopologyViewConstructibleFrom<const G, const G>);
static_assert(!TopologyViewConstructibleFrom<G &, G>);
static_assert(!TopologyViewConstructibleFrom<const G &, const G>);
static_assert(!MutableTopologyViewCapability<V>);
static_assert(EnvIdCapability<V>);
static_assert(EnvOriginCapability<V>);
static_assert(PoseReadCapability<V>);
static_assert(PoseWriteCapability<V>);
static_assert(ConnectCapability<V>);
static_assert(DisconnectCapability<V>);
static_assert(PoseReadCapability<CV>);
static_assert(!PoseWriteCapability<CV>);
static_assert(!ConnectCapability<CV>);
static_assert(!DisconnectCapability<CV>);
static_assert(PoseWriteCapability<const V>);
static_assert(ConnectCapability<const V>);
static_assert(DisconnectCapability<const V>);
static_assert(PartProvisionScopeFor<EnvSelection, V, BrickPart>);
static_assert(PartReleaseScopeFor<EnvSelection, V>);
static_assert(PartProvisionScopeFor<EnvSelection, const V, BrickPart>);
static_assert(PartReleaseScopeFor<EnvSelection, const V>);
static_assert(!PartProvisionScopeFor<EnvSelection, CV, BrickPart>);
static_assert(!PartReleaseScopeFor<EnvSelection, CV>);
static_assert(!PartProvisionScopeFor<AllSelection, V, BrickPart>);
static_assert(!PartReleaseScopeFor<AllSelection, V>);

static pxr::UsdStageRefPtr make_stage() {
	pxr::UsdStageRefPtr stage = pxr::UsdStage::CreateInMemory();
	// create default /World prim
	auto world_prim = pxr::SdfCreatePrimInLayer(
	    stage->GetEditTarget().GetLayer(), pxr::SdfPath("/World"));
	world_prim->SetSpecifier(pxr::SdfSpecifierDef);
	world_prim->SetTypeName(pxr::UsdGeomTokens->Xform);
	return stage;
}

// Returns the added part ID together with its topology path for assertions.
template <class Graph>
static std::optional<std::pair<PartId, pxr::SdfPath>>
add_part_with_path(Graph &graph, EnvId env_id, BrickPart part) {
	std::optional<PartId> pid = graph.add_part(env_id, std::move(part));
	if (!pid) {
		return std::nullopt;
	}
	const pxr::SdfPath *path =
	    graph.topology().parts().template find_key<pxr::SdfPath>(*pid);
	if (!path) {
		throw std::logic_error("Added part has no topology path");
	}
	return std::pair{*pid, *path};
}

static void create_env_root(const pxr::UsdStageRefPtr &stage, EnvId env_id) {
	if (env_id == RootEnvId) {
		return;
	}
	auto layer = stage->GetEditTarget().GetLayer();
	if (!layer->GetPrimAtPath(EnvRootsPath)) {
		auto class_root = pxr::SdfCreatePrimInLayer(layer, EnvRootsPath);
		class_root->SetSpecifier(pxr::SdfSpecifierDef);
		class_root->SetTypeName(pxr::UsdGeomTokens->Scope);
	}
	pxr::SdfPath env_path = path_for_env(env_id);
	if (!layer->GetPrimAtPath(env_path)) {
		auto env_prim = pxr::SdfCreatePrimInLayer(layer, env_path);
		env_prim->SetSpecifier(pxr::SdfSpecifierDef);
		env_prim->SetTypeName(pxr::UsdGeomTokens->Xform);
	}
}

// Convenience helper
static BrickPart make_brick(BrickUnit L, BrickUnit W, PlateUnit H,
                            BrickColor color) {
	return BrickPart(L, W, H, color);
}

static bool contains_path(const std::vector<pxr::SdfPath> &paths,
                          const pxr::SdfPath &target) {
	return std::ranges::find(paths, target) != paths.end();
}

static bool almost_equal(const pxr::GfVec3d &a, const pxr::GfVec3d &b,
                         double eps = 1e-6) {
	return (a - b).GetLengthSq() <= eps * eps;
}

static bool almost_equal(const pxr::GfQuatd &a, const pxr::GfQuatd &b,
                         double eps = 1e-6) {
	pxr::GfQuatd da = a;
	da.Normalize();
	pxr::GfQuatd db = b;
	db.Normalize();
	// Quaternions q and -q represent the same rotation.
	double dot = da.GetReal() * db.GetReal() +
	             da.GetImaginary()[0] * db.GetImaginary()[0] +
	             da.GetImaginary()[1] * db.GetImaginary()[1] +
	             da.GetImaginary()[2] * db.GetImaginary()[2];
	return std::abs(std::abs(dot) - 1.0) <= eps;
}

static bool almost_equal(const Eigen::Matrix3d &a, const Eigen::Matrix3d &b,
                         double eps = 1e-5) {
	return (a - b).norm() <= eps;
}

static Eigen::Matrix3d
reconstruct_local_inertia_tensor(const pxr::UsdPrim &prim) {
	pxr::GfVec3f diag_gf;
	pxr::GfQuatf principal_axes_gf;
	bool got_diag =
	    prim.GetAttribute(pxr::UsdPhysicsTokens->physicsDiagonalInertia)
	        .Get(&diag_gf);
	bool got_axes =
	    prim.GetAttribute(pxr::UsdPhysicsTokens->physicsPrincipalAxes)
	        .Get(&principal_axes_gf);
	assert(got_diag && got_axes);

	Eigen::Vector3d diag = as<Eigen::Vector3d>(diag_gf);
	Eigen::Quaterniond q = as<Eigen::Quaterniond>(principal_axes_gf);
	Eigen::Matrix3d R = q.normalized().toRotationMatrix();
	return R * diag.asDiagonal() * R.transpose();
}

static void assert_brick_colliders(const UsdPartWrapper<BrickPart> &pw,
                                   const pxr::SdfPath &path) {
	auto colls = pw.colliders();
	assert(colls.size() == 2);

	pxr::SdfPath hole_path = path.AppendChild(LegoTokens->BodyCollider);
	pxr::SdfPath stud_path = path.AppendChild(LegoTokens->TopCollider);

	bool seen_hole = false;
	bool seen_stud = false;
	for (const auto &[iface, collider_path] : colls) {
		if (iface == BrickPart::HoleId) {
			seen_hole = true;
			assert(collider_path == hole_path);
		} else if (iface == BrickPart::StudId) {
			seen_stud = true;
			assert(collider_path == stud_path);
		} else {
			assert(false);
		}
	}
	assert(seen_hole && seen_stud);
}

// --------------------------- tests ---------------------------

static void test_environment_paths_are_canonical() {
	constexpr EnvId env_id = 7;
	assert(env_id_from_path(WorldPath) == RootEnvId);
	assert(env_id_from_path(pxr::SdfPath{"/World/Brick"}) == RootEnvId);
	assert(env_id_from_path(path_for_env(env_id)) == env_id);
	assert(env_id_from_path(path_for_env(env_id).AppendChild(
	           pxr::TfToken{"Brick"})) == env_id);
	assert(!env_id_from_path(EnvRootsPath));
	assert(!env_id_from_path(pxr::SdfPath{"/World/envs/env_07/Brick"}));
	assert(!env_id_from_path(pxr::SdfPath{"/World/envs/Loose/Brick"}));
	assert(!env_id_from_path(pxr::SdfPath{"/Outside/Brick"}));
	assert(!env_id_from_path(pxr::SdfPath{"World/Brick"}));
	bool negative_id_rejected = false;
	try {
		(void)path_for_env(EnvId{-2});
	} catch (const std::invalid_argument &) {
		negative_id_rejected = true;
	}
	assert(negative_id_rejected);

	auto stage = make_stage();
	LegoAllocator allocator{stage};
	bool rejected = false;
	try {
		allocator.allocate_part_unmanaged<PrototypeBrickAuthor>(
		    pxr::SdfPath{"/World/envs/env_07/Brick"},
		    make_brick(2, 4, BrickHeightPerPlate, {255, 0, 0}));
	} catch (const std::invalid_argument &) {
		rejected = true;
	}
	assert(rejected);
}

// Explicit part authoring must reject environment and allocator structural
// roots without partially authoring them as parts.
static void test_unmanaged_part_rejects_structural_roots() {
	auto stage = make_stage();
	create_env_root(stage, EnvId{7});
	G g(stage);
	BrickPart part =
	    make_brick(2, 4, BrickHeightPerPlate, BrickColor{255, 0, 0});

	for (const pxr::SdfPath &path :
	     {WorldPath, EnvRootsPath, path_for_env(EnvId{7}),
	      path_for_managed_root(RootEnvId), path_for_managed_parts(RootEnvId),
	      path_for_managed_conns(RootEnvId), path_for_managed_root(EnvId{7}),
	      path_for_managed_parts(EnvId{7}), path_for_managed_conns(EnvId{7})}) {
		bool rejected = false;
		try {
			g.allocator()
			    .template allocate_part_unmanaged<PrototypeBrickAuthor>(path,
			                                                            part);
		} catch (const std::invalid_argument &) {
			rejected = true;
		}
		assert(rejected);
		assert(!BrickParser{}(stage->GetPrimAtPath(path)));
	}
}

// Explicit connection authoring must reject environment and allocator
// structural roots without partially reauthoring them as connections.
static void test_unmanaged_connection_rejects_structural_roots() {
	auto stage = make_stage();
	constexpr EnvId env_id = 7;
	create_env_root(stage, env_id);
	auto layer = stage->GetEditTarget().GetLayer();
	for (const pxr::SdfPath &path :
	     {path_for_managed_root(RootEnvId), path_for_managed_parts(RootEnvId),
	      path_for_managed_conns(RootEnvId), path_for_managed_root(env_id),
	      path_for_managed_parts(env_id), path_for_managed_conns(env_id)}) {
		auto prim = pxr::SdfCreatePrimInLayer(layer, path);
		prim->SetSpecifier(pxr::SdfSpecifierDef);
		prim->SetTypeName(pxr::UsdGeomTokens->Scope);
	}

	LegoAllocator allocator{stage};
	for (const pxr::SdfPath &path :
	     {WorldPath, path_for_env(env_id), path_for_managed_root(RootEnvId),
	      path_for_managed_parts(RootEnvId), path_for_managed_conns(RootEnvId),
	      path_for_managed_root(env_id), path_for_managed_parts(env_id),
	      path_for_managed_conns(env_id)}) {
		auto prim = layer->GetPrimAtPath(path);
		assert(prim);
		auto specifier = prim->GetSpecifier();
		pxr::TfToken type_name = prim->GetTypeName();
		EnvId path_env = *env_id_from_path(path);
		pxr::SdfPath env_path = path_for_env(path_env);
		bool rejected = false;
		try {
			allocator.allocate_conn_unmanaged(
			    path, env_path.AppendChild(pxr::TfToken{"Stud"}),
			    BrickPart::StudId, env_path.AppendChild(pxr::TfToken{"Hole"}),
			    BrickPart::HoleId, ConnectionSegment{});
		} catch (const std::invalid_argument &) {
			rejected = true;
		}
		assert(rejected);
		assert(prim->GetSpecifier() == specifier);
		assert(prim->GetTypeName() == type_name);
		assert(!parse_connection_prim(stage->GetPrimAtPath(path)));
	}
}

// Stage is populated before UsdGraph is constructed; initial_sync should
// discover all parts and connections.
static void test_initial_sync_prepopulated_stage() {
	auto stage = make_stage();
	LegoAllocator alloc(stage);

	BrickColor red{255, 0, 0};
	BrickColor green{0, 255, 0};

	BrickPart brickA = make_brick(2, 4, BrickHeightPerPlate, red);
	BrickPart brickB = make_brick(2, 4, BrickHeightPerPlate, green);

	EnvId env_id = RootEnvId;
	create_env_root(stage, env_id);
	auto allocA =
	    alloc.allocate_part_managed<PrototypeBrickAuthor>(env_id, brickA);
	auto allocB =
	    alloc.allocate_part_managed<PrototypeBrickAuthor>(env_id, brickB);
	pxr::SdfPath pathA = std::get<0>(allocA);
	pxr::SdfPath pathB = std::get<0>(allocB);

	ConnectionSegment cs{}; // default offset(0,0), yaw=0
	pxr::SdfPath connPath = alloc.allocate_conn_managed(
	    pathA, BrickPart::StudId, pathB, BrickPart::HoleId, cs);
	(void)connPath;

	G g(stage);

	// Two physical bricks and a single realized connection between them.
	assert(g.topology().parts().size() == 2);
	assert(g.topology().connection_segments().size() == 1);
	assert(g.topology().connection_bundles().size() == 1);

	// Path → PartId mapping
	const PartId *pidA = g.topology().parts().find_key<PartId>(pathA);
	const PartId *pidB = g.topology().parts().find_key<PartId>(pathB);
	assert(pidA && pidB);

	using PW = UsdPartWrapper<BrickPart>;
	const PW *pA = g.topology().parts().find_value<PW>(*pidA);
	const PW *pB = g.topology().parts().find_value<PW>(*pidB);
	assert(pA && pB);
	assert_brick_colliders(*pA, pathA);
	assert_brick_colliders(*pB, pathB);

	// Adjacency
	assert(pA->outgoings().size() == 1);
	assert(pB->incomings().size() == 1);
	assert(pA->neighbor_parts().contains(*pidB));
	assert(pB->neighbor_parts().contains(*pidA));

	// Dynamic graph connectivity
	const DgVertexId *a_dg = g.topology().parts().find_key<DgVertexId>(*pidA);
	const DgVertexId *b_dg = g.topology().parts().find_key<DgVertexId>(*pidB);
	assert(a_dg && b_dg);
	assert(
	    g.topology().dynamic_graph().connected(a_dg->value(), b_dg->value()));
	auto topology_view = TopologyView{g.topology()};
	assert(topology_view.is_connected(pathA, pathB));

	auto cc = topology_view.component_view(pathA);
	assert(cc.root() == *pidA);
	assert(cc.root<pxr::SdfPath>() == pathA);

	std::vector<pxr::SdfPath> paths;
	paths.append_range(cc.vertices<pxr::SdfPath>());
	assert(paths.size() == 2);
	assert(std::ranges::find(paths, pathA) != paths.end());
	assert(std::ranges::find(paths, pathB) != paths.end());

	std::size_t transform_count = 0;
	for (auto [path, T] : cc.topology_transforms<pxr::SdfPath>()) {
		auto expected = topology_view.lookup_topology_transform(pathA, path);
		assert(expected.has_value());
		assert(SE3d{}.almost_equal(T, *expected));
		++transform_count;
	}
	assert(transform_count == 2);
}

static void test_initial_sync_part_without_collider_prims() {
	auto stage = make_stage();
	pxr::SdfPath part_path{"/World/RootOnlyBrick"};
	BrickPart brick = make_brick(2, 4, BrickHeightPerPlate, {255, 0, 0});
	SimpleBrickAuthor{}(AuthoringContext{stage}, part_path, brick);
	assert(stage->RemovePrim(part_path.AppendChild(LegoTokens->BodyCollider)));
	assert(stage->RemovePrim(part_path.AppendChild(LegoTokens->TopCollider)));

	G g(stage);
	const PartId *pid = g.topology().parts().find_key<PartId>(part_path);
	assert(pid);
	const auto *wrapper =
	    g.topology().parts().find_value<UsdPartWrapper<BrickPart>>(*pid);
	assert(wrapper);
	assert_brick_colliders(*wrapper, part_path);
}

static void test_prototype_author_replaces_existing_roots() {
	auto stage = make_stage();
	G g(stage);
	auto added = add_part_with_path(
	    g, RootEnvId, make_brick(2, 4, BrickHeightPerPlate, {255, 0, 0}));
	assert(added);
	auto [pid, part_path] = *added;

	pxr::SdfLayerHandle layer = stage->GetEditTarget().GetLayer();
	pxr::SdfPrimSpecHandle prototypes =
	    layer->GetPrimAtPath(pxr::SdfPath{"/_Prototypes"});
	assert(prototypes && prototypes->GetNameChildren().size() == 1);
	pxr::SdfPrimSpecHandle prototype = prototypes->GetNameChildren().front();
	assert(prototype->GetSpecifier() == pxr::SdfSpecifierClass);
	pxr::SdfPath prototype_path = prototype->GetPath();
	pxr::TfToken stale_property_name{"staleRootProperty"};
	pxr::SdfPath stale_property_path =
	    prototype_path.AppendProperty(stale_property_name);
	pxr::SdfAttributeSpecHandle stale_property = pxr::SdfAttributeSpec::New(
	    prototype, stale_property_name, pxr::SdfValueTypeNames->Int,
	    pxr::SdfVariabilityUniform, true);
	assert(stale_property);
	pxr::SdfPath stale_path =
	    prototype_path.AppendChild(pxr::TfToken{"StaleChild"});
	pxr::SdfPrimSpecHandle stale = pxr::SdfCreatePrimInLayer(layer, stale_path);
	stale->SetSpecifier(pxr::SdfSpecifierDef);
	assert(layer->GetPrimAtPath(stale_path));

	PrototypeBrickAuthor{}.update_prototypes(AuthoringContext{stage});

	prototype = layer->GetPrimAtPath(prototype_path);
	assert(prototype && prototype->GetSpecifier() == pxr::SdfSpecifierClass);
	assert(!layer->GetAttributeAtPath(stale_property_path));
	assert(!layer->GetPrimAtPath(stale_path));
	assert(layer->GetPrimAtPath(
	    prototype_path.AppendChild(LegoTokens->BodyCollider)));
	assert(layer->GetPrimAtPath(
	    prototype_path.AppendChild(LegoTokens->TopCollider)));
	const PartId *updated_pid =
	    g.topology().parts().template find_key<PartId>(part_path);
	assert(updated_pid && *updated_pid == pid);
}

static void test_initial_sync_cross_env_connection_stays_unrealized() {
	auto stage = make_stage();
	LegoAllocator alloc(stage);

	BrickColor red{255, 0, 0};
	BrickColor green{0, 255, 0};
	BrickPart brickA = make_brick(2, 4, BrickHeightPerPlate, red);
	BrickPart brickB = make_brick(2, 4, BrickHeightPerPlate, green);

	EnvId stud_env = 21;
	EnvId hole_env = 22;
	create_env_root(stage, stud_env);
	create_env_root(stage, hole_env);

	auto allocA =
	    alloc.allocate_part_managed<PrototypeBrickAuthor>(stud_env, brickA);
	auto allocB =
	    alloc.allocate_part_managed<PrototypeBrickAuthor>(hole_env, brickB);
	pxr::SdfPath pathA = std::get<0>(allocA);
	pxr::SdfPath pathB = std::get<0>(allocB);

	ConnectionSegment cs{};
	pxr::SdfPath connPath =
	    path_for_env(stud_env).AppendChild(pxr::TfToken("CrossEnvConn"));
	author_connection(AuthoringContext{stage}, connPath, pathA,
	                  BrickPart::StudId, pathB, BrickPart::HoleId, cs);

	G g(stage);

	assert(g.topology().parts().size() == 2);
	assert(g.topology().connection_segments().size() == 0);
	assert(g.topology().connection_bundles().size() == 0);
	assert(g.unresolved_endpoint_paths().empty());

	auto unreal_conns = g.unrealized_connection_paths();
	assert(unreal_conns.size() == 1);
	assert(unreal_conns[0] == connPath);
}

// UsdGraph is constructed first on an empty stage; later authoring bricks
// and connections via LegoAllocator should be picked up by the TfNotice sink.
static void test_incremental_alloc_via_allocator() {
	auto stage = make_stage();
	LegoAllocator alloc(stage);

	G g(stage);

	assert(g.topology().parts().size() == 0);
	assert(g.topology().connection_segments().size() == 0);
	assert(g.topology().connection_bundles().size() == 0);

	BrickColor red{255, 0, 0};
	BrickColor green{0, 255, 0};

	BrickPart brickA = make_brick(2, 4, BrickHeightPerPlate, red);
	BrickPart brickB = make_brick(2, 4, BrickHeightPerPlate, green);

	EnvId env_id = 1;
	create_env_root(stage, env_id);
	auto allocA =
	    alloc.allocate_part_managed<PrototypeBrickAuthor>(env_id, brickA);
	auto allocB =
	    alloc.allocate_part_managed<PrototypeBrickAuthor>(env_id, brickB);
	pxr::SdfPath pathA = std::get<0>(allocA);
	pxr::SdfPath pathB = std::get<0>(allocB);

	// After authoring the two bricks, the graph should now see two parts
	assert(g.topology().parts().size() == 2);
	assert(g.topology().connection_segments().size() == 0);
	assert(g.topology().connection_bundles().size() == 0);

	const PartId *pidA = g.topology().parts().find_key<PartId>(pathA);
	const PartId *pidB = g.topology().parts().find_key<PartId>(pathB);
	assert(pidA && pidB);

	// Now author a connection; graph must realize it
	ConnectionSegment cs{};
	pxr::SdfPath connPath = alloc.allocate_conn_managed(
	    pathA, BrickPart::StudId, pathB, BrickPart::HoleId, cs);
	(void)connPath;

	assert(g.topology().connection_segments().size() == 1);
	assert(g.topology().connection_bundles().size() == 1);

	using PW = UsdPartWrapper<BrickPart>;
	const PW *pA = g.topology().parts().find_value<PW>(*pidA);
	const PW *pB = g.topology().parts().find_value<PW>(*pidB);
	assert(pA && pB);
	assert_brick_colliders(*pA, pathA);
	assert_brick_colliders(*pB, pathB);

	assert(pA->outgoings().size() == 1);
	assert(pB->incomings().size() == 1);
	assert(pA->neighbor_parts().contains(*pidB));
	assert(pB->neighbor_parts().contains(*pidA));

	const DgVertexId *a_dg = g.topology().parts().find_key<DgVertexId>(*pidA);
	const DgVertexId *b_dg = g.topology().parts().find_key<DgVertexId>(*pidB);
	assert(a_dg && b_dg);
	assert(
	    g.topology().dynamic_graph().connected(a_dg->value(), b_dg->value()));
}

// Connection prim exists before either part prim; initial_sync should treat it
// as unrealized. Once bricks are authored at the referenced paths, the
// pending connection must be realized by notice synchronization.
static void test_connection_before_parts_unrealized_then_realized() {
	auto stage = make_stage();

	pxr::SdfPath pathA("/World/BrickA");
	pxr::SdfPath pathB("/World/BrickB");
	pxr::SdfPath connPath("/World/ConnAB");

	ConnectionSegment cs{};
	author_connection(AuthoringContext{stage}, connPath, pathA,
	                  BrickPart::StudId, pathB, BrickPart::HoleId, cs);

	G g(stage);

	// initial_sync: connection parsed but cannot be realized yet (no parts)
	assert(g.topology().parts().size() == 0);
	assert(g.topology().connection_segments().size() == 0);
	assert(g.topology().connection_bundles().size() == 0);

	// Now author the bricks exactly at the paths referenced by the connection
	BrickColor red{255, 0, 0};
	BrickColor green{0, 255, 0};
	BrickPart brickA = make_brick(2, 4, BrickHeightPerPlate, red);
	BrickPart brickB = make_brick(2, 4, BrickHeightPerPlate, green);

	PrototypeBrickAuthor{}(AuthoringContext{stage}, pathA, brickA);
	PrototypeBrickAuthor{}(AuthoringContext{stage}, pathB, brickB);

	// After TfNotice-driven resync, the graph should have 2 parts and 1
	// realized connection
	assert(g.topology().parts().size() == 2);
	assert(g.topology().connection_segments().size() == 1);
	assert(g.topology().connection_bundles().size() == 1);

	const PartId *pidA = g.topology().parts().find_key<PartId>(pathA);
	const PartId *pidB = g.topology().parts().find_key<PartId>(pathB);
	assert(pidA && pidB);

	using PW = UsdPartWrapper<BrickPart>;
	const PW *pA = g.topology().parts().find_value<PW>(*pidA);
	const PW *pB = g.topology().parts().find_value<PW>(*pidB);
	assert(pA && pB);
	assert_brick_colliders(*pA, pathA);
	assert_brick_colliders(*pB, pathB);

	assert(pA->outgoings().size() == 1);
	assert(pB->incomings().size() == 1);
	assert(pA->neighbor_parts().contains(*pidB));
	assert(pB->neighbor_parts().contains(*pidA));

	const DgVertexId *a_dg = g.topology().parts().find_key<DgVertexId>(*pidA);
	const DgVertexId *b_dg = g.topology().parts().find_key<DgVertexId>(*pidB);
	assert(a_dg && b_dg);
	assert(
	    g.topology().dynamic_graph().connected(a_dg->value(), b_dg->value()));
}

static void test_cross_env_connection_before_parts_stays_unrealized() {
	auto stage = make_stage();

	EnvId stud_env = 31;
	EnvId hole_env = 32;
	create_env_root(stage, stud_env);
	create_env_root(stage, hole_env);

	pxr::SdfPath pathA = path_for_env(stud_env)
	                         .AppendChild(pxr::TfToken("managed"))
	                         .AppendChild(pxr::TfToken("Parts"))
	                         .AppendChild(pxr::TfToken("Part_0"));
	pxr::SdfPath pathB = path_for_env(hole_env)
	                         .AppendChild(pxr::TfToken("managed"))
	                         .AppendChild(pxr::TfToken("Parts"))
	                         .AppendChild(pxr::TfToken("Part_1"));
	pxr::SdfPath connPath =
	    path_for_env(stud_env).AppendChild(pxr::TfToken("CrossBeforeParts"));

	ConnectionSegment cs{};
	author_connection(AuthoringContext{stage}, connPath, pathA,
	                  BrickPart::StudId, pathB, BrickPart::HoleId, cs);

	G g(stage);

	assert(g.topology().parts().size() == 0);
	assert(g.topology().connection_segments().size() == 0);
	assert(g.topology().connection_bundles().size() == 0);

	auto unresolved_endpoints_before = g.unresolved_endpoint_paths();
	auto unreal_conns_before = g.unrealized_connection_paths();
	assert(unreal_conns_before.size() == 1);
	assert(unreal_conns_before[0] == connPath);
	assert(contains_path(unresolved_endpoints_before, pathA));
	assert(contains_path(unresolved_endpoints_before, pathB));

	BrickColor red{255, 0, 0};
	BrickColor green{0, 255, 0};
	BrickPart brickA = make_brick(2, 4, BrickHeightPerPlate, red);
	BrickPart brickB = make_brick(2, 4, BrickHeightPerPlate, green);

	auto addedA = add_part_with_path(g, stud_env, brickA);
	auto addedB = add_part_with_path(g, hole_env, brickB);
	assert(addedA.has_value() && addedB.has_value());
	assert(std::get<1>(*addedA) == pathA);
	assert(std::get<1>(*addedB) == pathB);

	assert(g.topology().parts().size() == 2);
	assert(g.topology().connection_segments().size() == 0);
	assert(g.topology().connection_bundles().size() == 0);
	assert(g.unresolved_endpoint_paths().empty());

	auto unreal_conns_after = g.unrealized_connection_paths();
	assert(unreal_conns_after.size() == 1);
	assert(unreal_conns_after[0] == connPath);
}

// Use LegoAllocator's deallocation APIs and verify that UsdGraph keeps its
// internal state (parts, connections, adjacency, dynamic graph) consistent.
static void test_deallocate_managed_removes_graph_state() {
	auto stage = make_stage();
	LegoAllocator alloc(stage);

	BrickColor red{255, 0, 0};
	BrickColor green{0, 255, 0};
	BrickPart brickA = make_brick(2, 4, BrickHeightPerPlate, red);
	BrickPart brickB = make_brick(2, 4, BrickHeightPerPlate, green);

	EnvId env_id = 2;
	create_env_root(stage, env_id);
	auto allocA =
	    alloc.allocate_part_managed<PrototypeBrickAuthor>(env_id, brickA);
	auto allocB =
	    alloc.allocate_part_managed<PrototypeBrickAuthor>(env_id, brickB);
	pxr::SdfPath pathA = std::get<0>(allocA);
	pxr::SdfPath pathB = std::get<0>(allocB);

	ConnectionSegment cs{};
	pxr::SdfPath connPath = alloc.allocate_conn_managed(
	    pathA, BrickPart::StudId, pathB, BrickPart::HoleId, cs);

	G g(stage);

	assert(g.topology().parts().size() == 2);
	assert(g.topology().connection_segments().size() == 1);
	assert(g.topology().connection_bundles().size() == 1);

	const PartId *pidA = g.topology().parts().find_key<PartId>(pathA);
	const PartId *pidB = g.topology().parts().find_key<PartId>(pathB);
	assert(pidA && pidB);

	using PW = UsdPartWrapper<BrickPart>;
	const PW *pA = g.topology().parts().find_value<PW>(*pidA);
	const PW *pB = g.topology().parts().find_value<PW>(*pidB);
	assert(pA && pB);
	assert_brick_colliders(*pA, pathA);
	assert_brick_colliders(*pB, pathB);
	assert(pA->outgoings().size() == 1);
	assert(pB->incomings().size() == 1);

	// First deallocate the connection prim
	bool removed_conn = alloc.deallocate_managed_conn(connPath);
	assert(removed_conn);

	// Graph should have removed the connection & bundle and cleaned adjacency
	assert(g.topology().connection_segments().size() == 0);
	assert(g.topology().connection_bundles().size() == 0);

	pA = g.topology().parts().find_value<PW>(*pidA);
	pB = g.topology().parts().find_value<PW>(*pidB);
	assert(pA && pB);
	assert(pA->outgoings().size() == 0);
	assert(pB->incomings().size() == 0);
	assert(!pA->neighbor_parts().contains(*pidB));
	assert(!pB->neighbor_parts().contains(*pidA));

	// Now blow away all managed prims for this environment; both parts should
	// be removed from the graph.
	bool removed_all = alloc.deallocate_managed_all(env_id);
	assert(removed_all);

	assert(g.topology().parts().size() == 0);
	assert(g.topology().connection_segments().size() == 0);
	assert(g.topology().connection_bundles().size() == 0);
}

// Modifying a recognized brick prim in-place (e.g., changing its color) should
// be picked up by notice synchronization and update the stored BrickPart while
// keeping the part realized.
static void test_resync_part_modified_updates_brick() {
	auto stage = make_stage();
	LegoAllocator alloc(stage);

	BrickColor red{255, 0, 0};
	BrickColor green{0, 255, 0};
	BrickPart brick = make_brick(2, 4, BrickHeightPerPlate, red);

	EnvId env_id = 9;
	create_env_root(stage, env_id);
	auto alloc_result =
	    alloc.allocate_part_managed<PrototypeBrickAuthor>(env_id, brick);
	pxr::SdfPath path = std::get<0>(alloc_result);

	G g(stage);

	assert(g.topology().parts().size() == 1);
	assert(g.topology().connection_segments().size() == 0);
	assert(g.topology().connection_bundles().size() == 0);

	const PartId *pid_before = g.topology().parts().find_key<PartId>(path);
	assert(pid_before);
	PartId original_pid = *pid_before;
	using PW = UsdPartWrapper<BrickPart>;
	const PW *p_before = g.topology().parts().find_value<PW>(*pid_before);
	assert(p_before);
	assert_brick_colliders(*p_before, path);
	assert(p_before->wrapped().color() == red);

	pxr::UsdPrim prim = stage->GetPrimAtPath(path);
	assert(prim.IsValid());

	pxr::GfVec3i new_color_gf(0, 255, 0);
	prim.GetAttribute(LegoTokens->BrickColor).Set(new_color_gf);

	const PartId *pid_after = g.topology().parts().find_key<PartId>(path);
	assert(pid_after);
	assert(*pid_after != original_pid);
	const PW *p_after = g.topology().parts().find_value<PW>(*pid_after);
	assert(p_after);
	assert_brick_colliders(*p_after, path);
	assert(p_after->wrapped().color() == green);

	assert(g.topology().parts().size() == 1);
	assert(g.topology().connection_segments().size() == 0);
	assert(g.topology().connection_bundles().size() == 0);
	assert(g.unresolved_endpoint_paths().empty());
	assert(g.unrealized_connection_paths().empty());
}

// If a previously recognized brick prim is edited so that BrickParser no
// longer recognizes it (e.g., lego:part_kind changed), notice synchronization
// should remove the part from the topology while leaving the USD prim intact.
static void test_resync_part_becomes_unrecognized() {
	auto stage = make_stage();
	LegoAllocator alloc(stage);

	BrickColor red{255, 0, 0};
	BrickPart brick = make_brick(2, 4, BrickHeightPerPlate, red);

	EnvId env_id = 10;
	create_env_root(stage, env_id);
	auto alloc_result =
	    alloc.allocate_part_managed<PrototypeBrickAuthor>(env_id, brick);
	pxr::SdfPath path = std::get<0>(alloc_result);

	G g(stage);

	assert(g.topology().parts().size() == 1);

	pxr::UsdPrim prim = stage->GetPrimAtPath(path);
	assert(prim.IsValid());

	prim.GetAttribute(LegoTokens->PartKind)
	    .Set(pxr::TfToken("not_a_brick_kind"));

	assert(g.topology().parts().size() == 0);
	assert(stage->GetPrimAtPath(path).IsValid());
	assert(g.unresolved_endpoint_paths().empty());
	assert(g.unrealized_connection_paths().empty());
}

// Modifying an existing realized connection prim in-place (offset/yaw) through
// USD authoring should update the ConnectionSegment stored in the topology
// through notice synchronization while keeping the connection realized.
static void test_resync_connection_modified_segment_updates_topology() {
	auto stage = make_stage();
	LegoAllocator alloc(stage);

	BrickColor red{255, 0, 0};
	BrickColor green{0, 255, 0};
	BrickPart brickA = make_brick(2, 4, BrickHeightPerPlate, red);
	BrickPart brickB = make_brick(2, 4, BrickHeightPerPlate, green);

	EnvId env_id = 11;
	create_env_root(stage, env_id);
	auto allocA =
	    alloc.allocate_part_managed<PrototypeBrickAuthor>(env_id, brickA);
	auto allocB =
	    alloc.allocate_part_managed<PrototypeBrickAuthor>(env_id, brickB);
	pxr::SdfPath pathA = std::get<0>(allocA);
	pxr::SdfPath pathB = std::get<0>(allocB);

	ConnectionSegment cs{};
	pxr::SdfPath connPath = alloc.allocate_conn_managed(
	    pathA, BrickPart::StudId, pathB, BrickPart::HoleId, cs);

	G g(stage);

	assert(g.topology().connection_segments().size() == 1);
	assert(g.topology().connection_bundles().size() == 1);
	const ConnSegId *csid_before =
	    g.topology().connection_segments().template find_key<ConnSegId>(
	        connPath);
	assert(csid_before);
	ConnSegId original_csid = *csid_before;

	pxr::UsdPrim connPrim = stage->GetPrimAtPath(connPath);
	assert(connPrim.IsValid());

	ConnectionSegment cs_modified{};
	cs_modified.offset = Eigen::Vector2i(1, -2);
	author_connection(AuthoringContext{stage}, connPath, pathA,
	                  BrickPart::StudId, pathB, BrickPart::HoleId, cs_modified);

	const bricksim::ConnSegId *csid_after =
	    g.topology().connection_segments().find_key<bricksim::ConnSegId>(
	        connPath);
	assert(csid_after);
	assert(*csid_after != original_csid);
	const SimpleWrapper<ConnectionSegment> &csw_after =
	    g.topology().connection_segment_at(*csid_after);
	assert(csw_after.wrapped().offset == cs_modified.offset);
	assert(csw_after.wrapped().yaw == cs_modified.yaw);

	assert(g.topology().connection_segments().size() == 1);
	assert(g.topology().connection_bundles().size() == 1);
	assert(g.unrealized_connection_paths().empty());
	assert(g.unresolved_endpoint_paths().empty());
}

// A stronger connection spec must replace weaker relationship targets rather
// than leave the parser observing the weaker target first.
static void test_layered_connection_authoring_replaces_targets() {
	auto stage = make_stage();
	auto weak_stage = pxr::UsdStage::CreateInMemory();
	auto weak_layer = weak_stage->GetRootLayer();
	MetricSystem metrics{stage};
	AuthoringContext weak_context{weak_layer, metrics};

	BrickPart brick = make_brick(2, 4, BrickHeightPerPlate, {255, 0, 0});
	pxr::SdfPath pathA("/World/LayeredA");
	pxr::SdfPath pathB("/World/LayeredB");
	pxr::SdfPath pathC("/World/LayeredC");
	pxr::SdfPath connPath("/World/LayeredConnection");
	PrototypeBrickAuthor{}(weak_context, pathA, brick);
	PrototypeBrickAuthor{}(weak_context, pathB, brick);
	PrototypeBrickAuthor{}(weak_context, pathC, brick);
	ConnectionSegment cs{};
	author_connection(weak_context, connPath, pathA, BrickPart::StudId, pathB,
	                  BrickPart::HoleId, cs);
	stage->GetRootLayer()->InsertSubLayerPath(weak_layer->GetIdentifier());

	G g(stage);
	const PartId *pidA = g.topology().parts().find_key<PartId>(pathA);
	const PartId *pidB = g.topology().parts().find_key<PartId>(pathB);
	const PartId *pidC = g.topology().parts().find_key<PartId>(pathC);
	assert(pidA && pidB && pidC);
	const ConnSegId *weak_csid =
	    g.topology().connection_segments().find_key<ConnSegId>(connPath);
	assert(weak_csid);
	assert((g.topology().connection_segments().key_of<ConnSegRef>(*weak_csid) ==
	        ConnSegRef{InterfaceRef{*pidA, BrickPart::StudId},
	                   InterfaceRef{*pidB, BrickPart::HoleId}}));

	author_connection(AuthoringContext{stage}, connPath, pathA,
	                  BrickPart::StudId, pathC, BrickPart::HoleId, cs);

	pxr::UsdPrim connPrim = stage->GetPrimAtPath(connPath);
	pxr::SdfPathVector studTargets;
	pxr::SdfPathVector holeTargets;
	assert(connPrim.GetRelationship(LegoTokens->ConnStud)
	           .GetTargets(&studTargets));
	assert(connPrim.GetRelationship(LegoTokens->ConnHole)
	           .GetTargets(&holeTargets));
	assert(studTargets == pxr::SdfPathVector{pathA});
	assert(holeTargets == pxr::SdfPathVector{pathC});

	const ConnSegId *strong_csid =
	    g.topology().connection_segments().find_key<ConnSegId>(connPath);
	assert(strong_csid);
	assert(
	    (g.topology().connection_segments().key_of<ConnSegRef>(*strong_csid) ==
	     ConnSegRef{InterfaceRef{*pidA, BrickPart::StudId},
	                InterfaceRef{*pidC, BrickPart::HoleId}}));
}

// Pose authoring over a weaker managed part must remain an over, and removing
// that part must reuse the over as the necessary inactive opinion.
static void test_layered_pose_override_and_lower_part_removal() {
	auto weak_stage = make_stage();
	LegoAllocator weak_allocator{weak_stage};
	BrickPart brick = make_brick(2, 4, BrickHeightPerPlate, {255, 0, 0});
	auto [path, colliders] =
	    weak_allocator.allocate_part_managed<PrototypeBrickAuthor>(RootEnvId,
	                                                               brick);
	assert(colliders.size() == 2);
	pxr::SdfLayerHandle weak_layer = weak_stage->GetRootLayer();
	pxr::SdfPrimSpecHandle weak_spec = weak_layer->GetPrimAtPath(path);
	assert(weak_spec && weak_spec->GetSpecifier() == pxr::SdfSpecifierDef);

	auto stage = make_stage();
	pxr::SdfLayerHandle layer = stage->GetRootLayer();
	layer->InsertSubLayerPath(weak_layer->GetIdentifier());
	G g{stage};
	const PartId *pid_ptr =
	    g.topology().parts().template find_key<PartId>(path);
	assert(pid_ptr);
	PartId pid = *pid_ptr;
	V view{g};
	Transformd pose{Eigen::Quaterniond::Identity(), {0.25, -0.5, 0.75}};

	{
		pxr::SdfChangeBlock outer_changes;
		view.set_part_pose<Frame::EnvLocal>(pid, pose);
		assert(SE3d{}.almost_equal(view.part_pose<Frame::EnvLocal>(pid), pose));
		pxr::SdfPrimSpecHandle pose_over = layer->GetPrimAtPath(path);
		assert(pose_over);
		assert(pose_over->GetSpecifier() != pxr::SdfSpecifierDef);
		assert(!pose_over->HasActive());
		assert(weak_layer->GetPrimAtPath(path) == weak_spec);
	}

	const PartId *stable_pid =
	    g.topology().parts().template find_key<PartId>(path);
	assert(stable_pid && *stable_pid == pid);
	assert(SE3d{}.almost_equal(view.part_pose<Frame::EnvLocal>(pid), pose));

	{
		pxr::SdfChangeBlock outer_changes;
		assert(g.remove_part(pid));
		pxr::SdfPrimSpecHandle inactive_over = layer->GetPrimAtPath(path);
		assert(inactive_over);
		assert(inactive_over->GetSpecifier() != pxr::SdfSpecifierDef);
		assert(inactive_over->HasActive() && !inactive_over->GetActive());
		assert(weak_layer->GetPrimAtPath(path) == weak_spec);
		assert(!g.topology().parts().template find_key<PartId>(path));
	}

	pxr::UsdPrim removed = stage->GetPrimAtPath(path);
	assert(!removed || !removed.IsActive());
	assert(!g.topology().parts().template find_key<PartId>(path));
}

// When both the current and a weaker layer define a managed part, removal
// must retain and inactivate the existing current-layer spec rather than
// deleting it and revealing the weaker definition.
static void test_layered_overlapping_part_removal_reuses_current_spec() {
	auto weak_stage = make_stage();
	LegoAllocator weak_allocator{weak_stage};
	BrickPart brick = make_brick(2, 4, BrickHeightPerPlate, {255, 0, 0});
	auto [path, weak_colliders] =
	    weak_allocator.allocate_part_managed<PrototypeBrickAuthor>(RootEnvId,
	                                                               brick);
	assert(weak_colliders.size() == 2);
	pxr::SdfLayerHandle weak_layer = weak_stage->GetRootLayer();

	auto stage = make_stage();
	pxr::SdfLayerHandle layer = stage->GetRootLayer();
	layer->InsertSubLayerPath(weak_layer->GetIdentifier());
	LegoAllocator allocator{stage};
	auto [other_path, colliders] =
	    allocator.allocate_part_managed<PrototypeBrickAuthor>(RootEnvId, brick);
	assert(colliders.size() == 2);
	assert(other_path != path);
	PrototypeBrickAuthor{}(AuthoringContext{stage}, path, brick);
	pxr::SdfPrimSpecHandle current_spec = layer->GetPrimAtPath(path);
	assert(current_spec &&
	       current_spec->GetSpecifier() == pxr::SdfSpecifierDef);
	assert(weak_layer->GetPrimAtPath(path));

	G g{stage};
	const PartId *pid = g.topology().parts().template find_key<PartId>(path);
	assert(pid);
	assert(g.remove_part(*pid));
	assert(layer->GetPrimAtPath(path) == current_spec);
	assert(current_spec->HasActive() && !current_spec->GetActive());
	assert(weak_layer->GetPrimAtPath(path));
	assert(!g.topology().parts().template find_key<PartId>(path));
	assert(g.topology().parts().template find_key<PartId>(other_path));
}

// A strongest weaker Class keeps a deeper Def abstract, so removing the
// current Def must physically delete it rather than leave an inactive opinion.
static void test_layered_class_blocks_deeper_definition_on_removal() {
	auto weak_stage = make_stage();
	LegoAllocator weak_allocator{weak_stage};
	BrickPart brick = make_brick(2, 4, BrickHeightPerPlate, {255, 0, 0});
	auto [path, colliders] =
	    weak_allocator.allocate_part_managed<PrototypeBrickAuthor>(RootEnvId,
	                                                               brick);
	assert(colliders.size() == 2);
	pxr::SdfLayerHandle weak_layer = weak_stage->GetRootLayer();
	pxr::SdfPrimSpecHandle weak_spec = weak_layer->GetPrimAtPath(path);
	assert(weak_spec && weak_spec->GetSpecifier() == pxr::SdfSpecifierDef);

	auto middle_stage = make_stage();
	pxr::SdfLayerHandle middle_layer = middle_stage->GetRootLayer();
	middle_layer->InsertSubLayerPath(weak_layer->GetIdentifier());
	pxr::SdfPrimSpecHandle class_spec =
	    pxr::SdfCreatePrimInLayer(middle_layer, path);
	class_spec->SetSpecifier(pxr::SdfSpecifierClass);

	auto stage = make_stage();
	pxr::SdfLayerHandle layer = stage->GetRootLayer();
	layer->InsertSubLayerPath(middle_layer->GetIdentifier());
	PrototypeBrickAuthor{}(AuthoringContext{stage}, path, brick);
	assert(layer->GetPrimAtPath(path));

	G g{stage};
	const PartId *pid = g.topology().parts().template find_key<PartId>(path);
	assert(pid);
	assert(g.remove_part(*pid));
	assert(!layer->GetPrimAtPath(path));
	assert(middle_layer->GetPrimAtPath(path) == class_spec);
	assert(weak_layer->GetPrimAtPath(path) == weak_spec);
	pxr::UsdPrim remaining = stage->GetPrimAtPath(path);
	assert(remaining && remaining.IsAbstract());
	assert(!g.topology().parts().template find_key<PartId>(path));
}

// Removing a current definition over an already-inactive weaker definition
// must physically delete the current spec instead of retaining a redundant
// inactive opinion.
static void test_layered_inactive_lower_part_removal_deletes_current_spec() {
	auto weak_stage = make_stage();
	LegoAllocator weak_allocator{weak_stage};
	BrickPart brick = make_brick(2, 4, BrickHeightPerPlate, {255, 0, 0});
	auto [path, colliders] =
	    weak_allocator.allocate_part_managed<PrototypeBrickAuthor>(RootEnvId,
	                                                               brick);
	assert(colliders.size() == 2);
	pxr::SdfLayerHandle weak_layer = weak_stage->GetRootLayer();
	pxr::SdfPrimSpecHandle weak_spec = weak_layer->GetPrimAtPath(path);
	assert(weak_spec && weak_spec->GetSpecifier() == pxr::SdfSpecifierDef);
	weak_spec->SetActive(false);

	auto stage = make_stage();
	pxr::SdfLayerHandle layer = stage->GetRootLayer();
	layer->InsertSubLayerPath(weak_layer->GetIdentifier());
	PrototypeBrickAuthor{}(AuthoringContext{stage}, path, brick);
	pxr::SdfPrimSpecHandle current_spec = layer->GetPrimAtPath(path);
	assert(current_spec &&
	       current_spec->GetSpecifier() == pxr::SdfSpecifierDef);
	current_spec->SetActive(true);

	G g{stage};
	const PartId *pid = g.topology().parts().template find_key<PartId>(path);
	assert(pid);
	{
		pxr::SdfChangeBlock outer_changes;
		assert(g.remove_part(*pid));
		assert(!layer->GetPrimAtPath(path));
		assert(!g.topology().parts().template find_key<PartId>(path));
	}

	assert(weak_layer->GetPrimAtPath(path) == weak_spec);
	pxr::UsdPrim removed = stage->GetPrimAtPath(path);
	assert(!removed || !removed.IsActive());
	assert(!g.topology().parts().template find_key<PartId>(path));
}

// Disconnecting a connection defined only in a weaker layer must create the
// one necessary inactive over while leaving both endpoint definitions intact.
static void test_layered_lower_connection_disconnect() {
	auto weak_stage = make_stage();
	LegoAllocator weak_allocator{weak_stage};
	BrickPart brick = make_brick(2, 4, BrickHeightPerPlate, {255, 0, 0});
	auto [path_a, colliders_a] =
	    weak_allocator.allocate_part_managed<PrototypeBrickAuthor>(RootEnvId,
	                                                               brick);
	auto [path_b, colliders_b] =
	    weak_allocator.allocate_part_managed<PrototypeBrickAuthor>(RootEnvId,
	                                                               brick);
	assert(colliders_a.size() == 2 && colliders_b.size() == 2);
	pxr::SdfPath conn_path = weak_allocator.allocate_conn_managed(
	    path_a, BrickPart::StudId, path_b, BrickPart::HoleId, {});
	pxr::SdfLayerHandle weak_layer = weak_stage->GetRootLayer();
	pxr::SdfPrimSpecHandle weak_conn = weak_layer->GetPrimAtPath(conn_path);
	assert(weak_conn && weak_conn->GetSpecifier() == pxr::SdfSpecifierDef);

	auto stage = make_stage();
	pxr::SdfLayerHandle layer = stage->GetRootLayer();
	layer->InsertSubLayerPath(weak_layer->GetIdentifier());
	G g{stage};
	const ConnSegId *csid =
	    g.topology().connection_segments().template find_key<ConnSegId>(
	        conn_path);
	assert(csid);

	{
		pxr::SdfChangeBlock outer_changes;
		assert(V{g}.disconnect(*csid));
		pxr::SdfPrimSpecHandle inactive_over = layer->GetPrimAtPath(conn_path);
		assert(inactive_over);
		assert(inactive_over->GetSpecifier() != pxr::SdfSpecifierDef);
		assert(inactive_over->HasActive() && !inactive_over->GetActive());
		assert(weak_layer->GetPrimAtPath(conn_path) == weak_conn);
		assert(g.topology().connection_segments().empty());
	}

	pxr::UsdPrim removed = stage->GetPrimAtPath(conn_path);
	assert(!removed || !removed.IsActive());
	assert(g.topology().parts().size() == 2);
	assert(g.topology().connection_segments().empty());
}

// Existing graph mutations must fail before touching Sdf or topology when the
// chosen edit target has a stronger same-path local spec.
static void test_stronger_local_spec_rejects_graph_mutation() {
	auto weak_stage = make_stage();
	pxr::SdfLayerHandle weak_layer = weak_stage->GetRootLayer();
	auto stage = make_stage();
	pxr::SdfLayerHandle layer = stage->GetRootLayer();
	layer->InsertSubLayerPath(weak_layer->GetIdentifier());
	LegoAllocator allocator{stage};
	BrickPart brick = make_brick(2, 4, BrickHeightPerPlate, {255, 0, 0});
	auto [path, colliders] =
	    allocator.allocate_part_managed<PrototypeBrickAuthor>(RootEnvId, brick);
	assert(colliders.size() == 2);

	G g{stage};
	const PartId *pid_ptr =
	    g.topology().parts().template find_key<PartId>(path);
	assert(pid_ptr);
	PartId pid = *pid_ptr;
	V view{g};
	Transformd old_pose = view.part_pose<Frame::EnvLocal>(pid);
	stage->SetEditTarget(stage->GetEditTargetForLocalLayer(weak_layer));

	bool pose_threw = false;
	try {
		view.set_part_pose<Frame::EnvLocal>(
		    pid, {Eigen::Quaterniond::Identity(), {1.0, 2.0, 3.0}});
	} catch (const std::runtime_error &) {
		pose_threw = true;
	}
	assert(pose_threw);
	assert(!weak_layer->GetPrimAtPath(path));
	assert(SE3d{}.almost_equal(view.part_pose<Frame::EnvLocal>(pid), old_pose));

	bool removal_threw = false;
	try {
		(void)g.remove_part(pid);
	} catch (const std::runtime_error &) {
		removal_threw = true;
	}
	assert(removal_threw);
	assert(!weak_layer->GetPrimAtPath(path));
	assert(layer->GetPrimAtPath(path));
	const PartId *preserved =
	    g.topology().parts().template find_key<PartId>(path);
	assert(preserved && *preserved == pid);
}

static void test_resync_cross_env_connection_stays_unrealized() {
	auto stage = make_stage();

	BrickColor red{255, 0, 0};
	BrickColor green{0, 255, 0};
	BrickPart brickA = make_brick(2, 4, BrickHeightPerPlate, red);
	BrickPart brickB = make_brick(2, 4, BrickHeightPerPlate, green);

	EnvId stud_env = 41;
	EnvId hole_env = 42;
	create_env_root(stage, stud_env);
	create_env_root(stage, hole_env);

	G g(stage);

	auto addedA = add_part_with_path(g, stud_env, brickA);
	auto addedB = add_part_with_path(g, hole_env, brickB);
	assert(addedA.has_value() && addedB.has_value());
	pxr::SdfPath pathA = std::get<1>(*addedA);
	pxr::SdfPath pathB = std::get<1>(*addedB);

	ConnectionSegment cs{};
	pxr::SdfPath connPath =
	    path_for_env(stud_env).AppendChild(pxr::TfToken("CrossEnvResync"));
	author_connection(AuthoringContext{stage}, connPath, pathA,
	                  BrickPart::StudId, pathB, BrickPart::HoleId, cs);

	assert(g.topology().parts().size() == 2);
	assert(g.topology().connection_segments().size() == 0);
	assert(g.topology().connection_bundles().size() == 0);
	assert(g.unresolved_endpoint_paths().empty());

	auto unreal_conns = g.unrealized_connection_paths();
	assert(unreal_conns.size() == 1);
	assert(unreal_conns[0] == connPath);
}

// Deleting an unrealized managed connection prim from USD after the graph has
// seen it should remove the connection from bookkeeping and clear the
// corresponding unresolved endpoint paths.
static void test_resync_unrealized_connection_deleted_cleans_state() {
	auto stage = make_stage();
	LegoAllocator alloc(stage);

	pxr::SdfPath stud_path("/World/BrickA");
	pxr::SdfPath hole_path("/World/BrickB");
	ConnectionSegment cs{};
	pxr::SdfPath connPath = alloc.allocate_conn_managed(
	    stud_path, BrickPart::StudId, hole_path, BrickPart::HoleId, cs);

	G g(stage);

	assert(g.topology().parts().size() == 0);
	assert(g.topology().connection_segments().size() == 0);
	assert(g.topology().connection_bundles().size() == 0);

	auto unresolved_endpoints_before = g.unresolved_endpoint_paths();
	auto unreal_conns_before = g.unrealized_connection_paths();
	assert(unreal_conns_before.size() == 1);
	assert(unreal_conns_before[0] == connPath);
	assert(unresolved_endpoints_before.size() == 2);
	assert(contains_path(unresolved_endpoints_before, stud_path));
	assert(contains_path(unresolved_endpoints_before, hole_path));

	bool removed = alloc.deallocate_managed_conn(connPath);
	assert(removed);

	assert(g.topology().parts().size() == 0);
	assert(g.topology().connection_segments().size() == 0);
	assert(g.topology().connection_bundles().size() == 0);

	auto unresolved_endpoints_after = g.unresolved_endpoint_paths();
	auto unreal_conns_after = g.unrealized_connection_paths();
	assert(unreal_conns_after.empty());
	assert(unresolved_endpoints_after.empty());
}

// --------------------------- graph -> USD tests ---------------------------

// add_part should author a managed prim in USD and a corresponding part
// in the topology, for both RootEnvId (/World) and a regular environment.
static void test_add_part_graph_to_usd() {
	auto stage = make_stage();

	BrickColor red{255, 0, 0};
	BrickColor green{0, 255, 0};
	BrickPart brickA = make_brick(2, 4, BrickHeightPerPlate, red);
	BrickPart brickB = make_brick(2, 4, BrickHeightPerPlate, green);

	G g(stage);

	// RootEnvId -> /World/managed/Parts/...
	EnvId env_world = RootEnvId;
	auto pathA_opt = add_part_with_path(g, env_world, brickA);
	assert(pathA_opt.has_value());
	[[maybe_unused]] auto [ignored_pidA0, pathA] = *pathA_opt;

	pxr::UsdPrim primA = stage->GetPrimAtPath(pathA);
	assert(primA.IsValid());

	const PartId *pidA = g.topology().parts().find_key<PartId>(pathA);
	assert(pidA);

	// Regular env -> /World/envs/env_X/managed/Parts/...
	EnvId env_id = 10;
	create_env_root(stage, env_id);
	auto pathB_opt = add_part_with_path(g, env_id, brickB);
	assert(pathB_opt.has_value());
	[[maybe_unused]] auto [ignored_pidB0, pathB] = *pathB_opt;

	pxr::UsdPrim primB = stage->GetPrimAtPath(pathB);
	assert(primB.IsValid());

	const PartId *pidB = g.topology().parts().find_key<PartId>(pathB);
	assert(pidB);

	// Two realized parts, no connections, nothing unrealized.
	assert(g.topology().parts().size() == 2);
	assert(g.topology().connection_segments().size() == 0);
	assert(g.topology().connection_bundles().size() == 0);
	assert(g.unresolved_endpoint_paths().empty());
	assert(g.unrealized_connection_paths().empty());
}

// remove_part on a managed part with no connections should:
// - remove the prim from USD
// - remove the part from the topology
// - return true the first time and false on repeated calls.
static void test_remove_part_no_connections_graph_api() {
	auto stage = make_stage();

	BrickColor red{255, 0, 0};
	BrickColor green{0, 255, 0};
	BrickPart brickA = make_brick(2, 4, BrickHeightPerPlate, red);
	BrickPart brickB = make_brick(2, 4, BrickHeightPerPlate, green);

	G g(stage);

	EnvId env_id = 3;
	create_env_root(stage, env_id);

	auto pathA_opt = add_part_with_path(g, env_id, brickA);
	auto pathB_opt = add_part_with_path(g, env_id, brickB);
	assert(pathA_opt.has_value() && pathB_opt.has_value());
	[[maybe_unused]] auto [ignored_pidA1, pathA] = *pathA_opt;
	[[maybe_unused]] auto [ignored_pidB1, pathB] = *pathB_opt;

	assert(g.topology().parts().size() == 2);

	// Remove B, which has no connections.
	bool removedB = g.remove_part(ignored_pidB1);
	assert(removedB);
	assert(g.topology().parts().size() == 1);
	assert(!stage->GetPrimAtPath(pathB).IsValid());
	assert(!stage->GetRootLayer()->GetPrimAtPath(pathB));

	// Second attempt: nothing to remove -> false, no further changes.
	bool removedB_again = g.remove_part(ignored_pidB1);
	assert(!removedB_again);
	assert(g.topology().parts().size() == 1);
	assert(stage->GetPrimAtPath(pathA).IsValid());
}

// remove_part on a recognized but unmanaged part should return false and leave
// both USD and graph state unchanged.
static void test_remove_part_unmanaged_returns_false() {
	auto stage = make_stage();

	BrickColor red{255, 0, 0};
	BrickPart brick = make_brick(2, 4, BrickHeightPerPlate, red);

	// Author a brick directly under /World via PrototypeBrickAuthor, which
	// is NOT under any managed group; initial_sync should still recognize it.
	pxr::SdfPath unmanaged_path("/World/FreeBrick");
	PrototypeBrickAuthor{}(AuthoringContext{stage}, unmanaged_path, brick);

	G g(stage);

	assert(g.topology().parts().size() == 1);

	// remove_part should fail for unmanaged bricks and leave state intact.
	const PartId *pid =
	    g.topology().parts().template find_key<PartId>(unmanaged_path);
	assert(pid);
	bool removed = g.remove_part(*pid);
	assert(!removed);
	assert(g.topology().parts().size() == 1);
	assert(stage->GetPrimAtPath(unmanaged_path).IsValid());
}

static void test_part_editor_environment_and_ownership_contract() {
	auto stage = make_stage();
	constexpr EnvId env_id = 70;
	constexpr EnvId other_env_id = 71;
	create_env_root(stage, env_id);
	create_env_root(stage, other_env_id);

	const BrickPart unmanaged_part =
	    make_brick(2, 4, BrickHeightPerPlate, BrickColor{0, 0, 255});
	const pxr::SdfPath unmanaged_path =
	    path_for_env(env_id).AppendChild(pxr::TfToken{"UnmanagedPart"});
	PrototypeBrickAuthor{}(AuthoringContext{stage}, unmanaged_path,
	                       unmanaged_part);

	G g(stage);
	V view{g};
	PartEditor editor{view, EnvSelection{env_id}};
	PartEditor other_env_editor{view, EnvSelection{other_env_id}};

	const PartId *unmanaged_pid_ptr =
	    g.topology().parts().template find_key<PartId>(unmanaged_path);
	assert(unmanaged_pid_ptr);
	const PartId unmanaged_pid = *unmanaged_pid_ptr;

	const BrickPart stud_part =
	    make_brick(2, 4, BrickHeightPerPlate, BrickColor{255, 0, 0});
	const BrickPart hole_part =
	    make_brick(2, 4, BrickHeightPerPlate, BrickColor{0, 255, 0});
	auto stud_pid = editor.provision_part(stud_part);
	auto hole_pid = editor.provision_part(hole_part);
	assert(stud_pid && hole_pid);
	assert(*stud_pid != *hole_pid);
	assert(view.part_env_id(*stud_pid) == env_id);
	assert(view.part_env_id(*hole_pid) == env_id);

	const pxr::SdfPath stud_path =
	    g.topology().parts().template key_of<pxr::SdfPath>(*stud_pid);
	const pxr::SdfPath hole_path =
	    g.topology().parts().template key_of<pxr::SdfPath>(*hole_pid);
	const auto *stored_stud =
	    g.topology().parts().template find_value<UsdPartWrapper<BrickPart>>(
	        *stud_pid);
	const auto *stored_hole =
	    g.topology().parts().template find_value<UsdPartWrapper<BrickPart>>(
	        *hole_pid);
	assert(stored_stud && stored_hole);
	assert(stored_stud->wrapped() == stud_part);
	assert(stored_hole->wrapped() == hole_part);

	auto out_of_scope = other_env_editor.release_part(*stud_pid);
	assert(!out_of_scope);
	assert(out_of_scope.error() == ReleasePartError::OutOfScope);
	assert(g.topology().parts().contains(*stud_pid));
	assert(stage->GetPrimAtPath(stud_path).IsValid());

	auto not_owned = editor.release_part(unmanaged_pid);
	assert(!not_owned);
	assert(not_owned.error() == ReleasePartError::NotOwned);
	assert(g.topology().parts().contains(unmanaged_pid));
	assert(stage->GetPrimAtPath(unmanaged_path).IsValid());

	ConnectionSegment segment{};
	auto connected = view.connect({*stud_pid, BrickPart::StudId},
	                              {*hole_pid, BrickPart::HoleId}, segment,
	                              AlignPolicy::None);
	assert(connected);
	const pxr::SdfPath connection_path =
	    g.topology().connection_segments().template key_of<pxr::SdfPath>(
	        *connected);
	assert(stage->GetPrimAtPath(connection_path).IsValid());

	auto released = editor.release_part(*stud_pid);
	assert(released);
	assert(!g.topology().parts().contains(*stud_pid));
	assert(g.topology().parts().contains(*hole_pid));
	assert(!g.topology().connection_segments().contains(*connected));
	assert(!stage->GetPrimAtPath(stud_path).IsValid());
	assert(stage->GetPrimAtPath(hole_path).IsValid());
	assert(!stage->GetPrimAtPath(connection_path).IsValid());

	auto stale_release = editor.release_part(*stud_pid);
	assert(!stale_release);
	assert(stale_release.error() == ReleasePartError::NoSuchPart);

	auto replacement_pid = editor.provision_part(stud_part);
	assert(replacement_pid);
	assert(*replacement_pid != *stud_pid);
	assert(view.part_env_id(*replacement_pid) == env_id);
	const auto *stored_replacement =
	    g.topology().parts().template find_value<UsdPartWrapper<BrickPart>>(
	        *replacement_pid);
	assert(stored_replacement);
	assert(stored_replacement->wrapped() == stud_part);
}

static void test_authored_mass_properties_roundtrip_inertia_tensor() {
	auto stage = make_stage();
	MetricSystem metrics(stage);

	auto assert_mass_properties = [&](const BrickPart &brick,
	                                  const pxr::SdfPath &path) {
		SimpleBrickAuthor{}(AuthoringContext{stage}, path, brick);

		pxr::UsdPrim prim = stage->GetPrimAtPath(path);
		assert(prim);

		float mass_u{};
		pxr::GfVec3f com_u_gf;
		bool got_mass =
		    prim.GetAttribute(pxr::UsdPhysicsTokens->physicsMass).Get(&mass_u);
		bool got_com =
		    prim.GetAttribute(pxr::UsdPhysicsTokens->physicsCenterOfMass)
		        .Get(&com_u_gf);
		assert(got_mass && got_com);

		double expected_mass_u = metrics.from_kg(brick.mass());
		Eigen::Vector3d expected_com_u = metrics.from_m(brick.com());
		Eigen::Matrix3d expected_inertia_u =
		    metrics.from_kgm2(brick.inertia_tensor());
		Eigen::Vector3d com_u = as<Eigen::Vector3d>(com_u_gf);
		Eigen::Matrix3d reconstructed_inertia_u =
		    reconstruct_local_inertia_tensor(prim);

		assert(std::abs(static_cast<double>(mass_u) - expected_mass_u) <= 1e-6);
		assert((com_u - expected_com_u).norm() <= 1e-6);
		assert(almost_equal(reconstructed_inertia_u, expected_inertia_u));
	};

	BrickColor red{255, 0, 0};
	assert_mass_properties(make_brick(BrickUnit{4}, BrickUnit{2},
	                                  PlateUnit{BrickHeightPerPlate}, red),
	                       pxr::SdfPath("/World/RegularBrick"));
	assert_mass_properties(
	    make_brick(BrickUnit{6}, BrickUnit{12}, PlateUnit{27}, red),
	    pxr::SdfPath("/World/NonRegularBrick"));
}

// Helper behavior: with only a managed connection authored in USD that
// references non-existent parts, the graph should report one unrealized
// connection and two unresolved endpoint paths, and no realized topology.
static void test_unrealized_helpers_for_managed_connection_only() {
	auto stage = make_stage();

	// Author a managed connection under /World/managed/Conns that references
	// two brick paths that do not exist yet.
	LegoAllocator alloc(stage);
	pxr::SdfPath stud_path("/World/BrickA");
	pxr::SdfPath hole_path("/World/BrickB");
	ConnectionSegment cs{};
	pxr::SdfPath connPath = alloc.allocate_conn_managed(
	    stud_path, BrickPart::StudId, hole_path, BrickPart::HoleId, cs);

	G g(stage);

	// No realized topology yet.
	assert(g.topology().parts().size() == 0);
	assert(g.topology().connection_segments().size() == 0);
	assert(g.topology().connection_bundles().size() == 0);

	auto unresolved_endpoints = g.unresolved_endpoint_paths();
	auto unreal_conns = g.unrealized_connection_paths();

	assert(unreal_conns.size() == 1);
	assert(unreal_conns[0] == connPath);
	assert(unresolved_endpoints.size() == 2);
	assert(contains_path(unresolved_endpoints, stud_path));
	assert(contains_path(unresolved_endpoints, hole_path));
}

// remove_part on a realized part that participates in an unrealized
// managed connection should:
// - remove the part prim from USD
// - remove the unrealized connection prim from USD
// - clean up unrealized bookkeeping so that there are no lingering
//   unresolved endpoint paths or unrealized connections.
static void test_remove_part_with_unrealized_connection() {
	auto stage = make_stage();
	LegoAllocator alloc(stage);

	BrickColor red{255, 0, 0};
	BrickPart brickA = make_brick(2, 4, BrickHeightPerPlate, red);

	EnvId env_id = 5;
	create_env_root(stage, env_id);

	// Realized brick part at a managed path.
	auto alloc_result =
	    alloc.allocate_part_managed<PrototypeBrickAuthor>(env_id, brickA);
	pxr::SdfPath part_path = std::get<0>(alloc_result);

	// Hole path lives in the same env, but we deliberately do not
	// author a brick there so that the connection is unrealized.
	pxr::SdfPath hole_path = path_for_env(env_id)
	                             .AppendChild(pxr::TfToken("managed"))
	                             .AppendChild(pxr::TfToken("Parts"))
	                             .AppendChild(pxr::TfToken("HoleOnly"));

	// Author a managed connection between part_path and hole_path.
	ConnectionSegment cs{};
	pxr::SdfPath conn_path = path_for_env(env_id)
	                             .AppendChild(pxr::TfToken("managed"))
	                             .AppendChild(pxr::TfToken("Conns"))
	                             .AppendChild(pxr::TfToken("ConnUnrealized"));

	// When using allocate_conn_unmanaged, caller must ensure the parent
	// hierarchy exists in USD so that traversal can see the prim.
	{
		auto layer = stage->GetEditTarget().GetLayer();
		pxr::SdfPath managed_root =
		    path_for_env(env_id).AppendChild(pxr::TfToken("managed"));
		if (!layer->GetPrimAtPath(managed_root)) {
			pxr::SdfChangeBlock _changes;
			auto managed_prim = pxr::SdfCreatePrimInLayer(layer, managed_root);
			managed_prim->SetSpecifier(pxr::SdfSpecifierDef);
			managed_prim->SetTypeName(pxr::UsdGeomTokens->Scope);
		}
		pxr::SdfPath conns_root =
		    managed_root.AppendChild(pxr::TfToken("Conns"));
		if (!layer->GetPrimAtPath(conns_root)) {
			pxr::SdfChangeBlock _changes;
			auto conns_prim = pxr::SdfCreatePrimInLayer(layer, conns_root);
			conns_prim->SetSpecifier(pxr::SdfSpecifierDef);
			conns_prim->SetTypeName(pxr::UsdGeomTokens->Scope);
		}
	}

	alloc.allocate_conn_unmanaged(conn_path, part_path, BrickPart::StudId,
	                              hole_path, BrickPart::HoleId, cs);

	G g(stage);

	// initial_sync: part_path is realized, hole_path is not; the connection
	// is therefore unrealized.
	assert(g.topology().parts().size() == 1);
	assert(g.topology().connection_segments().size() == 0);
	assert(g.topology().connection_bundles().size() == 0);

	auto unresolved_endpoints_before = g.unresolved_endpoint_paths();
	auto unreal_conns_before = g.unrealized_connection_paths();
	assert(unreal_conns_before.size() == 1);
	assert(unreal_conns_before[0] == conn_path);
	// Only the missing endpoint should appear as unresolved.
	assert(!contains_path(unresolved_endpoints_before, part_path));
	assert(contains_path(unresolved_endpoints_before, hole_path));

	// Now remove the realized part via the graph API.
	const PartId *pid =
	    g.topology().parts().template find_key<PartId>(part_path);
	assert(pid);
	bool removed = g.remove_part(*pid);
	assert(removed);

	// The part prim and connection prim should be gone from USD.
	assert(!stage->GetPrimAtPath(part_path).IsValid());
	assert(!stage->GetPrimAtPath(conn_path).IsValid());

	// No realized topology and no unrealized bookkeeping left that
	// refers to the removed part or connection.
	assert(g.topology().parts().size() == 0);
	assert(g.topology().connection_segments().size() == 0);
	assert(g.topology().connection_bundles().size() == 0);

	auto unresolved_endpoints_after = g.unresolved_endpoint_paths();
	auto unreal_conns_after = g.unrealized_connection_paths();
	assert(unreal_conns_after.empty());
	assert(!contains_path(unresolved_endpoints_after, part_path));
	assert(!contains_path(unresolved_endpoints_after, hole_path));
}

// TopologyView::connect() should create a managed connection prim and
// corresponding topology state; disconnect() should tear both down.
static void test_connect_and_disconnect_realized_view_api() {
	auto stage = make_stage();

	BrickColor red{255, 0, 0};
	BrickColor green{0, 255, 0};
	BrickPart brickA = make_brick(2, 4, BrickHeightPerPlate, red);
	BrickPart brickB = make_brick(2, 4, BrickHeightPerPlate, green);

	G g(stage);

	EnvId env_id = 7;
	create_env_root(stage, env_id);

	auto pathA_opt = add_part_with_path(g, env_id, brickA);
	auto pathB_opt = add_part_with_path(g, env_id, brickB);
	assert(pathA_opt.has_value() && pathB_opt.has_value());
	[[maybe_unused]] auto [ignored_pidA2, pathA] = *pathA_opt;
	[[maybe_unused]] auto [ignored_pidB2, pathB] = *pathB_opt;

	const PartId *pidA = g.topology().parts().find_key<PartId>(pathA);
	const PartId *pidB = g.topology().parts().find_key<PartId>(pathB);
	assert(pidA && pidB);

	InterfaceRef stud_if{*pidA, BrickPart::StudId};
	InterfaceRef hole_if{*pidB, BrickPart::HoleId};
	ConnectionSegment cs{};

	V view{g};
	auto connected = view.connect(stud_if, hole_if, cs);
	assert(connected.has_value());
	ConnSegId csid = *connected;
	const pxr::SdfPath &connPath =
	    g.topology().connection_segments().template key_of<pxr::SdfPath>(csid);

	// Graph topology should now have exactly one realized connection.
	assert(g.topology().connection_segments().size() == 1);
	assert(g.topology().connection_bundles().size() == 1);

	using PW = UsdPartWrapper<BrickPart>;
	const PW *pA = g.topology().parts().find_value<PW>(*pidA);
	const PW *pB = g.topology().parts().find_value<PW>(*pidB);
	assert(pA && pB);
	assert_brick_colliders(*pA, pathA);
	assert_brick_colliders(*pB, pathB);
	assert(pA->outgoings().size() == 1);
	assert(pB->incomings().size() == 1);
	assert(pA->neighbor_parts().contains(*pidB));
	assert(pB->neighbor_parts().contains(*pidA));

	pxr::UsdPrim connPrim = stage->GetPrimAtPath(connPath);
	assert(connPrim.IsValid());

	// disconnect should succeed and tear down both USD and topology state.
	auto disconnected = view.disconnect(csid);
	assert(disconnected);

	assert(!stage->GetPrimAtPath(connPath).IsValid());
	assert(!stage->GetRootLayer()->GetPrimAtPath(connPath));
	assert(g.topology().connection_segments().size() == 0);
	assert(g.topology().connection_bundles().size() == 0);

	pA = g.topology().parts().find_value<PW>(*pidA);
	pB = g.topology().parts().find_value<PW>(*pidB);
	assert(pA && pB);
	assert(pA->outgoings().size() == 0);
	assert(pB->incomings().size() == 0);
	assert(!pA->neighbor_parts().contains(*pidB));
	assert(!pB->neighbor_parts().contains(*pidA));

	// No unrealized connections should be left behind.
	assert(g.unrealized_connection_paths().empty());
}

// TopologyView::connect() given InterfaceRefs that do not map to any
// existing parts in the topology should fail and author no USD connection
// prim.
static void test_connect_invalid_endpoints_returns_error() {
	auto stage = make_stage();
	G g(stage);

	InterfaceRef bad_stud{PartId{123u}, BrickPart::StudId};
	InterfaceRef bad_hole{PartId{456u}, BrickPart::HoleId};
	ConnectionSegment cs{};

	V view{g};
	auto connected = view.connect(bad_stud, bad_hole, cs);
	assert(!connected.has_value());
	assert(connected.error() == ConnectError::NoSuchEndpoint);
}

static void test_connect_cross_env_returns_error_without_pose_changes() {
	auto stage = make_stage();
	G g(stage);

	BrickColor red{255, 0, 0};
	BrickColor green{0, 255, 0};
	BrickPart brickA = make_brick(2, 4, BrickHeightPerPlate, red);
	BrickPart brickB = make_brick(2, 4, BrickHeightPerPlate, green);

	EnvId stud_env = 51;
	EnvId hole_env = 52;
	create_env_root(stage, stud_env);
	create_env_root(stage, hole_env);

	auto addedA = add_part_with_path(g, stud_env, brickA);
	auto addedB = add_part_with_path(g, hole_env, brickB);
	assert(addedA.has_value() && addedB.has_value());
	pxr::SdfPath pathA = std::get<1>(*addedA);
	pxr::SdfPath pathB = std::get<1>(*addedB);

	const PartId *pidA = g.topology().parts().find_key<PartId>(pathA);
	const PartId *pidB = g.topology().parts().find_key<PartId>(pathB);
	assert(pidA && pidB);

	Eigen::Quaterniond qA(
	    Eigen::AngleAxisd(0.25 * std::numbers::pi, Eigen::Vector3d::UnitY()));
	Eigen::Vector3d tA(0.3, -0.1, 0.2);
	Transformd T_env_A{qA, tA};

	Eigen::Quaterniond qB(
	    Eigen::AngleAxisd(-0.15 * std::numbers::pi, Eigen::Vector3d::UnitZ()));
	Eigen::Vector3d tB(-0.2, 0.4, 0.1);
	Transformd T_env_B{qB, tB};

	V view{g};
	view.set_component_pose<Frame::EnvLocal>(*pidA, T_env_A);
	view.set_component_pose<Frame::EnvLocal>(*pidB, T_env_B);
	Transformd poseA_before = view.part_pose<Frame::EnvLocal>(*pidA);
	Transformd poseB_before = view.part_pose<Frame::EnvLocal>(*pidB);

	InterfaceRef stud_if{*pidA, BrickPart::StudId};
	InterfaceRef hole_if{*pidB, BrickPart::HoleId};
	ConnectionSegment cs{};
	auto connected =
	    view.connect(stud_if, hole_if, cs, AlignPolicy::MoveHoleComponent);
	assert(!connected.has_value());
	assert(connected.error() == ConnectError::InconsistentEnv);

	Transformd poseA_after = view.part_pose<Frame::EnvLocal>(*pidA);
	Transformd poseB_after = view.part_pose<Frame::EnvLocal>(*pidB);
	assert(SE3d{}.almost_equal(poseA_before, poseA_after));
	assert(SE3d{}.almost_equal(poseB_before, poseB_after));

	assert(g.topology().connection_segments().size() == 0);
	assert(g.topology().connection_bundles().size() == 0);
	assert(g.unrealized_connection_paths().empty());

	std::size_t connection_prim_count = 0;
	for (pxr::UsdPrim prim : stage->Traverse()) {
		if (prim.GetTypeName() == LegoTokens->Connection) {
			connection_prim_count++;
		}
	}
	assert(connection_prim_count == 0);
}

static void test_rejected_aligned_connect_preserves_poses() {
	auto stage = make_stage();
	G g(stage);

	BrickColor red{255, 0, 0};
	BrickColor green{0, 255, 0};
	BrickPart brickA = make_brick(2, 4, BrickHeightPerPlate, red);
	BrickPart brickB = make_brick(2, 4, BrickHeightPerPlate, green);

	EnvId env_id = 53;
	create_env_root(stage, env_id);
	auto addedA = add_part_with_path(g, env_id, brickA);
	auto addedB = add_part_with_path(g, env_id, brickB);
	assert(addedA.has_value() && addedB.has_value());
	PartId pidA = std::get<0>(*addedA);
	PartId pidB = std::get<0>(*addedB);

	Eigen::Quaterniond qA(
	    Eigen::AngleAxisd(0.25 * std::numbers::pi, Eigen::Vector3d::UnitY()));
	Eigen::Vector3d tA(0.3, -0.1, 0.2);
	Transformd T_env_A{qA, tA};
	Eigen::Quaterniond qB(
	    Eigen::AngleAxisd(-0.15 * std::numbers::pi, Eigen::Vector3d::UnitZ()));
	Eigen::Vector3d tB(-0.2, 0.4, 0.1);
	Transformd T_env_B{qB, tB};

	V view{g};
	view.set_component_pose<Frame::EnvLocal>(pidA, T_env_A);
	view.set_component_pose<Frame::EnvLocal>(pidB, T_env_B);
	Transformd poseA_before = view.part_pose<Frame::EnvLocal>(pidA);
	Transformd poseB_before = view.part_pose<Frame::EnvLocal>(pidB);

	ConnectionSegment no_overlap{};
	no_overlap.offset = Eigen::Vector2i{0, brickA.W()};
	auto connected =
	    view.connect({pidA, BrickPart::StudId}, {pidB, BrickPart::HoleId},
	                 no_overlap, AlignPolicy::MoveHoleComponent);
	assert(!connected.has_value());
	assert(connected.error() == ConnectError::NoOverlap);

	Transformd poseA_after = view.part_pose<Frame::EnvLocal>(pidA);
	Transformd poseB_after = view.part_pose<Frame::EnvLocal>(pidB);
	assert(SE3d{}.almost_equal(poseA_before, poseA_after));
	assert(SE3d{}.almost_equal(poseB_before, poseB_after));
	assert(g.topology().connection_segments().empty());
	assert(g.topology().connection_bundles().empty());
	assert(g.unrealized_connection_paths().empty());

	std::size_t connection_prim_count = 0;
	for (pxr::UsdPrim prim : stage->Traverse()) {
		if (prim.GetTypeName() == LegoTokens->Connection) {
			connection_prim_count++;
		}
	}
	assert(connection_prim_count == 0);
}

// connect() with AlignPolicy::MoveHoleComponent should:
// - keep the stud's connected component pose fixed (when it already has
//   an env-local pose),
// - move the hole's connected component so that the gain-graph relative
//   transform between stud and hole is satisfied in env coordinates.
static void test_connect_align_move_hole_component() {
	auto stage = make_stage();
	G g(stage);

	BrickColor red{255, 0, 0};
	BrickColor green{0, 255, 0};
	BrickPart brickA = make_brick(2, 4, BrickHeightPerPlate, red);
	BrickPart brickB = make_brick(2, 4, BrickHeightPerPlate, green);

	EnvId env_id = 11;
	create_env_root(stage, env_id);

	auto pathA_opt = add_part_with_path(g, env_id, brickA);
	auto pathB_opt = add_part_with_path(g, env_id, brickB);
	assert(pathA_opt.has_value() && pathB_opt.has_value());
	[[maybe_unused]] auto [ignored_pidA3, pathA] = *pathA_opt;
	[[maybe_unused]] auto [ignored_pidB3, pathB] = *pathB_opt;

	const PartId *pidA = g.topology().parts().find_key<PartId>(pathA);
	const PartId *pidB = g.topology().parts().find_key<PartId>(pathB);
	assert(pidA && pidB);

	// Give the stud's connected component (A) a non-trivial env-local pose.
	Eigen::Quaterniond qA(
	    Eigen::AngleAxisd(0.35 * std::numbers::pi, Eigen::Vector3d::UnitX()));
	Eigen::Vector3d tA(0.1, -0.2, 0.3);
	Transformd T_env_A{qA, tA};

	V view{g};
	view.set_component_pose<Frame::EnvLocal>(*pidA, T_env_A);

	// Record the stud's env-local pose before connect.
	Transformd T_env_A_before = view.part_pose<Frame::EnvLocal>(*pidA);

	// Connect A (stud) to B (hole) and let connect() move hole's CC.
	InterfaceRef stud_if{*pidA, BrickPart::StudId};
	InterfaceRef hole_if{*pidB, BrickPart::HoleId};
	ConnectionSegment cs{};
	auto connected =
	    view.connect(stud_if, hole_if, cs, AlignPolicy::MoveHoleComponent);
	assert(connected.has_value());

	// After connect, A's env pose must be unchanged.
	Transformd T_env_A_after = view.part_pose<Frame::EnvLocal>(*pidA);
	Transformd T_env_B_after = view.part_pose<Frame::EnvLocal>(*pidB);

	const auto &[qA_before, tA_before] = T_env_A_before;
	const auto &[qA_after, tA_after] = T_env_A_after;
	assert(
	    almost_equal(as<pxr::GfQuatd>(qA_before), as<pxr::GfQuatd>(qA_after)));
	assert(
	    almost_equal(as<pxr::GfVec3d>(tA_before), as<pxr::GfVec3d>(tA_after)));

	// The env-local transform between A and B must match the gain-graph
	// prediction {}^{A}T_B.
	auto T_A_B_opt =
	    TopologyView{g.topology()}.lookup_topology_transform<PartId>(*pidA,
	                                                                 *pidB);
	assert(T_A_B_opt.has_value());
	const Transformd &T_A_B_graph = *T_A_B_opt;

	// {}^{A}T_B_read = {}^{A}T_env^{-1} * {}^{env}T_B
	Transformd T_A_B_read =
	    SE3d{}.project(inverse(T_env_A_after) * T_env_B_after);

	const auto &[q_graph, t_graph] = T_A_B_graph;
	const auto &[q_read, t_read] = T_A_B_read;

	assert(almost_equal(as<pxr::GfQuatd>(q_read), as<pxr::GfQuatd>(q_graph)));
	assert(almost_equal(as<pxr::GfVec3d>(t_read), as<pxr::GfVec3d>(t_graph)));
}

// connect() with AlignPolicy::MoveStudComponent should:
// - keep the hole's connected component pose fixed (when it already has
//   an env-local pose),
// - move the stud's connected component so that the gain-graph relative
//   transform between stud and hole is satisfied in env coordinates.
static void test_connect_align_move_stud_component() {
	auto stage = make_stage();
	G g(stage);

	BrickColor red{255, 0, 0};
	BrickColor green{0, 255, 0};
	BrickPart brickA = make_brick(2, 4, BrickHeightPerPlate, red);
	BrickPart brickB = make_brick(2, 4, BrickHeightPerPlate, green);

	EnvId env_id = 12;
	create_env_root(stage, env_id);

	auto pathA_opt = add_part_with_path(g, env_id, brickA);
	auto pathB_opt = add_part_with_path(g, env_id, brickB);
	assert(pathA_opt.has_value() && pathB_opt.has_value());
	[[maybe_unused]] auto [ignored_pidA4, pathA] = *pathA_opt;
	[[maybe_unused]] auto [ignored_pidB4, pathB] = *pathB_opt;

	const PartId *pidA = g.topology().parts().find_key<PartId>(pathA);
	const PartId *pidB = g.topology().parts().find_key<PartId>(pathB);
	assert(pidA && pidB);

	// Give the hole's connected component (B) a non-trivial env-local pose.
	Eigen::Quaterniond qB(
	    Eigen::AngleAxisd(-0.2 * std::numbers::pi, Eigen::Vector3d::UnitZ()));
	Eigen::Vector3d tB(-0.4, 0.5, 0.2);
	Transformd T_env_B{qB, tB};

	V view{g};
	view.set_component_pose<Frame::EnvLocal>(*pidB, T_env_B);
	Transformd T_env_B_before = view.part_pose<Frame::EnvLocal>(*pidB);

	// Connect A (stud) to B (hole) and let connect() move stud's CC.
	InterfaceRef stud_if{*pidA, BrickPart::StudId};
	InterfaceRef hole_if{*pidB, BrickPart::HoleId};
	ConnectionSegment cs{};
	auto connected =
	    view.connect(stud_if, hole_if, cs, AlignPolicy::MoveStudComponent);
	assert(connected.has_value());

	Transformd T_env_A_after = view.part_pose<Frame::EnvLocal>(*pidA);
	Transformd T_env_B_after = view.part_pose<Frame::EnvLocal>(*pidB);

	// Hole's env pose must be unchanged.
	const auto &[qB_before, tB_before] = T_env_B_before;
	const auto &[qB_after, tB_after] = T_env_B_after;
	assert(
	    almost_equal(as<pxr::GfQuatd>(qB_before), as<pxr::GfQuatd>(qB_after)));
	assert(
	    almost_equal(as<pxr::GfVec3d>(tB_before), as<pxr::GfVec3d>(tB_after)));

	// Stud's env pose must agree with the gain-graph:
	// {}^{env}T_A_expected = {}^{env}T_B * ({}^{A}T_B)^{-1}
	auto T_A_B_opt =
	    TopologyView{g.topology()}.lookup_topology_transform<PartId>(*pidA,
	                                                                 *pidB);
	assert(T_A_B_opt.has_value());
	const Transformd &T_A_B_graph = *T_A_B_opt;
	Transformd T_env_A_expected =
	    SE3d{}.project(T_env_B_after * inverse(T_A_B_graph));

	const auto &[qA_exp, tA_exp] = T_env_A_expected;
	const auto &[qA_after, tA_after2] = T_env_A_after;

	assert(almost_equal(as<pxr::GfQuatd>(qA_after), as<pxr::GfQuatd>(qA_exp)));
	assert(almost_equal(as<pxr::GfVec3d>(tA_after2), as<pxr::GfVec3d>(tA_exp)));
}

// connect() with AlignPolicy::None should not change env-local poses of either
// connected component; it should only add topology + USD connection prim.
static void test_connect_align_policy_none_preserves_env_poses() {
	auto stage = make_stage();
	G g(stage);

	BrickColor red{255, 0, 0};
	BrickColor green{0, 255, 0};
	BrickPart brickA = make_brick(2, 4, BrickHeightPerPlate, red);
	BrickPart brickB = make_brick(2, 4, BrickHeightPerPlate, green);

	EnvId env_id = 13;
	create_env_root(stage, env_id);

	auto pathA_opt = add_part_with_path(g, env_id, brickA);
	auto pathB_opt = add_part_with_path(g, env_id, brickB);
	assert(pathA_opt.has_value() && pathB_opt.has_value());
	[[maybe_unused]] auto [ignored_pidA5, pathA] = *pathA_opt;
	[[maybe_unused]] auto [ignored_pidB5, pathB] = *pathB_opt;

	const PartId *pidA = g.topology().parts().find_key<PartId>(pathA);
	const PartId *pidB = g.topology().parts().find_key<PartId>(pathB);
	assert(pidA && pidB);

	// Give both components distinct env-local poses while they are still
	// disconnected.
	Eigen::Quaterniond qA(
	    Eigen::AngleAxisd(0.1 * std::numbers::pi, Eigen::Vector3d::UnitY()));
	Eigen::Vector3d tA(0.2, 0.1, -0.3);
	Transformd T_env_A{qA, tA};

	Eigen::Quaterniond qB(
	    Eigen::AngleAxisd(-0.3 * std::numbers::pi, Eigen::Vector3d::UnitX()));
	Eigen::Vector3d tB(-0.5, 0.4, 0.6);
	Transformd T_env_B{qB, tB};

	V view{g};
	view.set_component_pose<Frame::EnvLocal>(*pidA, T_env_A);
	view.set_component_pose<Frame::EnvLocal>(*pidB, T_env_B);
	Transformd T_env_A_before = view.part_pose<Frame::EnvLocal>(*pidA);
	Transformd T_env_B_before = view.part_pose<Frame::EnvLocal>(*pidB);

	InterfaceRef stud_if{*pidA, BrickPart::StudId};
	InterfaceRef hole_if{*pidB, BrickPart::HoleId};
	ConnectionSegment cs{};
	auto connected = view.connect(stud_if, hole_if, cs, AlignPolicy::None);
	assert(connected.has_value());

	Transformd T_env_A_after = view.part_pose<Frame::EnvLocal>(*pidA);
	Transformd T_env_B_after = view.part_pose<Frame::EnvLocal>(*pidB);

	const auto &[qA_before, tA_before] = T_env_A_before;
	const auto &[qA_after, tA_after2] = T_env_A_after;
	assert(
	    almost_equal(as<pxr::GfQuatd>(qA_before), as<pxr::GfQuatd>(qA_after)));
	assert(
	    almost_equal(as<pxr::GfVec3d>(tA_before), as<pxr::GfVec3d>(tA_after2)));

	const auto &[qB_before, tB_before] = T_env_B_before;
	const auto &[qB_after, tB_after] = T_env_B_after;
	assert(
	    almost_equal(as<pxr::GfQuatd>(qB_before), as<pxr::GfQuatd>(qB_after)));
	assert(
	    almost_equal(as<pxr::GfVec3d>(tB_before), as<pxr::GfVec3d>(tB_after)));
}

// disconnect() distinguishes an unknown ID from a realized connection outside
// the editor's ownership, without affecting state in either case.
static void test_disconnect_errors_leave_state_unchanged() {
	auto stage = make_stage();
	G g(stage);

	// Unknown connection ID.
	auto missing = V{g}.disconnect(ConnSegId{999});
	assert(!missing);
	assert(missing.error() == DisconnectError::NoSuchConnection);

	// Unmanaged connection prim: author it directly, but outside managed
	// groups, so LegoAllocator's deallocate_managed_conn will return false.
	pxr::SdfPath stud_path("/World/BrickA");
	pxr::SdfPath hole_path("/World/BrickB");
	BrickColor red{255, 0, 0};
	BrickColor green{0, 255, 0};
	BrickPart brickA = make_brick(2, 4, BrickHeightPerPlate, red);
	BrickPart brickB = make_brick(2, 4, BrickHeightPerPlate, green);
	PrototypeBrickAuthor{}(AuthoringContext{stage}, stud_path, brickA);
	PrototypeBrickAuthor{}(AuthoringContext{stage}, hole_path, brickB);

	ConnectionSegment cs{};
	pxr::SdfPath unmanaged_conn("/World/UnmanagedConn");
	author_connection(AuthoringContext{stage}, unmanaged_conn, stud_path,
	                  BrickPart::StudId, hole_path, BrickPart::HoleId, cs);

	// Reconstruct G so it picks up the bricks and the unmanaged connection.
	G g2(stage);

	// The unmanaged connection is realized in topology and connection records,
	// but disconnect reports NotOwned because the prim is not in a managed
	// group.
	const ConnSegId *unmanaged_csid =
	    g2.topology().connection_segments().template find_key<ConnSegId>(
	        unmanaged_conn);
	assert(unmanaged_csid);
	auto not_owned = TopologyView{g2}.disconnect(*unmanaged_csid);
	assert(!not_owned);
	assert(not_owned.error() == DisconnectError::NotOwned);
}

// TopologyView::set_component_pose<Frame::EnvLocal> on a single managed part
// should author translate, orient and scale xformOps that match the requested
// env-local pose.
static void test_usd_graph_view_set_component_pose_env_local_single_part() {
	auto stage = make_stage();
	G g(stage);

	BrickColor red{255, 0, 0};
	BrickPart brick = make_brick(2, 4, BrickHeightPerPlate, red);

	EnvId env_id = RootEnvId;
	auto path_opt = add_part_with_path(g, env_id, brick);
	assert(path_opt.has_value());
	[[maybe_unused]] auto [ignored_pid_single, path] = *path_opt;

	const PartId *pid = g.topology().parts().find_key<PartId>(path);
	assert(pid);

	// Desired env-local pose for the anchor (in meters).
	Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
	Eigen::Vector3d t(0.1, -0.2, 0.3);
	Transformd T_env{q, t};

	V view{g};
	view.set_component_pose<Frame::EnvLocal>(*pid, T_env);

	pxr::UsdPrim prim = stage->GetPrimAtPath(path);
	assert(prim.IsValid());
	pxr::UsdGeomXformable xf(prim);
	assert(bool(xf));

	bool resets_stack = false;
	std::vector<pxr::UsdGeomXformOp> ops = xf.GetOrderedXformOps(&resets_stack);
	assert(ops.size() == 3);
	assert(ops[0].GetOpName() == pxr::TfToken("xformOp:translate"));
	assert(ops[1].GetOpName() == pxr::TfToken("xformOp:orient"));
	assert(ops[2].GetOpName() == pxr::TfToken("xformOp:scale"));

	pxr::GfMatrix4d M_local;
	bool resets = false;
	assert(xf.GetLocalTransformation(&M_local, &resets));

	pxr::GfVec3d got_t = M_local.ExtractTranslation();
	pxr::GfQuatd got_q = M_local.ExtractRotationQuat();

	MetricSystem metrics(stage);
	pxr::GfVec3d exp_t(metrics.from_m(t[0]), metrics.from_m(t[1]),
	                   metrics.from_m(t[2]));

	assert(almost_equal(got_t, exp_t));
	assert(almost_equal(got_q, pxr::GfQuatd(1.0, 0.0, 0.0, 0.0)));
}

// Pose authoring preserves a valid current-layer float orient attribute and
// updates both the composed USD transform and cached graph pose.
static void test_usd_graph_pose_preserves_float_orient_precision() {
	auto stage = make_stage();
	G g(stage);
	auto added = add_part_with_path(
	    g, RootEnvId, make_brick(2, 4, BrickHeightPerPlate, {255, 0, 0}));
	assert(added);
	auto [pid, path] = *added;
	pxr::SdfPrimSpecHandle part_spec =
	    stage->GetEditTarget().GetLayer()->GetPrimAtPath(path);
	assert(part_spec);
	SetAttr<pxr::GfQuatf>(part_spec, xformOpOrient,
	                      pxr::GfQuatf::GetIdentity());
	SetAttr<pxr::VtTokenArray>(part_spec, pxr::UsdGeomTokens->xformOpOrder,
	                           {xformOpOrient});
	const PartId *current_pid =
	    g.topology().parts().template find_key<PartId>(path);
	assert(current_pid && *current_pid == pid);

	Transformd target{
	    Eigen::Quaterniond{Eigen::AngleAxisd{0.35, Eigen::Vector3d::UnitZ()}},
	    {0.1, -0.2, 0.3}};
	V view{g};
	view.set_part_pose<Frame::EnvLocal>(pid, target);

	pxr::SdfAttributeSpecHandle orient_spec =
	    stage->GetEditTarget().GetLayer()->GetAttributeAtPath(
	        path.AppendProperty(xformOpOrient));
	assert(orient_spec &&
	       orient_spec->GetTypeName() == pxr::SdfValueTypeNames->Quatf);
	pxr::GfQuatf authored_orient;
	assert(stage->GetPrimAtPath(path)
	           .GetAttribute(xformOpOrient)
	           .Get(&authored_orient));
	assert(almost_equal(as<pxr::GfQuatd>(authored_orient),
	                    as<pxr::GfQuatd>(target.first)));
	assert(SE3d{}.almost_equal(view.part_pose<Frame::EnvLocal>(pid), target));
}

// An incompatible existing Sdf attribute type is an authoring failure rather
// than a logged no-op that appears successful to its caller.
static void test_set_attr_throws_on_incompatible_existing_type() {
	auto stage = make_stage();
	pxr::SdfPath path{"/World/SetAttrFailure"};
	pxr::SdfPrimSpecHandle prim =
	    pxr::SdfCreatePrimInLayer(stage->GetEditTarget().GetLayer(), path);
	prim->SetSpecifier(pxr::SdfSpecifierDef);
	pxr::TfToken name{"test:value"};
	pxr::SdfAttributeSpecHandle attr =
	    pxr::SdfAttributeSpec::New(prim, name, pxr::SdfValueTypeNames->String);
	assert(attr->SetDefaultValue(pxr::VtValue{std::string{"unchanged"}}));

	bool rejected = false;
	try {
		SetAttr<int>(prim, name, 1);
	} catch (const std::runtime_error &) {
		rejected = true;
	}
	assert(rejected);
	assert(attr->GetDefaultValue().Get<std::string>() == "unchanged");
}

// TopologyView::set_component_pose<Frame::EnvLocal> on a connected component
// should move both parts consistently with the gain-graph relative transform.
static void
test_usd_graph_view_set_component_pose_env_local_two_parts_connected() {
	auto stage = make_stage();
	G g(stage);

	BrickColor red{255, 0, 0};
	BrickColor green{0, 255, 0};
	BrickPart brickA = make_brick(2, 4, BrickHeightPerPlate, red);
	BrickPart brickB = make_brick(2, 4, BrickHeightPerPlate, green);

	EnvId env_id = 7;
	create_env_root(stage, env_id);

	auto pathA_opt = add_part_with_path(g, env_id, brickA);
	auto pathB_opt = add_part_with_path(g, env_id, brickB);
	assert(pathA_opt.has_value() && pathB_opt.has_value());
	[[maybe_unused]] auto [ignored_pidA6, pathA] = *pathA_opt;
	[[maybe_unused]] auto [ignored_pidB6, pathB] = *pathB_opt;

	const PartId *pidA = g.topology().parts().find_key<PartId>(pathA);
	const PartId *pidB = g.topology().parts().find_key<PartId>(pathB);
	assert(pidA && pidB);

	// Connect stud(A) to hole(B) with default ConnectionSegment,
	// which encodes a deterministic transform between A and B.
	InterfaceRef stud_if{*pidA, BrickPart::StudId};
	InterfaceRef hole_if{*pidB, BrickPart::HoleId};
	ConnectionSegment cs{};
	V view{g};
	auto connected = view.connect(stud_if, hole_if, cs);
	assert(connected.has_value());

	// Choose a non-trivial env pose for A and deliberately scale the input
	// quaternion. Component propagation must normalize the anchor before its
	// rotation is applied to B's relative translation.
	Eigen::Quaterniond qA_unit(
	    Eigen::AngleAxisd(0.25 * std::numbers::pi, Eigen::Vector3d::UnitZ()));
	Eigen::Quaterniond qA_scaled{2.0 * qA_unit.w(), 2.0 * qA_unit.x(),
	                             2.0 * qA_unit.y(), 2.0 * qA_unit.z()};
	Eigen::Vector3d tA(0.3, 0.4, 0.5);
	Transformd T_env_A_request{qA_scaled, tA};
	Transformd T_env_A_expected{qA_unit, tA};

	view.set_component_pose<Frame::EnvLocal>(*pidA, T_env_A_request);

	pxr::UsdPrim primA = stage->GetPrimAtPath(pathA);
	pxr::UsdPrim primB = stage->GetPrimAtPath(pathB);
	assert(primA.IsValid() && primB.IsValid());
	pxr::UsdGeomXformable xfA(primA);
	pxr::UsdGeomXformable xfB(primB);
	assert(bool(xfA) && bool(xfB));

	// Check A's env-local pose matches the requested one.
	pxr::UsdPrim env_prim =
	    stage->GetPrimAtPath(path_for_env(env_id)); // /World/envs/env_7

	pxr::UsdGeomXformCache xform_cache;
	bool resets_xform_stack = false;
	pxr::GfMatrix4d M_env_A = xform_cache.ComputeRelativeTransform(
	    primA, env_prim, &resets_xform_stack);
	assert(!resets_xform_stack);
	pxr::GfMatrix4d M_env_B = xform_cache.ComputeRelativeTransform(
	    primB, env_prim, &resets_xform_stack);
	assert(!resets_xform_stack);

	pxr::GfVec3d got_tA = M_env_A.ExtractTranslation();
	pxr::GfQuatd got_qA = M_env_A.ExtractRotationQuat();

	MetricSystem metricsA(stage);
	Transformd T_env_A_stage = metricsA.from_m(T_env_A_expected);
	pxr::GfTransform env_A_tf =
	    as<pxr::GfTransform>(T_env_A_stage.first, T_env_A_stage.second);
	pxr::GfMatrix4d M_env_A_expected = env_A_tf.GetMatrix();
	pxr::GfVec3d exp_tA = M_env_A_expected.ExtractTranslation();
	pxr::GfQuatd exp_qA = M_env_A_expected.ExtractRotationQuat();

	assert(almost_equal(got_tA, exp_tA));
	assert(almost_equal(got_qA, exp_qA));

	// And that B's env pose matches the gain-graph prediction:
	// {}^{env}T_B_expected = {}^{env}T_A * {}^{A}T_B
	auto T_A_B_opt =
	    TopologyView{g.topology()}.lookup_topology_transform<PartId>(*pidA,
	                                                                 *pidB);
	assert(T_A_B_opt.has_value());
	Transformd T_env_B_expected = SE3d{}.project(T_env_A_expected * *T_A_B_opt);
	Transformd T_env_B_expected_stage =
	    MetricSystem(stage).from_m(T_env_B_expected);
	pxr::GfTransform env_B_tf = as<pxr::GfTransform>(
	    T_env_B_expected_stage.first, T_env_B_expected_stage.second);
	pxr::GfMatrix4d M_env_B_expected = env_B_tf.GetMatrix();

	pxr::GfVec3d got_tB = M_env_B.ExtractTranslation();
	pxr::GfQuatd got_qB = M_env_B.ExtractRotationQuat();
	pxr::GfVec3d exp_tB = M_env_B_expected.ExtractTranslation();
	pxr::GfQuatd exp_qB = M_env_B_expected.ExtractRotationQuat();

	assert(almost_equal(got_tB, exp_tB));
	assert(almost_equal(got_qB, exp_qB));
}

// TopologyView::part_pose<Frame::EnvLocal> on a single managed part with
// default pose should return identity in SI.
static void test_usd_graph_view_part_pose_env_local_single_part() {
	auto stage = make_stage();
	G g(stage);

	BrickColor red{255, 0, 0};
	BrickPart brick = make_brick(2, 4, BrickHeightPerPlate, red);

	EnvId env_id = RootEnvId;
	auto path_opt = add_part_with_path(g, env_id, brick);
	assert(path_opt.has_value());
	[[maybe_unused]] auto [ignored_pid_pose, path] = *path_opt;

	const PartId *pid = g.topology().parts().find_key<PartId>(path);
	assert(pid);

	V view{g};
	Transformd T = view.part_pose<Frame::EnvLocal>(*pid);

	const auto &[q, t] = T;
	// Identity rotation and zero translation in SI.
	assert(almost_equal(as<pxr::GfQuatd>(q), pxr::GfQuatd(1.0, 0.0, 0.0, 0.0)));
	assert(almost_equal(as<pxr::GfVec3d>(t), pxr::GfVec3d(0.0, 0.0, 0.0)));
}

// TopologyView::part_pose<Frame::EnvLocal> should agree with the gain-graph
// prediction after set_component_pose on a connected component.
static void test_usd_graph_view_part_pose_env_local_two_parts_connected() {
	auto stage = make_stage();
	G g(stage);

	BrickColor red{255, 0, 0};
	BrickColor green{0, 255, 0};
	BrickPart brickA = make_brick(2, 4, BrickHeightPerPlate, red);
	BrickPart brickB = make_brick(2, 4, BrickHeightPerPlate, green);

	EnvId env_id = 9;
	create_env_root(stage, env_id);

	auto pathA_opt = add_part_with_path(g, env_id, brickA);
	auto pathB_opt = add_part_with_path(g, env_id, brickB);
	assert(pathA_opt.has_value() && pathB_opt.has_value());
	[[maybe_unused]] auto [ignored_pidA7, pathA] = *pathA_opt;
	[[maybe_unused]] auto [ignored_pidB7, pathB] = *pathB_opt;

	const PartId *pidA = g.topology().parts().find_key<PartId>(pathA);
	const PartId *pidB = g.topology().parts().find_key<PartId>(pathB);
	assert(pidA && pidB);

	// Connect A and B with default ConnectionSegment.
	InterfaceRef stud_if{*pidA, BrickPart::StudId};
	InterfaceRef hole_if{*pidB, BrickPart::HoleId};
	ConnectionSegment cs{};
	V view{g};
	auto connected = view.connect(stud_if, hole_if, cs);
	assert(connected.has_value());

	// Set a non-trivial env pose for A in SI.
	Eigen::Quaterniond qA(
	    Eigen::AngleAxisd(0.25 * std::numbers::pi, Eigen::Vector3d::UnitZ()));
	Eigen::Vector3d tA(0.2, -0.1, 0.6);
	Transformd T_env_A{qA, tA};

	view.set_component_pose<Frame::EnvLocal>(*pidA, T_env_A);

	// Read back env-local poses via TopologyView.
	Transformd T_env_A_read = view.part_pose<Frame::EnvLocal>(*pidA);
	Transformd T_env_B_read = view.part_pose<Frame::EnvLocal>(*pidB);

	// Build expected env-local transform for A using the same USD
	// pipeline as set_component_pose (SI -> stage -> GfTransform).
	MetricSystem metricsA(stage);
	Transformd T_env_A_stage = metricsA.from_m(T_env_A);
	pxr::GfTransform env_A_tf =
	    as<pxr::GfTransform>(T_env_A_stage.first, T_env_A_stage.second);
	pxr::GfMatrix4d M_env_A_expected = env_A_tf.GetMatrix();
	pxr::GfQuatd qA_exp_gf = M_env_A_expected.ExtractRotationQuat();
	pxr::GfVec3d tA_exp_stage = M_env_A_expected.ExtractTranslation();
	Eigen::Vector3d tA_exp_m = metricsA.to_m(as<Eigen::Vector3d>(tA_exp_stage));

	// A: pose must match the requested T_env_A (up to numeric tolerance),
	// as interpreted through USD's transform extraction.
	const auto &[qA_read, tA_read] = T_env_A_read;
	assert(almost_equal(as<pxr::GfQuatd>(qA_read), qA_exp_gf));
	assert(almost_equal(as<pxr::GfVec3d>(tA_read), as<pxr::GfVec3d>(tA_exp_m)));

	// B: pose must match T_env_A * {}^{A}T_B from the gain graph.
	auto T_A_B_opt =
	    TopologyView{g.topology()}.lookup_topology_transform<PartId>(*pidA,
	                                                                 *pidB);
	assert(T_A_B_opt.has_value());
	Transformd T_env_B_expected = SE3d{}.project(T_env_A * *T_A_B_opt);
	const auto &[qB_read, tB_read] = T_env_B_read;

	// Expected env-local transform for B via the same USD pipeline.
	Transformd T_env_B_expected_stage = metricsA.from_m(T_env_B_expected);
	pxr::GfTransform env_B_tf = as<pxr::GfTransform>(
	    T_env_B_expected_stage.first, T_env_B_expected_stage.second);
	pxr::GfMatrix4d M_env_B_expected = env_B_tf.GetMatrix();
	pxr::GfQuatd qB_exp_gf = M_env_B_expected.ExtractRotationQuat();
	pxr::GfVec3d tB_exp_stage = M_env_B_expected.ExtractTranslation();
	Eigen::Vector3d tB_exp_m = metricsA.to_m(as<Eigen::Vector3d>(tB_exp_stage));

	assert(almost_equal(as<pxr::GfQuatd>(qB_read), qB_exp_gf));
	assert(almost_equal(as<pxr::GfVec3d>(tB_read), as<pxr::GfVec3d>(tB_exp_m)));
}

static void test_usd_graph_view_env_origin_and_pose_frames() {
	auto stage = make_stage();
	G g(stage);

	BrickColor red{255, 0, 0};
	BrickPart brick = make_brick(2, 4, BrickHeightPerPlate, red);

	EnvId env_id = 61;
	create_env_root(stage, env_id);

	pxr::UsdPrim env_prim = stage->GetPrimAtPath(path_for_env(env_id));
	assert(env_prim);
	Eigen::Vector3d t_world_env(1.25, -0.5, 0.75);
	pxr::UsdGeomXformable env_xf(env_prim);
	env_xf.AddTranslateOp().Set(
	    as<pxr::GfVec3d>(MetricSystem(stage).from_m(t_world_env)));

	auto path_opt = add_part_with_path(g, env_id, brick);
	assert(path_opt.has_value());
	[[maybe_unused]] auto [ignored_pid_view_pose, path] = *path_opt;

	const PartId *pid = g.topology().parts().find_key<PartId>(path);
	assert(pid);

	V view{g};
	assert(view.part_env_id(*pid) == env_id);

	bool part_seen = false;
	for (PartId part : V{g}.parts_in_env(env_id)) {
		if (part == *pid) {
			part_seen = true;
		}
	}
	assert(part_seen);

	assert(SE3d{}.almost_equal(view.env_origin(RootEnvId), SE3d{}.identity()));
	Transformd T_world_env{Eigen::Quaterniond::Identity(), t_world_env};
	assert(SE3d{}.almost_equal(view.env_origin(env_id), T_world_env));

	Eigen::Quaterniond q_env_part(
	    Eigen::AngleAxisd(0.15 * std::numbers::pi, Eigen::Vector3d::UnitZ()));
	Eigen::Vector3d t_env_part(0.2, -0.1, 0.35);
	Transformd T_env_part{q_env_part, t_env_part};
	view.set_part_pose<Frame::EnvLocal>(*pid, T_env_part);

	assert(
	    SE3d{}.almost_equal(view.part_pose<Frame::EnvLocal>(*pid), T_env_part));
	assert(SE3d{}.almost_equal(view.part_pose<Frame::World>(*pid),
	                           T_world_env * T_env_part));

	Eigen::Quaterniond q_env_target(
	    Eigen::AngleAxisd(-0.2 * std::numbers::pi, Eigen::Vector3d::UnitX()));
	Eigen::Vector3d t_env_target(-0.15, 0.4, 0.25);
	Transformd T_env_target{q_env_target, t_env_target};
	Transformd T_world_target = T_world_env * T_env_target;
	view.set_part_pose<Frame::World>(*pid, T_world_target);

	assert(SE3d{}.almost_equal(view.part_pose<Frame::EnvLocal>(*pid),
	                           T_env_target));
	assert(SE3d{}.almost_equal(view.part_pose<Frame::World>(*pid),
	                           T_world_target));
}

static void test_usd_graph_view_set_part_pose_moves_only_one_part() {
	auto stage = make_stage();
	G g(stage);

	BrickColor red{255, 0, 0};
	BrickColor green{0, 255, 0};
	BrickPart brickA = make_brick(2, 4, BrickHeightPerPlate, red);
	BrickPart brickB = make_brick(2, 4, BrickHeightPerPlate, green);

	EnvId env_id = 62;
	create_env_root(stage, env_id);

	auto pathA_opt = add_part_with_path(g, env_id, brickA);
	auto pathB_opt = add_part_with_path(g, env_id, brickB);
	assert(pathA_opt.has_value() && pathB_opt.has_value());
	[[maybe_unused]] auto [ignored_pidA_view_part, pathA] = *pathA_opt;
	[[maybe_unused]] auto [ignored_pidB_view_part, pathB] = *pathB_opt;

	const PartId *pidA = g.topology().parts().find_key<PartId>(pathA);
	const PartId *pidB = g.topology().parts().find_key<PartId>(pathB);
	assert(pidA && pidB);

	V view{g};

	Eigen::Quaterniond qB(
	    Eigen::AngleAxisd(0.1 * std::numbers::pi, Eigen::Vector3d::UnitY()));
	Eigen::Vector3d tB(0.45, -0.2, 0.15);
	Transformd T_env_B{qB, tB};
	view.set_part_pose<Frame::EnvLocal>(*pidB, T_env_B);

	InterfaceRef stud_if{*pidA, BrickPart::StudId};
	InterfaceRef hole_if{*pidB, BrickPart::HoleId};
	ConnectionSegment cs{};
	auto connected = view.connect(stud_if, hole_if, cs, AlignPolicy::None);
	assert(connected.has_value());

	Transformd T_env_B_before = view.part_pose<Frame::EnvLocal>(*pidB);

	Eigen::Quaterniond qA(
	    Eigen::AngleAxisd(-0.25 * std::numbers::pi, Eigen::Vector3d::UnitZ()));
	Eigen::Vector3d tA(-0.1, 0.25, 0.5);
	Transformd T_env_A{qA, tA};
	view.set_part_pose<Frame::EnvLocal>(*pidA, T_env_A);

	assert(
	    SE3d{}.almost_equal(view.part_pose<Frame::EnvLocal>(*pidA), T_env_A));
	assert(SE3d{}.almost_equal(view.part_pose<Frame::EnvLocal>(*pidB),
	                           T_env_B_before));
}

static void test_usd_graph_view_set_component_pose_world() {
	auto stage = make_stage();
	G g(stage);

	BrickColor red{255, 0, 0};
	BrickColor green{0, 255, 0};
	BrickPart brickA = make_brick(2, 4, BrickHeightPerPlate, red);
	BrickPart brickB = make_brick(2, 4, BrickHeightPerPlate, green);

	EnvId env_id = 63;
	create_env_root(stage, env_id);

	pxr::UsdPrim env_prim = stage->GetPrimAtPath(path_for_env(env_id));
	assert(env_prim);
	Eigen::Vector3d t_world_env(-0.75, 0.3, 0.8);
	pxr::UsdGeomXformable env_xf(env_prim);
	env_xf.AddTranslateOp().Set(
	    as<pxr::GfVec3d>(MetricSystem(stage).from_m(t_world_env)));

	auto pathA_opt = add_part_with_path(g, env_id, brickA);
	auto pathB_opt = add_part_with_path(g, env_id, brickB);
	assert(pathA_opt.has_value() && pathB_opt.has_value());
	[[maybe_unused]] auto [ignored_pidA_view_component, pathA] = *pathA_opt;
	[[maybe_unused]] auto [ignored_pidB_view_component, pathB] = *pathB_opt;

	const PartId *pidA = g.topology().parts().find_key<PartId>(pathA);
	const PartId *pidB = g.topology().parts().find_key<PartId>(pathB);
	assert(pidA && pidB);

	V view{g};
	InterfaceRef stud_if{*pidA, BrickPart::StudId};
	InterfaceRef hole_if{*pidB, BrickPart::HoleId};
	ConnectionSegment cs{};
	auto connected = view.connect(stud_if, hole_if, cs, AlignPolicy::None);
	assert(connected.has_value());

	auto T_A_B_opt =
	    TopologyView{g.topology()}.lookup_topology_transform<PartId>(*pidA,
	                                                                 *pidB);
	assert(T_A_B_opt.has_value());

	Eigen::Quaterniond q_env_A(
	    Eigen::AngleAxisd(0.2 * std::numbers::pi, Eigen::Vector3d::UnitX()));
	Eigen::Vector3d t_env_A(0.35, -0.15, 0.45);
	Transformd T_env_A{q_env_A, t_env_A};
	Transformd T_world_A = view.env_origin(env_id) * T_env_A;
	view.set_component_pose<Frame::World>(*pidA, T_world_A);

	assert(
	    SE3d{}.almost_equal(view.part_pose<Frame::EnvLocal>(*pidA), T_env_A));
	assert(SE3d{}.almost_equal(view.part_pose<Frame::EnvLocal>(*pidB),
	                           T_env_A * *T_A_B_opt));
}

static void test_usd_graph_view_connect_disconnect_and_errors() {
	auto stage = make_stage();
	G g(stage);

	BrickColor red{255, 0, 0};
	BrickColor green{0, 255, 0};
	BrickColor blue{0, 0, 255};
	BrickPart brickA = make_brick(2, 4, BrickHeightPerPlate, red);
	BrickPart brickB = make_brick(2, 4, BrickHeightPerPlate, green);
	BrickPart brickC = make_brick(2, 4, BrickHeightPerPlate, blue);

	EnvId env_id = 64;
	EnvId other_env_id = 65;
	create_env_root(stage, env_id);
	create_env_root(stage, other_env_id);

	auto pathA_opt = add_part_with_path(g, env_id, brickA);
	auto pathB_opt = add_part_with_path(g, env_id, brickB);
	auto pathC_opt = add_part_with_path(g, other_env_id, brickC);
	assert(pathA_opt.has_value() && pathB_opt.has_value() &&
	       pathC_opt.has_value());
	[[maybe_unused]] auto [ignored_pidA_view_conn, pathA] = *pathA_opt;
	[[maybe_unused]] auto [ignored_pidB_view_conn, pathB] = *pathB_opt;
	[[maybe_unused]] auto [ignored_pidC_view_conn, pathC] = *pathC_opt;

	const PartId *pidA = g.topology().parts().find_key<PartId>(pathA);
	const PartId *pidB = g.topology().parts().find_key<PartId>(pathB);
	const PartId *pidC = g.topology().parts().find_key<PartId>(pathC);
	assert(pidA && pidB && pidC);

	V view{g};
	InterfaceRef stud_if{*pidA, BrickPart::StudId};
	InterfaceRef hole_if{*pidB, BrickPart::HoleId};
	ConnectionSegment cs{};
	auto connected = view.connect(stud_if, hole_if, cs, AlignPolicy::None);
	assert(connected.has_value());
	ConnSegId csid = *connected;
	assert(view.conn_env_id(csid) == env_id);

	bool conn_seen = false;
	for (ConnSegId env_csid : V{g}.conns_in_env(env_id)) {
		if (env_csid == csid) {
			conn_seen = true;
		}
	}
	assert(conn_seen);

	const pxr::SdfPath &conn_path =
	    g.topology().connection_segments().template key_of<pxr::SdfPath>(csid);
	assert(stage->GetPrimAtPath(conn_path).IsValid());

	auto duplicate = view.connect(stud_if, hole_if, cs, AlignPolicy::None);
	assert(!duplicate.has_value());
	assert(duplicate.error() == ConnectError::AlreadyConnected);
	assert(stage->GetPrimAtPath(conn_path).IsValid());
	assert(g.topology().connection_segments().size() == 1);

	assert(view.disconnect(csid));
	assert(!stage->GetPrimAtPath(conn_path).IsValid());
	assert(!view.disconnect(csid));

	InterfaceRef other_hole_if{*pidC, BrickPart::HoleId};
	auto cross_env =
	    view.connect(stud_if, other_hole_if, cs, AlignPolicy::None);
	assert(!cross_env.has_value());
	assert(cross_env.error() == ConnectError::InconsistentEnv);
	assert(g.topology().connection_segments().size() == 0);
}

static void test_usd_graph_view_connect_allows_consistent_cycle_edge() {
	auto stage = make_stage();
	G g(stage);

	BrickColor red{255, 0, 0};
	BrickColor green{0, 255, 0};
	BrickColor blue{0, 0, 255};
	BrickPart brickA = make_brick(2, 4, 0, red);
	BrickPart brickB = make_brick(2, 4, 0, green);
	BrickPart brickC = make_brick(2, 4, 0, blue);

	EnvId env_id = 66;
	create_env_root(stage, env_id);

	auto pathA_opt = add_part_with_path(g, env_id, brickA);
	auto pathB_opt = add_part_with_path(g, env_id, brickB);
	auto pathC_opt = add_part_with_path(g, env_id, brickC);
	assert(pathA_opt.has_value() && pathB_opt.has_value() &&
	       pathC_opt.has_value());
	PartId pidA = std::get<0>(*pathA_opt);
	PartId pidB = std::get<0>(*pathB_opt);
	PartId pidC = std::get<0>(*pathC_opt);

	V view{g};
	ConnectionSegment cs{};
	assert(view.connect({pidA, BrickPart::StudId}, {pidB, BrickPart::HoleId},
	                    cs, AlignPolicy::None)
	           .has_value());
	assert(view.connect({pidB, BrickPart::StudId}, {pidC, BrickPart::HoleId},
	                    cs, AlignPolicy::None)
	           .has_value());
	assert(TopologyView{g.topology()}.is_connected(pidA, pidC));

	auto cycle_edge =
	    view.connect({pidA, BrickPart::StudId}, {pidC, BrickPart::HoleId}, cs,
	                 AlignPolicy::None);
	assert(cycle_edge.has_value());
	assert(g.topology().connection_segments().size() == 3);

	const pxr::SdfPath &conn_path =
	    g.topology().connection_segments().template key_of<pxr::SdfPath>(
	        *cycle_edge);
	assert(stage->GetPrimAtPath(conn_path).IsValid());
}

static void test_usd_graph_view_connect_preserves_topology_errors() {
	auto stage = make_stage();
	G g(stage);

	BrickColor red{255, 0, 0};
	BrickColor green{0, 255, 0};
	BrickColor blue{0, 0, 255};
	BrickPart brickA = make_brick(2, 4, BrickHeightPerPlate, red);
	BrickPart brickB = make_brick(2, 4, BrickHeightPerPlate, green);
	BrickPart brickC = make_brick(2, 4, BrickHeightPerPlate, blue);

	EnvId env_id = 67;
	create_env_root(stage, env_id);

	auto pathA_opt = add_part_with_path(g, env_id, brickA);
	auto pathB_opt = add_part_with_path(g, env_id, brickB);
	auto pathC_opt = add_part_with_path(g, env_id, brickC);
	assert(pathA_opt.has_value() && pathB_opt.has_value() &&
	       pathC_opt.has_value());
	PartId pidA = std::get<0>(*pathA_opt);
	PartId pidB = std::get<0>(*pathB_opt);
	PartId pidC = std::get<0>(*pathC_opt);

	V view{g};
	ConnectionSegment cs{};

	auto no_interface =
	    view.connect({pidA, InterfaceId{999}}, {pidB, BrickPart::HoleId}, cs,
	                 AlignPolicy::None);
	assert(!no_interface.has_value());
	assert(no_interface.error() == ConnectError::NoSuchEndpoint);

	auto wrong_types =
	    view.connect({pidA, BrickPart::HoleId}, {pidB, BrickPart::StudId}, cs,
	                 AlignPolicy::None);
	assert(!wrong_types.has_value());
	assert(wrong_types.error() == ConnectError::IncompatibleInterfaces);

	auto self_connection =
	    view.connect({pidA, BrickPart::StudId}, {pidA, BrickPart::HoleId}, cs,
	                 AlignPolicy::None);
	assert(!self_connection.has_value());
	assert(self_connection.error() == ConnectError::SelfConnectionDisallowed);

	ConnectionSegment no_overlap;
	no_overlap.offset = Eigen::Vector2i{0, brickA.W()};
	auto zero_overlap =
	    view.connect({pidA, BrickPart::StudId}, {pidB, BrickPart::HoleId},
	                 no_overlap, AlignPolicy::None);
	assert(!zero_overlap.has_value());
	assert(zero_overlap.error() == ConnectError::NoOverlap);
	assert(g.topology().connection_segments().size() == 0);

	assert(view.connect({pidA, BrickPart::StudId}, {pidB, BrickPart::HoleId},
	                    cs, AlignPolicy::None)
	           .has_value());

	auto duplicate =
	    view.connect({pidA, BrickPart::StudId}, {pidB, BrickPart::HoleId}, cs,
	                 AlignPolicy::None);
	assert(!duplicate.has_value());
	assert(duplicate.error() == ConnectError::AlreadyConnected);

	assert(view.connect({pidB, BrickPart::StudId}, {pidC, BrickPart::HoleId},
	                    cs, AlignPolicy::None)
	           .has_value());

	ConnectionSegment inconsistent;
	inconsistent.offset = Eigen::Vector2i{1, 0};
	auto inconsistent_transform =
	    view.connect({pidA, BrickPart::StudId}, {pidC, BrickPart::HoleId},
	                 inconsistent, AlignPolicy::None);
	assert(!inconsistent_transform.has_value());
	assert(inconsistent_transform.error() ==
	       ConnectError::InconsistentTransform);
}

static void test_raw_allocator_projection_waits_for_outer_change_block() {
	auto stage = make_stage();
	G g(stage);
	pxr::SdfLayerHandle layer = stage->GetEditTarget().GetLayer();

	BrickPart brick = make_brick(2, 4, BrickHeightPerPlate, {255, 0, 0});
	pxr::SdfPath path;
	{
		pxr::SdfChangeBlock outer_changes;
		auto [allocated_path, colliders] =
		    g.allocator().allocate_part_managed<PrototypeBrickAuthor>(RootEnvId,
		                                                              brick);
		path = std::move(allocated_path);
		assert(colliders.size() == 2);
		assert(layer->GetPrimAtPath(path));
		assert(g.topology().parts().empty());
	}

	assert(stage->GetPrimAtPath(path));
	assert(g.topology().parts().size() == 1);
	assert(g.topology().parts().template find_key<PartId>(path));
}

static void test_managed_allocation_avoids_loaded_layer_collisions() {
	auto weak_stage = make_stage();
	auto stage = make_stage();
	pxr::SdfLayerHandle weak_layer = weak_stage->GetRootLayer();
	pxr::SdfLayerHandle layer = stage->GetRootLayer();
	layer->InsertSubLayerPath(weak_layer->GetIdentifier());

	LegoAllocator weak_allocator{weak_stage};
	LegoAllocator allocator{stage};
	BrickPart brick = make_brick(2, 4, BrickHeightPerPlate, {255, 0, 0});
	pxr::SdfPath weak_path;
	pxr::SdfPath path;
	{
		pxr::SdfChangeBlock outer_changes;
		auto [allocated_weak_path, weak_colliders] =
		    weak_allocator.allocate_part_managed<PrototypeBrickAuthor>(
		        RootEnvId, brick);
		weak_path = std::move(allocated_weak_path);
		auto [allocated_path, colliders] =
		    allocator.allocate_part_managed<PrototypeBrickAuthor>(RootEnvId,
		                                                          brick);
		path = std::move(allocated_path);

		assert(weak_colliders.size() == 2);
		assert(colliders.size() == 2);
		assert(weak_path != path);
		assert(weak_layer->GetPrimAtPath(weak_path));
		assert(layer->GetPrimAtPath(path));
	}

	assert(stage->GetPrimAtPath(weak_path));
	assert(stage->GetPrimAtPath(path));
	G g{stage};
	assert(g.topology().parts().size() == 2);
}

static void test_part_root_rejects_non_rigid_and_reset_xforms() {
	auto stage = make_stage();
	pxr::SdfPath grandparent_path{"/World/TransformGrandparent"};
	pxr::SdfPath parent_path =
	    grandparent_path.AppendChild(pxr::TfToken{"TransformParent"});
	pxr::SdfPath part_path = parent_path.AppendChild(pxr::TfToken("Brick"));
	pxr::TfToken matrix_op{"xformOp:transform"};
	pxr::GfMatrix4d scaled{1.0};
	scaled[0][0] = 2.0;
	{
		pxr::SdfChangeBlock changes;
		pxr::SdfPrimSpecHandle grandparent_spec = pxr::SdfCreatePrimInLayer(
		    stage->GetEditTarget().GetLayer(), grandparent_path);
		grandparent_spec->SetSpecifier(pxr::SdfSpecifierDef);
		grandparent_spec->SetTypeName(pxr::UsdGeomTokens->Xform);
		SetAttr<pxr::GfMatrix4d>(grandparent_spec, matrix_op,
		                         pxr::GfMatrix4d{1.0});
		SetAttr<pxr::VtTokenArray>(
		    grandparent_spec, pxr::UsdGeomTokens->xformOpOrder, {matrix_op});
		pxr::SdfPrimSpecHandle parent_spec = pxr::SdfCreatePrimInLayer(
		    stage->GetEditTarget().GetLayer(), parent_path);
		parent_spec->SetSpecifier(pxr::SdfSpecifierDef);
		parent_spec->SetTypeName(pxr::UsdGeomTokens->Xform);
		SetAttr<pxr::GfMatrix4d>(parent_spec, matrix_op, scaled);
		SetAttr<pxr::VtTokenArray>(
		    parent_spec, pxr::UsdGeomTokens->xformOpOrder, {matrix_op});
		PrototypeBrickAuthor{}(
		    AuthoringContext{stage}, part_path,
		    make_brick(2, 4, BrickHeightPerPlate, {255, 0, 0}));
	}

	G g(stage);
	assert(g.topology().parts().empty());
	pxr::UsdPrim parent_prim = stage->GetPrimAtPath(parent_path);
	auto matrix_attr = parent_prim.GetAttribute(matrix_op);
	pxr::GfMatrix4d identity{1.0};
	assert(matrix_attr.Set(identity));
	assert(g.topology().parts().size() == 1);

	pxr::UsdGeomXformable parent_xform{parent_prim};
	assert(parent_xform.SetResetXformStack(true));
	assert(g.topology().parts().empty());
	assert(parent_xform.SetResetXformStack(false));
	assert(g.topology().parts().size() == 1);

	pxr::GfMatrix4d shear{1.0};
	shear[0][1] = 0.25;
	assert(matrix_attr.Set(shear));
	assert(g.topology().parts().empty());
	assert(matrix_attr.Set(identity));
	assert(g.topology().parts().size() == 1);

	pxr::GfMatrix4d reflection{1.0};
	reflection[0][0] = -1.0;
	assert(matrix_attr.Set(reflection));
	assert(g.topology().parts().empty());
	assert(matrix_attr.Set(identity));
	assert(g.topology().parts().size() == 1);

	pxr::GfMatrix4d perspective{1.0};
	perspective[0][3] = 0.1;
	assert(matrix_attr.Set(perspective));
	assert(g.topology().parts().empty());
	assert(matrix_attr.Set(identity));
	assert(g.topology().parts().size() == 1);
}

static void test_projection_eligibility_matches_default_traversal() {
	auto stage = make_stage();
	pxr::SdfPath part_path{"/World/EligibilityBrick"};
	PrototypeBrickAuthor{}(AuthoringContext{stage}, part_path,
	                       make_brick(2, 4, BrickHeightPerPlate, {255, 0, 0}));
	pxr::SdfPrimSpecHandle part_spec =
	    stage->GetEditTarget().GetLayer()->GetPrimAtPath(part_path);
	assert(part_spec);
	part_spec->SetSpecifier(pxr::SdfSpecifierClass);

	G g(stage);
	assert(!g.topology().parts().template find_key<PartId>(part_path));

	part_spec->SetSpecifier(pxr::SdfSpecifierDef);
	assert(g.topology().parts().template find_key<PartId>(part_path));

	part_spec->SetSpecifier(pxr::SdfSpecifierClass);
	assert(!g.topology().parts().template find_key<PartId>(part_path));
	assert(g.unresolved_endpoint_paths().empty());
}

static void test_collider_order_is_part_identity() {
	auto stage = make_stage();
	pxr::SdfPath part_path{"/World/ColliderIdentityBrick"};
	PrototypeBrickAuthor{}(AuthoringContext{stage}, part_path,
	                       make_brick(2, 4, BrickHeightPerPlate, {255, 0, 0}));
	pxr::SdfPrimSpecHandle part_spec =
	    stage->GetEditTarget().GetLayer()->GetPrimAtPath(part_path);
	SetAttr<bool>(part_spec, pxr::TfToken("test:reverseColliders"), false);

	ColliderIdentityGraph g(stage);
	const PartId *initial =
	    g.topology().parts().template find_key<PartId>(part_path);
	assert(initial);
	PartId initial_pid = *initial;
	SetAttr<bool>(part_spec, pxr::TfToken("test:reverseColliders"), true);

	const PartId *reordered =
	    g.topology().parts().template find_key<PartId>(part_path);
	assert(reordered && *reordered != initial_pid);
	const auto *wrapper =
	    g.topology().parts().template find_value<UsdPartWrapper<BrickPart>>(
	        *reordered);
	assert(wrapper && wrapper->colliders().size() == 2);
	assert(wrapper->colliders().front().first == BrickPart::StudId);
}

static void test_environment_membership_is_exact() {
	auto stage = make_stage();
	G g(stage);
	EnvId env_id = 80;
	create_env_root(stage, env_id);
	auto root_part = add_part_with_path(
	    g, RootEnvId, make_brick(2, 4, BrickHeightPerPlate, {255, 0, 0}));
	auto nested_part = add_part_with_path(
	    g, env_id, make_brick(2, 4, BrickHeightPerPlate, {0, 255, 0}));
	assert(root_part && nested_part);

	TopologyView view{g};
	std::vector<PartId> root_parts;
	root_parts.append_range(view.parts_in_env(RootEnvId));
	std::vector<PartId> nested_parts;
	nested_parts.append_range(view.parts_in_env(env_id));
	assert(root_parts == std::vector{root_part->first});
	assert(nested_parts == std::vector{nested_part->first});
}

// Changing an existing `/World/envs` xform is changed-info, so it refreshes
// environment origins without rebuilding canonical environment-local parts.
static void
test_env_roots_changed_info_updates_world_pose_without_part_id_churn() {
	auto stage = make_stage();
	constexpr EnvId env_id = 81;
	create_env_root(stage, env_id);

	pxr::SdfPrimSpecHandle env_roots_spec =
	    stage->GetEditTarget().GetLayer()->GetPrimAtPath(EnvRootsPath);
	assert(env_roots_spec);
	env_roots_spec->SetTypeName(pxr::UsdGeomTokens->Xform);
	MetricSystem metrics{stage};
	Eigen::Vector3d initial_origin{0.1, -0.2, 0.3};
	SetAttr<pxr::GfVec3d>(env_roots_spec, xformOpTranslate,
	                      as<pxr::GfVec3d>(metrics.from_m(initial_origin)));
	SetAttr<pxr::VtTokenArray>(env_roots_spec, pxr::UsdGeomTokens->xformOpOrder,
	                           {xformOpTranslate});

	G g(stage);
	auto added = add_part_with_path(
	    g, env_id, make_brick(2, 4, BrickHeightPerPlate, {255, 0, 0}));
	assert(added);
	auto [pid, part_path] = *added;
	TopologyView view{g};
	Transformd T_env_part{
	    Eigen::Quaterniond{Eigen::AngleAxisd{0.2, Eigen::Vector3d::UnitZ()}},
	    {0.4, 0.5, -0.1}};
	view.set_part_pose<Frame::EnvLocal>(pid, T_env_part);

	Transformd initial_T_world_env{Eigen::Quaterniond::Identity(),
	                               initial_origin};
	assert(SE3d{}.almost_equal(view.env_origin(env_id), initial_T_world_env));
	assert(
	    SE3d{}.almost_equal(view.part_pose<Frame::EnvLocal>(pid), T_env_part));
	assert(SE3d{}.almost_equal(view.part_pose<Frame::World>(pid),
	                           initial_T_world_env * T_env_part));

	Eigen::Vector3d updated_origin{-0.6, 0.7, 0.8};
	auto translate =
	    stage->GetPrimAtPath(EnvRootsPath).GetAttribute(xformOpTranslate);
	assert(translate.Set(as<pxr::GfVec3d>(metrics.from_m(updated_origin))));

	const PartId *updated_pid =
	    g.topology().parts().template find_key<PartId>(part_path);
	assert(updated_pid && *updated_pid == pid);
	Transformd updated_T_world_env{Eigen::Quaterniond::Identity(),
	                               updated_origin};
	assert(SE3d{}.almost_equal(view.env_origin(env_id), updated_T_world_env));
	assert(
	    SE3d{}.almost_equal(view.part_pose<Frame::EnvLocal>(pid), T_env_part));
	assert(SE3d{}.almost_equal(view.part_pose<Frame::World>(pid),
	                           updated_T_world_env * T_env_part));
}

static void test_meters_per_unit_refreshes_cached_pose_without_id_churn() {
	auto stage = make_stage();
	pxr::SdfPath parent_path{"/World/MetricParent"};
	pxr::SdfPath part_path = parent_path.AppendChild(pxr::TfToken("Brick"));
	{
		pxr::SdfChangeBlock changes;
		pxr::SdfPrimSpecHandle parent_spec = pxr::SdfCreatePrimInLayer(
		    stage->GetEditTarget().GetLayer(), parent_path);
		parent_spec->SetSpecifier(pxr::SdfSpecifierDef);
		parent_spec->SetTypeName(pxr::UsdGeomTokens->Xform);
		SetAttr<pxr::GfVec3d>(parent_spec, xformOpTranslate, {2.0, 0.0, 0.0});
		SetAttr<pxr::VtTokenArray>(
		    parent_spec, pxr::UsdGeomTokens->xformOpOrder, {xformOpTranslate});
		PrototypeBrickAuthor{}(
		    AuthoringContext{stage}, part_path,
		    make_brick(2, 4, BrickHeightPerPlate, {255, 0, 0}));
	}

	G g(stage);
	const PartId *pid_ptr =
	    g.topology().parts().template find_key<PartId>(part_path);
	assert(pid_ptr);
	PartId pid = *pid_ptr;
	double old_mpu = MetricSystem{stage}.mpu();
	assert(std::abs(TopologyView{g}.part_pose<Frame::EnvLocal>(pid).second.x() -
	                2.0 * old_mpu) < 1e-9);

	double new_mpu = old_mpu * 2.0;
	assert(stage->SetMetadata(pxr::TfToken("metersPerUnit"), new_mpu));
	const PartId *refreshed_pid =
	    g.topology().parts().template find_key<PartId>(part_path);
	assert(refreshed_pid && *refreshed_pid == pid);
	assert(std::abs(TopologyView{g}.part_pose<Frame::EnvLocal>(pid).second.x() -
	                2.0 * new_mpu) < 1e-9);
}

static void test_managed_part_removal_preserves_unmanaged_connection_spec() {
	auto stage = make_stage();
	G g(stage);
	auto part_a = add_part_with_path(
	    g, RootEnvId, make_brick(2, 4, BrickHeightPerPlate, {255, 0, 0}));
	auto part_b = add_part_with_path(
	    g, RootEnvId, make_brick(2, 4, BrickHeightPerPlate, {0, 255, 0}));
	assert(part_a && part_b);
	pxr::SdfPath conn_path{"/World/UnmanagedPreservedConnection"};
	author_connection(AuthoringContext{stage}, conn_path, part_a->second,
	                  BrickPart::StudId, part_b->second, BrickPart::HoleId, {});
	assert(g.topology().connection_segments().size() == 1);

	assert(g.remove_part(part_a->first));
	assert(stage->GetPrimAtPath(conn_path));
	assert(g.topology().connection_segments().empty());
	assert(contains_path(g.unrealized_connection_paths(), conn_path));
	assert(contains_path(g.unresolved_endpoint_paths(), part_a->second));
}

static void test_topology_blocked_connections_retry_on_notice() {
	{
		auto stage = make_stage();
		G g(stage);
		auto part_a = add_part_with_path(
		    g, RootEnvId, make_brick(2, 4, BrickHeightPerPlate, {255, 0, 0}));
		auto part_b = add_part_with_path(
		    g, RootEnvId, make_brick(2, 4, BrickHeightPerPlate, {0, 255, 0}));
		assert(part_a && part_b);
		TopologyView view{g};
		auto primary = view.connect({part_a->first, BrickPart::StudId},
		                            {part_b->first, BrickPart::HoleId}, {},
		                            AlignPolicy::None);
		assert(primary);

		pxr::SdfPath duplicate_path{"/World/DuplicateConnection"};
		author_connection(AuthoringContext{stage}, duplicate_path,
		                  part_a->second, BrickPart::StudId, part_b->second,
		                  BrickPart::HoleId, {});
		assert(contains_path(g.unrealized_connection_paths(), duplicate_path));
		{
			pxr::SdfChangeBlock changes;
			assert(view.disconnect(*primary));
			assert(
			    contains_path(g.unrealized_connection_paths(), duplicate_path));
			assert(!g.topology()
			            .connection_segments()
			            .template find_key<ConnSegId>(duplicate_path));
		}
		assert(g.unrealized_connection_paths().empty());
		assert(g.topology().connection_segments().template find_key<ConnSegId>(
		    duplicate_path));
	}

	{
		auto stage = make_stage();
		G g(stage);
		BrickPart brick = make_brick(2, 4, 0, {255, 0, 0});
		auto part_a = add_part_with_path(g, RootEnvId, brick);
		auto part_b = add_part_with_path(g, RootEnvId, brick);
		auto part_c = add_part_with_path(g, RootEnvId, brick);
		assert(part_a && part_b && part_c);
		TopologyView view{g};
		auto ab = view.connect({part_a->first, BrickPart::StudId},
		                       {part_b->first, BrickPart::HoleId}, {},
		                       AlignPolicy::None);
		auto bc = view.connect({part_b->first, BrickPart::StudId},
		                       {part_c->first, BrickPart::HoleId}, {},
		                       AlignPolicy::None);
		assert(ab && bc);

		ConnectionSegment inconsistent;
		inconsistent.offset = {1, 0};
		pxr::SdfPath inconsistent_path{"/World/InconsistentConnection"};
		author_connection(AuthoringContext{stage}, inconsistent_path,
		                  part_a->second, BrickPart::StudId, part_c->second,
		                  BrickPart::HoleId, inconsistent);
		assert(
		    contains_path(g.unrealized_connection_paths(), inconsistent_path));
		{
			pxr::SdfChangeBlock changes;
			assert(view.disconnect(*bc));
			assert(contains_path(g.unrealized_connection_paths(),
			                     inconsistent_path));
			assert(!g.topology()
			            .connection_segments()
			            .template find_key<ConnSegId>(inconsistent_path));
		}
		assert(g.unrealized_connection_paths().empty());
		assert(g.topology().connection_segments().template find_key<ConnSegId>(
		    inconsistent_path));
	}
}

static void test_notice_sync_is_local() {
	auto stage = make_stage();
	pxr::SdfPath changed_path{"/World/ObservedBrick"};
	pxr::SdfPath sentinel_path{"/World/UnrelatedSentinel"};
	BrickPart brick = make_brick(2, 4, BrickHeightPerPlate, {255, 0, 0});
	PrototypeBrickAuthor{}(AuthoringContext{stage}, changed_path, brick);
	PrototypeBrickAuthor{}(AuthoringContext{stage}, sentinel_path, brick);

	ObservingGraph g(stage);
	parser_observations.clear();
	pxr::UsdPrim changed_prim = stage->GetPrimAtPath(changed_path);
	assert(changed_prim.GetAttribute(LegoTokens->BrickColor)
	           .Set(pxr::GfVec3i{0, 255, 0}));
	assert(parser_observations.contains(changed_path));
	assert(!parser_observations.contains(sentinel_path));

	assert(g.add_part(RootEnvId, brick));
	parser_observations.clear();
	assert(g.add_part(RootEnvId, brick));
	assert(!parser_observations.contains(sentinel_path));
}

static void test_arrange_multi_component_structure_expands_results() {
	auto stage = make_stage();
	G g(stage);
	auto part_a = add_part_with_path(
	    g, RootEnvId,
	    make_brick(2, 4, BrickHeightPerPlate, BrickColor{255, 0, 0}));
	auto part_b = add_part_with_path(
	    g, RootEnvId,
	    make_brick(2, 4, BrickHeightPerPlate, BrickColor{0, 255, 0}));
	auto part_c = add_part_with_path(
	    g, RootEnvId,
	    make_brick(2, 4, BrickHeightPerPlate, BrickColor{0, 0, 255}));
	assert(part_a && part_b && part_c);

	V view{g};
	assert(view.connect({part_a->first, BrickPart::StudId},
	                    {part_b->first, BrickPart::HoleId}, {},
	                    AlignPolicy::None));
	view.set_component_pose<Frame::EnvLocal>(
	    part_a->first,
	    {Eigen::Quaterniond::Identity(), Eigen::Vector3d{5.0, 5.0, 0.5}});
	view.set_component_pose<Frame::EnvLocal>(
	    part_c->first,
	    {Eigen::Quaterniond{Eigen::AngleAxisd{0.3, Eigen::Vector3d::UnitZ()}},
	     Eigen::Vector3d{5.25, 5.1, 0.5}});

	const Transformd T_a_before =
	    view.part_pose<Frame::EnvLocal>(part_a->first);
	const Transformd T_c_before =
	    view.part_pose<Frame::EnvLocal>(part_c->first);
	const Transformd T_a_c_before = inverse(T_a_before) * T_c_before;

	ArrangeConfig config{
	    .region = {.x_min = -1.0,
	               .y_min = -1.0,
	               .x_max = 1.0,
	               .y_max = 1.0,
	               .z = 0.0},
	    .clearance_xy = 0.001,
	    .grid_resolution = 0.001,
	    .allow_rotation = false,
	};
	std::vector structures{
	    MultiComponentSelection{std::vector{part_a->first, part_c->first}},
	};
	std::array<PartId, 0> obstacle_parts;
	std::array<BBox2d, 0> obstacle_regions;
	ArrangeResult result = arrange_parts_on_table(
	    view, config, structures, obstacle_parts, obstacle_regions);

	assert(result.unplaced_parts.empty());
	assert(result.placed_parts.size() == 3);
	const std::unordered_set<PartId> placed{result.placed_parts.begin(),
	                                        result.placed_parts.end()};
	assert((placed == std::unordered_set<PartId>{part_a->first, part_b->first,
	                                             part_c->first}));

	const Transformd T_a_after = view.part_pose<Frame::EnvLocal>(part_a->first);
	const Transformd T_c_after = view.part_pose<Frame::EnvLocal>(part_c->first);
	assert(SE3d{}.almost_equal(inverse(T_a_after) * T_c_after, T_a_c_before));
	assert(!SE3d{}.almost_equal(T_a_after, T_a_before));
}

static void test_arrange_rejects_overlapping_structures_before_pose_write() {
	auto stage = make_stage();
	G g(stage);
	auto part_a = add_part_with_path(
	    g, RootEnvId,
	    make_brick(2, 4, BrickHeightPerPlate, BrickColor{255, 0, 0}));
	auto part_b = add_part_with_path(
	    g, RootEnvId,
	    make_brick(2, 4, BrickHeightPerPlate, BrickColor{0, 255, 0}));
	assert(part_a && part_b);

	V view{g};
	assert(view.connect({part_a->first, BrickPart::StudId},
	                    {part_b->first, BrickPart::HoleId}, {},
	                    AlignPolicy::None));
	view.set_component_pose<Frame::EnvLocal>(
	    part_a->first,
	    {Eigen::Quaterniond::Identity(), Eigen::Vector3d{0.4, 0.5, 0.6}});
	const Transformd T_a_before =
	    view.part_pose<Frame::EnvLocal>(part_a->first);
	const Transformd T_b_before =
	    view.part_pose<Frame::EnvLocal>(part_b->first);

	ArrangeConfig config{
	    .region = {.x_min = -1.0,
	               .y_min = -1.0,
	               .x_max = 1.0,
	               .y_max = 1.0,
	               .z = 0.0},
	};
	std::vector structures{
	    ComponentSelection<PartId>{.root = part_a->first},
	    ComponentSelection<PartId>{.root = part_b->first},
	};
	std::array<PartId, 0> obstacle_parts;
	std::array<BBox2d, 0> obstacle_regions;
	bool rejected = false;
	try {
		(void)arrange_parts_on_table(view, config, structures, obstacle_parts,
		                             obstacle_regions);
	} catch (const std::invalid_argument &) {
		rejected = true;
	}
	assert(rejected);
	assert(SE3d{}.almost_equal(view.part_pose<Frame::EnvLocal>(part_a->first),
	                           T_a_before));
	assert(SE3d{}.almost_equal(view.part_pose<Frame::EnvLocal>(part_b->first),
	                           T_b_before));
}

static void test_arrange_accepts_lazy_obstacle_ranges() {
	auto stage = make_stage();
	G g(stage);
	auto part = add_part_with_path(
	    g, RootEnvId,
	    make_brick(2, 4, BrickHeightPerPlate, BrickColor{255, 0, 0}));
	assert(part);

	V view{g};
	view.set_component_pose<Frame::EnvLocal>(
	    part->first,
	    {Eigen::Quaterniond::Identity(), Eigen::Vector3d{0.4, 0.5, 0.6}});
	const Transformd pose_before = view.part_pose<Frame::EnvLocal>(part->first);
	ArrangeConfig config{
	    .region = {.x_min = -0.1,
	               .y_min = -0.1,
	               .x_max = 0.1,
	               .y_max = 0.1,
	               .z = 0.0},
	    .clearance_xy = 0.0,
	    .grid_resolution = 0.01,
	    .allow_rotation = false,
	};
	std::vector structures{
	    ComponentSelection<PartId>{.root = part->first},
	};
	auto obstacle_parts = std::views::single(part->first);
	auto obstacle_regions = std::views::single(BBox2d{
	    .min = {-0.1, -0.1},
	    .max = {0.1, 0.1},
	});
	ArrangeResult result = arrange_parts_on_table(
	    view, config, structures, obstacle_parts, obstacle_regions);

	assert(result.placed_parts.empty());
	assert(result.unplaced_parts == std::vector{part->first});
	assert(SE3d{}.almost_equal(view.part_pose<Frame::EnvLocal>(part->first),
	                           pose_before));
}

static void test_workspace_config_resolves_obstacles_for_member_arrangement() {
	auto stage = make_stage();
	assert(stage->SetMetadata(pxr::TfToken{"metersPerUnit"}, 1.0));
	constexpr EnvId other_env_id = 7;
	create_env_root(stage, other_env_id);
	const pxr::SdfPath workspace_path{"/World/Workspace"};
	const pxr::SdfPath obstacle_path{"/World/Obstacle"};
	const pxr::SdfPath other_env_obstacle_path =
	    path_for_env(other_env_id).AppendChild(pxr::TfToken{"Obstacle"});
	pxr::UsdPrim workspace =
	    stage->DefinePrim(workspace_path, pxr::TfToken{"Cube"});
	pxr::UsdPrim obstacle =
	    stage->DefinePrim(obstacle_path, pxr::TfToken{"Cube"});
	pxr::UsdPrim other_env_obstacle =
	    stage->DefinePrim(other_env_obstacle_path, pxr::TfToken{"Cube"});
	assert(workspace && obstacle && other_env_obstacle);
	assert(workspace
	           .CreateAttribute(pxr::UsdGeomTokens->size,
	                            pxr::SdfValueTypeNames->Double)
	           .Set(2.0));
	assert(obstacle
	           .CreateAttribute(pxr::UsdGeomTokens->size,
	                            pxr::SdfValueTypeNames->Double)
	           .Set(2.0));
	assert(other_env_obstacle
	           .CreateAttribute(pxr::UsdGeomTokens->size,
	                            pxr::SdfValueTypeNames->Double)
	           .Set(2.0));
	assert(workspace
	           .CreateAttribute(LegoTokens->LegoWorkspaceClearance,
	                            pxr::SdfValueTypeNames->Double)
	           .Set(0.0));
	assert(workspace
	           .CreateAttribute(LegoTokens->LegoWorkspaceGridResolution,
	                            pxr::SdfValueTypeNames->Double)
	           .Set(0.01));
	assert(workspace
	           .CreateAttribute(LegoTokens->LegoWorkspaceAllowRotation,
	                            pxr::SdfValueTypeNames->Bool)
	           .Set(false));
	assert(workspace.CreateRelationship(LegoTokens->LegoWorkspaceObstacles)
	           .SetTargets(
	               pxr::SdfPathVector{other_env_obstacle_path, obstacle_path}));

	std::optional<WorkspaceConfig> config =
	    WorkspaceConfig::from_prim(workspace);
	assert(config);
	assert(std::abs(config->arrange_config.region.x_min + 1.0) < 1e-9);
	assert(std::abs(config->arrange_config.region.y_min + 1.0) < 1e-9);
	assert(std::abs(config->arrange_config.region.x_max - 1.0) < 1e-9);
	assert(std::abs(config->arrange_config.region.y_max - 1.0) < 1e-9);
	assert(std::abs(config->arrange_config.region.z + 1.0) < 1e-9);
	assert(config->arrange_config.clearance_xy == 0.0);
	assert(config->arrange_config.grid_resolution == 0.01);
	assert(!config->arrange_config.allow_rotation);
	assert(config->obstacle_regions.size() == 1);
	assert((config->obstacle_regions.front().min - Eigen::Vector2d{-1.0, -1.0})
	           .norm() < 1e-9);
	assert((config->obstacle_regions.front().max - Eigen::Vector2d{1.0, 1.0})
	           .norm() < 1e-9);

	G g(stage);
	auto part = add_part_with_path(
	    g, RootEnvId,
	    make_brick(2, 4, BrickHeightPerPlate, BrickColor{255, 0, 0}));
	assert(part);
	V view{g};
	std::vector structures{
	    ComponentSelection<PartId>{.root = part->first},
	};
	std::array<PartId, 0> obstacle_parts;
	ArrangeResult result =
	    config->arrange_parts(view, structures, obstacle_parts);
	assert(result.placed_parts.empty());
	assert(result.unplaced_parts == std::vector{part->first});
}

// --------------------------- hook tests ---------------------------

struct Hooks;
using GH = UsdGraph<Parts, PartAuthors, PartParsers, Hooks>;
using GHT = GH::TopologyGraph;

struct Hooks {
	using PW = UsdPartWrapper<BrickPart>;
	using CSW = SimpleWrapper<ConnectionSegment>;
	using CBW = SimpleWrapper<ConnectionBundle>;

	GH *g = nullptr;

	int added_calls = 0;
	int removing_calls = 0;
	int connected_calls = 0;
	int disconnecting_calls = 0;
	int bundle_created_calls = 0;
	int bundle_removing_calls = 0;

	PartId last_added_pid{};

	bool removing_alive_in_store = false;
	bool removing_has_any_connections = false;

	ConnSegId last_csid{};
	ConnSegRef last_csref{};
	bool connect_bundle_has_csid = false;
	bool disconnect_bundle_has_csid = false;

	ConnectionBundleKey last_created_key{0, 0};
	ConnectionBundleKey last_removed_key{0, 0};
	std::size_t created_bundle_size = 0;
	std::size_t removing_bundle_size = 0;

	void on_part_added(GHT::PartEntry entry) {
		++added_calls;
		last_added_pid = entry.template key<PartId>();
	}

	void on_part_removing(GHT::PartEntry entry) {
		++removing_calls;
		PartId pid = entry.template key<PartId>();
		removing_alive_in_store = g->topology().parts().contains(pid);
		entry.visit([&](auto &pw) {
			removing_has_any_connections =
			    (!pw.incomings().empty() || !pw.outgoings().empty());
		});
	}

	void on_connected(GHT::ConnSegEntry cs_entry, GHT::ConnBundleEntry cb_entry,
	                  [[maybe_unused]] const InterfaceSpec &stud_spec,
	                  [[maybe_unused]] const InterfaceSpec &hole_spec) {
		++connected_calls;
		last_csid = cs_entry.template key<ConnSegId>();
		last_csref = cs_entry.template key<ConnSegRef>();
		connect_bundle_has_csid =
		    cb_entry.second.wrapped().conn_seg_ids.contains(last_csid);
	}

	void on_disconnecting(GHT::ConnSegEntry cs_entry,
	                      [[maybe_unused]] GHT::ConnBundleEntry cb_entry) {
		++disconnecting_calls;
		auto csid = cs_entry.template key<ConnSegId>();
		auto &cbw = cb_entry.second;
		disconnect_bundle_has_csid = cbw.wrapped().conn_seg_ids.contains(csid);
	}

	void on_bundle_created(GHT::ConnBundleEntry cb_entry) {
		++bundle_created_calls;
		last_created_key = cb_entry.first;
		auto &cbw = cb_entry.second;
		created_bundle_size = cbw.wrapped().conn_seg_ids.size();
	}

	void on_bundle_removing(GHT::ConnBundleEntry cb_entry) {
		++bundle_removing_calls;
		last_removed_key = cb_entry.first;
		auto &cbw = cb_entry.second;
		removing_bundle_size = cbw.wrapped().conn_seg_ids.size();
	}
};

// Compile-time traits: default (NoHooks) graph should report no hooks.
static_assert(!G::HasOnPartAddedHook);
static_assert(!G::HasOnPartRemovingHook);
static_assert(!G::HasOnConnectedHook);
static_assert(!G::HasOnDisconnectingHook);
static_assert(!G::HasOnBundleCreatedHook);
static_assert(!G::HasOnBundleRemovingHook);

// Hook-enabled graph should report all hooks available.
static_assert(GH::HasOnPartAddedHook);
static_assert(GH::HasOnPartRemovingHook);
static_assert(GH::HasOnConnectedHook);
static_assert(GH::HasOnDisconnectingHook);
static_assert(GH::HasOnBundleCreatedHook);
static_assert(GH::HasOnBundleRemovingHook);

static void test_graph_calls_are_synchronous_inside_outer_change_block() {
	auto stage = make_stage();
	GH g(stage);
	pxr::SdfLayerHandle layer = stage->GetEditTarget().GetLayer();
	Hooks hooks;
	g.set_hooks(&hooks);
	hooks.g = &g;
	TopologyView view{g};
	BrickPart brick_a = make_brick(2, 4, BrickHeightPerPlate, {255, 0, 0});
	BrickPart brick_b = make_brick(2, 4, BrickHeightPerPlate, {0, 255, 0});
	PartId pid_a;
	PartId pid_b;
	ConnSegId csid;
	pxr::SdfPath path_a;
	pxr::SdfPath path_b;
	pxr::SdfPath conn_path;
	Transformd pose_a{Eigen::Quaterniond::Identity(), {0.2, -0.1, 0.3}};

	{
		pxr::SdfChangeBlock outer_changes;
		auto added_a = g.add_part(RootEnvId, brick_a);
		auto added_b = g.add_part(RootEnvId, brick_b);
		assert(added_a && added_b);
		pid_a = *added_a;
		pid_b = *added_b;
		path_a = g.topology().parts().template key_of<pxr::SdfPath>(pid_a);
		path_b = g.topology().parts().template key_of<pxr::SdfPath>(pid_b);
		view.set_part_pose<Frame::EnvLocal>(pid_a, pose_a);
		auto connected =
		    view.connect({pid_a, BrickPart::StudId}, {pid_b, BrickPart::HoleId},
		                 {}, AlignPolicy::None);
		assert(connected);
		csid = *connected;
		conn_path =
		    g.topology().connection_segments().template key_of<pxr::SdfPath>(
		        csid);

		assert(g.topology().parts().size() == 2);
		assert(g.topology().connection_segments().size() == 1);
		assert(SE3d{}.almost_equal(view.part_pose<Frame::EnvLocal>(pid_a),
		                           pose_a));
		assert(layer->GetPrimAtPath(path_a));
		assert(layer->GetPrimAtPath(path_b));
		assert(layer->GetPrimAtPath(conn_path));
		assert(hooks.added_calls == 2);
		assert(hooks.connected_calls == 1);
		assert(hooks.bundle_created_calls == 1);
	}

	assert(stage->GetPrimAtPath(path_a));
	assert(stage->GetPrimAtPath(path_b));
	assert(stage->GetPrimAtPath(conn_path));
	assert(g.topology().parts().template key_of<PartId>(path_a) == pid_a);
	assert(g.topology().parts().template key_of<PartId>(path_b) == pid_b);
	assert(g.topology().connection_segments().template key_of<ConnSegId>(
	           conn_path) == csid);
	assert(hooks.added_calls == 2);
	assert(hooks.removing_calls == 0);
	assert(hooks.connected_calls == 1);
	assert(hooks.disconnecting_calls == 0);
	assert(hooks.bundle_created_calls == 1);
	assert(hooks.bundle_removing_calls == 0);
}

// Hooks should be plumbed through get_hooks/set_hooks and invoked on graph ops.
static void test_usd_graph_hooks_part_added_and_get_set() {
	auto stage = make_stage();
	GH g(stage);

	// Initially, hooks pointer is null.
	assert(g.get_hooks() == nullptr);

	Hooks hooks;
	g.set_hooks(&hooks);
	hooks.g = &g;

	assert(g.get_hooks() == &hooks);

	BrickColor red{255, 0, 0};
	BrickColor green{0, 255, 0};
	BrickPart brickA = make_brick(2, 4, BrickHeightPerPlate, red);
	BrickPart brickB = make_brick(2, 4, BrickHeightPerPlate, green);

	EnvId env_id = 42;
	create_env_root(stage, env_id);

	auto pathA_opt = add_part_with_path(g, env_id, brickA);
	auto pathB_opt = add_part_with_path(g, env_id, brickB);
	assert(pathA_opt.has_value() && pathB_opt.has_value());
	auto [pidA_added, pathA] = *pathA_opt;
	auto [pidB_added, pathB] = *pathB_opt;

	const PartId *pidA = g.topology().parts().find_key<PartId>(pathA);
	const PartId *pidB = g.topology().parts().find_key<PartId>(pathB);
	assert(pidA && pidB);

	// Hooks must have observed both part additions.
	assert(hooks.added_calls == 2);
	assert(hooks.last_added_pid == *pidB);
}

// Connection lifecycle from graph API should drive connection-related hooks.
static void test_usd_graph_hooks_connection_lifecycle() {
	auto stage = make_stage();
	GH g(stage);

	Hooks hooks;
	g.set_hooks(&hooks);
	hooks.g = &g;

	BrickColor red{255, 0, 0};
	BrickColor green{0, 255, 0};
	BrickPart brickA = make_brick(2, 4, BrickHeightPerPlate, red);
	BrickPart brickB = make_brick(2, 4, BrickHeightPerPlate, green);

	EnvId env_id = 7;
	create_env_root(stage, env_id);

	auto pathA_opt = add_part_with_path(g, env_id, brickA);
	auto pathB_opt = add_part_with_path(g, env_id, brickB);
	assert(pathA_opt.has_value() && pathB_opt.has_value());
	[[maybe_unused]] auto [ignored_pidA8, pathA] = *pathA_opt;
	[[maybe_unused]] auto [ignored_pidB8, pathB] = *pathB_opt;

	const PartId *pidA = g.topology().parts().find_key<PartId>(pathA);
	const PartId *pidB = g.topology().parts().find_key<PartId>(pathB);
	assert(pidA && pidB);

	InterfaceRef stud_if{*pidA, BrickPart::StudId};
	InterfaceRef hole_if{*pidB, BrickPart::HoleId};
	ConnectionSegment cs{};

	TopologyView view{g};
	auto connected = view.connect(stud_if, hole_if, cs);
	assert(connected.has_value());
	ConnSegId csid = *connected;
	// First realized connection between this pair creates a bundle and a segment.
	assert(hooks.bundle_created_calls == 1);
	assert(hooks.connected_calls == 1);
	assert((hooks.last_created_key == ConnectionBundleKey{*pidA, *pidB}));
	assert(hooks.created_bundle_size == 1);
	assert(hooks.connect_bundle_has_csid);

	// Disconnect via USD-facing API should drive disconnecting + bundle_removing.
	auto disconnected = view.disconnect(csid);
	assert(disconnected);

	assert(hooks.disconnecting_calls == 1);
	assert(hooks.bundle_removing_calls == 1);
	assert((hooks.last_removed_key == ConnectionBundleKey{*pidA, *pidB}));
	// By convention, bundle_removing sees the bundle while it still contains
	// the last connection segment.
	assert(hooks.removing_bundle_size == 1);
}

} // namespace

int main() {
	test_environment_paths_are_canonical();
	test_unmanaged_part_rejects_structural_roots();
	test_unmanaged_connection_rejects_structural_roots();
	test_initial_sync_prepopulated_stage();
	test_initial_sync_part_without_collider_prims();
	test_prototype_author_replaces_existing_roots();
	test_initial_sync_cross_env_connection_stays_unrealized();
	test_incremental_alloc_via_allocator();
	test_connection_before_parts_unrealized_then_realized();
	test_cross_env_connection_before_parts_stays_unrealized();
	test_deallocate_managed_removes_graph_state();
	test_resync_part_modified_updates_brick();
	test_resync_part_becomes_unrecognized();
	test_resync_connection_modified_segment_updates_topology();
	test_layered_connection_authoring_replaces_targets();
	test_layered_pose_override_and_lower_part_removal();
	test_layered_overlapping_part_removal_reuses_current_spec();
	test_layered_class_blocks_deeper_definition_on_removal();
	test_layered_inactive_lower_part_removal_deletes_current_spec();
	test_layered_lower_connection_disconnect();
	test_stronger_local_spec_rejects_graph_mutation();
	test_resync_cross_env_connection_stays_unrealized();
	test_resync_unrealized_connection_deleted_cleans_state();
	test_add_part_graph_to_usd();
	test_remove_part_no_connections_graph_api();
	test_remove_part_unmanaged_returns_false();
	test_part_editor_environment_and_ownership_contract();
	test_authored_mass_properties_roundtrip_inertia_tensor();
	test_unrealized_helpers_for_managed_connection_only();
	test_remove_part_with_unrealized_connection();
	test_connect_and_disconnect_realized_view_api();
	test_connect_invalid_endpoints_returns_error();
	test_connect_cross_env_returns_error_without_pose_changes();
	test_rejected_aligned_connect_preserves_poses();
	test_connect_align_move_hole_component();
	test_connect_align_move_stud_component();
	test_connect_align_policy_none_preserves_env_poses();
	test_disconnect_errors_leave_state_unchanged();
	test_usd_graph_view_set_component_pose_env_local_single_part();
	test_usd_graph_pose_preserves_float_orient_precision();
	test_set_attr_throws_on_incompatible_existing_type();
	test_usd_graph_view_set_component_pose_env_local_two_parts_connected();
	test_usd_graph_view_part_pose_env_local_single_part();
	test_usd_graph_view_part_pose_env_local_two_parts_connected();
	test_usd_graph_view_env_origin_and_pose_frames();
	test_usd_graph_view_set_part_pose_moves_only_one_part();
	test_usd_graph_view_set_component_pose_world();
	test_usd_graph_view_connect_disconnect_and_errors();
	test_usd_graph_view_connect_allows_consistent_cycle_edge();
	test_usd_graph_view_connect_preserves_topology_errors();
	test_raw_allocator_projection_waits_for_outer_change_block();
	test_managed_allocation_avoids_loaded_layer_collisions();
	test_part_root_rejects_non_rigid_and_reset_xforms();
	test_projection_eligibility_matches_default_traversal();
	test_collider_order_is_part_identity();
	test_environment_membership_is_exact();
	test_env_roots_changed_info_updates_world_pose_without_part_id_churn();
	test_meters_per_unit_refreshes_cached_pose_without_id_churn();
	test_managed_part_removal_preserves_unmanaged_connection_spec();
	test_topology_blocked_connections_retry_on_notice();
	test_notice_sync_is_local();
	test_arrange_multi_component_structure_expands_results();
	test_arrange_rejects_overlapping_structures_before_pose_write();
	test_arrange_accepts_lazy_obstacle_ranges();
	test_workspace_config_resolves_obstacles_for_member_arrangement();
	test_graph_calls_are_synchronous_inside_outer_change_block();
	test_usd_graph_hooks_part_added_and_get_set();
	test_usd_graph_hooks_connection_lifecycle();
	return 0;
}
