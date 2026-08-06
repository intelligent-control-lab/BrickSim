import std;
import bricksim.arrangement.layout;
import bricksim.arrangement.workspace;
import bricksim.core.parts;
import bricksim.core.brick_part;
import bricksim.core.units;
import bricksim.core.topology_types;
import bricksim.core.connection_edit_capabilities;
import bricksim.core.part_edit_capabilities;
import bricksim.core.env_capabilities;
import bricksim.core.pose_capabilities;
import bricksim.core.topology_capabilities;
import bricksim.core.topology_selection;
import bricksim.usd.usd_graph;
import bricksim.usd.author;
import bricksim.usd.parse;
import bricksim.usd.tokens;
import bricksim.usd.env_paths;
import bricksim.utils.transforms;
import bricksim.utils.type_list;
import bricksim.utils.bbox;
import bricksim.vendor;

#include <cassert>

using namespace bricksim;

namespace {

using Parts = type_list<BrickPart>;
using PartAuthors = type_list<PrototypeBrickAuthor>;
using PartParsers = type_list<BrickParser>;
using G = UsdGraph<Parts, PartAuthors, PartParsers>;
using V = TopologyView<G>;

// Create the minimal canonical root stage shared by arrangement tests.
pxr::UsdStageRefPtr make_stage() {
	pxr::UsdStageRefPtr stage = pxr::UsdStage::CreateInMemory();
	auto world_prim = pxr::SdfCreatePrimInLayer(
	    stage->GetEditTarget().GetLayer(), pxr::SdfPath("/World"));
	world_prim->SetSpecifier(pxr::SdfSpecifierDef);
	world_prim->SetTypeName(pxr::UsdGeomTokens->Xform);
	return stage;
}

// Provision a brick and return its topology ID for arrangement assertions.
PartId provision_part(G &graph, EnvId env_id, BrickPart part) {
	V view{graph};
	PartProvisioner provisioner{view, EnvSelection{env_id}};
	auto pid = provisioner.provision_part(std::move(part));
	assert(pid);
	return *pid;
}

// Construct the brick geometry used throughout arrangement feature tests.
BrickPart make_brick(BrickUnit L, BrickUnit W, PlateUnit H, BrickColor color) {
	return BrickPart(L, W, H, color);
}

void test_arrange_multi_component_structure_expands_results() {
	auto stage = make_stage();
	G g(stage);
	auto part_a = provision_part(
	    g, RootEnvId,
	    make_brick(2, 4, BrickHeightPerPlate, BrickColor{255, 0, 0}));
	auto part_b = provision_part(
	    g, RootEnvId,
	    make_brick(2, 4, BrickHeightPerPlate, BrickColor{0, 255, 0}));
	auto part_c = provision_part(
	    g, RootEnvId,
	    make_brick(2, 4, BrickHeightPerPlate, BrickColor{0, 0, 255}));
	V view{g};
	assert(view.connect({part_a, BrickPart::StudId},
	                    {part_b, BrickPart::HoleId}, {}, AlignPolicy::None));
	view.set_component_pose<Frame::EnvLocal>(
	    part_a,
	    {Eigen::Quaterniond::Identity(), Eigen::Vector3d{5.0, 5.0, 0.5}});
	view.set_component_pose<Frame::EnvLocal>(
	    part_c,
	    {Eigen::Quaterniond{Eigen::AngleAxisd{0.3, Eigen::Vector3d::UnitZ()}},
	     Eigen::Vector3d{5.25, 5.1, 0.5}});

	const Transformd T_a_before = view.part_pose<Frame::EnvLocal>(part_a);
	const Transformd T_c_before = view.part_pose<Frame::EnvLocal>(part_c);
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
	    MultiComponentSelection{std::vector{part_a, part_c}},
	};
	std::array<PartId, 0> obstacle_parts;
	std::array<BBox2d, 0> obstacle_regions;
	ArrangeResult result = arrange_parts_on_table(
	    view, config, structures, obstacle_parts, obstacle_regions);

	assert(result.unplaced_parts.empty());
	assert(result.placed_parts.size() == 3);
	const std::unordered_set<PartId> placed{result.placed_parts.begin(),
	                                        result.placed_parts.end()};
	assert((placed == std::unordered_set<PartId>{part_a, part_b, part_c}));

	const Transformd T_a_after = view.part_pose<Frame::EnvLocal>(part_a);
	const Transformd T_c_after = view.part_pose<Frame::EnvLocal>(part_c);
	assert(SE3d{}.almost_equal(inverse(T_a_after) * T_c_after, T_a_c_before));
	assert(!SE3d{}.almost_equal(T_a_after, T_a_before));
}

void test_arrange_rejects_overlapping_structures_before_pose_write() {
	auto stage = make_stage();
	G g(stage);
	auto part_a = provision_part(
	    g, RootEnvId,
	    make_brick(2, 4, BrickHeightPerPlate, BrickColor{255, 0, 0}));
	auto part_b = provision_part(
	    g, RootEnvId,
	    make_brick(2, 4, BrickHeightPerPlate, BrickColor{0, 255, 0}));
	V view{g};
	assert(view.connect({part_a, BrickPart::StudId},
	                    {part_b, BrickPart::HoleId}, {}, AlignPolicy::None));
	view.set_component_pose<Frame::EnvLocal>(
	    part_a,
	    {Eigen::Quaterniond::Identity(), Eigen::Vector3d{0.4, 0.5, 0.6}});
	const Transformd T_a_before = view.part_pose<Frame::EnvLocal>(part_a);
	const Transformd T_b_before = view.part_pose<Frame::EnvLocal>(part_b);

	ArrangeConfig config{
	    .region = {.x_min = -1.0,
	               .y_min = -1.0,
	               .x_max = 1.0,
	               .y_max = 1.0,
	               .z = 0.0},
	};
	std::vector structures{
	    ComponentSelection<PartId>{.root = part_a},
	    ComponentSelection<PartId>{.root = part_b},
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
	assert(SE3d{}.almost_equal(view.part_pose<Frame::EnvLocal>(part_a),
	                           T_a_before));
	assert(SE3d{}.almost_equal(view.part_pose<Frame::EnvLocal>(part_b),
	                           T_b_before));
}

void test_arrange_accepts_lazy_obstacle_ranges() {
	auto stage = make_stage();
	G g(stage);
	auto part = provision_part(
	    g, RootEnvId,
	    make_brick(2, 4, BrickHeightPerPlate, BrickColor{255, 0, 0}));
	V view{g};
	view.set_component_pose<Frame::EnvLocal>(
	    part, {Eigen::Quaterniond::Identity(), Eigen::Vector3d{0.4, 0.5, 0.6}});
	const Transformd pose_before = view.part_pose<Frame::EnvLocal>(part);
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
	    ComponentSelection<PartId>{.root = part},
	};
	auto obstacle_parts = std::views::single(part);
	auto obstacle_regions = std::views::single(BBox2d{
	    .min = {-0.1, -0.1},
	    .max = {0.1, 0.1},
	});
	ArrangeResult result = arrange_parts_on_table(
	    view, config, structures, obstacle_parts, obstacle_regions);

	assert(result.placed_parts.empty());
	assert(result.unplaced_parts == std::vector{part});
	assert(SE3d{}.almost_equal(view.part_pose<Frame::EnvLocal>(part),
	                           pose_before));
}

void test_workspace_config_resolves_obstacles_for_member_arrangement() {
	auto stage = make_stage();
	assert(stage->SetMetadata(pxr::TfToken{"metersPerUnit"}, 1.0));
	constexpr EnvId other_env_id = 7;
	auto layer = stage->GetEditTarget().GetLayer();
	auto class_root = pxr::SdfCreatePrimInLayer(layer, EnvRootsPath);
	class_root->SetSpecifier(pxr::SdfSpecifierDef);
	class_root->SetTypeName(pxr::UsdGeomTokens->Scope);
	pxr::SdfPath other_env_path = path_for_env(other_env_id);
	auto other_env_root = pxr::SdfCreatePrimInLayer(layer, other_env_path);
	other_env_root->SetSpecifier(pxr::SdfSpecifierDef);
	other_env_root->SetTypeName(pxr::UsdGeomTokens->Xform);

	const pxr::SdfPath workspace_path{"/World/Workspace"};
	const pxr::SdfPath obstacle_path{"/World/Obstacle"};
	const pxr::SdfPath other_env_obstacle_path =
	    other_env_path.AppendChild(pxr::TfToken{"Obstacle"});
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
	auto part = provision_part(
	    g, RootEnvId,
	    make_brick(2, 4, BrickHeightPerPlate, BrickColor{255, 0, 0}));
	V view{g};
	std::vector structures{
	    ComponentSelection<PartId>{.root = part},
	};
	std::array<PartId, 0> obstacle_parts;
	ArrangeResult result =
	    config->arrange_parts(view, structures, obstacle_parts);
	assert(result.placed_parts.empty());
	assert(result.unplaced_parts == std::vector{part});
}

} // namespace

int main() {
	test_arrange_multi_component_structure_expands_results();
	test_arrange_rejects_overlapping_structures_before_pose_write();
	test_arrange_accepts_lazy_obstacle_ranges();
	test_workspace_config_resolves_obstacles_for_member_arrangement();
	return 0;
}
