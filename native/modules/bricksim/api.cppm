export module bricksim.api;

import std;
import bricksim.core.parts;
import bricksim.core.brick_part;
import bricksim.core.units;
import bricksim.core.topology_types;
import bricksim.core.topology_graph;
import bricksim.core.topology_capabilities;
import bricksim.core.part_edit_capabilities;
import bricksim.core.pose_capabilities;
import bricksim.core.topology_selection;
import bricksim.core.connections;
import bricksim.core.env_capabilities;
import bricksim.physx.assembly;
import bricksim.physx.breakage;
import bricksim.physx.physics_graph;
import bricksim.arrangement.layout;
import bricksim.arrangement.workspace;
import bricksim.usd.usd_graph;
import bricksim.omni.usd_physics_bridge;
import bricksim.omni.lego_runtime;
import bricksim.utils.conversions;
import bricksim.utils.transforms;
import bricksim.utils.c4_rotation;
import bricksim.utils.bbox;
import bricksim.usd.env_paths;
import bricksim.serialization;
import bricksim.vendor;

namespace bricksim::api {

using World = LegoRuntime::World;
using UsdPartId = World::Bridge::UsdPartId;
using PhysicsPartId = World::Bridge::PhysicsPartId;
using UsdConnSegId = World::Bridge::UsdConnSegId;
using PhysicsConnSegId = World::Bridge::PhysicsConnSegId;
using UsdGraph = World::UsdGraph;

using QuatArray = std::array<double, 4>; // w, x, y, z
using PosArray = std::array<double, 3>;  // x, y, z
using PathStr = std::string;
using BBox2dArray = std::array<double, 4>; // min_x, min_y, max_x, max_y
using TransformTuple = std::tuple<QuatArray, PosArray>;

World &lego_world() {
	World *world = LegoRuntime::instance().world();
	if (!world) {
		throw std::runtime_error("No stage is currently attached");
	}
	return *world;
}

auto &usd_graph() {
	return lego_world().usd_graph();
}

PartId usd_part_id(const PathStr &part_path) {
	TopologyView view{usd_graph()};
	return view.parts().template key_of<PartId>(pxr::SdfPath{part_path});
}

std::vector<PartId> usd_part_ids(const std::vector<PathStr> &part_paths) {
	std::vector<PartId> part_ids;
	part_ids.reserve(part_paths.size());
	for (const auto &path : part_paths) {
		part_ids.emplace_back(usd_part_id(path));
	}
	return part_ids;
}

PathStr usd_part_path(PartId pid) {
	TopologyView view{usd_graph()};
	return view.parts().template key_of<pxr::SdfPath>(pid).GetAsString();
}

std::vector<PathStr> usd_part_paths(const std::vector<PartId> &part_ids) {
	std::vector<PathStr> part_paths;
	part_paths.reserve(part_ids.size());
	for (PartId pid : part_ids) {
		part_paths.emplace_back(usd_part_path(pid));
	}
	return part_paths;
}

PathStr usd_conn_path(ConnSegId csid) {
	TopologyView view{usd_graph()};
	return view.connection_segments()
	    .template key_of<pxr::SdfPath>(csid)
	    .GetAsString();
}

std::vector<PathStr> usd_conn_paths(const std::vector<ConnSegId> &conn_ids) {
	std::vector<PathStr> conn_paths;
	conn_paths.reserve(conn_ids.size());
	for (ConnSegId csid : conn_ids) {
		conn_paths.emplace_back(usd_conn_path(csid));
	}
	return conn_paths;
}

Transformd transform_from_arrays(const std::optional<QuatArray> &rot,
                                 const std::optional<PosArray> &pos) {
	return {
	    as<Eigen::Quaterniond>(rot.value_or({1.0, 0.0, 0.0, 0.0})),
	    as<Eigen::Vector3d>(pos.value_or({0.0, 0.0, 0.0})),
	};
}

TransformTuple transform_to_arrays(const Transformd &T) {
	const auto &[q, t] = T;
	return {as_array<double>(q), as_array<double, 3>(t)};
}

export PathStr allocate_brick_part(const std::array<BrickUnit, 3> &dimensions,
                                   const BrickColor &color, EnvId env_id,
                                   const std::optional<QuatArray> &rot,
                                   const std::optional<PosArray> &pos) {
	BrickPart part{dimensions[0], dimensions[1], dimensions[2], color};
	TopologyView view{usd_graph()};
	PartProvisioner provisioner{view, EnvSelection{env_id}};
	auto added = provisioner.provision_part(std::move(part));
	if (!added) {
		throw std::runtime_error(std::format(
		    "Failed to allocate brick part of dimensions {}x{}x{} in env {}",
		    dimensions[0], dimensions[1], dimensions[2], env_id));
	}
	PartId pid = *added;
	pxr::SdfPath path = view.parts().template key_of<pxr::SdfPath>(pid);
	if (rot || pos) {
		Transformd T_env_part = transform_from_arrays(rot, pos);
		view.set_component_pose<Frame::EnvLocal>(pid, T_env_part);
	}
	return path.GetAsString();
}

export void
allocate_unmanaged_brick_part(const std::array<BrickUnit, 3> &dimensions,
                              const BrickColor &color, const PathStr &path) {
	BrickPart part{dimensions[0], dimensions[1], dimensions[2], color};
	usd_graph()
	    .allocator()
	    .allocate_part_unmanaged<UsdGraph::PartAuthorFor<BrickPart>>(
	        pxr::SdfPath{path}, part);
}

// Deallocates one realized managed part selected by its Sdf path.
export bool deallocate_part(const PathStr &part_path) {
	TopologyView view{usd_graph()};
	const PartId *pid =
	    view.parts().template find_key<PartId>(pxr::SdfPath{part_path});
	if (!pid) {
		return false;
	}

	return view.release_part(*pid).has_value();
}

export TransformTuple compute_graph_transform(const PathStr &a_path,
                                              const PathStr &b_path) {
	auto topology_view = TopologyView{usd_graph()};
	if (auto result = topology_view.lookup_topology_transform(
	        pxr::SdfPath{a_path}, pxr::SdfPath{b_path})) {
		return transform_to_arrays(*result);
	}
	throw std::runtime_error(std::format(
	    "No connection path found between parts {} and {}", a_path, b_path));
}

export TransformTuple
compute_connection_transform(const PathStr &stud_path, InterfaceId stud_if,
                             const PathStr &hole_path, InterfaceId hole_if,
                             const std::array<BrickUnit, 2> &offset, int yaw) {
	InterfaceRef stud_ref{usd_part_id(stud_path), stud_if};
	InterfaceRef hole_ref{usd_part_id(hole_path), hole_if};
	ConnectionSegment seg{
	    .offset = as<Eigen::Vector2i>(offset),
	    .yaw = to_c4(yaw),
	};
	auto topology_view = TopologyView{usd_graph()};
	InterfaceSpec stud_spec = topology_view.interface_spec_at(stud_ref);
	InterfaceSpec hole_spec = topology_view.interface_spec_at(hole_ref);
	Transformd T = seg.compute_transform(stud_spec, hole_spec);
	return transform_to_arrays(T);
}

export std::tuple<TransformTuple, TransformTuple>
compute_connection_local_transform(
    const PathStr &stud_path, InterfaceId stud_if, const PathStr &hole_path,
    InterfaceId hole_if, const std::array<BrickUnit, 2> &offset, int yaw) {
	InterfaceRef stud_ref{usd_part_id(stud_path), stud_if};
	InterfaceRef hole_ref{usd_part_id(hole_path), hole_if};
	ConnectionSegment seg{
	    .offset = as<Eigen::Vector2i>(offset),
	    .yaw = to_c4(yaw),
	};
	auto topology_view = TopologyView{usd_graph()};
	InterfaceSpec stud_spec = topology_view.interface_spec_at(stud_ref);
	InterfaceSpec hole_spec = topology_view.interface_spec_at(hole_ref);
	ConnectionLocalTransform T =
	    seg.compute_local_transform(stud_spec, hole_spec);
	return {
	    transform_to_arrays(T.T_stud_local),
	    transform_to_arrays(T.T_hole_local),
	};
}

export PathStr create_connection(const PathStr &stud_path, InterfaceId stud_if,
                                 const PathStr &hole_path, InterfaceId hole_if,
                                 const std::array<BrickUnit, 2> &offset,
                                 int yaw) {
	InterfaceRef stud_ref{usd_part_id(stud_path), stud_if};
	InterfaceRef hole_ref{usd_part_id(hole_path), hole_if};
	ConnectionSegment seg{
	    .offset = as<Eigen::Vector2i>(offset),
	    .yaw = to_c4(yaw),
	};
	TopologyView view{usd_graph()};
	auto connected = view.connect(stud_ref, hole_ref, seg);
	if (!connected) {
		throw std::runtime_error(std::format(
		    "Failed to create connection between stud {} and hole {}",
		    stud_path, hole_path));
	}
	ConnSegId csid = *connected;
	const pxr::SdfPath &conn_path =
	    view.connection_segments().template key_of<pxr::SdfPath>(csid);
	return conn_path.GetAsString();
}

export bool deallocate_connection(const PathStr &connection_path) {
	TopologyView view{usd_graph()};
	const ConnSegId *csid =
	    view.connection_segments().template find_key<ConnSegId>(
	        pxr::SdfPath{connection_path});
	if (!csid) {
		return false;
	}

	return view.disconnect(*csid).has_value();
}

// Clears managed parts and connections authored in the current edit-target
// layer for one environment. Returns false if that layer has no managed root;
// weaker-layer managed objects may become visible.
export bool deallocate_all_managed(EnvId env_id) {
	return usd_graph().allocator().deallocate_managed_all(env_id);
}

export nlohmann::ordered_json export_lego(EnvId env_id) {
	return LegoRuntime::Serializer{}.export_graph(
	    TopologyView{usd_graph()}, EnvSelection{env_id}, IncludePoseHints);
}

export std::tuple<std::unordered_map<std::int64_t, PathStr>,
                  std::unordered_map<std::int64_t, PathStr>>
import_lego(const nlohmann::ordered_json &json, EnvId env_id,
            const std::optional<QuatArray> &ref_rot,
            const std::optional<PosArray> &ref_pos) {
	JsonTopology topology = json;
	Transformd T_env_ref = transform_from_arrays(ref_rot, ref_pos);
	ImportedMapping imported;
	{
		// Publish provisioning, connections, and final poses in one change round.
		pxr::SdfChangeBlock changes;
		imported = LegoRuntime::Serializer{}.import_graph(
		    topology, TopologyView{usd_graph()}, EnvSelection{env_id},
		    ApplyPoseHints, T_env_ref);
	}
	// Convert id to path
	std::unordered_map<std::int64_t, PathStr> part_paths;
	for (const auto &[json_id, pid] : imported.parts) {
		part_paths.emplace(json_id, usd_part_path(pid));
	}
	std::unordered_map<std::int64_t, PathStr> conn_paths;
	for (const auto &[json_id, csid] : imported.conns) {
		conn_paths.emplace(json_id, usd_conn_path(csid));
	}
	return {std::move(part_paths), std::move(conn_paths)};
}

export std::unordered_map<std::int64_t, TransformTuple>
compute_structure_transforms(const nlohmann::ordered_json &json,
                             std::int64_t root) {
	using Serializer = LegoRuntime::Serializer;
	using Graph = LegoGraph<Serializer::PartTypeList>;
	Graph graph;
	JsonTopology topology = json;
	ImportedMapping imported = Serializer{}.import_graph(
	    topology, TopologyView{graph}, AllSelection{});

	auto root_it = imported.parts.find(root);
	if (root_it == imported.parts.end()) {
		return {};
	}
	const PartId root_pid = root_it->second;
	TopologyView view{graph};

	// Expand the first usable hint in each component into T_ref_part poses.
	std::unordered_map<PartId, Transformd> part_poses;
	part_poses.reserve(imported.parts.size());
	for (const JsonPoseHint &hint : topology.pose_hints) {
		auto hint_it = imported.parts.find(hint.part);
		if (hint_it == imported.parts.end()) {
			continue;
		}
		const PartId anchor = hint_it->second;
		if (part_poses.contains(anchor)) {
			continue;
		}
		const Transformd T_ref_anchor{as<Eigen::Quaterniond>(hint.rot),
		                              as<Eigen::Vector3d>(hint.pos)};
		for (auto [pid, T_anchor_part] :
		     view.component_view(anchor).topology_transforms()) {
			part_poses.emplace(pid, T_ref_anchor * T_anchor_part);
		}
	}

	// Relate every hinted component to the requested root. Without a hint in
	// the root component, no other component has a known root-relative pose.
	auto root_pose_it = part_poses.find(root_pid);
	if (root_pose_it == part_poses.end()) {
		part_poses.clear();
	} else {
		const Transformd T_root_ref = inverse(root_pose_it->second);
		for (auto &entry : part_poses) {
			entry.second = T_root_ref * entry.second;
		}
	}

	// The root component is always available from topology alone. Overwrite it
	// with its direct root traversal so the root is exactly identity.
	for (auto [pid, T_root_part] :
	     view.component_view(root_pid).topology_transforms()) {
		part_poses.insert_or_assign(pid, T_root_part);
	}

	std::unordered_map<std::int64_t, TransformTuple> result;
	result.reserve(part_poses.size());
	for (const auto &[json_id, pid] : imported.parts) {
		auto pose_it = part_poses.find(pid);
		if (pose_it != part_poses.end()) {
			result.emplace(json_id, transform_to_arrays(pose_it->second));
		}
	}
	return result;
}

export std::tuple<std::vector<PathStr>, std::vector<PathStr>>
compute_connected_component(const PathStr &part_path) {
	pxr::SdfPath root_path{part_path};
	TopologyView topology_view{usd_graph()};
	if (!topology_view.parts().contains(root_path)) {
		return {{}, {}};
	}
	std::vector<PathStr> part_paths;
	std::vector<PathStr> conn_paths;
	for (auto entry : topology_view.component_view(root_path).parts()) {
		part_paths.emplace_back(entry.key<pxr::SdfPath>().GetAsString());
		entry.visit([&](const auto &pw) {
			for (ConnSegId csid : pw.incomings()) {
				conn_paths.emplace_back(usd_conn_path(csid));
			}
		});
	}
	return {std::move(part_paths), std::move(conn_paths)};
}

export bool are_parts_connected(const PathStr &part_a_path,
                                const PathStr &part_b_path) {
	auto topology_view = TopologyView{usd_graph()};
	return topology_view.is_connected(pxr::SdfPath{part_a_path},
	                                  pxr::SdfPath{part_b_path});
}

export std::tuple<std::vector<PathStr>, std::vector<PathStr>>
arrange_parts_on_table(
    const std::vector<std::vector<PathStr>> &structures,
    const std::optional<std::vector<PathStr>> &obstacle_parts,
    const std::optional<std::vector<BBox2dArray>> &obstacle_regions,
    const BBox2dArray &table_xy, double table_z,
    std::optional<double> clearance_xy, std::optional<double> grid_resolution,
    std::optional<bool> allow_rotation) {
	ArrangeConfig config;
	config.region = {
	    .x_min = table_xy[0],
	    .y_min = table_xy[1],
	    .x_max = table_xy[2],
	    .y_max = table_xy[3],
	    .z = table_z,
	};
	if (clearance_xy) {
		config.clearance_xy = *clearance_xy;
	}
	if (grid_resolution) {
		config.grid_resolution = *grid_resolution;
	}
	if (allow_rotation) {
		config.allow_rotation = *allow_rotation;
	}

	std::vector<MultiComponentSelection<>> structure_selections;
	structure_selections.reserve(structures.size());
	for (const std::vector<PathStr> &structure : structures) {
		structure_selections.emplace_back(usd_part_ids(structure));
	}

	std::vector<PartId> obstacle_part_ids;
	if (obstacle_parts) {
		obstacle_part_ids = usd_part_ids(*obstacle_parts);
	}
	std::vector<BBox2d> obstacle_region_bounds;
	if (obstacle_regions) {
		obstacle_region_bounds.reserve(obstacle_regions->size());
		for (const BBox2dArray &region : *obstacle_regions) {
			obstacle_region_bounds.push_back({
			    .min = {region[0], region[1]},
			    .max = {region[2], region[3]},
			});
		}
	}

	TopologyView view{usd_graph()};
	ArrangeResult result = bricksim::arrange_parts_on_table(
	    view, config, structure_selections, obstacle_part_ids,
	    obstacle_region_bounds);
	return {
	    usd_part_paths(result.placed_parts),
	    usd_part_paths(result.unplaced_parts),
	};
}

export std::vector<BBox2dArray>
compute_obstacle_regions(const std::vector<PathStr> &obstacle_paths,
                         const BBox2dArray &table_xy, double table_z,
                         double clearance_height) {
	const TableRect table_region{
	    .x_min = table_xy[0],
	    .y_min = table_xy[1],
	    .x_max = table_xy[2],
	    .y_max = table_xy[3],
	    .z = table_z,
	};
	const pxr::UsdStageRefPtr &stage = usd_graph().stage();
	std::vector<pxr::SdfPath> obstacle_paths_pxr;
	obstacle_paths_pxr.reserve(obstacle_paths.size());
	for (auto &path_str : obstacle_paths) {
		obstacle_paths_pxr.emplace_back(path_str);
	}
	std::vector<BBox2dArray> result;
	std::vector<BBox2d> regions = compute_regions_to_avoid(
	    stage, table_region, clearance_height, obstacle_paths_pxr);
	result.reserve(regions.size());
	for (auto &region : regions) {
		result.push_back({
		    region.min.x(),
		    region.min.y(),
		    region.max.x(),
		    region.max.y(),
		});
	}
	return result;
}

export std::tuple<std::vector<PathStr>, std::vector<PathStr>>
arrange_parts_in_workspace(
    const PathStr &workspace_path,
    const std::vector<std::vector<PathStr>> &structures) {
	const pxr::UsdStageRefPtr &stage = usd_graph().stage();
	pxr::UsdPrim workspace_prim =
	    stage->GetPrimAtPath(pxr::SdfPath{workspace_path});
	std::optional<WorkspaceConfig> workspace_config =
	    WorkspaceConfig::from_prim(workspace_prim);
	if (!workspace_config) {
		throw std::runtime_error(std::format(
		    "arrange_parts_in_workspace: {} is not a valid workspace prim",
		    workspace_path));
	}

	std::vector<MultiComponentSelection<>> structure_selections;
	structure_selections.reserve(structures.size());
	for (const std::vector<PathStr> &structure : structures) {
		structure_selections.emplace_back(usd_part_ids(structure));
	}

	const std::optional<EnvId> env_id =
	    env_id_from_path(workspace_prim.GetPath());
	if (!env_id) {
		throw std::runtime_error(std::format(
		    "arrange_parts_in_workspace: {} is not inside an environment",
		    workspace_path));
	}
	TopologyView view{usd_graph()};
	auto obstacle_parts = view.parts_in_env(*env_id);
	ArrangeResult result = workspace_config->arrange_parts(
	    view, structure_selections, obstacle_parts);
	return {
	    usd_part_paths(result.placed_parts),
	    usd_part_paths(result.unplaced_parts),
	};
}

export using AssemblyThresholds = bricksim::AssemblyThresholds;

export std::string repr_assembly_thresholds(const AssemblyThresholds &t) {
	return std::format(
	    "AssemblyThresholds(enabled={}, distance_tolerance={}, "
	    "max_penetration={}, z_angle_tolerance={}, required_force={}, "
	    "yaw_tolerance={}, position_tolerance={})",
	    t.Enabled, t.DistanceTolerance, t.MaxPenetration, t.ZAngleTolerance,
	    t.RequiredForce, t.YawTolerance, t.PositionTolerance);
}

export void set_assembly_thresholds(const AssemblyThresholds &thr) {
	LegoRuntime::instance().set_assembly_thresholds(thr);
}

export AssemblyThresholds get_assembly_thresholds() {
	return LegoRuntime::instance().get_assembly_thresholds();
}

export using BreakageThresholds = bricksim::BreakageThresholds;

export std::string repr_breakage_thresholds(const BreakageThresholds &t) {
	return std::format(
	    "BreakageThresholds(enabled={}, contact_regularization={}, "
	    "clutch_axial_compliance={}, clutch_radial_compliance={}, "
	    "clutch_tangential_compliance={}, friction_coefficient={}, "
	    "preloaded_force={}, slack_fraction_warn={}, "
	    "slack_fraction_b_floor={}, debug_dump={}, breakage_cooldown_time={})",
	    t.Enabled, t.ContactRegularization, t.ClutchAxialCompliance,
	    t.ClutchRadialCompliance, t.ClutchTangentialCompliance,
	    t.FrictionCoefficient, t.PreloadedForce, t.SlackFractionWarn,
	    t.SlackFractionBFloor, t.DebugDump, t.BreakageCooldownTime);
}

export void set_breakage_thresholds(const BreakageThresholds &thr) {
	LegoRuntime::instance().set_breakage_thresholds(thr);
}

export BreakageThresholds get_breakage_thresholds() {
	return LegoRuntime::instance().get_breakage_thresholds();
}

std::optional<PathStr> lookup_path_by_physx_pid(PartId physx_pid) {
	auto *bridge = lego_world().bridge();
	if (!bridge) {
		return std::nullopt;
	}
	const auto &mapping = bridge->part_mapping();
	const UsdPartId *usd_pid_ptr =
	    mapping.template find_key<UsdPartId>(PhysicsPartId{physx_pid});
	if (!usd_pid_ptr) {
		return std::nullopt;
	}
	return usd_part_path(usd_pid_ptr->value());
}

export double get_connection_utilization(const PathStr &connection_path) {
	World &world = lego_world();
	auto *bridge = world.bridge();
	if (!bridge) {
		return -1.0;
	}
	auto *physics_graph = world.physics_graph();
	if (!physics_graph) {
		// If bridge exists, physics graph should also exist
		throw std::runtime_error("Physics graph is not available");
	}
	TopologyView usd_view{world.usd_graph()};
	const ConnSegId *usd_csid_ptr =
	    usd_view.connection_segments().template find_key<ConnSegId>(
	        pxr::SdfPath{connection_path});
	if (!usd_csid_ptr) {
		// No such connection
		return -1.0;
	}
	const PhysicsConnSegId *physics_csid_ptr =
	    bridge->connection_mapping().find_key<PhysicsConnSegId>(
	        UsdConnSegId{*usd_csid_ptr});
	if (!physics_csid_ptr) {
		// This happens on graph divergence
		return -1.0;
	}
	TopologyView physics_view{*physics_graph};
	auto *csw = physics_view.connection_segments().find_value(
	    physics_csid_ptr->value());
	if (!csw) {
		return -1.0;
	}
	return csw->utilization();
}

export struct ConnectionInfo {
	ConnSegId physics_csid;
	PartId physics_stud_pid;
	PartId physics_hole_pid;
	InterfaceId stud_ifid;
	InterfaceId hole_ifid;
	std::array<int, 2> offset;
	int yaw;
	EnvId env_id;
	PartId usd_stud_pid;
	PartId usd_hole_pid;
	PathStr stud_path;
	PathStr hole_path;
	std::optional<ConnSegId> usd_csid;
	std::optional<PathStr> conn_path;

	ConnectionInfo() = default;
	ConnectionInfo(const bricksim::ConnectionInfo &info)
	    : physics_csid(info.physics_csid),
	      physics_stud_pid(info.physics_stud_pid),
	      physics_hole_pid(info.physics_hole_pid), stud_ifid(info.stud_ifid),
	      hole_ifid(info.hole_ifid),
	      offset({info.conn_seg.offset.x(), info.conn_seg.offset.y()}),
	      yaw(static_cast<int>(info.conn_seg.yaw)), env_id(info.env_id),
	      usd_stud_pid(info.usd_stud_pid), usd_hole_pid(info.usd_hole_pid),
	      stud_path(info.stud_path.GetAsString()),
	      hole_path(info.hole_path.GetAsString()), usd_csid(info.usd_csid),
	      conn_path(info.conn_path.transform(
	          [](const pxr::SdfPath &p) { return p.GetAsString(); })) {}

	std::string repr() const {
		return std::format(
		    "ConnectionInfo(physics_csid={}, physics_stud_pid={}, "
		    "physics_hole_pid={}, stud_ifid={}, hole_ifid={}, offset=[{}, {}], "
		    "yaw={}, env_id={}, usd_stud_pid={}, usd_hole_pid={}, "
		    "stud_path='{}', hole_path='{}', usd_csid={}, conn_path={})",
		    physics_csid, physics_stud_pid, physics_hole_pid, stud_ifid,
		    hole_ifid, offset[0], offset[1], yaw, env_id, usd_stud_pid,
		    usd_hole_pid, stud_path, hole_path,
		    usd_csid ? std::to_string(*usd_csid) : "None",
		    conn_path ? std::format("'{}'", *conn_path) : "None");
	}
};

export std::optional<ConnectionInfo>
lookup_physics_connection(const PathStr &stud_path, InterfaceId stud_if,
                          const PathStr &hole_path, InterfaceId hole_if) {
	auto *bridge = lego_world().bridge();
	if (!bridge) {
		throw std::runtime_error("Physics graph is not available");
	}
	auto conn_info = bridge->lookup_connection_info(
	    pxr::SdfPath{stud_path}, stud_if, pxr::SdfPath{hole_path}, hole_if);
	if (!conn_info) {
		return std::nullopt;
	}
	return ConnectionInfo(*conn_info);
}

export std::vector<ConnectionInfo> get_assembled_connections(bool clear) {
	auto *bridge = lego_world().bridge();
	if (!bridge) {
		return {};
	}
	auto conns = bridge->get_assembled_connections();
	std::vector<ConnectionInfo> result;
	result.append_range(conns);
	if (clear) {
		bridge->clear_assembled_connections();
	}
	return result;
}

export std::vector<ConnectionInfo> get_disassembled_connections(bool clear) {
	auto *bridge = lego_world().bridge();
	if (!bridge) {
		return {};
	}
	auto conns = bridge->get_disassembled_connections();
	std::vector<ConnectionInfo> result;
	result.append_range(conns);
	if (clear) {
		bridge->clear_disassembled_connections();
	}
	return result;
}

export struct AssemblyDebugInfo {
	bool accepted;
	double relative_distance;
	double tilt;
	double projected_force;
	double yaw_error;
	double position_error;
	std::array<double, 2> grid_pos;
	std::array<int, 2> grid_pos_snapped;
	PathStr stud_path;
	InterfaceId stud_interface;
	PathStr hole_path;
	InterfaceId hole_interface;

	std::string repr() const {
		return std::format(
		    "AssemblyDebugInfo(accepted={}, relative_distance={}, tilt={}, "
		    "projected_force={}, yaw_error={}, position_error={}, "
		    "grid_pos=[{}, {}], grid_pos_snapped=[{}, {}], stud_path='{}', "
		    "stud_interface={}, hole_path='{}', hole_interface={})",
		    accepted, relative_distance, tilt, projected_force, yaw_error,
		    position_error, grid_pos[0], grid_pos[1], grid_pos_snapped[0],
		    grid_pos_snapped[1], stud_path, stud_interface, hole_path,
		    hole_interface);
	}

	static std::optional<AssemblyDebugInfo>
	from(const AssemblyDetectionDebugInfo &info) {
		const auto &[stud_ref, hole_ref] = info.csref;
		const auto &[stud_pid, stud_if] = stud_ref;
		const auto &[hole_pid, hole_if] = hole_ref;
		auto stud_path_opt = lookup_path_by_physx_pid(stud_pid);
		auto hole_path_opt = lookup_path_by_physx_pid(hole_pid);
		if (!stud_path_opt || !hole_path_opt) {
			return std::nullopt;
		}
		return AssemblyDebugInfo{
		    .accepted = info.check.accepted,
		    .relative_distance = info.check.relative_distance,
		    .tilt = info.check.tilt,
		    .projected_force = info.check.projected_force,
		    .yaw_error = info.check.yaw_error,
		    .position_error = info.check.position_error,
		    .grid_pos =
		        {
		            info.check.grid_pos(0),
		            info.check.grid_pos(1),
		        },
		    .grid_pos_snapped =
		        {
		            info.check.grid_pos_snapped(0),
		            info.check.grid_pos_snapped(1),
		        },
		    .stud_path = *stud_path_opt,
		    .stud_interface = stud_if,
		    .hole_path = *hole_path_opt,
		    .hole_interface = hole_if,
		};
	}
};

export std::vector<AssemblyDebugInfo> get_assembly_debug_infos() {
	std::vector<AssemblyDebugInfo> result;
	auto *physics_graph = lego_world().physics_graph();
	if (!physics_graph) {
		return result;
	}
	for (auto &&info : physics_graph->get_assembly_debug_infos()) {
		auto py_info_opt = AssemblyDebugInfo::from(info);
		if (py_info_opt) {
			result.emplace_back(*py_info_opt);
		}
	}
	return result;
}

export std::tuple<std::unordered_map<PathStr, PartId>,
                  std::unordered_map<PathStr, ConnSegId>>
get_usd_id_mappings() {
	std::unordered_map<PathStr, PartId> part_mapping;
	std::unordered_map<PathStr, ConnSegId> conn_mapping;
	TopologyView view{usd_graph()};
	view.parts().for_each([&](const auto &keys) {
		part_mapping.emplace(std::get<pxr::SdfPath>(keys).GetAsString(),
		                     std::get<PartId>(keys));
	});
	for (const auto &entry : view.connection_segments().view()) {
		conn_mapping.emplace(entry.key<pxr::SdfPath>().GetAsString(),
		                     entry.key<ConnSegId>());
	}
	return {std::move(part_mapping), std::move(conn_mapping)};
}

export std::tuple<std::unordered_map<PathStr, PartId>,
                  std::unordered_map<PathStr, ConnSegId>>
get_physx_id_mappings() {
	auto *bridge = lego_world().bridge();
	if (!bridge) {
		throw std::runtime_error("Physics graph is not available");
	}
	std::unordered_map<PathStr, PartId> part_mapping;
	std::unordered_map<PathStr, ConnSegId> conn_mapping;
	TopologyView view{usd_graph()};
	for (const auto &[physx_id, usd_id] : bridge->part_mapping().view()) {
		part_mapping.emplace(
		    view.parts().key_of<pxr::SdfPath>(usd_id.value()).GetAsString(),
		    physx_id.value());
	}
	for (const auto &[physx_id, usd_id] : bridge->connection_mapping().view()) {
		conn_mapping.emplace(view.connection_segments()
		                         .key_of<pxr::SdfPath>(usd_id.value())
		                         .GetAsString(),
		                     physx_id.value());
	}
	return {std::move(part_mapping), std::move(conn_mapping)};
}

export void set_sync_to_usd(bool sync) {
	LegoRuntime::instance().set_sync_to_usd(sync);
}

export bool get_sync_to_usd() {
	return LegoRuntime::instance().get_sync_to_usd();
}

// Reauthors brick prototypes in the current edit-target layer after releasing
// any active physical projection, then rebuilds that projection from USD. This
// resets transient physics state and must run outside caller-owned Sdf change
// blocks.
export void update_part_prototypes() {
	lego_world().update_part_prototypes();
}

export using BreakageSolveRecord = bricksim::BreakageSolveRecord;

export std::string repr_breakage_solve_record(const BreakageSolveRecord &r) {
	return std::format(
	    "BreakageSolveRecord(num_parts={}, num_clutches={}, converged={}, "
	    "passes={}, radial_converged={}, radial_change={:.3e}, "
	    "newton_iterations={}, line_search_evaluations={}, residual={:.3e}, "
	    "relaxation_iterations={}, relaxation_converged={}, "
	    "relaxation_residual={:.3e}, "
	    "load_norm={:.3e}, slack_fraction={:.3e}, max_overload={:.3e}, "
	    "max_utilization={:.4f}, cooling_down={}, num_breaks={}, "
	    "elapsed={:.3f} ms)",
	    r.num_parts, r.num_clutches, r.info.converged, r.info.passes,
	    r.info.radial_converged, r.info.radial_change, r.info.newton_iterations,
	    r.info.line_search_evaluations, r.info.residual,
	    r.info.relaxation_iterations, r.info.relaxation_converged,
	    r.info.relaxation_residual, r.load_norm, r.slack_fraction,
	    r.max_overload, r.max_utilization, r.cooling_down, r.num_breaks,
	    std::chrono::duration<double, std::milli>{r.elapsed}.count());
}

export using PhysicsStepProfiling = bricksim::PhysicsStepProfiling;

export std::optional<PhysicsStepProfiling> get_last_step_profiling() {
	auto *physics_graph = lego_world().physics_graph();
	if (!physics_graph) {
		return std::nullopt;
	}
	return physics_graph->last_step_profiling();
}

export std::string repr_physics_step_profiling(const PhysicsStepProfiling &p) {
	return std::format(
	    "PhysicsStepProfiling(step={}, elapsed={:.3f} ms)", p.step,
	    std::chrono::duration<double, std::milli>{p.elapsed}.count());
}

} // namespace bricksim::api
