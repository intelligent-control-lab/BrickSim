import bricksim.physx.physx_maprange_patch_v107;
import bricksim.api;

#include <unistd.h>

#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "pybind11_json.hpp" // IWYU pragma: keep

using namespace bricksim::api;

// Convert the deprecated flat path arguments to canonical nested structures.
// Missing or empty IDs make each path an independent structure; equal nonempty
// IDs group paths in first-occurrence order. A nonempty ID list must be parallel
// to parts_to_arrange. This adapter is specific to the two legacy pybind calls.
std::vector<std::vector<std::string>> structures_from_legacy_parts(
    const std::vector<std::string> &parts_to_arrange,
    const std::optional<std::vector<std::int32_t>> &structure_ids) {
	std::vector<std::vector<std::string>> structures;
	if (!structure_ids || structure_ids->empty()) {
		structures.reserve(parts_to_arrange.size());
		for (const std::string &part : parts_to_arrange) {
			structures.push_back({part});
		}
		return structures;
	}
	if (structure_ids->size() != parts_to_arrange.size()) {
		throw std::invalid_argument(
		    "arrange_parts_on_table: structure_ids size must "
		    "match parts_to_arrange size.");
	}
	std::unordered_map<std::int32_t, std::size_t> structure_indices;
	for (std::size_t index = 0; index < parts_to_arrange.size(); ++index) {
		auto [it, inserted] = structure_indices.try_emplace(
		    (*structure_ids)[index], structures.size());
		if (inserted) {
			structures.emplace_back();
		}
		structures[it->second].emplace_back(parts_to_arrange[index]);
	}
	return structures;
}

// Remember to update core.pyi when changing the API below.
PYBIND11_MODULE(core, m) {
	m.doc() = "bricksim: core native module";

	m.def(
	    "allocate_brick_part", &allocate_brick_part,
	    pybind11::arg("dimensions"), pybind11::arg("color"),
	    pybind11::arg("env_id"), pybind11::arg("rot") = std::nullopt,
	    pybind11::arg("pos") = std::nullopt,
	    "Allocate a new brick part in the specified environment with given "
	    "dimensions, color and pose (in meters, wxyz quaternion). Returns the "
	    "allocated brick path.");

	m.def("allocate_unmanaged_brick_part", &allocate_unmanaged_brick_part,
	      pybind11::arg("dimensions"), pybind11::arg("color"),
	      pybind11::arg("path"),
	      "Allocate a new unmanaged brick part at the specified path with "
	      "given dimensions and color.");

	m.def("deallocate_part", &deallocate_part, pybind11::arg("part_path"),
	      "Deallocate the specified realized managed part. Returns false if "
	      "the path is not a realized managed part.");

	m.def("compute_graph_transform", &compute_graph_transform,
	      pybind11::arg("a_path"), pybind11::arg("b_path"),
	      "Compute the gain-graph relative transform between two parts given "
	      "their prim paths. Returns (rot, pos) in meters, where rot is a wxyz "
	      "quaternion for {}^{a}T_b (a<-b). Throws if the parts are "
	      "disconnected or unknown.");

	m.def("compute_connection_transform", &compute_connection_transform,
	      pybind11::arg("stud_path"), pybind11::arg("stud_if"),
	      pybind11::arg("hole_path"), pybind11::arg("hole_if"),
	      pybind11::arg("offset"), pybind11::arg("yaw"),
	      "Compute the relative transform induced by a single connection "
	      "segment between the specified stud and hole interfaces with the "
	      "given grid offset and yaw index (0..3). Returns (rot, pos) for "
	      "{}^{stud}T_hole in meters, without modifying USD or the topology. "
	      "Throws if parts or interfaces are unknown.");

	m.def("compute_connection_local_transform",
	      &compute_connection_local_transform, pybind11::arg("stud_path"),
	      pybind11::arg("stud_if"), pybind11::arg("hole_path"),
	      pybind11::arg("hole_if"), pybind11::arg("offset"),
	      pybind11::arg("yaw"),
	      "Compute connection-local frames for the specified connection "
	      "segment. Returns [T_stud_local, T_hole_local].");

	m.def("create_connection", &create_connection, pybind11::arg("stud_path"),
	      pybind11::arg("stud_if"), pybind11::arg("hole_path"),
	      pybind11::arg("hole_if"), pybind11::arg("offset"),
	      pybind11::arg("yaw"),
	      "Create a managed connection between the specified stud and hole "
	      "interfaces with given grid offset and yaw index (0..3). Returns the "
	      "created connection path.");

	m.def("deallocate_connection", &deallocate_connection,
	      pybind11::arg("connection_path"),
	      "Deallocate the specified realized managed connection. Returns true "
	      "if successful.");

	m.def("deallocate_all_managed", &deallocate_all_managed,
	      pybind11::arg("env_id"),
	      "Clear managed part and connection specs authored in the current USD "
	      "edit-target layer for the specified environment. Returns false if "
	      "that layer has no managed root; weaker-layer managed objects may "
	      "become visible.");

	m.def("export_lego", &export_lego, pybind11::arg("env_id"),
	      "Export the lego topology of the specified environment as a JSON "
	      "object (schema 'bricksim/lego_topology@2').");

	m.def("import_lego", &import_lego, pybind11::arg("json"),
	      pybind11::arg("env_id"), pybind11::arg("ref_rot") = std::nullopt,
	      pybind11::arg("ref_pos") = std::nullopt,
	      "Import the lego topology from the given JSON object into the "
	      "specified environment, applying the given reference-to-environment "
	      "transform (pose in meters, wxyz quaternion). Returns "
	      "(part_paths, connection_paths) as dicts mapping JSON ids to USD "
	      "prim paths for the imported objects.");

	m.def("compute_structure_transforms", &compute_structure_transforms,
	      pybind11::arg("json"), pybind11::arg("root"),
	      "Compute transforms {}^{root}T_part for all parts in the structure "
	      "described by the given topology JSON. root is a JSON part id. "
	      "For the root connected component, transforms are derived purely "
	      "from graph connectivity. For other disconnected components, pose "
	      "hints are used to align them to the reference frame. Returns a "
	      "dict mapping JSON part ids to (rot, pos) tuples in meters with wxyz "
	      "quaternions.");

	m.def("compute_connected_component", &compute_connected_component,
	      pybind11::arg("part_path"),
	      "Return (part_paths, connection_paths) for the connected component "
	      "of the specified part path. Returns two empty lists if the part is "
	      "unknown.");

	m.def("are_parts_connected", &are_parts_connected,
	      pybind11::arg("part_a_path"), pybind11::arg("part_b_path"),
	      "Return true if the specified parts are connected in the current "
	      "USD topology. Throws if either part is unknown.");

	m.def("get_connection_utilization", &get_connection_utilization,
	      pybind11::arg("connection_path"),
	      "Get the most recent clutch utilization for the specified managed "
	      "connection (by USD prim path).");

	m.def("compute_obstacle_regions", &compute_obstacle_regions,
	      pybind11::arg("obstacle_paths"), pybind11::arg("table_xy"),
	      pybind11::arg("table_z"), pybind11::arg("clearance_height"),
	      "Compute 2D obstacle bounding boxes on the table for the given "
	      "obstacle prim paths. obstacle_paths must all belong to the same "
	      "environment. table_xy is the table bounding box (x_min, y_min, "
	      "x_max, y_max) in meters and table_z is the table height in "
	      "meters. clearance_height specifies the vertical band around the "
	      "table in meters within which obstacles are considered. Returns a "
	      "list of rectangles (x_min, y_min, x_max, y_max) in meters in the "
	      "environment frame.");

	m.def(
	    "arrange_parts_on_table", &arrange_parts_on_table,
	    pybind11::arg("structures"),
	    pybind11::arg("obstacle_parts") = std::nullopt,
	    pybind11::arg("obstacle_regions") = std::nullopt,
	    pybind11::arg("table_xy"), pybind11::arg("table_z"),
	    pybind11::arg("clearance_xy") = std::nullopt,
	    pybind11::arg("grid_resolution") = std::nullopt,
	    pybind11::arg("allow_rotation") = std::nullopt,
	    "Arrange rigid structures on a rectangular table region in the "
	    "environment frame. structures is a list of nonempty path lists; "
	    "each inner list selects one or more disjoint connected components "
	    "that move as one rigid structure. Component closure is automatic. "
	    "obstacle_parts is an exact list of realized topology part paths; "
	    "if omitted, no topology parts are obstacles. obstacle_regions "
	    "contains rectangles given as (x_min, y_min, x_max, y_max) in meters. "
	    "table_xy is the table bounding box (x_min, y_min, x_max, y_max) in "
	    "meters and table_z is the table height in meters. Clearance, "
	    "grid_resolution and allow_rotation are optional tuning parameters. "
	    "Returns (placed_paths, unplaced_paths), partitioning every selected "
	    "component's parts between those result lists.");

	m.def(
	    "arrange_parts_on_table",
	    [](const std::vector<std::string> &parts_to_arrange,
	       const std::optional<std::vector<std::string>> &parts_to_avoid,
	       const std::optional<std::vector<std::array<double, 4>>> &obstacles,
	       const std::array<double, 4> &table_xy, double table_z,
	       std::optional<double> clearance_xy,
	       std::optional<double> grid_resolution,
	       std::optional<bool> allow_rotation,
	       [[maybe_unused]] std::optional<bool> avoid_all_other_parts,
	       const std::optional<std::vector<std::int32_t>> &structure_ids)
	        -> std::tuple<std::vector<std::string>, std::vector<std::string>> {
		    if (PyErr_WarnEx(
		            PyExc_DeprecationWarning,
		            "The flat arrange_parts_on_table interface is deprecated; "
		            "pass a nested structures list instead.",
		            1) < 0) {
			    throw pybind11::error_already_set();
		    }

		    std::vector<std::vector<std::string>> structures =
		        structures_from_legacy_parts(parts_to_arrange, structure_ids);
		    return arrange_parts_on_table(structures, parts_to_avoid, obstacles,
		                                  table_xy, table_z, clearance_xy,
		                                  grid_resolution, allow_rotation);
	    },
	    pybind11::arg("parts_to_arrange"),
	    pybind11::arg("parts_to_avoid") = std::nullopt,
	    pybind11::arg("obstacles") = std::nullopt, pybind11::arg("table_xy"),
	    pybind11::arg("table_z"), pybind11::arg("clearance_xy") = std::nullopt,
	    pybind11::arg("grid_resolution") = std::nullopt,
	    pybind11::arg("allow_rotation") = std::nullopt,
	    pybind11::arg("avoid_all_other_parts") = std::nullopt,
	    pybind11::arg("structure_ids") = std::nullopt,
	    "Deprecated flat-input overload. Each path becomes a single-root "
	    "structure unless equal nonempty structure_ids group paths together. "
	    "parts_to_avoid is forwarded as the exact obstacle list. The removed "
	    "avoid_all_other_parts argument is accepted but ignored. Returns "
	    "the canonical (placed_paths, unplaced_paths) result containing "
	    "complete selected components.");

	m.def(
	    "arrange_parts_in_workspace", &arrange_parts_in_workspace,
	    pybind11::arg("workspace_path"), pybind11::arg("structures"),
	    "Arrange rigid structures inside a workspace prim. structures is a "
	    "list of nonempty path lists; each inner list selects one or more "
	    "disjoint connected components that move together. Other realized "
	    "topology parts in the workspace environment and the workspace's "
	    "resolved USD obstacles are avoided. Returns (placed_paths, "
	    "unplaced_paths), where parts of each selected component appear in the "
	    "list matching that component's placement result.");

	m.def(
	    "arrange_parts_in_workspace",
	    [](const std::string &workspace_path,
	       const std::vector<std::string> &parts_to_arrange,
	       const std::optional<std::vector<std::int32_t>> &structure_ids)
	        -> std::tuple<std::vector<std::string>, std::vector<std::string>> {
		    if (PyErr_WarnEx(PyExc_DeprecationWarning,
		                     "The flat arrange_parts_in_workspace interface "
		                     "is deprecated; pass nested structures instead.",
		                     1) < 0) {
			    throw pybind11::error_already_set();
		    }

		    std::vector<std::vector<std::string>> structures =
		        structures_from_legacy_parts(parts_to_arrange, structure_ids);
		    return arrange_parts_in_workspace(workspace_path, structures);
	    },
	    pybind11::arg("workspace_path"), pybind11::arg("parts_to_arrange"),
	    pybind11::arg("structure_ids") = std::nullopt,
	    "Deprecated flat-input overload. Each path becomes a single-root "
	    "structure unless equal nonempty structure_ids group paths together. "
	    "The existing workspace function performs arrangement and returns "
	    "its canonical (placed_paths, unplaced_paths) result containing "
	    "complete selected components.");

	pybind11::class_<AssemblyThresholds>(m, "AssemblyThresholds",
	                                     "Assembly detection thresholds.")
	    .def(pybind11::init<>())
	    .def_readwrite("enabled", &AssemblyThresholds::Enabled)
	    .def_readwrite("distance_tolerance",
	                   &AssemblyThresholds::DistanceTolerance)
	    .def_readwrite("max_penetration", &AssemblyThresholds::MaxPenetration)
	    .def_readwrite("z_angle_tolerance",
	                   &AssemblyThresholds::ZAngleTolerance)
	    .def_readwrite("required_force", &AssemblyThresholds::RequiredForce)
	    .def_readwrite("yaw_tolerance", &AssemblyThresholds::YawTolerance)
	    .def_readwrite("position_tolerance",
	                   &AssemblyThresholds::PositionTolerance)
	    .def("__repr__", &repr_assembly_thresholds);

	m.def("set_assembly_thresholds", &set_assembly_thresholds,
	      pybind11::arg("thresholds"),
	      "Set the assembly detection thresholds.");

	m.def("get_assembly_thresholds", &get_assembly_thresholds,
	      "Get the current assembly detection thresholds.");

	pybind11::class_<BreakageThresholds>(m, "BreakageThresholds",
	                                     "Breakage detection thresholds.")
	    .def(pybind11::init<>())
	    .def_readwrite("enabled", &BreakageThresholds::Enabled)
	    .def_readwrite("contact_regularization",
	                   &BreakageThresholds::ContactRegularization)
	    .def_readwrite("clutch_axial_compliance",
	                   &BreakageThresholds::ClutchAxialCompliance)
	    .def_readwrite("clutch_radial_compliance",
	                   &BreakageThresholds::ClutchRadialCompliance)
	    .def_readwrite("clutch_tangential_compliance",
	                   &BreakageThresholds::ClutchTangentialCompliance)
	    .def_readwrite("friction_coefficient",
	                   &BreakageThresholds::FrictionCoefficient)
	    .def_readwrite("preloaded_force", &BreakageThresholds::PreloadedForce)
	    .def_readwrite("slack_fraction_warn",
	                   &BreakageThresholds::SlackFractionWarn)
	    .def_readwrite("slack_fraction_b_floor",
	                   &BreakageThresholds::SlackFractionBFloor)
	    .def_readwrite("debug_dump", &BreakageThresholds::DebugDump)
	    .def_readwrite("breakage_cooldown_time",
	                   &BreakageThresholds::BreakageCooldownTime)
	    .def("__repr__", &repr_breakage_thresholds);

	m.def("set_breakage_thresholds", &set_breakage_thresholds,
	      pybind11::arg("thresholds"),
	      "Set the breakage detection thresholds.");

	m.def("get_breakage_thresholds", &get_breakage_thresholds,
	      "Get the current breakage detection thresholds.");

	pybind11::class_<ConnectionInfo>(
	    m, "ConnectionInfo",
	    "Information about an assembled or disassembled connection.")
	    .def_readonly("physics_csid", &ConnectionInfo::physics_csid)
	    .def_readonly("physics_stud_pid", &ConnectionInfo::physics_stud_pid)
	    .def_readonly("physics_hole_pid", &ConnectionInfo::physics_hole_pid)
	    .def_readonly("stud_ifid", &ConnectionInfo::stud_ifid)
	    .def_readonly("hole_ifid", &ConnectionInfo::hole_ifid)
	    .def_readonly("offset", &ConnectionInfo::offset)
	    .def_readonly("yaw", &ConnectionInfo::yaw)
	    .def_readonly("env_id", &ConnectionInfo::env_id)
	    .def_readonly("usd_stud_pid", &ConnectionInfo::usd_stud_pid)
	    .def_readonly("usd_hole_pid", &ConnectionInfo::usd_hole_pid)
	    .def_readonly("stud_path", &ConnectionInfo::stud_path)
	    .def_readonly("hole_path", &ConnectionInfo::hole_path)
	    .def_readonly("usd_csid", &ConnectionInfo::usd_csid)
	    .def_readonly("conn_path", &ConnectionInfo::conn_path)
	    .def("__repr__", &ConnectionInfo::repr);

	m.def("lookup_physics_connection", &lookup_physics_connection,
	      pybind11::arg("stud_path"), pybind11::arg("stud_if"),
	      pybind11::arg("hole_path"), pybind11::arg("hole_if"),
	      "Look up the current physics connection segment between the "
	      "specified stud and hole interfaces. Returns None when the query "
	      "does not resolve to a current physics connection, including "
	      "unresolved paths, missing physics bindings, invalid interface ids "
	      "or types, or a disconnected interface pair.");

	m.def("get_assembled_connections", &get_assembled_connections,
	      pybind11::arg("clear") = false,
	      "Get the list of assembled connections. If clear is true, the buffer "
	      "will be cleared.");
	m.def("get_disassembled_connections", &get_disassembled_connections,
	      pybind11::arg("clear") = false,
	      "Get the list of disassembled connections. If clear is true, the "
	      "buffer will be cleared.");

	pybind11::class_<AssemblyDebugInfo>(m, "AssemblyDebugInfo",
	                                    "Debug information for assembly "
	                                    "detection of a connection segment.")
	    .def_readonly("accepted", &AssemblyDebugInfo::accepted)
	    .def_readonly("relative_distance",
	                  &AssemblyDebugInfo::relative_distance)
	    .def_readonly("tilt", &AssemblyDebugInfo::tilt)
	    .def_readonly("projected_force", &AssemblyDebugInfo::projected_force)
	    .def_readonly("yaw_error", &AssemblyDebugInfo::yaw_error)
	    .def_readonly("position_error", &AssemblyDebugInfo::position_error)
	    .def_readonly("grid_pos", &AssemblyDebugInfo::grid_pos)
	    .def_readonly("grid_pos_snapped", &AssemblyDebugInfo::grid_pos_snapped)
	    .def_readonly("stud_path", &AssemblyDebugInfo::stud_path)
	    .def_readonly("stud_interface", &AssemblyDebugInfo::stud_interface)
	    .def_readonly("hole_path", &AssemblyDebugInfo::hole_path)
	    .def_readonly("hole_interface", &AssemblyDebugInfo::hole_interface)
	    .def("__repr__", &AssemblyDebugInfo::repr);

	m.def("get_assembly_debug_infos", &get_assembly_debug_infos,
	      "Get the assembly detection debug information for all detected "
	      "connection segments since the last simulation step.");

	m.def("get_usd_id_mappings", &get_usd_id_mappings,
	      "Get the Part and ConnectionSegment ID mappings from USD Path to USD "
	      "Graph IDs.");

	m.def("get_physx_id_mappings", &get_physx_id_mappings,
	      "Get the Part and ConnectionSegment ID mappings from USD Path to "
	      "Physics Graph IDs. If no physics graph is available, an exception "
	      "is thrown.");

	m.def("set_sync_to_usd", &set_sync_to_usd, pybind11::arg("sync"),
	      "Set whether to sync connection changes to USD.");
	m.def("get_sync_to_usd", &get_sync_to_usd,
	      "Get whether syncing connection changes to USD is enabled.");

	m.def("update_part_prototypes", &update_part_prototypes,
	      "Update part prototypes in the current edit-target layer, rebuilding "
	      "an active PhysX projection from USD and resetting its transient "
	      "state. This function must not be called inside an SdfChangeBlock.");

	pybind11::class_<PhysicsStepProfiling>(
	    m, "PhysicsStepProfiling",
	    "Profiling information for a physics simulation step.")
	    .def_readonly("sim_time", &PhysicsStepProfiling::sim_time)
	    .def_readonly("step_time", &PhysicsStepProfiling::step_time)
	    .def("__repr__", &repr_physics_step_profiling);

	m.def(
	    "get_last_step_profiling", &get_last_step_profiling,
	    "Get the profiling information for the last physics simulation step.");
}
