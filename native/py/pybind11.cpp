import bricksim.compat.physx_maprange_patch_v107;
import bricksim.compat.physx_tgs_writeback_patch_v107;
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

	m.def("allocate_brick_part", &allocate_brick_part,
	      pybind11::arg("dimensions"), pybind11::arg("color"),
	      pybind11::arg("env_id"), pybind11::arg("rot") = std::nullopt,
	      pybind11::arg("pos") = std::nullopt,
	      R"doc(Allocate a managed brick part.

Args:
    dimensions: Brick dimensions ``(L, W, H)``. ``L`` and ``W`` are in
        8 mm stud units; ``H`` is in 3.2 mm plate units.
    color: RGB color with integer channels in ``[0, 255]``.
    env_id: Environment in which to allocate the part. ``-1`` selects the
        root environment.
    rot: Optional environment-local orientation as a WXYZ quaternion. Defaults
        to the identity orientation.
    pos: Optional environment-local position in meters. Defaults to the origin.

Returns:
    USD prim path of the allocated part.

Raises:
    IndexError: If the environment is unknown.
    RuntimeError: If the part cannot be allocated.)doc");

	m.def("allocate_unmanaged_brick_part", &allocate_unmanaged_brick_part,
	      pybind11::arg("dimensions"), pybind11::arg("color"),
	      pybind11::arg("path"),
	      R"doc(Allocate an unmanaged brick part at a specified USD prim path.

Args:
    dimensions: Brick dimensions ``(L, W, H)``. ``L`` and ``W`` are in
        8 mm stud units; ``H`` is in 3.2 mm plate units.
    color: RGB color with integer channels in ``[0, 255]``.
    path: USD prim path at which to author the part.

Raises:
    ValueError: If ``path`` is outside an environment or is a reserved
        structural path.
    RuntimeError: If the part cannot be authored in the current USD edit
        target.)doc");

	m.def("deallocate_part", &deallocate_part, pybind11::arg("part_path"),
	      R"doc(Deallocate a realized managed part.

Args:
    part_path: USD prim path of the part to deallocate.

Returns:
    ``True`` if the part was deallocated; ``False`` if ``part_path`` does not
    identify a realized managed part.)doc");

	m.def("compute_graph_transform", &compute_graph_transform,
	      pybind11::arg("a_path"), pybind11::arg("b_path"),
	      R"doc(Compute the gain-graph transform between two connected parts.

Args:
    a_path: USD prim path of part ``a``.
    b_path: USD prim path of part ``b``.

Returns:
    Transform ``{}^{a}T_b`` (``a <- b``) as ``(rot, pos)``, where ``rot`` is a
    WXYZ quaternion and ``pos`` is in meters.

Raises:
    IndexError: If either part path is unknown.
    RuntimeError: If the parts are disconnected.)doc");

	m.def(
	    "compute_connection_transform", &compute_connection_transform,
	    pybind11::arg("stud_path"), pybind11::arg("stud_if"),
	    pybind11::arg("hole_path"), pybind11::arg("hole_if"),
	    pybind11::arg("offset"), pybind11::arg("yaw"),
	    R"doc(Compute the relative transform induced by one connection segment.

This operation does not modify USD or the topology.

Args:
    stud_path: USD prim path of the stud-side part.
    stud_if: Stud interface ID.
    hole_path: USD prim path of the hole-side part.
    hole_if: Hole interface ID.
    offset: Hole-interface origin relative to the stud-interface origin in
        stud grid units.
    yaw: Hole-to-stud C4 yaw index. Values are normalized modulo four, with
        indices ``0..3`` representing counterclockwise multiples of 90 degrees.

Returns:
    Transform ``{}^{stud}T_hole`` as ``(rot, pos)``, where ``rot`` is a WXYZ
    quaternion and ``pos`` is in meters.

Raises:
    IndexError: If a part or interface is unknown.)doc");

	m.def("compute_connection_local_transform",
	      &compute_connection_local_transform, pybind11::arg("stud_path"),
	      pybind11::arg("stud_if"), pybind11::arg("hole_path"),
	      pybind11::arg("hole_if"), pybind11::arg("offset"),
	      pybind11::arg("yaw"),
	      R"doc(Compute connection-local frames for one connection segment.

The local-frame origin is the midpoint of the stud/hole overlap, and its axes
are aligned with the stud interface.

Args:
    stud_path: USD prim path of the stud-side part.
    stud_if: Stud interface ID.
    hole_path: USD prim path of the hole-side part.
    hole_if: Hole interface ID.
    offset: Hole-interface origin relative to the stud-interface origin in
        stud grid units.
    yaw: Hole-to-stud C4 yaw index. Values are normalized modulo four.

Returns:
    ``(T_stud_local, T_hole_local)``. Each transform is represented as
    ``(rot, pos)``, with a WXYZ quaternion and a position in meters.

Raises:
    IndexError: If a part or interface is unknown.)doc");

	m.def("create_connection", &create_connection, pybind11::arg("stud_path"),
	      pybind11::arg("stud_if"), pybind11::arg("hole_path"),
	      pybind11::arg("hole_if"), pybind11::arg("offset"),
	      pybind11::arg("yaw"),
	      R"doc(Create a managed connection between stud and hole interfaces.

When the parts are not already connected, the hole-side connected component is
aligned to the requested connection before the connection is authored.

Args:
    stud_path: USD prim path of the stud-side part.
    stud_if: Stud interface ID.
    hole_path: USD prim path of the hole-side part.
    hole_if: Hole interface ID.
    offset: Hole-interface origin relative to the stud-interface origin in
        stud grid units.
    yaw: Hole-to-stud C4 yaw index. Values are normalized modulo four, with
        indices ``0..3`` representing counterclockwise multiples of 90 degrees.

Returns:
    USD prim path of the created connection.

Raises:
    IndexError: If a part path is unknown.
    RuntimeError: If the connection cannot be created, including for unknown or
        incompatible interfaces, a self-connection, no overlap, an inconsistent
        transform, or parts in different environments.)doc");

	m.def("deallocate_connection", &deallocate_connection,
	      pybind11::arg("connection_path"),
	      R"doc(Deallocate a realized managed connection.

Args:
    connection_path: USD prim path of the connection to deallocate.

Returns:
    ``True`` if the connection was deallocated; ``False`` if
    ``connection_path`` does not identify a realized managed connection.)doc");

	m.def(
	    "deallocate_all_managed", &deallocate_all_managed,
	    pybind11::arg("env_id"),
	    R"doc(Clear managed objects authored in the current USD edit-target layer.

Clearing the current layer may reveal managed objects authored in weaker layers.

Args:
    env_id: Environment whose managed part and connection specs are cleared.

Returns:
    ``True`` if the current layer contained a managed root for the environment;
    otherwise ``False``.)doc");

	m.def("export_lego", &export_lego, pybind11::arg("env_id"),
	      R"doc(Export an environment's topology as a JSON-compatible object.

Args:
    env_id: Environment to export.

Returns:
    Topology object using schema ``bricksim/lego_topology@2``. Pose hints are
    expressed in the environment-local frame, with positions in meters and
    rotations as WXYZ quaternions.)doc");

	m.def("import_lego", &import_lego, pybind11::arg("json"),
	      pybind11::arg("env_id"), pybind11::arg("ref_rot") = std::nullopt,
	      pybind11::arg("ref_pos") = std::nullopt,
	      R"doc(Import a topology JSON object into an environment.

The optional pose defines the reference-to-environment transform applied to
imported pose hints.

Args:
    json: Topology object using schema ``bricksim/lego_topology@2``.
    env_id: Destination environment.
    ref_rot: Optional reference-to-environment orientation as a WXYZ quaternion.
        Defaults to the identity orientation.
    ref_pos: Optional reference-to-environment position in meters. Defaults to
        the origin.

Returns:
    ``(part_paths, connection_paths)``, where each dictionary maps a JSON object
    ID to the USD prim path allocated for that imported object.

Raises:
    RuntimeError: If the topology schema is missing or unsupported.)doc");

	m.def("compute_structure_transforms", &compute_structure_transforms,
	      pybind11::arg("json"), pybind11::arg("root"),
	      R"doc(Compute root-relative transforms for a serialized structure.

Transforms in the root connected component are derived purely from graph
connectivity. Pose hints align other disconnected components to the same
reference frame when sufficient hints are available.

Args:
    json: Topology object using schema ``bricksim/lego_topology@2``.
    root: JSON part ID defining the output frame.

Returns:
    Dictionary mapping JSON part IDs to ``{}^{root}T_part`` transforms. Each
    transform is ``(rot, pos)``, with a WXYZ quaternion and a position in meters.
    Returns an empty dictionary if ``root`` is not an imported part. Components
    that cannot be aligned from pose hints are omitted.

Raises:
    RuntimeError: If the topology schema is missing or unsupported.)doc");

	m.def("compute_connected_component", &compute_connected_component,
	      pybind11::arg("part_path"),
	      R"doc(Find the topology component containing a part.

Args:
    part_path: USD prim path of the component seed part.

Returns:
    ``(part_paths, connection_paths)`` for the complete connected component.
    Returns two empty lists if ``part_path`` is unknown.)doc");

	m.def(
	    "are_parts_connected", &are_parts_connected,
	    pybind11::arg("part_a_path"), pybind11::arg("part_b_path"),
	    R"doc(Return whether two parts are connected in the current USD topology.

Args:
    part_a_path: USD prim path of the first part.
    part_b_path: USD prim path of the second part.

Returns:
    ``True`` if the parts belong to the same connected component.

Raises:
    IndexError: If either part path is unknown.)doc");

	m.def("get_connection_utilization", &get_connection_utilization,
	      pybind11::arg("connection_path"),
	      R"doc(Get the most recent clutch utilization for a managed connection.

Args:
    connection_path: USD prim path of the managed connection.

Returns:
    Dimensionless clutch utilization. Returns ``-1.0`` when no current value is
    available, including when the physics bridge, connection, or USD-to-physics
    mapping is unavailable.)doc");

	m.def("compute_obstacle_regions", &compute_obstacle_regions,
	      pybind11::arg("obstacle_paths"), pybind11::arg("table_xy"),
	      pybind11::arg("table_z"), pybind11::arg("clearance_height"),
	      R"doc(Project USD obstacle bounds into environment-local XY regions.

The first valid obstacle inside an environment selects the output frame. Invalid
paths, paths outside an environment, and later paths in other environments are
ignored. An obstacle is included when its bound intersects the inclusive
vertical interval between ``table_z`` and ``table_z + clearance_height``; a
negative clearance height reverses that interval.

Args:
    obstacle_paths: USD prim paths whose bounds are projected.
    table_xy: Table bounds ``(x_min, y_min, x_max, y_max)`` in meters.
    table_z: Table-surface height in meters.
    clearance_height: Height in meters defining the vertical obstacle band.

Returns:
    List of ``(x_min, y_min, x_max, y_max)`` rectangles in meters in the
    selected environment-local frame.)doc");

	m.def("arrange_parts_on_table", &arrange_parts_on_table,
	      pybind11::arg("structures"),
	      pybind11::arg("obstacle_parts") = std::nullopt,
	      pybind11::arg("obstacle_regions") = std::nullopt,
	      pybind11::arg("table_xy"), pybind11::arg("table_z"),
	      pybind11::arg("clearance_xy") = std::nullopt,
	      pybind11::arg("grid_resolution") = std::nullopt,
	      pybind11::arg("allow_rotation") = std::nullopt,
	      R"doc(Arrange rigid structures on a rectangular table region.

Each inner path list selects one or more disjoint connected components that move
as one rigid structure. Component closure is automatic, and relative poses
between components in the same structure are preserved. Unplaced structures are
left unchanged. All selected parts and topology obstacles must share the
environment-local frame used by the table and explicit obstacle regions.

Args:
    structures: Rigid structures represented by nonempty lists of realized
        topology part paths. Expanded structures must be pairwise disjoint.
    obstacle_parts: Exact list of realized topology part paths treated as fixed
        obstacles. Selected parts in this list are ignored. ``None`` means no
        topology parts are obstacles.
    obstacle_regions: Fixed rectangles ``(x_min, y_min, x_max, y_max)`` in
        meters in the common environment-local frame. ``None`` means no explicit
        obstacle regions.
    table_xy: Table bounds ``(x_min, y_min, x_max, y_max)`` in meters in the
        common environment-local frame.
    table_z: Table-surface height in meters in the common environment-local
        frame.
    clearance_xy: Extra clearance in meters on every side of each structure.
        ``None`` uses 0.008 m; spacing between packed structures is at least
        twice this value along each axis.
    grid_resolution: Packer resolution in meters per cell. ``None`` uses
        0.008 m.
    allow_rotation: Whether the packer may rotate structures by +90 degrees
        around environment-local +Z. ``None`` enables rotation.

Returns:
    ``(placed_paths, unplaced_paths)``, partitioning every selected component's
    complete part closure. Result ordering is unspecified.

Raises:
    IndexError: If a selected or obstacle part path is unknown.
    ValueError: If the table or tuning parameters are invalid, an inner
        structure is empty, or expanded structures overlap.)doc");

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
	    R"doc(Arrange parts on a table using the deprecated flat-input interface.

Each input path becomes a single-root structure unless a nonempty parallel
``structure_ids`` list groups paths with equal IDs. Component closure and the
canonical complete-component result semantics still apply.

Args:
    parts_to_arrange: Flat list of realized topology part paths to arrange.
    parts_to_avoid: Exact list of realized topology part paths forwarded as
        fixed obstacles. ``None`` means no topology parts are obstacles.
    obstacles: Fixed rectangles ``(x_min, y_min, x_max, y_max)`` in meters in
        the common environment-local frame.
    table_xy: Table bounds ``(x_min, y_min, x_max, y_max)`` in meters.
    table_z: Table-surface height in meters.
    clearance_xy: Extra clearance in meters on every side of each structure.
        ``None`` uses 0.008 m.
    grid_resolution: Packer resolution in meters per cell. ``None`` uses
        0.008 m.
    allow_rotation: Whether the packer may apply a +90-degree rotation around
        environment-local +Z. ``None`` enables rotation.
    avoid_all_other_parts: Removed option accepted for compatibility and
        ignored.
    structure_ids: Optional list parallel to ``parts_to_arrange``. Equal IDs
        group paths into one rigid structure. ``None`` or an empty list keeps
        every path in a separate structure.

Returns:
    ``(placed_paths, unplaced_paths)`` with the same complete-component
    semantics as the canonical nested-input overload.

Warns:
    DeprecationWarning: Always; pass nested ``structures`` instead.

Raises:
    IndexError: If a selected or obstacle part path is unknown.
    ValueError: If a nonempty ``structure_ids`` list is not parallel to
        ``parts_to_arrange``, or canonical arrangement validation fails.)doc");

	m.def("arrange_parts_in_workspace", &arrange_parts_in_workspace,
	      pybind11::arg("workspace_path"), pybind11::arg("structures"),
	      R"doc(Arrange rigid structures inside a workspace prim.

The workspace's environment-local aligned bound supplies the table region, and
its packing attributes supply the tuning parameters. Other realized topology
parts in the workspace environment and the workspace's resolved USD obstacles
are avoided. Selected parts must belong to the workspace environment. Unplaced
structures are left unchanged.

Args:
    workspace_path: USD prim path of the workspace.
    structures: Rigid structures represented by nonempty lists of realized
        topology part paths. Each inner list may select one or more disjoint
        connected components that move together; expanded structures must be
        pairwise disjoint.

Returns:
    ``(placed_paths, unplaced_paths)``, partitioning every selected component's
    complete part closure according to its structure's placement result. Result
    ordering is unspecified.

Raises:
    IndexError: If a selected part path is unknown.
    RuntimeError: If ``workspace_path`` is not a valid workspace inside an
        environment.
    ValueError: If workspace packing parameters or structure selections are
        invalid.)doc");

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
	    R"doc(Arrange parts in a workspace using the deprecated flat interface.

Each input path becomes a single-root structure unless a nonempty parallel
``structure_ids`` list groups paths with equal IDs. The workspace arrangement
and canonical complete-component result semantics still apply.

Args:
    workspace_path: USD prim path of the workspace.
    parts_to_arrange: Flat list of realized topology part paths to arrange.
    structure_ids: Optional list parallel to ``parts_to_arrange``. Equal IDs
        group paths into one rigid structure. ``None`` or an empty list keeps
        every path in a separate structure.

Returns:
    ``(placed_paths, unplaced_paths)`` with the same complete-component
    semantics as the canonical nested-input overload.

Warns:
    DeprecationWarning: Always; pass nested ``structures`` instead.

Raises:
    IndexError: If a selected part path is unknown.
    RuntimeError: If ``workspace_path`` is not a valid workspace inside an
        environment.
    ValueError: If a nonempty ``structure_ids`` list is not parallel to
        ``parts_to_arrange``, or canonical workspace validation fails.)doc");

	pybind11::class_<AssemblyThresholds>(m, "AssemblyThresholds",
	                                     R"doc(Assembly-detection thresholds.

Instances are mutable value objects. Call ``set_assembly_thresholds`` to apply
modified values to the process configuration and any active physics graph.

Attributes:
    enabled: Whether assembly detection is enabled.
    distance_tolerance: Maximum stud/hole separation in meters.
    max_penetration: Maximum tolerated penetration in meters.
    z_angle_tolerance: Maximum stud/hole tilt mismatch in radians.
    required_force: Minimum compressive force magnitude in newtons.
    yaw_tolerance: Maximum error from the nearest C4 yaw in radians.
    position_tolerance: Maximum planar grid-position error in meters.)doc")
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
	      R"doc(Set the process-wide assembly-detection thresholds.

The values are also applied immediately to the active physics graph, if one
exists.

Args:
    thresholds: Threshold values to copy into the runtime configuration.)doc");

	m.def("get_assembly_thresholds", &get_assembly_thresholds,
	      R"doc(Get the current process-wide assembly-detection thresholds.

Returns:
    A copy of the current threshold values.)doc");

	pybind11::class_<BreakageParameters>(m, "BreakageParameters",
	                                     R"doc(Breakage model parameters.

Instances are mutable value objects. Call ``set_breakage_parameters`` to apply
modified values to the process configuration and any active physics graph.

Compliances are inverse contact stiffnesses in metres per newton. Only their
ratios change contact forces, relaxations and break decisions.

Attributes:
    enabled: Whether breakage detection is enabled.
    face_compliance: Compliance of the face contact vertices (w_c).
    clutch_axial_compliance: Axial compliance of a clutch contact point (w_a).
    clutch_radial_compliance: Radial compliance of a clutch contact point
        (w_r).
    clutch_tangential_compliance: Tangential compliance of a clutch contact
        point (w_t).
    friction_coefficient: Clutch friction coefficient (mu).
    preload_force: Nominal preload of a clutch contact point in newtons (F_0).
    unbalanced_fraction_warn: Fraction of the load that no internal force can
        balance above which a warning is logged. For loads below the
        component's weight the fraction is relative to the weight.
    debug_dump: Whether native breakage debug dumps are emitted.
    breakage_cooldown_time: Time in seconds after a component's topology
        changes during which none of its connections break.)doc")
	    .def(pybind11::init<>())
	    .def_readwrite("enabled", &BreakageParameters::Enabled)
	    .def_readwrite("face_compliance", &BreakageParameters::FaceCompliance)
	    .def_readwrite("clutch_axial_compliance",
	                   &BreakageParameters::ClutchAxialCompliance)
	    .def_readwrite("clutch_radial_compliance",
	                   &BreakageParameters::ClutchRadialCompliance)
	    .def_readwrite("clutch_tangential_compliance",
	                   &BreakageParameters::ClutchTangentialCompliance)
	    .def_readwrite("friction_coefficient",
	                   &BreakageParameters::FrictionCoefficient)
	    .def_readwrite("preload_force", &BreakageParameters::PreloadForce)
	    .def_readwrite("unbalanced_fraction_warn",
	                   &BreakageParameters::UnbalancedFractionWarn)
	    .def_readwrite("debug_dump", &BreakageParameters::DebugDump)
	    .def_readwrite("breakage_cooldown_time",
	                   &BreakageParameters::BreakageCooldownTime)
	    .def("__repr__", &repr_breakage_parameters);

	m.def("set_breakage_parameters", &set_breakage_parameters,
	      pybind11::arg("parameters"),
	      R"doc(Set the process-wide breakage model parameters.

The values are also applied immediately to the active physics graph, if one
exists. A change of the friction coefficient, the preload force or a compliance
rebuilds the breakage systems of existing assemblies at the next simulation
step.

Args:
    parameters: Parameter values to copy into the runtime configuration.)doc");

	m.def("get_breakage_parameters", &get_breakage_parameters,
	      R"doc(Get the current process-wide breakage model parameters.

Returns:
    A copy of the current parameter values.)doc");

	pybind11::class_<ConnectionInfo>(
	    m, "ConnectionInfo",
	    R"doc(Information about a physics connection and its USD mapping.

Instances returned for assembly and disassembly events preserve the connection
data observed at the time of the event. USD connection fields are ``None`` when
the physics connection is not tracked in the USD graph.

Attributes:
    physics_csid: Connection-segment ID in the physics topology.
    physics_stud_pid: Stud-side part ID in the physics topology.
    physics_hole_pid: Hole-side part ID in the physics topology.
    stud_ifid: Stud interface ID.
    hole_ifid: Hole interface ID.
    offset: Hole-interface origin relative to the stud-interface origin in
        stud grid units.
    yaw: Hole-to-stud C4 yaw index in ``[0, 3]``.
    env_id: Environment ID shared by the connected parts.
    usd_stud_pid: Stud-side part ID in the USD topology.
    usd_hole_pid: Hole-side part ID in the USD topology.
    stud_path: USD prim path of the stud-side part.
    hole_path: USD prim path of the hole-side part.
    usd_csid: Corresponding connection-segment ID in the USD topology, or
        ``None`` when untracked.
    conn_path: Corresponding USD connection prim path, or ``None`` when
        untracked.)doc")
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
	      R"doc(Look up a current physics connection by its endpoint interfaces.

Args:
    stud_path: USD prim path of the stud-side part.
    stud_if: Stud interface ID.
    hole_path: USD prim path of the hole-side part.
    hole_if: Hole interface ID.

Returns:
    Connection information, or ``None`` when the query does not resolve to a
    current physics connection. Non-resolving cases include unknown paths,
    missing physics bindings, invalid interface IDs or types, and disconnected
    interface pairs.

Raises:
    RuntimeError: If no physics graph is active.)doc");

	m.def("get_assembled_connections", &get_assembled_connections,
	      pybind11::arg("clear") = false,
	      R"doc(Get buffered physics assembly events.

Args:
    clear: Whether to clear the assembly-event buffer after taking the returned
        snapshot.

Returns:
    Connection information for buffered assembly events. Returns an empty list
    when no physics bridge is active.)doc");
	m.def("get_disassembled_connections", &get_disassembled_connections,
	      pybind11::arg("clear") = false,
	      R"doc(Get buffered physics disassembly events.

Args:
    clear: Whether to clear the disassembly-event buffer after taking the
        returned snapshot.

Returns:
    Connection information for buffered disassembly events. Returns an empty
    list when no physics bridge is active.)doc");

	pybind11::class_<AssemblyDebugInfo>(
	    m, "AssemblyDebugInfo",
	    R"doc(Debug information for one assembly-detection candidate.

Attributes:
    accepted: Whether the candidate satisfied the geometric and force
        thresholds. This value is independent of the global ``enabled`` flag.
    relative_distance: Signed stud/hole separation in meters; negative values
        indicate penetration.
    tilt: Angle between the interface Z axes in radians.
    projected_force: Signed force along the stud interface +Z axis in newtons;
        compression is negative.
    yaw_error: Signed error from the nearest C4 yaw in radians.
    position_error: Planar error from the nearest grid position in meters.
    grid_pos: Unsnapped hole-interface origin in stud grid coordinates.
    grid_pos_snapped: Nearest integer hole-interface origin in stud grid
        coordinates.
    stud_path: USD prim path of the stud-side part.
    stud_interface: Stud interface ID.
    hole_path: USD prim path of the hole-side part.
    hole_interface: Hole interface ID.)doc")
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

	m.def(
	    "get_assembly_debug_infos", &get_assembly_debug_infos,
	    R"doc(Get assembly-detection diagnostics from the last simulation step.

Returns:
    Diagnostics for connection-segment candidates checked during the most
    recently completed simulation step. Candidates whose physics part IDs can no
    longer be mapped to USD paths are omitted. Returns an empty list when no
    physics graph is active.)doc");

	m.def("get_usd_id_mappings", &get_usd_id_mappings,
	      R"doc(Get USD topology IDs keyed by USD prim path.

Returns:
    ``(part_ids, connection_ids)``. The first dictionary maps part paths to USD
    part IDs; the second maps connection paths to USD connection-segment IDs.)doc");

	m.def("get_physx_id_mappings", &get_physx_id_mappings,
	      R"doc(Get physics topology IDs keyed by USD prim path.

Returns:
    ``(part_ids, connection_ids)``. The first dictionary maps part paths to
    physics part IDs; the second maps connection paths to physics
    connection-segment IDs.

Raises:
    RuntimeError: If no physics graph is active.)doc");

	m.def("set_sync_to_usd", &set_sync_to_usd, pybind11::arg("sync"),
	      R"doc(Configure whether physics connection changes synchronize to USD.

The configured value is used when a physics bridge is created.
Changing it does not alter a bridge that is already active.

Args:
    sync: Whether assembly and disassembly events should be written back to the
        USD topology.)doc");
	m.def("get_sync_to_usd", &get_sync_to_usd,
	      R"doc(Get the configured physics-to-USD synchronization setting.

Returns:
    Whether assembly and disassembly events are configured to be written back
    to the USD topology.)doc");

	m.def("update_part_prototypes", &update_part_prototypes,
	      R"doc(Update part prototypes in the current USD edit-target layer.

If a PhysX projection is active, it is released before the prototypes are
reauthored and then rebuilt from USD. Rebuilding resets transient physics state.

Warning:
    This function must not be called inside a caller-owned ``SdfChangeBlock``.)doc");

	pybind11::class_<BreakageSolveRecord>(
	    m, "BreakageSolveRecord",
	    R"doc(Statistics of one connected component's breakage solve in a step.

Attributes:
    num_parts: Parts in the component.
    num_clutches: Clutch connections in the component.
    converged: Whether every Newton solve reached its tolerance. A solve that
        did not converge yields no utilization and breaks nothing.
    passes: Newton solves with frozen friction-limit normal forces.
    normal_force_converged: Whether the last pass left the normal forces of
        slipping contact points unchanged.
    normal_force_change: Largest normal-force change of a slipping contact
        point in the last pass, in units of the nominal preload.
    newton_iterations: Newton iterations summed over the passes.
    line_search_evaluations: Line-search evaluations summed over the passes.
    residual: Largest final equilibrium-gradient component.
    active_set_solves: Active sets whose limit (the exact minimal
        relaxation) was computed, summed over the passes; zero when no
        contact point slipped.
    relaxation_certified: Whether every pass's relaxation was certified
        minimal; otherwise a pass kept the merged penalty solution.
    certificate_violation: Largest violation of the optimality conditions of
        an accepted limit (or of the best rejected one), relative to the
        slides, friction limits and preload.
    load_norm: Euclidean norm of the solver load vector.
    unbalanced_fraction: Norm of the load's net-wrench part, which no internal
        force can balance, relative to the larger of the load norm and the
        component's weight.
    max_relaxation: Largest clutch relaxation in units of friction coefficient
        times nominal preload; zero unless converged.
    max_utilization: Largest clutch utilization; zero unless converged.
    cooling_down: Whether the component was in its breakage cooldown.
    num_breaks: Connections selected to break.
    elapsed: Input preparation and solve time in seconds.)doc")
	    .def_readonly("num_parts", &BreakageSolveRecord::num_parts)
	    .def_readonly("num_clutches", &BreakageSolveRecord::num_clutches)
	    .def_property_readonly("converged",
	                           [](const BreakageSolveRecord &r) -> bool {
		                           return r.info.converged;
	                           })
	    .def_property_readonly(
	        "passes",
	        [](const BreakageSolveRecord &r) -> int { return r.info.passes; })
	    .def_property_readonly("normal_force_converged",
	                           [](const BreakageSolveRecord &r) -> bool {
		                           return r.info.normal_force_converged;
	                           })
	    .def_property_readonly("normal_force_change",
	                           [](const BreakageSolveRecord &r) -> double {
		                           return r.info.normal_force_change;
	                           })
	    .def_property_readonly("newton_iterations",
	                           [](const BreakageSolveRecord &r) -> int {
		                           return r.info.newton_iterations;
	                           })
	    .def_property_readonly("line_search_evaluations",
	                           [](const BreakageSolveRecord &r) -> int {
		                           return r.info.line_search_evaluations;
	                           })
	    .def_property_readonly("residual",
	                           [](const BreakageSolveRecord &r) -> double {
		                           return r.info.residual;
	                           })
	    .def_property_readonly("active_set_solves",
	                           [](const BreakageSolveRecord &r) -> int {
		                           return r.info.active_set_solves;
	                           })
	    .def_property_readonly("relaxation_certified",
	                           [](const BreakageSolveRecord &r) -> bool {
		                           return r.info.relaxation_certified;
	                           })
	    .def_property_readonly("certificate_violation",
	                           [](const BreakageSolveRecord &r) -> double {
		                           return r.info.certificate_violation;
	                           })
	    .def_readonly("load_norm", &BreakageSolveRecord::load_norm)
	    .def_readonly("unbalanced_fraction",
	                  &BreakageSolveRecord::unbalanced_fraction)
	    .def_readonly("max_relaxation", &BreakageSolveRecord::max_relaxation)
	    .def_readonly("max_utilization", &BreakageSolveRecord::max_utilization)
	    .def_readonly("cooling_down", &BreakageSolveRecord::cooling_down)
	    .def_readonly("num_breaks", &BreakageSolveRecord::num_breaks)
	    .def_property_readonly(
	        "elapsed",
	        [](const BreakageSolveRecord &r) -> double {
		        return std::chrono::duration<double>{r.elapsed}.count();
	        })
	    .def("__repr__", &repr_breakage_solve_record);

	pybind11::class_<PhysicsStepProfiling>(
	    m, "PhysicsStepProfiling",
	    R"doc(Profiling information for a completed physics simulation step.

Attributes:
    step: Zero-based native simulation-step index.
    elapsed: Total synchronous PhysicsGraph processing time for the completed
        step in seconds. The PhysX simulation interval is not included.
    breakage_solves: Breakage solves of the step, one per connected component
        with breakage state. Empty while breakage is disabled.)doc")
	    .def_readonly("step", &PhysicsStepProfiling::step)
	    .def_property_readonly(
	        "elapsed",
	        [](const PhysicsStepProfiling &profiling) -> double {
		        return std::chrono::duration<double>{profiling.elapsed}.count();
	        })
	    .def_readonly("breakage_solves", &PhysicsStepProfiling::breakage_solves)
	    .def("__repr__", &repr_physics_step_profiling);

	m.def("get_last_step_profiling", &get_last_step_profiling,
	      R"doc(Get profiling information for the last physics simulation step.

Returns:
    Profiling values for the most recently completed step, or ``None`` if no
    physics graph is active or the first step has not completed.

Raises:
    RuntimeError: If no stage is attached.)doc");
}
