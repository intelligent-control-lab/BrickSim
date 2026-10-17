"""Load native breakage debug dumps for Python inspection."""

import json
from pathlib import Path
from typing import NotRequired, TypeAlias, TypedDict

from .matrix_loader import LoadedMatrix, MatrixJson, load_matrix


class BreakageParametersDump(TypedDict):
    """Breakage model parameters written by ``BreakageParameters::to_json``."""

    enabled: bool
    face_compliance: float
    clutch_axial_compliance: float
    clutch_radial_compliance: float
    clutch_tangential_compliance: float
    friction_coefficient: float
    preload_force: float
    unbalanced_fraction_warn: float
    debug_dump: bool
    breakage_cooldown_time: float


class BreakageSolverInfoDump(TypedDict):
    """Breakage solver info written by ``BreakageSolverInfo::to_json``.

    The solver ran ``passes`` Newton solves with the normal forces in the
    friction limits frozen; ``normal_force_converged`` tells whether the normal
    force of the slipping contact points stopped changing, by at most
    ``normal_force_change`` (in units of ``preload_force``). ``residual`` is
    the largest equilibrium residual at the end. ``active_set_solves`` counts
    the active sets whose limit (the exact minimal relaxation) was computed,
    ``relaxation_certified`` tells whether every pass's relaxation was
    certified minimal, and ``certificate_violation`` is the largest relative
    violation of the optimality conditions.
    """

    converged: bool
    passes: int
    normal_force_converged: bool
    normal_force_change: float
    newton_iterations: int
    line_search_evaluations: int
    residual: float
    active_set_solves: int
    relaxation_certified: bool
    certificate_violation: float


class BreakageSolverStateJson(TypedDict):
    """Raw solver state written by ``BreakageSolverState::to_json``."""

    has_state: bool
    q: MatrixJson


class BreakageSolverStateDump(TypedDict):
    """Decoded solver state: micro-displacements ``q`` (6 per part)."""

    has_state: bool
    q: LoadedMatrix


class BreakageContactModelDump(TypedDict):
    """Contact laws written in ``BreakageSystem::to_json``."""

    friction_coefficient: float
    preload_force: float
    axial_compliance: float
    radial_compliance: float
    tangential_compliance: float
    face_compliance: float
    coulomb: bool


class BreakageGeometryJson(TypedDict):
    """Raw geometry written by ``BreakageGeometry::to_json``.

    Links are the clutches (index = clutch index) followed by the face
    contacts. ``link_transforms`` holds per link the column-major 6 x 12 map
    from the micro-displacements of its parts ``link_parts`` to their relative
    micro-displacement in the link frame. Clutch ``k`` owns the contact points
    ``clutch_point_offsets[k]`` to ``clutch_point_offsets[k + 1] - 1``, face
    link ``num_clutches + c`` the vertices ``face_vertex_offsets[c]`` to
    ``face_vertex_offsets[c + 1] - 1``; positions and normals are in the link
    frame, preloads in N.
    """

    num_parts: int
    num_clutches: int
    link_parts: MatrixJson
    link_transforms: MatrixJson
    clutch_point_offsets: list[int]
    point_positions: MatrixJson
    point_normals: MatrixJson
    preload: MatrixJson
    face_vertex_offsets: list[int]
    face_vertex_positions: MatrixJson
    centers_of_mass: MatrixJson
    rotation_scale: float


class BreakageGeometryDump(TypedDict):
    """Decoded geometry written by ``BreakageGeometry::to_json``."""

    num_parts: int
    num_clutches: int
    link_parts: LoadedMatrix
    link_transforms: LoadedMatrix
    clutch_point_offsets: list[int]
    point_positions: LoadedMatrix
    point_normals: LoadedMatrix
    preload: LoadedMatrix
    face_vertex_offsets: list[int]
    face_vertex_positions: LoadedMatrix
    centers_of_mass: LoadedMatrix
    rotation_scale: float


class BreakageSystemJson(TypedDict):
    """Raw system block written by ``BreakageSystem::to_json``."""

    num_parts: int
    num_clutches: int
    part_ids: list[int]
    clutch_ids: list[int]
    total_mass: float
    mass: MatrixJson
    q_CC: MatrixJson
    c_CC: MatrixJson
    I_CC: MatrixJson
    L0: float
    contact_model: BreakageContactModelDump
    geometry: BreakageGeometryJson


class BreakageSystemDump(TypedDict):
    """Decoded system block written by ``BreakageSystem::to_json``."""

    num_parts: int
    num_clutches: int
    part_ids: list[int]
    clutch_ids: list[int]
    total_mass: float
    mass: LoadedMatrix
    q_CC: LoadedMatrix
    c_CC: LoadedMatrix
    I_CC: LoadedMatrix
    L0: float
    contact_model: BreakageContactModelDump
    geometry: BreakageGeometryDump


class BreakageInputJson(TypedDict):
    """Raw input block written by ``BreakageInput::to_json``."""

    w: MatrixJson
    v: MatrixJson
    q: MatrixJson
    c: MatrixJson
    dt: float
    J: MatrixJson
    H: MatrixJson


class BreakageInputDump(TypedDict):
    """Decoded input block written by ``BreakageInput::to_json``."""

    w: LoadedMatrix
    v: LoadedMatrix
    q: LoadedMatrix
    c: LoadedMatrix
    dt: float
    J: LoadedMatrix
    H: LoadedMatrix


class BreakageStateJson(TypedDict):
    """Raw state block written by ``BreakageState::to_json``."""

    q_W_CC_prev: MatrixJson
    v_W_prev: MatrixJson
    L_prev: MatrixJson
    solver_state: BreakageSolverStateJson


class BreakageStateDump(TypedDict):
    """Decoded state block written by ``BreakageState::to_json``."""

    q_W_CC_prev: LoadedMatrix
    v_W_prev: LoadedMatrix
    L_prev: LoadedMatrix
    solver_state: BreakageSolverStateDump


class BreakageSolutionJson(TypedDict):
    """Raw solution block written by ``BreakageSolution::to_json``."""

    face_forces: MatrixJson
    point_forces: MatrixJson
    utilization: MatrixJson
    relaxation: MatrixJson
    info: BreakageSolverInfoDump
    unbalanced_fraction: float


class BreakageSolutionDump(TypedDict):
    """Decoded solution block written by ``BreakageSolution::to_json``.

    ``face_forces`` holds the compressive force at each face vertex and
    ``point_forces`` the forces (F_a, F_r, F_t) of each clutch contact point on
    its stud part, F_r being the change of the normal force from the preload;
    all in N. ``relaxation`` is the relaxation of each clutch in units of
    ``friction_coefficient * preload_force``; ``unbalanced_fraction`` is the
    norm of the load's net-wrench part relative to the larger of the load norm
    and the component's weight.
    """

    face_forces: LoadedMatrix
    point_forces: LoadedMatrix
    utilization: LoadedMatrix
    relaxation: LoadedMatrix
    info: BreakageSolverInfoDump
    unbalanced_fraction: float


class BreakageDebugJson(TypedDict):
    """Raw debug dump written by ``BreakageDebugDump::to_json``.

    Keep in sync with native/modules/bricksim/physx/breakage.cppm and
    native/modules/bricksim/physx/breakage_solver.cppm.
    """

    parameters: BreakageParametersDump
    system: BreakageSystemJson
    input: BreakageInputJson
    state: BreakageStateJson
    solution: BreakageSolutionJson
    b: MatrixJson
    prev_state: NotRequired[BreakageStateJson]


class BreakageDebugDump(TypedDict):
    """Decoded debug dump written by ``BreakageDebugDump::to_json``."""

    parameters: BreakageParametersDump
    system: BreakageSystemDump
    input: BreakageInputDump
    state: BreakageStateDump
    solution: BreakageSolutionDump
    b: LoadedMatrix
    prev_state: NotRequired[BreakageStateDump]


BreakageDebugPath: TypeAlias = str | Path


def _decode_solver_state(state: BreakageSolverStateJson) -> BreakageSolverStateDump:
    return {
        "has_state": state["has_state"],
        "q": load_matrix(state["q"]),
    }


def _decode_geometry(geometry: BreakageGeometryJson) -> BreakageGeometryDump:
    return {
        "num_parts": geometry["num_parts"],
        "num_clutches": geometry["num_clutches"],
        "link_parts": load_matrix(geometry["link_parts"]),
        "link_transforms": load_matrix(geometry["link_transforms"]),
        "clutch_point_offsets": geometry["clutch_point_offsets"],
        "point_positions": load_matrix(geometry["point_positions"]),
        "point_normals": load_matrix(geometry["point_normals"]),
        "preload": load_matrix(geometry["preload"]),
        "face_vertex_offsets": geometry["face_vertex_offsets"],
        "face_vertex_positions": load_matrix(geometry["face_vertex_positions"]),
        "centers_of_mass": load_matrix(geometry["centers_of_mass"]),
        "rotation_scale": geometry["rotation_scale"],
    }


def _decode_system(system: BreakageSystemJson) -> BreakageSystemDump:
    return {
        "num_parts": system["num_parts"],
        "num_clutches": system["num_clutches"],
        "part_ids": system["part_ids"],
        "clutch_ids": system["clutch_ids"],
        "total_mass": system["total_mass"],
        "mass": load_matrix(system["mass"]),
        "q_CC": load_matrix(system["q_CC"]),
        "c_CC": load_matrix(system["c_CC"]),
        "I_CC": load_matrix(system["I_CC"]),
        "L0": system["L0"],
        "contact_model": system["contact_model"],
        "geometry": _decode_geometry(system["geometry"]),
    }


def _decode_input(input: BreakageInputJson) -> BreakageInputDump:
    return {
        "w": load_matrix(input["w"]),
        "v": load_matrix(input["v"]),
        "q": load_matrix(input["q"]),
        "c": load_matrix(input["c"]),
        "dt": input["dt"],
        "J": load_matrix(input["J"]),
        "H": load_matrix(input["H"]),
    }


def _decode_state(state: BreakageStateJson) -> BreakageStateDump:
    return {
        "q_W_CC_prev": load_matrix(state["q_W_CC_prev"]),
        "v_W_prev": load_matrix(state["v_W_prev"]),
        "L_prev": load_matrix(state["L_prev"]),
        "solver_state": _decode_solver_state(state["solver_state"]),
    }


def _decode_solution(solution: BreakageSolutionJson) -> BreakageSolutionDump:
    return {
        "face_forces": load_matrix(solution["face_forces"]),
        "point_forces": load_matrix(solution["point_forces"]),
        "utilization": load_matrix(solution["utilization"]),
        "relaxation": load_matrix(solution["relaxation"]),
        "info": solution["info"],
        "unbalanced_fraction": solution["unbalanced_fraction"],
    }


def _decode_dump(dump: BreakageDebugJson) -> BreakageDebugDump:
    decoded: BreakageDebugDump = {
        "parameters": dump["parameters"],
        "system": _decode_system(dump["system"]),
        "input": _decode_input(dump["input"]),
        "state": _decode_state(dump["state"]),
        "solution": _decode_solution(dump["solution"]),
        "b": load_matrix(dump["b"]),
    }
    if "prev_state" in dump:
        decoded["prev_state"] = _decode_state(dump["prev_state"])
    return decoded


def load_breakage_debug_dump(path: BreakageDebugPath) -> BreakageDebugDump:
    """Load a BreakageChecker debug JSON dump and decode embedded matrices.

    The native code writes dense and sparse matrices using
    ``bricksim::matrix_to_json(...)``. This loader converts those entries into:
      - ``numpy.ndarray`` for dense matrices
      - ``scipy.sparse.csr_matrix`` / ``scipy.sparse.csc_matrix`` for sparse matrices

    Args:
        path: Path to a file like ``_local/breakage_debug_YYYYMMDD_HHMMSS.json``.

    Returns:
        Typed dump mirroring the native debug structure, with matrices decoded.

    Example:
        ```python
        from bricksim.utils.breakage_debug import load_breakage_debug_dump

        dbg = load_breakage_debug_dump("_local/breakage_debug_20251230_123540.json")
        preload = dbg["system"]["geometry"]["preload"]  # np.ndarray, N
        q = dbg["input"]["q"]           # np.ndarray, shape (num_parts, 4)
        converged = dbg["solution"]["info"]["converged"]
        ```

    Raises:
        ImportError: if the dump contains sparse matrices but SciPy is unavailable.
        KeyError: if the dump is missing keys required by the native dump schema.
    """
    p = Path(path)
    dump: BreakageDebugJson = json.loads(p.read_text())
    return _decode_dump(dump)
