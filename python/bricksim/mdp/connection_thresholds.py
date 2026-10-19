"""Configuration helpers for the native assembly thresholds and breakage parameters."""

import math

from bricksim.core import (
    AssemblyThresholds,
    BreakageParameters,
    set_assembly_thresholds,
    set_breakage_parameters,
)


def configure_assembly_thresholds(
    enabled: bool = True,
    distance_tolerance: float = 0.001,
    max_penetration: float = 0.005,
    z_angle_tolerance: float = 5.0 / 180.0 * math.pi,
    required_force: float = 1.0,
    yaw_tolerance: float = 5.0 / 180.0 * math.pi,
    position_tolerance: float = 0.002,
) -> None:
    """Configure global native assembly-detection thresholds for the active process.

    These thresholds map directly to the native ``AssemblyThresholds`` struct.
    They are process-global detector settings, not environment-specific Isaac
    Lab configuration.

    Args:
        enabled: Whether native assembly detection is enabled.
        distance_tolerance: Maximum stud/hole separation in meters.
        max_penetration: Maximum tolerated penetration in meters.
        z_angle_tolerance: Maximum stud/hole tilt mismatch in radians.
        required_force: Minimum compressive force magnitude in newtons.
        yaw_tolerance: Maximum snapped yaw error in radians.
        position_tolerance: Maximum planar position error in meters.
    """
    thresholds = AssemblyThresholds()
    thresholds.enabled = enabled
    thresholds.distance_tolerance = distance_tolerance
    thresholds.max_penetration = max_penetration
    thresholds.z_angle_tolerance = z_angle_tolerance
    thresholds.required_force = required_force
    thresholds.yaw_tolerance = yaw_tolerance
    thresholds.position_tolerance = position_tolerance
    set_assembly_thresholds(thresholds)


def configure_breakage_parameters(
    enabled: bool = True,
    face_compliance: float = 6.7e-6,
    clutch_axial_compliance: float = 6.7e-5,
    clutch_radial_compliance: float = 6.7e-5,
    clutch_tangential_compliance: float = 6.7e-5,
    friction_coefficient: float = 0.2,
    preload_force: float = 3.5,
    unbalanced_fraction_warn: float = 0.1,
    debug_dump: bool = False,
    breakage_cooldown_time: float = 0.05,
) -> None:
    """Configure the global native breakage model parameters for the active process.

    These parameters map directly to the native ``BreakageParameters`` struct.
    They are process-global settings, not environment-specific Isaac Lab
    configuration. Compliances are inverse contact stiffnesses in metres per
    newton; only their ratios change contact forces, relaxations and break
    decisions.

    Args:
        enabled: Whether native breakage detection is enabled.
        face_compliance: Compliance of the face contact vertices.
        clutch_axial_compliance: Axial compliance of a clutch contact point.
        clutch_radial_compliance: Radial compliance of a clutch contact point.
        clutch_tangential_compliance: Tangential compliance of a clutch contact
            point.
        friction_coefficient: Clutch friction coefficient.
        preload_force: Nominal preload of a clutch contact point in newtons.
        unbalanced_fraction_warn: Fraction of the load that no internal force
            can balance above which a warning is logged. For loads below the
            component's weight the fraction is relative to the weight.
        debug_dump: Whether to emit native breakage debug dumps.
        breakage_cooldown_time: Time in seconds after a component's topology
            changes during which none of its connections break.
    """
    parameters = BreakageParameters()
    parameters.enabled = enabled
    parameters.face_compliance = face_compliance
    parameters.clutch_axial_compliance = clutch_axial_compliance
    parameters.clutch_radial_compliance = clutch_radial_compliance
    parameters.clutch_tangential_compliance = clutch_tangential_compliance
    parameters.friction_coefficient = friction_coefficient
    parameters.preload_force = preload_force
    parameters.unbalanced_fraction_warn = unbalanced_fraction_warn
    parameters.debug_dump = debug_dump
    parameters.breakage_cooldown_time = breakage_cooldown_time
    set_breakage_parameters(parameters)
