"""Tests for runtime-safe part prototype updates."""

import pytest
from isaacsim.core.utils.stage import close_stage, create_new_stage, get_current_stage
from omni.physx import get_physx_interface
from pxr import UsdGeom

from bricksim.core import (
    allocate_brick_part,
    get_physx_id_mappings,
    get_usd_id_mappings,
    update_part_prototypes,
)


def test_update_part_prototypes_preserves_physics_activation_state():
    """Rebuild active physics without loading inactive physics."""
    assert create_new_stage()
    stage = get_current_stage()
    world = UsdGeom.Xform.Define(stage, "/World").GetPrim()
    stage.SetDefaultPrim(world)
    part_path = allocate_brick_part(
        dimensions=(2, 4, 3),
        color=(255, 0, 0),
        env_id=-1,
    )

    with pytest.raises(RuntimeError, match="Physics graph is not available"):
        get_physx_id_mappings()
    update_part_prototypes()
    with pytest.raises(RuntimeError, match="Physics graph is not available"):
        get_physx_id_mappings()

    stage.DefinePrim("/World/physicsScene", "PhysicsScene")
    get_physx_interface().force_load_physics_from_usd()
    usd_parts_before, _ = get_usd_id_mappings()
    physx_parts_before, _ = get_physx_id_mappings()
    assert part_path in usd_parts_before
    assert part_path in physx_parts_before
    assert not world.HasAuthoredActive()

    physx = get_physx_interface()
    created_objects: list[tuple[int, int, int]] = []
    all_objects_destroyed: list[None] = []
    subscription = physx.subscribe_object_changed_notifications(
        object_creation_fn=lambda path, object_id, physx_type: created_objects.append(
            (path, object_id, physx_type)
        ),
        all_objects_destruction_fn=lambda: all_objects_destroyed.append(None),
        stop_callback_when_sim_stopped=False,
    )
    try:
        update_part_prototypes()
    finally:
        physx.unsubscribe_object_change_notifications(subscription)

    usd_parts_after, _ = get_usd_id_mappings()
    physx_parts_after, _ = get_physx_id_mappings()
    prototype_prims = stage.GetPrimAtPath("/_Prototypes").GetAllChildren()
    assert prototype_prims
    assert all(prim.IsAbstract() for prim in prototype_prims)
    assert usd_parts_after[part_path] == usd_parts_before[part_path]
    assert part_path in physx_parts_after
    assert len(all_objects_destroyed) == 1
    assert created_objects
    assert not world.HasAuthoredActive()
    assert close_stage()
