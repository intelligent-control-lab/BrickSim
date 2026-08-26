"""Interactive adapters for current-stage visual randomization controls."""

from bricksim.visual_randomization import (
    StageVisualDomainRandomizer,
    VisualRandomizationOptions,
)


class LiveDomainRandomizationController:
    """Toggle selected public visual effects from the UI."""

    def __init__(self) -> None:
        """Initialize inactive randomizers for every UI-controlled effect."""
        self._active_effects: set[str] = set()
        self._randomizer: StageVisualDomainRandomizer | None = None

    def is_active(self, name: str) -> bool:
        """Return whether one named UI effect is active.

        Args:
            name: `dome_light`, `table_material`, `background_material`, or
                `scene_background`.

        Returns:
            True when the named effect currently has an active randomizer.

        Raises:
            ValueError: If the effect name is unsupported.
        """
        if name not in {
            "dome_light",
            "table_material",
            "background_material",
            "scene_background",
        }:
            raise ValueError(f"unknown visual randomization effect: {name}")
        return name in self._active_effects

    def toggle_dome_light(self) -> bool:
        """Toggle dome-light randomization.

        Returns:
            True when the effect is active after the toggle.
        """
        return self._toggle("dome_light")

    def toggle_table_material(self) -> bool:
        """Toggle table-material randomization.

        Returns:
            True when the effect is active after the toggle.
        """
        return self._toggle("table_material")

    def toggle_background_material(self) -> bool:
        """Toggle background-material randomization.

        Returns:
            True when the effect is active after the toggle.
        """
        return self._toggle("background_material")

    def toggle_scene_background(self) -> bool:
        """Toggle visual scene-background randomization.

        Returns:
            True when the effect is active after the toggle.
        """
        return self._toggle("scene_background")

    def restore_all(self) -> None:
        """Restore every UI-controlled effect that is currently active."""
        if self._randomizer is not None:
            self._randomizer.restore()
        self._randomizer = None
        self._active_effects.clear()

    def _toggle(self, name: str) -> bool:
        """Apply all selected effects through one shared stage randomizer.

        Args:
            name: Supported UI effect name.

        Returns:
            True when the effect is active after the operation.
        """
        if name in self._active_effects:
            self._active_effects.remove(name)
        else:
            self._active_effects.add(name)
        if self._randomizer is not None:
            self._randomizer.restore()
            self._randomizer = None
        if not self._active_effects:
            return False
        options = VisualRandomizationOptions(
            enabled=True,
            asset_profile="starter",
            randomize_dome_light="dome_light" in self._active_effects,
            randomize_table_material="table_material" in self._active_effects,
            randomize_background_material=(
                "background_material" in self._active_effects
            ),
            randomize_scene_background="scene_background" in self._active_effects,
        )
        self._randomizer = StageVisualDomainRandomizer(options)
        self._randomizer.randomize()
        return True
