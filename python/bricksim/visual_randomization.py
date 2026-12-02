"""Current-stage visual domain randomization backed by local assets."""

import math
import random
from dataclasses import dataclass

from isaacsim.core.utils.stage import get_current_stage
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdShade

from bricksim.domain_randomization_assets import (
    DomainRandomizationLocalCatalog,
    DomainRandomizationMaterialTextures,
    load_domain_randomization_catalog,
)

_DOME_LIGHT_PRIM_PATHS = (
    "/World/light",
    "/World/scene/DomeLightRoom",
    "/World/DomeLightRoom",
)
_TABLE_PRIM_PATHS = (
    "/World/envs/env_0/Table",
    "/World/scene/roomScene/colliders/table",
)
_BACKGROUND_PRIM_PATHS = (
    "/World/GroundPlane",
    "/World/scene/roomScene/renderables",
)
_MATERIAL_ROOT_PATH = "/World/Looks/VisualDomainRandomization"
_SCENE_ROOT_PATH = "/World/VisualDomainRandomizationScene"
_MATERIAL_BINDING_RELATIONSHIP = "material:binding"
_BIND_MATERIAL_AS_METADATA = "bindMaterialAs"


@dataclass(frozen=True)
class VisualRandomizationOptions:
    """Validated selections for visual-only stage changes.

    Attributes:
        enabled: Whether automatic visual randomization is enabled.
        asset_profile: Local asset profile, `starter` or `expanded`.
        randomize_dome_light: Whether to change dome HDRI, intensity, and yaw.
        randomize_table_material: Whether to change rendered table material.
        randomize_background_material: Whether to change rendered background material.
        randomize_scene_background: Whether to add visual scene geometry.
    """

    enabled: bool
    asset_profile: str
    randomize_dome_light: bool
    randomize_table_material: bool
    randomize_background_material: bool
    randomize_scene_background: bool

    def validate(self) -> None:
        """Validate options before resolving assets or changing a stage.

        Returns:
            None.

        Raises:
            TypeError: If a flag is not a boolean.
            ValueError: If the asset profile is unsupported.
        """
        flags = (
            self.enabled,
            self.randomize_dome_light,
            self.randomize_table_material,
            self.randomize_background_material,
            self.randomize_scene_background,
        )
        if not all(type(flag) is bool for flag in flags):
            raise TypeError("visual randomization flags must be booleans")
        if self.asset_profile not in ("starter", "expanded"):
            raise ValueError(
                "visual randomization asset profile must be 'starter' or 'expanded'"
            )

    def has_enabled_effect(self) -> bool:
        """Return whether any visual effect is selected.

        Returns:
            True when at least one effect is selected.
        """
        return any(
            (
                self.randomize_dome_light,
                self.randomize_table_material,
                self.randomize_background_material,
                self.randomize_scene_background,
            )
        )


@dataclass(frozen=True)
class VisualRandomizationAssignments:
    """Names of selections applied to one current-stage sample.

    Attributes:
        dome_light: Selected HDRI name, if dome randomization was enabled.
        table_material: Selected PBR material name, if table randomization was enabled.
        background_material: Selected PBR material name, if background
            randomization was enabled.
        scene_background: Selected scene name, if scene randomization was enabled.
    """

    dome_light: str | None = None
    table_material: str | None = None
    background_material: str | None = None
    scene_background: str | None = None


@dataclass(frozen=True)
class _AttributeState:
    """Saved authored state for one USD attribute."""

    prim_path: str
    name: str
    authored: bool
    value: object


@dataclass(frozen=True)
class _MaterialBindingState:
    """Saved direct material binding and instanceability for one prim."""

    prim_path: str
    relationship_exists: bool
    targets: tuple[Sdf.Path, ...]
    has_bind_material_as: bool
    bind_material_as: str | None
    instanceable: bool


@dataclass(frozen=True)
class _VisibilityState:
    """Saved visibility state for one imageable prim."""

    prim_path: str
    authored: bool
    visibility: object


@dataclass(frozen=True)
class _StageState:
    """Original USD state preserved across repeated samples."""

    dome_attribute_states: tuple[_AttributeState, ...]
    material_binding_states: tuple[_MaterialBindingState, ...]
    scene_visibility_states: tuple[_VisibilityState, ...]
    material_root_existed: bool
    material_child_paths: tuple[str, ...]
    scene_root_existed: bool
    scene_child_paths: tuple[str, ...]


class StageVisualDomainRandomizer:
    """Resample and restore visual-only effects on one USD stage.

    Scene geometry uses the default room coordinate convention in stage units;
    its x, y, and z values are authored directly without altering physical
    prims, camera calibration, or simulation material parameters.
    """

    def __init__(
        self,
        options: VisualRandomizationOptions,
        stage: Usd.Stage | None = None,
    ) -> None:
        """Bind a randomizer to a stage without changing it.

        Args:
            options: Visual effects and local asset profile to use.
            stage: Stage to edit, or the current stage when omitted.
        """
        options.validate()
        self.options = options
        self._stage = get_current_stage() if stage is None else stage
        self._catalog: DomainRandomizationLocalCatalog | None = None
        self._stage_state: _StageState | None = None
        self._last_indices: dict[str, int] = {}
        self._random = random.Random()

    def randomize(self) -> VisualRandomizationAssignments:
        """Apply one new sample for every selected visual effect.

        Returns:
            Selected HDRI, PBR material, and scene names. Unselected effects
            are returned as None.

        Raises:
            RuntimeError: If a selected stage prim or asset distribution is missing.
            ValueError: If a bundled manifest or lock is invalid.
        """
        self.options.validate()
        if not self.options.enabled or not self.options.has_enabled_effect():
            return VisualRandomizationAssignments()
        catalog = self._catalog
        if catalog is None:
            catalog = load_domain_randomization_catalog(self.options.asset_profile)
            self._catalog = catalog
        if self._stage_state is None:
            self._stage_state = self._snapshot_stage()

        dome_light = None
        table_material = None
        background_material = None
        scene_background = None
        if self.options.randomize_dome_light:
            dome_light = self._randomize_dome_light(catalog)
        if self.options.randomize_table_material:
            table_material = self._randomize_material(
                catalog, "table", _TABLE_PRIM_PATHS
            )
        if self.options.randomize_background_material:
            background_material = self._randomize_material(
                catalog, "background", _BACKGROUND_PRIM_PATHS
            )
        if self.options.randomize_scene_background:
            scene_background = self._randomize_scene_background(catalog)
        return VisualRandomizationAssignments(
            dome_light=dome_light,
            table_material=table_material,
            background_material=background_material,
            scene_background=scene_background,
        )

    def restore(self) -> None:
        """Restore the stage to its state before the first sample.

        Returns:
            None.
        """
        stage_state = self._stage_state
        if stage_state is None:
            return

        self._restore_dome_light(stage_state.dome_attribute_states)
        for state in stage_state.material_binding_states:
            prim = self._stage.GetPrimAtPath(state.prim_path)
            if not prim.IsValid():
                continue
            relationship = prim.GetRelationship(_MATERIAL_BINDING_RELATIONSHIP)
            if state.relationship_exists:
                relationship = prim.CreateRelationship(
                    _MATERIAL_BINDING_RELATIONSHIP, custom=False
                )
                relationship.SetTargets(list(state.targets))
                if state.has_bind_material_as and state.bind_material_as is not None:
                    relationship.SetMetadata(
                        _BIND_MATERIAL_AS_METADATA, state.bind_material_as
                    )
                elif relationship.HasAuthoredMetadata(_BIND_MATERIAL_AS_METADATA):
                    relationship.ClearMetadata(_BIND_MATERIAL_AS_METADATA)
            elif relationship.IsValid():
                prim.RemoveProperty(_MATERIAL_BINDING_RELATIONSHIP)
            if not prim.IsInstanceProxy():
                prim.SetInstanceable(state.instanceable)

        if not stage_state.material_root_existed:
            self._stage.RemovePrim(_MATERIAL_ROOT_PATH)
        else:
            material_root = self._stage.GetPrimAtPath(_MATERIAL_ROOT_PATH)
            original_material_paths = set(stage_state.material_child_paths)
            for child in material_root.GetChildren():
                if str(child.GetPath()) not in original_material_paths:
                    self._stage.RemovePrim(child.GetPath())
        if not stage_state.scene_root_existed:
            self._stage.RemovePrim(_SCENE_ROOT_PATH)
        else:
            scene_root = self._stage.GetPrimAtPath(_SCENE_ROOT_PATH)
            original_scene_paths = set(stage_state.scene_child_paths)
            for child in scene_root.GetChildren():
                if str(child.GetPath()) not in original_scene_paths:
                    self._stage.RemovePrim(child.GetPath())
            for state in stage_state.scene_visibility_states:
                prim = self._stage.GetPrimAtPath(state.prim_path)
                if not prim.IsValid():
                    continue
                attribute = UsdGeom.Imageable(prim).GetVisibilityAttr()
                if state.authored:
                    attribute.Set(state.visibility)
                else:
                    attribute.Clear()

        self._stage_state = None
        self._last_indices.clear()

    def _snapshot_stage(self) -> _StageState:
        """Capture every selected effect before its first stage mutation.

        Returns:
            Original attributes, bindings, visibility, and owned-root state.
        """
        dome_attribute_states: list[_AttributeState] = []
        material_root_paths: list[str] = []
        if self.options.randomize_dome_light:
            dome_path = self._required_prim_path("dome light", _DOME_LIGHT_PRIM_PATHS)
            dome_prim = self._stage.GetPrimAtPath(dome_path)
            dome_light = UsdLux.DomeLight(dome_prim)
            attribute_names = [
                dome_light.GetTextureFileAttr().GetName(),
                dome_light.GetIntensityAttr().GetName(),
                UsdGeom.Xformable(dome_prim).GetXformOpOrderAttr().GetName(),
            ]
            attribute_names.extend(
                attribute.GetName()
                for attribute in dome_prim.GetAttributes()
                if attribute.GetName().startswith("xformOp:")
            )
            for name in dict.fromkeys(attribute_names):
                attribute = dome_prim.GetAttribute(name)
                if attribute.IsValid():
                    dome_attribute_states.append(
                        _AttributeState(
                            prim_path=dome_path,
                            name=name,
                            authored=attribute.HasAuthoredValueOpinion(),
                            value=attribute.Get(),
                        )
                    )
        if self.options.randomize_table_material:
            material_root_paths.append(
                self._required_prim_path("table", _TABLE_PRIM_PATHS)
            )
        if self.options.randomize_background_material:
            material_root_paths.append(
                self._required_prim_path("background", _BACKGROUND_PRIM_PATHS)
            )

        material_binding_states: list[_MaterialBindingState] = []
        visited_paths: set[str] = set()
        for root_path in material_root_paths:
            root_prim = self._stage.GetPrimAtPath(root_path)
            for prim in Usd.PrimRange(root_prim):
                prim_path = str(prim.GetPath())
                if prim_path in visited_paths:
                    continue
                visited_paths.add(prim_path)
                relationship = prim.GetRelationship(_MATERIAL_BINDING_RELATIONSHIP)
                relationship_exists = relationship.IsValid()
                targets: tuple[Sdf.Path, ...] = ()
                has_bind_material_as = False
                bind_material_as = None
                if relationship_exists:
                    targets = tuple(relationship.GetTargets())
                    has_bind_material_as = relationship.HasAuthoredMetadata(
                        _BIND_MATERIAL_AS_METADATA
                    )
                    metadata = relationship.GetMetadata(_BIND_MATERIAL_AS_METADATA)
                    if metadata is not None:
                        bind_material_as = str(metadata)
                material_binding_states.append(
                    _MaterialBindingState(
                        prim_path=prim_path,
                        relationship_exists=relationship_exists,
                        targets=targets,
                        has_bind_material_as=has_bind_material_as,
                        bind_material_as=bind_material_as,
                        instanceable=prim.IsInstanceable(),
                    )
                )

        material_root = self._stage.GetPrimAtPath(_MATERIAL_ROOT_PATH)
        material_child_paths: tuple[str, ...] = ()
        if material_root.IsValid():
            material_child_paths = tuple(
                str(child.GetPath()) for child in material_root.GetChildren()
            )
        scene_visibility_states: list[_VisibilityState] = []
        scene_root = self._stage.GetPrimAtPath(_SCENE_ROOT_PATH)
        if self.options.randomize_scene_background and scene_root.IsValid():
            for prim in Usd.PrimRange(scene_root):
                visibility = UsdGeom.Imageable(prim).GetVisibilityAttr()
                scene_visibility_states.append(
                    _VisibilityState(
                        prim_path=str(prim.GetPath()),
                        authored=visibility.HasAuthoredValueOpinion(),
                        visibility=visibility.Get(),
                    )
                )

        return _StageState(
            dome_attribute_states=tuple(dome_attribute_states),
            material_binding_states=tuple(material_binding_states),
            scene_visibility_states=tuple(scene_visibility_states),
            material_root_existed=material_root.IsValid(),
            material_child_paths=material_child_paths,
            scene_root_existed=scene_root.IsValid(),
            scene_child_paths=(
                tuple(str(child.GetPath()) for child in scene_root.GetChildren())
                if scene_root.IsValid()
                else ()
            ),
        )

    def _required_prim_path(
        self, label: str, candidate_paths: tuple[str, ...]
    ) -> str:
        """Return the first existing required prim path.

        Args:
            label: Human-readable selected effect label.
            candidate_paths: Stage paths accepted for the effect.

        Returns:
            The first valid candidate path.

        Raises:
            RuntimeError: If none of the required prims exists.
        """
        for prim_path in candidate_paths:
            if self._stage.GetPrimAtPath(prim_path).IsValid():
                return prim_path
        raise RuntimeError(
            f"missing {label} prim; expected one of: {', '.join(candidate_paths)}"
        )

    def _sample_index(self, label: str, count: int) -> int:
        """Sample an index without repeating the immediately prior selection.

        Args:
            label: Selection category used to retain the prior index.
            count: Number of available candidates.

        Returns:
            A valid candidate index.

        Raises:
            RuntimeError: If no candidates are available.
        """
        if count == 0:
            raise RuntimeError(f"no visual randomization candidates for {label}")
        prior = self._last_indices.get(label)
        index = self._random.randrange(count)
        if count > 1 and index == prior:
            index = (index + self._random.randrange(1, count)) % count
        self._last_indices[label] = index
        return index

    def _randomize_dome_light(self, catalog: DomainRandomizationLocalCatalog) -> str:
        """Apply a locally bundled HDRI, intensity, and yaw to the dome light.

        Args:
            catalog: Resolved local asset catalog.

        Returns:
            Selected HDRI identifier.
        """
        dome_path = self._required_prim_path("dome light", _DOME_LIGHT_PRIM_PATHS)
        texture_path = catalog.hdris[
            self._sample_index("dome light", len(catalog.hdris))
        ]
        dome_light = UsdLux.DomeLight(self._stage.GetPrimAtPath(dome_path))
        dome_light.GetTextureFileAttr().Set(str(texture_path))
        dome_light.GetIntensityAttr().Set(self._random.uniform(800.0, 2000.0))
        xformable = UsdGeom.Xformable(dome_light.GetPrim())
        rotate_attribute = dome_light.GetPrim().GetAttribute("xformOp:rotateZ")
        yaw_degrees = math.degrees(self._random.uniform(-math.pi, math.pi))
        if rotate_attribute.IsValid():
            rotate_attribute.Set(yaw_degrees)
        else:
            xformable.AddRotateZOp().Set(yaw_degrees)
        return texture_path.stem

    def _randomize_material(
        self,
        catalog: DomainRandomizationLocalCatalog,
        label: str,
        candidate_paths: tuple[str, ...],
    ) -> str:
        """Bind one bundled PBR material beneath a selected visual prim.

        Args:
            catalog: Resolved local asset catalog.
            label: Selection category for assignments and sampling.
            candidate_paths: Stage roots accepted for the selected effect.

        Returns:
            Selected material identifier.
        """
        root_path = self._required_prim_path(label, candidate_paths)
        textures = catalog.materials[
            self._sample_index(label, len(catalog.materials))
        ]
        material_path = self._preview_material_path(textures)
        material = UsdShade.Material.Get(self._stage, Sdf.Path(material_path))
        if not material:
            raise RuntimeError(f"could not resolve generated material: {material_path}")
        self._bind_material_to_prim_tree(self._stage.GetPrimAtPath(root_path), material)
        return textures.asset_id

    def _preview_material_path(
        self, textures: DomainRandomizationMaterialTextures
    ) -> str:
        """Create or resolve one USD Preview Surface PBR material.

        Args:
            textures: Local diffuse, roughness, and normal texture paths.

        Returns:
            USD material path for the supplied texture set.
        """
        material_path = Sdf.Path(_MATERIAL_ROOT_PATH).AppendChild(textures.asset_id)
        existing = self._stage.GetPrimAtPath(material_path)
        if existing.IsValid():
            return str(material_path)
        self._stage.DefinePrim(_MATERIAL_ROOT_PATH, "Scope")
        material = UsdShade.Material.Define(self._stage, material_path)
        surface = UsdShade.Shader.Define(
            self._stage, material_path.AppendChild("Surface")
        )
        surface.CreateIdAttr("UsdPreviewSurface")
        primvar = UsdShade.Shader.Define(self._stage, material_path.AppendChild("UV"))
        primvar.CreateIdAttr("UsdPrimvarReader_float2")
        primvar.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
        uv_output = primvar.CreateOutput("result", Sdf.ValueTypeNames.Float2)

        diffuse = UsdShade.Shader.Define(
            self._stage, material_path.AppendChild("DiffuseTexture")
        )
        diffuse.CreateIdAttr("UsdUVTexture")
        diffuse.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(
            Sdf.AssetPath(str(textures.diffuse))
        )
        diffuse.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
        diffuse.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(uv_output)
        surface.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(
            diffuse.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
        )

        roughness = UsdShade.Shader.Define(
            self._stage, material_path.AppendChild("RoughnessTexture")
        )
        roughness.CreateIdAttr("UsdUVTexture")
        roughness.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(
            Sdf.AssetPath(str(textures.roughness))
        )
        roughness.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("raw")
        roughness.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(
            uv_output
        )
        surface.CreateInput("roughness", Sdf.ValueTypeNames.Float).ConnectToSource(
            roughness.CreateOutput("r", Sdf.ValueTypeNames.Float)
        )

        normal = UsdShade.Shader.Define(
            self._stage, material_path.AppendChild("NormalTexture")
        )
        normal.CreateIdAttr("UsdUVTexture")
        normal.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(
            Sdf.AssetPath(str(textures.normal))
        )
        normal.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("raw")
        normal.CreateInput("scale", Sdf.ValueTypeNames.Float4).Set(
            Gf.Vec4f(2.0, 2.0, 2.0, 1.0)
        )
        normal.CreateInput("bias", Sdf.ValueTypeNames.Float4).Set(
            Gf.Vec4f(-1.0, -1.0, -1.0, 0.0)
        )
        normal.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(uv_output)
        surface.CreateInput("normal", Sdf.ValueTypeNames.Normal3f).ConnectToSource(
            normal.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
        )
        material.CreateSurfaceOutput().ConnectToSource(
            surface.CreateOutput("surface", Sdf.ValueTypeNames.Token)
        )
        return str(material_path)

    def _bind_material_to_prim_tree(
        self, root_prim: Usd.Prim, material: UsdShade.Material
    ) -> None:
        """Bind one material to an imageable root and every descendant Gprim.

        Args:
            root_prim: Valid root prim receiving the material.
            material: Resolved USD material to bind.
        """
        if root_prim.IsInstanceable():
            root_prim.SetInstanceable(False)
        UsdShade.MaterialBindingAPI.Apply(root_prim).Bind(
            material, bindingStrength=UsdShade.Tokens.strongerThanDescendants
        )
        for prim in Usd.PrimRange(root_prim):
            if prim.IsInstanceable():
                prim.SetInstanceable(False)
            if not prim.IsInstanceProxy() and prim.IsA(UsdGeom.Gprim):
                UsdShade.MaterialBindingAPI.Apply(prim).Bind(
                    material, bindingStrength=UsdShade.Tokens.strongerThanDescendants
                )

    def _randomize_scene_background(
        self, catalog: DomainRandomizationLocalCatalog
    ) -> str:
        """Activate one generated visual scene without adding physical geometry.

        Args:
            catalog: Resolved local asset catalog.

        Returns:
            Selected scene identifier.
        """
        scene_index = self._sample_index("scene background", len(catalog.scenes))
        scene_name = catalog.scenes[scene_index]
        scene_path = f"{_SCENE_ROOT_PATH}/{scene_name}"
        self._stage.DefinePrim(_SCENE_ROOT_PATH, "Xform")
        if not self._stage.GetPrimAtPath(scene_path).IsValid():
            root = UsdGeom.Xform.Define(self._stage, scene_path).GetPrim()
            hue = (scene_index * 0.173) % 1.0
            wall_color = self._hsv_to_rgb(hue, 0.45, 0.8)
            accent_color = (1.0, 0.8, 0.05)
            accent_panel_scale = (2.0, 0.005, 1.4)
            if scene_name == "courtyard":
                accent_color = (0.05, 0.9, 1.0)
                accent_panel_scale = (2.6, 0.005, 1.8)
            neutral_color = self._hsv_to_rgb((hue + 0.08) % 1.0, 0.12, 0.32)
            wall = self._scene_material(scene_path, "Wall", wall_color, 0.75, 0.0)
            accent = self._scene_material(scene_path, "Accent", accent_color, 0.5, 1.0)
            neutral = self._scene_material(
                scene_path, "Neutral", neutral_color, 0.6, 0.0
            )
            self._scene_cube(
                f"{scene_path}/BackWall",
                (0.4, 0.35, -0.65),
                (2.6, 0.04, 0.75),
                wall,
            )
            self._scene_cube(
                f"{scene_path}/SideWall",
                (0.9, 0.25, -0.45),
                (0.12, 0.06, 0.8),
                neutral,
            )
            self._scene_cube(
                f"{scene_path}/AccentPanel",
                (0.3, 0.145, -0.8),
                accent_panel_scale,
                accent,
            )
            for prop_index in range(5 + scene_index % 6):
                column = prop_index % 2
                row = prop_index // 2
                height = 0.12 + 0.07 * ((prop_index + scene_index) % 4)
                self._scene_cube(
                    f"{scene_path}/Prop_{prop_index}",
                    (
                        -0.7 if column == 0 else 0.7,
                        0.28,
                        -0.7 + row * 0.24,
                    ),
                    (
                        1.0
                        if prop_index == 0
                        else 0.35 + 0.08 * (scene_index % 6),
                        0.1,
                        0.6 if prop_index == 0 else height * 2.0,
                    ),
                    accent if prop_index % 2 == 0 else neutral,
                )
            UsdGeom.Imageable(root).MakeInvisible()
        for child in self._stage.GetPrimAtPath(_SCENE_ROOT_PATH).GetChildren():
            imageable = UsdGeom.Imageable(child)
            if str(child.GetPath()) == scene_path:
                imageable.MakeVisible()
            else:
                imageable.MakeInvisible()
        return scene_name

    def _scene_material(
        self,
        root_path: str,
        name: str,
        color: tuple[float, float, float],
        roughness: float,
        emissive_strength: float,
    ) -> UsdShade.Material:
        """Create one solid USD Preview Surface material for scene geometry.

        Args:
            root_path: Scene root receiving the material.
            name: Material name relative to the scene root.
            color: Linear RGB diffuse color in [0, 1].
            roughness: Surface roughness in [0, 1].
            emissive_strength: Multiplier for the linear RGB emissive color.

        Returns:
            Defined USD material.
        """
        material_path = f"{root_path}/Looks/{name}"
        material = UsdShade.Material.Define(self._stage, material_path)
        shader = UsdShade.Shader.Define(self._stage, f"{material_path}/Surface")
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(
            Gf.Vec3f(*color)
        )
        shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
        shader.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(
            Gf.Vec3f(*(component * emissive_strength for component in color))
        )
        material.CreateSurfaceOutput().ConnectToSource(
            shader.CreateOutput("surface", Sdf.ValueTypeNames.Token)
        )
        return material

    def _scene_cube(
        self,
        path: str,
        translate: tuple[float, float, float],
        scale: tuple[float, float, float],
        material: UsdShade.Material,
    ) -> None:
        """Create one visual-only cube in stage units and bind a material.

        Args:
            path: Absolute USD prim path for the cube.
            translate: X, Y, Z translation in stage units.
            scale: X, Y, Z scale in stage units.
            material: USD material bound to the cube.
        """
        cube = UsdGeom.Cube.Define(self._stage, path)
        cube.CreateSizeAttr(1.0)
        xformable = UsdGeom.Xformable(cube.GetPrim())
        xformable.ClearXformOpOrder()
        xformable.AddTranslateOp().Set(Gf.Vec3d(*translate))
        xformable.AddScaleOp().Set(Gf.Vec3f(*scale))
        UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(material)

    def _hsv_to_rgb(
        self, hue: float, saturation: float, value: float
    ) -> tuple[float, float, float]:
        """Convert HSV values in [0, 1] to linear RGB components.

        Args:
            hue: Hue in [0, 1].
            saturation: Saturation in [0, 1].
            value: Value in [0, 1].

        Returns:
            Red, green, and blue components in [0, 1].
        """
        sector = int(hue * 6.0) % 6
        fraction = hue * 6.0 - math.floor(hue * 6.0)
        low = value * (1.0 - saturation)
        descending = value * (1.0 - fraction * saturation)
        ascending = value * (1.0 - (1.0 - fraction) * saturation)
        if sector == 0:
            return value, ascending, low
        if sector == 1:
            return descending, value, low
        if sector == 2:
            return low, value, ascending
        if sector == 3:
            return low, descending, value
        if sector == 4:
            return ascending, low, value
        return value, low, descending

    def _restore_dome_light(
        self, attribute_states: tuple[_AttributeState, ...]
    ) -> None:
        """Restore the dome attributes captured before the first sample.

        Args:
            attribute_states: Saved attributes for the selected dome-light prim.
        """
        if not attribute_states:
            return
        prim_path = attribute_states[0].prim_path
        prim = self._stage.GetPrimAtPath(prim_path)
        if not prim.IsValid():
            return
        saved_names = {state.name for state in attribute_states}
        for attribute in prim.GetAttributes():
            name = attribute.GetName()
            if (name == "xformOpOrder" or name.startswith("xformOp:")) and (
                name not in saved_names
            ):
                prim.RemoveProperty(name)
        for state in attribute_states:
            attribute = prim.GetAttribute(state.name)
            if not attribute.IsValid():
                continue
            if state.authored:
                attribute.Set(state.value)
            else:
                attribute.Clear()
