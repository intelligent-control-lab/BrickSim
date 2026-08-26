"""Resolve and verify installed visual domain-randomization assets."""

import json
from dataclasses import dataclass
from hashlib import sha256
from importlib import import_module
from pathlib import Path
from typing import Protocol, runtime_checkable

_STARTER_PACKAGE = "bricksim_domain_randomization_starter"
_EXPANDED_PACKAGE = "bricksim_domain_randomization_expanded"
_PROFILE_NAMES = ("starter", "expanded")
_PACKAGE_INDEX = "https://dl.cloudsmith.io/public/bricksim/bricksim/python/simple/"


@runtime_checkable
class DomainRandomizationAssetPackage(Protocol):
    """Asset distribution functions required by the runtime resolver.

    Methods:
        bundled_asset_root: Return the installed asset payload directory.
        bundled_manifest_path: Return the installed asset manifest path.
    """

    def bundled_asset_root(self) -> Path:
        """Return the installed asset payload directory.

        Args:
            None.

        Returns:
            Directory containing the asset lockfile and manifest.
        """
        ...

    def bundled_manifest_path(self) -> Path:
        """Return the installed asset manifest path.

        Args:
            None.

        Returns:
            Path of the asset manifest.
        """
        ...


@dataclass(frozen=True)
class DomainRandomizationAssetProfile:
    """Named HDRI, PBR-material, and scene collections.

    Attributes:
        name: Canonical profile name.
        hdris: HDRI asset identifiers.
        materials: PBR material identifiers.
        scenes: Visual scene identifiers.
    """

    name: str
    hdris: tuple[str, ...]
    materials: tuple[str, ...]
    scenes: tuple[str, ...]


@dataclass(frozen=True)
class DomainRandomizationMaterialTextures:
    """Local PBR texture paths for one material.

    Attributes:
        asset_id: Canonical material identifier.
        diffuse: Diffuse-color texture path.
        roughness: Roughness texture path.
        normal: Tangent-space normal texture path.
    """

    asset_id: str
    diffuse: Path
    roughness: Path
    normal: Path


@dataclass(frozen=True)
class DomainRandomizationLocalCatalog:
    """Resolved local files and scene identifiers for one profile.

    Attributes:
        profile_name: Canonical selected profile name.
        hdris: Absolute HDRI paths.
        materials: Resolved PBR texture triplets.
        scenes: Visual scene identifiers.
    """

    profile_name: str
    hdris: tuple[Path, ...]
    materials: tuple[DomainRandomizationMaterialTextures, ...]
    scenes: tuple[str, ...]


def _import_asset_package(package_name: str) -> tuple[Path, Path] | None:
    """Return package data paths when one asset distribution is installed.

    Args:
        package_name: Import name for an asset distribution.

    Returns:
        Asset-root and manifest paths, or None when the named distribution is
        not installed.

    Raises:
        RuntimeError: If an installed distribution does not expose valid paths.
    """
    try:
        module = import_module(package_name)
    except ModuleNotFoundError as exception:
        if exception.name == package_name:
            return None
        raise
    if not isinstance(module, DomainRandomizationAssetPackage):
        raise RuntimeError(f"invalid visual asset distribution: {package_name}")
    asset_root = module.bundled_asset_root()
    manifest_path = module.bundled_manifest_path()
    return asset_root, manifest_path


def _resolve_asset_paths(profile_name: str) -> tuple[Path, Path]:
    """Resolve the installed distribution compatible with one profile.

    Args:
        profile_name: Requested profile name.

    Returns:
        Asset-root and manifest paths for the compatible distribution.

    Raises:
        RuntimeError: If no compatible distribution is installed.
        ValueError: If the profile name is unsupported.
    """
    if profile_name not in _PROFILE_NAMES:
        raise ValueError(
            f"unsupported domain-randomization asset profile: {profile_name}"
        )
    expanded_paths = _import_asset_package(_EXPANDED_PACKAGE)
    if expanded_paths is not None:
        return expanded_paths
    starter_paths = _import_asset_package(_STARTER_PACKAGE)
    if profile_name == "starter" and starter_paths is not None:
        return starter_paths
    if starter_paths is not None:
        raise RuntimeError(
            "expanded visual domain-randomization assets are required; run "
            '`uv pip install "bricksim[domain-randomization-expanded]" '
            f"--index {_PACKAGE_INDEX}`"
        )
    raise RuntimeError(
        "visual domain-randomization assets are not installed; run "
        '`uv pip install "bricksim[domain-randomization-starter]" '
        f"--index {_PACKAGE_INDEX}` or "
        '`uv pip install "bricksim[domain-randomization-expanded]" '
        f"--index {_PACKAGE_INDEX}`"
    )


def _load_profile(
    manifest_path: Path, profile_name: str
) -> DomainRandomizationAssetProfile:
    """Load and validate one asset profile from a package manifest.

    Args:
        manifest_path: JSON manifest path supplied by an asset distribution.
        profile_name: Requested profile name.

    Returns:
        Validated immutable profile membership.

    Raises:
        ValueError: If the manifest does not define a valid requested profile.
    """
    raw_manifest: object = json.loads(manifest_path.read_text(encoding="utf-8"))
    if not isinstance(raw_manifest, dict) or raw_manifest.get("schema_version") != 1:
        raise ValueError(f"invalid visual asset manifest: {manifest_path}")
    raw_profiles: object = raw_manifest.get("profiles")
    if not isinstance(raw_profiles, dict):
        raise ValueError(f"invalid visual asset profiles: {manifest_path}")
    raw_profile: object = raw_profiles.get(profile_name)
    if not isinstance(raw_profile, dict):
        raise ValueError(
            "asset distribution does not provide "
            f"'{profile_name}' profile: {manifest_path}"
        )
    raw_hdris: object = raw_profile.get("hdris")
    raw_materials: object = raw_profile.get("materials")
    raw_scenes: object = raw_profile.get("scenes")
    if (
        not isinstance(raw_hdris, list)
        or not isinstance(raw_materials, list)
        or not isinstance(raw_scenes, list)
    ):
        raise ValueError(f"invalid '{profile_name}' asset profile: {manifest_path}")
    if not all(
        values and all(isinstance(value, str) and value for value in values)
        for values in (raw_hdris, raw_materials, raw_scenes)
    ):
        raise ValueError(f"invalid '{profile_name}' asset profile: {manifest_path}")
    hdris = tuple(value for value in raw_hdris if isinstance(value, str))
    materials = tuple(value for value in raw_materials if isinstance(value, str))
    scenes = tuple(value for value in raw_scenes if isinstance(value, str))
    if any(len(values) != len(set(values)) for values in (hdris, materials, scenes)):
        raise ValueError(
            f"duplicate assets in '{profile_name}' profile: {manifest_path}"
        )
    return DomainRandomizationAssetProfile(profile_name, hdris, materials, scenes)


def _load_locked_paths(asset_root: Path) -> dict[str, tuple[Path, str]]:
    """Load and validate locked asset paths from one package root.

    Args:
        asset_root: Directory containing `asset_lock.json`.

    Returns:
        Mapping from asset key to local path and SHA-256 digest.

    Raises:
        FileNotFoundError: If a locked file does not exist.
        ValueError: If the lockfile is malformed.
    """
    lock_path = asset_root / "asset_lock.json"
    raw_lock: object = json.loads(lock_path.read_text(encoding="utf-8"))
    if not isinstance(raw_lock, dict) or raw_lock.get("schema_version") != 1:
        raise ValueError(f"invalid visual asset lockfile: {lock_path}")
    raw_files: object = raw_lock.get("files")
    if not isinstance(raw_files, dict):
        raise ValueError(f"invalid visual asset lock entries: {lock_path}")
    locked_paths: dict[str, tuple[Path, str]] = {}
    for asset_key, raw_file in raw_files.items():
        if not isinstance(asset_key, str) or not isinstance(raw_file, dict):
            raise ValueError(f"invalid visual asset lock entry: {lock_path}")
        relative_path: object = raw_file.get("path")
        digest: object = raw_file.get("sha256")
        if not isinstance(relative_path, str) or not isinstance(digest, str):
            raise ValueError(f"invalid visual asset lock entry: {lock_path}")
        path = asset_root / relative_path
        if not path.is_file():
            raise FileNotFoundError(path)
        locked_paths[asset_key] = path.resolve(), digest
    return locked_paths


def _required_asset_keys(profile: DomainRandomizationAssetProfile) -> set[str]:
    """Return lock keys required to resolve one profile.

    Args:
        profile: Validated profile membership.

    Returns:
        Every HDRI and PBR texture key used by the profile.
    """
    keys = {f"hdri:{asset_id}" for asset_id in profile.hdris}
    keys.update(
        f"material:{asset_id}:{component}"
        for asset_id in profile.materials
        for component in ("diffuse", "roughness", "normal")
    )
    return keys


def load_domain_randomization_catalog(
    profile_name: str,
) -> DomainRandomizationLocalCatalog:
    """Resolve the installed local asset catalog for a requested profile.

    Args:
        profile_name: `starter` or `expanded`.

    Returns:
        Absolute HDRI and texture paths with the selected scene identifiers.

    Raises:
        RuntimeError: If no compatible package is installed.
        ValueError: If the package manifest or lock is invalid.
    """
    asset_root, manifest_path = _resolve_asset_paths(profile_name)
    profile = _load_profile(manifest_path, profile_name)
    locked_paths = _load_locked_paths(asset_root)
    required_keys = _required_asset_keys(profile)
    missing_keys = required_keys - locked_paths.keys()
    if missing_keys:
        raise ValueError(
            f"asset lock is missing '{sorted(missing_keys)[0]}' for '{profile_name}'"
        )
    return DomainRandomizationLocalCatalog(
        profile_name=profile.name,
        hdris=tuple(locked_paths[f"hdri:{asset_id}"][0] for asset_id in profile.hdris),
        materials=tuple(
            DomainRandomizationMaterialTextures(
                asset_id=asset_id,
                diffuse=locked_paths[f"material:{asset_id}:diffuse"][0],
                roughness=locked_paths[f"material:{asset_id}:roughness"][0],
                normal=locked_paths[f"material:{asset_id}:normal"][0],
            )
            for asset_id in profile.materials
        ),
        scenes=profile.scenes,
    )


def verify_domain_randomization_assets(profile_name: str) -> int:
    """Verify the SHA-256 digests required by one installed profile.

    Args:
        profile_name: `starter` or `expanded`.

    Returns:
        Number of verified HDRI and PBR texture files.

    Raises:
        RuntimeError: If an installed asset differs from its lockfile digest.
    """
    asset_root, manifest_path = _resolve_asset_paths(profile_name)
    profile = _load_profile(manifest_path, profile_name)
    locked_paths = _load_locked_paths(asset_root)
    required_keys = _required_asset_keys(profile)
    for asset_key in sorted(required_keys):
        path, expected_digest = locked_paths[asset_key]
        digest = sha256(path.read_bytes()).hexdigest()
        if digest != expected_digest:
            raise RuntimeError(f"SHA-256 mismatch: {path}")
    return len(required_keys)
