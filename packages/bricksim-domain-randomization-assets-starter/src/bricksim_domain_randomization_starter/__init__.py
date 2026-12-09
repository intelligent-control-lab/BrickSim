"""Starter visual domain-randomization asset distribution."""

from pathlib import Path


def bundled_asset_root() -> Path:
    """Return the installed root directory for starter assets.

    Returns:
        Absolute-or-relative package data path containing the asset lock and
        manifest.
    """
    return Path(__file__).parent / "assets" / "domain_randomization"


def bundled_manifest_path() -> Path:
    """Return the installed starter manifest path.

    Returns:
        Package data path for the starter asset manifest.
    """
    return bundled_asset_root() / "manifest.json"
