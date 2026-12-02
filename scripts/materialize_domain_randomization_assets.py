#!/usr/bin/env python3
"""Materialize locked domain-randomization assets with SHA-256 verification."""

import argparse
import json
from collections.abc import Mapping
from hashlib import sha256
from pathlib import Path
from urllib.parse import urlparse
from urllib.request import urlopen


def main() -> None:
    """Download missing locked asset files for one or both asset packages.

    Args:
        None.

    Returns:
        None.

    Raises:
        RuntimeError: If a lockfile entry or downloaded file is invalid.
    """
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--package",
        action="append",
        choices=("starter", "expanded"),
        required=True,
    )
    arguments = parser.parse_args()
    repository_root = Path(__file__).resolve().parents[1]
    package_roots = {
        "starter": repository_root
        / "packages"
        / "bricksim-domain-randomization-assets-starter"
        / "src"
        / "bricksim_domain_randomization_starter"
        / "assets"
        / "domain_randomization",
        "expanded": repository_root
        / "packages"
        / "bricksim-domain-randomization-assets-expanded"
        / "src"
        / "bricksim_domain_randomization_expanded"
        / "assets"
        / "domain_randomization",
    }

    for package_name in dict.fromkeys(arguments.package):
        asset_root = package_roots[package_name]
        verified_count = 0
        downloaded_count = 0
        raw_lock: object = json.loads(
            (asset_root / "asset_lock.json").read_text(encoding="utf-8")
        )
        if not isinstance(raw_lock, dict) or raw_lock.get("schema_version") != 1:
            raise RuntimeError(
                f"invalid asset lockfile: {asset_root / 'asset_lock.json'}"
            )
        raw_files: object = raw_lock.get("files")
        if not isinstance(raw_files, Mapping):
            raise RuntimeError(
                f"invalid asset lock entries: {asset_root / 'asset_lock.json'}"
            )

        for asset_key, raw_entry in sorted(raw_files.items()):
            if not isinstance(asset_key, str) or not isinstance(raw_entry, Mapping):
                raise RuntimeError(f"invalid asset lock entry: {asset_key}")
            entry_values: dict[str, object] = {}
            for entry_key, entry_value in raw_entry.items():
                if not isinstance(entry_key, str):
                    raise RuntimeError(f"invalid asset lock entry: {asset_key}")
                entry_values[entry_key] = entry_value
            relative_path: object = entry_values.get("path")
            source_url: object = entry_values.get("url")
            expected_digest: object = entry_values.get("sha256")
            expected_size: object = entry_values.get("size")
            if (
                not isinstance(relative_path, str)
                or not isinstance(source_url, str)
                or not isinstance(expected_digest, str)
                or not isinstance(expected_size, int)
            ):
                raise RuntimeError(f"invalid asset lock entry: {asset_key}")
            relative = Path(relative_path)
            if relative.is_absolute() or ".." in relative.parts:
                raise RuntimeError(f"asset lock path escapes package: {asset_key}")
            parsed_url = urlparse(source_url)
            if parsed_url.scheme != "https" or not parsed_url.netloc:
                raise RuntimeError(f"asset lock URL is not HTTPS: {asset_key}")
            destination = asset_root / relative
            actual_digest = sha256()
            actual_size = 0
            if destination.is_file():
                with destination.open("rb") as existing_file:
                    for chunk in iter(lambda: existing_file.read(1024 * 1024), b""):
                        actual_digest.update(chunk)
                        actual_size += len(chunk)
                if (
                    actual_digest.hexdigest() == expected_digest
                    and actual_size == expected_size
                ):
                    verified_count += 1
                    continue

            destination.parent.mkdir(parents=True, exist_ok=True)
            temporary_path = destination.with_name(f".{destination.name}.download")
            if temporary_path.exists():
                raise RuntimeError(
                    f"incomplete asset download remains: {temporary_path}"
                )
            actual_digest = sha256()
            actual_size = 0
            with urlopen(source_url, timeout=60) as response:
                with temporary_path.open("xb") as downloaded_file:
                    for chunk in iter(lambda: response.read(1024 * 1024), b""):
                        downloaded_file.write(chunk)
                        actual_digest.update(chunk)
                        actual_size += len(chunk)
            if (
                actual_digest.hexdigest() != expected_digest
                or actual_size != expected_size
            ):
                temporary_path.unlink()
                raise RuntimeError(f"asset download verification failed: {asset_key}")
            temporary_path.replace(destination)
            downloaded_count += 1
        print(
            f"{package_name}: verified={verified_count} downloaded={downloaded_count}"
        )


if __name__ == "__main__":
    main()
