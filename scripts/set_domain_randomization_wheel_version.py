#!/usr/bin/env python3
"""Inject one release version into all domain-randomization wheel projects."""

import argparse
import re
from pathlib import Path


def replace_single_line(path: Path, expression: str, replacement: str) -> None:
    """Replace exactly one metadata line in a project configuration file.

    Args:
        path: Configuration file to update.
        expression: Multiline regular expression matching the whole target line.
        replacement: Replacement line without a trailing newline.

    Returns:
        None.

    Raises:
        RuntimeError: If the expression does not match exactly once.
    """
    contents = path.read_text(encoding="utf-8")
    updated_contents, count = re.subn(
        expression,
        replacement,
        contents,
        flags=re.MULTILINE,
    )
    if count != 1:
        raise RuntimeError(f"expected one version entry in {path}, found {count}")
    path.write_text(updated_contents, encoding="utf-8")


def main() -> None:
    """Apply one CI-calculated version to runtime and asset wheel metadata.

    Args:
        None.

    Returns:
        None.

    Raises:
        RuntimeError: If the supplied version is not the approved development
            release format.
    """
    parser = argparse.ArgumentParser()
    parser.add_argument("version")
    arguments = parser.parse_args()
    version = arguments.version
    if re.fullmatch(r"0\.1\.0\.dev[1-9][0-9]*\+g[0-9a-f]{7,40}", version) is None:
        raise RuntimeError(f"invalid wheel version: {version}")

    repository_root = Path(__file__).resolve().parents[1]
    runtime_project = repository_root / "python" / "pyproject.toml"
    starter_project = (
        repository_root
        / "packages"
        / "bricksim-domain-randomization-assets-starter"
        / "pyproject.toml"
    )
    expanded_project = (
        repository_root
        / "packages"
        / "bricksim-domain-randomization-assets-expanded"
        / "pyproject.toml"
    )
    replace_single_line(
        runtime_project,
        r'^version = "[^"]+"$',
        f'version = "{version}"',
    )
    replace_single_line(
        starter_project,
        r'^version = "[^"]+"$',
        f'version = "{version}"',
    )
    replace_single_line(
        expanded_project,
        r'^version = "[^"]+"$',
        f'version = "{version}"',
    )
    replace_single_line(
        runtime_project,
        r'^    "bricksim-domain-randomization-assets-starter==[^"]+",$',
        f'    "bricksim-domain-randomization-assets-starter=={version}",',
    )
    replace_single_line(
        runtime_project,
        r'^    "bricksim-domain-randomization-assets-expanded==[^"]+",$',
        f'    "bricksim-domain-randomization-assets-expanded=={version}",',
    )


if __name__ == "__main__":
    main()
