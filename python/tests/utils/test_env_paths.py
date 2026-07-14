"""Tests for canonical environment USD paths."""

import pytest

from bricksim.utils.env_paths import get_env_path


def test_get_env_path_uses_canonical_environment_paths():
    """The root sentinel and nonnegative IDs should use native path conventions."""
    assert get_env_path(-1) == "/World"
    assert get_env_path(0) == "/World/envs/env_0"
    assert get_env_path(7) == "/World/envs/env_7"


def test_get_env_path_rejects_negative_non_root_id():
    """Only the root-environment sentinel may be negative."""
    with pytest.raises(
        ValueError, match="Non-root environment IDs must be nonnegative"
    ):
        get_env_path(-2)
