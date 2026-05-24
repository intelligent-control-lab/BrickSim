"""Shared pytest support."""

# ruff: noqa: E402, I001

import os
import sys

import pytest
from isaaclab.app import AppLauncher

pytest_exitstatus = 0

isaacsim_app = AppLauncher({"headless": True}).app


@pytest.hookimpl(trylast=True)
def pytest_sessionfinish(
    session: pytest.Session,
    exitstatus: int | pytest.ExitCode,
) -> None:
    """Record pytest's final status before interpreter shutdown.

    Args:
        session: Completed pytest session.
        exitstatus: Final pytest exit status.

    Returns:
        None.
    """
    global pytest_exitstatus

    pytest_exitstatus = int(exitstatus)


@pytest.hookimpl(trylast=True)
def pytest_unconfigure(config: pytest.Config) -> None:
    """Bypass Kit's atexit shutdown when pytest is already failing.

    Args:
        config: Pytest configuration for the completed run.

    Returns:
        None.
    """
    if pytest_exitstatus == 0:
        return

    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(pytest_exitstatus)


import bricksim  # noqa: E402, F401
