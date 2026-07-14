"""USD path conventions for environments."""


def get_env_path(env_id: int) -> str:
    """Return the canonical USD root path for an environment ID.

    Args:
        env_id: A nonnegative environment ID or ``-1`` for the root environment.

    Returns:
        ``/World`` for the root environment, otherwise its canonical child path.

    Raises:
        ValueError: If ``env_id`` is a negative non-root environment ID.
    """
    if env_id < -1:
        raise ValueError("Non-root environment IDs must be nonnegative")
    return "/World" if env_id == -1 else f"/World/envs/env_{env_id}"
