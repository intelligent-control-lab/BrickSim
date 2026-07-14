export module bricksim.utils.usd_envs;

import std;
import bricksim.core.env_capabilities;
import bricksim.utils.strings;
import bricksim.vendor;

namespace bricksim {

export const pxr::SdfPath WorldPath("/World");
export const pxr::SdfPath EnvRootsPath("/World/envs");

export pxr::SdfPath path_for_env(EnvId env_id) {
	if (env_id == RootEnvId) {
		return WorldPath;
	}
	if (env_id < 0) {
		throw std::invalid_argument(
		    "Non-root environment IDs must be nonnegative");
	}
	return EnvRootsPath.AppendChild(
	    pxr::TfToken(std::format("env_{}", env_id)));
}

// Returns the exact environment containing a path. `EnvRootsPath` is reserved:
// only canonical `path_for_env(EnvId)` child subtrees belong to an environment.
export std::optional<EnvId> env_id_from_path(const pxr::SdfPath &path) {
	pxr::SdfPath p = path.GetPrimPath();
	if (!p.HasPrefix(WorldPath)) {
		return std::nullopt;
	}
	if (!p.HasPrefix(EnvRootsPath)) {
		return RootEnvId;
	}
	if (p == EnvRootsPath) {
		return std::nullopt;
	}

	const std::size_t env_path_depth = EnvRootsPath.GetPathElementCount() + 1;
	while (p.GetPathElementCount() > env_path_depth) {
		p = p.GetParentPath();
	}

	std::string_view suffix = p.GetName();
	if (!eat_prefix(suffix, "env_") ||
	    (suffix.size() > 1 && suffix.front() == '0')) {
		return std::nullopt;
	}

	std::optional<EnvId> env_id = parse_int<EnvId>(suffix);
	if (!env_id || *env_id < 0) {
		return std::nullopt;
	}
	return env_id;
}

} // namespace bricksim
