export module bricksim.arrangement.workspace;

import std;
import bricksim.arrangement.layout;
import bricksim.core.env_capabilities;
import bricksim.core.topology_types;
import bricksim.core.pose_capabilities;
import bricksim.usd.tokens;
import bricksim.usd.env_paths;
import bricksim.utils.metric_system;
import bricksim.utils.conversions;
import bricksim.utils.bbox;
import bricksim.utils.concepts;
import bricksim.vendor;

namespace bricksim {

// Project USD obstacle prim bounds into SI-metres XY regions. The first valid
// obstacle path inside an environment establishes the EnvLocal frame; invalid
// paths, paths outside an environment, and later paths in other environments
// are skipped. Only bounds intersecting the inclusive vertical interval from
// table_region.z to table_region.z + clearance_height are returned; a negative
// height reverses that interval.
export std::vector<BBox2d>
compute_regions_to_avoid(const pxr::UsdStageRefPtr &stage,
                         const TableRect &table_region, double clearance_height,
                         range_of<pxr::SdfPath> auto &&obstacle_paths) {
	MetricSystem metrics{stage};

	double z_band_min = table_region.z;
	double z_band_max = table_region.z + clearance_height;
	if (z_band_min > z_band_max) {
		// Negative clearance
		std::swap(z_band_min, z_band_max);
	}

	// Configure a bbox cache for the env, using common purposes.
	pxr::TfTokenVector purposes;
	purposes.push_back(pxr::UsdGeomTokens->default_);
	purposes.push_back(pxr::UsdGeomTokens->render);
	purposes.push_back(pxr::UsdGeomTokens->proxy);
	purposes.push_back(pxr::UsdGeomTokens->guide);
	pxr::UsdGeomBBoxCache bbox_cache(pxr::UsdTimeCode::Default(), purposes,
	                                 /*useExtentsHint=*/true);

	std::vector<BBox2d> zones;

	std::optional<EnvId> env_id;
	pxr::UsdPrim env_prim;

	for (const pxr::SdfPath &path : obstacle_paths) {
		pxr::UsdPrim prim = stage->GetPrimAtPath(path);
		if (!prim.IsValid()) {
			continue;
		}

		// The first usable obstacle selects the EnvLocal frame for all output.
		auto e = env_id_from_path(path);
		if (!e) {
			continue;
		}
		if (env_id) {
			if (*e != *env_id) {
				continue;
			}
		} else {
			env_id = *e;
			pxr::SdfPath env_path = path_for_env(*env_id);
			env_prim = stage->GetPrimAtPath(env_path);
			if (!env_prim.IsValid()) {
				throw std::runtime_error(
				    std::format("compute_avoid_zones: env prim {} not found",
				                env_path.GetText()));
			}
		}

		// Compute the obstacle bound in the selected EnvLocal frame. USD returns
		// stage units here; convert both corners to SI metres before filtering.
		pxr::GfBBox3d bbox_stage =
		    bbox_cache.ComputeRelativeBound(prim, env_prim);
		pxr::GfRange3d range_stage = bbox_stage.ComputeAlignedRange();
		if (range_stage.IsEmpty()) {
			continue;
		}

		auto bbox_min = metrics.to_m(as<Eigen::Vector3d>(range_stage.GetMin()));
		auto bbox_max = metrics.to_m(as<Eigen::Vector3d>(range_stage.GetMax()));

		double bbox_z_min = bbox_min.z();
		double bbox_z_max = bbox_max.z();
		if (bbox_z_max < z_band_min || bbox_z_min > z_band_max) {
			// No overlap with the table's vertical clearance band.
			continue;
		}

		zones.push_back({
		    .min = bbox_min.head<2>(),
		    .max = bbox_max.head<2>(),
		});
	}

	return zones;
}

export struct WorkspaceConfig {
	// Resolved snapshot in SI metres in the workspace's EnvLocal frame.
	// Environment identity and unresolved USD obstacle paths are not retained;
	// later stage edits do not update this value.
	ArrangeConfig arrange_config{};
	std::vector<BBox2d> obstacle_regions;

	// Resolve the workspace-aligned bound, packing attributes, and USD obstacle
	// targets at the current default time. Returns nullopt for an invalid prim,
	// a prim outside a canonical environment, a missing environment prim, or an
	// empty workspace bound.
	static std::optional<WorkspaceConfig> from_prim(const pxr::UsdPrim &prim) {
		if (!prim.IsValid()) {
			return std::nullopt;
		}
		pxr::SdfPath prim_path = prim.GetPath();
		std::optional<EnvId> env_id = env_id_from_path(prim_path);
		if (!env_id) {
			return std::nullopt;
		}
		pxr::UsdPrim env_prim =
		    prim.GetStage()->GetPrimAtPath(path_for_env(*env_id));
		if (!env_prim.IsValid()) {
			return std::nullopt;
		}
		MetricSystem metrics{prim.GetStage()};

		pxr::TfTokenVector purposes;
		purposes.push_back(pxr::UsdGeomTokens->default_);
		purposes.push_back(pxr::UsdGeomTokens->render);
		purposes.push_back(pxr::UsdGeomTokens->proxy);
		purposes.push_back(pxr::UsdGeomTokens->guide);
		pxr::UsdGeomBBoxCache bbox_cache(pxr::UsdTimeCode::Default(), purposes,
		                                 /*useExtentsHint=*/true);
		// Compute in stage units relative to the environment, align the result
		// to EnvLocal axes, then convert it to SI metres.
		pxr::GfBBox3d bbox_stage =
		    bbox_cache.ComputeRelativeBound(prim, env_prim);
		pxr::GfRange3d range_stage = bbox_stage.ComputeAlignedRange();
		if (range_stage.IsEmpty()) {
			return std::nullopt;
		}

		const Eigen::Vector3d bbox_min =
		    metrics.to_m(as<Eigen::Vector3d>(range_stage.GetMin()));
		const Eigen::Vector3d bbox_max =
		    metrics.to_m(as<Eigen::Vector3d>(range_stage.GetMax()));

		WorkspaceConfig result;
		result.arrange_config.region = {
		    .x_min = bbox_min.x(),
		    .y_min = bbox_min.y(),
		    .x_max = bbox_max.x(),
		    .y_max = bbox_max.y(),
		    .z = bbox_min.z(),
		};

		prim.GetAttribute(LegoTokens->LegoWorkspaceClearance)
		    .Get(&result.arrange_config.clearance_xy);
		prim.GetAttribute(LegoTokens->LegoWorkspaceGridResolution)
		    .Get(&result.arrange_config.grid_resolution);
		prim.GetAttribute(LegoTokens->LegoWorkspaceAllowRotation)
		    .Get(&result.arrange_config.allow_rotation);

		pxr::SdfPathVector obstacle_paths;
		prim.GetRelationship(LegoTokens->LegoWorkspaceObstacles)
		    .GetTargets(&obstacle_paths);
		for (pxr::SdfPath &path : obstacle_paths) {
			path = path.MakeAbsolutePath(prim_path);
		}
		// Keep projection in the workspace's EnvLocal frame. Relationship
		// targets outside that exact environment cannot describe compatible
		// coordinates and are ignored.
		std::erase_if(obstacle_paths, [&](const pxr::SdfPath &path) {
			return env_id_from_path(path) != env_id;
		});
		// The workspace's full Z extent defines which USD obstacle bounds can
		// interfere with parts placed on its lower surface.
		result.obstacle_regions = compute_regions_to_avoid(
		    prim.GetStage(), result.arrange_config.region,
		    bbox_max.z() - bbox_min.z(), obstacle_paths);
		return result;
	}

	// The caller supplies topology-part obstacle policy explicitly. Part poses,
	// selections, and this snapshot must share the workspace's EnvLocal frame.
	// Stored USD-derived obstacle regions are applied automatically.
	template <class V>
	    requires PoseReadCapability<V> && PoseWriteCapability<V>
	ArrangeResult arrange_parts(V &view,
	                            StructuresRangeFor<V> auto &&structures,
	                            range_of<PartId> auto &&obstacle_parts) const {
		return arrange_parts_on_table(
		    view, arrange_config,
		    std::forward<decltype(structures)>(structures),
		    std::forward<decltype(obstacle_parts)>(obstacle_parts),
		    obstacle_regions);
	}
};

} // namespace bricksim
