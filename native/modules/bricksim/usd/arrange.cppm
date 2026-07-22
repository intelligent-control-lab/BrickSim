export module bricksim.usd.arrange;

import std;
import bricksim.core.env_capabilities;
import bricksim.core.topology;
import bricksim.core.pose_capabilities;
import bricksim.core.topology_selection;
import bricksim.usd.tokens;
import bricksim.utils.transforms;
import bricksim.utils.pack2d_maxrect;
import bricksim.utils.metric_system;
import bricksim.utils.usd_envs;
import bricksim.utils.conversions;
import bricksim.utils.bbox;
import bricksim.utils.concepts;
import bricksim.vendor;

namespace bricksim {

export struct TableRect {
	// Axis-aligned table surface in SI metres in the common EnvLocal frame.
	// The x/y bounds delimit the packing region; z is the surface height.
	// Required: x_min < x_max and y_min < y_max.
	double x_min{};
	double y_min{};
	double x_max{};
	double y_max{};
	double z{};
};

export struct ArrangeConfig {
	// Target table region in SI metres in the common EnvLocal frame.
	TableRect region{};

	// Extra clearance around each structure's 2D footprint, in metres.
	// This is added on all sides before packing, so spacing between packed
	// structures is at least 2 * clearance_xy along each axis. Required: >= 0.
	double clearance_xy{0.008};

	// Discretization step for the 2D packer, in metres per cell. Required: > 0.
	double grid_resolution{0.008};

	// Permit the packer to swap a footprint's width and height. A swapped
	// footprint is applied as a +90-degree rotation around EnvLocal +Z.
	bool allow_rotation{true};
};

export struct ArrangeResult {
	// These logically disjoint vectors contain every selected PartId after
	// component expansion exactly once. Their ordering is unspecified.
	std::vector<PartId> placed_parts;
	std::vector<PartId> unplaced_parts;

	[[nodiscard]] bool all_placed() const noexcept {
		return unplaced_parts.empty();
	}
};

// Materialized state for one selected connected component. Arrangement builds
// every instance before solving or writing poses.
struct ArrangeComponentInfo {
	// {}^{structure}T_root, preserving this component's pose relative to
	// the structure frame selected by the first root.
	Transformd T_structure_root;

	// Root used to move this connected component.
	PartId root;

	// Complete component closure, retained for ArrangeResult.
	std::vector<PartId> part_ids;
};

// Materialized state for one rigid input structure. All component poses and
// bounds use the frame selected by the structure's first root.
struct ArrangeStructureInfo {
	std::vector<ArrangeComponentInfo> components;

	// Union of all selected part bounds in the first root's part frame.
	BBox3d bbox;

	// Initial {}^{EnvLocal}T_structure.
	Transformd T_env_structure;

	// Target {}^{EnvLocal}T_structure; empty when packing failed.
	std::optional<Transformd> T_env_structure_arranged;
};

// Clamp an EnvLocal SI obstacle bound to the table, then conservatively
// discretize it: floor minima and ceil maxima so every intersected grid cell
// is occupied. A disjoint axis produces zero extent on that axis.
pack2d::Rect discretize_bbox_2d(const BBox2d &box, const TableRect &region,
                                double grid) {
	auto discretize =
	    [&](double box_min, double box_max, double region_min,
	        double region_max) -> std::tuple<std::int32_t, std::int32_t> {
		const double x0 = std::max(box_min, region_min);
		const double x1 = std::min(box_max, region_max);
		if (x1 <= x0) {
			return {0, 0};
		}
		const std::int32_t cell_min =
		    static_cast<std::int32_t>(std::floor((x0 - region_min) / grid));
		const std::int32_t cell_max =
		    static_cast<std::int32_t>(std::ceil((x1 - region_min) / grid));
		return {cell_min, cell_max - cell_min};
	};
	const auto [cell_x, cell_width] =
	    discretize(box.min.x(), box.max.x(), region.x_min, region.x_max);
	const auto [cell_y, cell_height] =
	    discretize(box.min.y(), box.max.y(), region.y_min, region.y_max);
	return {
	    .x = cell_x,
	    .y = cell_y,
	    .w = cell_width,
	    .h = cell_height,
	};
}

// An input range yielding topology-selection descriptors for a view.
export template <class R, class V>
concept StructuresRangeFor =
    std::ranges::input_range<R> &&
    TopologySelectionFor<std::ranges::range_reference_t<R>, V>;

// Each element of structures is one nonempty, component-closed rigid
// structure selection for view. Selections must be pairwise disjoint after
// component expansion. The first root yielded by each bound selection defines
// that structure's frame; relative poses among its selected components are
// preserved.
//
// obstacle_parts is an exact range of PartIds. Their posed 3D bounds are
// projected onto XY; selected parts appearing in this range are ignored.
// obstacle_regions contains already-projected XY bounds. All table coordinates,
// poses, and obstacle bounds must be SI values in one common EnvLocal frame;
// environment identity is deliberately not inspected here.
export template <class V>
    requires PoseReadCapability<V> && PoseWriteCapability<V>
ArrangeResult arrange_parts_on_table(V &view, const ArrangeConfig &config,
                                     StructuresRangeFor<V> auto &&structures,
                                     range_of<PartId> auto &&obstacle_parts,
                                     range_of<BBox2d> auto &&obstacle_regions) {
	const auto &region = config.region;
	if (region.x_max <= region.x_min || region.y_max <= region.y_min) {
		throw std::invalid_argument(
		    "arrange_parts_on_table: table region must have positive area");
	}
	if (config.grid_resolution <= 0.0) {
		throw std::invalid_argument(
		    "arrange_parts_on_table: grid resolution must be positive");
	}
	if (config.clearance_xy < 0.0) {
		throw std::invalid_argument(
		    "arrange_parts_on_table: clearance must be nonnegative");
	}

	// Materialize every selected component and its geometry before solving or
	// writing poses. This also makes overlap errors occur before any mutation.
	std::vector<ArrangeStructureInfo> structure_infos;
	std::unordered_set<PartId> arranged_parts;

	// Bind each descriptor once. roots() yields exactly one representative for
	// every selected connected component.
	for (auto &&structure_descriptor : structures) {
		auto selection = view | structure_descriptor;
		auto roots = selection.roots();
		auto root_it = std::ranges::begin(roots);
		const auto root_end = std::ranges::end(roots);
		if (root_it == root_end) {
			throw std::invalid_argument(
			    "arrange_parts_on_table: structures must be nonempty");
		}

		const PartId structure_root = *root_it;
		constexpr double inf = std::numeric_limits<double>::infinity();
		ArrangeStructureInfo &structure =
		    structure_infos.emplace_back(ArrangeStructureInfo{
		        .components = {},
		        .bbox = {.min = {inf, inf, inf}, .max = {-inf, -inf, -inf}},
		        .T_env_structure =
		            view.template part_pose<Frame::EnvLocal>(structure_root),
		        .T_env_structure_arranged = std::nullopt,
		    });

		// Express every component root relative to the first root, then expand
		// its complete topology component into the structure-frame bound.
		for (; root_it != root_end; ++root_it) {
			const PartId root = *root_it;
			const Transformd T_env_root =
			    view.template part_pose<Frame::EnvLocal>(root);
			ArrangeComponentInfo &component =
			    structure.components.emplace_back(ArrangeComponentInfo{
			        .T_structure_root =
			            inverse(structure.T_env_structure) * T_env_root,
			        .root = root,
			        .part_ids = {},
			    });

			for (auto [pid, T_root_part] :
			     view.component_view(root).topology_transforms()) {
				// A part may not belong to two rigid input structures. This check
				// also catches overlap through component closure, not only duplicate
				// roots.
				auto [_, inserted] = arranged_parts.insert(pid);
				if (!inserted) {
					throw std::invalid_argument(std::format(
					    "arrange_parts_on_table: structures overlap at part {}",
					    pid));
				}
				component.part_ids.emplace_back(pid);
				const Transformd T_structure_part =
				    component.T_structure_root * T_root_part;
				BBox3d bbox_local = view.part_entry_at(pid).visit(
				    [](const auto &part) -> BBox3d {
					    return part.wrapped().bbox();
				    });
				structure.bbox.expand_to_include(
				    bbox_local.transform(T_structure_part));
			}
		}
	}

	if (structure_infos.empty()) {
		// An empty outer range is a successful no-op.
		return {};
	}

	// Compute the rectangular packing bin in integer grid cells. Ceil covers the
	// configured SI region; when an extent is not grid-aligned, the final cell
	// extends less than one grid step beyond the exact maximum coordinate.
	const double grid = config.grid_resolution;
	const double region_width = region.x_max - region.x_min;
	const double region_height = region.y_max - region.y_min;
	const std::int32_t grid_width = static_cast<std::int32_t>(
	    std::ceil(region_width / config.grid_resolution));
	const std::int32_t grid_height = static_cast<std::int32_t>(
	    std::ceil(region_height / config.grid_resolution));
	pack2d::Bin bin{grid_width, grid_height};

	// Prepare one packer rectangle per rigid structure. Degenerate XY geometry
	// is not submitted and will therefore be reported as unplaced.
	std::vector<pack2d::RectInput> structure_rects;
	structure_rects.reserve(structure_infos.size());
	for (std::size_t structure_index = 0;
	     structure_index < structure_infos.size(); ++structure_index) {
		ArrangeStructureInfo &structure = structure_infos[structure_index];
		BBox2d bbox_2d = structure.bbox.to_2d();
		double width = bbox_2d.max.x() - bbox_2d.min.x();
		double height = bbox_2d.max.y() - bbox_2d.min.y();
		if (width <= 0.0 || height <= 0.0) {
			continue;
		}
		// Clearance is added on both sides of each footprint. Centering the
		// original bound inside this allocation produces clearance from
		// obstacles and twice the clearance between two packed structures.
		width += 2.0 * config.clearance_xy;
		height += 2.0 * config.clearance_xy;
		const std::int32_t width_cells =
		    static_cast<std::int32_t>(std::ceil(width / grid));
		const std::int32_t height_cells =
		    static_cast<std::int32_t>(std::ceil(height / grid));
		structure_rects.push_back({
		    .id = static_cast<std::int32_t>(structure_index),
		    .width = width_cells,
		    .height = height_cells,
		});
	}

	// Build obstacle bounds in the common EnvLocal frame. Region inputs are
	// already projected; part inputs are transformed from part-local geometry.
	std::vector<BBox2d> obstacle_bboxes;
	obstacle_bboxes.append_range(obstacle_regions);
	for (PartId pid : obstacle_parts) {
		// A selected part is movable structure geometry, not a fixed obstacle.
		if (arranged_parts.contains(pid)) {
			continue;
		}
		BBox3d bbox_local = view.part_entry_at(pid).visit(
		    [](const auto &part) -> BBox3d { return part.wrapped().bbox(); });
		const Transformd T_env_part =
		    view.template part_pose<Frame::EnvLocal>(pid);
		obstacle_bboxes.emplace_back(bbox_local.transform(T_env_part).to_2d());
	}

	// Convert obstacle bounds with the conservative table-clamped discretization
	// documented above. Bounds outside the table do not occupy packer cells.
	std::vector<pack2d::Rect> obstacles;
	obstacles.reserve(obstacle_bboxes.size());
	for (const BBox2d &bbox : obstacle_bboxes) {
		const pack2d::Rect obstacle = discretize_bbox_2d(bbox, region, grid);
		if (obstacle.w > 0 && obstacle.h > 0) {
			obstacles.emplace_back(obstacle);
		}
	}

	// Solve the discrete 2D packing problem. The packer IDs are stable indices
	// into structure_infos, independent of any caller-defined structure ID.
	pack2d::PackResult pack_result = pack2d::pack_all(
	    bin, structure_rects, obstacles, pack2d::Heuristic::BestShortSideFit,
	    config.allow_rotation);

	// Convert each packed rectangle back into an EnvLocal structure pose.
	for (const pack2d::PackedRect &packed_rect : pack_result.packed) {
		ArrangeStructureInfo &structure =
		    structure_infos.at(static_cast<std::size_t>(packed_rect.id));
		Eigen::Quaterniond q;
		if (packed_rect.rotated) {
			// A packer width/height swap is a +90-degree rotation around +Z.
			q = Eigen::Quaterniond(Eigen::AngleAxisd(std::numbers::pi / 2.0,
			                                         Eigen::Vector3d::UnitZ()));
		} else {
			q = Eigen::Quaterniond::Identity();
		}

		// The packer returns integer coordinates for the allocation's lower-left
		// corner. Convert that corner and the allocated size back to SI metres.
		const Eigen::Vector2d env_xy_min{
		    region.x_min + (packed_rect.x * grid),
		    region.y_min + (packed_rect.y * grid),
		};
		const Eigen::Vector2d allocated_size{packed_rect.width * grid,
		                                     packed_rect.height * grid};

		// Place the rotated structure-bound center at the allocation center.
		const Eigen::Vector2d target_center = env_xy_min + 0.5 * allocated_size;
		const Eigen::Vector3d local_center =
		    0.5 * (structure.bbox.min + structure.bbox.max);

		// XY aligns the centers. Z rests the lowest point of the unrotated
		// structure bound on the table; allowed rotations are around Z only and
		// therefore do not change the bound's minimum Z.
		Eigen::Vector3d t;
		t.head<2>() = target_center - (q * local_center).head<2>();
		t.z() = region.z - structure.bbox.min.z();
		structure.T_env_structure_arranged = {q, t};
	}

	// Apply one pose per selected connected component. Unpacked structures are
	// left unchanged. Both result vectors contain complete component closures,
	// not merely the caller's selection roots or seeds.
	ArrangeResult result;
	for (ArrangeStructureInfo &structure : structure_infos) {
		const bool placed = structure.T_env_structure_arranged.has_value();
		for (ArrangeComponentInfo &component : structure.components) {
			if (placed) {
				const Transformd T_env_root =
				    *structure.T_env_structure_arranged *
				    component.T_structure_root;
				view.template set_component_pose<Frame::EnvLocal>(
				    component.root, T_env_root);
				result.placed_parts.append_range(component.part_ids);
			} else {
				result.unplaced_parts.append_range(component.part_ids);
			}
		}
	}
	return result;
}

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
