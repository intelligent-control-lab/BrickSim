export module bricksim.usd.allocator;

import std;
import bricksim.core.env_capabilities;
import bricksim.core.parts;
import bricksim.core.connections;
import bricksim.usd.author;
import bricksim.usd.interface_colliders;
import bricksim.utils.usd_envs;
import bricksim.vendor;

namespace bricksim {

const pxr::SdfPath LegoStatePath("/_LegoState");
const pxr::SdfPath LegoStateNextPartIdProp =
    LegoStatePath.AppendProperty(pxr::TfToken("next_part_id"));
const pxr::SdfPath LegoStateNextConnIdProp =
    LegoStatePath.AppendProperty(pxr::TfToken("next_conn_id"));

const pxr::TfToken kManaged("managed");
const pxr::TfToken kParts("Parts");
const pxr::TfToken kConns("Conns");

// Returns the allocator-owned managed subtree root for an environment.
export pxr::SdfPath path_for_managed_root(EnvId env_id) {
	return path_for_env(env_id).AppendChild(kManaged);
}

// Returns the allocator-owned managed group path for an environment.
export pxr::SdfPath path_for_managed_group(EnvId env_id,
                                           const pxr::TfToken &group) {
	return path_for_managed_root(env_id).AppendChild(group);
}

// Returns the canonical parent path for managed part specs in an environment.
export pxr::SdfPath path_for_managed_parts(EnvId env_id) {
	return path_for_managed_group(env_id, kParts);
}

// Returns the canonical parent path for managed connection specs in an
// environment.
export pxr::SdfPath path_for_managed_conns(EnvId env_id) {
	return path_for_managed_group(env_id, kConns);
}

// Validates prim authoring in the current edit target against ordinary local
// session/root sublayers using only Sdf reads. Returns whether deleting the
// current spec would reveal an active weaker concrete definition; managed-path
// composition arcs, layer muting, and reordered or expression-based sublayers
// are outside this contract.
export bool validate_prim_authoring(const pxr::UsdStageRefPtr &stage,
                                    const pxr::SdfPath &path) {
	pxr::SdfLayerHandle edit_layer = stage->GetEditTarget().GetLayer();
	bool edit_layer_seen = false;
	bool stronger_spec_seen = false;
	std::optional<bool> weaker_concrete_definition;
	std::optional<bool> weaker_active;

	auto inspect_layer = [&](this auto &self,
	                         const pxr::SdfLayerHandle &layer) -> void {
		if (!layer) {
			return;
		}

		if (layer == edit_layer) {
			edit_layer_seen = true;
		} else if (pxr::SdfPrimSpecHandle prim = layer->GetPrimAtPath(path)) {
			if (!edit_layer_seen) {
				stronger_spec_seen = true;
			} else {
				if (!weaker_concrete_definition.has_value()) {
					if (prim->GetSpecifier() == pxr::SdfSpecifierDef) {
						weaker_concrete_definition = true;
					} else if (prim->GetSpecifier() == pxr::SdfSpecifierClass) {
						weaker_concrete_definition = false;
					}
				}
				if (!weaker_active.has_value() && prim->HasActive()) {
					weaker_active = prim->GetActive();
				}
			}
		}

		for (const std::string &sublayer_path : layer->GetSubLayerPaths()) {
			pxr::SdfLayerHandle sublayer =
			    pxr::SdfLayer::FindRelativeToLayer(layer, sublayer_path);
			if (sublayer) {
				self(sublayer);
			}
		}
	};

	inspect_layer(stage->GetSessionLayer());
	inspect_layer(stage->GetRootLayer());
	if (!edit_layer_seen) {
		throw std::runtime_error(
		    "Prim authoring requires a local Sdf edit-target layer");
	}
	if (stronger_spec_seen) {
		throw std::runtime_error(
		    std::format("Edit target is not strongest at {}", path.GetText()));
	}
	return weaker_concrete_definition.value_or(false) &&
	       weaker_active.value_or(true);
}

export class LegoAllocator {
  public:
	explicit LegoAllocator(pxr::UsdStageRefPtr stage)
	    : stage_{std::move(stage)} {}

	template <PartAuthor PA>
	std::tuple<pxr::SdfPath, InterfaceCollidersVector>
	allocate_part_managed(EnvId env_id, const typename PA::PartType &part) {
		AuthoringContext context{stage_};
		pxr::SdfChangeBlock _changes;
		pxr::SdfPath path = allocate_part_path(context.layer, env_id);
		InterfaceCollidersVector colliders = PA{}(context, path, part);
		return {path, colliders};
	}

	template <PartAuthor PA>
	std::tuple<pxr::SdfPath, InterfaceCollidersVector>
	allocate_part_unmanaged(const pxr::SdfPath &path,
	                        const typename PA::PartType &part) {
		auto env_id = env_id_from_path(path);
		if (!env_id.has_value()) [[unlikely]] {
			throw std::invalid_argument(
			    "Cannot allocate unmanaged part outside of an environment.");
		}
		if (path == path_for_env(*env_id) ||
		    path == path_for_managed_root(*env_id) ||
		    path == path_for_managed_parts(*env_id) ||
		    path == path_for_managed_conns(*env_id)) [[unlikely]] {
			throw std::invalid_argument(
			    "Cannot allocate unmanaged part at a structural path.");
		}
		AuthoringContext context{stage_};
		pxr::SdfChangeBlock _changes;
		InterfaceCollidersVector colliders = PA{}(context, path, part);
		return {path, colliders};
	}

	pxr::SdfPath allocate_conn_managed(const pxr::SdfPath &stud,
	                                   InterfaceId stud_if,
	                                   const pxr::SdfPath &hole,
	                                   InterfaceId hole_if,
	                                   const ConnectionSegment &conn_seg) {
		auto stud_env = env_id_from_path(stud);
		auto hole_env = env_id_from_path(hole);
		if (!stud_env.has_value() || !hole_env.has_value() ||
		    stud_env.value() != hole_env.value()) [[unlikely]] {
			throw std::invalid_argument(
			    "Cannot allocate connection between interfaces in different "
			    "environments.");
		}
		auto env_id = stud_env.value();
		AuthoringContext context{stage_};
		pxr::SdfChangeBlock _changes;
		pxr::SdfPath path = allocate_conn_path(context.layer, env_id);
		author_connection(context, path, stud, stud_if, hole, hole_if,
		                  conn_seg);
		return path;
	}

	void allocate_conn_unmanaged(const pxr::SdfPath &conn_path,
	                             const pxr::SdfPath &stud, InterfaceId stud_if,
	                             const pxr::SdfPath &hole, InterfaceId hole_if,
	                             const ConnectionSegment &conn_seg) {
		auto conn_env = env_id_from_path(conn_path);
		auto stud_env = env_id_from_path(stud);
		auto hole_env = env_id_from_path(hole);
		if (!conn_env.has_value() || !stud_env.has_value() ||
		    !hole_env.has_value() || conn_env.value() != stud_env.value() ||
		    stud_env.value() != hole_env.value()) [[unlikely]] {
			throw std::invalid_argument(
			    "Cannot allocate connection between interfaces in different "
			    "environments.");
		}
		if (conn_path == path_for_env(*conn_env) ||
		    conn_path == path_for_managed_root(*conn_env) ||
		    conn_path == path_for_managed_parts(*conn_env) ||
		    conn_path == path_for_managed_conns(*conn_env)) [[unlikely]] {
			throw std::invalid_argument(
			    "Cannot allocate unmanaged connection at a structural path.");
		}
		AuthoringContext context{stage_};
		pxr::SdfChangeBlock _changes;
		author_connection(context, conn_path, stud, stud_if, hole, hole_if,
		                  conn_seg);
	}

	bool deallocate_managed_part(const pxr::SdfPath &path) {
		pxr::SdfLayerHandle layer = stage_->GetEditTarget().GetLayer();
		std::optional<EnvId> env_id = env_id_from_path(path);
		if (!env_id) {
			return false;
		}
		pxr::SdfChangeBlock _changes;
		return deallocate_managed(layer, path, path_for_managed_parts(*env_id));
	}

	bool deallocate_managed_conn(const pxr::SdfPath &path) {
		pxr::SdfLayerHandle layer = stage_->GetEditTarget().GetLayer();
		std::optional<EnvId> env_id = env_id_from_path(path);
		if (!env_id) {
			return false;
		}
		pxr::SdfChangeBlock _changes;
		return deallocate_managed(layer, path, path_for_managed_conns(*env_id));
	}

	// Clears the managed-root children authored in the current edit-target
	// layer. Returns false if that layer has no managed root; weaker-layer
	// managed objects may become visible.
	bool deallocate_managed_all(EnvId env_id) {
		pxr::SdfLayerHandle layer = stage_->GetEditTarget().GetLayer();
		pxr::SdfPath managed_root = path_for_managed_root(env_id);
		auto managed_root_prim = layer->GetPrimAtPath(managed_root);
		if (!managed_root_prim) {
			return false;
		}
		pxr::SdfChangeBlock _changes;
		managed_root_prim->SetNameChildren({});
		return true;
	}

  private:
	pxr::UsdStageRefPtr stage_;

	// Removes one path owned by `managed_group` from local composition, masking
	// a weaker concrete definition only when physical deletion would reveal it.
	bool deallocate_managed(const pxr::SdfLayerHandle &layer,
	                        const pxr::SdfPath &path,
	                        const pxr::SdfPath &managed_group) {
		if (!path.HasPrefix(managed_group)) [[unlikely]] {
			return false;
		}

		bool weaker_concrete_definition = validate_prim_authoring(stage_, path);
		pxr::SdfPrimSpecHandle prim = layer->GetPrimAtPath(path);
		if (weaker_concrete_definition) {
			if (!prim) {
				prim = pxr::SdfCreatePrimInLayer(layer, path);
			}
			prim->SetActive(false);
			return true;
		}
		if (!prim) {
			return false;
		}
		prim->GetNameParent()->RemoveNameChild(prim);
		return true;
	}

	pxr::SdfPath ensure_managed_root(const pxr::SdfLayerHandle &layer,
	                                 EnvId env_id) {
		pxr::SdfPath managed_root = path_for_managed_root(env_id);
		if (layer->GetPrimAtPath(managed_root)) [[likely]] {
			return managed_root;
		}

		pxr::SdfChangeBlock _changes;
		auto managed_root_prim = pxr::SdfCreatePrimInLayer(layer, managed_root);
		managed_root_prim->SetSpecifier(pxr::SdfSpecifierDef);
		managed_root_prim->SetTypeName(pxr::UsdGeomTokens->Scope);
		return managed_root;
	}

	pxr::SdfPath ensure_managed_group(const pxr::SdfLayerHandle &layer,
	                                  EnvId env_id,
	                                  const pxr::SdfPath &managed_group) {
		if (layer->GetPrimAtPath(managed_group)) [[likely]] {
			return managed_group;
		}

		pxr::SdfChangeBlock _changes;
		auto managed_root = ensure_managed_root(layer, env_id);
		auto managed_group_prim =
		    pxr::SdfCreatePrimInLayer(layer, managed_group);
		managed_group_prim->SetSpecifier(pxr::SdfSpecifierDef);
		managed_group_prim->SetTypeName(pxr::UsdGeomTokens->Scope);
		return managed_group;
	}

	pxr::SdfPath allocate_part_path(const pxr::SdfLayerHandle &layer,
	                                EnvId env_id) {
		return allocate_path(layer, LegoStateNextPartIdProp,
		                     path_for_managed_parts(env_id), "Part_{}", env_id);
	}

	pxr::SdfPath allocate_conn_path(const pxr::SdfLayerHandle &layer,
	                                EnvId env_id) {
		return allocate_path(layer, LegoStateNextConnIdProp,
		                     path_for_managed_conns(env_id), "Conn_{}", env_id);
	}

	pxr::SdfPath allocate_path(const pxr::SdfLayerHandle &layer,
	                           const pxr::SdfPath &id_prop,
	                           const pxr::SdfPath &managed_group,
	                           std::format_string<std::int64_t> fname,
	                           EnvId env_id) {

		std::int64_t next_id;
		auto attr = layer->GetAttributeAtPath(id_prop);
		if (attr) [[likely]] {
			next_id = attr->GetDefaultValue().Get<std::int64_t>();
		} else {
			auto state_prim = layer->GetPrimAtPath(LegoStatePath);
			if (!state_prim) {
				state_prim = pxr::SdfCreatePrimInLayer(layer, LegoStatePath);
				state_prim->SetSpecifier(pxr::SdfSpecifierDef);
			}
			attr =
			    pxr::SdfAttributeSpec::New(state_prim, id_prop.GetNameToken(),
			                               pxr::SdfValueTypeNames->Int64,
			                               pxr::SdfVariabilityUniform, true);
			next_id = 0;
		}

		pxr::SdfPath parent =
		    ensure_managed_group(layer, env_id, managed_group);
		// Allocators can target different layers at the same scene path. Inspect
		// their Sdf specs directly because a caller-owned change block can leave
		// every downstream UsdStage stale.
		auto loaded_layers = pxr::SdfLayer::GetLoadedLayers();
		pxr::SdfPath path;
		do {
			path = parent.AppendChild(
			    pxr::TfToken(std::format(fname, std::int64_t{next_id})));
			next_id++;
		} while (std::ranges::any_of(
		    loaded_layers, [&path](const pxr::SdfLayerHandle &loaded_layer) {
			    return loaded_layer->GetPrimAtPath(path);
		    }));

		if (!attr->SetDefaultValue(pxr::VtValue(next_id))) [[unlikely]] {
			throw std::runtime_error("Failed to update next_id.");
		}
		return path;
	}
};

} // namespace bricksim
