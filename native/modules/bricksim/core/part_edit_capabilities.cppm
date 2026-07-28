export module bricksim.core.part_edit_capabilities;

import std;
import bricksim.core.parts;
import bricksim.core.topology_types;
import bricksim.core.topology_capabilities;

namespace bricksim {

// A part editor is constructed from the exact topology view and edit scope
// supplied to a consumer. The scope is a non-owning value descriptor; the
// editor must retain the association with that view's topology owner and must
// not independently select another owner.
//
// On successful provision:
// - the returned PartId is newly valid in the associated topology;
// - the topology contains a part equal to the requested part; and
// - the implementation must not reuse a released PartId while the same topology
//   owner remains alive.
//
// A successful release removes the part and every incident topology connection,
// making their IDs invalid. Both successful operations are structural mutations;
// callers must discard topology-dependent borrowed state according to the
// associated topology's invalidation rules.
//
// Recoverable errors leave the topology unchanged. Backend failures, invalid
// lifecycle phases, and violated owner/topology invariants throw or fail fast.
export enum class ProvisionPartError {
	// No compatible resource is available from a capacity-limited provider.
	NoCapacity,
};

export enum class ReleasePartError {
	// The ID is not currently valid in the associated topology.
	NoSuchPart,
	// The part exists, but the scope bound to this editor excludes it.
	OutOfScope,
	// The part is in scope, but its lifecycle is not owned by this editor.
	NotOwned,
};

// Supported view/scope pairs provide partial specializations.
export template <class V, class S> class PartEditor;

export template <class V, class S>
PartEditor(V &&, S &&)
    -> PartEditor<std::remove_cvref_t<V>, std::remove_cvref_t<S>>;

export template <class S, class V, class P>
concept PartProvisionScopeFor =
    TopologyViewCapability<V> && PartLike<std::remove_cvref_t<P>> &&
    requires(V view, S &&scope,
             decltype(PartEditor{view, std::forward<S>(scope)}) editor,
             P &&part) {
	    {
		    editor.provision_part(std::forward<P>(part))
	    } -> std::same_as<std::expected<PartId, ProvisionPartError>>;
    };

export template <class S, class V>
concept PartReleaseScopeFor =
    TopologyViewCapability<V> &&
    requires(V view, S &&scope,
             decltype(PartEditor{view, std::forward<S>(scope)}) editor,
             PartId pid) {
	    {
		    editor.release_part(pid)
	    } -> std::same_as<std::expected<void, ReleasePartError>>;
    };

} // namespace bricksim
