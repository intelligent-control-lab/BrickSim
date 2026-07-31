export module bricksim.core.part_edit_capabilities;

import std;
import bricksim.core.parts;
import bricksim.core.topology_types;
import bricksim.core.topology_capabilities;

namespace bricksim {

// A part provisioner is constructed from the exact topology view and
// provisioning scope supplied to a consumer. The scope is a non-owning value
// descriptor; the provisioner must retain the association with that view's
// topology owner and must not independently select another owner.
//
// On successful provision:
// - the returned PartId is newly valid in the associated topology;
// - the topology contains a part equal to the requested part; and
// - the implementation must not reuse a released PartId while the same topology
//   owner remains alive.
//
// A successful release through a mutable whole-topology view removes the part
// and every incident topology connection, making their IDs invalid. Both
// successful operations are structural mutations; callers must discard
// topology-dependent borrowed state according to the associated topology's
// invalidation rules.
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
	// The part exists, but its lifecycle is not owned by the topology owner.
	NotOwned,
};

// Supported view/scope pairs provide partial specializations.
export template <class V, class S> class PartProvisioner;

export template <class V, class S>
PartProvisioner(V &&, S &&)
    -> PartProvisioner<std::remove_cvref_t<V>, std::remove_cvref_t<S>>;

export template <class S, class V, class P>
concept PartProvisionScopeFor =
    TopologyViewCapability<V> && PartLike<std::remove_cvref_t<P>> &&
    requires(
        V view, S &&scope,
        decltype(PartProvisioner{view, std::forward<S>(scope)}) provisioner,
        P &&part) {
	    {
		    provisioner.provision_part(std::forward<P>(part))
	    } -> std::same_as<std::expected<PartId, ProvisionPartError>>;
    };

export template <class V>
concept ReleasePartCapability =
    TopologyViewCapability<V> && requires(V &view, PartId pid) {
	    {
		    view.release_part(pid)
	    } -> std::same_as<std::expected<void, ReleasePartError>>;
    };

} // namespace bricksim
