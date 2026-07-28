export module bricksim.core.connection_edit_capabilities;

import std;
import bricksim.core.connections;
import bricksim.core.topology_types;

namespace bricksim {

export enum class ConnectError {
	AlreadyConnected, // The two interfaces are already connected.
	// At least one endpoint does not resolve to an existing interface on an
	// existing part. An endpoint is the complete (PartId, InterfaceId) pair.
	NoSuchEndpoint,
	IncompatibleInterfaces, // The specified interfaces exist but are not compatible for connection (e.g., both are studs or both are holes).
	SelfConnectionDisallowed, // Connecting a part to itself is not allowed.
	NoOverlap, // The connection does not have positive overlap region.
	InconsistentTransform, // Two parts are already in the same component, and the transform induced by this new connection doesn't agree with the existing transform.
	InconsistentEnv,       // The two parts are in different environments
	KeyCollision, // A caller-supplied extra connection key is already in use.
};

// Recoverable, input-dependent disconnect failures. Backend failures and
// broken editor/topology invariants throw instead.
export enum class DisconnectError {
	// The ID does not resolve in the editor's associated topology.
	NoSuchConnection,
	// The connection exists there, but is outside this editor's ownership.
	NotOwned,
};

export enum class AlignPolicy {
	None,              // just connect, no pose changes
	MoveStudComponent, // move stud's component to match hole
	MoveHoleComponent, // move hole's component to match stud
};

export template <class V>
concept ConnectCapability =
    requires(V &v, const InterfaceRef &stud_if, const InterfaceRef &hole_if,
             const ConnectionSegment &conn_seg, AlignPolicy align_policy) {
	    {
		    v.connect(stud_if, hole_if, conn_seg, align_policy)
	    } -> std::same_as<std::expected<ConnSegId, ConnectError>>;
    };

// Success removes the connection segment from the associated topology and
// invalidates the supplied ID there.
export template <class V>
concept DisconnectCapability = requires(V &v, ConnSegId csid) {
	{
		v.disconnect(csid)
	} -> std::same_as<std::expected<void, DisconnectError>>;
};

} // namespace bricksim
