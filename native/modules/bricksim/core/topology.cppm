export module bricksim.core.topology;

import std;
import bricksim.core.parts;
import bricksim.utils.pair;

namespace bricksim {

export using PartId = std::uint64_t;
export using ConnSegId = std::uint64_t;

// An interface reference: (part id, interface id)
export using InterfaceRef = std::pair<PartId, InterfaceId>;
export using InterfaceRefHash =
    PairHash<PartId, std::hash<PartId>, InterfaceId, std::hash<InterfaceId>>;

// A connection segment reference: (stud interface ref, hole interface ref)
export using ConnSegRef = std::pair<InterfaceRef, InterfaceRef>;
export using ConnSegRefHash = PairHash<InterfaceRef, InterfaceRefHash>;

export enum class ConnectError {
	AlreadyConnected, // The two interfaces are already connected.
	NoSuchInterface,  // One or both of the specified interfaces do not exist.
	IncompatibleInterfaces, // The specified interfaces exist but are not compatible for connection (e.g., both are studs or both are holes).
	SelfConnectionDisallowed, // Connecting a part to itself is not allowed.
	NoOverlap, // The connection does not have positive overlap region.
	InconsistentTransform, // Two parts are already in the same component, and the transform induced by this new connection doesn't agree with the existing transform.
	InconsistentEnv,       // The two parts are in different environments
	KeyCollision, // A caller-supplied extra connection key is already in use.
	Unspecified,  // Any other unspecified error
};

} // namespace bricksim
