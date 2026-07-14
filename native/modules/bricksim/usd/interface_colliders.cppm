export module bricksim.usd.interface_colliders;

import std;
import bricksim.core.parts;
import bricksim.vendor;

namespace bricksim {

// Associates a logical interface with its stable USD collider locator. The
// path need not resolve; its composed collider lifecycle is immutable while
// the part remains projected.
export using InterfaceColliderPair = std::pair<InterfaceId, pxr::SdfPath>;

export using InterfaceCollidersVector = std::vector<InterfaceColliderPair>;

} // namespace bricksim
