export module bricksim.usd.interface_colliders;

import std;
import bricksim.core.parts;
import bricksim.vendor;

namespace bricksim {

export using InterfaceColliderPair = std::pair<InterfaceId, pxr::SdfPath>;

export using InterfaceCollidersVector = std::vector<InterfaceColliderPair>;

} // namespace bricksim
