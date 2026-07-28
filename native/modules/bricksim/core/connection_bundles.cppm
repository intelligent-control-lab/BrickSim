export module bricksim.core.connection_bundles;

import bricksim.core.topology_types;
import bricksim.utils.transforms;
import bricksim.utils.unique_set;
import bricksim.utils.unordered_pair;

namespace bricksim {

export using ConnectionBundleKey = UnorderedPair<PartId>;

export struct ConnectionBundle {
	OrderedVecSet<ConnSegId> conn_seg_ids;
	Transformd T_a_b;
	Transformd T_b_a;
};

} // namespace bricksim
