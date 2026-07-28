export module bricksim.physx.filtering_reset;

import std;
import bricksim.core.topology_types;
import bricksim.core.topology_capabilities;
import bricksim.vendor;

namespace bricksim {

export class FilteringResetAggregator {
  public:
	void mark_for_reset(PartId pid) {
		reqs_.insert(pid);
	}

	void mark_removed(PartId pid) {
		reqs_.erase(pid);
	}

	template <TopologyViewCapability View>
	    requires(View::PartKeys::template contains<physx::PxRigidDynamic *>)
	void commit(const View &view) {
		auto &q = reqs_; // alias
		while (!q.empty()) {
			PartId u = *q.begin();
			q.erase(u);
			if (!view.parts().contains(u)) {
				throw std::runtime_error(
				    std::format("Part {} not found in topology during "
				                "filtering reset commit",
				                u));
			}
			for (auto entry : view.component_view(u).parts()) {
				PartId v = entry.template key<PartId>();
				q.erase(v);
				auto actor = entry.template key<physx::PxRigidDynamic *>();
				actor->getScene()->resetFiltering(*actor);
			}
		}
	}

  private:
	std::unordered_set<PartId> reqs_;
};

} // namespace bricksim
