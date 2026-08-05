export module bricksim.physx.assembly_closure;

import std;
import bricksim.core.topology_capabilities;
import bricksim.physx.assembly;
import bricksim.physx.interface_overlap_detection;
import bricksim.utils.transforms;
import bricksim.utils.logging;

namespace bricksim {

// Computes every currently absent connection induced between the two
// components that an accepted assembly seed proposes to join.
export std::vector<PendingAssembly>
compute_assembly_closure(const TopologyViewCapability auto &topology_view,
                         const PendingAssembly &seed) {
	const auto &[stud_if, hole_if] = seed.csref;
	const auto &[stud_pid, stud_iface] = stud_if;
	const auto &[hole_pid, hole_iface] = hole_if;
	if (topology_view.is_connected(stud_pid, hole_pid)) {
		// Already connected, skip
		return {};
	}
	InterfaceBinMap bin_a;
	bin_a.add_component(topology_view, stud_pid);
	InterfaceBinMap bin_b;
	bin_b.add_component(topology_view, hole_pid);
	Transformd T_a_b = seed.conn_seg.compute_transform(
	    topology_view.interface_spec_at(stud_if),
	    topology_view.interface_spec_at(hole_if));
	std::vector<PendingAssembly> closure;
	bool seed_found = false;
	bin_a.for_each_induced_between(
	    bin_b, T_a_b, [&](const CandidateConnection &conn) {
		    auto csref = conn.conn_seg_ref();
		    if (csref == seed.csref && conn.conn_seg == seed.conn_seg) {
			    seed_found = true;
		    }
		    if (topology_view.connection_segments().contains(csref)) {
			    return;
		    }
		    closure.emplace_back(csref, conn.conn_seg);
	    });
	if (!seed_found) {
		log_error("compute_assembly_closure: seed connection not found in "
		          "induced connection closure");
		return {};
	}
	return closure;
}

} // namespace bricksim
