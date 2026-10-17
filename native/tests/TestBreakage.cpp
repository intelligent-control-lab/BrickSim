import std;
import bricksim.core.brick_part;
import bricksim.core.connections;
import bricksim.core.parts;
import bricksim.core.topology_capabilities;
import bricksim.core.topology_graph;
import bricksim.core.topology_storage;
import bricksim.core.topology_types;
import bricksim.core.units;
import bricksim.physx.breakage;
import bricksim.physx.breakage_selector;
import bricksim.physx.breakage_solver;
import bricksim.utils.transforms;
import bricksim.utils.type_list;
import bricksim.vendor;

#include <cassert>

using namespace bricksim;

using Graph = LegoGraph<type_list<BrickPart>>;

// Two bricks joined by one connection. Brick dimensions are L x W studs and H
// plates. The hole part's origin sits at offset on the stud part's grid.
struct LoadCase {
	Eigen::Vector3i stud_part{};
	Eigen::Vector3i hole_part{};
	Eigen::Vector2i offset{};
	// The load acts on the hole part instead of the stud part
	bool load_hole_part{false};
	// Load in N, in the stud part's frame (z along its studs)
	Eigen::Vector3d force{};
	// The load acts at the center of the stud part's grid cell (offset) on
	// the interface plane instead of the loaded part's center of mass
	bool at_interface{false};
};

struct LoadResult {
	BreakageSolution sol;
	std::vector<ConnSegId> cut;
	// Balanced preload of the contact points, in N
	Eigen::VectorXd preload;
};

// Loads one part of the case with its force, balances it by the reversed
// force on the other part at the same point, and solves one static step.
LoadResult solve_load(const BreakageParameters &parameters, const LoadCase &c) {
	Graph graph;
	BrickColor color{200, 200, 200};
	PartId stud = graph
	                  .add_part<BrickPart>(c.stud_part.x(), c.stud_part.y(),
	                                       c.stud_part.z(), color)
	                  .value();
	PartId hole = graph
	                  .add_part<BrickPart>(c.hole_part.x(), c.hole_part.y(),
	                                       c.hole_part.z(), color)
	                  .value();
	[[maybe_unused]] auto connected =
	    graph.connect(InterfaceRef{stud, BrickPart::StudId},
	                  InterfaceRef{hole, BrickPart::HoleId},
	                  ConnectionSegment{.offset = c.offset});
	assert(connected);
	TopologyView view{graph};
	BreakageChecker checker{parameters};
	BreakageSystem sys = checker.build_system(view, stud);
	assert(sys.num_parts() == 2);
	assert(sys.num_clutches() == 1);

	BreakageInput in;
	in.dt = 1.0 / 60.0;
	in.w.setZero(2, 3);
	in.v.setZero(2, 3);
	in.q.resize(2, 4);
	in.c.resize(2, 3);
	in.J.setZero(2, 3);
	in.H.setZero(2, 3);
	for (int index = 0; index < 2; ++index) {
		PartId pid = sys.part_ids()[index];
		Eigen::Vector3d com = view.parts().visit(
		    pid, [](const auto &pw) { return pw.wrapped().com(); });
		Transformd T_stud_part =
		    view.lookup_topology_transform(stud, pid).value();
		const auto &[q, t] = T_stud_part;
		in.q.row(index) = q.normalized().coeffs();
		in.c.row(index) = t + q * com;
	}
	int loaded = sys.part_id_to_index().at(c.load_hole_part ? hole : stud);
	int reacting = 1 - loaded;
	Eigen::Vector3d point = in.c.row(loaded);
	if (c.at_interface) {
		InterfaceSpec spec =
		    view.interface_spec_at(InterfaceRef{stud, BrickPart::StudId});
		const auto &[q_spec, t_spec] = spec.pose;
		point = t_spec +
		        q_spec * Eigen::Vector3d{(c.offset.x() + 0.5) * BrickUnitLength,
		                                 (c.offset.y() + 0.5) * BrickUnitLength,
		                                 0.0};
	}
	for (auto [index, force] :
	     {std::pair{loaded, c.force},
	      std::pair{reacting, Eigen::Vector3d{-c.force}}}) {
		Eigen::Vector3d lever = point - in.c.row(index).transpose();
		in.J.row(index) = force * in.dt;
		in.H.row(index) = lever.cross(force) * in.dt;
	}

	BreakageState state = checker.build_initial_state(sys, in);
	BreakageSolution sol = checker.solve(sys, in, state);
	assert(sol.info.converged);
	assert(sol.relaxation.size() == 1);
	assert(sol.utilization.size() == 1);
	std::vector<ConnSegId> cut = select_conns_to_break(view, sys, sol);
	return {std::move(sol), std::move(cut), sys.geometry().preload};
}

// A 1x1 brick hangs under a 1x2 plate by its single stud, which touches the
// plate's hole at four contact points with the preload F_0 each. Pulls the
// brick down with ratio times its pull-out capacity 4 mu F_0.
LoadResult pull_out(const BreakageParameters &parameters, double ratio) {
	double capacity =
	    4.0 * parameters.FrictionCoefficient * parameters.PreloadForce;
	return solve_load(parameters,
	                  LoadCase{.stud_part = {1, 1, BrickHeightPerPlate},
	                           .hole_part = {1, 2, 1},
	                           .force = {0.0, 0.0, -ratio * capacity}});
}

// The relaxation is the pull beyond capacity, and the stud slips iff the
// relaxation exceeds OverloadTolerance. A clutch at exactly its capacity holds:
// every point is at its friction limit, which is microslip, not failure.
void test_single_stud_pull_out() {
	BreakageParameters parameters;
	for (double ratio : {0.5, 1.0}) {
		LoadResult r = pull_out(parameters, ratio);
		assert(r.sol.relaxation(0) <= OverloadTolerance);
		assert(std::abs(r.sol.utilization(0) - ratio) <= 2e-3);
		assert(r.cut.empty());
	}
	for (double ratio : {1.01, 1.5}) {
		LoadResult r = pull_out(parameters, ratio);
		assert(std::abs(r.sol.relaxation(0) - (ratio - 1.0)) <= 2e-3);
		assert(std::abs(r.sol.utilization(0) - ratio) <= 5e-3);
		assert(r.cut.size() == 1);
	}
}

// Forces scale with the preload and relaxations do not: with a millinewton
// preload the same pull ratio gives the same relaxation.
void test_preload_scale() {
	BreakageParameters parameters;
	parameters.PreloadForce = 3.5e-3;
	LoadResult r = pull_out(parameters, 1.5);
	assert(std::abs(r.sol.relaxation(0) - 0.5) <= 2e-3);
	assert(r.cut.size() == 1);
}

// A stud at the corner of a 2-wide part touches two walls and a tube. Equal
// interference balances when the walls carry (1 + 1/sqrt2) / 2 F_0 = 2.987 N
// and the tube (1 + (sqrt2 - 1) / 2) F_0 = 4.225 N. A pull along the stud axis
// is held until all three points reach mu times their preload, 2.040 N.
void test_corner_stud_pull_out() {
	BreakageParameters parameters;
	double F0 = parameters.PreloadForce;
	double wall = (1.0 + 1.0 / std::numbers::sqrt2) / 2.0 * F0;
	double tube = (1.0 + (std::numbers::sqrt2 - 1.0) / 2.0) * F0;
	double capacity = parameters.FrictionCoefficient * (2.0 * wall + tube);
	for (double ratio : {0.98, 1.02}) {
		LoadResult r = solve_load(
		    parameters, LoadCase{.stud_part = {1, 1, BrickHeightPerPlate},
		                         .hole_part = {2, 2, 1},
		                         .force = {0.0, 0.0, -ratio * capacity}});
		Eigen::VectorXd preload = r.preload;
		std::ranges::sort(preload);
		assert(preload.size() == 3);
		assert(std::abs(preload(0) - wall) <= 1e-6);
		assert(std::abs(preload(1) - wall) <= 1e-6);
		assert(std::abs(preload(2) - tube) <= 1e-6);
		if (ratio < 1.0) {
			assert(r.sol.relaxation(0) <= OverloadTolerance);
			assert(r.cut.empty());
		} else {
			assert(r.sol.relaxation(0) > OverloadTolerance);
			assert(r.cut.size() == 1);
		}
	}
}

// A sideways push on the stud plane of a four-point stud is held by the
// pressure of the wall it pushes against; friction is not needed. The paper's
// affine clutch fields broke the stud at 4 mu F_0 = 2.8 N. At 10 N the wall on
// the far side has separated.
void test_side_push_at_stud_plane() {
	BreakageParameters parameters;
	for (double push : {5.0, 10.0}) {
		LoadResult r = solve_load(
		    parameters, LoadCase{.stud_part = {1, 1, BrickHeightPerPlate},
		                         .hole_part = {1, 2, 1},
		                         .force = {push, 0.0, 0.0},
		                         .at_interface = true});
		assert(r.sol.relaxation(0) <= OverloadTolerance);
		assert(r.cut.empty());
	}
}

// A 2x2 brick on one corner stud of a 4x4 plate, pulled at its center of mass
// 60 degrees from the stud axis toward its two engaged walls. The pull presses
// the walls, which raises their friction limits above mu F_0: the brick holds
// up to 3.27 N, or 2.78 N with the limits fixed at mu F_0. It holds 3.0 N only
// after the solver repeats the solve with the normal forces of the previous
// pass.
void test_normal_force_passes() {
	BreakageParameters parameters;
	double s = std::sin(std::numbers::pi / 3.0) / std::numbers::sqrt2;
	Eigen::Vector3d direction{s, s, std::cos(std::numbers::pi / 3.0)};
	for (double pull : {3.0, 3.6}) {
		LoadResult r = solve_load(
		    parameters, LoadCase{.stud_part = {4, 4, 1},
		                         .hole_part = {2, 2, BrickHeightPerPlate},
		                         .offset = {3, 3},
		                         .load_hole_part = true,
		                         .force = pull * direction});
		if (pull < 3.3) {
			assert(r.sol.relaxation(0) <= OverloadTolerance);
			assert(r.sol.info.passes >= 2);
		} else {
			assert(r.sol.relaxation(0) > OverloadTolerance);
			assert(r.cut.size() == 1);
		}
	}
}

// A 1x2 brick hangs under a 1x2 plate by both studs (one clutch), pulled at
// its center of mass 30 degrees off the stud axis along x. At 3.0 N the
// contact points on one side reach their friction limits and slip, but the
// clutch holds: the minimal relaxation is exactly zero (a penalty on the
// relaxation instead of minimizing it first gave 1.1e-6). Above about 3.7 N
// it fails: 0.090 at 4.0 N. The loads come from a sweep of this case checked
// against an exact force-form reference.
void test_partial_slip_holds_without_relaxation() {
	BreakageParameters parameters;
	double angle = std::numbers::pi / 6.0;
	Eigen::Vector3d direction{std::sin(angle), 0.0, -std::cos(angle)};
	for (double pull : {3.0, 4.0}) {
		LoadResult r = solve_load(
		    parameters, LoadCase{.stud_part = {1, 2, BrickHeightPerPlate},
		                         .hole_part = {1, 2, 1},
		                         .force = pull * direction});
		if (pull < 3.5) {
			assert(r.sol.relaxation(0) == 0.0);
			assert(r.sol.utilization(0) >= 1.0 - 1e-6);
			assert(r.cut.empty());
		} else {
			assert(std::abs(r.sol.relaxation(0) - 0.090) <= 1e-3);
			assert(r.cut.size() == 1);
		}
	}
}

int main() {
	test_single_stud_pull_out();
	test_preload_scale();
	test_corner_stud_pull_out();
	test_side_push_at_stud_plane();
	test_normal_force_passes();
	test_partial_slip_holds_without_relaxation();
	return 0;
}
