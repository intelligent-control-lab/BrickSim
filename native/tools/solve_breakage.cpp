import std;
import bricksim.physx.breakage;
import bricksim.vendor;

using namespace bricksim;

BreakageDebugDump load_dump(const std::string &filepath) {
	std::ifstream ifs(filepath);
	if (!ifs) {
		throw std::runtime_error(
		    std::format("Failed to open input file: {}", filepath));
	}
	nlohmann::ordered_json j;
	ifs >> j;
	BreakageDebugDump dump;
	j.get_to(dump);
	return dump;
}

void print_solution_info(const BreakageSolution &sol) {
	std::println("Solution info: {}", sol.info.to_string());
	std::println("unbalanced_fraction: {:.6e}", sol.unbalanced_fraction);
	if (sol.relaxation.size() > 0) {
		std::println("relaxation: {}", std::span{sol.relaxation.data(),
		                                         static_cast<std::size_t>(
		                                             sol.relaxation.size())});
		std::println("utilization: {}", std::span{sol.utilization.data(),
		                                          static_cast<std::size_t>(
		                                              sol.utilization.size())});
	}
}

auto now() {
	return std::chrono::high_resolution_clock::now();
}

double elapsed_ms(const auto &start, const auto &end) {
	return std::chrono::duration<double, std::milli>(end - start).count();
}

int main(int argc, char **argv) {
	if (argc != 2) {
		std::cerr << "Usage: solve_breakage <input_json_file>" << std::endl;
		return 1;
	}

	BreakageDebugDump dump = load_dump(argv[1]);
	if (!dump.prev_state) {
		std::cerr << "Input dump does not contain prev_state." << std::endl;
		return 1;
	}

	BreakageChecker checker;
	checker.parameters = dump.parameters;

	auto run_solve = [&](const BreakageState &initial_state) {
		BreakageState state = initial_state;
		auto t0 = now();
		BreakageSolution sol = checker.solve(dump.system, dump.input, state);
		auto t1 = now();
		std::println("Time: {:.3f} ms.", elapsed_ms(t0, t1));
		const BreakageSolution &dumped = dump.solution;
		if (sol.face_forces.size() + sol.point_forces.size() > 0 &&
		    sol.face_forces.size() == dumped.face_forces.size() &&
		    sol.point_forces.size() == dumped.point_forces.size()) {
			double diff = 0.0;
			for (auto [forces, dumped_forces] :
			     {std::pair{&sol.face_forces, &dumped.face_forces},
			      std::pair{&sol.point_forces, &dumped.point_forces}}) {
				if (forces->size() > 0) {
					diff = std::max(
					    diff, (*forces - *dumped_forces).cwiseAbs().maxCoeff());
				}
			}
			std::println("Max diff from dumped solution: {:.6e}", diff);
		}
		print_solution_info(sol);
	};

	std::println("==== Warm start, 1st run ====");
	run_solve(*dump.prev_state);
	std::println("==== Warm start, 2nd run ====");
	run_solve(*dump.prev_state);

	BreakageState dropped_state = *dump.prev_state;
	dropped_state.clear_solver_state();
	std::println("==== Cold start, 1st run ====");
	run_solve(dropped_state);
	std::println("==== Cold start, 2nd run ====");
	run_solve(dropped_state);

	return 0;
}
