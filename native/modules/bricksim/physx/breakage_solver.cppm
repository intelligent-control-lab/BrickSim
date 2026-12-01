export module bricksim.physx.breakage_solver;

import std;
import bricksim.utils.logging;
import bricksim.utils.matrix_serialization;
import bricksim.vendor;

namespace bricksim {

using Eigen::Dynamic;
using Eigen::HouseholderQR;
using Eigen::Index;
using Eigen::Lower;
using Eigen::Map;
using Eigen::Matrix;
using Eigen::Matrix2d;
using Eigen::Matrix3d;
using Eigen::MatrixXd;
using Eigen::Ref;
using Eigen::SelfAdjointEigenSolver;
using Eigen::SimplicialLDLT;
using Eigen::SparseMatrix;
using Eigen::Triplet;
using Eigen::Vector2d;
using Eigen::Vector3d;
using Eigen::VectorXd;
using Matrix3x6d = Matrix<double, 3, 6>;
using Matrix6d = Matrix<double, 6, 6>;
using Matrix6x12d = Matrix<double, 6, 12>;
using Matrix12d = Matrix<double, 12, 12>;
using MatrixX2d = Matrix<double, Dynamic, 2>;
using MatrixX3d = Matrix<double, Dynamic, 3>;
using RowVector6d = Matrix<double, 1, 6>;
using Vector6d = Matrix<double, 6, 1>;
using Vector12d = Matrix<double, 12, 1>;

// A clutch is overloaded iff its relaxation v (in units of mu F_0) exceeds
// this. On 1,390 recorded impact solves the relaxations of overloaded clutches
// were at least 5e-3; holding clutches have zero relaxation.
export constexpr double OverloadTolerance = 1e-3;
// Penalty of the relaxation in the merged potential, rho / ((mu F_0)^2 w_t).
// The merged solution approaches the lexicographic one (minimal relaxation,
// then minimal energy) as this grows; its active set is the starting point of
// the exact limit below. On the recorded impact solves the merged relaxations
// were within 4e-3 of the minimal relaxation, and holding clutches got up to
// 1e-4.
constexpr double RelaxationPenalty = 1e6;
// Pass limit of the frozen-normal-force iteration. On the recorded impact
// solves all converged within 8 passes; at the limit the last pass is used.
constexpr int MaxNormalForcePasses = 10;
// Passes stop when the normal force of slipping contact points changes by at
// most this, in units of F_0. Through the friction limits this bounds the
// error of v by about the same amount.
constexpr double NormalForcePassTolerance = 1e-4;
constexpr int MaxNewtonIterations = 100;
// Newton stops when every component of the gradient (N, or N m divided by the
// rotation scale) is at most this times max(F_0, |b*|) plus its rounding
// floor 1e-14 times the largest stiffness times |q|.
constexpr double GradientTolerance = 1e-10;
constexpr double RoundingFloor = 1e-14;
// Added to the Hessian diagonal, relative to its largest entry: the Hessian
// is singular along motions no contact resists at the current iterate.
constexpr double HessianRegularization = 1e-12;
constexpr int MaxLineSearchEvaluations = 30;
// The line search stops when the directional derivative is at most this
// fraction of its value at the start of the step.
constexpr double LineSearchSlopeTolerance = 1e-3;
// Trial step lengths stay this fraction of the bracket away from its ends.
constexpr double LineSearchBracketMargin = 1e-14;
// Hardening of each contact point beyond its friction limit: the friction
// force is the projection of the elastic force onto the friction triangle
// plus this fraction of the excess. Without it, the potential is flat along
// slip directions that a fully slipping clutch does not resist (twist at
// pure axial slip, where the triangle leaves no tangential friction),
// and Newton's method drifted along them for 100 iterations on recorded
// pull-out frames. It changes forces by about 1e-9 times the elastic
// excess.
constexpr double FrictionHardening = 1e-9;
// Friction limits are at least this times mu F_0, so that the friction
// triangle of a separated wall (zero limit) does not shrink to a point.
constexpr double MinFrictionLimit = 1e-12;
// Newton's method for one clutch's relaxation rises monotonically from 0; it
// stops after this many iterations or when its step is at most this times
// max(1, v).
constexpr int MaxRelaxationIterations = 100;
constexpr double RelaxationStepTolerance = 1e-15;
// The solver does not resolve friction limits below this times mu F_0, as at
// a separated wall; in the utilization they count as that much.
constexpr double UtilizationLimitFloor = 1e-3;
// Lexicographic relaxation. The minimal relaxation (Stage 2) and the minimal
// energy at it (Stage 3) are the limit rho -> infinity of the merged
// solution. On the active set of a merged solution (the regions of the
// contact points, the closed walls and face vertices, the relaxed clutches)
// the limit solves a linear system, and a certificate of the optimality
// conditions on that active set makes the result exact.
//
// The kernel of the active set's stiffness (the collapse mechanisms) comes
// from block inverse iteration on its factorization shifted by this,
// relative to the largest diagonal entry.
constexpr double KernelShift = 1e-12;
constexpr int KernelIterations = 3;
// Ritz values at most this times the largest diagonal entry span the
// kernel. The softest elastic mode on the recorded solves was 6.5e-8 of it.
constexpr double KernelTolerance = 1e-10;
// The two fixed start vectors of the inverse iteration have the entries
// frac((i + 1) (j + 2) KernelSeedStep) - 1/2 (golden-ratio sequence).
constexpr double KernelSeedStep = 0.6180339887498949;
// Kernel directions whose coupling to the relaxed clutches has an eigenvalue
// of N^T C C^T N below this, relative to the largest, move no relaxed clutch;
// their components of the mechanism are zero.
constexpr double KernelCouplingCutoff = 1e-14;
// Iterative refinement of the elastic displacement against the shift, which
// would otherwise bias soft elastic modes by shift / stiffness
constexpr int RefinementSteps = 2;
// The limit is accepted if the optimality conditions on its active set hold
// to this, relative to the slides, friction limits and preload.
constexpr double CertificateTolerance = 1e-7;
// Penalties (relative, as RelaxationPenalty) of further merged solves when
// the first active set fails the certificate. Near collapse the small
// relaxation of the merged solve can open contacts that the exact answer
// keeps closed; a larger penalty removes that.
constexpr std::array<double, 2> EscalatedPenalties{1e8, 1e10};
// Last exact attempt: Stage 3 at zero relaxation, accepted if Newton
// converges within this many iterations and the hardening carries at most
// this force (N), so zero relaxation is feasible to that accuracy.
constexpr int ZeroRelaxationIterations = 30;
constexpr double ZeroRelaxationExcess = 1e-7;

// A link joins two parts: a clutch (stud part i, hole part j) or a face
// contact (part i, whose face normal points to part j). Its transform maps the
// parts' micro-displacements [q_i; q_j] to the micro-displacement of part j
// relative to part i at the link origin, in the link frame (z along the stud
// axis or face normal): translation (m) and rotation times the rotation scale
// (m).
export struct BreakageLink {
	int part_i{};
	int part_j{};
	Matrix6x12d transform{};
};

// Geometry of the contact points and face contacts of one connected
// component, fixed per topology.
export struct BreakageGeometry {
	int num_parts{};
	int num_clutches{};
	// Clutch links (index = clutch index), then face contact links
	std::vector<BreakageLink> links{};
	// Contact points of clutch k: [clutch_point_offsets[k],
	// clutch_point_offsets[k + 1])
	std::vector<int> clutch_point_offsets{};
	// Position (m) and inward unit normal (toward the stud axis) of each
	// contact point in its link frame, on the interface plane z = 0;
	// num_clutch_points x 2
	MatrixX2d point_positions{};
	MatrixX2d point_normals{};
	// Balanced preload of each contact point, N
	VectorXd preload{};
	// Vertices of face link num_clutches + c: [face_vertex_offsets[c],
	// face_vertex_offsets[c + 1])
	std::vector<int> face_vertex_offsets{};
	// Vertex positions in their link frame, on the face plane z = 0, m;
	// num_face_vertices x 2
	MatrixX2d face_vertex_positions{};
	// Centers of mass in the component frame, m, num_parts x 3
	MatrixX3d centers_of_mass{};
	// Micro-displacements hold rotations times this length, m
	double rotation_scale{1.0};

	int num_clutch_points() const {
		return clutch_point_offsets.back();
	}
	int num_face_vertices() const {
		return face_vertex_offsets.back();
	}
	int num_face_links() const {
		return static_cast<int>(face_vertex_offsets.size()) - 1;
	}
};

export void to_json(nlohmann::ordered_json &j, const BreakageGeometry &g) {
	Matrix<int, Dynamic, 2> link_parts(static_cast<Index>(g.links.size()), 2);
	Matrix<double, Dynamic, 72> link_transforms(
	    static_cast<Index>(g.links.size()), 72);
	for (std::size_t l = 0; l < g.links.size(); ++l) {
		link_parts(l, 0) = g.links[l].part_i;
		link_parts(l, 1) = g.links[l].part_j;
		link_transforms.row(l) =
		    Map<const Matrix<double, 1, 72>>(g.links[l].transform.data());
	}
	j = nlohmann::ordered_json{
	    {"num_parts", g.num_parts},
	    {"num_clutches", g.num_clutches},
	    {"link_parts", matrix_to_json(link_parts)},
	    {"link_transforms", matrix_to_json(link_transforms)},
	    {"clutch_point_offsets", g.clutch_point_offsets},
	    {"point_positions", matrix_to_json(g.point_positions)},
	    {"point_normals", matrix_to_json(g.point_normals)},
	    {"preload", matrix_to_json(g.preload)},
	    {"face_vertex_offsets", g.face_vertex_offsets},
	    {"face_vertex_positions", matrix_to_json(g.face_vertex_positions)},
	    {"centers_of_mass", matrix_to_json(g.centers_of_mass)},
	    {"rotation_scale", g.rotation_scale},
	};
}

export void from_json(const nlohmann::ordered_json &j, BreakageGeometry &g) {
	j.at("num_parts").get_to(g.num_parts);
	j.at("num_clutches").get_to(g.num_clutches);
	auto link_parts =
	    json_to_matrix<Matrix<int, Dynamic, 2>>(j.at("link_parts"));
	auto link_transforms =
	    json_to_matrix<Matrix<double, Dynamic, 72>>(j.at("link_transforms"));
	g.links.resize(static_cast<std::size_t>(link_parts.rows()));
	for (std::size_t l = 0; l < g.links.size(); ++l) {
		g.links[l].part_i = link_parts(l, 0);
		g.links[l].part_j = link_parts(l, 1);
		Map<Matrix<double, 1, 72>>(g.links[l].transform.data()) =
		    link_transforms.row(l);
	}
	j.at("clutch_point_offsets").get_to(g.clutch_point_offsets);
	g.point_positions = json_to_matrix<MatrixX2d>(j.at("point_positions"));
	g.point_normals = json_to_matrix<MatrixX2d>(j.at("point_normals"));
	g.preload = json_to_matrix<VectorXd>(j.at("preload"));
	j.at("face_vertex_offsets").get_to(g.face_vertex_offsets);
	g.face_vertex_positions =
	    json_to_matrix<MatrixX2d>(j.at("face_vertex_positions"));
	g.centers_of_mass = json_to_matrix<MatrixX3d>(j.at("centers_of_mass"));
	j.at("rotation_scale").get_to(g.rotation_scale);
}

// Contact laws. Compliances are inverse contact stiffnesses, m/N; only their
// ratios affect forces, relaxations and verdicts.
export struct BreakageContactModel {
	double friction_coefficient{};
	// Nominal preload F_0 of a contact point, N; relaxations are in units of
	// mu F_0
	double preload_force{};
	double axial_compliance{};
	double radial_compliance{};
	double tangential_compliance{};
	double face_compliance{};
	// Friction limit mu (F_0^(f) + F_r) of the current normal force instead of
	// mu F_0^(f)
	bool coulomb{true};

	bool operator==(const BreakageContactModel &) const = default;
};

export struct BreakageSolverInfo {
	// Every Newton solve reached its tolerance
	bool converged{false};
	// Newton solves with the normal forces in the friction limits frozen
	int passes{0};
	// The last pass left the normal force of slipping points unchanged
	bool normal_force_converged{false};
	// Largest change of the normal force of a slipping point in the last
	// pass, in units of F_0
	double normal_force_change{0.0};
	int newton_iterations{0};
	int line_search_evaluations{0};
	// Largest gradient component at the end (N, or N m divided by the
	// rotation scale): the equilibrium residual
	double residual{0.0};
	// Active sets whose limit was computed, summed over the passes (zero when
	// no contact point slipped)
	int active_set_solves{0};
	// Every pass's relaxation is certified minimal; otherwise a pass kept its
	// merged solution
	bool relaxation_certified{true};
	// Largest violation of the optimality conditions of an accepted limit (or
	// of the best rejected one), relative to the slides, friction limits and
	// preload
	double certificate_violation{0.0};

	std::string to_string() const {
		return std::format("Converged: {}\n"
		                   "Passes: {}\n"
		                   "Normal force converged: {}\n"
		                   "Normal force change: {}\n"
		                   "Newton iterations: {}\n"
		                   "Line search evaluations: {}\n"
		                   "Residual: {}\n"
		                   "Active-set solves: {}\n"
		                   "Relaxation certified: {}\n"
		                   "Certificate violation: {}",
		                   converged, passes, normal_force_converged,
		                   normal_force_change, newton_iterations,
		                   line_search_evaluations, residual, active_set_solves,
		                   relaxation_certified, certificate_violation);
	}
};

export void to_json(nlohmann::ordered_json &j, const BreakageSolverInfo &info) {
	j = nlohmann::ordered_json{
	    {"converged", info.converged},
	    {"passes", info.passes},
	    {"normal_force_converged", info.normal_force_converged},
	    {"normal_force_change", info.normal_force_change},
	    {"newton_iterations", info.newton_iterations},
	    {"line_search_evaluations", info.line_search_evaluations},
	    {"residual", info.residual},
	    {"active_set_solves", info.active_set_solves},
	    {"relaxation_certified", info.relaxation_certified},
	    {"certificate_violation", info.certificate_violation},
	};
}

export void from_json(const nlohmann::ordered_json &j,
                      BreakageSolverInfo &info) {
	j.at("converged").get_to(info.converged);
	j.at("passes").get_to(info.passes);
	j.at("normal_force_converged").get_to(info.normal_force_converged);
	j.at("normal_force_change").get_to(info.normal_force_change);
	j.at("newton_iterations").get_to(info.newton_iterations);
	j.at("line_search_evaluations").get_to(info.line_search_evaluations);
	j.at("residual").get_to(info.residual);
	j.at("active_set_solves").get_to(info.active_set_solves);
	j.at("relaxation_certified").get_to(info.relaxation_certified);
	j.at("certificate_violation").get_to(info.certificate_violation);
}

struct SolverWorkspace {
	// Hessian over the free degrees of freedom, lower triangle, with the
	// solver's fixed pattern; empty until the first solve
	SparseMatrix<double> hessian{};
	// Owns its symbolic analysis of the pattern
	std::unique_ptr<SimplicialLDLT<SparseMatrix<double>>> ldlt{};

	SolverWorkspace() = default;
	~SolverWorkspace() = default;
	SolverWorkspace(const SolverWorkspace &) {
		// Rebuilt on use
	}
	SolverWorkspace &operator=(const SolverWorkspace &o) {
		if (this != &o) {
			hessian = SparseMatrix<double>{};
			ldlt.reset();
		}
		return *this;
	}
	SolverWorkspace(SolverWorkspace &&) noexcept = default;
	SolverWorkspace &operator=(SolverWorkspace &&) noexcept = default;
};

// The micro-displacements of the last solve warm-start the next one; results
// do not depend on them.
export struct BreakageSolverState {
	bool has_state{false};
	// Micro-displacements, 6 per part: translation of the center of mass (m)
	// and rotation times the rotation scale (m)
	VectorXd q{};
	SolverWorkspace workspace{};

	void reset() {
		*this = {};
	}
};

export void to_json(nlohmann::ordered_json &j, const BreakageSolverState &s) {
	j = nlohmann::ordered_json{
	    {"has_state", s.has_state},
	    {"q", matrix_to_json(s.q)},
	};
}

export void from_json(const nlohmann::ordered_json &j, BreakageSolverState &s) {
	j.at("has_state").get_to(s.has_state);
	s.q = json_to_matrix<VectorXd>(j.at("q"));
}

export struct BreakageSolverResult {
	BreakageSolverInfo info{};
	// Relaxation v of each clutch, in units of mu F_0
	VectorXd relaxation{};
	// Utilization of each clutch: the largest friction force F_a + |F_t| over
	// friction limit among its contact points, the limit being mu times the
	// final normal force (Coulomb) or the preload (Tresca)
	VectorXd utilization{};
	// (F_a, F_r, F_t) of each contact point on its stud part, N; F_r is the
	// change of the normal force from the preload
	VectorXd point_forces{};
	// Compressive force at each face vertex, N
	VectorXd face_forces{};
	// b - b*: the part of the load that no internal force can balance (its
	// net wrench), in the units of b
	VectorXd unbalanced_load{};
};

// Breakage solver in reduced form. The unknowns q are the micro-displacements
// of the parts, 6 per part; part 0 is held. Each contact point f of a clutch
// has the slides e_f = (e_a, e_r, e_t): axial, radial (toward the stud axis)
// and tangential motion of the hole part relative to the stud part, and each
// face vertex the gap change g (> 0 opens); both are linear in q.
//
// The result, per solve:
//   Stage 1. b* = b minus its net wrench (orthogonal projection onto the
//            loads that internal forces can balance).
//   Stage 2. The minimal relaxation: the smallest sum of v_k^2 over v >= 0
//            for which an equilibrium exists when the friction limits of
//            clutch k are raised by mu F_0 v_k.
//   Stage 3. The forces of minimal energy at that relaxation.
// The friction limits are c_f = mu Nbar_f + mu F_0 v_k, with the normal
// forces Nbar frozen in each pass: the preload in the first pass, then the
// normal forces of the previous pass, until they stop changing.
//
// The algorithm, per pass:
//   1. Minimize over q the merged potential
//        Pi(q) = sum_f [k_r/2 max(0, iota_f + e_r)^2 + h_f(e_a, e_t; c_f)]
//              + sum_v k_c/2 max(0, -g_v)^2 + b*^T q,
//      with each clutch's term maximized over its relaxation v_k >= 0 with
//      -rho/2 v_k^2. The radial term gives the normal force
//      N = k_r max(0, iota + e_r) (iota = F_0^(f) / k_r): the wall opens
//      at N = 0. h is the potential of the friction triangle
//      {F_a >= 0, F_a + |F_t| <= c} with compliances w_a and w_t: its
//      gradient, the friction force, is the elastic force projected onto the
//      triangle. The maximization over v_k is the dual of the minimal
//      relaxation with a penalty: v_k grows with the clutch's total slip, and
//      rho -> infinity gives Stages 2 and 3.
//   2. If no clutch relaxed, step 1's solution is exact. Otherwise take the
//      limit rho -> infinity on step 1's active set: there the gradient is
//      affine, g = H_e q + C v + r0 (H_e the stiffness with the regions
//      fixed, C the coupling of the relaxed clutches), and
//      q = rho q2 + q3 + ... gives H_e q2 = 0 (q2 a collapse mechanism),
//      v = C^T q2 and H_e q3 + C v + r0 = 0, solved with a kernel basis N of
//      H_e: (N^T C C^T N) z = -N^T r0, q2 = N z. This active-set solution is
//      accepted if the optimality conditions hold on the active set (a
//      certificate); the forces are then the affine model's at q3.
//   3. Otherwise merged solves with larger penalties supply further active
//      sets, then Stage 3 at zero relaxation is tried; if all fail, the pass
//      keeps step 1's solution and reports it as not certified.
// Newton's method with an exact line search minimizes Pi; the Hessian has a
// fixed sparsity pattern per topology.
export class BreakageSolver {
  public:
	BreakageSolver(BreakageGeometry geometry, BreakageContactModel model)
	    : geometry_(std::move(geometry)), model_(model) {
		const BreakageGeometry &g = geometry_;
		if (static_cast<int>(g.clutch_point_offsets.size()) !=
		        g.num_clutches + 1 ||
		    static_cast<int>(g.links.size()) !=
		        g.num_clutches + g.num_face_links() ||
		    g.point_positions.rows() != g.num_clutch_points() ||
		    g.point_normals.rows() != g.num_clutch_points() ||
		    g.preload.size() != g.num_clutch_points() ||
		    g.face_vertex_positions.rows() != g.num_face_vertices() ||
		    g.centers_of_mass.rows() != g.num_parts) {
			throw std::invalid_argument("BreakageSolver: invalid geometry");
		}
		num_dofs_ = 6 * g.num_parts;
		build_point_rows_();
		build_rigid_motions_();
		build_hessian_pattern_();
		double w_a = model_.axial_compliance;
		double w_t = model_.tangential_compliance;
		s_a_ = std::sqrt(w_a);
		s_t_ = std::sqrt(w_t);
		// Unit-limit friction triangle in coordinates scaled by W^(1/2):
		// vertices (0, s_t), (0, -s_t), (s_a, 0)
		vertices_ = {Vector2d{0.0, s_t_}, Vector2d{0.0, -s_t_},
		             Vector2d{s_a_, 0.0}};
		double m = std::hypot(s_a_, s_t_);
		edges_ = {
		    Edge{1, 0, Vector2d{-1.0, 0.0}, 0.0},
		    Edge{0, 2, Vector2d{s_t_, s_a_} / m, s_a_ * s_t_ / m},
		    Edge{1, 2, Vector2d{s_t_, -s_a_} / m, s_a_ * s_t_ / m},
		};
		double mu_F = model_.friction_coefficient * model_.preload_force;
		rho_ = RelaxationPenalty * mu_F * mu_F * w_t;
		min_friction_limit_ = std::max(MinFrictionLimit * mu_F,
		                               std::numeric_limits<double>::min());
		max_stiffness_ =
		    std::max({1.0 / w_a, 1.0 / w_t, 1.0 / model_.radial_compliance,
		              1.0 / model_.face_compliance});
	}

	const BreakageGeometry &geometry() const {
		return geometry_;
	}

	BreakageSolverResult solve(const VectorXd &b,
	                           BreakageSolverState &state) const {
		if (b.size() != num_dofs_) {
			throw std::invalid_argument("b dimension mismatch");
		}
		const BreakageGeometry &g = geometry_;
		BreakageSolverResult result;
		// 1. Projection onto the loads with zero net wrench
		VectorXd b_star =
		    b - rigid_ * (rigid_normal_inverse_ * (rigid_.transpose() * b));
		result.unbalanced_load = b - b_star;
		state.has_state = true;
		if (state.q.size() != num_dofs_) {
			state.q.setZero(num_dofs_);
		}
		VectorXd &q = state.q;
		q.head<6>().setZero();
		SolverWorkspace &ws = state.workspace;
		if (!ws.ldlt || ws.hessian.rows() != num_free_) {
			ws.hessian = hessian_pattern_;
			ws.ldlt = std::make_unique<SimplicialLDLT<SparseMatrix<double>>>();
			ws.ldlt->analyzePattern(ws.hessian);
		}
		if (num_free_ == 0) {
			result.info.converged = true;
			result.info.normal_force_converged = true;
			return result;
		}
		double load_scale =
		    std::max(model_.preload_force, b_star.cwiseAbs().maxCoeff());

		double mu = model_.friction_coefficient;
		VectorXd normal_force = g.preload;
		Evaluation ev;
		BreakageSolverInfo &info = result.info;
		info.converged = true;
		Potential merged{.rho = rho_};
		for (info.passes = 1;; ++info.passes) {
			VectorXd friction_limits = mu * normal_force;
			bool solved = newton_(q, friction_limits, b_star, load_scale,
			                      merged, MaxNewtonIterations, ws, ev, info);
			if (!solved) {
				info.converged = false;
				log_warn("BreakageSolver: Newton did not converge, residual "
				         "{:.3e} after {} iterations",
				         info.residual, info.newton_iterations);
				break;
			}
			if (g.num_clutches > 0 && ev.relaxation.maxCoeff() > 0.0) {
				lexicographic_(q, friction_limits, b_star, load_scale, ws, ev,
				               info);
			}
			if (!model_.coulomb) {
				info.normal_force_converged = true;
				break;
			}
			// Points whose force depends on the friction limit, with the frozen
			// or the new normal force
			info.normal_force_change = 0.0;
			double mu_F = mu * model_.preload_force;
			for (int k = 0; k < g.num_clutches; ++k) {
				for (int f = g.clutch_point_offsets[k];
				     f < g.clutch_point_offsets[k + 1]; ++f) {
					double limit_new =
					    mu * ev.normal_force(f) + mu_F * ev.relaxation(k);
					bool slipping = ev.slipping[f] ||
					                friction_(ev.slides[f](0), ev.slides[f](2),
					                          limit_new, FrictionHardening)
					                    .slipping;
					if (slipping) {
						info.normal_force_change = std::max(
						    info.normal_force_change,
						    std::abs(ev.normal_force(f) - normal_force(f)) /
						        model_.preload_force);
					}
				}
			}
			info.normal_force_converged =
			    info.normal_force_change <= NormalForcePassTolerance;
			if (info.normal_force_converged ||
			    info.passes == MaxNormalForcePasses) {
				break;
			}
			normal_force = ev.normal_force;
		}
		if (info.converged && !info.normal_force_converged) {
			log_warn("BreakageSolver: normal force still changing by {:.2e} "
			         "after {} passes, using the last pass",
			         info.normal_force_change, info.passes);
		}
		result.relaxation = ev.relaxation;
		int num_points = g.num_clutch_points();
		result.point_forces.resize(3 * num_points);
		for (int f = 0; f < num_points; ++f) {
			result.point_forces(3 * f) = ev.friction_force[f](0);
			result.point_forces(3 * f + 1) = ev.normal_force(f) - g.preload(f);
			result.point_forces(3 * f + 2) = ev.friction_force[f](1);
		}
		result.face_forces = ev.face_force;
		double limit_floor = mu * model_.preload_force * UtilizationLimitFloor;
		result.utilization.setZero(g.num_clutches);
		for (int k = 0; k < g.num_clutches; ++k) {
			for (int f = g.clutch_point_offsets[k];
			     f < g.clutch_point_offsets[k + 1]; ++f) {
				Vector3d forces = result.point_forces.segment<3>(3 * f);
				double friction = forces(0) + std::abs(forces(2));
				double normal = g.preload(f);
				if (model_.coulomb) {
					normal += forces(1);
				}
				double limit = std::max(mu * normal, limit_floor);
				result.utilization(k) =
				    std::max(result.utilization(k), friction / limit);
			}
		}
		return result;
	}

  private:
	struct Edge {
		int start;
		int end;
		// Outward unit normal and offset of the unit-limit edge:
		// normal . F <= offset
		Vector2d normal;
		double offset;
	};

	struct FrictionResponse {
		// Derivative of the friction force with respect to the slides (e_a, e_t)
		Matrix2d stiffness{Matrix2d::Zero()};
		// Friction force (F_a, F_t) on the stud part, N
		Vector2d force{Vector2d::Zero()};
		// Derivative of limit_slope with respect to (e_a, e_t)
		Vector2d limit_gradient{Vector2d::Zero()};
		// First and second derivatives of the friction potential with respect
		// to the limit c: the slip work per unit limit and its rate
		double limit_slope{0.0};
		double limit_curvature{0.0};
		// Distance of the elastic force from the triangle, in coordinates
		// scaled by W^(-1/2)
		double distance{0.0};
		// Where the projection lies: 0 inside the triangle, 1 + edge index, or
		// 4 + vertex index
		int region{0};
		// The force depends on the limit: the point slips
		bool slipping{false};
	};

	// Per-point and per-clutch results of one evaluation of the gradient
	struct Evaluation {
		VectorXd gradient{};
		std::vector<Vector3d> slides{};
		VectorXd normal_force{};
		std::vector<Vector2d> friction_force{};
		std::vector<char> slipping{};
		std::vector<signed char> region{};
		std::vector<double> distance{};
		VectorXd face_force{};
		VectorXd relaxation{};
		// Derivative of each clutch's generalized force (in its link frame)
		// with respect to its relaxation; set with the Hessian
		std::vector<Vector6d> coupling{};
	};

	// Variant of the potential: each clutch's relaxation either maximized
	// with the penalty rho or fixed (Stage 3), and the friction hardening
	struct Potential {
		double rho{};
		double hardening{FrictionHardening};
		const VectorXd *relaxation{nullptr};
	};

	// Limit rho -> infinity of a merged solution on its active set
	struct ActiveSetSolution {
		bool certified{false};
		// Largest relative violation of the optimality conditions
		double violation{std::numeric_limits<double>::infinity()};
		VectorXd relaxation{};
		// Micro-displacements of the elastic part q3 and of the mechanism q2
		VectorXd elastic{};
		VectorXd mechanism{};
	};

	// Inverse Gram matrix of the component's rigid motions
	Matrix6d rigid_normal_inverse_{};
	// Rigid motions of the whole component, num_dofs x 6
	Matrix<double, Dynamic, 6> rigid_{};
	std::array<Vector2d, 3> vertices_{};
	std::array<Edge, 3> edges_{};
	double s_a_{};
	double s_t_{};
	double rho_{};
	double min_friction_limit_{};
	double max_stiffness_{};

	BreakageGeometry geometry_;
	BreakageContactModel model_;
	int num_dofs_{};
	int num_free_{};
	// Rows of the slides (e_a, e_r, e_t) of each contact point in terms of its
	// link's relative micro-displacement
	std::vector<Matrix3x6d> point_rows_{};
	// Row of the gap change of each face vertex
	std::vector<RowVector6d> vertex_rows_{};
	// Offset of each part's degrees of freedom in the Hessian; -1 for the held
	// part 0
	std::vector<int> dof_offsets_{};
	SparseMatrix<double> hessian_pattern_{};
	// Index into the Hessian's values of each entry of each link's 12x12 block,
	// -1 for entries of the held part or the upper triangle
	std::vector<std::array<int, 144>> link_positions_{};
	std::vector<int> diagonal_positions_{};

	void build_point_rows_() {
		const BreakageGeometry &g = geometry_;
		double s = g.rotation_scale;
		point_rows_.resize(static_cast<std::size_t>(g.num_clutch_points()));
		for (int f = 0; f < g.num_clutch_points(); ++f) {
			double p_x = g.point_positions(f, 0);
			double p_y = g.point_positions(f, 1);
			double n_x = g.point_normals(f, 0);
			double n_y = g.point_normals(f, 1);
			// e_dir = dir . (translation + rotation x p) with the rotation
			// stored times s: dir . translation + (p x dir) . rotation / s
			Matrix3x6d &C = point_rows_[f];
			C << 0.0, 0.0, 1.0, p_y / s, -p_x / s, 0.0,               //
			    n_x, n_y, 0.0, 0.0, 0.0, (p_x * n_y - p_y * n_x) / s, //
			    -n_y, n_x, 0.0, 0.0, 0.0, (p_x * n_x + p_y * n_y) / s;
		}
		vertex_rows_.resize(static_cast<std::size_t>(g.num_face_vertices()));
		for (int v = 0; v < g.num_face_vertices(); ++v) {
			double p_x = g.face_vertex_positions(v, 0);
			double p_y = g.face_vertex_positions(v, 1);
			vertex_rows_[v] << 0.0, 0.0, 1.0, p_y / s, -p_x / s, 0.0;
		}
	}

	void build_rigid_motions_() {
		const BreakageGeometry &g = geometry_;
		double s = g.rotation_scale;
		Vector3d center = g.centers_of_mass.colwise().mean();
		rigid_.setZero(num_dofs_, 6);
		for (int i = 0; i < g.num_parts; ++i) {
			Vector3d r = g.centers_of_mass.row(i).transpose() - center;
			rigid_.block<3, 3>(6 * i, 0).setIdentity();
			// A rotation omega (stored times s) moves the center of mass by
			// omega x r = -[r]x omega
			rigid_.block<3, 3>(6 * i, 3) =
			    -r.asSkewSymmetric().toDenseMatrix() / s;
			rigid_.block<3, 3>(6 * i + 3, 3).setIdentity();
		}
		rigid_normal_inverse_ = (rigid_.transpose() * rigid_).inverse();
	}

	void build_hessian_pattern_() {
		const BreakageGeometry &g = geometry_;
		dof_offsets_.assign(static_cast<std::size_t>(g.num_parts), -1);
		for (int i = 1; i < g.num_parts; ++i) {
			dof_offsets_[i] = 6 * (i - 1);
		}
		num_free_ = 6 * (g.num_parts - 1);
		std::vector<Triplet<double>> triplets;
		auto add_block = [&](int row_part, int col_part) {
			int r0 = dof_offsets_[row_part];
			int c0 = dof_offsets_[col_part];
			if (r0 < 0 || c0 < 0) {
				return;
			}
			for (int r = 0; r < 6; ++r) {
				for (int c = 0; c < 6; ++c) {
					if (r0 + r >= c0 + c) {
						triplets.emplace_back(r0 + r, c0 + c, 0.0);
					}
				}
			}
		};
		for (int i = 1; i < g.num_parts; ++i) {
			add_block(i, i);
		}
		for (const BreakageLink &link : g.links) {
			add_block(link.part_i, link.part_j);
			add_block(link.part_j, link.part_i);
		}
		hessian_pattern_.resize(num_free_, num_free_);
		// Duplicates are summed to zero
		hessian_pattern_.setFromTriplets(triplets.begin(), triplets.end());
		hessian_pattern_.makeCompressed();
		auto position = [&](int row, int col) -> int {
			const int *outer = hessian_pattern_.outerIndexPtr();
			const int *inner = hessian_pattern_.innerIndexPtr();
			const int *begin = inner + outer[col];
			const int *end = inner + outer[col + 1];
			const int *it = std::lower_bound(begin, end, row);
			if (it == end || *it != row) {
				throw std::logic_error("BreakageSolver: Hessian pattern entry "
				                       "missing");
			}
			return static_cast<int>(it - inner);
		};
		link_positions_.resize(g.links.size());
		for (std::size_t l = 0; l < g.links.size(); ++l) {
			const BreakageLink &link = g.links[l];
			std::array<int, 144> &positions = link_positions_[l];
			for (int r = 0; r < 12; ++r) {
				for (int c = 0; c < 12; ++c) {
					int r0 = dof_offsets_[r < 6 ? link.part_i : link.part_j];
					int c0 = dof_offsets_[c < 6 ? link.part_i : link.part_j];
					int row = r0 + r % 6;
					int col = c0 + c % 6;
					positions[12 * r + c] = (r0 < 0 || c0 < 0 || row < col)
					                            ? -1
					                            : position(row, col);
				}
			}
		}
		diagonal_positions_.resize(static_cast<std::size_t>(num_free_));
		for (int d = 0; d < num_free_; ++d) {
			diagonal_positions_[d] = position(d, d);
		}
	}

	// Friction response of a contact point with slides (e_a, e_t) and
	// friction limit `limit`. In coordinates y = W^(-1/2) e (W = diag(w_a,
	// w_t)),
	// the friction potential is |y|^2 / 2 - dist(y, T)^2 / 2 for the scaled
	// triangle T, and the scaled force is the projection of y onto T.
	FrictionResponse friction_(double e_a, double e_t, double limit,
	                           double hardening) const {
		double c = std::max(limit, min_friction_limit_);
		FrictionResponse r;
		Vector2d y{e_a / s_a_, e_t / s_t_};
		// The closest point lies on an edge whose half-plane y violates
		Vector2d p = y;
		int region = 0; // 0 interior, 1 + edge, 4 + vertex
		double best = std::numeric_limits<double>::infinity();
		for (int e = 0; e < 3; ++e) {
			const Edge &edge = edges_[e];
			if (edge.normal.dot(y) <= c * edge.offset) {
				continue;
			}
			Vector2d a = c * vertices_[edge.start];
			Vector2d d = c * (vertices_[edge.end] - vertices_[edge.start]);
			double t = std::clamp((y - a).dot(d) / d.squaredNorm(), 0.0, 1.0);
			Vector2d point = a + t * d;
			double distance = (y - point).squaredNorm();
			if (distance < best) {
				best = distance;
				p = point;
				region = t <= 0.0 ? 4 + edge.start
				                  : (t >= 1.0 ? 4 + edge.end : 1 + e);
			}
		}
		Matrix2d jacobian = Matrix2d::Identity();
		Vector2d gradient = Vector2d::Zero();
		if (region >= 4) {
			const Vector2d &vertex = vertices_[region - 4];
			jacobian.setZero();
			r.limit_slope = vertex.dot(y) - c * vertex.squaredNorm();
			r.limit_curvature = -vertex.squaredNorm();
			gradient = vertex;
			r.slipping = true;
		} else if (region >= 1) {
			const Edge &edge = edges_[region - 1];
			jacobian -= edge.normal * edge.normal.transpose();
			r.limit_slope =
			    edge.offset * (edge.normal.dot(y) - c * edge.offset);
			r.limit_curvature = -edge.offset * edge.offset;
			gradient = edge.offset * edge.normal;
			// F_a = 0 does not depend on the limit
			r.slipping = edge.offset > 0.0;
		}
		r.region = region;
		r.distance = region > 0 ? std::sqrt(best) : 0.0;
		// Hardening: the minimizing slip shrinks by 1 / (1 + epsilon), so the
		// force gains k = epsilon / (1 + epsilon) of the excess y - p and the
		// derivatives with respect to the limit scale by 1 - k.
		double k = hardening;
		p += k * (y - p);
		jacobian = (1.0 - k) * jacobian + k * Matrix2d::Identity();
		r.limit_slope *= 1.0 - k;
		r.limit_curvature *= 1.0 - k;
		gradient *= 1.0 - k;
		Vector2d scale_inv{1.0 / s_a_, 1.0 / s_t_};
		r.force = scale_inv.cwiseProduct(p);
		r.stiffness =
		    scale_inv.asDiagonal() * jacobian * scale_inv.asDiagonal();
		r.limit_gradient = scale_inv.cwiseProduct(gradient);
		return r;
	}

	// Relaxation of clutch k for the given slides: maximizes
	// sum_f h_f(e_f; c_f + mu F_0 v) - rho v^2 / 2 over v >= 0. The
	// derivative mu F_0 sum_f dh_f/dc - rho v is convex, decreasing and piecewise
	// linear in v, so Newton's method from v = 0 increases monotonically to the
	// root.
	double relaxation_(int k, const std::vector<Vector3d> &slides,
	                   const VectorXd &friction_limits,
	                   const Potential &potential) const {
		const BreakageGeometry &g = geometry_;
		double mu_F = model_.friction_coefficient * model_.preload_force;
		double rho = potential.rho;
		double v = 0.0;
		for (int iteration = 0; iteration < MaxRelaxationIterations;
		     ++iteration) {
			double slope = 0.0;
			double curvature = 0.0;
			for (int f = g.clutch_point_offsets[k];
			     f < g.clutch_point_offsets[k + 1]; ++f) {
				FrictionResponse r = friction_(slides[f](0), slides[f](2),
				                               friction_limits(f) + mu_F * v,
				                               potential.hardening);
				slope += r.limit_slope;
				curvature += r.limit_curvature;
			}
			double derivative = mu_F * slope - rho * v;
			if (derivative <= 0.0) {
				break;
			}
			double step = derivative / (rho - mu_F * mu_F * curvature);
			v += step;
			if (step <= RelaxationStepTolerance * std::max(1.0, v)) {
				break;
			}
		}
		return v;
	}

	// Generalized force (6) of clutch link k at relative micro-displacement u,
	// its derivative if hessian is set, and the per-point results in ev.
	Vector6d clutch_response_(int k, const Vector6d &u,
	                          const VectorXd &friction_limits,
	                          const Potential &potential, Matrix6d *hessian,
	                          Evaluation &ev) const {
		const BreakageGeometry &g = geometry_;
		double mu_F = model_.friction_coefficient * model_.preload_force;
		double k_r = 1.0 / model_.radial_compliance;
		int begin = g.clutch_point_offsets[k];
		int end = g.clutch_point_offsets[k + 1];
		for (int f = begin; f < end; ++f) {
			ev.slides[f] = point_rows_[f] * u;
		}
		double v = potential.relaxation
		               ? (*potential.relaxation)(k)
		               : relaxation_(k, ev.slides, friction_limits, potential);
		ev.relaxation(k) = v;
		Vector6d force = Vector6d::Zero();
		Vector6d coupling = Vector6d::Zero();
		double curvature = 0.0;
		for (int f = begin; f < end; ++f) {
			const Vector3d &e = ev.slides[f];
			double overlap = model_.radial_compliance * g.preload(f) + e(1);
			double normal = k_r * std::max(0.0, overlap);
			FrictionResponse r = friction_(
			    e(0), e(2), friction_limits(f) + mu_F * v, potential.hardening);
			ev.normal_force(f) = normal;
			ev.friction_force[f] = r.force;
			ev.slipping[f] = r.slipping;
			ev.region[f] = static_cast<signed char>(r.region);
			ev.distance[f] = r.distance;
			const Matrix3x6d &C = point_rows_[f];
			force += C.transpose() * Vector3d{r.force(0), normal, r.force(1)};
			if (hessian) {
				Matrix3d D = Matrix3d::Zero();
				D(0, 0) = r.stiffness(0, 0);
				D(0, 2) = r.stiffness(0, 1);
				D(2, 0) = r.stiffness(1, 0);
				D(2, 2) = r.stiffness(1, 1);
				D(1, 1) = overlap > 0.0 ? k_r : 0.0;
				*hessian += C.transpose() * D * C;
				coupling += C.transpose() * Vector3d{r.limit_gradient(0), 0.0,
				                                     r.limit_gradient(1)};
				curvature += r.limit_curvature;
			}
		}
		if (hessian) {
			coupling *= mu_F;
			ev.coupling[k] = coupling;
			if (!potential.relaxation && v > 0.0) {
				*hessian += coupling * coupling.transpose() /
				            (potential.rho - mu_F * mu_F * curvature);
			}
		}
		return force;
	}

	// Generalized force of face link c (link index num_clutches + c).
	Vector6d face_response_(int c, const Vector6d &u, Matrix6d *hessian,
	                        Evaluation &ev) const {
		const BreakageGeometry &g = geometry_;
		double k_c = 1.0 / model_.face_compliance;
		Vector6d force = Vector6d::Zero();
		for (int v = g.face_vertex_offsets[c]; v < g.face_vertex_offsets[c + 1];
		     ++v) {
			const RowVector6d &row = vertex_rows_[v];
			double gap = row.dot(u);
			double compression = k_c * std::max(0.0, -gap);
			ev.face_force(v) = compression;
			force -= compression * row.transpose();
			if (hessian && gap < 0.0) {
				*hessian += k_c * row.transpose() * row;
			}
		}
		return force;
	}

	Vector12d link_dofs_(const BreakageLink &link, const VectorXd &x) const {
		Vector12d out;
		out.head<6>() = x.segment<6>(6 * link.part_i);
		out.tail<6>() = x.segment<6>(6 * link.part_j);
		return out;
	}

	// Gradient of Pi at q (all parts) into ev, and the Hessian over the free
	// degrees of freedom into hessian if set.
	void evaluate_(const VectorXd &q, const VectorXd &friction_limits,
	               const VectorXd &b_star, const Potential &potential,
	               SparseMatrix<double> *hessian, Evaluation &ev) const {
		const BreakageGeometry &g = geometry_;
		ev.gradient = b_star;
		if (hessian) {
			std::fill_n(hessian->valuePtr(), hessian->nonZeros(), 0.0);
		}
		for (std::size_t l = 0; l < g.links.size(); ++l) {
			const BreakageLink &link = g.links[l];
			Vector6d u = link.transform * link_dofs_(link, q);
			Matrix6d H = Matrix6d::Zero();
			Matrix6d *H_ptr = hessian ? &H : nullptr;
			int index = static_cast<int>(l);
			Vector6d force =
			    index < g.num_clutches
			        ? clutch_response_(index, u, friction_limits, potential,
			                           H_ptr, ev)
			        : face_response_(index - g.num_clutches, u, H_ptr, ev);
			Vector12d generalized = link.transform.transpose() * force;
			ev.gradient.segment<6>(6 * link.part_i) += generalized.head<6>();
			ev.gradient.segment<6>(6 * link.part_j) += generalized.tail<6>();
			if (hessian) {
				Matrix12d block =
				    link.transform.transpose() * H * link.transform;
				double *values = hessian->valuePtr();
				const std::array<int, 144> &positions = link_positions_[l];
				for (int r = 0; r < 12; ++r) {
					for (int c = 0; c < 12; ++c) {
						int pos = positions[12 * r + c];
						if (pos >= 0) {
							values[pos] += block(r, c);
						}
					}
				}
			}
		}
	}

	// Directional derivative of Pi along d at q + alpha d, from the links'
	// relative micro-displacements u0 at q and du along d.
	double slope_(double alpha, const std::vector<Vector6d> &u0,
	              const std::vector<Vector6d> &du,
	              const VectorXd &friction_limits, const Potential &potential,
	              double load_slope, Evaluation &ev) const {
		const BreakageGeometry &g = geometry_;
		double slope = load_slope;
		for (std::size_t l = 0; l < g.links.size(); ++l) {
			Vector6d u = u0[l] + alpha * du[l];
			int index = static_cast<int>(l);
			Vector6d force =
			    index < g.num_clutches
			        ? clutch_response_(index, u, friction_limits, potential,
			                           nullptr, ev)
			        : face_response_(index - g.num_clutches, u, nullptr, ev);
			slope += du[l].dot(force);
		}
		return slope;
	}

	// Sizes the per-point and per-clutch results of ev.
	void resize_(Evaluation &ev) const {
		const BreakageGeometry &g = geometry_;
		auto num_points = static_cast<std::size_t>(g.num_clutch_points());
		ev.slides.resize(num_points);
		ev.normal_force.resize(g.num_clutch_points());
		ev.friction_force.resize(num_points);
		ev.slipping.resize(num_points);
		ev.region.resize(num_points);
		ev.distance.resize(num_points);
		ev.face_force.resize(g.num_face_vertices());
		ev.relaxation.resize(g.num_clutches);
		ev.coupling.resize(static_cast<std::size_t>(g.num_clutches));
	}

	// Minimizes the potential for the frozen friction limits from q; ev holds the
	// results at the returned q. Returns whether the gradient reached the
	// tolerance within max_iterations.
	bool newton_(VectorXd &q, const VectorXd &friction_limits,
	             const VectorXd &b_star, double load_scale,
	             const Potential &potential, int max_iterations,
	             SolverWorkspace &ws, Evaluation &ev,
	             BreakageSolverInfo &info) const {
		const BreakageGeometry &g = geometry_;
		resize_(ev);
		std::vector<Vector6d> u0(g.links.size());
		std::vector<Vector6d> du(g.links.size());
		VectorXd d = VectorXd::Zero(num_dofs_);
		for (int iteration = 0;; ++iteration) {
			evaluate_(q, friction_limits, b_star, potential, &ws.hessian, ev);
			VectorXd gradient = ev.gradient.tail(num_free_);
			info.residual = gradient.cwiseAbs().maxCoeff();
			double tolerance =
			    GradientTolerance * load_scale +
			    RoundingFloor * max_stiffness_ * q.cwiseAbs().maxCoeff();
			if (info.residual <= tolerance) {
				return true;
			}
			if (iteration == max_iterations) {
				return false;
			}
			++info.newton_iterations;
			double *values = ws.hessian.valuePtr();
			double diagonal_max = 0.0;
			for (int pos : diagonal_positions_) {
				diagonal_max = std::max(diagonal_max, values[pos]);
			}
			double regularization =
			    HessianRegularization * std::max(diagonal_max, 1.0);
			for (int pos : diagonal_positions_) {
				values[pos] += regularization;
			}
			ws.ldlt->factorize(ws.hessian);
			if (ws.ldlt->info() != Eigen::Success) {
				return false;
			}
			d.tail(num_free_) = -ws.ldlt->solve(gradient);
			// Exact line search: the directional derivative is monotone and
			// piecewise linear in the step length.
			double slope_0 = d.tail(num_free_).dot(gradient);
			if (!(slope_0 < 0.0)) {
				return false;
			}
			for (std::size_t l = 0; l < g.links.size(); ++l) {
				const BreakageLink &link = g.links[l];
				u0[l] = link.transform * link_dofs_(link, q);
				du[l] = link.transform * link_dofs_(link, d);
			}
			double load_slope = b_star.dot(d);
			double alpha = 1.0;
			double slope_1 =
			    slope_(1.0, u0, du, friction_limits, potential, load_slope, ev);
			++info.line_search_evaluations;
			if (slope_1 > 0.0) {
				// Illinois regula falsi on [lo, hi] with slope(lo) < 0 < slope(hi)
				double lo = 0.0;
				double hi = 1.0;
				double slope_lo = slope_0;
				double slope_hi = slope_1;
				int side = 0;
				alpha = lo;
				for (int evaluation = 0; evaluation < MaxLineSearchEvaluations;
				     ++evaluation) {
					double a =
					    lo - slope_lo * (hi - lo) / (slope_hi - slope_lo);
					a = std::clamp(a, lo + LineSearchBracketMargin * (hi - lo),
					               hi - LineSearchBracketMargin * (hi - lo));
					double slope_a = slope_(a, u0, du, friction_limits,
					                        potential, load_slope, ev);
					++info.line_search_evaluations;
					if (std::abs(slope_a) <=
					    LineSearchSlopeTolerance * std::abs(slope_0)) {
						alpha = a;
						break;
					}
					if (slope_a < 0.0) {
						lo = a;
						slope_lo = slope_a;
						if (side == -1) {
							slope_hi *= 0.5;
						}
						side = -1;
					} else {
						hi = a;
						slope_hi = slope_a;
						if (side == 1) {
							slope_lo *= 0.5;
						}
						side = 1;
					}
					alpha = lo;
				}
				if (alpha <= 0.0) {
					return false;
				}
			}
			q += alpha * d;
		}
	}

	// Adds a link's generalized force (12) to out, a vector over the free
	// degrees of freedom.
	void scatter_(const BreakageLink &link, const Vector12d &generalized,
	              Ref<VectorXd> out) const {
		int offset_i = dof_offsets_[link.part_i];
		int offset_j = dof_offsets_[link.part_j];
		if (offset_i >= 0) {
			out.segment<6>(offset_i) += generalized.head<6>();
		}
		if (offset_j >= 0) {
			out.segment<6>(offset_j) += generalized.tail<6>();
		}
	}

	// Elastic force of the active set's affine model for a point in region
	// with scaled slides y and limit c, in scaled coordinates: y inside the
	// triangle, its projection onto the edge's line, or the vertex.
	Vector2d affine_projection_(int region, const Vector2d &y, double c) const {
		if (region >= 4) {
			return c * vertices_[region - 4];
		}
		if (region >= 1) {
			const Edge &edge = edges_[region - 1];
			return y - (edge.normal.dot(y) - c * edge.offset) * edge.normal;
		}
		return y;
	}

	// Friction slides (e_a, e_t) of a point in coordinates scaled by W^(-1/2)
	Vector2d scaled_(const Vector3d &e) const {
		return {e(0) / s_a_, e(2) / s_t_};
	}

	// Gradient of the active set's affine model (the regions, closed walls and
	// face vertices of active) at zero displacement and zero relaxation, over
	// the free degrees of freedom: b* plus the forces at zero slides with the
	// friction limits.
	VectorXd affine_constant_(const VectorXd &friction_limits,
	                          const VectorXd &b_star,
	                          const Evaluation &active) const {
		const BreakageGeometry &g = geometry_;
		VectorXd out = b_star.tail(num_free_);
		for (int k = 0; k < g.num_clutches; ++k) {
			Vector6d force = Vector6d::Zero();
			for (int f = g.clutch_point_offsets[k];
			     f < g.clutch_point_offsets[k + 1]; ++f) {
				double c = std::max(friction_limits(f), min_friction_limit_);
				Vector2d p =
				    affine_projection_(active.region[f], Vector2d::Zero(), c);
				double overlap = model_.radial_compliance * g.preload(f) +
				                 active.slides[f](1);
				double normal = overlap > 0.0 ? g.preload(f) : 0.0;
				force += point_rows_[f].transpose() *
				         Vector3d{p(0) / s_a_, normal, p(1) / s_t_};
			}
			const BreakageLink &link = g.links[k];
			scatter_(link, link.transform.transpose() * force, out);
		}
		return out;
	}

	// Slides of every contact point and gaps of every face vertex for the
	// micro-displacements x.
	void slides_(const VectorXd &x, std::vector<Vector3d> &slides,
	             VectorXd &gaps) const {
		const BreakageGeometry &g = geometry_;
		slides.resize(static_cast<std::size_t>(g.num_clutch_points()));
		gaps.resize(g.num_face_vertices());
		for (std::size_t l = 0; l < g.links.size(); ++l) {
			const BreakageLink &link = g.links[l];
			Vector6d u = link.transform * link_dofs_(link, x);
			int index = static_cast<int>(l);
			if (index < g.num_clutches) {
				for (int f = g.clutch_point_offsets[index];
				     f < g.clutch_point_offsets[index + 1]; ++f) {
					slides[f] = point_rows_[f] * u;
				}
			} else {
				int c = index - g.num_clutches;
				for (int v = g.face_vertex_offsets[c];
				     v < g.face_vertex_offsets[c + 1]; ++v) {
					gaps(v) = vertex_rows_[v].dot(u);
				}
			}
		}
	}

	// Limit rho -> infinity of the merged solution at q, whose results are in
	// active, on its
	// active set (see the class comment). Overwrites active with the
	// evaluation of the active set's stiffness, and ws's factorization.
	ActiveSetSolution solve_active_set_(const VectorXd &q,
	                                    const VectorXd &friction_limits,
	                                    const VectorXd &b_star,
	                                    SolverWorkspace &ws,
	                                    Evaluation &active) const {
		const BreakageGeometry &g = geometry_;
		ActiveSetSolution out;
		VectorXd merged_relaxation = active.relaxation;
		// The stiffness H_e: the regions at q without hardening and without
		// the relaxation terms, and the couplings of the clutches
		Potential fixed{
		    .rho = rho_, .hardening = 0.0, .relaxation = &merged_relaxation};
		evaluate_(q, friction_limits, b_star, fixed, &ws.hessian, active);
		SparseMatrix<double> stiffness = ws.hessian;
		double *values = ws.hessian.valuePtr();
		double diagonal_max = 1.0;
		for (int pos : diagonal_positions_) {
			diagonal_max = std::max(diagonal_max, values[pos]);
		}
		for (int pos : diagonal_positions_) {
			values[pos] += KernelShift * diagonal_max;
		}
		ws.ldlt->factorize(ws.hessian);
		if (ws.ldlt->info() != Eigen::Success) {
			return out;
		}
		std::vector<int> relaxed;
		for (int k = 0; k < g.num_clutches; ++k) {
			if (merged_relaxation(k) > 0.0) {
				relaxed.push_back(k);
			}
		}
		auto num_relaxed = static_cast<Index>(relaxed.size());
		MatrixXd coupling = MatrixXd::Zero(num_free_, num_relaxed);
		for (Index j = 0; j < num_relaxed; ++j) {
			const BreakageLink &link = g.links[relaxed[j]];
			scatter_(link,
			         link.transform.transpose() * active.coupling[relaxed[j]],
			         coupling.col(j));
		}
		VectorXd constant = affine_constant_(friction_limits, b_star, active);
		// Kernel of H_e: block inverse iteration from the couplings, q and two
		// fixed pseudo-random vectors, then Rayleigh-Ritz; small systems take
		// all directions
		MatrixXd block;
		if (num_relaxed + 3 >= num_free_) {
			block = MatrixXd::Identity(num_free_, num_free_);
		} else {
			block.resize(num_free_, num_relaxed + 3);
			block.leftCols(num_relaxed) = coupling;
			block.col(num_relaxed) = q.tail(num_free_);
			for (Index i = 0; i < num_free_; ++i) {
				for (Index j = 0; j < 2; ++j) {
					double x =
					    static_cast<double>((i + 1) * (j + 2)) * KernelSeedStep;
					block(i, num_relaxed + 1 + j) = x - std::floor(x) - 0.5;
				}
			}
			auto orthonormalize = [](MatrixXd &x) {
				HouseholderQR<MatrixXd> qr(x);
				x = qr.householderQ() * MatrixXd::Identity(x.rows(), x.cols());
			};
			orthonormalize(block);
			for (int iteration = 0; iteration < KernelIterations; ++iteration) {
				block = ws.ldlt->solve(block);
				orthonormalize(block);
			}
		}
		MatrixXd projected =
		    block.transpose() * (stiffness.selfadjointView<Lower>() * block);
		SelfAdjointEigenSolver<MatrixXd> ritz(projected);
		Index kernel_size = 0;
		while (kernel_size < ritz.eigenvalues().size() &&
		       ritz.eigenvalues()(kernel_size) <=
		           KernelTolerance * diagonal_max) {
			++kernel_size;
		}
		MatrixXd kernel = block * ritz.eigenvectors().leftCols(kernel_size);
		// Mechanism q2 = N z with (N^T C C^T N) z = -N^T r0, relaxation
		// C^T q2; directions that move no relaxed clutch get z = 0
		VectorXd mechanism = VectorXd::Zero(num_free_);
		VectorXd relaxation = VectorXd::Zero(num_relaxed);
		if (kernel_size > 0 && num_relaxed > 0) {
			MatrixXd kernel_coupling = kernel.transpose() * coupling;
			SelfAdjointEigenSolver<MatrixXd> normal(
			    kernel_coupling * kernel_coupling.transpose());
			double largest = normal.eigenvalues().cwiseAbs().maxCoeff();
			VectorXd z = normal.eigenvectors().transpose() *
			             (kernel.transpose() * constant);
			for (Index i = 0; i < z.size(); ++i) {
				double lambda = normal.eigenvalues()(i);
				z(i) = lambda > KernelCouplingCutoff * largest ? -z(i) / lambda
				                                               : 0.0;
			}
			z = normal.eigenvectors() * z;
			mechanism = kernel * z;
			relaxation = kernel_coupling.transpose() * z;
		}
		// Elastic part q3: H_e q3 = -(r0 + C v), with refinement against the
		// shift and without kernel components
		VectorXd rhs = -(constant + coupling * relaxation);
		VectorXd elastic = VectorXd::Zero(num_free_);
		for (int step = 0; step <= RefinementSteps; ++step) {
			VectorXd residual =
			    rhs - stiffness.selfadjointView<Lower>() * elastic;
			elastic += ws.ldlt->solve(residual);
			if (kernel_size > 0) {
				elastic -= kernel * (kernel.transpose() * elastic);
			}
		}
		out.relaxation = VectorXd::Zero(g.num_clutches);
		double most_negative = 0.0;
		for (Index j = 0; j < num_relaxed; ++j) {
			most_negative = std::min(most_negative, relaxation(j));
			out.relaxation(relaxed[j]) = std::max(relaxation(j), 0.0);
		}
		out.elastic = VectorXd::Zero(num_dofs_);
		out.elastic.tail(num_free_) = elastic;
		out.mechanism = VectorXd::Zero(num_dofs_);
		out.mechanism.tail(num_free_) = mechanism;
		out.violation = std::max(certificate_(friction_limits, out, active),
		                         -most_negative);
		out.certified = out.violation <= CertificateTolerance;
		return out;
	}

	// Largest violation of the optimality conditions of the solution on the
	// active set of active (regions, closed walls and face vertices),
	// relative to the slides, friction limits and preload. A point inside the
	// triangle does not move in the mechanism and its elastic force lies in
	// the triangle; a point on an edge moves along the edge's outward normal
	// (or not at all, with its elastic force outside the edge) and projects
	// onto the edge; a point at a vertex moves (or its elastic force lies)
	// in the vertex's normal cone. Closed walls and face vertices do not move
	// in the mechanism and press; open ones open (or stay, without pressure).
	double certificate_(const VectorXd &friction_limits,
	                    const ActiveSetSolution &solution,
	                    const Evaluation &active) const {
		const BreakageGeometry &g = geometry_;
		double mu_F = model_.friction_coefficient * model_.preload_force;
		std::vector<Vector3d> e3;
		std::vector<Vector3d> e2;
		VectorXd g3;
		VectorXd g2;
		slides_(solution.elastic, e3, g3);
		slides_(solution.mechanism, e2, g2);
		double tiny = std::numeric_limits<double>::min();
		double s2 = tiny;
		double s3 = tiny;
		double e2_max = tiny;
		double g2_max = tiny;
		for (int k = 0; k < g.num_clutches; ++k) {
			for (int f = g.clutch_point_offsets[k];
			     f < g.clutch_point_offsets[k + 1]; ++f) {
				double c = friction_limits(f) + mu_F * solution.relaxation(k);
				s2 = std::max(s2, scaled_(e2[f]).cwiseAbs().maxCoeff());
				s3 = std::max({s3, scaled_(e3[f]).cwiseAbs().maxCoeff(), c});
				e2_max = std::max(e2_max, e2[f].cwiseAbs().maxCoeff());
			}
		}
		for (Index v = 0; v < g2.size(); ++v) {
			g2_max = std::max(g2_max, std::abs(g2(v)));
		}
		double tol = CertificateTolerance;
		double worst = 0.0;
		auto put = [&worst](double violation) {
			worst = std::max(worst, violation);
		};
		double F_0 = model_.preload_force;
		for (int k = 0; k < g.num_clutches; ++k) {
			for (int f = g.clutch_point_offsets[k];
			     f < g.clutch_point_offsets[k + 1]; ++f) {
				double c =
				    std::max(friction_limits(f) + mu_F * solution.relaxation(k),
				             min_friction_limit_);
				Vector2d y3 = scaled_(e3[f]);
				Vector2d y2 = scaled_(e2[f]);
				int region = active.region[f];
				if (region == 0) {
					put(y2.cwiseAbs().maxCoeff() / s2);
					for (const Edge &edge : edges_) {
						put((edge.normal.dot(y3) - c * edge.offset) / s3);
					}
				} else if (region <= 3) {
					const Edge &edge = edges_[region - 1];
					double sigma = edge.normal.dot(y2);
					put((y2 - sigma * edge.normal).cwiseAbs().maxCoeff() / s2);
					put(-sigma / s2);
					double excess = edge.normal.dot(y3) - c * edge.offset;
					if (std::abs(sigma) <= tol * s2) {
						put(-excess / s3);
					}
					Vector2d p = y3 - excess * edge.normal;
					Vector2d a = c * vertices_[edge.start];
					Vector2d d =
					    c * (vertices_[edge.end] - vertices_[edge.start]);
					double t = (p - a).dot(d) / d.squaredNorm();
					put(std::max(-t, t - 1.0));
				} else {
					const Vector2d &vertex = vertices_[region - 4];
					bool moves = y2.cwiseAbs().maxCoeff() > tol * s2;
					Vector2d u = moves ? y2 : Vector2d{y3 - c * vertex};
					double scale = moves ? s2 : s3;
					for (const Vector2d &other : vertices_) {
						put(u.dot(other - vertex) / scale);
					}
				}
				bool closed = model_.radial_compliance * g.preload(f) +
				                  active.slides[f](1) >
				              0.0;
				double normal =
				    g.preload(f) + e3[f](1) / model_.radial_compliance;
				if (closed) {
					put(std::abs(e2[f](1)) / e2_max);
					put(-normal / F_0);
				} else {
					put(e2[f](1) / e2_max);
					if (std::abs(e2[f](1)) <= tol * e2_max) {
						put(normal / F_0);
					}
				}
			}
		}
		for (Index v = 0; v < g2.size(); ++v) {
			if (active.face_force(v) > 0.0) {
				put(std::abs(g2(v)) / g2_max);
				put(g3(v) / (model_.face_compliance * F_0));
			} else {
				put(-g2(v) / g2_max);
				if (std::abs(g2(v)) <= tol * g2_max) {
					put(-g3(v) / (model_.face_compliance * F_0));
				}
			}
		}
		return worst;
	}

	// The results of an accepted active-set solution in ev: its forces at the
	// elastic displacement with the limits raised by the relaxation, the
	// slides of the elastic displacement, and its equilibrium residual.
	void accept_(const ActiveSetSolution &solution,
	             const VectorXd &friction_limits, const VectorXd &b_star,
	             const Evaluation &active, Evaluation &ev,
	             BreakageSolverInfo &info) const {
		const BreakageGeometry &g = geometry_;
		double mu_F = model_.friction_coefficient * model_.preload_force;
		resize_(ev);
		ev.relaxation = solution.relaxation;
		ev.gradient = b_star;
		for (std::size_t l = 0; l < g.links.size(); ++l) {
			const BreakageLink &link = g.links[l];
			Vector6d u = link.transform * link_dofs_(link, solution.elastic);
			int index = static_cast<int>(l);
			Vector6d force = Vector6d::Zero();
			if (index < g.num_clutches) {
				for (int f = g.clutch_point_offsets[index];
				     f < g.clutch_point_offsets[index + 1]; ++f) {
					Vector3d e = point_rows_[f] * u;
					ev.slides[f] = e;
					double c = std::max(friction_limits(f) +
					                        mu_F * solution.relaxation(index),
					                    min_friction_limit_);
					int region = active.region[f];
					Vector2d p = affine_projection_(region, scaled_(e), c);
					Vector2d friction{p(0) / s_a_, p(1) / s_t_};
					bool closed = model_.radial_compliance * g.preload(f) +
					                  active.slides[f](1) >
					              0.0;
					double normal =
					    closed ? g.preload(f) + e(1) / model_.radial_compliance
					           : 0.0;
					ev.normal_force(f) = normal;
					ev.friction_force[f] = friction;
					ev.region[f] = static_cast<signed char>(region);
					ev.distance[f] = 0.0;
					// Edge 0 (F_a = 0) does not depend on the limit
					ev.slipping[f] = region >= 2;
					force += point_rows_[f].transpose() *
					         Vector3d{friction(0), normal, friction(1)};
				}
			} else {
				int c = index - g.num_clutches;
				for (int v = g.face_vertex_offsets[c];
				     v < g.face_vertex_offsets[c + 1]; ++v) {
					double gap = vertex_rows_[v].dot(u);
					double compression = active.face_force(v) > 0.0
					                         ? -gap / model_.face_compliance
					                         : 0.0;
					ev.face_force(v) = compression;
					force -= compression * vertex_rows_[v].transpose();
				}
			}
			Vector12d generalized = link.transform.transpose() * force;
			ev.gradient.segment<6>(6 * link.part_i) += generalized.head<6>();
			ev.gradient.segment<6>(6 * link.part_j) += generalized.tail<6>();
		}
		info.residual = ev.gradient.tail(num_free_).cwiseAbs().maxCoeff();
	}

	// Largest friction force beyond its limit carried by the hardening, N.
	double hardening_force_(const Evaluation &ev) const {
		double distance = 0.0;
		for (double d : ev.distance) {
			distance = std::max(distance, d);
		}
		return FrictionHardening * distance / std::min(s_a_, s_t_);
	}

	// Replaces the merged solution in ev by the lexicographic one (see the
	// class comment). q, the merged displacement, is left for the next pass.
	void lexicographic_(const VectorXd &q, const VectorXd &friction_limits,
	                    const VectorXd &b_star, double load_scale,
	                    SolverWorkspace &ws, Evaluation &ev,
	                    BreakageSolverInfo &info) const {
		double mu_F = model_.friction_coefficient * model_.preload_force;
		double merged_residual = info.residual;
		Evaluation active = ev;
		VectorXd q_merged = q;
		double rho = rho_;
		double best = std::numeric_limits<double>::infinity();
		for (std::size_t attempt = 0; attempt <= EscalatedPenalties.size();
		     ++attempt) {
			if (attempt > 0) {
				double penalty = EscalatedPenalties[attempt - 1] * mu_F * mu_F *
				                 model_.tangential_compliance;
				q_merged *= penalty / rho;
				rho = penalty;
				Potential escalated{.rho = penalty,
				                    .hardening =
				                        FrictionHardening * rho_ / penalty};
				if (!newton_(q_merged, friction_limits, b_star, load_scale,
				             escalated, MaxNewtonIterations, ws, active,
				             info)) {
					break;
				}
				// Nothing slips with this penalty: the solution is exact
				if (active.relaxation.maxCoeff() <= 0.0) {
					ev = std::move(active);
					return;
				}
			}
			++info.active_set_solves;
			ActiveSetSolution solution = solve_active_set_(
			    q_merged, friction_limits, b_star, ws, active);
			best = std::min(best, solution.violation);
			if (solution.certified) {
				accept_(solution, friction_limits, b_star, active, ev, info);
				info.certificate_violation =
				    std::max(info.certificate_violation, solution.violation);
				return;
			}
		}
		// Stage 3 at zero relaxation
		VectorXd zero = VectorXd::Zero(geometry_.num_clutches);
		Potential stage3{.rho = rho_, .relaxation = &zero};
		VectorXd q_zero = q;
		if (newton_(q_zero, friction_limits, b_star, load_scale, stage3,
		            ZeroRelaxationIterations, ws, active, info) &&
		    hardening_force_(active) <= ZeroRelaxationExcess) {
			ev = std::move(active);
			return;
		}
		info.relaxation_certified = false;
		info.certificate_violation = std::max(info.certificate_violation, best);
		info.residual = merged_residual;
		log_warn("BreakageSolver: relaxation not certified minimal "
		         "(optimality violation {:.2e}), using the merged solution",
		         best);
	}
};

} // namespace bricksim
