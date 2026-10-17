export module bricksim.physx.breakage_solver;

import std;
import bricksim.utils.logging;
import bricksim.utils.matrix_serialization;
import bricksim.vendor;

namespace bricksim {

using Eigen::Dynamic;
using Eigen::Index;
using Eigen::Map;
using Eigen::Matrix;
using Eigen::Matrix2d;
using Eigen::Matrix3d;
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

// A clutch is overloaded iff its relaxation v (in units of mu PreloadedForce)
// exceeds this. On 1,390 recorded impact solves real overloads were at least
// 5e-3; holding clutches have zero exact relaxation, and the penalty below
// gives them up to 1e-4.
export constexpr double OverloadTolerance = 1e-3;
// Penalty of the relaxation, rho / ((mu F_ref)^2 w_t): v approaches the
// minimal relaxation as this grows. On the recorded impact solves 1e6 gave
// overloads within 2e-4 of it, and within 4e-3 (0.07%) with FrictionHardening.
constexpr double RelaxationPenalty = 1e6;
// Pass limit of the frozen-normal-force iteration. On the recorded impact
// solves all converged within 8 passes; at the limit the last pass is used.
constexpr int MaxRadialPasses = 10;
// Passes stop when the normal force of slipping contact points changes by at
// most this, in units of the reference preload. Through the friction limits
// this bounds the error of v by about the same amount.
constexpr double RadialPassTolerance = 1e-4;
constexpr int MaxNewtonIterations = 100;
// Newton stops when every component of the gradient (N, or N m divided by the
// rotation scale) is at most this times max(F_ref, |b*|) plus its rounding
// floor 1e-14 times the largest stiffness times |q|.
constexpr double GradientTolerance = 1e-10;
constexpr double RoundingFloor = 1e-14;
// Added to the Hessian diagonal, relative to its largest entry: the Hessian
// is singular along motions no contact resists at the current iterate.
constexpr double HessianRegularization = 1e-12;
constexpr int MaxLineSearchEvaluations = 30;
// Hardening of each contact point beyond its friction limit: the friction
// force is the projection of the elastic force onto the friction triangle
// plus this fraction of the excess. Without it, the potential is flat along
// slip directions that a fully slipping clutch does not resist (twist at
// pure axial slip, where the pyramid leaves no circumferential friction),
// and Newton's method drifted along them for 100 iterations on recorded
// pull-out frames. It changes forces by about 1e-9 times the elastic
// excess.
constexpr double FrictionHardening = 1e-9;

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

// Contact laws. Compliances are inverse contact stiffnesses, in units of the
// micro-displacement per N; only their ratios affect forces.
export struct BreakageContactModel {
	double friction_coefficient{};
	// Reference preload F_ref, N; overloads are in units of mu F_ref
	double preloaded_force{};
	double axial_compliance{};
	double radial_compliance{};
	double tangential_compliance{};
	double face_compliance{};
	// Friction limit mu (F0 + F_r) of the current normal force instead of
	// mu F0
	bool coulomb{true};
	// Circumferential friction F_t
	bool circumferential{true};
};

export struct BreakageSolverInfo {
	// Every Newton solve reached its tolerance
	bool converged{false};
	// Newton solves with the normal forces in the friction limits frozen
	int passes{0};
	// The last pass left the normal force of slipping points unchanged
	bool radial_converged{false};
	// Largest change of the normal force of a slipping point in the last
	// pass, in units of the reference preload
	double radial_change{0.0};
	int newton_iterations{0};
	int line_search_evaluations{0};
	// Largest gradient component at the end (N, or N m divided by the
	// rotation scale): the equilibrium residual
	double residual{0.0};

	std::string to_string() const {
		return std::format("Converged: {}\n"
		                   "Passes: {}\n"
		                   "Radial converged: {}\n"
		                   "Radial change: {}\n"
		                   "Newton iterations: {}\n"
		                   "Line search evaluations: {}\n"
		                   "Residual: {}",
		                   converged, passes, radial_converged, radial_change,
		                   newton_iterations, line_search_evaluations,
		                   residual);
	}
};

export void to_json(nlohmann::ordered_json &j, const BreakageSolverInfo &info) {
	j = nlohmann::ordered_json{
	    {"converged", info.converged},
	    {"passes", info.passes},
	    {"radial_converged", info.radial_converged},
	    {"radial_change", info.radial_change},
	    {"newton_iterations", info.newton_iterations},
	    {"line_search_evaluations", info.line_search_evaluations},
	    {"residual", info.residual},
	};
}

export void from_json(const nlohmann::ordered_json &j,
                      BreakageSolverInfo &info) {
	j.at("converged").get_to(info.converged);
	j.at("passes").get_to(info.passes);
	j.at("radial_converged").get_to(info.radial_converged);
	j.at("radial_change").get_to(info.radial_change);
	j.at("newton_iterations").get_to(info.newton_iterations);
	j.at("line_search_evaluations").get_to(info.line_search_evaluations);
	j.at("residual").get_to(info.residual);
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
	VectorXd q_{};
	// b - b*: the part of the load that no internal force can balance
	VectorXd slack_{};
	SolverWorkspace workspace_{};

	const VectorXd &q() const {
		return q_;
	}
	const VectorXd &s() const {
		return slack_;
	}
	void reset() {
		*this = {};
	}
};

export void to_json(nlohmann::ordered_json &j, const BreakageSolverState &s) {
	j = nlohmann::ordered_json{
	    {"has_state", s.has_state},
	    {"q", matrix_to_json(s.q_)},
	    {"slack", matrix_to_json(s.slack_)},
	};
}

export void from_json(const nlohmann::ordered_json &j, BreakageSolverState &s) {
	j.at("has_state").get_to(s.has_state);
	s.q_ = json_to_matrix<VectorXd>(j.at("q"));
	s.slack_ = json_to_matrix<VectorXd>(j.at("slack"));
}

export struct BreakageSolverResult {
	BreakageSolverInfo info{};
	// Relaxation v of each clutch, in units of mu PreloadedForce
	VectorXd overload{};
	// (F_a, F_r, F_t) of each contact point on its stud part, N; F_r is the
	// change of the normal force from the preload
	VectorXd point_forces{};
	// Compressive force at each face vertex, N
	VectorXd face_forces{};
};

// Breakage solver in reduced form. The unknowns q are the micro-displacements
// of the parts, 6 per part; part 0 is held. Each contact point f of a clutch
// has the slides e_f = (e_a, e_r, e_t): axial, radial (toward the stud axis)
// and circumferential motion of the hole part relative to the stud part, and
// each face vertex the gap change g (> 0 opens); both are linear in q. Per
// solve:
//   1. b* = b minus its net wrench (orthogonal projection onto the loads that
//      internal forces can balance).
// Then passes with the normal forces Nbar in the friction limits frozen (the
// preload in the first pass, then the normal forces of the previous pass):
//   2. Minimize over q the potential
//        Pi(q) = sum_f [k_r/2 max(0, iota_f + e_r)^2 + h_f(e_a, e_t; c_f)]
//              + sum_v k_c/2 max(0, -g_v)^2 + b*^T q,
//      with each clutch's term maximized over its relaxation v_k >= 0 with
//      -rho/2 v_k^2, c_f = mu Nbar_f + mu F_ref v_k. The radial term gives the
//      normal force N = k_r max(0, iota + e_r) (iota = F0 / k_r): the wall
//      opens at N = 0. h is the potential of the friction triangle
//      {F_a >= 0, F_a + |F_t| <= c} with compliances w_a and w_t: its gradient,
//      the friction force, is the elastic force projected onto the triangle.
//      The maximization over v_k is the dual of the minimal relaxation with a
//      penalty: v_k is the clutch's overload and grows with its total slip.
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
		double mu_F = model_.friction_coefficient * model_.preloaded_force;
		rho_ = RelaxationPenalty * mu_F * mu_F * w_t;
		min_cap_ = std::max(1e-12 * mu_F, std::numeric_limits<double>::min());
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
		state.slack_ = b - b_star;
		state.has_state = true;
		if (state.q_.size() != num_dofs_) {
			state.q_.setZero(num_dofs_);
		}
		VectorXd &q = state.q_;
		q.head<6>().setZero();
		SolverWorkspace &ws = state.workspace_;
		if (!ws.ldlt || ws.hessian.rows() != num_free_) {
			ws.hessian = hessian_pattern_;
			ws.ldlt = std::make_unique<SimplicialLDLT<SparseMatrix<double>>>();
			ws.ldlt->analyzePattern(ws.hessian);
		}
		if (num_free_ == 0) {
			result.info.converged = true;
			result.info.radial_converged = true;
			return result;
		}
		double load_scale =
		    std::max(model_.preloaded_force, b_star.cwiseAbs().maxCoeff());

		double mu = model_.friction_coefficient;
		VectorXd normal_force = g.preload;
		Evaluation ev;
		BreakageSolverInfo &info = result.info;
		info.converged = true;
		for (info.passes = 1;; ++info.passes) {
			VectorXd caps = mu * normal_force;
			bool solved = newton_(q, caps, b_star, load_scale, ws, ev, info);
			if (!solved) {
				info.converged = false;
				log_warn("BreakageSolver: Newton did not converge, residual "
				         "{:.3e} after {} iterations",
				         info.residual, info.newton_iterations);
				break;
			}
			if (!model_.coulomb) {
				info.radial_converged = true;
				break;
			}
			// Points whose force depends on the friction limit, with the frozen
			// or the new normal force
			info.radial_change = 0.0;
			double mu_F = mu * model_.preloaded_force;
			for (int k = 0; k < g.num_clutches; ++k) {
				for (int f = g.clutch_point_offsets[k];
				     f < g.clutch_point_offsets[k + 1]; ++f) {
					double cap_new =
					    mu * ev.normal_force(f) + mu_F * ev.relaxation(k);
					bool slipping =
					    ev.slipping[f] ||
					    friction_(ev.slides[f](0), ev.slides[f](2), cap_new)
					        .slipping;
					if (slipping) {
						info.radial_change = std::max(
						    info.radial_change,
						    std::abs(ev.normal_force(f) - normal_force(f)) /
						        model_.preloaded_force);
					}
				}
			}
			info.radial_converged = info.radial_change <= RadialPassTolerance;
			if (info.radial_converged || info.passes == MaxRadialPasses) {
				break;
			}
			normal_force = ev.normal_force;
		}
		if (info.converged && !info.radial_converged) {
			log_warn("BreakageSolver: normal force still changing by {:.2e} "
			         "after {} passes, using the last pass",
			         info.radial_change, info.passes);
		}
		result.overload = ev.relaxation;
		int num_points = g.num_clutch_points();
		result.point_forces.resize(3 * num_points);
		for (int f = 0; f < num_points; ++f) {
			result.point_forces(3 * f) = ev.friction_force[f](0);
			result.point_forces(3 * f + 1) = ev.normal_force(f) - g.preload(f);
			result.point_forces(3 * f + 2) = ev.friction_force[f](1);
		}
		result.face_forces = ev.face_force;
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
		// Friction force (F_a, F_t) on the stud part, N
		Vector2d force{Vector2d::Zero()};
		// Its derivative with respect to the slides (e_a, e_t)
		Matrix2d stiffness{Matrix2d::Zero()};
		// First and second derivatives of the friction potential with respect
		// to the limit c: the slip work per unit limit and its rate
		double cap_slope{0.0};
		double cap_curvature{0.0};
		// Derivative of cap_slope with respect to (e_a, e_t)
		Vector2d cap_gradient{Vector2d::Zero()};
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
		VectorXd face_force{};
		VectorXd relaxation{};
	};

	BreakageGeometry geometry_;
	BreakageContactModel model_;
	int num_dofs_{};
	int num_free_{};
	// Rows of the slides (e_a, e_r, e_t) of each contact point in terms of its
	// link's relative micro-displacement
	std::vector<Matrix3x6d> point_rows_{};
	// Row of the gap change of each face vertex
	std::vector<RowVector6d> vertex_rows_{};
	// Rigid motions of the whole component, num_dofs x 6, and the inverse of
	// their Gram matrix
	Matrix<double, Dynamic, 6> rigid_{};
	Matrix6d rigid_normal_inverse_{};
	// Offset of each part's degrees of freedom in the Hessian; -1 for the held
	// part 0
	std::vector<int> dof_offsets_{};
	SparseMatrix<double> hessian_pattern_{};
	// Index into the Hessian's values of each entry of each link's 12x12 block,
	// -1 for entries of the held part or the upper triangle
	std::vector<std::array<int, 144>> link_positions_{};
	std::vector<int> diagonal_positions_{};
	double s_a_{};
	double s_t_{};
	std::array<Vector2d, 3> vertices_{};
	std::array<Edge, 3> edges_{};
	double rho_{};
	double min_cap_{};
	double max_stiffness_{};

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
	// friction limit cap. In coordinates y = W^(-1/2) e (W = diag(w_a, w_t)),
	// the friction potential is |y|^2 / 2 - dist(y, T)^2 / 2 for the scaled
	// triangle T, and the scaled force is the projection of y onto T.
	FrictionResponse friction_(double e_a, double e_t, double cap) const {
		double c = std::max(cap, min_cap_);
		FrictionResponse r;
		if (!model_.circumferential) {
			// Segment 0 <= F_a <= c, with the hardening of the triangle case
			double k = FrictionHardening;
			double y = e_a / s_a_;
			double p = std::clamp(y, 0.0, c * s_a_);
			bool inside = y > 0.0 && y <= c * s_a_;
			r.force(0) = (p + k * (y - p)) / s_a_;
			r.stiffness(0, 0) = (inside ? 1.0 : k) / (s_a_ * s_a_);
			if (y > c * s_a_) {
				r.cap_slope = (1.0 - k) * (s_a_ * y - c * s_a_ * s_a_);
				r.cap_curvature = -(1.0 - k) * s_a_ * s_a_;
				r.cap_gradient(0) = 1.0 - k;
				r.slipping = true;
			}
			return r;
		}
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
			r.cap_slope = vertex.dot(y) - c * vertex.squaredNorm();
			r.cap_curvature = -vertex.squaredNorm();
			gradient = vertex;
			r.slipping = true;
		} else if (region >= 1) {
			const Edge &edge = edges_[region - 1];
			jacobian -= edge.normal * edge.normal.transpose();
			r.cap_slope = edge.offset * (edge.normal.dot(y) - c * edge.offset);
			r.cap_curvature = -edge.offset * edge.offset;
			gradient = edge.offset * edge.normal;
			// F_a = 0 does not depend on the limit
			r.slipping = edge.offset > 0.0;
		}
		// Hardening: the minimizing slip shrinks by 1 / (1 + epsilon), so the
		// force gains k = epsilon / (1 + epsilon) of the excess y - p and the
		// derivatives with respect to the limit scale by 1 - k.
		double k = FrictionHardening;
		p += k * (y - p);
		jacobian = (1.0 - k) * jacobian + k * Matrix2d::Identity();
		r.cap_slope *= 1.0 - k;
		r.cap_curvature *= 1.0 - k;
		gradient *= 1.0 - k;
		Vector2d scale_inv{1.0 / s_a_, 1.0 / s_t_};
		r.force = scale_inv.cwiseProduct(p);
		r.stiffness =
		    scale_inv.asDiagonal() * jacobian * scale_inv.asDiagonal();
		r.cap_gradient = scale_inv.cwiseProduct(gradient);
		return r;
	}

	// Relaxation of clutch k for the given slides: maximizes
	// sum_f h_f(e_f; caps_f + mu F_ref v) - rho v^2 / 2 over v >= 0. The
	// derivative mu F_ref sum_f dh_f/dc - rho v is convex, decreasing and piecewise
	// linear in v, so Newton's method from v = 0 increases monotonically to the
	// root.
	double relaxation_(int k, const std::vector<Vector3d> &slides,
	                   const VectorXd &caps) const {
		const BreakageGeometry &g = geometry_;
		double mu_F = model_.friction_coefficient * model_.preloaded_force;
		double v = 0.0;
		for (int iteration = 0; iteration < 100; ++iteration) {
			double slope = 0.0;
			double curvature = 0.0;
			for (int f = g.clutch_point_offsets[k];
			     f < g.clutch_point_offsets[k + 1]; ++f) {
				FrictionResponse r =
				    friction_(slides[f](0), slides[f](2), caps(f) + mu_F * v);
				slope += r.cap_slope;
				curvature += r.cap_curvature;
			}
			double derivative = mu_F * slope - rho_ * v;
			if (derivative <= 0.0) {
				break;
			}
			double step = derivative / (rho_ - mu_F * mu_F * curvature);
			v += step;
			if (step <= 1e-15 * std::max(1.0, v)) {
				break;
			}
		}
		return v;
	}

	// Generalized force (6) of clutch link k at relative micro-displacement u,
	// its derivative if hessian is set, and the per-point results in ev.
	Vector6d clutch_response_(int k, const Vector6d &u, const VectorXd &caps,
	                          Matrix6d *hessian, Evaluation &ev) const {
		const BreakageGeometry &g = geometry_;
		double mu_F = model_.friction_coefficient * model_.preloaded_force;
		double k_r = 1.0 / model_.radial_compliance;
		int begin = g.clutch_point_offsets[k];
		int end = g.clutch_point_offsets[k + 1];
		for (int f = begin; f < end; ++f) {
			ev.slides[f] = point_rows_[f] * u;
		}
		double v = relaxation_(k, ev.slides, caps);
		ev.relaxation(k) = v;
		Vector6d force = Vector6d::Zero();
		Vector6d coupling = Vector6d::Zero();
		double curvature = 0.0;
		for (int f = begin; f < end; ++f) {
			const Vector3d &e = ev.slides[f];
			double overlap = model_.radial_compliance * g.preload(f) + e(1);
			double normal = k_r * std::max(0.0, overlap);
			FrictionResponse r = friction_(e(0), e(2), caps(f) + mu_F * v);
			ev.normal_force(f) = normal;
			ev.friction_force[f] = r.force;
			ev.slipping[f] = r.slipping;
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
				coupling += C.transpose() *
				            Vector3d{r.cap_gradient(0), 0.0, r.cap_gradient(1)};
				curvature += r.cap_curvature;
			}
		}
		if (hessian && v > 0.0) {
			coupling *= mu_F;
			*hessian += coupling * coupling.transpose() /
			            (rho_ - mu_F * mu_F * curvature);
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
	void evaluate_(const VectorXd &q, const VectorXd &caps,
	               const VectorXd &b_star, SparseMatrix<double> *hessian,
	               Evaluation &ev) const {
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
			        ? clutch_response_(index, u, caps, H_ptr, ev)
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
	              const std::vector<Vector6d> &du, const VectorXd &caps,
	              double load_slope, Evaluation &ev) const {
		const BreakageGeometry &g = geometry_;
		double slope = load_slope;
		for (std::size_t l = 0; l < g.links.size(); ++l) {
			Vector6d u = u0[l] + alpha * du[l];
			int index = static_cast<int>(l);
			Vector6d force =
			    index < g.num_clutches
			        ? clutch_response_(index, u, caps, nullptr, ev)
			        : face_response_(index - g.num_clutches, u, nullptr, ev);
			slope += du[l].dot(force);
		}
		return slope;
	}

	// Minimizes Pi for the frozen limits caps from q; ev holds the results at
	// the returned q. Returns whether the gradient reached the tolerance.
	bool newton_(VectorXd &q, const VectorXd &caps, const VectorXd &b_star,
	             double load_scale, SolverWorkspace &ws, Evaluation &ev,
	             BreakageSolverInfo &info) const {
		const BreakageGeometry &g = geometry_;
		int num_points = g.num_clutch_points();
		ev.slides.resize(static_cast<std::size_t>(num_points));
		ev.normal_force.resize(num_points);
		ev.friction_force.resize(static_cast<std::size_t>(num_points));
		ev.slipping.resize(static_cast<std::size_t>(num_points));
		ev.face_force.resize(g.num_face_vertices());
		ev.relaxation.resize(g.num_clutches);
		std::vector<Vector6d> u0(g.links.size());
		std::vector<Vector6d> du(g.links.size());
		VectorXd d = VectorXd::Zero(num_dofs_);
		for (int iteration = 0;; ++iteration) {
			evaluate_(q, caps, b_star, &ws.hessian, ev);
			VectorXd gradient = ev.gradient.tail(num_free_);
			info.residual = gradient.cwiseAbs().maxCoeff();
			double tolerance =
			    GradientTolerance * load_scale +
			    RoundingFloor * max_stiffness_ * q.cwiseAbs().maxCoeff();
			if (info.residual <= tolerance) {
				return true;
			}
			if (iteration == MaxNewtonIterations) {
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
			double slope_1 = slope_(1.0, u0, du, caps, load_slope, ev);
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
					a = std::clamp(a, lo + 1e-14 * (hi - lo),
					               hi - 1e-14 * (hi - lo));
					double slope_a = slope_(a, u0, du, caps, load_slope, ev);
					++info.line_search_evaluations;
					if (std::abs(slope_a) <= 1e-3 * std::abs(slope_0)) {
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
};

} // namespace bricksim
