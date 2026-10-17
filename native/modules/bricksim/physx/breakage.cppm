export module bricksim.physx.breakage;

import std;
import bricksim.core.parts;
import bricksim.core.connections;
import bricksim.core.topology_types;
import bricksim.core.topology_capabilities;
import bricksim.physx.face_overlap_detection;
import bricksim.physx.polygon_clipping;
import bricksim.physx.breakage_solver;
import bricksim.utils.transforms;
import bricksim.utils.matrix_serialization;
import bricksim.utils.logging;
import bricksim.vendor;

namespace bricksim {

// Clutch friction limit at each contact point: mu times the current normal
// force F_0^(f) + F_r (Coulomb) when true, mu F_0^(f) (Tresca) when false.
// With the current normal force, the solver repeats its solve with the normal
// forces frozen at the previous result until they stop changing.
constexpr bool EnableCoulombClutchFriction = true;
// Iteration limit of the balanced-preload active set (build_system).
constexpr int MaxPreloadIterations = 100;
// Regularization of the balanced-preload least squares, relative to its O(1)
// normal matrix; it pins the displacements no contact point resists.
constexpr double PreloadRegularization = 1e-9;
// Lower bound of the rotation scale L0, m
constexpr double MinRotationScale = 1e-3;
// Lower bound of the load norm in the unbalanced fraction, N
constexpr double UnbalancedFractionLoadFloor = 1e-9;

using Eigen::ComputeFullU;
using Eigen::ComputeFullV;
using Eigen::Dynamic;
using Eigen::Index;
using Eigen::JacobiSVD;
using Eigen::Map;
using Eigen::Matrix;
using Eigen::Matrix3d;
using Eigen::MatrixBase;
using Eigen::Quaterniond;
using Eigen::RowMajor;
using Eigen::SimplicialLDLT;
using Eigen::SparseMatrix;
using Eigen::Triplet;
using Eigen::Vector2d;
using Eigen::Vector3d;
using Eigen::Vector4d;
using Eigen::VectorXd;
using MatrixX2d = Matrix<double, Dynamic, 2>;
using MatrixX3d = Matrix<double, Dynamic, 3>;
using MatrixX4d = Matrix<double, Dynamic, 4>;
using Vector6d = Matrix<double, 6, 1>;

Transformd fit_se3(const MatrixX4d &q0, const MatrixX3d &t0,
                   const MatrixX4d &qx, const MatrixX3d &tx,
                   const VectorXd &mass, double total_mass, double lambda_R) {
	Index N = mass.size();
	Vector3d t0_bar = t0.transpose() * mass / total_mass;
	Vector3d tx_bar = tx.transpose() * mass / total_mass;
	Matrix3d H =
	    ((t0.rowwise() - t0_bar.transpose()).array().colwise() * mass.array())
	        .matrix()
	        .transpose() *
	    (tx.rowwise() - tx_bar.transpose());
	Matrix3d K = Matrix3d::Zero();
	for (Index i = 0; i < N; ++i) {
		K += mass(i) * (Quaterniond{q0.row(i).transpose()} *
		                Quaterniond{qx.row(i).transpose()}.conjugate())
		                   .toRotationMatrix();
	}
	Matrix3d S = H + lambda_R * K;
	JacobiSVD<Matrix3d> svd{S, ComputeFullU | ComputeFullV};
	Matrix3d U = svd.matrixU();
	Matrix3d V = svd.matrixV();
	Matrix3d D = Matrix3d::Identity();
	if ((V * U.transpose()).determinant() < 0.0) {
		D(2, 2) = -1.0;
	}
	Matrix3d R = V * D * U.transpose();
	Vector3d t = tx_bar - R * t0_bar;
	Quaterniond q{R};
	q.normalize();
	return {q, t};
}

struct TwistFitResult {
	Vector3d w0;
	Vector3d v0;
	MatrixX3d v_W;
};

TwistFitResult fit_twist(const MatrixX3d &w, const MatrixX3d &v,
                         const MatrixX3d &c_CC, const Transformd &T_W_CC,
                         const VectorXd &mass, double total_mass,
                         double lambda_w) {
	const auto &[q_W_CC, t_W_CC] = T_W_CC;
	MatrixX3d c_W = (c_CC * q_W_CC.toRotationMatrix().transpose()).rowwise() +
	                t_W_CC.transpose();
	Vector3d r = c_W.transpose() * mass / total_mass;
	MatrixX3d d = c_W.rowwise() - r.transpose();
	MatrixX3d d_weighted = d.array().colwise() * mass.array();
	Matrix3d S = d.transpose() * d_weighted.matrix();
	Matrix3d LHS =
	    Matrix3d::Identity() * (S.trace() + lambda_w * total_mass) - S;
	Vector3d L;
	L.x() = d_weighted.col(1).dot(v.col(2)) - d_weighted.col(2).dot(v.col(1));
	L.y() = d_weighted.col(2).dot(v.col(0)) - d_weighted.col(0).dot(v.col(2));
	L.z() = d_weighted.col(0).dot(v.col(1)) - d_weighted.col(1).dot(v.col(0));
	Vector3d regularization = lambda_w * (w.transpose() * mass);
	Vector3d RHS = L + regularization;
	TwistFitResult result;
	result.w0 = LHS.ldlt().solve(RHS);
	result.v0 = v.transpose() * mass / total_mass;
	result.v_W =
	    d.rowwise().cross(-result.w0).rowwise() + result.v0.transpose();
	return result;
}

Vector3d so3_log_from_unit_quat(Quaterniond q) {
	// log-map branch threshold on s = ||q.vec|| = sin(theta/2)
	constexpr double kSmallS = 5e-5;
	q.normalize();
	// Pick shortest representation (theta in [0, pi]) except the pi case (w==0) which is ambiguous anyway.
	if (q.w() < 0.0)
		q.coeffs() *= -1.0;
	Vector3d v = q.vec();
	double s = v.norm(); // sin(theta/2)
	double w = q.w();    // cos(theta/2)
	if (s < kSmallS) {
		// theta/s = 2 + s^2/3 + 3 s^4/20 + O(s^6)
		double s2 = s * s;
		double s4 = s2 * s2;
		double theta_over_s = 2.0 + (s2 / 3.0) + (3.0 * s4 / 20.0);
		return theta_over_s * v;
	}
	double theta = 2.0 * std::atan2(s, w);
	return (theta / s) * v;
}

// Inverse of the left Jacobian of SO(3) in Barfoot's and Solà's convention,
// J(φ) = I + (1-cosθ)/θ^2 [φ]x + (θ-sinθ)/θ^3 [φ]x^2
Matrix3d so3_jacobian_inv(const Vector3d &phi) {
	// J^{-1} branch threshold on theta = ||phi||
	constexpr double kSmallTheta = 1e-4;
	Matrix3d Phi = phi.asSkewSymmetric();
	double theta2 = phi.squaredNorm();
	if (theta2 < kSmallTheta * kSmallTheta) {
		// c(θ) = 1/12 + θ^2/720 + θ^4/30240 + O(θ^6)
		double t2 = theta2;
		double t4 = t2 * t2;
		double c = (1.0 / 12.0) + (t2 / 720.0) + (t4 / 30240.0);
		return Matrix3d::Identity() - 0.5 * Phi + c * (Phi * Phi);
	}
	double theta = std::sqrt(theta2);
	double half = 0.5 * theta;
	double cot_half = std::cos(half) / std::sin(half);
	// c(θ) = 1/θ^2 - cot(θ/2)/(2θ)
	double c = (1.0 / theta2) - (cot_half / (2.0 * theta));
	return Matrix3d::Identity() - 0.5 * Phi + c * (Phi * Phi);
}

// Maps world vectors into the component frame of the previous step (rotation
// qm), corrected by the inverse left Jacobian of the step's rotation qm^-1 qp.
Matrix3d compute_frame_map(const Quaterniond &qm, const Quaterniond &qp) {
	// Relative rotation: R_rel = Rm^T Rp
	return so3_jacobian_inv(so3_log_from_unit_quat(qm.conjugate() * qp)) *
	       qm.toRotationMatrix().transpose();
}

template <class Derived>
MatrixX3d compute_L(const MatrixBase<Derived> &Iflat, const Quaterniond &q_W_CC,
                    const Vector3d &w0) {
	Vector3d w_CC = q_W_CC.conjugate() * w0;
	return (Iflat.template leftCols<3>() * w_CC.x() +
	        Iflat.template middleCols<3>(3) * w_CC.y() +
	        Iflat.template rightCols<3>() * w_CC.z()) *
	       q_W_CC.toRotationMatrix().transpose();
}

constexpr double TripletRelTol = 1e-14;
constexpr double TripletAbsTol = 1e-18;

template <class Derived>
double triplet_tol(const MatrixBase<Derived> &M, double rel = TripletRelTol,
                   double abs = TripletAbsTol) {
	double max_abs = M.cwiseAbs().maxCoeff();
	return std::max(abs, rel * max_abs);
}

template <class Derived>
void add_block_triplets(std::vector<Triplet<double>> &out, int row0, int col0,
                        const MatrixBase<Derived> &M, double tol = -1.0) {
	if (tol < 0.0) {
		tol = triplet_tol(M);
	}
	for (int r = 0; r < M.rows(); ++r) {
		for (int c = 0; c < M.cols(); ++c) {
			double v = M(r, c);
			if (std::abs(v) > tol) {
				out.emplace_back(row0 + r, col0 + c, v);
			}
		}
	}
}

// Parameters of the breakage model and its runtime. Compliances are inverse
// contact stiffnesses, m/N; only their ratios change forces, relaxations and
// verdicts.
export struct BreakageParameters {
	bool Enabled{true};
	// Compliance w_c of the face contact vertices
	double FaceCompliance{0.1};
	double ClutchAxialCompliance{1.0};
	double ClutchRadialCompliance{1.0};
	double ClutchTangentialCompliance{1.0};
	double FrictionCoefficient{0.2};
	// Nominal preload F_0 of a clutch contact point, N
	double PreloadForce{3.5};
	// A warning is logged when the unbalanced load (the net wrench of the
	// load) exceeds this fraction of the load
	double UnbalancedFractionWarn{0.1};
	bool DebugDump{false};
	// Time after a component's topology changes during which none of its
	// connections break, s
	double BreakageCooldownTime{0.05};
};

export void to_json(nlohmann::ordered_json &j,
                    const BreakageParameters &parameters) {
	j = {
	    {"enabled", parameters.Enabled},
	    {"face_compliance", parameters.FaceCompliance},
	    {"clutch_axial_compliance", parameters.ClutchAxialCompliance},
	    {"clutch_radial_compliance", parameters.ClutchRadialCompliance},
	    {"clutch_tangential_compliance", parameters.ClutchTangentialCompliance},
	    {"friction_coefficient", parameters.FrictionCoefficient},
	    {"preload_force", parameters.PreloadForce},
	    {"unbalanced_fraction_warn", parameters.UnbalancedFractionWarn},
	    {"debug_dump", parameters.DebugDump},
	    {"breakage_cooldown_time", parameters.BreakageCooldownTime},
	};
}

export void from_json(const nlohmann::ordered_json &j,
                      BreakageParameters &parameters) {
	j.at("enabled").get_to(parameters.Enabled);
	j.at("face_compliance").get_to(parameters.FaceCompliance);
	j.at("clutch_axial_compliance").get_to(parameters.ClutchAxialCompliance);
	j.at("clutch_radial_compliance").get_to(parameters.ClutchRadialCompliance);
	j.at("clutch_tangential_compliance")
	    .get_to(parameters.ClutchTangentialCompliance);
	j.at("friction_coefficient").get_to(parameters.FrictionCoefficient);
	j.at("preload_force").get_to(parameters.PreloadForce);
	j.at("unbalanced_fraction_warn").get_to(parameters.UnbalancedFractionWarn);
	j.at("debug_dump").get_to(parameters.DebugDump);
	j.at("breakage_cooldown_time").get_to(parameters.BreakageCooldownTime);
}

export class BreakageSystem {
  public:
	int num_parts() const {
		return num_parts_;
	}
	int num_clutches() const {
		return num_clutches_;
	}
	int num_clutch_points() const {
		return solver_->geometry().num_clutch_points();
	}
	int num_face_vertices() const {
		return solver_->geometry().num_face_vertices();
	}
	std::span<const PartId> part_ids() const {
		return pids_;
	}
	const std::unordered_map<PartId, int> &part_id_to_index() const {
		return pid_to_index_;
	}
	std::span<const ConnSegId> clutch_ids() const {
		return clutches_;
	}
	const std::unordered_map<ConnSegId, int> &clutch_id_to_index() const {
		return clutch_to_index_;
	}
	const VectorXd &mass() const {
		return mass_;
	}
	const BreakageGeometry &geometry() const {
		return solver_->geometry();
	}

	bool check_shape() const {
		return (num_parts_ > 0) && (num_clutches_ >= 0) &&
		       (pids_.size() == static_cast<std::size_t>(num_parts_)) &&
		       (pid_to_index_.size() == static_cast<std::size_t>(num_parts_)) &&
		       (clutches_.size() == static_cast<std::size_t>(num_clutches_)) &&
		       (clutch_to_index_.size() ==
		        static_cast<std::size_t>(num_clutches_)) &&
		       (total_mass_ > 0.0) && (mass_.size() == num_parts_) &&
		       (q_CC_.rows() == num_parts_) && (q_CC_.cols() == 4) &&
		       (c_CC_.rows() == num_parts_) && (c_CC_.cols() == 3) &&
		       (I_CC_.size() == static_cast<std::size_t>(num_parts_)) &&
		       (L0_ > 0.0) && (solver_.has_value()) &&
		       (solver_->geometry().num_parts == num_parts_) &&
		       (solver_->geometry().num_clutches == num_clutches_);
	}

  private:
	friend class BreakageChecker;
	friend void to_json(nlohmann::ordered_json &j, const BreakageSystem &sys);
	friend void from_json(const nlohmann::ordered_json &j, BreakageSystem &sys);

	int num_parts_{};
	int num_clutches_{};

	std::vector<PartId> pids_{};
	std::unordered_map<PartId, int> pid_to_index_{};
	std::vector<ConnSegId> clutches_{};
	std::unordered_map<ConnSegId, int> clutch_to_index_{};

	// Total mass, in kg
	double total_mass_{};
	// Masses, in kg, num_parts_ x 1
	VectorXd mass_{};
	// Orientations in the CC frame, as quaternions, each row is x,y,z,w, num_parts_ x 4
	MatrixX4d q_CC_{};
	// COM positions in the CC frame, in m, num_parts_ x 3
	MatrixX3d c_CC_{};
	// Inertia tensors in the CC frame, num_parts_ x 3 x 3
	std::vector<Matrix3d> I_CC_{};
	// Radius of gyration of the part centres of mass, m, at least
	// MinRotationScale: the rotation scale of micro-displacements and loads,
	// and the weight of the rotation terms in the rigid fits
	double L0_;

	BreakageContactModel model_{};
	std::optional<BreakageSolver> solver_{};

	auto I_CC_matrix() const {
		return Map<const Matrix<double, Dynamic, 9, RowMajor>>{
		    reinterpret_cast<const double *>(I_CC_.data()),
		    static_cast<Index>(I_CC_.size()), 9};
	}

	auto I_CC_matrix() {
		return Map<Matrix<double, Dynamic, 9, RowMajor>>{
		    reinterpret_cast<double *>(I_CC_.data()),
		    static_cast<Index>(I_CC_.size()), 9};
	}
};

export void to_json(nlohmann::ordered_json &j, const BreakageSystem &sys) {
	const BreakageContactModel &m = sys.model_;
	j = nlohmann::ordered_json{
	    {"num_parts", sys.num_parts_},
	    {"num_clutches", sys.num_clutches_},
	    {"part_ids", sys.pids_},
	    {"clutch_ids", sys.clutches_},
	    {"total_mass", sys.total_mass_},
	    {"mass", matrix_to_json(sys.mass_)},
	    {"q_CC", matrix_to_json(sys.q_CC_)},
	    {"c_CC", matrix_to_json(sys.c_CC_)},
	    {"I_CC", matrix_to_json(sys.I_CC_matrix())},
	    {"L0", sys.L0_},
	    {"contact_model",
	     {
	         {"friction_coefficient", m.friction_coefficient},
	         {"preload_force", m.preload_force},
	         {"axial_compliance", m.axial_compliance},
	         {"radial_compliance", m.radial_compliance},
	         {"tangential_compliance", m.tangential_compliance},
	         {"face_compliance", m.face_compliance},
	         {"coulomb", m.coulomb},
	     }},
	    {"geometry", sys.solver_->geometry()},
	};
}

export void from_json(const nlohmann::ordered_json &j, BreakageSystem &sys) {
	j.at("num_parts").get_to(sys.num_parts_);
	j.at("num_clutches").get_to(sys.num_clutches_);
	j.at("part_ids").get_to(sys.pids_);
	j.at("clutch_ids").get_to(sys.clutches_);
	j.at("total_mass").get_to(sys.total_mass_);
	sys.mass_ = json_to_matrix<VectorXd>(j.at("mass"));
	sys.q_CC_ = json_to_matrix<MatrixX4d>(j.at("q_CC"));
	sys.c_CC_ = json_to_matrix<MatrixX3d>(j.at("c_CC"));
	sys.I_CC_.resize(static_cast<std::size_t>(sys.num_parts_));
	sys.I_CC_matrix() =
	    json_to_matrix<Matrix<double, Dynamic, 9, RowMajor>>(j.at("I_CC"));
	j.at("L0").get_to(sys.L0_);
	const nlohmann::ordered_json &m = j.at("contact_model");
	m.at("friction_coefficient").get_to(sys.model_.friction_coefficient);
	m.at("preload_force").get_to(sys.model_.preload_force);
	m.at("axial_compliance").get_to(sys.model_.axial_compliance);
	m.at("radial_compliance").get_to(sys.model_.radial_compliance);
	m.at("tangential_compliance").get_to(sys.model_.tangential_compliance);
	m.at("face_compliance").get_to(sys.model_.face_compliance);
	m.at("coulomb").get_to(sys.model_.coulomb);
	sys.solver_.emplace(j.at("geometry").get<BreakageGeometry>(), sys.model_);

	// Rebuild index maps
	sys.pid_to_index_.clear();
	for (int i = 0; i < sys.num_parts_; ++i) {
		sys.pid_to_index_.emplace(sys.pids_[i], i);
	}
	sys.clutch_to_index_.clear();
	for (int i = 0; i < sys.num_clutches_; ++i) {
		sys.clutch_to_index_.emplace(sys.clutches_[i], i);
	}
}

export struct BreakageInitialInput {
	// Angular velocities of COMs, in rad/s, num_parts_ x 3
	MatrixX3d w{};
	// Linear velocities of COMs, in m/s, num_parts_ x 3
	MatrixX3d v{};
	// Orientations, as quaternions, each row is x,y,z,w, num_parts_ x 4
	MatrixX4d q{};
	// COM positions, in m, num_parts_ x 3
	MatrixX3d c{};

	bool check_shape(const BreakageSystem &sys) const {
		return (w.rows() == sys.num_parts()) && (w.cols() == 3) &&
		       (v.rows() == sys.num_parts()) && (v.cols() == 3) &&
		       (q.rows() == sys.num_parts()) && (q.cols() == 4) &&
		       (c.rows() == sys.num_parts()) && (c.cols() == 3);
	}
};

export void to_json(nlohmann::ordered_json &j,
                    const BreakageInitialInput &input) {
	j = nlohmann::ordered_json{
	    {"w", matrix_to_json(input.w)},
	    {"v", matrix_to_json(input.v)},
	    {"q", matrix_to_json(input.q)},
	    {"c", matrix_to_json(input.c)},
	};
}

export void from_json(const nlohmann::ordered_json &j,
                      BreakageInitialInput &input) {
	input.w = json_to_matrix<MatrixX3d>(j.at("w"));
	input.v = json_to_matrix<MatrixX3d>(j.at("v"));
	input.q = json_to_matrix<MatrixX4d>(j.at("q"));
	input.c = json_to_matrix<MatrixX3d>(j.at("c"));
}

export struct BreakageInput : public BreakageInitialInput {
	// Duration of the simulation step, in seconds
	double dt{};
	// External linear impulses w.r.t. COMs, in Ns, num_parts_ x 3
	MatrixX3d J{};
	// External angular impulses w.r.t. COMs, in Ns*m, num_parts_ x 3
	MatrixX3d H{};

	bool check_shape(const BreakageSystem &sys) const {
		return (dt > 0.0) && (J.rows() == sys.num_parts()) && (J.cols() == 3) &&
		       (H.rows() == sys.num_parts()) && (H.cols() == 3);
	}
};

export void to_json(nlohmann::ordered_json &j, const BreakageInput &input) {
	to_json(j, static_cast<const BreakageInitialInput &>(input));
	j["dt"] = input.dt;
	j["J"] = matrix_to_json(input.J);
	j["H"] = matrix_to_json(input.H);
}

export void from_json(const nlohmann::ordered_json &j, BreakageInput &input) {
	from_json(j, static_cast<BreakageInitialInput &>(input));
	j.at("dt").get_to(input.dt);
	input.J = json_to_matrix<MatrixX3d>(j.at("J"));
	input.H = json_to_matrix<MatrixX3d>(j.at("H"));
}

export class BreakageState {
  public:
	bool check_shape(const BreakageSystem &sys) const {
		return (v_W_prev.rows() == sys.num_parts()) && (v_W_prev.cols() == 3) &&
		       (L_prev.rows() == sys.num_parts()) && (L_prev.cols() == 3);
	}
	bool has_solver_state() const {
		return solver_state.has_state;
	}
	void clear_solver_state() {
		solver_state.reset();
	}

  private:
	friend class BreakageChecker;
	friend void to_json(nlohmann::ordered_json &j, const BreakageState &state);
	friend void from_json(const nlohmann::ordered_json &j,
	                      BreakageState &state);

	Quaterniond q_W_CC_prev{};
	MatrixX3d v_W_prev{};
	MatrixX3d L_prev{};
	BreakageSolverState solver_state{};
};

export void to_json(nlohmann::ordered_json &j, const BreakageState &state) {
	j = nlohmann::ordered_json{
	    {"q_W_CC_prev", matrix_to_json(state.q_W_CC_prev.coeffs())},
	    {"v_W_prev", matrix_to_json(state.v_W_prev)},
	    {"L_prev", matrix_to_json(state.L_prev)},
	    {"solver_state", state.solver_state},
	};
}

export void from_json(const nlohmann::ordered_json &j, BreakageState &state) {
	state.q_W_CC_prev.coeffs() = json_to_matrix<Vector4d>(j.at("q_W_CC_prev"));
	state.v_W_prev = json_to_matrix<MatrixX3d>(j.at("v_W_prev"));
	state.L_prev = json_to_matrix<MatrixX3d>(j.at("L_prev"));
	j.at("solver_state").get_to(state.solver_state);
}

export struct BreakageSolution {
	// Compressive force at each face vertex, N
	VectorXd face_forces{};
	// (F_a, F_r, F_t) of each clutch contact point on its stud part, N; F_r is
	// the change of the normal force from the preload
	VectorXd point_forces{};
	VectorXd utilization{};
	// Relaxation v per clutch, in units of mu F_0: the increase of the friction
	// limits of the clutch's contact points needed for equilibrium. The clutch
	// is overloaded iff it exceeds OverloadTolerance.
	VectorXd relaxation{};
	BreakageSolverInfo info{};

	// ||b - b*|| / max(||b||, floor): the unbalanced part of the load
	double unbalanced_fraction{};
	// ||b||; not serialized, a debug dump stores b itself
	double load_norm{};
};

export void to_json(nlohmann::ordered_json &j,
                    const BreakageSolution &solution) {
	j = nlohmann::ordered_json{
	    {"face_forces", matrix_to_json(solution.face_forces)},
	    {"point_forces", matrix_to_json(solution.point_forces)},
	    {"utilization", matrix_to_json(solution.utilization)},
	    {"relaxation", matrix_to_json(solution.relaxation)},
	    {"info", solution.info},
	    {"unbalanced_fraction", solution.unbalanced_fraction},
	};
}

export void from_json(const nlohmann::ordered_json &j,
                      BreakageSolution &solution) {
	solution.face_forces = json_to_matrix<VectorXd>(j.at("face_forces"));
	solution.point_forces = json_to_matrix<VectorXd>(j.at("point_forces"));
	solution.utilization = json_to_matrix<VectorXd>(j.at("utilization"));
	solution.relaxation = json_to_matrix<VectorXd>(j.at("relaxation"));
	j.at("info").get_to(solution.info);
	j.at("unbalanced_fraction").get_to(solution.unbalanced_fraction);
}

// Statistics of one connected component's breakage solve in a simulation
// step, for diagnostics
export struct BreakageSolveRecord {
	int num_parts{};
	int num_clutches{};
	BreakageSolverInfo info{};
	double load_norm{};
	double unbalanced_fraction{};
	// Largest clutch relaxation and utilization; zero unless converged
	double max_relaxation{};
	double max_utilization{};
	// The component was still in its breakage cooldown
	bool cooling_down{};
	// Connections selected to break
	int num_breaks{};
	// Input preparation and solve
	std::chrono::steady_clock::duration elapsed{};
};

export struct BreakageDebugDump {
	BreakageParameters parameters{};
	BreakageSystem system{};
	BreakageInput input{};
	BreakageState state{};
	BreakageSolution solution{};
	VectorXd b{};
	std::optional<BreakageState> prev_state{};
};

export void to_json(nlohmann::ordered_json &j, const BreakageDebugDump &dump) {
	j = nlohmann::ordered_json{
	    {"parameters", dump.parameters}, {"system", dump.system},
	    {"input", dump.input},           {"state", dump.state},
	    {"solution", dump.solution},     {"b", matrix_to_json(dump.b)},
	};
	if (dump.prev_state.has_value()) {
		j["prev_state"] = *dump.prev_state;
	}
}

export void from_json(const nlohmann::ordered_json &j,
                      BreakageDebugDump &dump) {
	j.at("parameters").get_to(dump.parameters);
	j.at("system").get_to(dump.system);
	j.at("input").get_to(dump.input);
	j.at("state").get_to(dump.state);
	j.at("solution").get_to(dump.solution);
	dump.b = json_to_matrix<VectorXd>(j.at("b"));
	if (j.contains("prev_state")) {
		dump.prev_state.emplace();
		j.at("prev_state").get_to(*dump.prev_state);
	}
}

export class BreakageChecker {
  public:
	BreakageParameters parameters;

	BreakageChecker(const BreakageParameters &parameters = {})
	    : parameters{parameters} {}

	BreakageSystem
	build_system(const TopologyViewCapability auto &topology_view,
	             PartId rep) const {
		BreakageSystem sys;
		auto cc_view = topology_view.component_view(rep);
		sys.num_parts_ = static_cast<int>(cc_view.size());

		// COMs in body frame
		std::vector<Transformd> T_CC_parts;
		T_CC_parts.reserve(sys.num_parts_);

		sys.pids_.reserve(sys.num_parts_);
		sys.pid_to_index_.reserve(sys.num_parts_);
		sys.mass_.resize(sys.num_parts_);
		sys.q_CC_.resize(sys.num_parts_, 4);
		sys.c_CC_.resize(sys.num_parts_, 3);
		sys.I_CC_.reserve(sys.num_parts_);
		for (auto [u, T_CC_u] : cc_view.topology_transforms()) {
			int index_u = static_cast<int>(sys.pids_.size());
			sys.pids_.emplace_back(u);
			sys.pid_to_index_.emplace(u, index_u);

			const auto &[q_CC_u, t_CC_u] = T_CC_u;
			T_CC_parts.emplace_back(T_CC_u);
			sys.q_CC_.row(index_u) = q_CC_u.coeffs();

			topology_view.parts().visit(u, [&](const auto &pw) {
				const auto &part = pw.wrapped();

				sys.c_CC_.row(index_u) = t_CC_u + q_CC_u * part.com();

				double mass = part.mass();
				sys.mass_(index_u) = mass;
				sys.total_mass_ += mass;

				Matrix3d R = q_CC_u.toRotationMatrix();
				sys.I_CC_.emplace_back(R * part.inertia_tensor() *
				                       R.transpose());
			});
		}

		Vector3d weighted_sum_pos = sys.c_CC_.transpose() * sys.mass_;
		double weighted_sum_sq_norm =
		    sys.c_CC_.rowwise().squaredNorm().dot(sys.mass_);
		double L0_sq = (weighted_sum_sq_norm -
		                weighted_sum_pos.squaredNorm() / sys.total_mass_) /
		               sys.total_mass_;
		if (L0_sq < 0.0) {
			L0_sq = 0.0;
		}
		sys.L0_ = std::sqrt(L0_sq);
		if (sys.L0_ < MinRotationScale) {
			sys.L0_ = MinRotationScale;
		}
		double rotation_scale = sys.L0_;
		double inv_rotation_scale = 1.0 / rotation_scale;

		BreakageGeometry geometry;
		geometry.num_parts = sys.num_parts_;
		geometry.centers_of_mass = sys.c_CC_;
		geometry.rotation_scale = rotation_scale;
		geometry.clutch_point_offsets.push_back(0);
		geometry.face_vertex_offsets.push_back(0);

		// Map from the micro-displacements [q_i; q_j] of parts i and j to the
		// micro-displacement of j relative to i at the origin o of the link
		// frame T_CC_link, in link coordinates. A part p moves the point o by
		// d_p + theta_p x (o - c_p) = d_p - [o - c_p]x q_rot,p / s.
		auto make_link = [&](int index_i, int index_j,
		                     const Transformd &T_CC_link) -> BreakageLink {
			const auto &[q_CC_link, t_CC_link] = T_CC_link;
			Matrix3d R_T = q_CC_link.toRotationMatrix().transpose();
			BreakageLink link{.part_i = index_i, .part_j = index_j};
			link.transform.setZero();
			for (auto [col, index_p, sign] :
			     {std::tuple{0, index_i, -1.0}, std::tuple{6, index_j, 1.0}}) {
				Vector3d lever = t_CC_link - sys.c_CC_.row(index_p).transpose();
				link.transform.block<3, 3>(0, col) = sign * R_T;
				link.transform.block<3, 3>(0, col + 3) =
				    -sign * inv_rotation_scale * R_T *
				    lever.asSkewSymmetric().toDenseMatrix();
				link.transform.block<3, 3>(3, col + 3) = sign * R_T;
			}
			return link;
		};

		// Face contacts: part i is the part of patch_u, whose face normal
		// points to part j; vertices of the overlap polygon in patch_u's frame
		std::vector<BreakageLink> face_links;
		std::vector<Vector2d> face_vertices;
		for_each_overlapping_face_pairs(
		    topology_view, rep, [&](const auto &pair) {
			    std::vector<Vector2d> intersection =
			        convex_polygon_intersection(pair.polygon_u, pair.polygon_v);
			    if (intersection.empty()) {
				    return;
			    }
			    double area = polygon_area(intersection);
			    if (area < 1e-12) {
				    return;
			    }
			    int index_i = sys.pid_to_index_.at(pair.patch_u.part_id());
			    int index_j = sys.pid_to_index_.at(pair.patch_v.part_id());
			    face_links.push_back(
			        make_link(index_i, index_j, pair.patch_u.transform()));
			    face_vertices.insert(face_vertices.end(), intersection.begin(),
			                         intersection.end());
			    geometry.face_vertex_offsets.push_back(
			        static_cast<int>(face_vertices.size()));
		    });

		// Clutches: part i is the stud part and part j the hole part; the link
		// frame has its origin at the middle of the overlap on the stud
		// interface plane and z along the stud axis. Contact points are kept
		// with their positions x_f and inward normals n_f in the CC frame for
		// the balanced preload.
		struct ClutchPoint {
			int index_i;
			int index_j;
			Vector3d x_f;
			Vector3d n_f;
		};
		std::vector<ClutchPoint> clutch_points;
		std::vector<Vector2d> point_positions;
		std::vector<Vector2d> point_normals;
		for (typename std::remove_cvref_t<
		         decltype(topology_view)>::ConnSegConstEntry cs_entry :
		     cc_view.connection_segments()) {
			int index_k = sys.num_clutches_++;
			ConnSegId csid = cs_entry.template key<ConnSegId>();
			sys.clutches_.emplace_back(csid);
			sys.clutch_to_index_.emplace(csid, index_k);

			const auto &[stud_ifref, hole_ifref] =
			    cs_entry.template key<ConnSegRef>();
			const auto &[stud_pid, stud_ifid] = stud_ifref;
			const auto &[hole_pid, hole_ifid] = hole_ifref;
			InterfaceSpec stud_spec =
			    topology_view.interface_spec_at(stud_ifref);
			InterfaceSpec hole_spec =
			    topology_view.interface_spec_at(hole_ifref);
			const ConnectionSegment &cs = cs_entry.value().wrapped();
			ConnectionOverlap overlap =
			    cs.compute_overlap(stud_spec, hole_spec);
			ConnectionLocalTransform conn =
			    cs.compute_local_transform(stud_spec, hole_spec, overlap);
			int index_i = sys.pid_to_index_.at(stud_pid);
			int index_j = sys.pid_to_index_.at(hole_pid);
			const Transformd &T_CC_i = T_CC_parts[index_i];
			Transformd T_CC_centroid = T_CC_i * conn.T_stud_local;
			const auto &[q_CC_centroid, t_CC_centroid] = T_CC_centroid;
			geometry.links.push_back(
			    make_link(index_i, index_j, T_CC_centroid));

			for (ConnectionContactPoint point :
			     cs.contact_points(stud_spec, hole_spec, overlap)) {
				Vector3d n_f_local{point.n_local.x(), point.n_local.y(), 0.0};
				Vector3d x_f_local{point.p_local.x(), point.p_local.y(), 0.0};
				clutch_points.push_back(
				    {index_i, index_j,
				     q_CC_centroid * x_f_local + t_CC_centroid,
				     q_CC_centroid * n_f_local});
				point_positions.push_back(point.p_local);
				point_normals.push_back(point.n_local);
			}
			geometry.clutch_point_offsets.push_back(
			    static_cast<int>(clutch_points.size()));
		}
		geometry.num_clutches = sys.num_clutches_;
		geometry.links.insert(geometry.links.end(), face_links.begin(),
		                      face_links.end());
		auto to_rows = [](const std::vector<Vector2d> &points) -> MatrixX2d {
			MatrixX2d rows(static_cast<Index>(points.size()), 2);
			for (std::size_t i = 0; i < points.size(); ++i) {
				rows.row(static_cast<Index>(i)) = points[i].transpose();
			}
			return rows;
		};
		geometry.point_positions = to_rows(point_positions);
		geometry.point_normals = to_rows(point_normals);
		geometry.face_vertex_positions = to_rows(face_vertices);

		// Balanced preload. Snap-fit gives every clutch contact point the same
		// interference; the parts then shift by small rigid displacements until
		// the contact forces balance. With equal contact stiffness, point f
		// carries F_0^(f) = F_0 max(0, 1 + (B q)_f), F_0 = PreloadForce, where
		// (B q)_f = n_f . (xi_j(x_f) - xi_i(x_f)) is the change of interference in
		// units of the interference, xi_p(x) = d_p + theta_p x (x - c_p) is the
		// displacement of part p, and q stacks (d_p, L0 theta_p) per part. q
		// minimizes the elastic energy sum_f max(0, 1 + (B q)_f)^2: each
		// active-set iteration solves the least squares over the points in
		// contact, until the contact set repeats. Symmetric studs keep F_0; a
		// lone corner stud has 0.854 F_0 at its walls and 1.207 F_0 at its
		// tube.
		int num_points = static_cast<int>(clutch_points.size());
		std::vector<Triplet<double>> B_triplets;
		for (int f = 0; f < num_points; ++f) {
			const auto &[index_i, index_j, x_f, n_f] = clutch_points[f];
			for (auto [index_p, sign] :
			     {std::pair{index_i, -1.0}, std::pair{index_j, 1.0}}) {
				Vector3d r_p = x_f - sys.c_CC_.row(index_p).transpose();
				Vector6d B_p;
				B_p.head<3>() = sign * n_f;
				B_p.tail<3>() = sign * inv_rotation_scale * r_p.cross(n_f);
				add_block_triplets(B_triplets, f, 6 * index_p, B_p.transpose());
			}
		}
		SparseMatrix<double> B(num_points, 6 * sys.num_parts_);
		B.setFromTriplets(B_triplets.begin(), B_triplets.end());
		SparseMatrix<double> regularization(6 * sys.num_parts_,
		                                    6 * sys.num_parts_);
		regularization.setIdentity();
		regularization *= PreloadRegularization;
		VectorXd in_contact = VectorXd::Ones(num_points);
		VectorXd interference = VectorXd::Ones(num_points);
		for (int iteration = 0; num_points > 0; ++iteration) {
			if (iteration == MaxPreloadIterations) {
				throw std::runtime_error(
				    "BreakageChecker::build_system: balanced preload did not "
				    "converge");
			}
			SparseMatrix<double> B_active = in_contact.asDiagonal() * B;
			SparseMatrix<double> normal_matrix =
			    SparseMatrix<double>(B_active.transpose()) * B_active +
			    regularization;
			SimplicialLDLT<SparseMatrix<double>> ldlt{normal_matrix};
			if (ldlt.info() != Eigen::Success) {
				throw std::runtime_error(
				    "BreakageChecker::build_system: balanced preload "
				    "factorization failed");
			}
			VectorXd q = ldlt.solve(-(B_active.transpose() * in_contact));
			interference = VectorXd::Ones(num_points) + B * q;
			VectorXd in_contact_new =
			    (interference.array() > 0.0).cast<double>().matrix();
			if (in_contact_new == in_contact) {
				break;
			}
			in_contact = std::move(in_contact_new);
		}
		geometry.preload = parameters.PreloadForce * interference.cwiseMax(0.0);

		sys.model_ = BreakageContactModel{
		    .friction_coefficient = parameters.FrictionCoefficient,
		    .preload_force = parameters.PreloadForce,
		    .axial_compliance = parameters.ClutchAxialCompliance,
		    .radial_compliance = parameters.ClutchRadialCompliance,
		    .tangential_compliance = parameters.ClutchTangentialCompliance,
		    .face_compliance = parameters.FaceCompliance,
		    .coulomb = EnableCoulombClutchFriction,
		};
		sys.solver_.emplace(std::move(geometry), sys.model_);

		if (!sys.check_shape()) {
			throw std::runtime_error(
			    "BreakageChecker::build_system: invalid system constructed");
		}
		return sys;
	}

	BreakageState build_initial_state(const BreakageSystem &sys,
	                                  const BreakageInitialInput &in) const {
		if (!sys.check_shape()) {
			throw std::runtime_error(
			    "BreakageChecker::build_initial_state: invalid system");
		}
		if (!in.check_shape(sys)) {
			throw std::runtime_error(
			    "BreakageChecker::build_initial_state: invalid input");
		}
		Transformd T_W_CC_curr =
		    fit_se3(sys.q_CC_, sys.c_CC_, in.q, in.c, sys.mass_,
		            sys.total_mass_, sys.L0_ * sys.L0_ / 2.0);
		auto &[q_W_CC_curr, t_W_CC_curr] = T_W_CC_curr;
		TwistFitResult twist_curr =
		    fit_twist(in.w, in.v, sys.c_CC_, T_W_CC_curr, sys.mass_,
		              sys.total_mass_, sys.L0_ * sys.L0_);
		auto &[w0_curr, v0_curr, v_W_curr] = twist_curr;
		MatrixX3d L_curr =
		    compute_L(sys.I_CC_matrix(), q_W_CC_curr, twist_curr.w0);
		BreakageState state;
		state.q_W_CC_prev = q_W_CC_curr;
		state.v_W_prev = std::move(v_W_curr);
		state.L_prev = std::move(L_curr);
		if (!state.check_shape(sys)) {
			throw std::runtime_error(
			    "BreakageChecker::build_initial_state: invalid state after "
			    "initialization");
		}
		return state;
	}

	BreakageSolution solve(const BreakageSystem &sys, const BreakageInput &in,
	                       BreakageState &state) const {
		if (!sys.check_shape()) {
			throw std::runtime_error("BreakageChecker::solve: invalid system");
		}
		if (!in.check_shape(sys)) {
			throw std::runtime_error("BreakageChecker::solve: invalid input");
		}
		if (!state.check_shape(sys)) {
			throw std::runtime_error("BreakageChecker::solve: invalid state");
		}
		Transformd T_W_CC_curr =
		    fit_se3(sys.q_CC_, sys.c_CC_, in.q, in.c, sys.mass_,
		            sys.total_mass_, sys.L0_ * sys.L0_ / 2.0);
		auto &[q_W_CC_curr, t_W_CC_curr] = T_W_CC_curr;
		TwistFitResult twist_curr =
		    fit_twist(in.w, in.v, sys.c_CC_, T_W_CC_curr, sys.mass_,
		              sys.total_mass_, sys.L0_ * sys.L0_);
		auto &[w0_curr, v0_curr, v_W_curr] = twist_curr;
		MatrixX3d L_curr =
		    compute_L(sys.I_CC_matrix(), q_W_CC_curr, twist_curr.w0);
		Index N = sys.num_parts_;
		VectorXd b;
		b.resize(6 * N);
		Map<Matrix<double, Dynamic, 6, RowMajor>> b_mat{b.data(), N, 6};
		const Quaterniond &q_W_CC_prev = state.q_W_CC_prev;
		const MatrixX3d &v_W_prev = state.v_W_prev;
		const MatrixX3d &L_prev = state.L_prev;
		Matrix3d frame_map = compute_frame_map(q_W_CC_prev, q_W_CC_curr);
		b_mat.leftCols<3>() =
		    (((v_W_curr - v_W_prev).array().colwise() * sys.mass_.array())
		         .matrix() -
		     in.J) *
		    frame_map.transpose() / in.dt;
		b_mat.rightCols<3>() =
		    ((L_curr - L_prev - in.H) * frame_map.transpose()) / in.dt;

		b_mat.rightCols<3>() /= sys.L0_;

		// A debug dump holds the state before the solve. Without DebugDump only
		// the first error is dumped, so later solves need no copy.
		std::unique_ptr<BreakageState> prev_state;
		if (parameters.DebugDump || !dumped_on_error_) {
			prev_state = std::make_unique<BreakageState>(state);
		}

		BreakageSolution sol;
		sol.load_norm = b.norm();

		if (!parameters.Enabled) {
			return sol;
		}

		BreakageSolverResult result = sys.solver_->solve(b, state.solver_state);
		sol.info = result.info;
		sol.unbalanced_fraction =
		    result.unbalanced_load.norm() /
		    std::max(b.norm(), UnbalancedFractionLoadFloor);

		state.q_W_CC_prev = q_W_CC_curr;
		state.v_W_prev = std::move(v_W_curr);
		state.L_prev = std::move(L_curr);
		if (!state.check_shape(sys)) {
			throw std::runtime_error(
			    "BreakageChecker::solve: invalid state after update");
		}

		if (sol.info.converged) {
			const BreakageGeometry &geometry = sys.solver_->geometry();
			sol.relaxation = std::move(result.relaxation);
			sol.face_forces = std::move(result.face_forces);
			sol.point_forces = std::move(result.point_forces);
			// Utilization: the largest friction load over friction limit among
			// the clutch's contact points. The solver does not resolve limits
			// below OverloadTolerance mu F_0, as at a separated wall; they
			// count as that much.
			double mu = parameters.FrictionCoefficient;
			double limit_floor =
			    mu * parameters.PreloadForce * OverloadTolerance;
			sol.utilization.setZero(sys.num_clutches_);
			for (int k = 0; k < sys.num_clutches_; ++k) {
				for (int f = geometry.clutch_point_offsets[k];
				     f < geometry.clutch_point_offsets[k + 1]; ++f) {
					Vector3d forces = sol.point_forces.segment<3>(3 * f);
					double friction = forces(0) + std::abs(forces(2));
					double normal = geometry.preload(f);
					if constexpr (EnableCoulombClutchFriction) {
						normal += forces(1);
					}
					double limit = std::max(mu * normal, limit_floor);
					sol.utilization(k) =
					    std::max(sol.utilization(k), friction / limit);
				}
			}
		}

		bool error = false;
		if (!sol.info.converged) {
			log_error("BreakageChecker: solver failed to converge, {}",
			          sol.info.to_string());
			error = true;
		} else if (sol.unbalanced_fraction >
		           parameters.UnbalancedFractionWarn) {
			log_warn(
			    "BreakageChecker: abnormally high unbalanced load, {:.1f}% "
			    "of the load",
			    sol.unbalanced_fraction * 100);
			error = true;
		}
		bool dump = false;
		if (error && !dumped_on_error_) {
			dump = true;
			dumped_on_error_ = true;
		}
		if (parameters.DebugDump) {
			dump = true;
		}
		if (dump) {
			dump_debug_data(sys, in, state, sol, b, std::move(prev_state));
		}

		return sol;
	}

	void set_debug_dump_dir(std::string dir) {
		debug_dump_dir_ = std::move(dir);
	}

  private:
	std::string debug_dump_dir_;
	mutable bool dumped_on_error_{false};

	void dump_debug_data(const BreakageSystem &sys, const BreakageInput &in,
	                     const BreakageState &state,
	                     const BreakageSolution &sol, const VectorXd &b,
	                     std::unique_ptr<BreakageState> prev_state) const {
		if (debug_dump_dir_.empty()) {
			return;
		}
		BreakageDebugDump dump{
		    .parameters = parameters,
		    .system = sys,
		    .input = in,
		    .state = state,
		    .solution = sol,
		    .b = b,
		};
		if (prev_state) {
			dump.prev_state.emplace(std::move(*prev_state));
		}
		nlohmann::ordered_json j = dump;

		std::time_t t = std::chrono::system_clock::to_time_t(
		    std::chrono::system_clock::now());
		std::tm tm = *std::localtime(&t);
		char ts[32];
		std::strftime(ts, sizeof(ts), "%Y%m%d_%H%M%S", &tm);

		std::filesystem::path out_dir{debug_dump_dir_};
		std::string filename = std::format("breakage_debug_{}.json", ts);
		std::filesystem::path filepath = out_dir / filename;
		for (int seq = 1; std::filesystem::exists(filepath); ++seq) {
			filename = std::format("breakage_debug_{}_{}.json", ts, seq);
			filepath = out_dir / filename;
		}

		std::ofstream ofs(filepath);
		if (!ofs) {
			log_error("BreakageChecker: failed to open debug dump file {}",
			          filepath.string());
			return;
		}
		ofs << j.dump(4);
		log_warn("BreakageChecker: dumped debug data to {}", filepath.string());
	}
};

} // namespace bricksim
