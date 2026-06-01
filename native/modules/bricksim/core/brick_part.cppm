export module bricksim.core.brick_part;

import std;
import bricksim.core.parts;
import bricksim.core.units;
import bricksim.utils.transforms;
import bricksim.utils.bbox;
import bricksim.vendor;

namespace bricksim {

constexpr bool UseRealBrickMass = true;

constexpr double fit_brick_mass(int L, int W, int H) {
	// Experimental formula to fit mass of arbitrary bricks
	int bricks = H / 3;
	int rem = H % 3;
	double m_brick = 0.1523 * (L * W) + 0.2498 * (L + W) - 0.2485;
	double m_plate = 0.10937 * (L * W) + 0.05671 * (L + W) - 0.02207;
	return (bricks * m_brick + rem * m_plate) / 1000;
}

export constexpr double brick_mass_in_kg(int L, int W, int H) {
	if constexpr (UseRealBrickMass) {
		if (H == 3) {
			auto [d1, d2] = std::minmax(L, W);
			if (d1 == 1) {
				if (d2 == 1) {
					return 0.00043; // 1x1
				}
				if (d2 == 2) {
					return 0.00081; // 1x2
				}
				if (d2 == 4) {
					return 0.00157; // 1x4
				}
				if (d2 == 6) {
					return 0.00228; // 1x6
				}
				if (d2 == 8) {
					return 0.00303; // 1x8
				}
			} else if (d1 == 2) {
				if (d2 == 2) {
					return 0.00115; // 2x2
				}
				if (d2 == 4) {
					return 0.00216; // 2x4
				}
				if (d2 == 6) {
					return 0.00323; // 2x6
				}
			}
		}
	}
	return fit_brick_mass(L, W, H);
}

// ==== Definition of Brick ====

export struct RectFaceSpec {
  public:
	RectFaceSpec(FaceId id, double L, double W, const Transformd &tf)
	    : id_{id}, L_{L}, W_{W}, tf_{tf} {}

	FaceId id() const {
		return id_;
	}
	Eigen::Vector2d bottom_left() const {
		return Eigen::Vector2d{-L_ / 2.0, -W_ / 2.0};
	}
	Eigen::Vector2d bottom_right() const {
		return Eigen::Vector2d{L_ / 2.0, -W_ / 2.0};
	}
	Eigen::Vector2d top_right() const {
		return Eigen::Vector2d{L_ / 2.0, W_ / 2.0};
	}
	Eigen::Vector2d top_left() const {
		return Eigen::Vector2d{-L_ / 2.0, W_ / 2.0};
	}
	std::array<Eigen::Vector2d, 4> polygon_vertices() const {
		return {bottom_left(), bottom_right(), top_right(), top_left()};
	}
	BBox2d bbox() const {
		return BBox2d{.min = bottom_left(), .max = top_right()};
	}
	const Transformd &transform() const {
		return tf_;
	}
	bool operator==(const RectFaceSpec &other) const = default;

  private:
	FaceId id_;
	double L_, W_;
	Transformd tf_;
};
static_assert(FaceSpecLike<RectFaceSpec>);

export class BrickPart {
  public:
	static constexpr InterfaceId HoleId = 0;
	static constexpr InterfaceId StudId = 1;

	static constexpr FaceId PosXFaceId = 0;
	static constexpr FaceId NegXFaceId = 1;
	static constexpr FaceId PosYFaceId = 2;
	static constexpr FaceId NegYFaceId = 3;
	static constexpr FaceId PosZFaceId = 4;
	static constexpr FaceId NegZFaceId = 5;

	BrickPart(BrickUnit L, BrickUnit W, PlateUnit H, BrickColor color)
	    : L_(L), W_(W), H_(H), color_(color) {}

	BrickUnit L() const {
		return L_;
	}
	BrickUnit W() const {
		return W_;
	}
	PlateUnit H() const {
		return H_;
	}
	double mass() const {
		return brick_mass_in_kg(L_, W_, H_);
	}
	BrickColor color() const {
		return color_;
	}
	InterfaceSpec hole_interface() const {
		return {
		    .id = HoleId,
		    .type = InterfaceType::Hole,
		    .L = L_,
		    .W = W_,
		    .pose = {{1.0, 0.0, 0.0, 0.0},
		             {
		                 -((L_ * BrickUnitLength) / 2.0),
		                 -((W_ * BrickUnitLength) / 2.0),
		                 0.0,
		             }},
		};
	}
	InterfaceSpec stud_interface() const {
		return {
		    .id = StudId,
		    .type = InterfaceType::Stud,
		    .L = L_,
		    .W = W_,
		    .pose = {{1.0, 0.0, 0.0, 0.0},
		             {
		                 -((L_ * BrickUnitLength) / 2.0),
		                 -((W_ * BrickUnitLength) / 2.0),
		                 H_ * PlateUnitHeight,
		             }},
		};
	}
	std::optional<InterfaceSpec> get_interface(InterfaceId ifid) const {
		if (ifid == HoleId) {
			return hole_interface();
		} else if (ifid == StudId) {
			return stud_interface();
		} else {
			return std::nullopt;
		}
	}
	std::array<InterfaceSpec, 2> interfaces() const {
		return {hole_interface(), stud_interface()};
	}
	BBox3d bbox() const {
		return BBox3d{
		    .min =
		        Eigen::Vector3d{
		            -((L_ * BrickUnitLength) / 2.0),
		            -((W_ * BrickUnitLength) / 2.0),
		            0.0,
		        },
		    .max =
		        Eigen::Vector3d{
		            (L_ * BrickUnitLength) / 2.0,
		            (W_ * BrickUnitLength) / 2.0,
		            H_ * PlateUnitHeight + StudHeight,
		        },
		};
	}
	RectFaceSpec pos_x_face() const {
		return {PosXFaceId,
		        W_ * BrickUnitLength,
		        H_ * PlateUnitHeight,
		        {
		            {0.5, -0.5, 0.5, -0.5},
		            {
		                (L_ * BrickUnitLength) / 2.0,
		                0.0,
		                (H_ * PlateUnitHeight) / 2.0,
		            },
		        }};
	}
	RectFaceSpec neg_x_face() const {
		return {NegXFaceId,
		        W_ * BrickUnitLength,
		        H_ * PlateUnitHeight,
		        {
		            {0.5, 0.5, -0.5, -0.5},
		            {
		                -(L_ * BrickUnitLength) / 2.0,
		                0.0,
		                (H_ * PlateUnitHeight) / 2.0,
		            },
		        }};
	}
	RectFaceSpec pos_y_face() const {
		return {PosYFaceId,
		        L_ * BrickUnitLength,
		        H_ * PlateUnitHeight,
		        {
		            {std::sqrt(0.5), -std::sqrt(0.5), 0.0, 0.0},
		            {
		                0.0,
		                (W_ * BrickUnitLength) / 2.0,
		                (H_ * PlateUnitHeight) / 2.0,
		            },
		        }};
	}
	RectFaceSpec neg_y_face() const {
		return {NegYFaceId,
		        L_ * BrickUnitLength,
		        H_ * PlateUnitHeight,
		        {
		            {std::sqrt(0.5), std::sqrt(0.5), 0.0, 0.0},
		            {
		                0.0,
		                (-W_ * BrickUnitLength) / 2.0,
		                (H_ * PlateUnitHeight) / 2.0,
		            },
		        }};
	}
	RectFaceSpec pos_z_face() const {
		return {PosZFaceId,
		        L_ * BrickUnitLength,
		        W_ * BrickUnitLength,
		        {
		            {1.0, 0.0, 0.0, 0.0},
		            {
		                0.0,
		                0.0,
		                H_ * PlateUnitHeight,
		            },
		        }};
	}
	RectFaceSpec neg_z_face() const {
		return {NegZFaceId,
		        L_ * BrickUnitLength,
		        W_ * BrickUnitLength,
		        {
		            {0.0, 1.0, 0.0, 0.0},
		            {
		                0.0,
		                0.0,
		                0.0,
		            },
		        }};
	}

	std::optional<RectFaceSpec> get_face(FaceId fid) const {
		switch (fid) {
		case PosXFaceId:
			return pos_x_face();
		case NegXFaceId:
			return neg_x_face();
		case PosYFaceId:
			return pos_y_face();
		case NegYFaceId:
			return neg_y_face();
		case PosZFaceId:
			return pos_z_face();
		case NegZFaceId:
			return neg_z_face();
		default:
			return std::nullopt;
		}
	}
	std::array<RectFaceSpec, 6> faces() const {
		return {pos_z_face(), neg_z_face(), neg_y_face(),
		        pos_y_face(), neg_x_face(), pos_x_face()};
	}

	Eigen::Vector3d com() const {
		return {0.0, 0.0, H_ * PlateUnitHeight / 2.0};
	}

	Eigen::Matrix3d inertia_tensor() const {
		double m = this->mass();
		double lx = L_ * BrickUnitLength;
		double ly = W_ * BrickUnitLength;
		double lz = H_ * PlateUnitHeight;
		double Ixx = (1.0 / 12.0) * m * (ly * ly + lz * lz);
		double Iyy = (1.0 / 12.0) * m * (lx * lx + lz * lz);
		double Izz = (1.0 / 12.0) * m * (lx * lx + ly * ly);
		return Eigen::Vector3d{Ixx, Iyy, Izz}.asDiagonal();
	}

	bool operator==(const BrickPart &other) const = default;

  private:
	BrickUnit L_;
	BrickUnit W_;
	PlateUnit H_;
	BrickColor color_;
};
static_assert(PartLike<BrickPart>);

} // namespace bricksim
