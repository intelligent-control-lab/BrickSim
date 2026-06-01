export module bricksim.core.custom_part;

import std;
import bricksim.core.parts;
import bricksim.utils.transforms;
import bricksim.utils.bbox;
import bricksim.vendor;

namespace bricksim {

// ==== Definition of Custom Part ====

export struct CustomFaceSpec {
  public:
	CustomFaceSpec(FaceId id, std::initializer_list<Eigen::Vector2d> vertices,
	               const Transformd &tf)
	    : id_{id}, vertices_{vertices}, tf_{tf},
	      bbox_{BBox2d::from_vertices(vertices_)} {}

	FaceId id() const {
		return id_;
	}
	std::span<const Eigen::Vector2d> polygon_vertices() const {
		return vertices_;
	}
	const BBox2d &bbox() const {
		return bbox_;
	}
	const Transformd &transform() const {
		return tf_;
	}
	bool operator==(const CustomFaceSpec &other) const = default;

  private:
	FaceId id_;
	std::vector<Eigen::Vector2d> vertices_;
	Transformd tf_;
	BBox2d bbox_;
};
static_assert(FaceSpecLike<CustomFaceSpec>);

export struct CustomPart {
  public:
	CustomPart(double mass, const BrickColor &color,
	           std::initializer_list<InterfaceSpec> ifs, const BBox3d &bbox,
	           std::initializer_list<CustomFaceSpec> faces,
	           const Eigen::Vector3d &com,
	           const Eigen::Matrix3d &inertia_tensor)
	    : mass_{mass}, color_{color}, interfaces_{ifs}, bbox_{bbox},
	      faces_{faces}, com_{com}, inertia_tensor_{inertia_tensor} {}

	CustomPart(double mass, BrickColor color,
	           std::initializer_list<InterfaceSpec> ifs)
	    : mass_{mass}, color_{color}, interfaces_{ifs},
	      bbox_{
	          .min = {0.0, 0.0, 0.0},
	          .max = {0.0, 0.0, 0.0},
	      } {}

	double mass() const {
		return mass_;
	}
	const BrickColor &color() const {
		return color_;
	}
	std::span<const InterfaceSpec> interfaces() const {
		return interfaces_;
	}
	std::optional<InterfaceSpec> get_interface(InterfaceId id) const {
		// Linear search because number of interfaces is usually small
		for (const auto &iface : interfaces_) {
			if (iface.id == id) {
				return iface;
			}
		}
		return std::nullopt;
	}
	const BBox3d &bbox() const {
		return bbox_;
	}
	std::optional<CustomFaceSpec> get_face(FaceId fid) const {
		// Linear search because number of faces is usually small
		for (const auto &face : faces_) {
			if (face.id() == fid) {
				return face;
			}
		}
		return std::nullopt;
	}
	std::span<const CustomFaceSpec> faces() const {
		return faces_;
	}
	const Eigen::Vector3d &com() const {
		return com_;
	}
	const Eigen::Matrix3d &inertia_tensor() const {
		return inertia_tensor_;
	}

	bool operator==(const CustomPart &other) const = default;

  private:
	double mass_;
	BrickColor color_;
	std::vector<InterfaceSpec> interfaces_;
	BBox3d bbox_;
	std::vector<CustomFaceSpec> faces_;
	Eigen::Vector3d com_;
	Eigen::Matrix3d inertia_tensor_;
};
static_assert(PartLike<CustomPart>);

} // namespace bricksim
