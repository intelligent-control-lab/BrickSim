export module bricksim.core.parts;

import std;
import bricksim.core.units;
import bricksim.utils.type_list;
import bricksim.utils.transforms;
import bricksim.utils.concepts;
import bricksim.utils.bbox;
import bricksim.vendor;

namespace bricksim {

// ==== Definition of Interface ====

export using InterfaceId = std::uint32_t;

export enum class InterfaceType : std::uint8_t {
	Stud = 0,
	Hole = 1,
};

export struct InterfaceSpec {
	// The studs/holes are distributed on a rectangular grid.
	// The origin of the interface is at min-coordinate corner.
	// For studs, the z-axis is pointing outward from the surface.
	// For holes, the z-axis is pointing inward to the surface.
	// The centers of the studs/holes are offset by half a brick unit,
	// i.e. in the middle of the grid cells.
	InterfaceId id{};
	InterfaceType type{};
	BrickUnit L{}, W{};
	Transformd pose{};
};

// ==== Definition of Face ====

export using FaceId = std::uint32_t;

export template <class T>
concept FaceSpecLike = requires(const T &s) {
	{ s.id() } -> std::convertible_to<FaceId>;
	// Vertices must be CCW ordered
	{ s.polygon_vertices() } -> range_of<Eigen::Vector2d>;
	{ s.bbox() } -> std::convertible_to<BBox2d>;
	// +z is the outward normal
	{ s.transform() } -> std::convertible_to<Transformd>;
} && std::equality_comparable<T>;

export template <class T>
concept FaceSpecOptional =
    is_optional_v<T> && FaceSpecLike<optional_value_t<T>>;

export template <class R>
concept FaceSpecRange =
    std::ranges::range<R> && FaceSpecLike<std::ranges::range_value_t<R>>;

// ==== Definition of Part ====

export using BrickColor = std::array<std::uint8_t, 3>; // RGB

export template <class P>
concept PartLike = requires(const P &p, InterfaceId ifid, FaceId fid) {
	{ p.mass() } -> std::convertible_to<double>;
	{ p.color() } -> std::convertible_to<BrickColor>;
	{ p.bbox() } -> std::convertible_to<BBox3d>;
	{
		p.get_interface(ifid)
	} -> std::convertible_to<std::optional<InterfaceSpec>>;
	{ p.interfaces() } -> range_of<InterfaceSpec>;
	{ p.get_face(fid) } -> FaceSpecOptional;
	{ p.faces() } -> FaceSpecRange;
	{ p.com() } -> std::convertible_to<Eigen::Vector3d>;
	{ p.inertia_tensor() } -> std::convertible_to<Eigen::Matrix3d>;
} && std::equality_comparable<P>;

export template <class... Ps>
    requires((PartLike<Ps> && ...) && unique_types<Ps...> && sizeof...(Ps) > 0)
using PartList = type_list<Ps...>;

} // namespace bricksim
