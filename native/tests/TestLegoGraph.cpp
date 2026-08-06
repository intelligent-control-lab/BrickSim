import std;
import bricksim.core.topology_types;
import bricksim.core.connection_bundles;
import bricksim.core.connection_edit_capabilities;
import bricksim.core.part_edit_capabilities;
import bricksim.core.topology_storage;
import bricksim.core.topology_graph;
import bricksim.core.topology_capabilities;
import bricksim.core.topology_selection;
import bricksim.core.env_capabilities;
import bricksim.core.parts;
import bricksim.core.brick_part;
import bricksim.core.custom_part;
import bricksim.core.units;
import bricksim.core.connections;
import bricksim.utils.transforms;
import bricksim.utils.type_list;
import bricksim.vendor;

#include <cassert>

using namespace bricksim;

namespace {

template <class T>
static void assert_connect_error(const std::expected<T, ConnectError> &result,
                                 ConnectError expected_error) {
	assert(!result.has_value());
	assert(result.error() == expected_error);
}

// Helpers to build interface specs quickly
static Transformd Ixf() {
	return SE3d{}.identity();
}

static InterfaceSpec mk_stud(InterfaceId id, BrickUnit L, BrickUnit W,
                             Transformd pose = Ixf()) {
	return InterfaceSpec{
	    .id = id, .type = InterfaceType::Stud, .L = L, .W = W, .pose = pose};
}
static InterfaceSpec mk_hole(InterfaceId id, BrickUnit L, BrickUnit W,
                             Transformd pose = Ixf()) {
	return InterfaceSpec{
	    .id = id, .type = InterfaceType::Hole, .L = L, .W = W, .pose = pose};
}

using G = LegoGraph<type_list<CustomPart>>; // single-type graph (CustomPart)
using PartProvisionerGraph = LegoGraph<type_list<BrickPart>>;
using KeyedPartProvisionerGraph =
    LegoGraph<type_list<BrickPart>, SimplePartWrapper, type_list<std::string>,
              type_list<std::hash<std::string>>, type_list<std::equal_to<>>>;
using PartProvisionerView = TopologyView<PartProvisionerGraph>;
using ConstPartProvisionerView = TopologyView<const PartProvisionerGraph>;
using KeyedPartProvisionerView = TopologyView<KeyedPartProvisionerGraph>;

struct MoveOnlyConnSegWrapper {
	using wrapped_type = ConnectionSegment;

	explicit MoveOnlyConnSegWrapper(ConnectionSegment conn_seg,
	                                int *construction_count)
	    : conn_seg_{std::move(conn_seg)} {
		++*construction_count;
	}

	MoveOnlyConnSegWrapper(const MoveOnlyConnSegWrapper &) = delete;
	MoveOnlyConnSegWrapper &operator=(const MoveOnlyConnSegWrapper &) = delete;
	MoveOnlyConnSegWrapper(MoveOnlyConnSegWrapper &&) = default;
	MoveOnlyConnSegWrapper &operator=(MoveOnlyConnSegWrapper &&) = default;

	ConnectionSegment &wrapped() noexcept {
		return conn_seg_;
	}

	const ConnectionSegment &wrapped() const noexcept {
		return conn_seg_;
	}

  private:
	ConnectionSegment conn_seg_;
};

static_assert(ConnSegWrapperLike<MoveOnlyConnSegWrapper>);

using KeyedMoveOnlyGraph =
    LegoGraph<type_list<CustomPart>, SimplePartWrapper, type_list<>,
              type_list<>, type_list<>, MoveOnlyConnSegWrapper,
              type_list<std::string>, type_list<std::hash<std::string>>,
              type_list<std::equal_to<>>>;

static_assert(!std::is_copy_constructible_v<G::PreparedConnection>);
static_assert(std::is_move_constructible_v<G::PreparedConnection>);
static_assert(!std::is_move_assignable_v<G::PreparedConnection>);

struct MissingTopologyViewCapability {};
struct FalseTopologyViewCapability {
	static constexpr bool HasTopologyViewCapability = false;
};

template <class ViewArg, class Graph>
concept TopologyViewConstructibleFrom =
    requires(Graph &g) { TopologyView<ViewArg>{g}; };

class EnvTestView : public TopologyView<G> {
  public:
	explicit EnvTestView(G &g, std::vector<PartId> env_parts,
	                     std::vector<ConnSegId> env_conns)
	    : TopologyView{g}, env_parts_{std::move(env_parts)},
	      env_conns_{std::move(env_conns)} {}

	std::generator<PartId> parts_in_env(this const EnvTestView self,
	                                    EnvId env_id) {
		if (env_id != 0) {
			co_return;
		}
		for (PartId pid : self.env_parts_) {
			co_yield pid;
		}
	}

	std::generator<ConnSegId> conns_in_env(this const EnvTestView self,
	                                       EnvId env_id) {
		if (env_id != 0) {
			co_return;
		}
		for (ConnSegId csid : self.env_conns_) {
			co_yield csid;
		}
	}

	EnvId part_env_id(PartId pid) const {
		return std::ranges::find(env_parts_, pid) == env_parts_.end()
		           ? RootEnvId
		           : 0;
	}

	EnvId conn_env_id(ConnSegId csid) const {
		return std::ranges::find(env_conns_, csid) == env_conns_.end()
		           ? RootEnvId
		           : 0;
	}

  private:
	std::vector<PartId> env_parts_;
	std::vector<ConnSegId> env_conns_;
};

static_assert(TopologyViewCapability<TopologyView<G>>);
static_assert(TopologyViewCapability<TopologyView<const G>>);
static_assert(TopologyViewConstructibleFrom<G, G>);
static_assert(TopologyViewConstructibleFrom<const G, const G>);
static_assert(!TopologyViewConstructibleFrom<G &, G>);
static_assert(!TopologyViewConstructibleFrom<const G &, const G>);
static_assert(!TopologyViewCapability<MissingTopologyViewCapability>);
static_assert(!TopologyViewCapability<FalseTopologyViewCapability>);
static_assert(MutableTopologyViewCapability<TopologyView<G>>);
static_assert(!MutableTopologyViewCapability<TopologyView<const G>>);
static_assert(MutableTopologyViewCapability<const TopologyView<G>>);
static_assert(!MutableTopologyViewCapability<const TopologyView<const G>>);
static_assert(ConnectCapability<TopologyView<G>>);
static_assert(DisconnectCapability<TopologyView<G>>);
static_assert(ConnectCapability<const TopologyView<G>>);
static_assert(DisconnectCapability<const TopologyView<G>>);
static_assert(!ConnectCapability<TopologyView<const G>>);
static_assert(!DisconnectCapability<TopologyView<const G>>);
static_assert(!ConnectCapability<const TopologyView<const G>>);
static_assert(!DisconnectCapability<const TopologyView<const G>>);
static_assert(
    PartProvisionScopeFor<AllSelection, PartProvisionerView, BrickPart>);
static_assert(ReleasePartCapability<PartProvisionerView>);
static_assert(
    PartProvisionScopeFor<AllSelection, const PartProvisionerView, BrickPart>);
static_assert(ReleasePartCapability<const PartProvisionerView>);
static_assert(
    !PartProvisionScopeFor<AllSelection, ConstPartProvisionerView, BrickPart>);
static_assert(!ReleasePartCapability<ConstPartProvisionerView>);
static_assert(!PartProvisionScopeFor<
              AllSelection, const ConstPartProvisionerView, BrickPart>);
static_assert(!ReleasePartCapability<const ConstPartProvisionerView>);
static_assert(
    !PartProvisionScopeFor<AllSelection, KeyedPartProvisionerView, BrickPart>);
static_assert(ReleasePartCapability<KeyedPartProvisionerView>);
static_assert(TopologySelectionFor<AllSelection, TopologyView<G>>);
static_assert(
    TopologySelectionFor<ComponentSelection<PartId>, TopologyView<G>>);
static_assert(TopologySelectionFor<MultiComponentSelection<>, TopologyView<G>>);
static_assert(
    TopologySelectionFor<MultiComponentSelection<DgVertexId>, TopologyView<G>>);
static_assert(TopologySelectionFor<AllSelection, TopologyView<const G>>);
static_assert(
    TopologySelectionFor<ComponentSelection<PartId>, TopologyView<const G>>);
static_assert(
    TopologySelectionFor<MultiComponentSelection<>, TopologyView<const G>>);
static_assert(TopologySelectionFor<AllSelection, const TopologyView<G>>);
static_assert(
    TopologySelectionFor<ComponentSelection<PartId>, const TopologyView<G>>);
static_assert(
    TopologySelectionFor<MultiComponentSelection<>, const TopologyView<G>>);
static_assert(TopologySelectionFor<AllSelection, const TopologyView<const G>>);
static_assert(TopologySelectionFor<ComponentSelection<PartId>,
                                   const TopologyView<const G>>);
static_assert(TopologySelectionFor<MultiComponentSelection<>,
                                   const TopologyView<const G>>);
static_assert(std::is_aggregate_v<MultiComponentSelection<>>);
static_assert(
    !std::convertible_to<std::vector<PartId>, MultiComponentSelection<>>);
static_assert(EnvIdCapability<EnvTestView>);
static_assert(TopologySelectionFor<EnvSelection, EnvTestView>);

// Build a tiny graph with two parts (pid 0 and 1) and optional third isolated
template <class Graph> static void build_three_parts(Graph &g) {
	// Part 0: has one Stud(10) and one Hole(20)
	auto ifs0 = std::initializer_list<InterfaceSpec>{
	    mk_stud(10, 2, 2), mk_stud(12, 2, 2), mk_hole(20, 2, 2),
	    mk_hole(22, 2, 2)};
	[[maybe_unused]] auto ok0 =
	    g.template add_part<CustomPart>(0.1, BrickColor{255, 0, 0}, ifs0);
	assert(ok0);

	// Part 1: also one Stud(11) and one Hole(21)
	auto ifs1 = std::initializer_list<InterfaceSpec>{
	    mk_stud(11, 2, 2), mk_stud(13, 2, 2), mk_hole(21, 2, 2),
	    mk_hole(23, 2, 2)};
	[[maybe_unused]] auto ok1 =
	    g.template add_part<CustomPart>(0.2, BrickColor{0, 255, 0}, ifs1);
	assert(ok1);

	// Part 2: isolated; only a stud(12)
	auto ifs2 = std::initializer_list<InterfaceSpec>{mk_stud(30, 1, 1),
	                                                 mk_hole(31, 1, 1)};
	[[maybe_unused]] auto ok2 =
	    g.template add_part<CustomPart>(0.3, BrickColor{0, 0, 255}, ifs2);
	assert(ok2);
}

// Convenience aliases for readable InterfaceRefs
static InterfaceRef IR(PartId pid, InterfaceId iid) {
	return {pid, iid};
}

// Collect connected components as sorted PartId sets for easy comparison
static std::vector<std::vector<PartId>> collect_components(const G &g) {
	TopologyView view(g);
	std::vector<std::vector<PartId>> comps;
	for (auto comp : view.components()) {
		std::vector<PartId> verts;
		verts.append_range(comp.vertices());
		std::sort(verts.begin(), verts.end());
		if (!verts.empty()) {
			assert(comp.size() == verts.size());
		}
		comps.push_back(std::move(verts));
	}
	std::sort(comps.begin(), comps.end());
	return comps;
}

// --------------------------- tests ---------------------------

static void test_find_interface_spec_and_lookup_visit() {
	G g; // default resource is fine here
	build_three_parts(g);
	TopologyView view(g);

	// find_interface_spec: existing and missing
	auto s0 = view.find_interface_spec(IR(0, 10));
	auto h0 = view.find_interface_spec(IR(0, 20));
	auto missing = view.find_interface_spec(IR(0, 999));
	assert(s0 && s0->type == InterfaceType::Stud);
	assert(h0 && h0->type == InterfaceType::Hole);
	assert(!missing);

	// part_path: same vertex yields an empty sequence
	int steps_same = 0;
	for (auto [a, b] : view.part_path<PartId>(0, 0)) {
		(void)a;
		(void)b;
		++steps_same;
	}
	assert(steps_same == 0);

	// part_path: missing part id throws
	bool ex_caught = false;
	int steps_missing = 0;
	try {
		for (auto [a, b] : view.part_path<PartId>(PartId{123456u}, PartId{0})) {
			(void)a;
			(void)b;
			++steps_missing;
		}
	} catch (const std::out_of_range &) {
		ex_caught = true;
	}
	assert(ex_caught);
	assert(steps_missing == 0);

	// lookup_topology_transform: identity for u==v; nullopt for unconnected pair
	auto T00 = view.lookup_topology_transform<PartId>(0, 0);
	assert(T00.has_value() && SE3d{}.almost_equal(*T00, SE3d{}.identity()));
	auto T01 = view.lookup_topology_transform<PartId>(0, 1);
	assert(!T01.has_value());
}

static void test_part_bfs_invalid_and_isolated() {
	G g;
	build_three_parts(g); // three isolated parts; no connections yet
	TopologyView view(g);

	// Helper to collect BFS traversal from a given start part id
	auto collect_bfs = [&](PartId start) {
		std::vector<PartId> order;
		std::unordered_map<PartId, Transformd> transforms;
		for (auto [pid, T] : view.component_view(start).topology_transforms()) {
			order.push_back(pid);
			// part_bfs must not visit a part twice
			assert(!transforms.contains(pid));
			transforms.emplace(pid, T);
		}
		return std::pair{std::move(order), std::move(transforms)};
	};

	// Starting from an existing but isolated part: only itself is visited
	{
		auto [order0, T0] = collect_bfs(PartId{0});
		assert(order0.size() == 1);
		assert(order0[0] == PartId{0});
		auto it = T0.find(PartId{0});
		assert(it != T0.end());
		assert(SE3d{}.almost_equal(it->second, SE3d{}.identity()));
	}

	{
		auto [order2, T2] = collect_bfs(PartId{2});
		assert(order2.size() == 1);
		assert(order2[0] == PartId{2});
		auto it = T2.find(PartId{2});
		assert(it != T2.end());
		assert(SE3d{}.almost_equal(it->second, SE3d{}.identity()));
	}

	// Starting from a non-existent / dead part id: throws
	bool ex_caught = false;
	std::size_t count_invalid = 0;
	try {
		for (auto [pid, T] :
		     view.component_view(PartId{9999}).topology_transforms()) {
			(void)pid;
			(void)T;
			++count_invalid;
		}
	} catch (const std::out_of_range &) {
		ex_caught = true;
	}
	assert(ex_caught);
	assert(count_invalid == 0);
}

static void test_part_bfs_matches_lookup_topology_transform() {
	G g;
	build_three_parts(g); // parts 0,1,2

	// Build a simple chain 0-1-2 with non-trivial transforms on each edge.
	ConnectionSegment cs01{};
	cs01.offset = Eigen::Vector2i{1, 0}; // translate along +x
	ConnectionSegment cs12{};
	cs12.offset =
	    Eigen::Vector2i{0, 1}; // translate along +y with valid overlap

	assert(g.connect(IR(0, 10), IR(1, 21), cs01));
	assert(g.connect(IR(1, 11), IR(2, 31), cs12));
	TopologyView view(g);

	auto check_from = [&](PartId start) {
		std::vector<PartId> order;
		std::unordered_map<PartId, Transformd> seen;
		for (auto [pid, T] : view.component_view(start).topology_transforms()) {
			// BFS should not revisit nodes
			assert(!seen.contains(pid));
			seen.emplace(pid, T);
			order.push_back(pid);
		}

		// We built a connected chain of three parts
		assert(seen.size() == 3);
		assert(order.size() == 3);
		assert(order.front() == start);

		// Start node must have identity transform
		auto it_start = seen.find(start);
		assert(it_start != seen.end());
		assert(SE3d{}.almost_equal(it_start->second, SE3d{}.identity()));

		// For every reachable part, BFS-reported transform must match lookup_topology_transform
		for (PartId pid : {PartId{0}, PartId{1}, PartId{2}}) {
			auto it = seen.find(pid);
			assert(it != seen.end());
			auto T_expected =
			    view.lookup_topology_transform<PartId>(start, pid);
			assert(T_expected.has_value());
			assert(SE3d{}.almost_equal(it->second, *T_expected));
		}
	};

	check_from(PartId{0});
	check_from(PartId{1});
	check_from(PartId{2});
}

static void test_component_view_accepts_and_returns_part_keys() {
	G g;
	build_three_parts(g);

	ConnectionSegment cs01{};
	cs01.offset = Eigen::Vector2i{1, 0};
	ConnectionSegment cs12{};
	cs12.offset = Eigen::Vector2i{0, 1};

	assert(g.connect(IR(0, 10), IR(1, 21), cs01));
	assert(g.connect(IR(1, 11), IR(2, 31), cs12));
	TopologyView view(g);

	DgVertexId dg0 = g.parts().template key_of<DgVertexId>(PartId{0});
	DgVertexId dg1 = g.parts().template key_of<DgVertexId>(PartId{1});
	DgVertexId dg2 = g.parts().template key_of<DgVertexId>(PartId{2});

	assert(view.is_connected(dg0, dg2));
	assert(view.component_view(dg0).root() == PartId{0});
	assert(view.component_view(dg0).root<DgVertexId>() == dg0);

	std::vector<DgVertexId> vertices;
	vertices.append_range(view.component_view(dg0).vertices<DgVertexId>());
	assert(vertices.size() == 3);
	assert(std::ranges::find(vertices, dg0) != vertices.end());
	assert(std::ranges::find(vertices, dg1) != vertices.end());
	assert(std::ranges::find(vertices, dg2) != vertices.end());

	std::vector<DgVertexId> entry_vertices;
	for (auto entry : view.component_view(dg0).parts()) {
		entry_vertices.push_back(entry.key<DgVertexId>());
		entry.visit([](const auto &pw) { assert(pw.wrapped().mass() > 0.0); });
	}

	assert(entry_vertices.size() == 3);
	assert(std::ranges::find(entry_vertices, dg0) != entry_vertices.end());
	assert(std::ranges::find(entry_vertices, dg1) != entry_vertices.end());
	assert(std::ranges::find(entry_vertices, dg2) != entry_vertices.end());

	auto mutable_cc = view.component_view(dg0);
	std::vector<DgVertexId> mutable_entry_vertices;
	for (TopologyView<G>::PartEntry entry : mutable_cc.parts()) {
		mutable_entry_vertices.push_back(entry.key<DgVertexId>());
	}
	assert(mutable_entry_vertices.size() == 3);
	assert(std::ranges::find(mutable_entry_vertices, dg0) !=
	       mutable_entry_vertices.end());
	assert(std::ranges::find(mutable_entry_vertices, dg1) !=
	       mutable_entry_vertices.end());
	assert(std::ranges::find(mutable_entry_vertices, dg2) !=
	       mutable_entry_vertices.end());

	std::vector<ConnSegId> mutable_conn_entry_ids;
	for (TopologyView<G>::ConnSegEntry entry :
	     mutable_cc.connection_segments()) {
		mutable_conn_entry_ids.push_back(entry.template key<ConnSegId>());
		entry.value().wrapped().offset = Eigen::Vector2i{7, 0};
	}
	assert(mutable_conn_entry_ids.size() == 2);
	for (ConnSegId csid : mutable_conn_entry_ids) {
		assert(view.connection_segment_at(csid).wrapped().offset ==
		       Eigen::Vector2i(7, 0));
	}

	const G &read_graph = g;
	TopologyView read_view(read_graph);
	auto read_cc = read_view.component_view(dg0);
	std::vector<DgVertexId> read_entry_vertices;
	for (TopologyView<const G>::PartConstEntry entry : read_cc.parts()) {
		read_entry_vertices.push_back(entry.key<DgVertexId>());
	}
	assert(read_entry_vertices.size() == 3);
	assert(std::ranges::find(read_entry_vertices, dg0) !=
	       read_entry_vertices.end());
	assert(std::ranges::find(read_entry_vertices, dg1) !=
	       read_entry_vertices.end());
	assert(std::ranges::find(read_entry_vertices, dg2) !=
	       read_entry_vertices.end());

	std::vector<ConnSegId> read_conn_entry_ids;
	for (TopologyView<const G>::ConnSegConstEntry entry :
	     read_cc.connection_segments()) {
		read_conn_entry_ids.push_back(entry.template key<ConnSegId>());
	}
	assert(read_conn_entry_ids.size() == 2);

	std::size_t tree_edge_count = 0;
	for (auto [u, v] : view.component_view(dg0).tree_edges<DgVertexId>()) {
		assert(view.is_connected(u, v));
		++tree_edge_count;
	}
	assert(tree_edge_count == 2);

	std::size_t transform_count = 0;
	for (auto [dgid, T] :
	     view.component_view(dg0).topology_transforms<DgVertexId>()) {
		auto expected = view.lookup_topology_transform(dg0, dgid);
		assert(expected.has_value());
		assert(SE3d{}.almost_equal(T, *expected));
		++transform_count;
	}
	assert(transform_count == 3);

	bool ex_caught = false;
	try {
		(void)view.component_view(DgVertexId{999999});
	} catch (const std::out_of_range &) {
		ex_caught = true;
	}
	assert(ex_caught);
}

static void test_topology_adaptor_generators_survive_temporaries() {
	G g;
	build_three_parts(g);

	ConnectionSegment cs01{};
	cs01.offset = Eigen::Vector2i{1, 0};
	ConnectionSegment cs12{};
	cs12.offset = Eigen::Vector2i{0, 1};

	assert(g.connect(IR(0, 10), IR(1, 21), cs01));
	assert(g.connect(IR(1, 11), IR(2, 31), cs12));
	TopologyView view(g);

	DgVertexId dg0 = g.parts().template key_of<DgVertexId>(PartId{0});
	DgVertexId dg1 = g.parts().template key_of<DgVertexId>(PartId{1});
	DgVertexId dg2 = g.parts().template key_of<DgVertexId>(PartId{2});

	auto vertices = view.component_view(dg0).vertices<DgVertexId>();
	std::vector<DgVertexId> vertex_ids;
	vertex_ids.append_range(vertices);
	assert(vertex_ids.size() == 3);
	assert(std::ranges::find(vertex_ids, dg0) != vertex_ids.end());
	assert(std::ranges::find(vertex_ids, dg1) != vertex_ids.end());
	assert(std::ranges::find(vertex_ids, dg2) != vertex_ids.end());

	auto parts = view.component_view(dg0).parts();
	std::vector<DgVertexId> part_entry_ids;
	for (TopologyView<G>::PartEntry entry : parts) {
		part_entry_ids.push_back(entry.key<DgVertexId>());
	}
	assert(part_entry_ids.size() == 3);
	assert(std::ranges::find(part_entry_ids, dg0) != part_entry_ids.end());
	assert(std::ranges::find(part_entry_ids, dg1) != part_entry_ids.end());
	assert(std::ranges::find(part_entry_ids, dg2) != part_entry_ids.end());

	auto edges = view.component_view(dg0).edges<DgVertexId>();
	std::size_t edge_count = 0;
	for (auto [u, v] : edges) {
		assert(view.is_connected(u, v));
		++edge_count;
	}
	assert(edge_count == 2);

	auto tree_edges = view.component_view(dg0).tree_edges<DgVertexId>();
	std::size_t tree_edge_count = 0;
	for (auto [u, v] : tree_edges) {
		assert(view.is_connected(u, v));
		++tree_edge_count;
	}
	assert(tree_edge_count == 2);

	auto transforms =
	    view.component_view(dg0).topology_transforms<DgVertexId>();
	std::size_t transform_count = 0;
	for (auto [dgid, T] : transforms) {
		auto expected = view.lookup_topology_transform(dg0, dgid);
		assert(expected.has_value());
		assert(SE3d{}.almost_equal(T, *expected));
		++transform_count;
	}
	assert(transform_count == 3);

	auto conn_segs = view.component_view(dg0).connection_segments();
	std::vector<ConnSegId> conn_seg_ids;
	for (TopologyView<G>::ConnSegEntry entry : conn_segs) {
		conn_seg_ids.push_back(entry.template key<ConnSegId>());
		entry.value().wrapped().offset = Eigen::Vector2i{3, 0};
	}
	assert(conn_seg_ids.size() == 2);
	for (ConnSegId csid : conn_seg_ids) {
		assert(view.connection_segment_at(csid).wrapped().offset ==
		       Eigen::Vector2i(3, 0));
	}

	auto path = TopologyView{g}.part_path<PartId>(PartId{0}, PartId{2});
	std::size_t path_edge_count = 0;
	for (auto [u, v] : path) {
		assert(view.is_connected(u, v));
		++path_edge_count;
	}
	assert(path_edge_count == 2);

	auto components = TopologyView{g}.components();
	std::size_t component_count = 0;
	for (auto cc : components) {
		assert(cc.size() == 3);
		assert(cc.root() == PartId{0});
		++component_count;
	}
	assert(component_count == 1);
}

static void test_topology_selection_generators_survive_temporaries() {
	G g;
	build_three_parts(g);

	ConnectionSegment cs01{};
	ConnectionSegment cs12{};
	assert(g.connect(IR(0, 10), IR(1, 21), cs01));
	assert(g.connect(IR(1, 11), IR(2, 31), cs12));

	TopologyView view(g);

	auto all_roots = (TopologyView{g} | AllSelection{}).roots();
	std::vector<PartId> root_ids;
	root_ids.append_range(all_roots);
	assert(root_ids.size() == 1);
	assert(view.component_view(root_ids.front()).size() == 3);

	auto component_part_ids =
	    (TopologyView{g} | ComponentSelection{PartId{0}}).part_ids();
	std::vector<PartId> part_ids;
	part_ids.append_range(component_part_ids);
	std::sort(part_ids.begin(), part_ids.end());
	assert((part_ids == std::vector<PartId>{0, 1, 2}));

	auto component_part_entries =
	    (TopologyView{g} | ComponentSelection{PartId{0}}).part_entries();
	std::vector<PartId> part_entry_ids;
	for (TopologyView<G>::PartEntry entry : component_part_entries) {
		part_entry_ids.push_back(entry.template key<PartId>());
	}
	std::sort(part_entry_ids.begin(), part_entry_ids.end());
	assert(part_entry_ids == part_ids);

	auto component_conn_ids = (TopologyView{g} | ComponentSelection{PartId{0}})
	                              .connection_segment_ids();
	std::vector<ConnSegId> conn_ids;
	conn_ids.append_range(component_conn_ids);
	std::sort(conn_ids.begin(), conn_ids.end());
	assert(conn_ids.size() == 2);

	auto component_conn_entries =
	    (TopologyView{g} | ComponentSelection{PartId{0}})
	        .connection_segment_entries();
	std::vector<ConnSegId> conn_entry_ids;
	for (auto &entry : component_conn_entries) {
		conn_entry_ids.push_back(entry.template key<ConnSegId>());
		entry.value().wrapped().offset = Eigen::Vector2i{4, 0};
	}
	std::sort(conn_entry_ids.begin(), conn_entry_ids.end());
	assert(conn_entry_ids == conn_ids);
	for (ConnSegId csid : conn_ids) {
		assert(view.connection_segment_at(csid).wrapped().offset ==
		       Eigen::Vector2i(4, 0));
	}

	EnvTestView env_view{g, {1, 0, 2}, conn_ids};
	auto env_part_ids = (env_view | EnvSelection{0}).part_ids();
	std::vector<PartId> env_part_id_values;
	env_part_id_values.append_range(env_part_ids);
	std::sort(env_part_id_values.begin(), env_part_id_values.end());
	assert(env_part_id_values == part_ids);

	auto env_part_entries = (env_view | EnvSelection{0}).part_entries();
	std::vector<PartId> env_part_entry_ids;
	for (TopologyView<G>::PartEntry entry : env_part_entries) {
		env_part_entry_ids.push_back(entry.template key<PartId>());
	}
	std::sort(env_part_entry_ids.begin(), env_part_entry_ids.end());
	assert(env_part_entry_ids == part_ids);

	auto env_conn_ids = (env_view | EnvSelection{0}).connection_segment_ids();
	std::vector<ConnSegId> env_conn_id_values;
	env_conn_id_values.append_range(env_conn_ids);
	std::sort(env_conn_id_values.begin(), env_conn_id_values.end());
	assert(env_conn_id_values == conn_ids);

	auto env_conn_entries =
	    (env_view | EnvSelection{0}).connection_segment_entries();
	std::vector<ConnSegId> env_conn_entry_ids;
	for (auto &entry : env_conn_entries) {
		env_conn_entry_ids.push_back(entry.template key<ConnSegId>());
		entry.value().wrapped().offset = Eigen::Vector2i{5, 0};
	}
	std::sort(env_conn_entry_ids.begin(), env_conn_entry_ids.end());
	assert(env_conn_entry_ids == conn_ids);
	for (ConnSegId csid : conn_ids) {
		assert(view.connection_segment_at(csid).wrapped().offset ==
		       Eigen::Vector2i(5, 0));
	}

	auto env_roots = (env_view | EnvSelection{0}).roots();
	std::vector<PartId> env_root_ids;
	env_root_ids.append_range(env_roots);
	assert(env_root_ids.size() == 1);
	assert(view.component_view(env_root_ids.front()).size() == 3);
}

static void test_topology_selection_entries() {
	G g;
	build_three_parts(g);

	ConnectionSegment cs01{};
	assert(g.connect(IR(0, 10), IR(1, 21), cs01));

	TopologyView view(g);
	auto all = view | AllSelection{};
	std::vector<PartId> part_ids;
	part_ids.append_range(all.part_ids());
	std::sort(part_ids.begin(), part_ids.end());

	std::vector<PartId> part_entry_ids;
	for (auto entry : all.part_entries()) {
		part_entry_ids.push_back(entry.template key<PartId>());
	}
	std::sort(part_entry_ids.begin(), part_entry_ids.end());
	assert(part_entry_ids == part_ids);

	std::vector<ConnSegId> conn_ids;
	conn_ids.append_range(all.connection_segment_ids());
	std::sort(conn_ids.begin(), conn_ids.end());

	std::vector<ConnSegId> conn_entry_ids;
	for (auto &entry : all.connection_segment_entries()) {
		conn_entry_ids.push_back(entry.template key<ConnSegId>());
		entry.value().wrapped().offset = Eigen::Vector2i{1, 0};
	}
	std::sort(conn_entry_ids.begin(), conn_entry_ids.end());
	assert(conn_entry_ids == conn_ids);
	assert(view.connection_segment_at(conn_ids.front()).wrapped().offset ==
	       Eigen::Vector2i(1, 0));

	const TopologyView const_view(g);
	const_view.connection_segment_at(conn_ids.front()).wrapped().offset =
	    Eigen::Vector2i{2, 0};
	assert(view.connection_segment_at(conn_ids.front()).wrapped().offset ==
	       Eigen::Vector2i(2, 0));

	const auto const_all = const_view | AllSelection{};
	std::vector<PartId> const_part_entry_ids;
	for (auto entry : const_all.part_entries()) {
		const_part_entry_ids.push_back(entry.template key<PartId>());
	}
	std::sort(const_part_entry_ids.begin(), const_part_entry_ids.end());
	assert(const_part_entry_ids == part_ids);

	std::vector<ConnSegId> const_conn_entry_ids;
	for (auto &entry : const_all.connection_segment_entries()) {
		const_conn_entry_ids.push_back(entry.template key<ConnSegId>());
		entry.value().wrapped().offset = Eigen::Vector2i{3, 0};
	}
	std::sort(const_conn_entry_ids.begin(), const_conn_entry_ids.end());
	assert(const_conn_entry_ids == conn_ids);
	assert(view.connection_segment_at(conn_ids.front()).wrapped().offset ==
	       Eigen::Vector2i(3, 0));

	const auto const_component = const_view | ComponentSelection{PartId{0}};
	for (auto &entry : const_component.connection_segment_entries()) {
		entry.value().wrapped().offset = Eigen::Vector2i{4, 0};
	}
	assert(view.connection_segment_at(conn_ids.front()).wrapped().offset ==
	       Eigen::Vector2i(4, 0));

	const G &read_graph = g;
	TopologyView read_view(read_graph);
	auto read_all = read_view | AllSelection{};
	std::vector<ConnSegId> read_conn_entry_ids;
	for (const auto &entry : read_all.connection_segment_entries()) {
		read_conn_entry_ids.push_back(entry.template key<ConnSegId>());
	}
	std::sort(read_conn_entry_ids.begin(), read_conn_entry_ids.end());
	assert(read_conn_entry_ids == conn_ids);

	auto read_component = read_view | ComponentSelection{PartId{0}};
	std::vector<PartId> read_component_entry_ids;
	for (TopologyView<const G>::PartConstEntry entry :
	     read_component.part_entries()) {
		read_component_entry_ids.push_back(entry.template key<PartId>());
	}
	std::sort(read_component_entry_ids.begin(), read_component_entry_ids.end());
	assert((read_component_entry_ids == std::vector<PartId>{0, 1}));

	std::vector<ConnSegId> read_component_conn_entry_ids;
	for (TopologyView<const G>::ConnSegConstEntry entry :
	     read_component.connection_segment_entries()) {
		read_component_conn_entry_ids.push_back(
		    entry.template key<ConnSegId>());
	}
	assert(read_component_conn_entry_ids.size() == 1);
	assert(read_component_conn_entry_ids.front() == conn_ids.front());

	auto component = view | ComponentSelection{PartId{0}};
	std::vector<PartId> component_entry_ids;
	for (TopologyView<G>::PartEntry entry : component.part_entries()) {
		component_entry_ids.push_back(entry.template key<PartId>());
	}
	std::sort(component_entry_ids.begin(), component_entry_ids.end());
	assert((component_entry_ids == std::vector<PartId>{0, 1}));

	std::vector<ConnSegId> component_conn_entry_ids;
	for (auto &entry : component.connection_segment_entries()) {
		component_conn_entry_ids.push_back(entry.template key<ConnSegId>());
		entry.value().wrapped().offset = Eigen::Vector2i{5, 0};
	}
	assert(component_conn_entry_ids.size() == 1);
	assert(component_conn_entry_ids.front() == conn_ids.front());
	assert(view.connection_segment_at(conn_ids.front()).wrapped().offset ==
	       Eigen::Vector2i(5, 0));

	auto isolated = view | ComponentSelection{PartId{2}};
	int isolated_conn_entries = 0;
	for (auto &entry : isolated.connection_segment_entries()) {
		(void)entry;
		++isolated_conn_entries;
	}
	assert(isolated_conn_entries == 0);
}

static void test_multi_component_selection() {
	G g;
	build_three_parts(g);

	ConnectionSegment cs01{};
	auto csid01 = g.connect(IR(0, 10), IR(1, 21), cs01);
	assert(csid01);

	TopologyView view(g);
	auto selection = view | MultiComponentSelection{
	                            std::vector{PartId{2}, PartId{0}, PartId{1}}};
	static_assert(
	    std::same_as<decltype(selection.roots()), std::span<const PartId>>);

	std::vector<PartId> roots;
	roots.append_range(selection.roots());
	assert((roots == std::vector<PartId>{2, 0}));

	std::vector<PartId> part_ids;
	part_ids.append_range(selection.part_ids());
	std::sort(part_ids.begin(), part_ids.end());
	assert((part_ids == std::vector<PartId>{0, 1, 2}));

	std::vector<PartId> part_entry_ids;
	for (TopologyView<G>::PartEntry entry : selection.part_entries()) {
		part_entry_ids.push_back(entry.template key<PartId>());
	}
	std::sort(part_entry_ids.begin(), part_entry_ids.end());
	assert(part_entry_ids == part_ids);

	std::vector<ConnSegId> conn_ids;
	conn_ids.append_range(selection.connection_segment_ids());
	assert(conn_ids.size() == 1);
	assert(conn_ids.front() == *csid01);

	std::vector<ConnSegId> conn_entry_ids;
	for (auto &entry : selection.connection_segment_entries()) {
		conn_entry_ids.push_back(entry.template key<ConnSegId>());
	}
	assert(conn_entry_ids == conn_ids);

	assert(selection.contains_part(PartId{0}));
	assert(selection.contains_part(PartId{1}));
	assert(selection.contains_part(PartId{2}));
	assert(!selection.contains_part(PartId{999}));
	assert(selection.contains_connection(*csid01));
	assert(!selection.contains_connection(ConnSegId{999}));

	auto empty = view | MultiComponentSelection{std::vector<PartId>{}};
	assert(std::ranges::distance(empty.roots()) == 0);
	assert(std::ranges::distance(empty.part_ids()) == 0);
	assert(std::ranges::distance(empty.connection_segment_ids()) == 0);
	assert(!empty.contains_part(PartId{0}));
	assert(!empty.contains_connection(*csid01));

	auto temporary_part_ids = (TopologyView{g} |
	                           MultiComponentSelection{
	                               std::vector{PartId{2}, PartId{0}, PartId{1}},
	                           })
	                              .part_ids();
	std::vector<PartId> temporary_part_id_values;
	temporary_part_id_values.append_range(temporary_part_ids);
	std::sort(temporary_part_id_values.begin(), temporary_part_id_values.end());
	assert(temporary_part_id_values == part_ids);

	DgVertexId dg2 = g.parts().template key_of<DgVertexId>(PartId{2});
	DgVertexId dg0 = g.parts().template key_of<DgVertexId>(PartId{0});
	std::vector<DgVertexId> dg_seeds{dg2, dg0};
	static_assert(std::same_as<decltype(MultiComponentSelection{dg_seeds}),
	                           MultiComponentSelection<DgVertexId>>);
	auto dg_selection = view | MultiComponentSelection{dg_seeds};
	std::vector<PartId> dg_selection_roots;
	dg_selection_roots.append_range(dg_selection.roots());
	assert((dg_selection_roots == std::vector<PartId>{2, 0}));
}

static void test_topology_view_connection_edit_capabilities() {
	G g;
	build_three_parts(g);
	TopologyView view(g);

	ConnectionSegment cs{};
	auto connected = view.connect(IR(0, 10), IR(1, 21), cs, AlignPolicy::None);
	assert(connected);
	assert(view.is_connected(PartId{0}, PartId{1}));
	assert(view.connection_segments().size() == 1);

	auto duplicate =
	    view.connect(IR(0, 10), IR(1, 21), cs, AlignPolicy::MoveHoleComponent);
	assert_connect_error(duplicate, ConnectError::AlreadyConnected);

	assert(view.disconnect(*connected));
	assert(!view.is_connected(PartId{0}, PartId{1}));
	assert(view.connection_segments().size() == 0);
	auto missing = view.disconnect(*connected);
	assert(!missing);
	assert(missing.error() == DisconnectError::NoSuchConnection);

	auto reconnected =
	    view.connect(IR(0, 10), IR(1, 21), cs, AlignPolicy::MoveStudComponent);
	assert(reconnected);
	assert(view.is_connected(PartId{0}, PartId{1}));

	const TopologyView const_view(g);
	assert(const_view.disconnect(*reconnected));
	assert(!view.is_connected(PartId{0}, PartId{1}));
}

static void test_part_provision_release_contract() {
	PartProvisionerGraph g;
	PartProvisionerView view{g};
	PartProvisioner provisioner{view, AllSelection{}};

	const BrickPart stud_part{2, 4, BrickHeightPerPlate, BrickColor{255, 0, 0}};
	const BrickPart hole_part{2, 4, BrickHeightPerPlate, BrickColor{0, 255, 0}};

	auto stud_pid = provisioner.provision_part(stud_part);
	auto hole_pid = provisioner.provision_part(hole_part);
	assert(stud_pid && hole_pid);
	assert(*stud_pid != *hole_pid);

	using PartWrapper = SimplePartWrapper<BrickPart>;
	const PartWrapper *stored_stud =
	    view.parts().find_value<PartWrapper>(*stud_pid);
	const PartWrapper *stored_hole =
	    view.parts().find_value<PartWrapper>(*hole_pid);
	assert(stored_stud && stored_hole);
	assert(stored_stud->wrapped() == stud_part);
	assert(stored_hole->wrapped() == hole_part);

	ConnectionSegment segment{};
	auto connected = view.connect({*stud_pid, BrickPart::StudId},
	                              {*hole_pid, BrickPart::HoleId}, segment,
	                              AlignPolicy::None);
	assert(connected);

	auto released = view.release_part(*stud_pid);
	assert(released);
	assert(!view.parts().contains(*stud_pid));
	assert(view.parts().contains(*hole_pid));
	assert(!view.connection_segments().contains(*connected));
	assert(view.connection_bundles().empty());

	auto stale_release = view.release_part(*stud_pid);
	assert(!stale_release);
	assert(stale_release.error() == ReleasePartError::NoSuchPart);

	auto replacement_pid = provisioner.provision_part(stud_part);
	assert(replacement_pid);
	assert(*replacement_pid != *stud_pid);
	const PartWrapper *stored_replacement =
	    view.parts().find_value<PartWrapper>(*replacement_pid);
	assert(stored_replacement);
	assert(stored_replacement->wrapped() == stud_part);
}

static void test_prepare_connect_errors_and_abandonment() {
	G g;
	build_three_parts(g);
	ConnectionSegment cs{};

	assert_connect_error(g.prepare_connect(IR(9999, 10), IR(1, 21), cs),
	                     ConnectError::NoSuchEndpoint);
	assert_connect_error(g.prepare_connect(IR(0, 10), IR(1, 999), cs),
	                     ConnectError::NoSuchEndpoint);
	assert_connect_error(g.prepare_connect(IR(0, 20), IR(1, 11), cs),
	                     ConnectError::IncompatibleInterfaces);
	assert_connect_error(g.prepare_connect(IR(0, 10), IR(0, 20), cs),
	                     ConnectError::SelfConnectionDisallowed);

	ConnectionSegment no_overlap{};
	no_overlap.offset = Eigen::Vector2i{0, 2};
	assert_connect_error(g.prepare_connect(IR(0, 10), IR(1, 21), no_overlap),
	                     ConnectError::NoOverlap);
	assert(g.connection_segments().empty());
	assert(g.connection_bundles().empty());

	{
		auto abandoned = g.prepare_connect(IR(0, 10), IR(1, 21), cs);
		assert(abandoned);
		assert(g.connection_segments().empty());
		assert(g.connection_bundles().empty());
	}

	auto connected = g.connect(IR(0, 10), IR(1, 21), cs);
	assert(connected && *connected == ConnSegId{0});
	assert_connect_error(g.prepare_connect(IR(0, 10), IR(1, 21), cs),
	                     ConnectError::AlreadyConnected);

	ConnectionSegment inconsistent{};
	inconsistent.offset = Eigen::Vector2i{1, 0};
	assert_connect_error(g.prepare_connect(IR(0, 12), IR(1, 23), inconsistent),
	                     ConnectError::InconsistentTransform);
	assert(g.connection_segments().size() == 1);
	assert(g.connection_bundles().size() == 1);
}

static void test_prepared_connection_accessors_and_lifetime() {
	G g;
	build_three_parts(g);
	ConnectionSegment cs{};

	auto prepared = g.prepare_connect(IR(0, 10), IR(1, 21), cs);
	assert(prepared);
	assert(!prepared->parts_already_connected());
	assert(SE3d{}.almost_equal(prepared->stud_hole_transform(),
	                           SE3d{}.identity()));
	assert(g.connection_segments().empty());

	G::PreparedConnection moved{std::move(prepared.value())};
	bool moved_from_threw = false;
	try {
		[[maybe_unused]] auto result = prepared->commit();
	} catch (const std::logic_error &) {
		moved_from_threw = true;
	}
	assert(moved_from_threw);

	auto committed = moved.commit();
	assert(committed && *committed == ConnSegId{0});
	assert(g.connection_segments().size() == 1);
	assert(g.connection_bundles().size() == 1);

	bool consumed_threw = false;
	try {
		[[maybe_unused]] auto result = moved.commit();
	} catch (const std::logic_error &) {
		consumed_threw = true;
	}
	assert(consumed_threw);

	G cycle_graph;
	build_three_parts(cycle_graph);
	assert(cycle_graph.connect(IR(0, 10), IR(1, 21), cs));
	assert(cycle_graph.connect(IR(1, 11), IR(2, 31), cs));
	auto cycle = cycle_graph.prepare_connect(IR(0, 12), IR(2, 31), cs);
	assert(cycle);
	assert(cycle->parts_already_connected());
	assert(cycle->commit());
	assert(cycle_graph.connection_bundles().size() == 3);
}

static void test_prepared_connection_detects_stale_graph() {
	ConnectionSegment cs{};

	G id_changed_graph;
	build_three_parts(id_changed_graph);
	auto id_changed =
	    id_changed_graph.prepare_connect(IR(0, 10), IR(1, 21), cs);
	assert(id_changed);
	assert(id_changed_graph.connect(IR(1, 11), IR(2, 31), cs));
	bool id_changed_threw = false;
	try {
		[[maybe_unused]] auto result = id_changed->commit();
	} catch (const std::logic_error &) {
		id_changed_threw = true;
	}
	assert(id_changed_threw);

	G endpoint_removed_graph;
	build_three_parts(endpoint_removed_graph);
	auto endpoint_removed =
	    endpoint_removed_graph.prepare_connect(IR(0, 10), IR(1, 21), cs);
	assert(endpoint_removed);
	assert(endpoint_removed_graph.remove_part(PartId{0}));
	bool endpoint_removed_threw = false;
	try {
		[[maybe_unused]] auto result = endpoint_removed->commit();
	} catch (const std::logic_error &) {
		endpoint_removed_threw = true;
	}
	assert(endpoint_removed_threw);
}

static void test_prepared_connection_key_collision_retry() {
	KeyedMoveOnlyGraph g;
	build_three_parts(g);
	ConnectionSegment cs{};
	int construction_count = 0;

	auto first =
	    g.prepare_connect(IR(0, 10), IR(1, 21), cs, &construction_count);
	assert(first);
	assert(construction_count == 1);
	auto first_id = first->commit(std::string{"shared"});
	assert(first_id && *first_id == ConnSegId{0});
	assert(construction_count == 1);

	auto second =
	    g.prepare_connect(IR(0, 12), IR(1, 23), cs, &construction_count);
	assert(second);
	assert(second->parts_already_connected());
	assert(construction_count == 2);
	auto collision = second->commit(std::string{"shared"});
	assert_connect_error(collision, ConnectError::KeyCollision);
	assert(g.connection_segments().size() == 1);
	assert(g.connection_bundles().size() == 1);
	assert(construction_count == 2);

	auto second_id = second->commit(std::string{"second"});
	assert(second_id && *second_id == ConnSegId{1});
	assert(g.connection_segments().size() == 2);
	assert(g.connection_bundles().size() == 1);
	assert(construction_count == 2);
	assert(g.connection_segments().template key_of<std::string>(*second_id) ==
	       "second");
}

static void test_connect_matches_explicit_prepare_commit() {
	G atomic_graph;
	G prepared_graph;
	build_three_parts(atomic_graph);
	build_three_parts(prepared_graph);
	ConnectionSegment cs{};

	auto atomic_id = atomic_graph.connect(IR(0, 10), IR(1, 21), cs);
	auto prepared = prepared_graph.prepare_connect(IR(0, 10), IR(1, 21), cs);
	assert(prepared);
	auto prepared_id = prepared->commit();
	assert(atomic_id && prepared_id && *atomic_id == *prepared_id);
	assert(atomic_graph.connection_segments().size() ==
	       prepared_graph.connection_segments().size());
	assert(atomic_graph.connection_bundles().size() ==
	       prepared_graph.connection_bundles().size());

	const ConnectionBundle &atomic_bundle =
	    atomic_graph.connection_bundles().at({0, 1}).wrapped();
	const ConnectionBundle &prepared_bundle =
	    prepared_graph.connection_bundles().at({0, 1}).wrapped();
	assert(SE3d{}.almost_equal(atomic_bundle.T_a_b, prepared_bundle.T_a_b));
	assert(SE3d{}.almost_equal(atomic_bundle.T_b_a, prepared_bundle.T_b_a));
}

// components(): empty graph and graph with isolated parts
static void test_components_empty_and_singletons() {
	{
		G g;
		auto comps = collect_components(g);
		assert(comps.empty());
	}

	{
		G g;
		build_three_parts(g); // three isolated parts 0,1,2
		auto comps = collect_components(g);

		std::vector<std::vector<PartId>> expected{
		    {PartId{0}}, {PartId{1}}, {PartId{2}}};
		std::sort(expected.begin(), expected.end());

		assert(comps == expected);
	}
}

// components(): connectivity after adding edges between parts
static void test_components_with_connections() {
	G g;
	build_three_parts(g); // 0,1,2

	ConnectionSegment cs{}; // identity transform
	assert(g.connect(IR(0, 10), IR(1, 21), cs));

	auto comps = collect_components(g);

	std::vector<std::vector<PartId>> expected{{PartId{0}, PartId{1}},
	                                          {PartId{2}}};
	for (auto &v : expected) {
		std::sort(v.begin(), v.end());
	}
	std::sort(expected.begin(), expected.end());

	assert(comps == expected);
}

// components(): stay consistent after removing parts
static void test_components_after_removals() {
	G g;
	build_three_parts(g); // 0,1,2

	ConnectionSegment cs{}; // identity transform on each edge
	assert(g.connect(IR(0, 10), IR(1, 21), cs)); // 0-1
	assert(g.connect(IR(1, 11), IR(2, 31), cs)); // 1-2

	// All three parts should be in one component
	{
		auto comps = collect_components(g);
		std::vector<std::vector<PartId>> expected{
		    {PartId{0}, PartId{1}, PartId{2}}};
		for (auto &v : expected) {
			std::sort(v.begin(), v.end());
		}
		std::sort(expected.begin(), expected.end());
		assert(comps == expected);
	}

	// Remove middle part; remaining parts must become separate components
	assert(g.remove_part(PartId{1}));

	{
		auto comps = collect_components(g);
		std::vector<std::vector<PartId>> expected{{PartId{0}}, {PartId{2}}};
		std::sort(expected.begin(), expected.end());
		assert(comps == expected);
	}
}

static void test_connect_branches_and_bundle() {
	G g;
	build_three_parts(g);

	// Wrong types: stud/hole reversed → false
	ConnectionSegment cs0; // default offset(0,0), yaw=0
	auto r_wrong = g.connect(IR(0, 20), IR(1, 11), cs0);
	assert_connect_error(r_wrong, ConnectError::IncompatibleInterfaces);

	// Missing iface on either side → false
	auto r_miss1 = g.connect(IR(0, 999), IR(1, 21), cs0);
	auto r_miss2 = g.connect(IR(0, 10), IR(1, 999), cs0);
	assert_connect_error(r_miss1, ConnectError::NoSuchEndpoint);
	assert_connect_error(r_miss2, ConnectError::NoSuchEndpoint);

	// First valid connect (stud 0:10 -> hole 1:21). Bundle does not exist yet.
	auto r1 = g.connect(IR(0, 10), IR(1, 21), cs0);
	assert(r1);

	// Duplicate same segment (same (stud,hole)) → guarded by conn_segs_.contains → false
	auto r_dup_seg = g.connect(IR(0, 10), IR(1, 21), cs0);
	assert_connect_error(r_dup_seg, ConnectError::AlreadyConnected);

	// Bundle exists now for endpoint {0,1}; attempt another segment between
	// the same endpoint but different interface pair and different transform.
	ConnectionSegment cs_diff;
	cs_diff.offset = Eigen::Vector2i{1, 0}; // different from default (0,0)
	auto r_diff_T = g.connect(IR(0, 12), IR(1, 23), cs_diff);
	assert_connect_error(r_diff_T, ConnectError::InconsistentTransform);

	// Validate connection_segments count and bundle contents
	assert(g.connection_segments().size() == 1);
	assert(g.connection_bundles().size() == 1);

	// The single bundle should carry csid 0 and T_a_b/T_b_a as identity/inverse
	const auto &bundles = g.connection_bundles();
	ConnectionBundleKey key{0u, 1u};
	auto it = bundles.find(key);
	assert(it != bundles.end());
	const ConnectionBundle &bundle = it->second.wrapped();
	assert(bundle.conn_seg_ids.size() == 1 && bundle.conn_seg_ids.contains(0));
	// With cs0 == identity transform (poses identity, offset 0)
	Transformd T = SE3d{}.identity();
	assert(SE3d{}.almost_equal(bundle.T_a_b, T) ||
	       SE3d{}.almost_equal(bundle.T_b_a, T));
	Transformd Tinvt = inverse(T);
	assert(SE3d{}.almost_equal(bundle.T_a_b, Tinvt) ||
	       SE3d{}.almost_equal(bundle.T_b_a, Tinvt));

	// Part adjacency updated
	using PW = SimplePartWrapper<CustomPart>;
	const PW *p0 = g.parts().find_value<PW>(PartId{0});
	const PW *p1 = g.parts().find_value<PW>(PartId{1});
	assert(p0 && p1);
	assert(p0->outgoings().contains(ConnSegId{0}));
	assert(p1->incomings().contains(ConnSegId{0}));
	assert(p0->neighbor_parts().contains(PartId{1}));
	assert(p1->neighbor_parts().contains(PartId{0}));
}

// Validate reported sizes/connectedness around connect() and guard-rails for
// inexistent parts and interfaces.
static void test_connect_inputs_and_status() {
	G g;
	build_three_parts(g); // ids 0,1,2

	auto dg_conn = [&](PartId a, PartId b) {
		const auto *a_dg = g.parts().find_key<DgVertexId>(a);
		const auto *b_dg = g.parts().find_key<DgVertexId>(b);
		assert(a_dg && b_dg);
		return g.dynamic_graph().connected(a_dg->value(), b_dg->value());
	};

	// Baseline status
	assert(g.parts().size() == 3);
	assert(g.connection_segments().size() == 0);
	assert(g.connection_bundles().size() == 0);
	assert(!dg_conn(0, 1));

	ConnectionSegment cs{}; // default offset(0,0), yaw=0

	// Inexistent part id on stud side
	assert_connect_error(g.connect(IR(9999, 10), IR(1, 21), cs),
	                     ConnectError::NoSuchEndpoint);
	// Inexistent part id on hole side
	assert_connect_error(g.connect(IR(0, 10), IR(9999, 21), cs),
	                     ConnectError::NoSuchEndpoint);
	// Existing parts but non-existent interface ids
	assert_connect_error(g.connect(IR(0, 999), IR(1, 21), cs),
	                     ConnectError::NoSuchEndpoint);
	assert_connect_error(g.connect(IR(0, 10), IR(1, 999), cs),
	                     ConnectError::NoSuchEndpoint);

	// Status unchanged
	assert(g.connection_segments().size() == 0);
	assert(g.connection_bundles().size() == 0);
	assert(!dg_conn(0, 1));

	// Valid connection updates stores; dynamic_graph should reflect connectivity
	assert(g.connect(IR(0, 10), IR(1, 21), cs));
	assert(g.connection_segments().size() == 1);
	assert(g.connection_bundles().size() == 1);
	assert(dg_conn(0, 1));

	// Duplicate (existing) connection must fail
	assert_connect_error(g.connect(IR(0, 10), IR(1, 21), cs),
	                     ConnectError::AlreadyConnected);

	// Disconnect non-existent connections (by id and by ref)
	auto missing_id = g.disconnect(ConnSegId{999999});
	assert(!missing_id);
	assert(missing_id.error() == DisconnectError::NoSuchConnection);
	ConnSegRef nonref{IR(0, 12), IR(1, 23)}; // was never connected in this test
	auto missing_ref = g.disconnect(nonref);
	assert(!missing_ref);
	assert(missing_ref.error() == DisconnectError::NoSuchConnection);
}

static void test_zero_overlap_cannot_connect() {
	G g;
	build_three_parts(g); // 0,1,2

	ConnectionSegment cs{};
	cs.offset =
	    Eigen::Vector2i{0, 2}; // touches boundary only; zero overlap in y

	assert_connect_error(g.connect(IR(1, 11), IR(2, 31), cs),
	                     ConnectError::NoOverlap);
	assert(g.connection_segments().size() == 0);
	assert(g.connection_bundles().size() == 0);
}

// Multiple connections between the same two parts through different
// studs/holes: matching transforms could co-exist if the implementation
// maintains a consistent relative pose; mismatched must be rejected.
static void test_multi_connections_match_and_mismatch() {
	G g;
	// Parts 0 and 1 with two studs/holes each (from build_three_parts)
	build_three_parts(g);

	ConnectionSegment cs0{};         // offset (0,0)
	ConnectionSegment cs_mismatch{}; // offset (1,0) to alter transform
	cs_mismatch.offset = Eigen::Vector2i{1, 0};

	// First connect succeeds and establishes the bundle transform A->B
	assert(g.connect(IR(0, 10), IR(1, 21), cs0));
	// Duplicate identical connection should fail
	assert_connect_error(g.connect(IR(0, 10), IR(1, 21), cs0),
	                     ConnectError::AlreadyConnected);
	assert(g.connection_segments().size() == 1);
	assert(g.connection_bundles().size() == 1);
	// DG shows connectivity
	auto dg_conn = [&](PartId a, PartId b) {
		const auto *a_dg = g.parts().find_key<DgVertexId>(a);
		const auto *b_dg = g.parts().find_key<DgVertexId>(b);
		assert(a_dg && b_dg);
		return g.dynamic_graph().connected(a_dg->value(), b_dg->value());
	};
	(void)dg_conn(0, 1);

	// Mismatched transform on a different s/h pair for the same endpoint must be rejected
	assert_connect_error(g.connect(IR(0, 12), IR(1, 23), cs_mismatch),
	                     ConnectError::InconsistentTransform);

	// Disconnect the existing segment; now bundle removed and DG edge cleared
	ConnSegRef csref1{IR(0, 10), IR(1, 21)};
	assert(g.disconnect(csref1));
	assert(g.connection_segments().size() == 0);
	assert(g.connection_bundles().size() == 0);
	assert(!dg_conn(0, 1));
}

static void test_remove_part_nonexistent_and_existent() {
	G g;
	build_three_parts(g);

	// Remove non-existent part -> false; stores unchanged
	std::size_t parts_before = g.parts().size();
	assert(!g.remove_part(PartId{9999}));
	assert(g.parts().size() == parts_before);

	// Connect then remove an existent part and verify cleanup
	ConnectionSegment cs{};
	assert(g.connect(IR(0, 10), IR(1, 21), cs));
	assert(g.connection_segments().size() == 1);
	assert(g.connection_bundles().size() == 1);
	assert(g.remove_part(PartId{0}));
	assert(g.parts().size() == parts_before - 1);
	assert(g.connection_segments().size() == 0);
	assert(g.connection_bundles().size() == 0);
}

// Connect A-B and B-C, then delete B; verify dynamic_graph connectivity
// between A and C after deletion is false.
static void test_chain_connect_then_remove_middle_vertex() {
	G g;
	build_three_parts(g); // 0:A, 1:B, 2:C

	auto dg_conn = [&](PartId a, PartId b) {
		const auto *a_dg = g.parts().find_key<DgVertexId>(a);
		const auto *b_dg = g.parts().find_key<DgVertexId>(b);
		assert(a_dg && b_dg);
		return g.dynamic_graph().connected(a_dg->value(), b_dg->value());
	};

	ConnectionSegment cs{};                      // identity transform
	assert(g.connect(IR(0, 10), IR(1, 21), cs)); // A->B
	assert(g.connect(IR(1, 11), IR(2, 31), cs)); // B->C

	// Now A and C must be connected in DG through B
	assert(dg_conn(0, 2));

	// Remove middle vertex (B)
	assert(g.remove_part(PartId{1}));

	// A and C must not be connected afterwards in DG
	assert(!dg_conn(0, 2));
}

// A–B, B–C, then A–C: consistent vs inconsistent transforms
static void test_triangle_consistency_inconsistent() {
	G g;
	build_three_parts(g);    // 0:A with studs 10,12 and holes 20,22; 1:B; 2:C
	ConnectionSegment cs0{}; // identity transform
	ConnectionSegment cs_bad{}; // mismatch
	cs_bad.offset = Eigen::Vector2i{1, 0};

	auto dg_conn = [&](PartId a, PartId b) {
		const auto *a_dg = g.parts().find_key<DgVertexId>(a);
		const auto *b_dg = g.parts().find_key<DgVertexId>(b);
		assert(a_dg && b_dg);
		return g.dynamic_graph().connected(a_dg->value(), b_dg->value());
	};

	// A–B and B–C establish a DG path A↔C
	assert(g.connect(IR(0, 10), IR(1, 21), cs0));
	assert(g.connect(IR(1, 11), IR(2, 31), cs0));
	assert(dg_conn(0, 2));

	// A–C consistent with path (identity) should succeed
	assert(g.connect(IR(0, 12), IR(2, 31), cs0));
	assert(g.connection_bundles().size() >= 3); // A-B, B-C, A-C

	// A second A–C segment with a different interface pair but mismatched
	// induced transform should be rejected against the existing A–C bundle/path.
	assert_connect_error(g.connect(IR(0, 10), IR(2, 31), cs_bad),
	                     ConnectError::InconsistentTransform);

	// Cleanup: disconnect A–C and verify DG A–C remains via A–B–C
	ConnSegRef ac_ref{IR(0, 12), IR(2, 31)};
	assert(g.disconnect(ac_ref));
	assert(dg_conn(0, 2));
}

static void test_remove_part_variants() {
	G g;
	build_three_parts(g); // parts 0,1,2

	// remove_part: missing key → false
	assert(!g.remove_part(PartId{999}));

	// Connect 0 -> 1 then remove 0; ensures all adjacency and bundles cleaned
	ConnectionSegment cs0; // identity transform
	[[maybe_unused]] auto ok = g.connect(IR(0, 10), IR(1, 21), cs0);
	assert(ok);
	assert(g.connection_segments().size() == 1);
	assert(g.connection_bundles().size() == 1);

	// Remove an isolated part first (pid 2) — touches empty loops
	assert(g.remove_part(PartId{2}));
	assert(g.parts().size() == 2);

	// Now remove pid 0 which has one outgoing and a neighbor
	assert(g.remove_part(PartId{0}));
	assert(g.parts().size() == 1);
	assert(g.connection_segments().size() == 0);
	assert(g.connection_bundles().size() == 0);

	// Remaining part (pid 1) must have empty adjacency sets
	using PW = SimplePartWrapper<CustomPart>;
	const PW *p1 = g.parts().find_value<PW>(PartId{1});
	assert(p1);
	assert(p1->incomings().size() == 0);
	assert(p1->outgoings().size() == 0);
	assert(p1->neighbor_parts().size() == 0);

	// Rebuild on a fresh instance and connect again; now remove the HOLE side (pid 1)
	G g2;
	build_three_parts(g2);
	ok = g2.connect(IR(0, 10), IR(1, 21), cs0);
	assert(ok);
	assert(g2.remove_part(PartId{1}));
	// After removing the hole side, the stud side's outgoings cleaned
	using PW2 = SimplePartWrapper<CustomPart>;
	const PW2 *p0 = g2.parts().find_value<PW2>(PartId{0});
	assert(p0);
	assert(p0->outgoings().size() == 0);
}

} // namespace

int main() {
	test_find_interface_spec_and_lookup_visit();
	test_part_bfs_invalid_and_isolated();
	test_part_bfs_matches_lookup_topology_transform();
	test_component_view_accepts_and_returns_part_keys();
	test_topology_adaptor_generators_survive_temporaries();
	test_topology_selection_generators_survive_temporaries();
	test_topology_selection_entries();
	test_multi_component_selection();
	test_topology_view_connection_edit_capabilities();
	test_part_provision_release_contract();
	test_prepare_connect_errors_and_abandonment();
	test_prepared_connection_accessors_and_lifetime();
	test_prepared_connection_detects_stale_graph();
	test_prepared_connection_key_collision_retry();
	test_connect_matches_explicit_prepare_commit();
	test_components_empty_and_singletons();
	test_components_with_connections();
	test_components_after_removals();
	test_connect_branches_and_bundle();
	test_connect_inputs_and_status();
	test_zero_overlap_cannot_connect();
	test_multi_connections_match_and_mismatch();
	test_remove_part_nonexistent_and_existent();
	test_remove_part_variants();
	test_chain_connect_then_remove_middle_vertex();
	test_triangle_consistency_inconsistent();
	return 0;
}
