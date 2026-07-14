export module bricksim.io.topology;

import std;
import bricksim.core.parts;
import bricksim.core.brick_part;
import bricksim.core.units;
import bricksim.core.topology;
import bricksim.core.connections;
import bricksim.core.connection_edit_capabilities;
import bricksim.core.env_capabilities;
import bricksim.core.pose_capabilities;
import bricksim.core.topology_graph;
import bricksim.core.topology_capabilities;
import bricksim.usd.usd_graph;
import bricksim.utils.type_list;
import bricksim.utils.conversions;
import bricksim.utils.transforms;
import bricksim.utils.c4_rotation;
import bricksim.utils.logging;
import bricksim.utils.memory;
import bricksim.vendor;

namespace bricksim {

export template <class T>
concept PartSerializer = requires {
	typename T::PartType;
	requires PartLike<typename T::PartType>;
	{ T::TypeString } -> std::convertible_to<std::string_view>;
} && requires(T t, const typename T::PartType &part) {
	{ t.to_json(part) } -> std::same_as<nlohmann::ordered_json>;
} && requires(T t, const nlohmann::ordered_json &j) {
	{ t.from_json(j) } -> std::same_as<typename T::PartType>;
};

export struct BrickSerializer {
	using PartType = BrickPart;
	static constexpr std::string_view TypeString = "brick";

	// Example JSON:
	// {
	//   "L": 2,
	//   "W": 4,
	//   "H": 3,
	//   "color": [255, 0, 0]
	// }

	nlohmann::ordered_json to_json(const BrickPart &part) const {
		return {
		    {"L", part.L()},
		    {"W", part.W()},
		    {"H", part.H()},
		    {"color", part.color()},
		};
	}

	BrickPart from_json(const nlohmann::ordered_json &j) const {
		BrickUnit L{};
		BrickUnit W{};
		PlateUnit H{};
		BrickColor color{};

		j.at("L").get_to(L);
		j.at("W").get_to(W);
		j.at("H").get_to(H);
		j.at("color").get_to(color);

		return BrickPart(L, W, H, color);
	}
};

static_assert(PartSerializer<BrickSerializer>);

static constexpr auto SchemaString = "bricksim/lego_topology@2";

export struct JsonPart {
	std::int64_t id;
	std::string type;
	nlohmann::ordered_json payload;
};

export void to_json(nlohmann::ordered_json &j, const JsonPart &part) {
	j = nlohmann::ordered_json{
	    {"id", part.id},
	    {"type", part.type},
	    {"payload", part.payload},
	};
}

export void from_json(const nlohmann::ordered_json &j, JsonPart &part) {
	j.at("id").get_to(part.id);
	j.at("type").get_to(part.type);
	j.at("payload").get_to(part.payload);
}

export struct JsonConnection {
	std::int64_t id;
	std::int64_t stud_id;
	std::int64_t stud_iface;
	std::int64_t hole_id;
	std::int64_t hole_iface;
	std::array<std::int64_t, 2> offset;
	std::int64_t yaw;
};

export void to_json(nlohmann::ordered_json &j, const JsonConnection &conn) {
	j = nlohmann::ordered_json{
	    {"id", conn.id},
	    {"stud_id", conn.stud_id},
	    {"stud_iface", conn.stud_iface},
	    {"hole_id", conn.hole_id},
	    {"hole_iface", conn.hole_iface},
	    {"offset", conn.offset},
	    {"yaw", conn.yaw},
	};
}

export void from_json(const nlohmann::ordered_json &j, JsonConnection &conn) {
	j.at("id").get_to(conn.id);
	j.at("stud_id").get_to(conn.stud_id);
	j.at("stud_iface").get_to(conn.stud_iface);
	j.at("hole_id").get_to(conn.hole_id);
	j.at("hole_iface").get_to(conn.hole_iface);
	j.at("offset").get_to(conn.offset);
	j.at("yaw").get_to(conn.yaw);
}

export struct JsonPoseHint {
	std::int64_t part;
	std::array<double, 3> pos;
	std::array<double, 4> rot; // wxyz
};

export void to_json(nlohmann::ordered_json &j, const JsonPoseHint &hint) {
	j = nlohmann::ordered_json{
	    {"part", hint.part},
	    {"pos", hint.pos},
	    {"rot", hint.rot},
	};
}

export void from_json(const nlohmann::ordered_json &j, JsonPoseHint &hint) {
	j.at("part").get_to(hint.part);
	j.at("pos").get_to(hint.pos);
	j.at("rot").get_to(hint.rot);
}

export struct JsonTopology {
	std::vector<JsonPart> parts;
	std::vector<JsonConnection> connections;
	std::vector<JsonPoseHint> pose_hints;
};

export void to_json(nlohmann::ordered_json &j, const JsonTopology &topology) {
	j = nlohmann::ordered_json{
	    {"schema", SchemaString},
	    {"parts", topology.parts},
	    {"connections", topology.connections},
	    {"pose_hints", topology.pose_hints},
	};
}

export void from_json(const nlohmann::ordered_json &j, JsonTopology &topology) {
	if (!j.contains("schema")) {
		throw std::runtime_error(
		    "JsonTopology: missing required field 'schema'");
	}
	auto schema = j.at("schema").get<std::string>();
	if (schema != SchemaString) {
		throw std::runtime_error(
		    std::format("JsonTopology: unsupported schema '{}' (expected '{}')",
		                schema, SchemaString));
	}

	if (j.contains("parts")) {
		j.at("parts").get_to(topology.parts);
	}
	if (j.contains("connections")) {
		j.at("connections").get_to(topology.connections);
	}
	if (j.contains("pose_hints")) {
		j.at("pose_hints").get_to(topology.pose_hints);
	}
}

template <class T> using GetPartType = T::PartType;

export struct ImportedMapping {
	std::unordered_map<std::int64_t, PartId> parts;
	std::unordered_map<std::int64_t, ConnSegId> conns;
};

export template <PartSerializer... Serializers> class TopologySerializer {
  public:
	using SerializerList = type_list<Serializers...>;
	using PartTypeList = SerializerList::template map<GetPartType>;
	static_assert(
	    PartTypeList::unique,
	    "TopologySerializer: all Serializers must have unique PartType");
	template <PartLike P>
	    requires PartTypeList::template
	contains<P> using SerializerFor =
	    SerializerList::template at<PartTypeList::template index_of<P>>;

	// For LegoGraph
	template <class Graph>

	JsonTopology export_graph(const Graph &g, auto &&part_filter,
	                          auto &&conn_filter) const
	    requires(
	        PartTypeList::template is_superset_of<
	            typename Graph::PartTypeList> &&
	        std::same_as<std::invoke_result_t<decltype(part_filter), PartId>,
	                     bool> &&
	        std::same_as<std::invoke_result_t<decltype(conn_filter), ConnSegId>,
	                     bool>)
	{
		JsonTopology result;

		// Serialize parts
		g.parts().for_each([&](auto &&keys, auto &&pw) {
			PartId pid =
			    std::get<Graph::PartKeys::template index_of<PartId>>(keys);
			if (!part_filter(pid)) {
				return;
			}
			using PW = std::remove_cvref_t<decltype(pw)>;
			using P = typename PW::wrapped_type;
			using PS = SerializerFor<P>;
			const P &part = pw.wrapped();
			result.parts.push_back({
			    .id = static_cast<std::int64_t>(pid),
			    .type = std::string{PS::TypeString},
			    .payload = PS{}.to_json(part),
			});
		});

		// Serialize connections
		for (const auto &entry : g.connection_segments().view()) {
			ConnSegId csid = entry.template key<ConnSegId>();
			if (!conn_filter(csid)) {
				continue;
			}
			const ConnSegRef &cs_ref = entry.template key<ConnSegRef>();
			const auto &[stud_ref, hole_ref] = cs_ref;
			const auto &[stud_pid, stud_ifid] = stud_ref;
			const auto &[hole_pid, hole_ifid] = hole_ref;
			const ConnectionSegment &cs = entry.value().wrapped();
			result.connections.push_back({
			    .id = static_cast<std::int64_t>(csid),
			    .stud_id = static_cast<std::int64_t>(stud_pid),
			    .stud_iface = static_cast<std::int64_t>(stud_ifid),
			    .hole_id = static_cast<std::int64_t>(hole_pid),
			    .hole_iface = static_cast<std::int64_t>(hole_ifid),
			    .offset = as_array<std::int64_t, 2>(cs.offset),
			    .yaw = static_cast<std::int64_t>(cs.yaw),
			});
		}

		return result;
	}

	// For LegoGraph
	template <class Graph>
	JsonTopology export_graph(const Graph &g) const
	    requires(
	        PartTypeList::template is_superset_of<typename Graph::PartTypeList>)
	{
		return export_graph(
		    g, [&](PartId) { return true; }, [&](ConnSegId) { return true; });
	}

	// For UsdGraph
	template <class Graph>
	    requires(PartTypeList::template is_superset_of<
	             typename Graph::TopologyGraph::PartTypeList>)
	JsonTopology export_usd_graph(const Graph &g,
	                              EnvId env_id = RootEnvId) const {
		TopologyView view{g};
		JsonTopology result = export_graph(
		    g.topology(),
		    [&](PartId pid) { return view.part_env_id(pid) == env_id; },
		    [&](ConnSegId csid) { return view.conn_env_id(csid) == env_id; });

		auto topology_view = TopologyView{g.topology()};
		for (auto cc : topology_view.components()) {
			PartId pid = cc.root();
			if (view.part_env_id(pid) != env_id) {
				continue;
			}
			Transformd pose = view.template part_pose<Frame::EnvLocal>(pid);
			const auto &[q, t] = pose;
			result.pose_hints.push_back(JsonPoseHint{
			    .part = static_cast<std::int64_t>(pid),
			    .pos = as_array<double, 3>(t),
			    .rot = as_array<double>(q),
			});
		}
		return result;
	}

	template <class Graph>
	ImportedMapping import_graph(const JsonTopology &topology, Graph &g) const
	    requires(Graph::PartExtraKeys::size == 0 &&
	             Graph::ConnSegExtraKeys::size == 0)
	{
		ImportedMapping imported;
		// 1) Import parts
		for (const JsonPart &jp : topology.parts) {
			bool matched =
			    visit_by_type_string(jp.type, [&](auto &&serializer) {
				    using PS = std::remove_cvref_t<decltype(serializer)>;
				    using P = PS::PartType;
				    P part = serializer.from_json(jp.payload);
				    auto added = g.template add_part<P>(std::move(part));
				    if (!added) {
					    log_warn("TopologySerializer: failed to import part id "
					             "{} of type {}",
					             jp.id, jp.type);
					    return;
				    }
				    imported.parts.emplace(jp.id, *added);
			    });
			if (!matched) {
				log_warn(
				    "TopologySerializer: unknown part type string {} for part "
				    "id {}",
				    jp.type, jp.id);
			}
		}

		// 2) Import connections
		for (const JsonConnection &jc : topology.connections) {
			auto it_stud = imported.parts.find(jc.stud_id);
			auto it_hole = imported.parts.find(jc.hole_id);
			if (it_stud == imported.parts.end() ||
			    it_hole == imported.parts.end()) {
				// One of the endpoints failed to import; skip
				continue;
			}
			PartId stud_pid = it_stud->second;
			PartId hole_pid = it_hole->second;

			InterfaceRef stud_if{stud_pid,
			                     static_cast<InterfaceId>(jc.stud_iface)};
			InterfaceRef hole_if{hole_pid,
			                     static_cast<InterfaceId>(jc.hole_iface)};
			ConnectionSegment conn_seg{
			    .offset = as<Eigen::Vector2i>(jc.offset),
			    .yaw = to_c4(static_cast<int>(jc.yaw)),
			};
			auto connected = g.connect(stud_if, hole_if, std::move(conn_seg));
			if (!connected) {
				log_warn("TopologySerializer: failed to import connection "
				         "between {}:{} and {}:{}",
				         jc.stud_id, jc.stud_iface, jc.hole_id, jc.hole_iface);
				continue;
			}
			imported.conns.emplace(jc.id, *connected);
		}

		return imported;
	}

	template <class UsdGraph>
	ImportedMapping
	import_usd_graph(const JsonTopology &topology, UsdGraph &g,
	                 EnvId env_id = RootEnvId,
	                 const Transformd &T_env_ref = SE3d{}.identity()) const {
		ImportedMapping imported;
		TopologyView view{g};
		{
			pxr::SdfChangeBlock _usd_changes;
			// 1) Import parts
			for (const JsonPart &jp : topology.parts) {
				bool matched =
				    visit_by_type_string(jp.type, [&](auto &&serializer) {
					    using PS = std::remove_cvref_t<decltype(serializer)>;
					    using P = PS::PartType;
					    P part = serializer.from_json(jp.payload);
					    auto added =
					        g.template add_part<P>(env_id, std::move(part));
					    if (!added) {
						    log_warn(
						        "TopologySerializer: failed to import part id "
						        "{} of type {}",
						        jp.id, jp.type);
						    return;
					    }
					    imported.parts.emplace(jp.id, *added);
				    });
				if (!matched) {
					log_warn("TopologySerializer: unknown part type string {} "
					         "for part "
					         "id {}",
					         jp.type, jp.id);
				}
			}

			// 2) Import connections
			for (const JsonConnection &jc : topology.connections) {
				auto it_stud = imported.parts.find(jc.stud_id);
				auto it_hole = imported.parts.find(jc.hole_id);
				if (it_stud == imported.parts.end() ||
				    it_hole == imported.parts.end()) {
					// One of the endpoints failed to import; skip
					continue;
				}
				PartId stud_pid = it_stud->second;
				PartId hole_pid = it_hole->second;

				InterfaceRef stud_if{stud_pid,
				                     static_cast<InterfaceId>(jc.stud_iface)};
				InterfaceRef hole_if{hole_pid,
				                     static_cast<InterfaceId>(jc.hole_iface)};
				ConnectionSegment conn_seg{
				    .offset = as<Eigen::Vector2i>(jc.offset),
				    .yaw = to_c4(static_cast<int>(jc.yaw)),
				};
				auto connected = view.connect(
				    stud_if, hole_if, std::move(conn_seg), AlignPolicy::None);
				if (!connected) {
					log_warn("TopologySerializer: failed to import connection "
					         "between {}:{} and {}:{}",
					         jc.stud_id, jc.stud_iface, jc.hole_id,
					         jc.hole_iface);
					continue;
				}
				imported.conns.emplace(jc.id, *connected);
			}

			// 3) Apply pose hints while the same outer Sdf block is active.
			for (const JsonPoseHint &jph : topology.pose_hints) {
				auto it = imported.parts.find(jph.part);
				if (it == imported.parts.end()) {
					// part failed to import; skip
					continue;
				}
				PartId pid = it->second;
				Transformd T_ref_part{as<Eigen::Quaterniond>(jph.rot),
				                      as<Eigen::Vector3d>(jph.pos)};
				Transformd T_env_part = T_env_ref * T_ref_part;
				view.template set_component_pose<Frame::EnvLocal>(pid,
				                                                  T_env_part);
			}
		}
		return imported;
	}

  private:
	template <typename Fn>
	static constexpr bool
	visit_by_type_string(const std::string_view type_string, Fn &&fn)
	    requires(std::invocable<Fn, Serializers> && ...)
	{
		return ([&]<PartSerializer S>(S &&serializer) {
			if (serializer.TypeString == type_string) {
				std::invoke(std::forward<Fn>(fn), std::forward<S>(serializer));
				return true;
			} else {
				return false;
			}
		}(Serializers{}) ||
		        ...);
	}
};

// Watch out: root_id is JSON part id, not PartId
// Return values are PartId, not JSON part id
export template <class Graph>
aligned_generator<std::pair<PartId, Transformd>> structure_transforms(
    const Graph &g, std::int64_t root_id,
    std::span<const JsonPoseHint> pose_hints,
    const std::unordered_map<std::int64_t, PartId> &pid_mapping) {
	auto it_root = pid_mapping.find(root_id);
	if (it_root == pid_mapping.end()) {
		co_return;
	}
	PartId root = it_root->second;
	auto topology_view = TopologyView{g};
	// 1. Visit the root CC, T_root_ref is not needed here
	std::unordered_set<PartId> visited;
	for (auto [u, T_root_u] :
	     topology_view.component_view(root).topology_transforms()) {
		visited.emplace(u);
		co_yield {u, T_root_u};
	}
	// 2. Find the 1st pose hint that connects to the root
	std::optional<Transformd> T_root_ref;
	for (const JsonPoseHint &jph : pose_hints) {
		auto it_u = pid_mapping.find(jph.part);
		if (it_u == pid_mapping.end()) {
			continue;
		}
		PartId u = it_u->second;
		if (auto T_root_u = topology_view.lookup_topology_transform(root, u)) {
			Transformd T_ref_u{as<Eigen::Quaterniond>(jph.rot),
			                   as<Eigen::Vector3d>(jph.pos)};
			T_root_ref = (*T_root_u) * inverse(T_ref_u);
			break;
		}
	}
	// If T_root_ref does not exist, we can determine the relative transforms of other CCs
	if (!T_root_ref) {
		co_return;
	}
	// 3. Visit other CCs
	for (const JsonPoseHint &jph : pose_hints) {
		auto it_u = pid_mapping.find(jph.part);
		if (it_u == pid_mapping.end()) {
			continue;
		}
		PartId u = it_u->second;
		if (visited.contains(u)) {
			// CC already visited, skip
			continue;
		}
		Transformd T_ref_u{as<Eigen::Quaterniond>(jph.rot),
		                   as<Eigen::Vector3d>(jph.pos)};
		Transformd T_root_u = *T_root_ref * T_ref_u;
		for (auto [v, T_u_v] :
		     topology_view.component_view(u).topology_transforms()) {
			visited.emplace(v);
			Transformd T_root_v = T_root_u * T_u_v;
			co_yield {v, T_root_v};
		}
	}
}

} // namespace bricksim
