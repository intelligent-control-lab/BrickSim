import std;
import bricksim.core.parts;
import bricksim.core.brick_part;
import bricksim.core.units;
import bricksim.core.topology_types;
import bricksim.core.topology_capabilities;
import bricksim.core.connection_edit_capabilities;
import bricksim.core.part_edit_capabilities;
import bricksim.core.connection_bundles;
import bricksim.core.connections;
import bricksim.core.env_capabilities;
import bricksim.physx.assembly;
import bricksim.physx.breakage;
import bricksim.physx.breakage_solver;
import bricksim.physx.shape_mapping;
import bricksim.physx.physics_graph_storage;
import bricksim.physx.physics_graph;
import bricksim.physx.scene_binding;
import bricksim.usd.author;
import bricksim.usd.allocator;
import bricksim.usd.parse;
import bricksim.usd.tokens;
import bricksim.omni.usd_physics_bridge;
import bricksim.utils.type_list;
import bricksim.utils.metric_system;
import bricksim.utils.conversions;
import bricksim.utils.transforms;
import bricksim.vendor;

#include <cassert>
#include <foundation/PxPhysicsVersion.h>

using namespace bricksim;

struct TestHooks {
	struct AssembledEvent {
		ConnSegId csid;
		ConnSegRef csref;
		ConnectionSegment conn_seg{};
	};

	std::vector<AssembledEvent> assembled_events;
	std::vector<ConnSegId> disassembled_events;

	void on_assembled(ConnSegId csid, const ConnSegRef &csref,
	                  const ConnectionSegment &conn_seg) {
		assembled_events.push_back(AssembledEvent{
		    .csid = csid,
		    .csref = csref,
		    .conn_seg = conn_seg,
		});
	}

	void on_disassembled(ConnSegId csid,
	                     [[maybe_unused]] const ConnSegRef &csref,
	                     [[maybe_unused]] const ConnectionSegment &conn_seg) {
		disassembled_events.push_back(csid);
	}
};

using TestGraph = PhysicsGraph<type_list<BrickPart>, TestHooks>;
using TopologyGraph = TestGraph::TopologyGraph;
using TestTopologyView = TopologyView<TestGraph>;
using TestConstTopologyView = TopologyView<const TestGraph>;
using TestBridge =
    UsdPhysicsBridge<type_list<BrickPart>, type_list<PrototypeBrickAuthor>,
                     type_list<BrickParser>>;

static_assert(TestGraph::HasOnAssembledHook);
static_assert(TestGraph::HasOnDisassembledHook);
static_assert(TopologyViewCapability<TestTopologyView>);
static_assert(!MutableTopologyViewCapability<TestTopologyView>);
static_assert(ConnectCapability<TestTopologyView>);
static_assert(DisconnectCapability<TestTopologyView>);
static_assert(ConnectCapability<const TestTopologyView>);
static_assert(DisconnectCapability<const TestTopologyView>);
static_assert(!ReleasePartCapability<TestTopologyView>);
static_assert(TopologyViewCapability<TestConstTopologyView>);
static_assert(!MutableTopologyViewCapability<TestConstTopologyView>);
static_assert(!ConnectCapability<TestConstTopologyView>);
static_assert(!DisconnectCapability<TestConstTopologyView>);
static_assert(!ReleasePartCapability<TestConstTopologyView>);

// Ensure PhysX actor key is integrated into the part key set
static_assert(
    TopologyGraph::PartKeys::template contains<physx::PxRigidDynamic *>);

namespace {

// Minimal PhysX world for exercising PhysicsGraph at runtime.
struct PhysxEnv {
	physx::PxDefaultAllocator allocator{};
	physx::PxDefaultErrorCallback error_callback{};
	physx::PxFoundation *foundation{nullptr};
	physx::PxPhysics *physics{nullptr};
	physx::PxDefaultCpuDispatcher *dispatcher{nullptr};
	physx::PxScene *scene{nullptr};
	physx::PxMaterial *material{nullptr};

	PhysxEnv() {
		foundation = physx::PxCreateFoundation(PX_PHYSICS_VERSION, allocator,
		                                       error_callback);
		assert(foundation);

		physx::PxTolerancesScale scale;
		physics = physx::PxCreatePhysics(PX_PHYSICS_VERSION, *foundation, scale,
		                                 true, nullptr);
		assert(physics);

		physx::PxSceneDesc desc(physics->getTolerancesScale());
		desc.gravity = physx::PxVec3(0.0f, -9.81f, 0.0f);
		dispatcher = physx::PxDefaultCpuDispatcherCreate(1);
		assert(dispatcher);
		desc.cpuDispatcher = dispatcher;
		desc.filterShader = physx::PxDefaultSimulationFilterShader;
		scene = physics->createScene(desc);
		assert(scene);

		material = physics->createMaterial(0.5f, 0.5f, 0.6f);
		assert(material);
	}

	~PhysxEnv() {
		if (scene) {
			scene->release();
			scene = nullptr;
		}
		if (dispatcher) {
			dispatcher->release();
			dispatcher = nullptr;
		}
		if (physics) {
			physics->release();
			physics = nullptr;
		}
		if (foundation) {
			foundation->release();
			foundation = nullptr;
		}
	}
};

// Supplies only the IPhysx entries used by bridge construction and teardown.
struct TestOmniPhysx {
	inline static TestOmniPhysx *active = nullptr;

	omni::physx::IPhysx api{};
	std::map<pxr::SdfPath, physx::PxRigidDynamic *> actors;
	std::map<pxr::SdfPath, physx::PxShape *> shapes;

	TestOmniPhysx() {
		assert(active == nullptr);
		active = this;
		api.getPhysXPtr = [](const pxr::SdfPath &path,
		                     omni::physx::PhysXType type) -> void * {
			assert(active != nullptr);
			if (type == omni::physx::ePTActor) {
				auto it = active->actors.find(path);
				return it == active->actors.end() ? nullptr : it->second;
			}
			if (type == omni::physx::ePTShape) {
				auto it = active->shapes.find(path);
				return it == active->shapes.end() ? nullptr : it->second;
			}
			return nullptr;
		};
		api.subscribeObjectChangeNotifications =
		    [](const omni::physx::IPhysicsObjectChangeCallback &) {
			    return omni::physx::SubscriptionId{1};
		    };
		api.unsubscribeObjectChangeNotifications =
		    [](omni::physx::SubscriptionId) {};
	}

	~TestOmniPhysx() {
		active = nullptr;
	}

	TestOmniPhysx(const TestOmniPhysx &) = delete;
	TestOmniPhysx &operator=(const TestOmniPhysx &) = delete;
	TestOmniPhysx(TestOmniPhysx &&) = delete;
	TestOmniPhysx &operator=(TestOmniPhysx &&) = delete;
};

// Helper to build a tiny brick-like rigid actor with two shapes:
// one associated with the hole interface, one with the stud interface.
static physx::PxRigidDynamic *create_brick_actor(PhysxEnv &env,
                                                 const BrickPart &part,
                                                 const physx::PxTransform &pose,
                                                 physx::PxShape *&hole_shape,
                                                 physx::PxShape *&stud_shape) {
	physx::PxBoxGeometry geom(0.02f, 0.02f, 0.02f); // arbitrary small box

	auto *actor = env.physics->createRigidDynamic(pose);
	assert(actor);

	hole_shape = env.physics->createShape(geom, *env.material);
	assert(hole_shape);
	stud_shape = env.physics->createShape(geom, *env.material);
	assert(stud_shape);

	actor->attachShape(*hole_shape);
	actor->attachShape(*stud_shape);

	actor->setMass(static_cast<physx::PxReal>(part.mass()));
	actor->setCMassLocalPose(physx::PxTransform(as<physx::PxVec3>(part.com())));
	Eigen::Vector3d inertia_diag = part.inertia_tensor().diagonal();
	actor->setMassSpaceInertiaTensor(as<physx::PxVec3>(inertia_diag));
	env.scene->addActor(*actor);

	return actor;
}

// Fixture that wires up a PhysicsGraph with two BrickPart nodes
// backed by PhysX actors and shapes, and a single connection segment.
struct PhysicsGraphFixture {
	PhysxEnv env;
	MetricSystem metrics{1.0, 1.0, 1.0};
	TestHooks hooks{};
	TestGraph graph;

	physx::PxRigidDynamic *actorA{nullptr};
	physx::PxRigidDynamic *actorB{nullptr};
	physx::PxShape *holeShapeA{nullptr};
	physx::PxShape *studShapeA{nullptr};
	physx::PxShape *holeShapeB{nullptr};
	physx::PxShape *studShapeB{nullptr};

	PartId pidA{};
	PartId pidB{};
	ConnSegId csid{};

	PhysicsGraphFixture(bool create_initial_connection = true)
	    : env{}, metrics{1.0, 1.0, 1.0}, hooks{},
	      graph(metrics, env.physics, &hooks, {}) {
		// Bind PhysX scene so callbacks are installed.
		assert(graph.bind_physx_scene(env.scene));

		// Two brick actors with per-interface shapes.
		BrickColor red{255, 0, 0};
		BrickColor green{0, 255, 0};
		BrickPart partA{BrickUnit{2}, BrickUnit{4},
		                PlateUnit{BrickHeightPerPlate}, red};
		BrickPart partB{BrickUnit{2}, BrickUnit{4},
		                PlateUnit{BrickHeightPerPlate}, green};
		actorA = create_brick_actor(
		    env, partA, physx::PxTransform(physx::PxVec3(0.0f, 0.0f, 0.0f)),
		    holeShapeA, studShapeA);
		actorB = create_brick_actor(
		    env, partB,
		    physx::PxTransform(physx::PxVec3(
		        0.0f, 0.0f,
		        static_cast<float>(BrickHeightPerPlate * PlateUnitHeight))),
		    holeShapeB, studShapeB);

		// Map interface ids to PhysX shapes for each part.
		std::vector<InterfaceShapePair> interfaceShapesA{
		    InterfaceShapePair{BrickPart::HoleId, holeShapeA},
		    InterfaceShapePair{BrickPart::StudId, studShapeA},
		};
		std::vector<InterfaceShapePair> interfaceShapesB{
		    InterfaceShapePair{BrickPart::HoleId, holeShapeB},
		    InterfaceShapePair{BrickPart::StudId, studShapeB},
		};

		pidA = graph.register_part(actorA, std::move(interfaceShapesA),
		                           std::move(partA));
		pidB = graph.register_part(actorB, std::move(interfaceShapesB),
		                           std::move(partB));

		if (create_initial_connection) {
			// Create one connection segment between stud(A) and hole(B).
			ConnectionSegment cs{};
			ConnSegRef csref{
			    {pidA, BrickPart::StudId},
			    {pidB, BrickPart::HoleId},
			};
			TopologyView topology_view{graph};
			auto csid_opt = topology_view.connect(csref.first, csref.second, cs,
			                                      AlignPolicy::None);
			assert(csid_opt.has_value());
			csid = *csid_opt;

			const auto &bundles = topology_view.connection_bundles();
			assert(bundles.size() == 1);
			ConnectionBundleKey key{pidA, pidB};
			auto it = bundles.find(key);
			assert(it != bundles.end());
		}
	}

	~PhysicsGraphFixture() {
		// Unbind scene (idempotent) before tearing down PhysX.
		(void)graph.unbind_physx_scene();

		if (actorA) {
			actorA->release();
			actorA = nullptr;
		}
		if (actorB) {
			actorB->release();
			actorB = nullptr;
		}
	}
};

// Ensure basic bind/unbind semantics for the PhysX scene.
static void test_bind_unbind_scene() {
	PhysxEnv env;
	MetricSystem metrics{1.0, 1.0, 1.0};
	TestGraph g(metrics, env.physics, nullptr, {});

	assert(g.bind_physx_scene(env.scene));
	// Second bind must fail (already bound).
	assert(!g.bind_physx_scene(env.scene));

	assert(g.unbind_physx_scene());
	// Second unbind must fail (already unbound).
	assert(!g.unbind_physx_scene());
}

// Profiling is published only after a complete pre/simulate/post lifecycle.
static void test_step_profiling() {
	PhysicsGraphFixture fx;
	fx.graph.breakage_checker().parameters.Enabled = false;

	assert(!fx.graph.last_step_profiling().has_value());

	fx.graph.do_pre_step();
	fx.env.scene->simulate(1.0f / 60.0f);
	fx.env.scene->fetchResults(true);
	fx.graph.do_post_step();

	std::optional<PhysicsStepProfiling> profiling =
	    fx.graph.last_step_profiling();
	assert(profiling.has_value());
	assert(profiling->step == 0);
	assert(profiling->elapsed >= std::chrono::steady_clock::duration::zero());
	assert(profiling->breakage_solves.empty());
}

// Each component with breakage state records its solve in the step profile.
static void test_step_profiling_breakage_solves() {
	PhysicsGraphFixture fx;
	fx.graph.breakage_checker().parameters.Enabled = true;

	fx.graph.do_pre_step();
	fx.env.scene->simulate(1.0f / 60.0f);
	fx.env.scene->fetchResults(true);
	fx.graph.do_post_step();

	std::optional<PhysicsStepProfiling> profiling =
	    fx.graph.last_step_profiling();
	assert(profiling.has_value());
	assert(profiling->breakage_solves.size() == 1);
	const BreakageSolveRecord &record = profiling->breakage_solves.front();
	assert(record.num_parts == 2);
	assert(record.num_clutches == 1);
	assert(record.info.converged);
	assert(record.info.passes >= 1);
	assert(record.load_norm >= 0.0);
	// The component was built in this step, so it is still cooling down.
	assert(record.cooling_down);
	assert(record.num_breaks == 0);
	assert(record.max_utilization >= 0.0);
	assert(record.elapsed >= std::chrono::steady_clock::duration::zero());
}

// Runs one physics step of the fixture's scene through the graph.
static void simulate_step(PhysicsGraphFixture &fx) {
	fx.graph.do_pre_step();
	fx.env.scene->simulate(1.0f / 60.0f);
	fx.env.scene->fetchResults(true);
	fx.graph.do_post_step();
}

// Detaches the lower brick's placeholder boxes, which overlap the upper
// brick's, so that no contact pushes the welded bricks apart.
static void detach_lower_boxes(PhysicsGraphFixture &fx) {
	fx.actorA->detachShape(*fx.holeShapeA);
	fx.actorA->detachShape(*fx.studShapeA);
}

// The breakage solve of the fixture's one component in the last step.
static BreakageSolveRecord last_solve(const PhysicsGraphFixture &fx) {
	std::optional<PhysicsStepProfiling> profiling =
	    fx.graph.last_step_profiling();
	assert(profiling.has_value());
	assert(profiling->breakage_solves.size() == 1);
	return profiling->breakage_solves.front();
}

// Changing the friction coefficient while simulating reaches an assembly that
// already exists: its next solve uses the new contact model. The upper brick
// is pulled off the lower one with 2 N, which loads the clutch with 1 N; it
// holds at mu = 0.2 (utilization 0.06) and fails at mu = 1e-3.
static void test_contact_model_change_reaches_existing_assembly() {
	PhysicsGraphFixture fx;
	detach_lower_boxes(fx);
	BreakageParameters &parameters = fx.graph.breakage_checker().parameters;
	// Keeps the connection for the whole test
	parameters.BreakageCooldownTime = 1.0;
	for (int step = 0; step < 2; ++step) {
		fx.actorB->addForce(physx::PxVec3{0.0f, 0.0f, 2.0f});
		simulate_step(fx);
		BreakageSolveRecord record = last_solve(fx);
		assert(record.info.converged);
		assert(record.max_relaxation == 0.0);
	}
	parameters.FrictionCoefficient = 1e-3;
	fx.actorB->addForce(physx::PxVec3{0.0f, 0.0f, 2.0f});
	simulate_step(fx);
	BreakageSolveRecord record = last_solve(fx);
	assert(record.info.converged);
	assert(record.max_relaxation > OverloadTolerance);
}

// While breakage is disabled the previous-step state follows the parts, so
// after re-enabling the load comes from the last step alone. In free fall it
// is zero; a state from before the disabled steps would add the momentum
// gained meanwhile, five times the weight of each brick.
static void test_disabled_breakage_keeps_previous_state() {
	PhysicsGraphFixture fx;
	detach_lower_boxes(fx);
	BreakageParameters &parameters = fx.graph.breakage_checker().parameters;
	parameters.Enabled = false;
	for (int step = 0; step < 5; ++step) {
		simulate_step(fx);
	}
	parameters.Enabled = true;
	simulate_step(fx);
	double weight = (fx.actorA->getMass() + fx.actorB->getMass()) * 9.81;
	assert(last_solve(fx).load_norm < 1e-3 * weight);
}

// In free fall the load is rounding noise of up to 5e-9 N, at times entirely
// a net wrench. Relative to the component's weight (0.042 N) it stays far
// below the warning level; relative to the load itself it reached 1.
static void test_free_fall_unbalanced_fraction() {
	PhysicsGraphFixture fx;
	detach_lower_boxes(fx);
	for (int step = 0; step < 3; ++step) {
		simulate_step(fx);
		assert(last_solve(fx).unbalanced_fraction <
		       fx.graph.breakage_checker().parameters.UnbalancedFractionWarn);
	}
}

// Verify that topology hooks wire up constraints and adjacency correctly.
static void test_topology_and_constraints() {
	PhysicsGraphFixture fx;
	TopologyView topology_view{fx.graph};

	// Topology should see two parts and one connection.
	assert(topology_view.parts().size() == 2);
	assert(topology_view.connection_segments().size() == 1);
	assert(topology_view.connection_bundles().size() == 1);
	assert(fx.hooks.assembled_events.empty());
	assert(fx.hooks.disassembled_events.empty());

	// Adjacency in wrappers: stud has outgoing, hole has incoming, both are
	// neighbors of each other.
	using PW = PhysicsPartWrapper<BrickPart>;
	const PW *pA = topology_view.parts().find_value<PW>(fx.pidA);
	const PW *pB = topology_view.parts().find_value<PW>(fx.pidB);
	assert(pA && pB);
	assert(pA->outgoings().contains(fx.csid));
	assert(pB->incomings().contains(fx.csid));
	assert(pA->neighbor_parts().contains(fx.pidB));
	assert(pB->neighbor_parts().contains(fx.pidA));

	// Connection bundle stores the segment id
	ConnectionBundleKey key{fx.pidA, fx.pidB};
	const auto &bundles = topology_view.connection_bundles();
	auto it = bundles.find(key);
	assert(it != bundles.end());
	const auto &cbw = it->second;
	assert(cbw.wrapped().conn_seg_ids.contains(fx.csid));

	// An explicit runtime disconnection is not a physics-originated
	// disassembly.
	std::expected<void, DisconnectError> disconnect_result =
	    topology_view.disconnect(fx.csid);
	assert(disconnect_result.has_value());
	assert(topology_view.connection_segments().empty());
	assert(fx.hooks.disassembled_events.empty());

	// PhysicsGraph records runtime topology but does not author component
	// alignment, so the alignment policy is deliberately ignored.
	ConnSegRef csref{
	    {fx.pidA, BrickPart::StudId},
	    {fx.pidB, BrickPart::HoleId},
	};
	ConnectionSegment conn_seg;
	std::expected<ConnSegId, ConnectError> connect_result =
	    topology_view.connect(csref.first, csref.second, conn_seg,
	                          AlignPolicy::MoveHoleComponent);
	assert(connect_result.has_value());
	assert(topology_view.connection_segments().size() == 1);
}

// Owner-aware connection edits must be rejected before the embedded topology
// changes while a simulation step is active.
static void test_topology_modification_during_simulation_step() {
	PhysicsGraphFixture fx{/*create_initial_connection=*/false};
	TopologyView topology_view{fx.graph};
	assert(topology_view.connection_segments().empty());
	assert(topology_view.connection_bundles().empty());

	fx.graph.do_pre_step();
	bool modification_rejected = false;
	try {
		ConnSegRef csref{
		    {fx.pidA, BrickPart::StudId},
		    {fx.pidB, BrickPart::HoleId},
		};
		ConnectionSegment conn_seg;
		auto connect_result = topology_view.connect(
		    csref.first, csref.second, conn_seg, AlignPolicy::None);
		assert(connect_result.has_value());
	} catch (const std::logic_error &) {
		modification_rejected = true;
	}
	assert(modification_rejected);
	assert(topology_view.connection_segments().empty());
	assert(topology_view.connection_bundles().empty());

	fx.env.scene->simulate(1.0f / 60.0f);
	fx.env.scene->fetchResults(true);
	fx.graph.do_post_step();
}

// Exercise PhysxBinding::pairFound branches via the PxScene callback.
static void test_filter_callback_pairFound() {
	PhysicsGraphFixture fx{false};
	// Mirror the offsets used by bricksim.physx.patcher to locate
	// the internal Sc::Scene::mFilterCallback pointer.
	constexpr std::size_t offset_NpScene_mScene = 1440;
	constexpr std::size_t offset_NpScene_mScene_mFilterCallback =
	    offset_NpScene_mScene + 1016;
	auto locate_mFilterCallback = [](physx::PxScene *scene) {
		return reinterpret_cast<physx::PxSimulationFilterCallback **>(
		    reinterpret_cast<unsigned char *>(scene) +
		    offset_NpScene_mScene_mFilterCallback);
	};

	physx::PxSimulationFilterCallback **cb_ptr =
	    locate_mFilterCallback(fx.env.scene);
	assert(cb_ptr && *cb_ptr);

	auto *proxy = dynamic_cast<PxSimulationFilterPatch *>(*cb_ptr);
	assert(proxy != nullptr);

	physx::PxFilterData fd{};
	physx::PxPairFlags pairFlags{};

	// Case 1: two rigid actors that are non-connected parts do NOT have
	// contact exclusion => eCONTACT_EVENT_POSE must be enabled.
	fx.graph.do_pre_step();
	pairFlags = physx::PxPairFlags{};
	(void)proxy->pairFound(1, {}, fd, fx.actorA, fx.holeShapeA, {}, fd,
	                       fx.actorB, fx.holeShapeB, pairFlags);
	assert(pairFlags.isSet(physx::PxPairFlag::eCONTACT_EVENT_POSE));
	fx.env.scene->simulate(1.0f / 60.0f);
	fx.env.scene->fetchResults(true);
	fx.graph.do_post_step();

	{
		// Create one connection segment between stud(A) and hole(B).
		ConnectionSegment cs{};
		ConnSegRef csref{
		    {fx.pidA, BrickPart::StudId},
		    {fx.pidB, BrickPart::HoleId},
		};
		TopologyView topology_view{fx.graph};
		auto csid_opt = topology_view.connect(csref.first, csref.second, cs,
		                                      AlignPolicy::None);
		assert(csid_opt.has_value());

		const auto &bundles = topology_view.connection_bundles();
		assert(bundles.size() == 1);
		ConnectionBundleKey key{fx.pidA, fx.pidB};
		auto it = bundles.find(key);
		assert(it != bundles.end());
	}

	// Case 2: pairs in the same CC => filter result eKILL.
	fx.graph.do_pre_step();
	pairFlags = physx::PxPairFlags{};
	auto kill = proxy->pairFound(2, {}, fd, fx.actorA, fx.studShapeA, {}, fd,
	                             fx.actorB, fx.holeShapeB, pairFlags);
	assert(kill == physx::PxFilterFlag::eKILL);
	fx.env.scene->simulate(1.0f / 60.0f);
	fx.env.scene->fetchResults(true);
	fx.graph.do_post_step();

	// Case 3: one actor not tracked as a part => CONTACT_EVENT_POSE flag.
	physx::PxRigidDynamic *extraActor = fx.env.physics->createRigidDynamic(
	    physx::PxTransform(physx::PxVec3(1.0f, 0.0f, 0.0f)));
	assert(extraActor);
	physx::PxShape *extraShape = fx.env.physics->createShape(
	    physx::PxBoxGeometry(0.01f, 0.01f, 0.01f), *fx.env.material);
	assert(extraShape);
	extraActor->attachShape(*extraShape);

	fx.graph.do_pre_step();
	pairFlags = physx::PxPairFlags{};
	(void)proxy->pairFound(3, {}, fd, extraActor, extraShape, {}, fd, fx.actorB,
	                       fx.holeShapeB, pairFlags);
	assert(pairFlags.isSet(physx::PxPairFlag::eCONTACT_EVENT_POSE));
	fx.env.scene->simulate(1.0f / 60.0f);
	fx.env.scene->fetchResults(true);
	fx.graph.do_post_step();

	extraActor->release();
}

// Helper to build a simple PxContactPair and header for onContact tests.
struct ContactPayload {
	physx::PxContactPatch patch{};
	physx::PxReal impulses[1]{};
	physx::PxContactPair pair{};
	alignas(std::max({alignof(physx::PxContactPairIndex),
	                  alignof(physx::PxContactPairVelocity),
	                  alignof(physx::PxContactPairPose)}))
	    std::array<std::uint8_t,
	               sizeof(physx::PxContactPairIndex) +
	                   std::max(sizeof(physx::PxContactPairVelocity),
	                            sizeof(physx::PxContactPairPose))> extra{};
	physx::PxContactPairHeader header{};
};

static void make_contact_payload(ContactPayload &p, PhysicsGraphFixture &fx,
                                 physx::PxShape *shape0, physx::PxShape *shape1,
                                 const physx::PxTransform &pose0,
                                 const physx::PxTransform &pose1,
                                 bool set_impulse,
                                 const physx::PxVec3 &normal) {
	p = ContactPayload{};

	// Extra data: [Index(0), Pose]
	auto *idx = reinterpret_cast<physx::PxContactPairIndex *>(p.extra.data());
	idx->type = physx::PxContactPairExtraDataType::eCONTACT_PAIR_INDEX;
	idx->index = 0;

	auto *pose_item = reinterpret_cast<physx::PxContactPairPose *>(
	    p.extra.data() + sizeof(physx::PxContactPairIndex));
	pose_item->type = physx::PxContactPairExtraDataType::eCONTACT_EVENT_POSE;
	pose_item->globalPose[0] = pose0;
	pose_item->globalPose[1] = pose1;

	p.header.actors[0] = fx.actorA;
	p.header.actors[1] = fx.actorB;
	p.header.extraDataStream = p.extra.data();
	p.header.extraDataStreamSize = static_cast<physx::PxU16>(
	    sizeof(physx::PxContactPairIndex) + sizeof(physx::PxContactPairPose));
	p.header.flags = {};
	p.header.nbPairs = 1;
	p.header.pairs = &p.pair;

	// Single contact patch with optional impulse.
	p.patch.normal = normal;
	p.patch.startContactIndex = 0;
	p.patch.nbContacts = 1;

	p.impulses[0] = set_impulse ? physx::PxReal(10.0f) : physx::PxReal(0.0f);

	p.pair.shapes[0] = shape0;
	p.pair.shapes[1] = shape1;
	p.pair.contactPatches = reinterpret_cast<const physx::PxU8 *>(&p.patch);
	p.pair.contactImpulses = p.impulses;
	p.pair.patchCount = 1;
	p.pair.contactCount = 1;
	p.pair.contactStreamSize = 0;
	p.pair.requiredBufferSize = 0;
	p.pair.flags = {};
	if (set_impulse) {
		p.pair.flags |= physx::PxContactPairFlag::eINTERNAL_HAS_IMPULSES;
	}
}

// Exercise AssemblyContactCallbacks::onContact branches, including both the
// early-exit paths and the successful assembly detection path feeding the
// hooks + graph.
static void test_event_callback_onContact() {
	// Case 1: header flags mark removed actor => early return.
	{
		PhysicsGraphFixture fx(/*create_initial_connection=*/false);
		fx.graph.do_pre_step();

		// One simulation step to ensure getElapsedTime(scene) returns a non-zero dt.
		fx.env.scene->simulate(1.0f / 60.0f);
		fx.env.scene->fetchResults(true);

		physx::PxSimulationEventCallback *cb_base =
		    fx.env.scene->getSimulationEventCallback();
		assert(cb_base != nullptr);
		auto *proxy = dynamic_cast<PxSimulationEventPatch *>(cb_base);
		assert(proxy != nullptr);

		ContactPayload payload{};
		make_contact_payload(payload, fx, fx.studShapeA, fx.holeShapeB,
		                     physx::PxTransform(physx::PxVec3(0, 0, 0)),
		                     physx::PxTransform(physx::PxVec3(0, 0, 0)),
		                     /*set_impulse=*/true, physx::PxVec3(0, 0, -1));
		payload.header.flags = physx::PxContactPairHeaderFlag::eREMOVED_ACTOR_0;
		proxy->onContact(payload.header, &payload.pair, 1);

		fx.graph.do_post_step();
		assert(fx.hooks.assembled_events.empty());
		TopologyView topology_view{fx.graph};
		assert(topology_view.connection_segments().size() == 0);
	}

	// Case 2: shapes not mapped to any interface => ignored.
	{
		PhysicsGraphFixture fx(/*create_initial_connection=*/false);
		fx.graph.do_pre_step();

		fx.env.scene->simulate(1.0f / 60.0f);
		fx.env.scene->fetchResults(true);

		physx::PxSimulationEventCallback *cb_base =
		    fx.env.scene->getSimulationEventCallback();
		assert(cb_base != nullptr);
		auto *proxy = dynamic_cast<PxSimulationEventPatch *>(cb_base);
		assert(proxy != nullptr);

		physx::PxShape *unmappedA = nullptr;
		physx::PxShape *unmappedB = nullptr;
		// Create two extra shapes, but do not register them in interface_shapes
		// of the wrapper.
		physx::PxBoxGeometry geom(0.01f, 0.01f, 0.01f);
		unmappedA = fx.env.physics->createShape(geom, *fx.env.material);
		unmappedB = fx.env.physics->createShape(geom, *fx.env.material);
		assert(unmappedA && unmappedB);
		fx.actorA->attachShape(*unmappedA);
		fx.actorB->attachShape(*unmappedB);

		ContactPayload payload{};
		make_contact_payload(payload, fx, unmappedA, unmappedB,
		                     physx::PxTransform(physx::PxVec3(0, 0, 0)),
		                     physx::PxTransform(physx::PxVec3(0, 0, 0)),
		                     /*set_impulse=*/true, physx::PxVec3(0, 0, -1));
		proxy->onContact(payload.header, &payload.pair, 1);

		fx.graph.do_post_step();
		assert(fx.hooks.assembled_events.empty());
		TopologyView topology_view{fx.graph};
		assert(topology_view.connection_segments().size() == 0);

		// Clean up the extra shapes (actors hold references).
		unmappedA->release();
		unmappedB->release();
	}

	// Case 3: mapped interfaces but type combination is Hole/Hole =>
	// rejected before force threshold.
	{
		PhysicsGraphFixture fx(/*create_initial_connection=*/false);
		fx.graph.do_pre_step();

		fx.env.scene->simulate(1.0f / 60.0f);
		fx.env.scene->fetchResults(true);

		physx::PxSimulationEventCallback *cb_base =
		    fx.env.scene->getSimulationEventCallback();
		assert(cb_base != nullptr);
		auto *proxy = dynamic_cast<PxSimulationEventPatch *>(cb_base);
		assert(proxy != nullptr);

		ContactPayload payload{};
		make_contact_payload(payload, fx, fx.holeShapeA, fx.holeShapeB,
		                     physx::PxTransform(physx::PxVec3(0, 0, 0)),
		                     physx::PxTransform(physx::PxVec3(0, 0, 0)),
		                     /*set_impulse=*/true, physx::PxVec3(0, 0, -1));
		proxy->onContact(payload.header, &payload.pair, 1);

		fx.graph.do_post_step();
		assert(fx.hooks.assembled_events.empty());
		TopologyView topology_view{fx.graph};
		assert(topology_view.connection_segments().size() == 0);
	}

	// Case 4: full assembly detection path with stud(A) contacting hole(B)
	// and sufficient force to satisfy thresholds.
	{
		PhysicsGraphFixture fx(/*create_initial_connection=*/false);
		fx.graph.do_pre_step();

		fx.env.scene->simulate(1.0f / 60.0f);
		fx.env.scene->fetchResults(true);

		physx::PxSimulationEventCallback *cb_base =
		    fx.env.scene->getSimulationEventCallback();
		assert(cb_base != nullptr);
		auto *proxy = dynamic_cast<PxSimulationEventPatch *>(cb_base);
		assert(proxy != nullptr);

		physx::PxTransform poseStud(physx::PxVec3(0.0f, 0.0f, 0.0f));
		physx::PxTransform poseHole(physx::PxVec3(
		    0.0f, 0.0f,
		    static_cast<float>(BrickHeightPerPlate * PlateUnitHeight)));

		ContactPayload payload{};
		make_contact_payload(payload, fx, fx.studShapeA, fx.holeShapeB,
		                     poseStud, poseHole, /*set_impulse=*/true,
		                     // Force along -Z in stud frame.
		                     physx::PxVec3(0, 0, -1));
		proxy->onContact(payload.header, &payload.pair, 1);

		fx.graph.do_post_step();
		assert(fx.hooks.assembled_events.size() == 1);
		const auto &evt = fx.hooks.assembled_events[0];
		std::vector<AssemblyDetectionDebugInfo> debug_infos =
		    fx.graph.get_assembly_debug_infos();
		assert(debug_infos.size() == 1);
		assert(debug_infos[0].csref == evt.csref);

		// Exactly one connection segment should now exist in the topology.
		TopologyView topology_view{fx.graph};
		const auto &conn_segs = topology_view.connection_segments();
		assert(conn_segs.size() == 1);
		const ConnSegRef *stored_csref =
		    conn_segs.template find_key<ConnSegRef>(evt.csid);
		assert(stored_csref != nullptr);
		assert(*stored_csref == evt.csref);

		// Expect interfaces: stud on part A, hole on part B.
		assert((evt.csref.first == InterfaceRef{fx.pidA, BrickPart::StudId}));
		assert((evt.csref.second == InterfaceRef{fx.pidB, BrickPart::HoleId}));

		// ConnectionSegment should represent a perfect aligned stack:
		assert(evt.conn_seg.offset == Eigen::Vector2i(0, 0));

		// After processing once, subsequent processing should be idempotent.
		fx.graph.do_pre_step();
		fx.env.scene->simulate(1.0f / 60.0f);
		fx.env.scene->fetchResults(true);
		fx.graph.do_post_step();
		assert(fx.hooks.assembled_events.size() == 1);
		assert(topology_view.connection_segments().size() == 1);
	}

	// Case 5: changing the graph-owned debug setting after scene binding
	// disables diagnostics without disabling assembly. Changing it during a
	// simulation step is rejected so one frame cannot contain partial output.
	{
		PhysicsGraphFixture fx(/*create_initial_connection=*/false);
		assert(fx.graph.collect_assembly_debug_info());
		fx.graph.set_collect_assembly_debug_info(false);
		assert(!fx.graph.collect_assembly_debug_info());

		fx.graph.do_pre_step();
		bool mutation_rejected = false;
		try {
			fx.graph.set_collect_assembly_debug_info(true);
		} catch (const std::runtime_error &) {
			mutation_rejected = true;
		}
		assert(mutation_rejected);
		assert(!fx.graph.collect_assembly_debug_info());

		fx.env.scene->simulate(1.0f / 60.0f);
		fx.env.scene->fetchResults(true);

		physx::PxSimulationEventCallback *cb_base =
		    fx.env.scene->getSimulationEventCallback();
		assert(cb_base != nullptr);
		auto *proxy = dynamic_cast<PxSimulationEventPatch *>(cb_base);
		assert(proxy != nullptr);

		physx::PxTransform poseStud(physx::PxVec3(0.0f, 0.0f, 0.0f));
		physx::PxTransform poseHole(physx::PxVec3(
		    0.0f, 0.0f,
		    static_cast<float>(BrickHeightPerPlate * PlateUnitHeight)));

		ContactPayload payload{};
		make_contact_payload(payload, fx, fx.studShapeA, fx.holeShapeB,
		                     poseStud, poseHole, /*set_impulse=*/true,
		                     physx::PxVec3(0, 0, -1));
		proxy->onContact(payload.header, &payload.pair, 1);

		fx.graph.do_post_step();
		assert(fx.hooks.assembled_events.size() == 1);
		TopologyView topology_view{fx.graph};
		assert(topology_view.connection_segments().size() == 1);
		assert(fx.graph.get_assembly_debug_infos().empty());

		fx.graph.set_collect_assembly_debug_info(true);
		assert(fx.graph.collect_assembly_debug_info());
	}
}

// Assembly eligibility is callback policy: item sets without event poses and
// unusable contact pairs must not enter assembly detection or mutate the graph.
static void test_event_callback_filters_assembly_inputs() {
	PhysicsGraphFixture fx(/*create_initial_connection=*/false);
	fx.graph.do_pre_step();

	fx.env.scene->simulate(1.0f / 60.0f);
	fx.env.scene->fetchResults(true);

	physx::PxSimulationEventCallback *callback_base =
	    fx.env.scene->getSimulationEventCallback();
	assert(callback_base != nullptr);
	auto *callback = dynamic_cast<PxSimulationEventPatch *>(callback_base);
	assert(callback != nullptr);

	physx::PxTransform stud_pose_px(physx::PxVec3(0.0f, 0.0f, 0.0f));
	physx::PxTransform hole_pose_px(physx::PxVec3(
	    0.0f, 0.0f, static_cast<float>(BrickHeightPerPlate * PlateUnitHeight)));

	ContactPayload payload{};
	make_contact_payload(payload, fx, fx.studShapeA, fx.holeShapeB,
	                     stud_pose_px, hole_pose_px, /*set_impulse=*/true,
	                     physx::PxVec3(0, 0, -1));
	auto *velocity_item = reinterpret_cast<physx::PxContactPairVelocity *>(
	    payload.extra.data() + sizeof(physx::PxContactPairIndex));
	velocity_item->type =
	    physx::PxContactPairExtraDataType::ePRE_SOLVER_VELOCITY;
	payload.header.extraDataStreamSize =
	    static_cast<physx::PxU16>(sizeof(physx::PxContactPairIndex) +
	                              sizeof(physx::PxContactPairVelocity));
	callback->onContact(payload.header, &payload.pair, 1);

	make_contact_payload(payload, fx, fx.studShapeA, fx.holeShapeB,
	                     stud_pose_px, hole_pose_px, /*set_impulse=*/true,
	                     physx::PxVec3(0, 0, -1));
	payload.pair.flags |= physx::PxContactPairFlag::eREMOVED_SHAPE_0;
	callback->onContact(payload.header, &payload.pair, 1);

	make_contact_payload(payload, fx, fx.studShapeA, fx.holeShapeB,
	                     stud_pose_px, hole_pose_px, /*set_impulse=*/true,
	                     physx::PxVec3(0, 0, -1));
	payload.pair.flags |= physx::PxContactPairFlag::eREMOVED_SHAPE_1;
	callback->onContact(payload.header, &payload.pair, 1);

	make_contact_payload(payload, fx, fx.studShapeA, fx.holeShapeB,
	                     stud_pose_px, hole_pose_px, /*set_impulse=*/true,
	                     physx::PxVec3(0, 0, -1));
	payload.pair.flags.clear(physx::PxContactPairFlag::eINTERNAL_HAS_IMPULSES);
	callback->onContact(payload.header, &payload.pair, 1);

	make_contact_payload(payload, fx, fx.studShapeA, fx.holeShapeB,
	                     stud_pose_px, hole_pose_px, /*set_impulse=*/true,
	                     physx::PxVec3(0, 0, -1));
	payload.pair.contactPatches = nullptr;
	callback->onContact(payload.header, &payload.pair, 1);

	fx.graph.do_post_step();
	assert(fx.hooks.assembled_events.empty());
	TopologyView topology_view{fx.graph};
	assert(topology_view.connection_segments().size() == 0);
}

// A physics removal closes a USD writeback block. Its deferred self-notice may
// realize another connection, which must not be mistaken for the removal echo.
static void test_removal_writeback_binds_retried_usd_connection() {
	pxr::UsdStageRefPtr stage = pxr::UsdStage::CreateInMemory();
	pxr::SdfPrimSpecHandle world = pxr::SdfCreatePrimInLayer(
	    stage->GetEditTarget().GetLayer(), pxr::SdfPath{"/World"});
	world->SetSpecifier(pxr::SdfSpecifierDef);
	world->SetTypeName(pxr::UsdGeomTokens->Xform);

	BrickPart part_a{BrickUnit{2}, BrickUnit{4}, PlateUnit{BrickHeightPerPlate},
	                 BrickColor{255, 0, 0}};
	BrickPart part_b{BrickUnit{2}, BrickUnit{4}, PlateUnit{BrickHeightPerPlate},
	                 BrickColor{0, 255, 0}};
	ConnectionSegment connection;
	LegoAllocator allocator{stage};
	auto allocation_a = allocator.allocate_part_managed<PrototypeBrickAuthor>(
	    RootEnvId, part_a);
	auto allocation_b = allocator.allocate_part_managed<PrototypeBrickAuthor>(
	    RootEnvId, part_b);
	pxr::SdfPath path_a = std::get<0>(allocation_a);
	pxr::SdfPath path_b = std::get<0>(allocation_b);
	pxr::SdfPath primary_path = allocator.allocate_conn_managed(
	    path_a, BrickPart::StudId, path_b, BrickPart::HoleId, connection);
	pxr::SdfPath duplicate_path{"/World/zzDuplicateConnection"};
	author_connection(AuthoringContext{stage}, duplicate_path, path_a,
	                  BrickPart::StudId, path_b, BrickPart::HoleId, connection);

	TestBridge::UsdGraph usd_graph{stage};
	const ConnSegId *primary_usd_csid =
	    TopologyView{usd_graph}.connection_segments().find_key<ConnSegId>(
	        primary_path);
	assert(primary_usd_csid != nullptr);
	assert(TopologyView{usd_graph}.connection_segments().find_key<ConnSegId>(
	           duplicate_path) == nullptr);
	assert(std::ranges::contains(usd_graph.unrealized_connection_paths(),
	                             duplicate_path));

	PhysxEnv env;
	physx::PxShape *hole_shape_a = nullptr;
	physx::PxShape *stud_shape_a = nullptr;
	physx::PxShape *hole_shape_b = nullptr;
	physx::PxShape *stud_shape_b = nullptr;
	physx::PxRigidDynamic *actor_a =
	    create_brick_actor(env, part_a, physx::PxTransform{physx::PxIdentity},
	                       hole_shape_a, stud_shape_a);
	Transformd T_a_b = connection.compute_transform(part_a.stud_interface(),
	                                                part_b.hole_interface());
	physx::PxRigidDynamic *actor_b = create_brick_actor(
	    env, part_b, as<physx::PxTransform>(T_a_b), hole_shape_b, stud_shape_b);

	TestOmniPhysx omni_px;
	omni_px.actors.emplace(path_a, actor_a);
	omni_px.actors.emplace(path_b, actor_b);
	omni_px.shapes.emplace(path_a.AppendChild(LegoTokens->BodyCollider),
	                       hole_shape_a);
	omni_px.shapes.emplace(path_a.AppendChild(LegoTokens->TopCollider),
	                       stud_shape_a);
	omni_px.shapes.emplace(path_b.AppendChild(LegoTokens->BodyCollider),
	                       hole_shape_b);
	omni_px.shapes.emplace(path_b.AppendChild(LegoTokens->TopCollider),
	                       stud_shape_b);

	{
		BreakageParameters parameters;
		parameters.Enabled = false;
		parameters.BreakageCooldownTime = 0.0;
		parameters.PreloadForce = 0.1;
		TestBridge::PhysicsGraph physics_graph{
		    MetricSystem{stage}, env.physics, nullptr, {}, parameters};
		assert(physics_graph.bind_physx_scene(env.scene));
		{
			TestBridge bridge{&physics_graph, &usd_graph, &omni_px.api};
			assert(bridge.connection_mapping().size() == 1);

			physics_graph.do_pre_step();
			env.scene->simulate(1.0f / 60.0f);
			env.scene->fetchResults(true);
			physics_graph.do_post_step();
			assert(bridge.get_disassembled_connections().empty());

			physics_graph.breakage_checker().parameters.Enabled = true;
			physics_graph.do_pre_step();
			actor_b->setGlobalPose(
			    physx::PxTransform{physx::PxVec3{10.0f, 0.0f, 0.0f}});
			actor_b->setLinearVelocity(physx::PxVec3{1000.0f, 0.0f, 0.0f});
			env.scene->simulate(1.0f / 60.0f);
			env.scene->fetchResults(true);
			physics_graph.do_post_step();

			assert(bridge.get_disassembled_connections().size() == 1);
			assert(!stage->GetPrimAtPath(primary_path));
			assert(stage->GetPrimAtPath(duplicate_path));
			const ConnSegId *duplicate_usd_csid =
			    TopologyView{usd_graph}
			        .connection_segments()
			        .find_key<ConnSegId>(duplicate_path);
			assert(duplicate_usd_csid != nullptr);
			const TestBridge::PhysicsConnSegId *duplicate_physics_csid =
			    bridge.connection_mapping()
			        .find_key<TestBridge::PhysicsConnSegId>(
			            TestBridge::UsdConnSegId{*duplicate_usd_csid});
			assert(duplicate_physics_csid != nullptr);
			TopologyView physics_view{physics_graph};
			assert(physics_view.connection_segments().contains(
			    duplicate_physics_csid->value()));
		}
		assert(physics_graph.unbind_physx_scene());
	}

	actor_a->release();
	actor_b->release();
}

} // namespace

int main() {
	test_bind_unbind_scene();
	test_step_profiling();
	test_step_profiling_breakage_solves();
	test_free_fall_unbalanced_fraction();
	test_disabled_breakage_keeps_previous_state();
	test_contact_model_change_reaches_existing_assembly();
	test_topology_and_constraints();
	test_topology_modification_during_simulation_step();
	test_filter_callback_pairFound();
	test_event_callback_onContact();
	test_event_callback_filters_assembly_inputs();
	test_removal_writeback_binds_retried_usd_connection();
	return 0;
}
