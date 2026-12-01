module;

#include <cstddef>
#include <link.h>
#include <sys/mman.h>
#include <unistd.h>

export module bricksim.compat.physx_tgs_writeback_patch_v107;

import std;
import bricksim.physx.weld_constraint;
import bricksim.utils.logging;
import bricksim.vendor;

namespace bricksim {

// Layouts of PhysX 5.6.1's private TGS headers, verified against the bundled
// omni.physx binary. Vectors and impulses are in world coordinates and stage
// units. Four-constraint vectors store one constraint per array element.
struct TgsConstraintHeader {
	std::uint8_t type;
	std::uint8_t count;
	std::uint8_t dominance;
	std::uint8_t breakable;
	float linBreakImpulse;
	float angBreakImpulse;
	float invMass0D0;
	physx::PxVec3 body0WorldOffset;
	float invMass1D1;
	physx::PxVec3 rAWorld;
	float linearInvMassScale0;
	physx::PxVec3 rBWorld;
	float angularInvMassScale0;
	float linearInvMassScale1;
	float angularInvMassScale1;
	std::uint32_t pad[2];
	physx::PxVec4 angOrthoAxis0_recipResponseW[3];
	physx::PxVec4 angOrthoAxis1_Error[3];
};

struct alignas(16) TgsConstraintRow {
	physx::PxVec3 lin0;
	float error;
	physx::PxVec3 lin1;
	float biasScale;
	physx::PxVec3 ang0;
	float velMultiplier;
	physx::PxVec3 ang1;
	float velTarget;
	float minImpulse;
	float maxImpulse;
	float appliedForce;
	float maxBias;
	std::uint32_t flags;
	float recipResponse;
	float residualVel;
	std::uint32_t residualPosAndAngularBit;
};

struct alignas(16) TgsConstraintHeader4 {
	std::uint8_t type;
	std::uint8_t pad[3];
	std::uint32_t count;
	std::uint8_t counts[4];
	std::uint8_t breakable[4];
	float linBreakImpulse[4];
	float angBreakImpulse[4];
	float invMass0D0[4];
	float invMass1D1[4];
	float angD0[4];
	float angD1[4];
	float body0WorldOffset[3][4];
	float rAWorld[3][4];
	float rBWorld[3][4];
	float angOrthoAxis0X[3][4];
	float angOrthoAxis0Y[3][4];
	float angOrthoAxis0Z[3][4];
	float angOrthoAxis1X[3][4];
	float angOrthoAxis1Y[3][4];
	float angOrthoAxis1Z[3][4];
	float angOrthoRecipResponse[3][4];
	float angOrthoError[3][4];
};

struct alignas(16) TgsConstraintRow4 {
	float lin0[3][4];
	float error[4];
	float lin1[3][4];
	float biasScale[4];
	float ang0[3][4];
	float velMultiplier[4];
	float ang1[3][4];
	float velTarget[4];
	float minImpulse[4];
	float maxImpulse[4];
	float appliedForce[4];
	float maxBias[4];
	float angularErrorScale[4];
	std::uint32_t flags[4];
};

struct alignas(16) TgsConstraintWriteback {
	physx::PxVec3 linearImpulse;
	std::uint32_t combined;
	physx::PxVec3 angularImpulse;
	float residual;
};

#if defined(__clang__)
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Winvalid-offsetof"
#endif

static_assert(offsetof(TgsConstraintHeader, body0WorldOffset) == 0x10);
static_assert(offsetof(TgsConstraintHeader, rAWorld) == 0x20);
static_assert(offsetof(TgsConstraintHeader4, body0WorldOffset) == 0x70);
static_assert(offsetof(TgsConstraintHeader4, rAWorld) == 0xa0);
static_assert(sizeof(TgsConstraintHeader) == 0xb0);
static_assert(sizeof(TgsConstraintRow) == 0x60);
static_assert(sizeof(TgsConstraintHeader4) == 0x280);
static_assert(sizeof(TgsConstraintRow4) == 0x160);
static_assert(sizeof(TgsConstraintWriteback) == 0x20);
static_assert(offsetof(TgsConstraintWriteback, angularImpulse) == 0x10);
static_assert(sizeof(physx::PxSolverConstraintDesc) == 0x40);
static_assert(offsetof(physx::PxSolverConstraintDesc, constraint) == 0x20);
static_assert(offsetof(physx::PxSolverConstraintDesc, writeBack) == 0x28);

#if defined(__clang__)
#pragma clang diagnostic pop
#endif

// Recompute the native broken bit, the sign bit of combined, from impulse
// limits. The remaining bits keep the position-iteration residual.
void update_broken_bit(TgsConstraintWriteback &writeback, bool breakable,
                       float linBreakImpulse, float angBreakImpulse) {
	const bool broken =
	    breakable && (writeback.linearImpulse.magnitude() > linBreakImpulse ||
	                  writeback.angularImpulse.magnitude() > angBreakImpulse);
	writeback.combined =
	    (writeback.combined & 0x7fffffffU) | (broken ? 0x80000000U : 0U);
}

// SolverContext is opaque: it is forwarded unchanged to the original method.
using TgsWritebackMethod = void (*)(const physx::PxConstraintBatchHeader &,
                                    const physx::PxSolverConstraintDesc *,
                                    void *);
TgsWritebackMethod originalTgsWriteback1d = nullptr;
TgsWritebackMethod originalTgsWriteback1d4 = nullptr;

// Extract one world xyz vector from the private four-lane solver layout.
physx::PxVec3 tgs_lane_vector(const float (&v)[3][4], std::uint32_t lane) {
	return {v[0][lane], v[1][lane], v[2][lane]};
}

using TgsAxes = std::array<physx::PxVec3, 3>;

// Recover the fixed-geometry angular projection for six-row rigid weld-like
// constraints. This is local to the private CPU ABI: three shared, full-rank
// rotational equality bases and three pure linear output targets are required.
// Callers require unit angular scales (zero for kinematic actors); nonunit
// scales and singular inertia sums are outside this correction. Final row sums
// omit the angular projection used while solving linear rows. Preparation
// levers approximate the within-step rotating levers.
physx::PxVec3 cpu_tgs_projection(std::span<const TgsConstraintRow, 6> rows,
                                 const TgsAxes &orthoAxes0,
                                 const TgsAxes &orthoAxes1,
                                 const physx::PxVec3 &rA,
                                 const physx::PxVec3 &rB,
                                 const physx::PxVec3 &linear) {
	// DY_SC_FLAG_OUTPUT_FORCE, DY_SC_FLAG_ROT_EQ, and DY_SC_FLAG_ORTHO_TARGET.
	constexpr std::uint32_t outputForce = 1U << 1;
	constexpr std::uint32_t rotationEquality = 1U << 3;
	constexpr std::uint32_t orthoTarget = 1U << 4;
	const physx::PxVec3 zero(physx::PxZero);
	TgsAxes rotationColumns;
	std::uint32_t angularCount = 0;
	for (const TgsConstraintRow &row : rows) {
		if (!(row.flags & outputForce) || row.lin0 != row.lin1 ||
		    row.ang0 != row.ang1)
			return zero;
		if (row.flags & rotationEquality) {
			if (angularCount == rotationColumns.size() || !row.lin0.isZero() ||
			    (row.flags & orthoTarget))
				return zero;
			rotationColumns[angularCount++] = row.ang0;
		} else if (!(row.flags & orthoTarget) || !row.ang0.isZero()) {
			return zero;
		}
	}
	// The other three of the six rows are linear projection targets.
	if (angularCount != rotationColumns.size())
		return zero;
	// Matrices store columns. Header axes B = sqrt(K) J at unit inertia scale,
	// where J holds the rotational row axes and K is world inverse inertia.
	const auto fromColumns = [](const TgsAxes &columns) -> physx::PxMat33 {
		return {columns[0], columns[1], columns[2]};
	};
	const physx::PxMat33 rotationAxes = fromColumns(rotationColumns);
	if (rotationAxes.getDeterminant() == 0.0f)
		return zero;
	const physx::PxMat33 inverseRotationAxes = rotationAxes.getInverse();
	const physx::PxMat33 sqrtInverseInertia0 =
	    fromColumns(orthoAxes0) * inverseRotationAxes;
	const physx::PxMat33 sqrtInverseInertia1 =
	    fromColumns(orthoAxes1) * inverseRotationAxes;
	const physx::PxMat33 inverseInertia0 =
	    sqrtInverseInertia0 * sqrtInverseInertia0;
	const physx::PxMat33 inverseInertia1 =
	    sqrtInverseInertia1 * sqrtInverseInertia1;
	const physx::PxMat33 sum = inverseInertia0 + inverseInertia1;
	if (sum.getDeterminant() == 0.0f)
		return zero;
	return sum.getInverse() * (inverseInertia0 * rA.cross(linear) +
	                           inverseInertia1 * rB.cross(linear));
}

// Preserve original residual bookkeeping, correct the couple at the shader's
// reporting point, and recompute the broken bit without changing the residual.
void writeback_tgs_1d(const physx::PxConstraintBatchHeader &batch,
                      const physx::PxSolverConstraintDesc *descs, void *cache) {
	originalTgsWriteback1d(batch, descs, cache);
	for (std::uint32_t i = 0; i < batch.stride; ++i) {
		const physx::PxSolverConstraintDesc &desc = descs[batch.startIndex + i];
		auto *writeback =
		    reinterpret_cast<TgsConstraintWriteback *>(desc.writeBack);
		if (!writeback)
			continue;

		const auto &header =
		    *reinterpret_cast<const TgsConstraintHeader *>(desc.constraint);
		const physx::PxVec3 &linear = writeback->linearImpulse;
		// writeBack1DStep uses linear x r instead of r x linear.
		physx::PxVec3 correction = header.rAWorld.cross(linear) * 2.0f;
		// Body 1 scales are stored negated.
		if (header.count == 6 &&
		    header.angularInvMassScale0 ==
		        (desc.tgsBodyA->isKinematic ? 0.0f : 1.0f) &&
		    -header.angularInvMassScale1 ==
		        (desc.tgsBodyB->isKinematic ? 0.0f : 1.0f)) {
			TgsAxes orthoAxes0, orthoAxes1;
			for (std::uint32_t j = 0; j < orthoAxes0.size(); ++j) {
				orthoAxes0[j] = header.angOrthoAxis0_recipResponseW[j].getXYZ();
				orthoAxes1[j] = header.angOrthoAxis1_Error[j].getXYZ();
			}
			const std::span<const TgsConstraintRow, 6> rows(
			    reinterpret_cast<const TgsConstraintRow *>(desc.constraint +
			                                               sizeof(header)),
			    6);
			correction -=
			    cpu_tgs_projection(rows, orthoAxes0, orthoAxes1, header.rAWorld,
			                       header.rBWorld, linear);
		}
		writeback->angularImpulse += correction;
		update_broken_bit(*writeback, header.breakable != 0,
		                  header.linBreakImpulse, header.angBreakImpulse);
	}
}

// Four-lane counterpart of writeback_tgs_1d. All lanes share the first
// descriptor's constraint block.
void writeback_tgs_1d4(const physx::PxConstraintBatchHeader &batch,
                       const physx::PxSolverConstraintDesc *descs,
                       void *cache) {
	originalTgsWriteback1d4(batch, descs, cache);
	const physx::PxSolverConstraintDesc &blockDesc = descs[batch.startIndex];
	const auto &header =
	    *reinterpret_cast<const TgsConstraintHeader4 *>(blockDesc.constraint);
	const std::uint8_t *rows4 = blockDesc.constraint + sizeof(header);
	// Residual reporting appends two SIMD vectors to every row.
	const std::size_t stride =
	    (blockDesc.constraintLengthOver16 * 16 - sizeof(header)) / header.count;
	for (std::uint32_t lane = 0; lane < batch.stride; ++lane) {
		const physx::PxSolverConstraintDesc &desc =
		    descs[batch.startIndex + lane];
		auto *writeback =
		    reinterpret_cast<TgsConstraintWriteback *>(desc.writeBack);
		if (!writeback)
			continue;

		const physx::PxVec3 &linear = writeback->linearImpulse;
		const physx::PxVec3 rA = tgs_lane_vector(header.rAWorld, lane);
		const physx::PxVec3 offset =
		    tgs_lane_vector(header.body0WorldOffset, lane);
		// writeBack1D4 omits r x linear and subtracts this incorrect cross
		// product. Undo it, then apply the correct reference translation.
		const physx::PxVec3 badCross(offset.y * linear.z - offset.x * linear.y,
		                             offset.z * linear.x - offset.y * linear.z,
		                             offset.x * linear.y - offset.z * linear.x);
		physx::PxVec3 correction =
		    rA.cross(linear) - offset.cross(linear) + badCross;
		if (header.counts[lane] == 6 &&
		    header.angD0[lane] == (desc.tgsBodyA->isKinematic ? 0.0f : 1.0f) &&
		    header.angD1[lane] == (desc.tgsBodyB->isKinematic ? 0.0f : 1.0f)) {
			std::array<TgsConstraintRow, 6> rows;
			for (std::size_t j = 0; j < rows.size(); ++j) {
				const auto &row4 = *reinterpret_cast<const TgsConstraintRow4 *>(
				    rows4 + j * stride);
				rows[j].lin0 = tgs_lane_vector(row4.lin0, lane);
				rows[j].lin1 = tgs_lane_vector(row4.lin1, lane);
				rows[j].ang0 = tgs_lane_vector(row4.ang0, lane);
				rows[j].ang1 = tgs_lane_vector(row4.ang1, lane);
				rows[j].flags = row4.flags[lane];
			}
			TgsAxes orthoAxes0, orthoAxes1;
			for (std::uint32_t j = 0; j < orthoAxes0.size(); ++j) {
				orthoAxes0[j] = {header.angOrthoAxis0X[j][lane],
				                 header.angOrthoAxis0Y[j][lane],
				                 header.angOrthoAxis0Z[j][lane]};
				orthoAxes1[j] = {header.angOrthoAxis1X[j][lane],
				                 header.angOrthoAxis1Y[j][lane],
				                 header.angOrthoAxis1Z[j][lane]};
			}
			correction -= cpu_tgs_projection(
			    rows, orthoAxes0, orthoAxes1, rA,
			    tgs_lane_vector(header.rBWorld, lane), linear);
		}
		writeback->angularImpulse += correction;
		update_broken_bit(*writeback, header.breakable[lane] != 0,
		                  header.linBreakImpulse[lane],
		                  header.angBreakImpulse[lane]);
	}
}

// Locate only the Isaac Sim 5.1 CPU PhysX plugin supported by this patch.
int find_tgs_physx_plugin(dl_phdr_info *info, std::size_t, void *data) {
	const std::string_view name(info->dlpi_name);
	if (name.find("omni.physx-107.3.26+107.3.3") == std::string_view::npos ||
	    !name.ends_with("/libomni.physx.plugin.so"))
		return 0;
	*reinterpret_cast<std::uintptr_t *>(data) = info->dlpi_addr;
	return 1;
}

// Normal Isaac Sim/Lab startup loads Omni PhysX before importing this module.
// Install the process-wide hooks regardless of the scene backend; other solver
// backends do not call these TGS entries.
__attribute__((constructor)) void install_cpu_tgs_writeback_patch() {
	std::uintptr_t base = 0;
	dl_iterate_phdr(&find_tgs_physx_plugin, &base);
	if (!base)
		throw std::runtime_error(
		    "CPU TGS writeback: supported omni.physx not loaded");

	// g_WritebackTGSMethods is in the plugin's writable .data segment.
	// Verify its entire dispatch table before replacing rigid-body 1D entries.
	constexpr std::array<std::uintptr_t, 9> offsets = {
	    0,        0x5e1510, 0x5e1820, 0x5e1510, 0x5e1820,
	    0x5e1510, 0x5eb370, 0x5eb370, 0x5ece40};
	auto *methods = reinterpret_cast<TgsWritebackMethod *>(base + 0xaab4f0);
	for (std::size_t i = 0; i < offsets.size(); ++i) {
		const auto expected =
		    offsets[i] ? reinterpret_cast<TgsWritebackMethod>(base + offsets[i])
		               : nullptr;
		if (methods[i] != expected)
			throw std::runtime_error(
			    "CPU TGS writeback: dispatch table mismatch");
	}
	originalTgsWriteback1d = methods[2];  // DY_SC_TYPE_RB_1D
	originalTgsWriteback1d4 = methods[8]; // DY_SC_TYPE_BLOCK_1D
	methods[2] = &writeback_tgs_1d;
	methods[8] = &writeback_tgs_1d4;
	log_info(
	    "physx_tgs_writeback_patch_v107: CPU patch installed successfully");
}

// Read-only views of the supported GPU host objects. These prefixes do not
// change PhysX layouts; all offsets were checked against the installed binary.
struct GpuTgsBodyCore {
	physx::PxTransform massPose;
	std::byte opaque[0x54];
	physx::PxVec3 inverseInertia;
};

struct alignas(16) GpuTgsRigidConstraint {
	float linearBreakForce;
	float angularBreakForce;
	std::uint16_t constantBlockSize;
	std::uint16_t flags;
	std::byte pad[4];
	physx::PxConstraintSolverPrep solverPrep;
	const WeldConstraintData *constantBlock;
	const void *body0;
	const void *body1;
	// Cores of body0 and body1, or null where the body is null.
	const GpuTgsBodyCore *bodyCore0;
	const GpuTgsBodyCore *bodyCore1;
	std::uint32_t index;
	float minimumResponse;
};

struct alignas(16) GpuTgsConstraintData {
	std::byte massScale[0x10];
	physx::PxVec3 rA;
	float linearBreakForce;
	physx::PxVec3 rB;
	float angularBreakForce;
	std::uint32_t numRows;
	std::uint32_t flags;
	std::uint32_t startIndex;
	std::uint32_t pad;
};

struct GpuTgsSimulationController {
	std::byte opaque0[0x4f8];
	const GpuTgsRigidConstraint *const *cpuRigidConstraints;
	std::uint32_t cpuRigidConstraintCount;
	std::byte opaque1[0xe4];
	const GpuTgsConstraintData *cpuRigidConstraintData;
};

struct GpuTgsContext {
	std::byte opaque0[0x50];
	const GpuTgsSimulationController *controller;
	float dt;
	std::byte opaque1[0xac];
	TgsConstraintWriteback *writebacks;
	std::byte opaque2[0xea4];
	bool directGpuApi;
};

struct GpuTgsSolver {
	std::byte opaque[0x20];
	const GpuTgsContext *context;
};

static_assert(offsetof(GpuTgsBodyCore, inverseInertia) == 0x70);
static_assert(sizeof(GpuTgsRigidConstraint) == 0x50);
static_assert(offsetof(GpuTgsRigidConstraint, solverPrep) == 0x10);
static_assert(offsetof(GpuTgsRigidConstraint, constantBlock) == 0x18);
static_assert(offsetof(GpuTgsRigidConstraint, bodyCore0) == 0x30);
static_assert(offsetof(GpuTgsRigidConstraint, bodyCore1) == 0x38);
static_assert(offsetof(GpuTgsRigidConstraint, index) == 0x40);
static_assert(sizeof(GpuTgsConstraintData) == 0x40);
static_assert(offsetof(GpuTgsConstraintData, rA) == 0x10);
static_assert(offsetof(GpuTgsConstraintData, linearBreakForce) == 0x1c);
static_assert(offsetof(GpuTgsConstraintData, angularBreakForce) == 0x2c);
static_assert(offsetof(GpuTgsConstraintData, numRows) == 0x30);
static_assert(offsetof(GpuTgsSimulationController, cpuRigidConstraints) ==
              0x4f8);
static_assert(offsetof(GpuTgsSimulationController, cpuRigidConstraintCount) ==
              0x500);
static_assert(offsetof(GpuTgsSimulationController, cpuRigidConstraintData) ==
              0x5e8);
static_assert(offsetof(GpuTgsContext, controller) == 0x50);
static_assert(offsetof(GpuTgsContext, dt) == 0x58);
static_assert(offsetof(GpuTgsContext, writebacks) == 0x108);
static_assert(offsetof(GpuTgsContext, directGpuApi) == 0xfb4);
static_assert(offsetof(GpuTgsSolver, context) == 0x20);

using GpuTgsSyncMethod = void (*)(GpuTgsSolver *, std::uint32_t &);
GpuTgsSyncMethod originalGpuTgsSync = nullptr;

// Complete DMA first, then repair active rigid weld writebacks before the
// caller schedules body updates or PhysX checks finite native break limits.
void sync_gpu_tgs_writeback(GpuTgsSolver *solver,
                            std::uint32_t &thresholdCount) {
	originalGpuTgsSync(solver, thresholdCount);
	const GpuTgsContext &context = *solver->context;
	if (context.directGpuApi)
		return;
	const GpuTgsSimulationController &controller = *context.controller;
	for (std::uint32_t i = 0; i < controller.cpuRigidConstraintCount; ++i) {
		const GpuTgsRigidConstraint &constraint =
		    *controller.cpuRigidConstraints[i];
		const GpuTgsConstraintData &data = controller.cpuRigidConstraintData[i];
		// Disabled constraints prepare zero rows.
		if (constraint.solverPrep != &WeldSolverPrep || data.numRows != 6)
			continue;
		// The weld API accepts two rigid dynamics, including kinematic actors;
		// GPU-native shaders and articulations are outside this correction.
		if (!constraint.bodyCore0 || !constraint.bodyCore1)
			continue;
		TgsConstraintWriteback &writeback =
		    context.writebacks[constraint.index];
		const physx::PxTransform &pose0 = constraint.bodyCore0->massPose;
		const physx::PxTransform &pose1 = constraint.bodyCore1->massPose;
		const physx::PxVec3 offset =
		    pose1.transform(constraint.constantBlock->childLocal).p - pose0.p;
		// GPU TGS writes A - rA x L. First restore A + (rA - o) x L;
		// subtract the missing angular projection below. The uploaded rA and
		// still-unadvanced mass poses are from preparation.
		writeback.angularImpulse +=
		    (data.rA * 2.0f - offset).cross(writeback.linearImpulse);
		if (!(constraint.flags &
		      physx::PxConstraintFlag::eDISABLE_PREPROCESSING)) {
			physx::PxMat33 inverseInertia[2];
			const GpuTgsBodyCore *bodies[] = {constraint.bodyCore0,
			                                  constraint.bodyCore1};
			for (std::size_t body = 0; body < 2; ++body) {
				const auto &core = *bodies[body];
				const physx::PxMat33 rotation(core.massPose.q);
				// simStateBackupAndClearBodyProperties zeroes this internal
				// tensor for kinematics; public getters return the backup.
				inverseInertia[body] =
				    rotation *
				    physx::PxMat33::createDiagonal(core.inverseInertia) *
				    rotation.getTranspose();
			}
			const physx::PxMat33 sum = inverseInertia[0] + inverseInertia[1];
			// Zero for two kinematics; other singular tensors are unsupported.
			if (sum.getDeterminant() != 0.0f)
				writeback.angularImpulse -=
				    sum.getInverse() *
				    (inverseInertia[0] *
				         data.rA.cross(writeback.linearImpulse) +
				     inverseInertia[1] *
				         data.rB.cross(writeback.linearImpulse));
		}
		const float maxForce = std::numeric_limits<float>::max();
		update_broken_bit(writeback,
		                  data.linearBreakForce != maxForce ||
		                      data.angularBreakForce != maxForce,
		                  data.linearBreakForce * context.dt,
		                  data.angularBreakForce * context.dt);
	}
}

// Locate the GPU library preloaded by the Omni PhysX foundation plugin.
// The path and virtual table below identify the supported binary.
int find_tgs_physx_gpu(dl_phdr_info *info, std::size_t, void *data) {
	const std::string_view name(info->dlpi_name);
	if (name.find("omni.physx.foundation-107.3.26+107.3.3") ==
	        std::string_view::npos ||
	    !name.ends_with("/libPhysXGpu_64.so"))
		return 0;
	*reinterpret_cast<std::uintptr_t *>(data) = info->dlpi_addr;
	return 1;
}

// The Omni PhysX foundation plugin preloads the GPU library before this module
// is imported. Install the process-wide hook regardless of the scene backend;
// only PxgTGSCudaSolverCore uses this virtual table.
__attribute__((constructor)) void install_gpu_tgs_writeback_patch() {
	std::uintptr_t base = 0;
	dl_iterate_phdr(&find_tgs_physx_gpu, &base);
	if (!base)
		throw std::runtime_error(
		    "GPU TGS writeback: supported GPU library not loaded");

	// The virtual table is in read-only relocated data. Verify its first 16
	// entries and the code of entry 10, syncDmaBack, before replacing it.
	constexpr std::array<std::uintptr_t, 16> offsets = {
	    0x10b210, 0x10b340, 0x10c3a0, 0x10c3b0, 0x10b540, 0x10bb50,
	    0x10c160, 0x10c360, 0x10c440, 0x10d8f0, 0x10dcc0, 0x10b360,
	    0x10b490, 0x10ddd0, 0x10dde0, 0x10ddf0};
	auto *methods = reinterpret_cast<GpuTgsSyncMethod *>(base + 0x158b02b8);
	for (std::size_t i = 0; i < offsets.size(); ++i)
		if (methods[i] != reinterpret_cast<GpuTgsSyncMethod>(base + offsets[i]))
			throw std::runtime_error(
			    "GPU TGS writeback: virtual table mismatch");
	constexpr std::array<std::uint8_t, 17> syncPrefix = {
	    0x55, 0x41, 0x57, 0x41, 0x56, 0x41, 0x55, 0x41, 0x54,
	    0x53, 0x50, 0x49, 0x89, 0xf7, 0x49, 0x89, 0xfd};
	if (std::memcmp(reinterpret_cast<const void *>(base + offsets[10]),
	                syncPrefix.data(), syncPrefix.size()) != 0)
		throw std::runtime_error(
		    "GPU TGS writeback: synchronization code mismatch");

	const auto pageSize = static_cast<std::uintptr_t>(::getpagesize());
	void *page = reinterpret_cast<void *>(
	    reinterpret_cast<std::uintptr_t>(&methods[10]) & ~(pageSize - 1));
	if (::mprotect(page, pageSize, PROT_READ | PROT_WRITE) != 0)
		throw std::runtime_error(
		    "GPU TGS writeback: cannot make virtual table writable");
	originalGpuTgsSync = methods[10];
	methods[10] = &sync_gpu_tgs_writeback;
	if (::mprotect(page, pageSize, PROT_READ) != 0)
		throw std::runtime_error(
		    "GPU TGS writeback: cannot restore virtual table protection");
	log_info("physx_tgs_writeback_patch_v107: GPU host patch installed "
	         "successfully");
}

} // namespace bricksim
