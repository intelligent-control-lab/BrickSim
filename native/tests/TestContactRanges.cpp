import std;
import bricksim.physx.contact_ranges;
import bricksim.vendor;

#include <cassert>

using namespace bricksim;

constexpr std::size_t index0_offset = 0;
constexpr std::size_t post_velocity0_offset =
    index0_offset + sizeof(physx::PxContactPairIndex);
constexpr std::size_t pre_velocity0_offset =
    post_velocity0_offset + sizeof(physx::PxContactPairVelocity);
constexpr std::size_t pose0_offset =
    pre_velocity0_offset + sizeof(physx::PxContactPairVelocity);
constexpr std::size_t index1_offset =
    pose0_offset + sizeof(physx::PxContactPairPose);
constexpr std::size_t pose1_offset =
    index1_offset + sizeof(physx::PxContactPairIndex);
constexpr std::size_t index2_offset =
    pose1_offset + sizeof(physx::PxContactPairPose);
constexpr std::size_t pre_velocity2_offset =
    index2_offset + sizeof(physx::PxContactPairIndex);
constexpr std::size_t extra_data_size =
    pre_velocity2_offset + sizeof(physx::PxContactPairVelocity);
constexpr std::size_t extra_data_alignment = std::max(
    {alignof(physx::PxContactPairIndex), alignof(physx::PxContactPairPose),
     alignof(physx::PxContactPairVelocity)});

static_assert(index0_offset % alignof(physx::PxContactPairIndex) == 0);
static_assert(post_velocity0_offset % alignof(physx::PxContactPairVelocity) ==
              0);
static_assert(pre_velocity0_offset % alignof(physx::PxContactPairVelocity) ==
              0);
static_assert(pose0_offset % alignof(physx::PxContactPairPose) == 0);
static_assert(index1_offset % alignof(physx::PxContactPairIndex) == 0);
static_assert(pose1_offset % alignof(physx::PxContactPairPose) == 0);
static_assert(index2_offset % alignof(physx::PxContactPairIndex) == 0);
static_assert(pre_velocity2_offset % alignof(physx::PxContactPairVelocity) ==
              0);

static_assert(std::ranges::input_range<ContactItemSetsView>);

static void test_empty_item_sets() {
	physx::PxContactPairHeader header{};
	header.extraDataStream = nullptr;
	header.extraDataStreamSize = 0;
	std::array<physx::PxContactPair, 1> pairs{};
	header.pairs = pairs.data();
	header.nbPairs = static_cast<physx::PxU32>(pairs.size());

	ContactItemSetsView item_sets{header};
	assert(item_sets.begin() == item_sets.end());
}

static void test_item_sets_are_zero_copy() {
	alignas(extra_data_alignment) std::array<std::byte, extra_data_size>
	    extra_data{};
	physx::PxContactPairIndex *index0 =
	    std::construct_at(reinterpret_cast<physx::PxContactPairIndex *>(
	        extra_data.data() + index0_offset));
	physx::PxContactPairVelocity *post_velocity0 =
	    std::construct_at(reinterpret_cast<physx::PxContactPairVelocity *>(
	        extra_data.data() + post_velocity0_offset));
	physx::PxContactPairVelocity *pre_velocity0 =
	    std::construct_at(reinterpret_cast<physx::PxContactPairVelocity *>(
	        extra_data.data() + pre_velocity0_offset));
	physx::PxContactPairPose *pose0 =
	    std::construct_at(reinterpret_cast<physx::PxContactPairPose *>(
	        extra_data.data() + pose0_offset));
	physx::PxContactPairIndex *index1 =
	    std::construct_at(reinterpret_cast<physx::PxContactPairIndex *>(
	        extra_data.data() + index1_offset));
	physx::PxContactPairPose *pose1 =
	    std::construct_at(reinterpret_cast<physx::PxContactPairPose *>(
	        extra_data.data() + pose1_offset));
	physx::PxContactPairIndex *index2 =
	    std::construct_at(reinterpret_cast<physx::PxContactPairIndex *>(
	        extra_data.data() + index2_offset));
	physx::PxContactPairVelocity *pre_velocity2 =
	    std::construct_at(reinterpret_cast<physx::PxContactPairVelocity *>(
	        extra_data.data() + pre_velocity2_offset));

	index0->type = physx::PxContactPairExtraDataType::eCONTACT_PAIR_INDEX;
	index0->index = 1;
	post_velocity0->type =
	    physx::PxContactPairExtraDataType::ePOST_SOLVER_VELOCITY;
	pre_velocity0->type =
	    physx::PxContactPairExtraDataType::ePRE_SOLVER_VELOCITY;
	pose0->type = physx::PxContactPairExtraDataType::eCONTACT_EVENT_POSE;
	pose0->globalPose[0] = physx::PxTransform{physx::PxVec3{1.0F, 2.0F, 3.0F}};
	pose0->globalPose[1] = physx::PxTransform{physx::PxVec3{4.0F, 5.0F, 6.0F}};

	index1->type = physx::PxContactPairExtraDataType::eCONTACT_PAIR_INDEX;
	index1->index = 3;
	pose1->type = physx::PxContactPairExtraDataType::eCONTACT_EVENT_POSE;
	pose1->globalPose[0] = physx::PxTransform{physx::PxVec3{7.0F, 8.0F, 9.0F}};
	pose1->globalPose[1] =
	    physx::PxTransform{physx::PxVec3{10.0F, 11.0F, 12.0F}};

	index2->type = physx::PxContactPairExtraDataType::eCONTACT_PAIR_INDEX;
	index2->index = 5;
	pre_velocity2->type =
	    physx::PxContactPairExtraDataType::ePRE_SOLVER_VELOCITY;

	std::array<physx::PxContactPair, 7> pairs{};
	physx::PxContactPairHeader header{};
	header.extraDataStream =
	    reinterpret_cast<const physx::PxU8 *>(extra_data.data());
	header.extraDataStreamSize = static_cast<physx::PxU16>(extra_data.size());
	header.pairs = pairs.data();
	header.nbPairs = static_cast<physx::PxU32>(pairs.size());

	{
		ContactItemSetsView item_sets{header};
		ContactItemSetsView::Iterator iterator = item_sets.begin();
		assert(iterator != item_sets.end());

		ContactItemSetView first = *iterator;
		assert(first.pairs.data() == pairs.data() + 1);
		assert(first.pairs.size() == 2);
		assert(first.pre_solver_velocity == pre_velocity0);
		assert(first.post_solver_velocity == post_velocity0);
		assert(first.event_pose == pose0);
		assert(&first.event_pose->globalPose[0] == &pose0->globalPose[0]);
		assert(&first.event_pose->globalPose[1] == &pose0->globalPose[1]);

		++iterator;
		assert(iterator != item_sets.end());
		ContactItemSetView second = *iterator;
		assert(second.pairs.data() == pairs.data() + 3);
		assert(second.pairs.size() == 2);
		assert(second.pre_solver_velocity == nullptr);
		assert(second.post_solver_velocity == nullptr);
		assert(second.event_pose == pose1);
		assert(&second.event_pose->globalPose[0] == &pose1->globalPose[0]);
		assert(&second.event_pose->globalPose[1] == &pose1->globalPose[1]);

		++iterator;
		assert(iterator != item_sets.end());
		ContactItemSetView third = *iterator;
		assert(third.pairs.data() == pairs.data() + 5);
		assert(third.pairs.size() == 2);
		assert(third.pre_solver_velocity == pre_velocity2);
		assert(third.post_solver_velocity == nullptr);
		assert(third.event_pose == nullptr);

		++iterator;
		assert(iterator == item_sets.end());
	}

	std::destroy_at(pre_velocity2);
	std::destroy_at(index2);
	std::destroy_at(pose1);
	std::destroy_at(index1);
	std::destroy_at(pose0);
	std::destroy_at(pre_velocity0);
	std::destroy_at(post_velocity0);
	std::destroy_at(index0);
}

static void test_pair_patch_and_impulse_ranges_are_zero_copy() {
	std::array<physx::PxContactPatch, 2> patches{};
	patches[0].startContactIndex = 0;
	patches[0].nbContacts = 1;
	patches[1].startContactIndex = 1;
	patches[1].nbContacts = 2;
	std::array<physx::PxReal, 3> impulses{1.0F, 2.0F, 3.0F};

	physx::PxContactPair pair{};
	pair.contactPatches = reinterpret_cast<const physx::PxU8 *>(patches.data());
	pair.contactImpulses = impulses.data();
	pair.patchCount = static_cast<physx::PxU8>(patches.size());
	pair.contactCount = static_cast<physx::PxU8>(impulses.size());

	std::span<const physx::PxContactPatch> pair_patches = contact_patches(pair);
	assert(pair_patches.data() == patches.data());
	assert(pair_patches.size() == patches.size());

	std::span<const physx::PxReal> first_impulses =
	    contact_impulses(pair, pair_patches[0]);
	assert(first_impulses.data() == impulses.data());
	assert(first_impulses.size() == 1);
	assert(first_impulses[0] == 1.0F);

	std::span<const physx::PxReal> second_impulses =
	    contact_impulses(pair, pair_patches[1]);
	assert(second_impulses.data() == impulses.data() + 1);
	assert(second_impulses.size() == 2);
	assert(second_impulses[0] == 2.0F);
	assert(second_impulses[1] == 3.0F);
}

int main() {
	test_empty_item_sets();
	test_item_sets_are_zero_copy();
	test_pair_patch_and_impulse_ranges_are_zero_copy();
	return 0;
}
