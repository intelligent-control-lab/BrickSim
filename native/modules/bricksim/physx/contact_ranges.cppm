export module bricksim.physx.contact_ranges;

import std;
import bricksim.vendor;

namespace bricksim {

// A non-owning view of one PhysX contact-pair extra-data item set.
export struct ContactItemSetView {
	std::span<const physx::PxContactPair> pairs;
	// Null when the corresponding optional record is absent.
	const physx::PxContactPairVelocity *pre_solver_velocity;
	const physx::PxContactPairVelocity *post_solver_velocity;
	const physx::PxContactPairPose *event_pose;
};

// Lazily decodes every contact-pair item set without copying callback data.
export class ContactItemSetsView
    : public std::ranges::view_interface<ContactItemSetsView> {
  public:
	class Iterator {
	  public:
		using iterator_concept = std::input_iterator_tag;
		using iterator_category = std::input_iterator_tag;
		using value_type = ContactItemSetView;
		using difference_type = std::ptrdiff_t;

		Iterator() = default;

		Iterator(std::span<const physx::PxContactPair> pairs,
		         const physx::PxU8 *extra_data, physx::PxU32 extra_data_size)
		    : pairs_{pairs},
		      decoder_{std::in_place, extra_data, extra_data_size} {
			if (!decoder_->nextItemSet()) {
				decoder_.reset();
			}
		}

		ContactItemSetView operator*() const {
			std::size_t pair_begin = decoder_->contactPairIndex;
			std::size_t pair_end = pairs_.size();
			if (decoder_->currPtr < decoder_->endPtr) {
				// nextItemSet() leaves the following index marker unconsumed.
				const physx::PxContactPairIndex *next_item_set_index =
				    reinterpret_cast<const physx::PxContactPairIndex *>(
				        decoder_->currPtr);
				pair_end = next_item_set_index->index;
			}
			return ContactItemSetView{
			    .pairs = pairs_.subspan(pair_begin, pair_end - pair_begin),
			    .pre_solver_velocity = decoder_->preSolverVelocity,
			    .post_solver_velocity = decoder_->postSolverVelocity,
			    .event_pose = decoder_->eventPose,
			};
		}

		Iterator &operator++() {
			if (!decoder_->nextItemSet()) {
				decoder_.reset();
			}
			return *this;
		}

		void operator++(int) {
			++*this;
		}

		friend bool operator==(const Iterator &iterator,
		                       std::default_sentinel_t) noexcept {
			return !iterator.decoder_.has_value();
		}

	  private:
		std::span<const physx::PxContactPair> pairs_;
		std::optional<physx::PxContactPairExtraDataIterator> decoder_;
	};

	ContactItemSetsView() = default;

	explicit ContactItemSetsView(const physx::PxContactPairHeader &header)
	    : pairs_{header.pairs, header.nbPairs},
	      extra_data_{header.extraDataStream},
	      extra_data_size_{header.extraDataStreamSize} {}

	Iterator begin() const {
		if (extra_data_ == nullptr || extra_data_size_ == 0) {
			return Iterator{};
		}
		return Iterator{pairs_, extra_data_, extra_data_size_};
	}

	std::default_sentinel_t end() const noexcept {
		return {};
	}

  private:
	std::span<const physx::PxContactPair> pairs_;
	const physx::PxU8 *extra_data_{};
	physx::PxU32 extra_data_size_{};
};

// Returns the fixed-size patch headers in a contact pair's PhysX-owned stream.
// The pair must provide the contact-point stream requested from PhysX.
export std::span<const physx::PxContactPatch>
contact_patches(const physx::PxContactPair &pair) {
	return std::span<const physx::PxContactPatch>{
	    reinterpret_cast<const physx::PxContactPatch *>(pair.contactPatches),
	    pair.patchCount};
}

// Returns the PhysX-owned impulses associated with one contact patch. The pair
// must provide impulses, and the patch must belong to that pair.
export std::span<const physx::PxReal>
contact_impulses(const physx::PxContactPair &pair,
                 const physx::PxContactPatch &patch) {
	return std::span<const physx::PxReal>{
	    &pair.contactImpulses[patch.startContactIndex], patch.nbContacts};
}

} // namespace bricksim
