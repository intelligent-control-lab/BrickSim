export module bricksim.core.component_index;

import std;
import bricksim.core.topology_capabilities;
import bricksim.core.topology_types;
import bricksim.utils.type_list;
import bricksim.utils.multi_key_map;

namespace bricksim {

export using ComponentId = std::uint64_t;

export template <class PKs, class Data = void> class ComponentIndex;

export template <class... PKs, class Data>
class ComponentIndex<type_list<PKs...>, Data> {
	static_assert(in_pack<PartId, PKs...>,
	              "ComponentIndex: PartId must be one of the key types");

	template <class V>
	static constexpr bool ViewContainsPartKeys =
	    (std::remove_cvref_t<V>::PartKeys::template contains<PKs> && ...);

  public:
	static constexpr bool HasData = !std::is_void_v<Data>;
	using PartKeys = type_list<PKs...>;
	using IdMapping = MultiKeyMap<PartKeys, ComponentId>;
	using SizeMapping = std::unordered_map<ComponentId, std::size_t>;
	using DataMapping =
	    std::conditional_t<HasData, std::unordered_map<ComponentId, Data>,
	                       std::monostate>;

	ComponentIndex() = default;

	void mark_dirty_topological(PartId pid) {
		dirty_topological_.insert(pid);
	}

	void mark_dirty_data_by_cc(ComponentId cid)
	    requires(HasData)
	{
		dirty_data_.insert(cid);
	}

	void mark_dirty_data_by_part(PartId pid)
	    requires(HasData)
	{
		ComponentId *cid_ptr = ids_.find_value(pid);
		if (cid_ptr == nullptr) {
			// Part not committed yet
			// It will be updated (created) when committed
			return;
		}
		dirty_data_.insert(*cid_ptr);
	}

	void mark_removed(PartId pid) {
		removed_.insert(pid);
		dirty_topological_.erase(pid);
	}

	void commit(const TopologyViewCapability auto &view,
	            std::invocable<ComponentId, PartId> auto &&data_creator,
	            std::invocable<ComponentId, Data &> auto &&data_updater)
	    requires(HasData && ViewContainsPartKeys<decltype(view)>)
	{
		commit_removed_();
		commit_topologically_changed_(
		    view, std::forward<decltype(data_creator)>(data_creator));
		commit_data_changed_(
		    std::forward<decltype(data_updater)>(data_updater));
	}

	void commit(const TopologyViewCapability auto &view)
	    requires(!HasData && ViewContainsPartKeys<decltype(view)>)
	{
		commit_removed_();
		commit_topologically_changed_(view, [](ComponentId, PartId) {});
	}

	const IdMapping &ids() const {
		return ids_;
	}

	const SizeMapping &cc_sizes() const {
		return cc_sizes_;
	}

	const DataMapping &data() const
	    requires(HasData)
	{
		return data_;
	}

	decltype(auto) data_at(this auto &&self, ComponentId cid)
	    requires(HasData)
	{
		return self.data_.at(cid);
	}

  private:
	using DirtyDataSet =
	    std::conditional_t<HasData, std::unordered_set<ComponentId>,
	                       std::monostate>;

	IdMapping ids_;
	SizeMapping cc_sizes_;
	ComponentId next_component_id_ = 1;
	std::unordered_set<PartId> removed_;
	std::unordered_set<PartId> dirty_topological_;
	[[no_unique_address]] DataMapping data_;
	[[no_unique_address]] DirtyDataSet dirty_data_;

	void decrease_cc_size_(ComponentId cid) {
		std::size_t &size = cc_sizes_.at(cid);
		if (--size == 0) {
			// Component is gone
			cc_sizes_.erase(cid);
			if constexpr (HasData) {
				data_.erase(cid);
				dirty_data_.erase(cid);
			}
		}
	}

	void commit_removed_() {
		// Remove deleted vertices from mapping
		for (PartId u : removed_) {
			// Erase from mapping if exists
			// It exists if the it was commited before
			// It does not exist if adding & removing are in the same commit
			ComponentId *mapping_u = ids_.find_value(u);
			if (mapping_u != nullptr) {
				ComponentId id = *mapping_u;
				decrease_cc_size_(id);
				ids_.erase(u);
			}
		}
		removed_.clear();
	}

	void commit_topologically_changed_(const TopologyViewCapability auto &view,
	                                   auto &&data_creator)
	    requires(ViewContainsPartKeys<decltype(view)>)
	{
		// Recompute component ids for new / modified vertices
		auto &q = dirty_topological_; // alias
		while (!q.empty()) {
			PartId u = *q.begin();
			q.erase(u);
			if (!view.parts().contains(u)) {
				throw std::runtime_error(
				    std::format("Part id {} not found when recomputing CC", u));
			}
			PartId representative = u;
			ComponentId new_id = next_component_id_++;
			cc_sizes_.emplace(new_id, 0);
			std::size_t &new_size = cc_sizes_.at(new_id);
			for (PartId v : view.component_view(u).vertices()) {
				q.erase(v);
				if (v < representative) {
					representative = v;
				}
				ComponentId *mapping_v = ids_.find_value(v);
				if (mapping_v) {
					// Update existing
					ComponentId old_id = *mapping_v;
					decrease_cc_size_(old_id);
					++new_size;
					*mapping_v = new_id;
				} else {
					// Insert new
					auto entry_v = view.part_entry_at(v);
					bool inserted =
					    ids_.emplace(entry_v.template key<PKs>()..., new_id);
					if (!inserted) {
						throw std::runtime_error(
						    std::format("Key conflict for part id {}", v));
					}
					++new_size;
				}
			}
			if constexpr (HasData) {
				data_.emplace(
				    new_id, std::invoke(data_creator, new_id, representative));
			}
		}
	}

	void commit_data_changed_(auto &&data_updater)
	    requires(HasData)
	{
		for (ComponentId cid : dirty_data_) {
			Data &d = data_.at(cid);
			std::invoke(data_updater, cid, d);
		}
		dirty_data_.clear();
	}
};

} // namespace bricksim
