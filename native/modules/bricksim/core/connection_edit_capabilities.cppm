export module bricksim.core.connection_edit_capabilities;

import std;
import bricksim.core.connections;
import bricksim.core.topology;

namespace bricksim {

export enum class AlignPolicy {
	None,              // just connect, no pose changes
	MoveStudComponent, // move stud's component to match hole
	MoveHoleComponent, // move hole's component to match stud
};

export template <class V>
concept ConnectCapability =
    requires(V &v, const InterfaceRef &stud_if, const InterfaceRef &hole_if,
             const ConnectionSegment &conn_seg, AlignPolicy align_policy) {
	    {
		    v.connect(stud_if, hole_if, conn_seg, align_policy)
	    } -> std::same_as<std::expected<ConnSegId, ConnectError>>;
    };

export template <class V>
concept DisconnectCapability = requires(V &v, ConnSegId csid) {
	{ v.disconnect(csid) } -> std::same_as<bool>;
};

} // namespace bricksim
