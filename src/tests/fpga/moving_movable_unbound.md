# moving_movable_unbound

Purpose is to route a movable sink at its current position.
The task enters Moving with no route and no relocation focus.
The sink's driver has a free Takeoff and approach.
A foreign binding transits the only usable DST in the sink CB.
That binding reaches the DST from its own SRC.

The fixture supplies a private bypass for the foreign binding.
Its alternate SRC reaches a spare DST in the next Tile.
The requesting path uses the contested DST to Ground.
The two routes can use their original sink terminals.

An allowed preemption must finish the requesting connection in place.
The call must queue the foreign binding for ordinary Moving destinations.
The foreign Takeoff remains leased.
Both routes are complete when the call returns.
Check that the ordinary dispatcher drains the queued victim.

A free-Grounding control must route without preempting the foreign binding.
Disabling preemption must prevent the cut.
Protecting the foreign binding must also prevent the cut.
The protected and disabled controls keep the original fragments.
Every case preserves the sink's position and movable flag.

A Tile ownership audit checks all live leases.
The checks catch accidental relocation and incomplete victim repair.
The checks also catch unnecessary or unowned cuts.

History records the switch to exact GAP Repair and same-stage dispatch.
