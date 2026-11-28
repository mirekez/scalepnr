# destination_forward_resolved_local_src

Check where a LOCAL bridge ends in a forward fast trace.
The fixture uses a source, a relay, a bridge and a sink Tile.
The source reaches the relay through an ordinary SRC-to-DST jump.
The relay DST reaches a LOCAL in its Crossbar.
A resolved physical arc connects that LOCAL to a different Tile's SRC.
That remote SRC has a jump to the sink.

## Required checks

The fast trace enters the source and relay Tiles.
The relay's LOCAL has no same-Crossbar path to an SRC.
The fast transit cursor exhausts at the relay.
The sink callback never accepts the unrelated remote SRC path.
The trace reports ordinary exhaustion with an empty route.
SRC and DST occupancy remain unchanged throughout the fixture.
JOINT, LOCAL and pin occupancy also remain unchanged.

## Scope

The trace runs with the ordinary terminal callback and fast transit.
The fixture isolates the case where the only continuation would require
a separate search through a resolved remote LOCAL arc.
All nodes and coordinates use generic numeric routing data.

## History

The fixture formerly expected the full internal fallback to use this link.
It now checks exhaustion at the fast search boundary.
