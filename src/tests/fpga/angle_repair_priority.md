# Angle-priority route repair

`grounding_preemption angle_gap_priority` uses one small physical fixture with
live route bindings and retained source and terminal leases. Its node names are
synthetic; each tested jump resolves to a concrete tile and DST node. Each
mode checks cancellation leaves the route and leases unchanged, verifies the
completed physical path, audits ownership, and unroutes the result.

- Mode 0: a direct exit dead-ends. The JOINT then offers a westward SRC
  with 18 dead ends and an eastward SRC that reaches the sink. Repair
  spends three labels and completes through the eastward SRC.
- Mode 1: repeat that comparison with a LOCAL in place of the JOINT.
- Mode 2: two direct exits point east. The shorter first jump reaches an
  intermediate Tile, and the longer jump reaches the suffix directly.
  The decision trace and completed route verify short-jump priority.
- Mode 3: the best-angle SRC is occupied by a complete foreign route. A worse
  free SRC shares its JOINT, while a medium-angle free SRC uses another JOINT.
  The medium exit must be considered and committed before the worse exit;
  the foreign owner must remain unchanged through requester teardown.
- Mode 4: a preferred branch reaches a shared DST at its hop limit. A second,
  shorter branch reaches the same DST with one hop left and can complete.
  The failed first visit must not mark that DST globally exhausted.
- Mode 5: a free preferred SRC dead-ends after a shared JOINT. Its fully
  exhausted exit is marked in the tile's persistent SRC mask, then a second
  SRC through the same JOINT completes. Immediate cancellation changes no
  mask; a capped search does not mark an untested third exit.
- Mode 6: a free sink LOCAL is reached immediately despite many unrelated
  outgoing SRCs. Cancellation changes no leases or deadend masks.
- Mode 7: the preferred free SRC carries a preset deadend bit. Source tracing
  skips it, commits the alternate physical route, and preserves the mark.

Direct selectors:

```text
build-release/grounding_preemption angle_gap_priority 0
build-release/grounding_preemption angle_gap_priority 1
build-release/grounding_preemption angle_gap_priority 2
build-release/grounding_preemption angle_gap_priority 3
build-release/grounding_preemption angle_gap_priority 4
build-release/grounding_preemption angle_gap_priority 5
build-release/grounding_preemption angle_gap_priority 6
build-release/grounding_preemption angle_gap_priority 7
```

CTest names are `fpga.angle_gap_joint_priority`,
`fpga.angle_gap_local_bridge`, and `fpga.angle_source_length_priority`.
The additional cases are `fpga.angle_source_blocked_priority`,
`fpga.angle_gap_revisit_priority`, `fpga.angle_source_same_joint`,
`fpga.angle_terminal_first`, and `fpga.angle_source_preset_deadend`.
