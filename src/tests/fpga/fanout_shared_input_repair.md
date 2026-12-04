# fanout_shared_input_repair

Reproduce the shared-input routing dependency from Example 1's fourth incremental run.
Seven fixed cells and two signals use a 5×3 fabric with numeric routing nodes.

## Fixture

1. Route `source_101` to `owner_102` and `stable_103` in the first run.
2. In the next run, the other signal's fanout to `request_sink_203` cuts the owner's transit at `(1,1)/JOINT33`.
3. The owner still holds the input at `(3,1)/LOCAL80`. The stable sibling still reaches its sink.
4. A pending fanout to `sibling_104` needs that same input from another cell slot.

## Checks

Fanouts must repair the owner before it can attach the sibling at the shared input.
The bypass runs from `(1,1)` through `(1,2)` to `(2,1)` and rejoins the retained route.
The control submits the owner before the sibling explicitly. Both runs must finish all five connections.
The tests check route completeness, fixed placements, node leases and Tile owner registrations.
The blocked control removes the bypass. The owner keeps its connected prefix and releases its Grounding.
The stable sibling keeps its original route. Moving reports the first blocked connection.

## Run

`ctest --test-dir build -R '^fpga.fanout_shared_input_repair' --output-on-failure`

## History

Example 1 first exposed a pending owner whose sibling needed the same input before its repair ran.
The private-Grounding cases later exercised a different incoming DST feeding the retained terminal JOINT.
The blocked control now checks the owner's two surviving fragments after the failed fanout.
