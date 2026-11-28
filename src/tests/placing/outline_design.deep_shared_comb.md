# placing.outline_design.deep_shared_comb

Check that Outline discovers a shared logic edge at the deepest point of a
dependency walk. Outline uses these edges when it pulls connected bunches
together during global spreading.

## Fixture

Create an 80,000-cell path inside one bunch.
Connect its first cell to a logic cell owned by a separate bunch.
Start the walk at the output of the long path.
All intermediate links are internal to the sink bunch.

## Execution

Run shared logic link discovery with the normal process stack limit.
Visit each cell through its actual driver connection.
Resume each parent after visiting its driver, in the usual DFS order.

## Checks

The sink has exactly one cross-bunch shared logic connection.
It identifies the owner of the logic cell at the far end of the path.

## History

The 100k spider mesh overflowed the stack in this graph walk after package
pin assignment was repaired. The test isolates the walk from the later
spreading stages and checks its result, including the leaf connection.
