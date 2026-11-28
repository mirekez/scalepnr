# placing.estimate_design.deep_bunches

Check post-order aggregation through a deep register-bunch hierarchy.
Register boundaries keep each data cone short while Estimate can still
discover thousands of register-to-register steps in a single traversal.

## Fixture

Build a chain of 60,000 nested bunches using the usual Estimate data structure.
Give each bunch local combinational demand so aggregation preserves the chain.
Attach a small register fixture for each bunch's diagnostic cell reference.

## Execution

Run the aggregation method on the root with the normal process stack limit.
Each child must finish before its parent adds the child's subtree size.
The regression removes nodes from the leaf upward after the assertions.

## Checks

The root reports all 60,000 bunches in its subtree.
The root still owns one register and the leaf reports a subtree of one.
The ordinary Estimate regression also checks empty-chain merging and sorting.

## History

The 100k spider mesh exposed a stack overflow in aggregateRegs on all three
I/O layouts. Estimate had already discovered the graph using heap-backed
frames, but aggregation used a native stack frame for every bunch. This
fixture isolates that stage from the RTL importer and physical placement.
