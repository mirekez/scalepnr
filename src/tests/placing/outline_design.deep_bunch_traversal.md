# placing.outline_design.deep_bunch_traversal

Check that Outline can find a package pin and apply attraction along a deep
bunch tree.
Large register networks can make a long tree during depth-first Estimate.
Their individual register-to-register timing paths can still be short.

## Fixture

Create 60,000 nested bunches and give the leaf a preassigned west-edge input.
Use a core register for the other bunches so they do not consume package pins.
The input occupies tile (0, 25) in the synthetic fixture.
Adjacent bunches start in different Outline regions so the pull propagates.

## Execution

Run the normal package assignment pass over the root list.
Pull the root toward the right side of the device.
Keep the usual process stack limit while visiting the tree.
Tear the fixture down from the leaf after the assertions.

## Checks

The leaf remains assigned to the same tile and becomes fixed in Outline.
The deepest movable bunch moves in the direction of the pull.
The root's core register remains physically unplaced.

## History

After Estimate could aggregate the 100k spider mesh, the same design failed
in Outline's package visit and later in bunch attraction. The package pass
now tracks the next sibling and attraction suspends frames on the heap.
