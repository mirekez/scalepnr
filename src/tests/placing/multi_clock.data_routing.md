# multi_clock.data_routing

Route five physical data connections in a design with two clocks.
Include both a shared logic output and an asynchronous data crossing.
Keep dedicated clock pins outside the ordinary routing worklists.

## Fixture

Create a 12 × 12 mesh and place six cells at fixed test coordinates.
Each Crossbar has three lanes in each of four signed directions.
Each SRC and DST ID encodes the offset of its resolved physical jump.
This gives the angle-guided search the same geometry as the mesh.
The Crossbars use abstract numeric names and free routing resources.
Register fast and slow clock constraints and declare the groups asynchronous.

## Execution

Collect routing tasks starting at the three register data inputs.
Check that three tasks are Basic trunks and two are Fanout branches.
Run the Basic batch, then the shared-logic Fanout.
Route the asynchronous crossing in the production Fanout stage.
Any Moving fallback finishes inside the same call.

## Checks

Check the per-batch completions and the five installed route bindings.
Reject any ordinary route binding that targets a clock input.
No timing or routing allowance is increased to make the test pass.

## History

The initial fixture used consecutive node IDs for all four directions.
The IDs now encode geometry so the test exercises angle-guided data routing.
