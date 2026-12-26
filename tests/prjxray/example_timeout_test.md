# Example runner timeouts

Run the real build_example.sh with temporary executables.
The fixture records every invocation of the external timeout tool.
It runs without an installed synthesis tool or a device database.
The router stub reports its routing stage limit and exits with status 37.

## Default behavior

The runner queries Yosys capabilities and then runs synthesis.
It calls example_constraints.py before launching scalepnr.
Each of these three preparation commands gets 600 seconds.
The external timeout for the whole PnR process defaults to zero.
Each routing stage gets a separate 1,200 second limit.
The simulated failure must reach the caller with the original status.
The runner must stop before bitstream preparation and produce no bitstream.

## Overrides

The second run sets the preparation timeout to 12 seconds.
It gives the whole PnR process 2,400 seconds.
The router itself must still see 17 seconds per stage.
A negative whole-process timeout must exit before invoking any tool.
The command trace checks the tool names, order and time limits.

## History

The original runner checked bitstream dependencies before synthesis.
That check now follows routing and never runs after a PnR failure.
The default routing stage limit doubled in 5843dc29.
The regression now checks the commands that actually precede the failure
and compares the full routing budget line for each run.
