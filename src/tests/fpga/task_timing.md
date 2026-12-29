# fpga.task_timing

## Purpose

Check that route timing follows the same net selection as the routing log.

## Setup

Select three signal names before constructing the first timing scope.
Use both semicolon and newline separators and include an empty entry.
Capture the output in memory so the test can inspect the actual records.

## Checks

An unrelated signal must leave the active timing scope empty.
Change the caller’s route name while timing and check that the end record keeps its original name.
A nested input has a different name and inherits the active parent.
Ending that input must make the outer task current again.
Ending the outer task must clear the active timing scope.
A separate signal selected after the newline must start a new record.
Both tasks and the nested input must emit exactly six lines in total.
Check the parent ID, target coordinates, expanded states and cache flag.
Check that the output also reports exclusive time.

## History

Example 1 used several filters to compare slow moves in chunk 4.
Search diagnostics matched individual names, but task timing used the entire
list as one substring and lost the timing breakdown for all selected nets.
Moving could swap out a task and leave its timing record reading a freed name.
