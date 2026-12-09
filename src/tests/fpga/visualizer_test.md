# visualizer_test

`fpga.visualizer` checks the numeric Crossbar and route renderer.
It creates a small device with synthetic nodes and short physical routes.
Each check inspects pixels, drawing counters, or the saved PNG header.

The renderer puts LOCALs and JOINTs on distinct guides.
It places jump nodes along Tile edges based on physical jump directions.
Occupied and free nodes retain their dot colors over route lines.
The test exercises dense edge rows, captions, and Tile coordinate labels.

A highlighted route remains visible above an overlapping ordinary route.
The test also checks that an unresolved net can receive a failure label.
An already drawn highlighted label is kept once per view.

A resource Tile points to the Crossbar that owns its nodes.
The test checks node lookup and route continuity through that alias.
Resource Tiles without a Crossbar get a frame without fictitious nodes.
At the device edge, only in-grid Tiles are populated.
The saved image has a valid PNG header and the default 5×5 dimensions.

The route color case draws a trunk and a fanout that copies its jump.
The fanout leaves that jump through a different destination LOCAL.
The shared jump stays brown when the fanout is drawn afterward.
The extra connection from the branch point to the fanout LOCAL is red.
Sampling each segment catches both a recolored trunk and a missing suffix.

The regression started with Crossbar layout, route ordering, and PNG checks.
It later covered ownership aliases and failure labels.
The trunk and fanout check was added for the route color overlay.
