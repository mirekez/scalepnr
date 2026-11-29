# backward_typed_ingress

Find a free physical arrival behind a longer typed terminal chain.
Use terminal chains made of JOINTs and LOCALs in the sink Crossbar.
Start at the sink input and trace backwards to a source takeoff.
The three-JOINT fixture includes optional shared-tail compact alternatives.
One compact alternative has no physical predecessor and another is occupied.

## Required checks

The free three-JOINT route keeps the source jump and each typed terminal arc.
The blocked JOINT, occupied input pin and cancelled attempts must fail.
Those attempts must never report a free terminal ingress.
A disconnected compact entry cannot be counted as a physical arrival.
The shared-tail rejection retains the typed diagnostic suffix.
The long LOCAL chain connects the exact landing DST to the mapped input.
The diagnostic trace writes each typed node kind as a number.
A busy LOCAL can be bypassed through an independent LOCAL relay.
Other blocked or cancelled variants cannot report a free terminal ingress.
A physical LOCAL link from another Tile cannot finish a Moving endpoint.
All variants preserve their live resource and input pin leases.

## Scope

The test exercises Docking's ingress selection and the reverse Tile trace.
Connectivity and names are numeric and vendor-agnostic.

## History

Added same-Tile LOCAL chain, busy relay and cross-Tile rejection controls.
