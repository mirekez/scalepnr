# backward_typed_ingress

Find a free physical arrival behind a longer typed terminal chain.
Use terminal chains made of JOINTs and resolved cross-Tile LOCALs.
Start at the sink input and trace backwards to a source takeoff.
The three-JOINT fixture includes optional shared-tail compact alternatives.
One compact alternative has no physical predecessor and another is occupied.

## Required checks

The free three-JOINT route keeps the source jump and each typed terminal arc.
The blocked JOINT, occupied input pin and cancelled attempts must fail.
Those attempts must never report a free terminal ingress.
A disconnected compact entry cannot be counted as a physical arrival.
The shared-tail rejection retains the typed diagnostic suffix.
The long LOCAL chain follows exact predecessor coordinates to the source.
The trace logs numeric node kinds and tries the nearer predecessor in its target direction first.
A busy relay can be bypassed by an independent physical LOCAL connection.
Other blocked or cancelled variants cannot report a free terminal ingress.
The accepted long path preserves each typed cross-Tile LOCAL link.
All variants preserve their live resource and input pin leases.

## Scope

The test exercises Docking's ingress selection and the reverse Tile trace.
Connectivity and names are numeric and vendor-agnostic.

## History

Added the physical ingress check for compact candidates alongside typed ones.
