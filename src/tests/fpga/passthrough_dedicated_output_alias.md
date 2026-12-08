# Dedicated mux predecessor with a shared output mapping

## Purpose

A generated target helper feeds a mux through a dedicated element link.
Its mapped fabric output can share a LOCAL number with a placed register.
Endpoint preparation must pack the helper in the required mux lane while
the register keeps its ordinary fabric output.

## Fixture

One Crossbar maps the register output and the LUT1 output to LOCAL164.
The register drives an external load.
A free LUT1 lane connects to the mux data input through a dedicated link.
A local Const root reaches the input of that lane.

## Checks

Try placing an ordinary fabric-driven LUT1 at the free lane.
Require a packing rejection while the register owns that output mapping.
Prepare the constant endpoint at the mux's dedicated data input.
Require the generated LUT1 to occupy its dedicated lane and feed the mux
over a void net.
Check that the unrelated register remains at its original position.

## History

Added after incremental placement prepared a constant-fed mux next to a
previously routed register. The generated LUT1 was left unplaced because
packing checked its unused Crossbar output.
