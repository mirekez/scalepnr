# Passthrough rehome beside an unused mux input

CTest name `fpga.passthrough_rehome_unused_mux_lane`.

## Purpose

Moving destinations can relocate a LUT that uses a generated source MUXF7 as its Takeoff endpoint.
The LUT and its generated endpoint have to move together and retain their dedicated data connection.
A neighboring LUT can use the lane leading to the mux's unused input for an independent signal.

## Setup

Create two resource Tiles with two LUT positions and one MUXF7 position.
Place the source LUT on the first Tile and connect it to a register.
Use endpoint preparation to create the source MUXF7 and connect its I1 input to the LUT.
Fill the destination Tile's I0 lane with a separate LUT.
Try the LUT with the mux still on the old Tile, then with the mux detached on the wrong lane.
Then move the LUT to the I1 lane on the destination Tile.

## Acceptance

Rehome the original source MUXF7 by following its dedicated I1 input.
Keep the unrelated LUT in its own position and the register driven by the same adapter.
Place the unrelated LUT again after the mux to verify the check works in both orders.
Both rejected trials must preserve the I1 connection, endpoint identity and net count.

## History

5k Systolic FIR exposed the original unused lane rejection.
5k two-clock Stencil Mesh exposed a MUXF7 driving another MUXF7 during relocation.
