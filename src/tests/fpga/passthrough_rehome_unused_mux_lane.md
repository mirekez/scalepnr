# Passthrough rehome beside an unused mux input

CTest name `fpga.passthrough_rehome_unused_mux_lane`.

## Purpose

Moving destinations can relocate a LUT that uses a generated source MUXF7 as its Takeoff endpoint.
The LUT and its generated endpoint have to move together and retain their dedicated data connection.
The generated mux has one modeled input.
A neighboring LUT can use the lane leading to the mux's unused input for an independent signal.
The active mux input, output mapping, and other packed resources still have to be compatible.

## Setup

Create two resource Tiles with two LUT positions and one MUXF7 position.
Give MUXF7 separate dedicated links from both LUT positions.
Place the source LUT on the first Tile and connect it to a register.
Use endpoint preparation to create the source MUXF7 and connect its I1 input to the LUT.
Fill the destination Tile's I0 lane with a separate LUT.
Detach the source cluster and place the source LUT on its I1 lane on the destination Tile.

## Acceptance

Rehome the original source MUXF7 by following its dedicated I1 input.
Keep the unrelated LUT in its own position and the register driven by the same adapter.
Place the unrelated LUT again after the mux to verify the check works in both orders.
Use the other passthrough CTests to cover unrelated cells competing for an active lane.

## History

Added after 5k Systolic FIR reported a source MUXF7 rehome failure during Moving destinations.
