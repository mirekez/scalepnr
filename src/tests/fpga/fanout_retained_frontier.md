# fanout_retained_frontier

Close the captured retained GAP through a bypass that joins its exact DSTs.

## Fixture

- Load the captured numeric connectivity and the recorded 39 fragments.
- The binding starts at (82,162)/LOCAL142.
- Its GAP runs from (58,121)/DST3538 to (54,115)/DST3538.
- The sink remains at (58,89)/LOCAL84 on the retained island.
- Add one synthetic positive-control departure between the GAP boundaries.

## Checks

- Give the fixture a fixed state budget and a 200-hop bound.
- Repair must select the added departure and remove the GAP.
- Both physical endpoints remain where the fixture placed them.
- Check the completed binding and its registered leases.
- Unroute the binding and audit the released resources.
- The separate capacity test retains the original captured frontier.

## Run

`ctest --test-dir build -R '^fpga.fanout_retained_frontier$' --output-on-failure`

## History

The positive control now exercises actual retained-boundary connectivity.

Connectivity and names are vendor-agnostic.
