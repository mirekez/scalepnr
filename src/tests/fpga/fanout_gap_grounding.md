# fanout_gap_grounding

Check Grounding at the end of retained GAPs and protect a foreign terminal owner.

## Fixture

- The captured route contains three GAPs and a mapped input LOCAL85.
- Independent routes occupy the choices around the first GAP.
- Two live siblings also share the disputed terminal transit.
- The positive control adds free arcs at all three exact GAPs.
- Its final hop reaches DST67 and the original input LOCAL.

## Checks

- The raw repair fails after restoring the driver DST and exposing the retained sink SRC.
- Check the exact normalized binding and all foreign routes and leases.
- With preemption enabled, a managed failure retains the source prefix and releases the failed suffix.
- The caller receives only the failed load in its ordinary stage queue.
- The occupied terminal owners survive direct and two-JOINT controls.
- The positive control uses the free terminal DST and completes all GAPs.
- Audit the independent routes and all terminal leases.

## Run

`ctest --test-dir build -R '^fpga.fanout_gap_grounding$' --output-on-failure`

## History

Replaced driver-restart expectations with free exact GAP completion.
Connectivity and names are vendor-agnostic.
