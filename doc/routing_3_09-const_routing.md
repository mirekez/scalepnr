## 3.9. Consts and VCC routing (test family 9)

    For tile-local Const routes, placement restoration retains the affected
    Crossbars and their Const peers.
    `pnr.moving_constant_alias` reproduces the erroneous unplaced-top task and
    requires exactly one physical task for an existing binding, for both values.
    `pnr.constants` verifies that both values actually route to completion across
    incremental runs; it does not merely check task discovery.
