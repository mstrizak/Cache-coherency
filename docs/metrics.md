# Metrics

One row per block iteration (docs/flow.md, step 5). Synthesis numbers come from
`fpga/scripts/synth_block.tcl` on `xc7z020clg400-1`, out of context.

## Verification

| Date | Block | Commit | Builds x seeds | Tests | Functional coverage | Bugs found (RTL / TB) | Injected bugs caught |
|---|---|---|---|---|---|---|---|
| 2026-12-02 | main_mem | (this PR) | 3 x 3 | 8 per run, 9 runs | 100% of planned bins | 0 / 2 | 4 of 5 (see note) |

Note for main_mem: the injected bugs were a latency off by one, port B reading port A's
index, `ready` stuck high, and a write-first forward across ports; all four were caught. A
blocking write in the port A process was not caught, because Verilator happens to run the
port B process first, so read-first still holds in this simulator. The two TB bugs were a
monitor that missed accepts in the first cycle after reset, and a missing timeout, which made a
hung DUT hang the test.

## Implementation (xc7z020clg400-1)

| Date | Block | Config | Clock | WNS | LUT | FF | BRAM36 | DSP |
|---|---|---|---|---|---|---|---|---|
| | main_mem | 64 KiB, LAT 1 | 10 ns | to run | | | | |
