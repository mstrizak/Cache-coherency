# Development Flow

Status: draft v0.1 (2026-12-02). Companion to [plan.md](plan.md) and [interfaces.md](interfaces.md).

Every block goes through the same loop. A block only moves to the next step when the
previous step's **exit criteria** are met, and every pass through the loop records its
numbers in the block's metrics table, so we can see progress (or regressions) from one
iteration to the next.

```
   +--------------------------------------------------------------------------+
   |                                                                          |
   v                                                                          |
 1. MAS  -->  2. Diagrams  -->  3. RTL  -->  4. Unit TB  -->  5. Synth + metrics
 (spec)       (block, FSM,      (lint      (tests, SVA,       (LUT/FF/BRAM,
              timing)           clean)     coverage)          Fmax, perf)
                                                                    |
                                                                    v
                                     7. Integrate  <--  6. Review (PR + checklist)
                                     (subsystem/system      |
                                      regression, FPGA)     +-- changes needed --> back to 1, 3 or 4
```

Spec bugs go back to step 1. RTL bugs go back to step 3. Missing tests go back to step 4.
The MAS is updated in the same PR as the RTL change, so the documents never drift from the code.

---

## Step 1: Micro-architecture spec (MAS)

* Write `docs/mas/<block>.md` from [templates/mas_template.md](templates/mas_template.md).
* Required content: purpose, features, parameters, the interface table (copied from
  `interfaces.md` and refined), internal structure, FSMs with state tables, corner cases and
  races, the assertions the block must satisfy, and the **verification plan** for the block
  (feature, test, coverage item).
* **Exit:** the MAS is reviewed in a small PR *before* any RTL. Open questions are resolved or
  written down in `docs/decisions.md`.

## Step 2: Diagrams

* Block diagram and FSM diagrams in Mermaid (rendered by GitHub) or draw.io/Graphviz, kept as
  source files next to the MAS (`docs/mas/img/`).
* Timing diagrams for every handshake in WaveDrom JSON (`docs/mas/wave/*.json`), rendered to SVG.
* **Exit:** every state, transition and handshake in the MAS has a picture. A reviewer can
  understand the block without reading RTL.

## Step 3: RTL

* SystemVerilog, following the skeleton in `rtl/` (ports are fixed by `interfaces.md`; changing
  a port means updating the interfaces doc in the same PR).
* Coding rules: `always_ff` / `always_comb` only, no latches, enums for FSM states, no
  initialised variables inside `always_comb`, one clock, async active-low reset, every output
  driven in every state, and no tri-states.
* **Exit:** `make lint` (Verilator `-Wall`) is clean, and Vivado synthesis of the block
  completes with no latches and no multi-driven nets.

## Step 4: Unit testbench

* cocotb + Verilator in `verif/unit/<block>/` (structure below). Each test maps to a line in
  the MAS verification plan.
* Three ingredients per block:
  1. **Directed tests**, one per feature and per corner case in the MAS.
  2. **Constrained-random tests** with a Python reference model and a scoreboard.
  3. **SVA** for the protocol rules and invariants (bound into the block, so they also run in
     subsystem and system simulation).
* Functional coverage with `cocotb-coverage` (or SV covergroups in a commercial simulator), plus
  Verilator line/toggle coverage.
* **Exit:** all tests pass with at least 3 random seeds, functional coverage is 100% (or each
  hole is justified in the MAS), and line coverage is at least 95%.

## Step 5: Synthesis and metrics

* Out-of-context synthesis on the target part `xc7z020clg400-1`
  (`fpga/scripts/synth_block.tcl <block>`).
* Record in `docs/metrics.md`, one row per iteration: date, commit, LUT, FF, BRAM, DSP,
  worst negative slack at the target clock, estimated Fmax, test count, coverage, and bugs found
  since the last row.
* **Exit:** timing met at the target clock (start at 50 MHz, push to 100 MHz later).

## Step 6: Review

* One PR per block step. The PR uses `.github/pull_request_template.md`, and the reviewer goes
  through [templates/review_checklist.md](templates/review_checklist.md).
* CI must be green (lint and unit tests).
* **Exit:** approved by the reviewer, with every comment resolved or moved to an issue.

## Step 7: Integration

* Merge the block into the subsystem (for example D-cache + bus + memory) and then into
  `dragon_top`.
* Run the subsystem regression (random coherence traffic with the golden model) and the system
  regression (litmus tests, parallel programs).
* Run the system on the FPGA once the system level exists (section "FPGA flow").
* **Exit:** no regression in any earlier test, and the system metrics are updated.

---

## Block order

| Order | Block | Depends on | Comment |
|---|---|---|---|
| 1 | `dragon_pkg` | none | Already drafted |
| 2 | `main_mem` | pkg | Needed by everything else |
| 3 | `TOP_RISCV` changes (hart ID, data handshake) | none | VHDL |
| 4 | `icache` fixes, then `core_tile` with a non-coherent D-cache | 2, 3 | Single-core baseline, stage 1 of the plan |
| 5 | `bus_arbiter`, `bus_interconnect` (BUSRD + WB only) | 1, 2 | Stage 2 |
| 6 | `dc_tag_state_array`, `dc_data_array`, `dc_plru` | 1 | Simple storage blocks, good for getting the flow running |
| 7 | `dc_snoop_ctrl`, `dc_proc_ctrl`, `dcache_dragon` | 5, 6 | Stage 3, the core of the project |
| 8 | `ifetch_arb`, `sim_ctrl`, `dragon_top` | all | Stage 4 |
| 9 | FPGA top + bring-up | 8 | Stage 4/5 |

---

## Repository layout for the flow

```
docs/
  plan.md  interfaces.md  flow.md  decisions.md  metrics.md
  mas/<block>.md   mas/img/   mas/wave/
  templates/mas_template.md   templates/review_checklist.md
rtl/      (as in interfaces.md)
verif/
  lint/                 Verilator file list + waivers
  unit/<block>/         cocotb tests per block (test_<block>.py, Makefile, model.py)
  subsys/coherence/     N D-caches + bus + memory, CPU BFMs, golden model
  system/               dragon_top + programs
  common/               shared Python: BFMs, scoreboard, Dragon reference model, coverage
sw/
  common/  (crt0.S, linker script, tohost/putchar helpers)
  tests/   (litmus/, parallel/, benchmarks/)
fpga/
  constraints/z7020.xdc
  scripts/  synth_block.tcl  build.tcl  program.tcl
  top/fpga_top.sv
.github/
  workflows/ci.yml   pull_request_template.md
```

---

## Performance numbers

Two kinds of numbers, both tracked in `docs/metrics.md`.

**Implementation metrics** (per block, step 5): LUT, FF, BRAM, Fmax.

**System performance metrics** (from stage 4 on), collected by hardware performance counters
read through `sim_ctrl` MMIO, so they work the same in simulation and on the FPGA:

| Counter | Per | Why |
|---|---|---|
| cycles, retired instructions (IPC) | core | Overall speed |
| D-cache hits, misses, write-backs | core | Cache efficiency |
| BUSRD, BUSUPD, WB, Flush counts | bus | Coherence traffic, the main Dragon cost |
| Bus busy cycles, arbitration wait cycles | bus, core | Contention |
| Average miss latency | core | Memory and bus latency |

Workloads (`sw/tests/benchmarks/`): parallel array sum, producer/consumer ring buffer, shared
counter with a Peterson lock, matrix multiply, and a false-sharing stress test. Each is run
with 1, 2 and 4 cores. Later the same workloads run on a MESI variant for a Dragon vs.
invalidate comparison. A small Python script turns the counter dumps into CSV and plots.

---

## CI

`.github/workflows/ci.yml` runs on every push and PR:

1. `lint`: Verilator `-Wall` on `verif/lint/files.f` (already set up).
2. `unit`: cocotb unit tests for every block that has them (added as blocks get testbenches).
3. Later: a nightly job for the long random regressions.

Vivado synthesis and FPGA builds run locally, since Vivado cannot run on GitHub's free runners.
Their results are recorded in `docs/metrics.md`.

---

## FPGA flow (Zynq-7020 board)

Target part: `xc7z020clg400-1`. This part is used by the Zybo Z7-20 and PYNQ-Z2 boards. Note that
`rtl/RV32IM/tcl/make.tcl` currently targets `xc7z010`, so it will need updating. The design is
**PL only** at first, with no dependence on the ARM cores, so it stays simple and portable.

`fpga/top/fpga_top.sv` is a thin wrapper around `dragon_top`:

* the board clock goes into an MMCM, which generates the system clock (start at 50 MHz);
* a reset button feeds a reset synchroniser;
* `main_mem` is BRAM, initialised from the program `.hex` at bitstream build time. The 7020
  has 4.9 Mbit of BRAM, enough for 128 to 256 KiB of memory;
* `sim_ctrl` PUTCHAR drives a small UART transmitter on a Pmod pin (with a USB-UART Pmod), or
  the PS UART if we later add the PS;
* TOHOST pass/fail per core drives the board LEDs;
* an ILA (Integrated Logic Analyzer) sits on the bus signals and per-core state for debugging.

Bring-up order:

1. One core running "hello" over UART, with LEDs showing pass/fail.
2. Two cores, each printing its hart ID.
3. The litmus tests and parallel programs from simulation, run on hardware for millions of
   iterations (far more than simulation can do; this is where rare races show up).
4. The benchmarks with performance counters, compared against the simulation numbers.

Later options: load programs over JTAG (JTAG-to-AXI) or through the PS, so a new bitstream is
not needed for every program.

---

## How Claude fits into the loop

For each block, the same loop can be run with Claude in this project:

1. Claude drafts the MAS and diagrams. You review and correct them.
2. Claude writes the RTL and unit testbench and runs lint and tests in CI.
3. Claude reviews the PR against the checklist (for example with the `/code-review` command),
   and you do the final review.
4. You run Vivado synthesis and the FPGA build locally and paste the reports. Claude updates
   `docs/metrics.md` and proposes timing or area fixes.
