# MAS: `main_mem`

| | |
|---|---|
| File(s) | `rtl/mem/main_mem.sv` |
| Testbench | `verif/unit/main_mem/` |
| Status | implemented, unit-verified |
| Version | 1.0 |

## 1. Purpose

`main_mem` is the shared main memory of the system. It holds one image with both code and data,
and it is organised as 128-bit lines (the cache line size). It has two independent ports:

* **Port A**: coherent data traffic from `bus_interconnect` (BUSRD fills, WB write-backs).
* **Port B**: instruction-cache refills from `ifetch_arb`.

In simulation, the latency of each access can be random, which shakes out timing assumptions in
the blocks that use it. On the FPGA it becomes a true dual-port block RAM with a latency of 1.

## 2. Features

| ID | Feature |
|---|---|
| F1 | Two independent line-wide (128-bit) ports with the same behaviour |
| F2 | Read and write of whole lines; a write returns an acknowledge |
| F3 | Request handshake `req.valid` / `ready`, response `rsp.valid` (one cycle) |
| F4 | Latency per access between `LAT_MIN` and `LAT_MAX` (random in simulation, `LAT_MIN` in synthesis) |
| F5 | With `LAT_MIN = LAT_MAX = 1`, fully pipelined: one request per cycle per port |
| F6 | Initial contents from `INIT_FILE` (`$readmemh`, one 128-bit line per text line) |
| F7 | Read-first collision rule: a read and a write to the same line in the same cycle (from either port) returns the old data |
| F8 | Simulation checks: line alignment, address in range, request stable while waiting |

## 3. Parameters

| Name | Default | Range | Description |
|---|---|---|---|
| `MEM_BYTES` | 65536 | power of 2, at least 16 | Size in bytes |
| `INIT_FILE` | `""` | path | Hex image, empty = no init (contents X in simulation) |
| `LAT_MIN` | 1 | 1 or more | Minimum latency in cycles |
| `LAT_MAX` | 1 | `LAT_MIN` or more | Maximum latency in cycles (simulation only) |

Derived: `LINES = MEM_BYTES / 16`, `IDX_W = log2(LINES)`.

## 4. Interface

| Port | Dir | Type | Description |
|---|---|---|---|
| `clk` | in | logic | Clock |
| `rst_n` | in | logic | Asynchronous active-low reset (control only, memory contents are kept) |
| `a_req_i` / `b_req_i` | in | `mem_req_t` | `valid`, `we`, `addr` (byte address, 16-byte aligned), `wdata` |
| `a_ready_o` / `b_ready_o` | out | logic | Port can accept a request this cycle |
| `a_rsp_o` / `b_rsp_o` | out | `mem_rsp_t` | `valid` (one cycle), `rdata` (read data; undefined for writes) |

Handshake: a request is accepted in a cycle where `req.valid && ready`. The requester holds
`req` stable until then. `rsp.valid` arrives exactly *L* cycles after the accept cycle, where
`LAT_MIN <= L <= LAT_MAX`. Responses on one port come back in order. The two ports are fully
independent.

Timing (`docs/mas/wave/main_mem.json`, WaveDrom):

```
L = 1 (FPGA, back-to-back)            L = 3 (simulation)
cycle      0  1  2  3                 cycle      0  1  2  3  4
req.valid  1  1  0  0                 req.valid  1  0  0  0  1
ready      1  1  1  1                 ready      1  0  0  1  1
access     A0 A1 .  .                 access     .  .  A0 .  .
rsp.valid  0  1  1  0                 rsp.valid  0  0  0  1  0
rsp.rdata     D0 D1                   rsp.rdata           D0
```

## 5. Micro-architecture

```
           +---------------------- main_mem ----------------------+
 a_req --->| port_a ctrl  --access A-->+------------------+       |
 a_ready<--| (IDLE/WAIT,               |  mem[LINES]      |       |
 a_rsp <---|  lat counter) <--rdata A--|  128-bit, TDP    |       |
           |                           |  read-first      |       |
 b_req --->| port_b ctrl  --access B-->|                  |       |
 b_ready<--| (same)       <--rdata B---+------------------+       |
 b_rsp <---|                                                      |
           +------------------------------------------------------+
```

* One storage array `mem[LINES]` of `line_t`, written and read by two "access" ports. The
  read is registered (`rsp.rdata` comes from a flip-flop), which is what lets Vivado map the
  array to true dual-port BRAM with `LAT_MIN = 1`.
* Each port has a small controller (generated twice from the same code).
* The **access cycle** is the cycle in which the array is read or written. The response is
  registered, so `rsp.valid` follows one cycle after the access cycle.

## 6. Control (per port)

| State | Condition | Next | Outputs / actions |
|---|---|---|---|
| IDLE | `!valid` | IDLE | `ready = 1` |
| IDLE | `valid`, picked latency L = 1 | IDLE | `ready = 1`, access now, `rsp.valid` next cycle |
| IDLE | `valid`, L > 1 | WAIT | `ready = 1`, latch request, `cnt = L - 1` |
| WAIT | `cnt > 1` | WAIT | `ready = 0`, `cnt--` |
| WAIT | `cnt == 1` | IDLE | `ready = 0`, access now, `rsp.valid` next cycle |

Latency is picked at the accept cycle: `$urandom_range(LAT_MAX, LAT_MIN)` in simulation,
`LAT_MIN` under `SYNTHESIS`. With L > 1 a port has at most one outstanding request.

## 7. Corner cases

| ID | Scenario | Behaviour |
|---|---|---|
| C1 | Port A writes and port B reads the same line in the same access cycle | B gets the old line (read-first) |
| C2 | Both ports write the same line in the same access cycle | Illegal (undefined in BRAM). Flagged by an assertion. In the system, port B never writes. |
| C3 | Read of a line never written and not in `INIT_FILE` | X in simulation |
| C4 | Unaligned or out-of-range address | Assertion error. In hardware the upper bits are ignored (wraps). |
| C5 | Reset while a request is waiting | The request is dropped, no response |

## 8. Assertions (simulation only, `ifndef SYNTHESIS`)

| ID | Property |
|---|---|
| A1 | `req.addr` is 16-byte aligned when `req.valid` |
| A2 | `req.addr < MEM_BYTES` when `req.valid` |
| A3 | No same-line write on both ports in the same access cycle |
| A4 | Parameters: `LAT_MIN >= 1`, `LAT_MAX >= LAT_MIN`, `MEM_BYTES` power of 2 (elaboration) |

The master-side rule "request stable until accepted" is checked by the testbench monitors.

## 9. Verification plan

| Feature / case | Test | Coverage item |
|---|---|---|
| F2, F3 | `test_directed_rw`: write then read on each port | read and write on each port |
| F1, C1 | `test_cross_port`: write A, read B; same-cycle A write + B read | same-line A-write/B-read in one access cycle |
| F5 | `test_back_to_back` (L = 1 build): requests every cycle, check throughput | back-to-back accepts |
| F4 | `test_random` (L = 1..5 build): latency observed for every value | each latency value seen |
| F6 | `test_init_file`: every line matches the image written by the test runner | n/a |
| F2, F3, F4, C1 | `test_random`: both ports, random gaps, port A random R/W, port B reads, reference model | all of the above |
| C5 | `test_reset_mid_request` | reset while waiting |

Builds (from `test_main_mem.py`): `lat1` (L = 1, with `INIT_FILE`) and `lat1to5` (random 1..5).

## 10. Implementation results

To be filled from `fpga/scripts/synth_block.tcl main_mem` on `xc7z020clg400-1`. Expected for
64 KiB: about 16 BRAM36 (128 bits x 4096 lines), a few tens of LUTs and FFs.

## 11. Decisions

* D1: Line-wide (128-bit) ports, no byte enables. All users move whole lines.
* D2: Read-first collision rule (C1). It is the natural BRAM behaviour and it gives the bus a
  simple ordering rule.
* D3: Random latency lives inside the memory model, not in a separate delay block, so every
  test of any block that uses `main_mem` gets it for free.
