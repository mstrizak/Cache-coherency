# Block Interfaces and System Connections

Status: draft v0.1 (2026-12-02). Companion to [plan.md](plan.md).

This document defines **every block** to be implemented: what it does, its ports, and how it
connects to the others. Each block already exists as a SystemVerilog skeleton in `rtl/` with
exactly these ports (bodies are `TODO`). The skeletons lint clean with Verilator 5
(`-Wall`) for N = 2 and N = 4 cores:

```
verilator --lint-only -Wall --top-module dragon_top -f verif/lint/files.f
```

(`verif/lint/TOP_RISCV_stub.sv` stands in for the VHDL core during lint.)

---

## 1. Block list

| Block | File | Stage | Role in one sentence |
|---|---|---|---|
| `dragon_pkg` | `rtl/pkg/dragon_pkg.sv` | 0 | Shared parameters, Dragon states, bus commands and all channel structs. |
| `TOP_RISCV` (modified) | `rtl/RV32IM/TOP_RISCV.vhd` | 1 | Existing 5-stage RV32IM core, plus hart ID and a data-memory handshake so it can stall on cache misses. |
| `icache` (existing) | `rtl/icache/icache.sv` | 1 | Private, read-only, non-coherent instruction cache. Ports unchanged. |
| `dcache_dragon` | `rtl/cache/dcache_dragon.sv` | 3 | Private L1 data cache with the Dragon protocol (structural top of the five blocks below). |
| `dc_proc_ctrl` | `rtl/cache/dc_proc_ctrl.sv` | 3 | Processor-side FSM: hits, misses, BusUpd on shared writes, write-backs, fill and replay. |
| `dc_snoop_ctrl` | `rtl/cache/dc_snoop_ctrl.sv` | 3 | Snoop side: answers Shared/Owner, Flushes owned lines, applies BusUpd words, changes state. |
| `dc_tag_state_array` | `rtl/cache/dc_tag_state_array.sv` | 3 | Tags and coherence state in flip-flops, with separate processor and snoop read ports. |
| `dc_data_array` | `rtl/cache/dc_data_array.sv` | 3 | Line storage, true dual-port RAM with byte enables (port A processor, port B snoop). |
| `dc_plru` | `rtl/cache/dc_plru.sv` | 3 | Tree pseudo-LRU victim selection. |
| `core_tile` | `rtl/tile/core_tile.sv` | 1/4 | One core + I-cache + Dragon D-cache + cacheable/MMIO address decode. **Wiring done.** |
| `bus_arbiter` | `rtl/bus/bus_arbiter.sv` | 2 | Round-robin, one-hot grant held for a whole transaction (atomic bus). |
| `bus_interconnect` | `rtl/bus/bus_interconnect.sv` | 2/3 | The coherent bus: sequences ARB, REQ, SNOOP, DATA, DONE; ORs Shared/Owner; picks owner or memory as data source. |
| `ifetch_arb` | `rtl/mem/ifetch_arb.sv` | 4 | Shares main memory port B between the N I-cache refill ports. |
| `main_mem` | `rtl/mem/main_mem.sv` | 1 | Dual-port line-wide memory with one image (code + data) and random latency in simulation. |
| `sim_ctrl` | `rtl/sim/sim_ctrl.sv` | 4 | Uncached MMIO: per-hart TOHOST (pass/fail), PUTCHAR, CYCLE counter. |
| `dragon_top` | `rtl/top/dragon_top.sv` | 4 | N tiles + bus + memory + sim_ctrl. **Wiring done.** |

Note on the plan: the "memory controller" from plan.md is folded into `bus_interconnect`, because
on an atomic bus its only coherence job is "do not answer a BusRd when an owner exists". A
separate adapter can be added later if memory moves to AXI/DDR on the FPGA.

---

## 2. System block diagram

```
                     +------------------------------- dragon_top -------------------------------+
                     |                                                                          |
                     |  +---------------- core_tile[i] (i = 0..N-1) -----------------+          |
                     |  |                                                            |          |
                     |  |  +-----------+  instr port   +--------+  refill  ---------------+     |
                     |  |  | TOP_RISCV |-------------->| icache |-------------------------|--+  |
                     |  |  |  (VHDL)   |               +--------+                    |    |  |  |
                     |  |  |           |  data port   +----------+                   |    |  |  |
                     |  |  |           |------------->| decode   |-- MMIO --------------+ |  |  |
                     |  |  +-----------+              | addr >=  |                   |  | |  |  |
                     |  |                             | F000_0000|                   |  | |  |  |
                     |  |                             +----+-----+                   |  | |  |  |
                     |  |                                  | cacheable              |  | |  |  |
                     |  |                          +-------v--------+              |  | |  |  |
                     |  |                          | dcache_dragon  |              |  | |  |  |
                     |  |                          +--+---------^---+              |  | |  |  |
                     |  +-----------------------------|---------|------------------+  | |  |  |
                     |          arb_req/bus_req       |         | snp_req              | |  |  |
                     |          bus_rsp, arb_gnt      |         | snp_rsp, flush       | |  |  |
                     |                         +------v---------+-------+              | |  |  |
                     |                         |   bus_interconnect     |              | |  |  |
                     |                         |   (+ bus_arbiter)      |              | |  |  |
                     |                         +-----------+------------+              | |  |  |
                     |                                     | port A (data, coherent)   | |  |  |
                     |  +-----------+                +-----v------+    port B    +-----v-v--+  |
                     |  | sim_ctrl  |<---- MMIO -----|            |<-------------| ifetch_arb|  |
                     |  | TOHOST,   |                |  main_mem  |              +-----------+  |
                     |  | PUTCHAR   |                | code+data  |                             |
                     |  +-----------+                +------------+                             |
                     +--------------------------------------------------------------------------+
```

Mermaid version (renders on GitHub):

```mermaid
flowchart LR
  subgraph tile["core_tile[i]"]
    core["TOP_RISCV (VHDL)"] -->|instr| ic[icache]
    core -->|data| dec{addr >= MMIO_BASE?}
    dec -->|no| dc[dcache_dragon]
  end
  dec -->|yes| sim[sim_ctrl]
  dc -->|arb_req, bus_req| bus[bus_interconnect + bus_arbiter]
  bus -->|arb_gnt, bus_rsp| dc
  bus -->|snp_req| dc
  dc -->|snp_rsp, flush| bus
  bus -->|port A| mem[main_mem]
  ic -->|refill| ifa[ifetch_arb]
  ifa -->|port B| mem
```

### Inside `dcache_dragon`

```
 CPU port ---> +--------------+  port P (rd/wr)   +--------------------+  port S (rd/wr) +---------------+ <--- snp_req
               | dc_proc_ctrl |------------------>| dc_tag_state_array |<----------------| dc_snoop_ctrl | ---> snp_rsp
 bus master <->|              |                   +--------------------+                 |               | ---> flush
               |              |  port A           +--------------------+  port B         |               |
               |              |------------------>|   dc_data_array    |<----------------|               |
               |              |                   +--------------------+                 |               |
               |              |<-------------------- snp_busy ---------------------------|               |
               |              |---> dc_plru       (snoop has priority; proc retries)     +---------------+
               +--------------+
```

---

## 3. Shared types (`dragon_pkg`)

| Name | Definition | Notes |
|---|---|---|
| `XLEN`, `ADDR_W` | 32, 32 | |
| `LINE_BYTES`, `LINE_BITS` | 16, 128 | Whole line moves in one bus beat |
| `MMIO_BASE` | `32'hF000_0000` | Addresses at or above this are uncached |
| `addr_t`, `word_t`, `be_t`, `line_t`, `core_id_t` | 32, 32, 4, 128, 3 bits | |
| `coh_state_e` | `ST_I, ST_E, ST_SC, ST_SM, ST_M` | `ST_I` = way empty |
| `bus_cmd_e` | `CMD_BUSRD, CMD_BUSUPD, CMD_WB` | |
| `bus_req_t` | `cmd, addr, upd_data, upd_be, wb_data` | Master to bus, valid while granted |
| `bus_rsp_t` | `done, shared, data` | Bus to master |
| `snoop_req_t` | `valid, cmd, addr, upd_data, upd_be, src` | Bus to snoopers (never to the requester) |
| `snoop_rsp_t` | `shared, owner` | Valid exactly `SNOOP_LAT` = 1 cycle after `snoop_req.valid` |
| `flush_t` | `valid, data` | Owner's line, variable latency |
| `mem_req_t` / `mem_rsp_t` | `valid, we, addr, wdata` / `valid, rdata` | valid/ready request, in-order response |

---

## 4. Handshake rules (apply everywhere)

1. **CPU-style ports** (core to D-cache, core to MMIO): `req` is held high with stable
   address/data until a one-cycle `ack`. Load data is valid in the `ack` cycle. One request at a
   time.
2. **Bus arbitration**: `arb_req` is held until `arb_gnt`. `arb_gnt` stays high until the
   transaction's `bus_rsp.done`. While granted, the master drives `bus_req` stable.
3. **Snoop**: `snp_req.valid` is a one-cycle pulse. Every cache answers `snp_rsp` exactly one
   cycle later (fixed latency, guaranteed because tags are in flip-flops and the snoop side has
   priority). An owner then drives `flush.valid` + data when its data-array read is done.
4. **Memory ports**: `req.valid` held until `ready`; then `rsp.valid` arrives after the memory
   latency. Writes also get a `rsp.valid` acknowledge.
5. All blocks: single clock `clk`, asynchronous active-low reset `rst_n`.

---

## 5. Per-block interfaces

### 5.1 `TOP_RISCV` changes (VHDL core)

The core today has no way to wait for data memory. Changes:

| Port | Dir | Width | Status | Description |
|---|---|---|---|---|
| `clk`, `reset` | in | 1 | existing | `reset` is active low |
| `hart_id_i` | in | 32 | **new** | Value of the `mhartid` CSR (add CSR 0xF14 to `csr.vhd`) |
| `instr_mem_address_o` | out | 32 | existing | PC |
| `instr_mem_read_i` | in | 32 | existing | Instruction |
| `instr_mem_req_o` | out | 1 | existing | Fetch request |
| `instr_mem_valid_i` | in | 1 | existing | Instruction valid (I-cache hit) |
| `data_mem_address_o` | out | 32 | existing | Byte address |
| `data_mem_write_o` | out | 32 | existing | Store data |
| `data_mem_we_o` | out | 4 | existing | Byte write enables (non-zero = store) |
| `data_mem_re_o` | out | 1 | **new** | Load request (from `mem_to_reg` in MEM stage) |
| `data_mem_ack_i` | in | 1 | **new** | Access done. While `(re or we) and not ack`, the whole pipeline stalls (ORed into the `stall_i` path of `hazard_unit`). `data_mem_read_i` is valid in the ack cycle and must be registered into MEM/WB then. |
| `data_mem_read_i` | in | 32 | existing | Load data |

### 5.2 `core_tile`

| Port | Dir | Type | Connects to | Description |
|---|---|---|---|---|
| `clk`, `rst_n` | in | logic | top | |
| `hart_id_i` | in | `core_id_t` | top (constant `i`) | Core number |
| `ic_req_o`, `ic_addr_o` | out | logic, `addr_t` | `ifetch_arb` | I-cache refill request (held until valid) |
| `ic_valid_i`, `ic_line_i` | in | logic, `line_t` | `ifetch_arb` | Refill data |
| `arb_req_o`, `arb_gnt_i` | out/in | logic | `bus_interconnect` | D-cache bus arbitration |
| `bus_req_o`, `bus_rsp_i` | out/in | `bus_req_t`/`bus_rsp_t` | `bus_interconnect` | D-cache bus transaction |
| `snp_req_i`, `snp_rsp_o`, `flush_o` | in/out/out | snoop types | `bus_interconnect` | D-cache snoop port |
| `mmio_req_o`, `mmio_we_o`, `mmio_be_o`, `mmio_addr_o`, `mmio_wdata_o` | out | | `sim_ctrl` | Uncached access (address >= `MMIO_BASE`) |
| `mmio_ack_i`, `mmio_rdata_i` | in | | `sim_ctrl` | |
| `dbg_addr_i`, `dbg_hit_o`, `dbg_state_o`, `dbg_line_o` | in/out | | testbench | Peek at the D-cache state for one address |

Internal decode: `req = re | (|we)`; cacheable requests go to `dcache_dragon`, MMIO to
`mmio_*`; `ack` and `rdata` are muxed back. For loads, `be = 4'hF`.

### 5.3 `icache` (existing, unchanged ports)

| Port | Dir | Width | Description |
|---|---|---|---|
| `cpu_req_i`, `cpu_addr_i` | in | 1, 32 | Fetch request from core |
| `cpu_inst_o`, `cpu_valid_o` | out | 32, 1 | Instruction, valid on hit |
| `mem_req_o`, `mem_addr_o` | out | 1, 32 | Line refill request, held until `mem_valid_i` |
| `mem_valid_i`, `mem_inst_i` | in | 1, 128 | Refill line |

Fixes before reuse (plan.md section 3): register the miss address, use non-blocking assignment
for `replace_way`, fix the width warnings Verilator reports at lines 94 and 98.

### 5.4 `dcache_dragon`

Parameters: `SIZE_BYTES` = 2048, `WAYS` = 4 (gives 32 sets and a 23-bit tag).

| Port | Dir | Type | Description |
|---|---|---|---|
| `clk`, `rst_n`, `core_id_i` | in | | |
| `cpu_req_i` | in | logic | Request, held until `cpu_ack_o` |
| `cpu_we_i`, `cpu_be_i` | in | logic, `be_t` | Store and its byte enables |
| `cpu_addr_i`, `cpu_wdata_i` | in | `addr_t`, `word_t` | |
| `cpu_ack_o`, `cpu_rdata_o` | out | logic, `word_t` | One-cycle done pulse, load data |
| `arb_req_o`, `arb_gnt_i` | out/in | logic | Bus arbitration |
| `bus_req_o` | out | `bus_req_t` | BUSRD (miss), BUSUPD (write to Sc/Sm), WB (evict M/Sm) |
| `bus_rsp_i` | in | `bus_rsp_t` | `done`, sampled `shared`, line `data` |
| `snp_req_i` | in | `snoop_req_t` | Other caches' BUSRD/BUSUPD |
| `snp_rsp_o` | out | `snoop_rsp_t` | `shared` = I hold it, `owner` = I am M/Sm |
| `flush_o` | out | `flush_t` | Owner's line for a snooped BUSRD |
| `dbg_addr_i`, `dbg_hit_o`, `dbg_state_o`, `dbg_line_o` | in/out | | Verification peek |

What each bus command does for the requesting cache:

| Situation | Command | After `done` |
|---|---|---|
| Load miss | BUSRD | `shared ? ST_SC : ST_E` |
| Store miss | BUSRD, then the store replays as a hit | as below |
| Store hit in E / M | none | ST_M |
| Store hit in Sc / Sm | BUSUPD (write locally only after grant) | `shared ? ST_SM : ST_M` |
| Evict M / Sm | WB (re-check state at grant: if a snoop moved it to Sc, skip the WB) | ST_I |
| Evict E / Sc | none (silent) | ST_I |

### 5.5 `dc_proc_ctrl`

| Port group | Signals | Description |
|---|---|---|
| CPU | same as `dcache_dragon` CPU port | |
| Bus master | `arb_req_o`, `arb_gnt_i`, `bus_req_o`, `bus_rsp_i` | |
| Interlock | `snp_busy_i` | Snoop side is using the arrays this cycle, retry |
| Tag/state port P | `p_idx_o`, `p_tag_i[WAYS]`, `p_state_i[WAYS]`, `p_we_o`, `p_w_idx_o`, `p_w_way_o`, `p_w_tag_o`, `p_w_state_o`, `p_w_conflict_i` | Combinational read of a whole set; write tag+state of one way |
| Data port A | `da_en_o`, `da_we_o[16]`, `da_idx_o`, `da_way_o`, `da_wdata_o`, `da_rdata_i` | 1-cycle read; byte-enable mask over the line |
| PLRU | `lru_touch_o`, `lru_touch_idx_o`, `lru_touch_way_o`, `lru_victim_idx_o`, `lru_victim_way_i` | |

Suggested FSM: `IDLE, LOOKUP, UPD_REQ, UPD_WAIT, WB_REQ, WB_WAIT, FILL_REQ, FILL_WAIT,
FILL_WRITE, REPLAY, RESP`. Rule: re-read tag/state at every grant, because snoops may have
changed them while waiting; once granted, no snoop can arrive until `done`.

### 5.6 `dc_snoop_ctrl`

| Port group | Signals | Description |
|---|---|---|
| Snoop | `snp_req_i`, `snp_rsp_o`, `flush_o` | |
| Interlock | `snp_busy_o` | High in any cycle the snoop side writes state or data |
| Tag/state port S | `s_idx_o`, `s_tag_i[WAYS]`, `s_state_i[WAYS]`, `s_we_o`, `s_w_idx_o`, `s_w_way_o`, `s_w_state_o` | State-only writes |
| Data port B | `db_en_o`, `db_we_o[16]`, `db_idx_o`, `db_way_o`, `db_wdata_o`, `db_rdata_i` | Flush reads, BusUpd word writes |

Snoop actions: E+BUSRD to Sc; M+BUSRD to Sm with Flush; Sm+BUSRD Flush (stay Sm);
Sc+BUSUPD apply word; Sm+BUSUPD apply word and go to Sc; E/M+BUSUPD is an assertion failure.

### 5.7 `dc_tag_state_array`

| Port | Dir | Description |
|---|---|---|
| `p_idx_i` / `p_tag_o[WAYS]`, `p_state_o[WAYS]` | in/out | Read port P, combinational |
| `s_idx_i` / `s_tag_o[WAYS]`, `s_state_o[WAYS]` | in/out | Read port S, combinational |
| `p_we_i`, `p_w_idx_i`, `p_w_way_i`, `p_w_tag_i`, `p_w_state_i` | in | Write port P (tag + state) |
| `p_w_conflict_o` | out | Port S wrote the same way this cycle, P's write was dropped |
| `s_we_i`, `s_w_idx_i`, `s_w_way_i`, `s_w_state_i` | in | Write port S (state only, priority) |
| `dbg_addr_i` / `dbg_hit_o`, `dbg_state_o`, `dbg_way_o` | in/out | Debug lookup |

Size: 32 sets x 4 ways x (23 tag + 3 state) bits, about 3.3 kbit of flip-flops.

### 5.8 `dc_data_array`

Two identical ports (A = processor, B = snoop): `en`, `we[LINE_BYTES]`, `idx`, `way`, `wdata`
(128), `rdata` (128, one cycle after `en`). Infers a true dual-port BRAM. Same-way writes on both
ports in one cycle are illegal (asserted).

### 5.9 `dc_plru`

`touch_i`, `touch_idx_i`, `touch_way_i` (mark most recently used), and `victim_idx_i` to
`victim_way_o` (combinational). The processor side prefers an `ST_I` way over this victim.

### 5.10 `bus_arbiter`

| Port | Dir | Description |
|---|---|---|
| `req_i[N]` | in | Requests |
| `done_i` | in | Current transaction finished |
| `gnt_o[N]` | out | One-hot, held until `done_i` |
| `busy_o` | out | A grant is active |

Round-robin: the last winner gets the lowest priority. Any request is granted within N
transactions.

### 5.11 `bus_interconnect`

| Port | Dir | Type | Description |
|---|---|---|---|
| `m_arb_req_i[N]`, `m_arb_gnt_o[N]` | in/out | logic | Arbitration (internal `bus_arbiter`) |
| `m_bus_req_i[N]`, `m_bus_rsp_o[N]` | in/out | `bus_req_t`/`bus_rsp_t` | Transaction channel |
| `snp_req_o[N]`, `snp_rsp_i[N]`, `flush_i[N]` | out/in/in | snoop types | Snoop broadcast (requester excluded) |
| `mem_req_o`, `mem_ready_i`, `mem_rsp_i` | out/in/in | memory types | `main_mem` port A |
| `trace_valid_o`, `trace_req_o`, `trace_src_o`, `trace_shared_o`, `trace_owner_o` | out | | One pulse per completed transaction, for the scoreboard |

Transaction sequence (one at a time):

| Phase | Cycles | BUSRD | BUSUPD | WB |
|---|---|---|---|---|
| ARB | 1+ | grant | grant | grant |
| REQ | 1 | latch `bus_req` | latch | latch |
| SNOOP | 1 + `SNOOP_LAT` | `snp_req` to others; collect `shared`, `owner` | `snp_req` to others; they apply the word; collect `shared` | skipped (not snooped) |
| DATA | variable | `owner ? wait flush : read memory` | none (memory is not updated) | write memory, wait ack |
| DONE | 1 | `done`, `shared`, `data` to requester | `done`, `shared` | `done` |

Example BUSRD where core 1 owns the line (core 0 requests, N = 2):

```
cycle         0     1     2      3      4       5
arb_req[0]    1     1     1      1      1       0
arb_gnt[0]    0     1     1      1      1       0
phase        ARB   REQ  SNOOP  SNOOP   DATA   DONE
snp_req[1]          .    1      .      .       .
snp_rsp[1]          .    .      sh=1,own=1     .
flush[1]            .    .      .      valid   .
mem_req             .    .      .      0 (inhibited)
bus_rsp[0].done     .    .      .      .       1  (shared=1 -> core 0 goes Sc, core 1 M->Sm)
```

### 5.12 `main_mem`

Full spec: [mas/main_mem.md](mas/main_mem.md).

Parameters: `MEM_BYTES` (64 KiB), `INIT_FILE` (hex image), `LAT_MIN`, `LAT_MAX`.
Two ports (`a_*` coherent data, `b_*` instruction refills), each `req_i` (`mem_req_t`),
`ready_o`, `rsp_o` (`mem_rsp_t`). Random latency in simulation, fixed 1 on FPGA.

### 5.13 `ifetch_arb`

Inputs `ic_req_i[N]`, `ic_addr_i[N]`; outputs `ic_valid_o[N]`, `ic_line_o[N]`; one memory
port to `main_mem` port B. Round-robin, one refill at a time.

### 5.14 `sim_ctrl`

Per-hart MMIO ports (`mmio_req_i`, `mmio_we_i`, `mmio_be_i`, `mmio_addr_i`, `mmio_wdata_i`,
`mmio_ack_o`, `mmio_rdata_o`). Register map:

| Address | Name | Access | Meaning |
|---|---|---|---|
| `0xF000_0000 + 4*hart` | TOHOST[hart] | W | 1 = pass, other non-zero = fail code; sets `done_o[hart]` |
| `0xF000_0100` | PUTCHAR | W | Low byte printed by the testbench (`putchar_valid_o`, `putchar_o`) |
| `0xF000_0200` | CYCLE | R | Free-running cycle counter |

### 5.15 `dragon_top`

Parameters: `N_CORES` (2, then 4), `MEM_BYTES`, `INIT_FILE`, `MEM_LAT_MIN`, `MEM_LAT_MAX`.
Ports: `clk`, `rst_n`; test status (`done_o[N]`, `tohost_o[N]`, `putchar_*`); debug peek
(`dbg_addr_i`, `dbg_hit_o[N]`, `dbg_state_o[N]`, `dbg_line_o[N]`); bus trace (`trace_*`).

---

## 6. How the verification environment attaches

| Level | DUT top | What the testbench drives / observes |
|---|---|---|
| Coherence subsystem (stage 3) | N x `dcache_dragon` + `bus_interconnect` + `main_mem` (a `coh_subsys_tb_top`, to be added) | cocotb BFMs drive each CPU port; the scoreboard watches `trace_*` and every `cpu_ack`; it checks states through `dbg_*` |
| System (stage 4) | `dragon_top` | Program in `INIT_FILE`; wait for all `done_o`; check `tohost_o`; print `putchar` |

## 7. Open points to agree on

1. Snoop over processor priority (`snp_busy`, `p_w_conflict`). Recommended, as in plan.md.
2. Fixed `SNOOP_LAT` = 1. Fine while tags are in flip-flops; it would need a handshake if tags
   move to RAM.
3. I-cache refills through a second memory port instead of the coherent bus. This keeps
   instruction traffic out of the coherence path; it means no self-modifying code until
   `FENCE.I` and coherent refills are added (plan.md section 2.6).
4. 128-bit bus data path (one beat per line). On the FPGA this costs wires only; it can be
   narrowed to 4 beats later without changing the protocol.
