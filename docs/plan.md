# Dragon Cache Coherency: Research Summary and Project Plan

Status: draft v0.1 (2026-12-02). This document is the starting point for the project. It covers
(1) background on cache coherency and the Dragon protocol, (2) how coherence is built in RTL,
(3) a review of what already exists in this repository, (4) a staged RTL plan,
(5) a verification plan and (6) a documentation plan. Sources are listed at the end and cited
as [n].

---

## 1. Background

### 1.1 The coherence problem

When several cores each have a private write-back cache, the same memory block can live in
several caches at once. Without a protocol, core A can keep reading a stale copy after core B
has written the block. A coherence protocol guarantees two things [1]:

* **SWMR or single-value invariant**: at any logical time, every reader of a location sees the
  value of the most recent write in some single global order of writes to that location.
* **Write propagation and serialization**: writes eventually become visible to all cores, and
  all cores agree on the order of writes to the same location.

Coherence is per location. *Consistency* (the memory model) is about ordering across different
locations, and is the property software actually relies on. The Primer [1] is the best single
reference for keeping the two apart.

### 1.2 Snooping vs. directory

| | Snooping | Directory |
|---|---|---|
| How requests are seen | Every cache observes every request on a shared, totally ordered medium (bus) | Requests go to a home node that keeps a sharer list and sends point-to-point messages |
| Ordering point | The bus (arbiter grant order) | The directory entry for that block |
| Scales to | ~2 to 16 cores | Tens to thousands of cores |
| Complexity | Low, especially with an atomic bus | High: transient states, NACKs/retries, deadlock avoidance via virtual networks |
| Examples | Classic SMPs, Xerox Dragon [6], SiFive TileLink-C with a broadcast hub [11] | OpenPiton P-Mesh [9], BlackParrot BedRock [8], DASH |

**Choice for this project: snooping on a single atomic (non-split-transaction) bus.** Dragon was
designed as a snooping protocol, the core count will be small (2 to 4), and an atomic bus removes
most transient states, which keeps the RTL and its verification tractable.

### 1.3 Invalidate vs. update protocols

* **Write-invalidate** (MSI, MESI, MOESI): a writer obtains an exclusive copy and the other copies
  are invalidated. Good when one core writes a block many times in a row.
* **Write-update** (Firefly, Dragon): a writer broadcasts the new word, and the other copies are
  updated in place. Good for producer/consumer patterns where data is written once and read by
  several cores soon after. The cost is bus traffic on every write to a shared block, and copies
  that are never read again keep getting updated [4][5].

| Protocol | Type | States | Memory updated on shared write? | Notes |
|---|---|---|---|---|
| MSI | Invalidate | M, S, I | n/a | Baseline |
| MESI (Illinois) | Invalidate | + E | n/a | No bus traffic for private read then write |
| MOESI | Invalidate | + O | n/a | Owner supplies dirty shared data, memory not updated |
| Firefly | Update | Valid-Exclusive, Shared, Dirty | **Yes** (write-through for shared blocks) | Uses a SharedLine |
| **Dragon** | **Update** | **E, Sc, Sm, M** | **No**, Sm owner holds the dirty block | Uses a SharedLine; owner supplies data |

### 1.4 The Dragon protocol

Dragon comes from the Xerox PARC Dragon multiprocessor [3][6]. There is no Invalid state for a
present block, because an update protocol never invalidates. In RTL we still need a valid bit
(not-present = "I") for empty ways.

States [2][4]:

* **E (Exclusive-clean)**: only this cache has the block; memory is up to date.
* **Sc (Shared-clean)**: possibly other copies; this cache is not the owner. Memory may or may
  not be up to date (if some other cache is in Sm, it is not).
* **Sm (Shared-modified)**: possibly other copies; this cache is the **owner**. Memory is stale.
  The owner must write the block back on eviction and must supply it on a BusRd.
* **M (Modified)**: only this cache has the block, and it is dirty.

Bus transactions: **BusRd** (read a block), **BusUpd** (broadcast one updated word, plus byte
mask), **Flush** (the owner drives the block onto the bus in response to a BusRd), and a
write-back (**WB**) of an evicted M or Sm block. A wired-OR **Shared** line is asserted by every
other cache holding the block, so the requester knows if copies exist.

Processor-side transitions (S = Shared line sampled high during the transaction):

| Current | Event | Bus action | Next |
|---|---|---|---|
| not present | PrRd miss | BusRd | S ? Sc : E |
| not present | PrWr miss | BusRd, then BusUpd if S | S ? Sm : M |
| E | PrRd | none | E |
| E | PrWr | none | M |
| Sc | PrRd | none | Sc |
| Sc | PrWr | BusUpd | S ? Sm : M |
| Sm | PrRd | none | Sm |
| Sm | PrWr | BusUpd | S ? Sm : M |
| M | PrRd / PrWr | none | M |
| M, Sm | Evict | WB | not present |
| E, Sc | Evict | none (silent) | not present |

Snoop-side transitions:

| Current | Snooped | Action | Next |
|---|---|---|---|
| E | BusRd | assert Shared | Sc |
| Sc | BusRd | assert Shared | Sc |
| Sm | BusRd | assert Shared, Flush (supply block, inhibit memory) | Sm |
| M | BusRd | assert Shared, Flush (supply block, inhibit memory) | Sm |
| Sc | BusUpd | assert Shared, write the word into the local copy | Sc |
| Sm | BusUpd | assert Shared, write the word into the local copy | Sc (ownership moves to the writer) |
| E, M | BusUpd | impossible (no other copy can exist), so this is an assertion | n/a |

Two points that tutorials get wrong or leave vague, and that we must decide explicitly:

1. **Flush on BusRd does not update memory in Dragon.** The owner (M or Sm) supplies the block
   cache-to-cache and stays (or becomes) Sm, keeping write-back responsibility. Memory is only
   written on eviction of an M or Sm block. Some textbook figures label this "Flush to memory";
   the original DynaBus specification is clear that the owner replies *instead of* memory, using
   an Owner signal that inhibits the memory reply [6]. We follow the original.
2. **A cache must not update its own copy before it wins the bus for its BusUpd** [2]. Otherwise
   two cores writing the same shared block could each apply their write locally first and end up
   with different final values.

**Invariants** (these become our assertions and scoreboard checks):

* I1. At most one cache holds a block in {M, Sm} (single owner).
* I2. If any cache holds a block in E or M, no other cache holds it.
* I3. All valid copies of a block have identical data whenever the bus is idle (update invariant).
* I4. If no cache holds a block in {M, Sm}, every valid copy equals memory.
* I5. The Shared line is conservative. Sc and Sm copies may in fact be alone (others evicted
  silently). A BusUpd that samples Shared low moves the writer to M, which "repairs" this.

### 1.5 Memory consistency

An in-order core with blocking caches (one outstanding access per core) on an atomic bus where
every load and store completes in program order gives **sequential consistency (SC)**. SC is
stronger than RISC-V RVWMO [12], so it is a legal implementation, and `FENCE` can be a no-op.
This gives us a very clean verification target: **any non-SC outcome of a litmus test is a bug.**

---

## 2. How coherence is implemented in RTL

### 2.1 Building blocks of a snooping system

1. **Cache controller with two sides.**
   * *Processor side*: hit/miss lookup, fill, eviction, and issuing bus requests.
   * *Snoop side*: watches every bus transaction, looks up the tag, asserts Shared/Owner, supplies
     data (Flush), applies BusUpd words, and changes state.
2. **Tag/state access for snooping.** Both sides need the tags. Three classic options [4]:
   duplicate the tag array, use a dual-ported tag array, or give the snoop side priority and stall
   the processor for that cycle. For our size (32 sets x 4 ways), tags and state fit in flip-flops,
   so both sides can read them combinationally. Data can go in true dual-port block RAM.
3. **Bus and arbiter.** Request/grant per cache, a fair (round-robin) arbiter, and a single owner
   of the bus at a time. The grant order *is* the global order of coherence events.
4. **Wired-OR lines.** Shared, Owner/Inhibit (and optionally a "snoop done" line). On FPGAs and in
   synthesizable RTL these are built as OR-reductions of per-cache outputs and data muxes, not
   tri-states.
5. **Memory controller** that responds to BusRd unless Owner is asserted, and accepts WB.

### 2.2 Atomic bus transaction (proposed)

```
cycle:   0          1            2                 3..k
         ARB        ADDR         SNOOP RESPONSE    DATA
req_i -> gnt_o      cmd, addr,   shared, owner     line data from owner or memory (BusRd),
                    upd word/be  (OR of snoopers)  done pulse; requester updates its state
```

The requester holds the grant until `done`. No other transaction starts in between, so no
transient states are visible to other caches. This is the "atomic bus" model of Culler and
Singh, Ch. 6 [4].

### 2.3 Races that still exist with an atomic bus

Even on an atomic bus, the processor side and snoop side of the same cache run concurrently.
These cases need explicit handling and explicit tests:

| # | Race | Required behaviour |
|---|---|---|
| R1 | Cache A has a pending write to an Sc/Sm block and is waiting for the bus; B's BusUpd to the same block wins first | A applies B's update, stays Sc (or Sm to Sc). When A gets the bus it then issues its own BusUpd. A must not have written locally before the grant. |
| R2 | A's processor writes an M block (no bus needed) in the same cycle that B's BusRd snoops it | Fix a priority. Recommended: snoop wins the cycle; A's state becomes Sm, so A's write must now go out as a BusUpd. Alternative: apply the write first so the Flushed line includes it. Either is correct if consistent. |
| R3 | A is evicting an Sm/M block and waits for the bus to WB it; B's BusRd for that block arrives | A is still the owner until its WB completes: it must keep the block snoopable (in the array or a snoopable WB buffer) and Flush it. |
| R4 | A is in E; B's BusRd moves A to Sc while A's processor writes | Same as R2, the write must see the new state and use a BusUpd. |
| R5 | Write miss: BusRd then BusUpd | Either hold the bus for both transactions, or (simpler) treat the miss as a fill followed by a replay of the write as a hit. The replay is safe in an update protocol because the block cannot be invalidated in between. Recommended: fill and replay first, optimise later. |
| R6 | Both A and B are in Sc and want to write | The arbiter serialises them. The second BusUpd moves the first writer from Sm to Sc. Final value = the later grant. |
| R7 | Shared line stale (others evicted silently) | BusUpd samples Shared low and the writer goes to M. No correctness issue. |

The DynaBus documents show how the original designers handled the harder split-transaction
versions of these races (rplyStale and sharedAccumulator bits) [6]. We avoid them by using an
atomic bus first.

### 2.4 Atomic operations

RV32I has no atomics. Synchronisation tests can use Peterson's or Dekker's algorithm, which are
correct under SC. Later, the A extension can be added: AMOs can be done inside the cache while
holding the bus (read, modify, BusUpd), the same idea as Dragon's ConditionalWriteSingle [6].
LR/SC needs a per-core reservation that is cleared when a BusUpd to the reserved block is snooped.

### 2.5 Open-source references worth reading

* **OpenPiton** [9]: directory-based MESI over a 2D mesh, with a private L1.5 and distributed L2.
  Good for seeing a real production-quality coherence engine and its test infrastructure.
* **BlackParrot / BedRock** [8]: directory-based, supports MSI/MESI/MOESI. The papers explain the
  LCE (local cache engine) and CCE (coherence engine) split and describe how they verified it.
* **TileLink-C** [11]: SiFive's coherent bus spec (permissions Tip/Trunk/Branch/Nothing). Good
  reading for how a real bus spec defines coherence messages.
* **MIT 6.823/6.5900 Lab 3** [10]: a classroom snooping/directory exercise that uses Murphi.
* **Xerox Dragon DynaBus logical specification** [6]: the original source for the protocol.

### 2.6 Self-modifying code (FENCE.I)

RISC-V does not require instruction fetch to see stores automatically. Software must execute
`FENCE.I` (the Zifencei extension) after writing code and before running it [12]. For code
written by another hart, the writer stores and fences, and then the hart that will run the code
executes `FENCE.I`. Supporting self-modifying code therefore means implementing `FENCE.I` so
that, after it, the fetch path sees the latest stored value. Three things are needed:

1. **The core decodes `FENCE.I`** (opcode `0001111`, funct3 `001`). It waits until its own
   last store has completed (already true with a blocking D-cache), invalidates its I-cache,
   then flushes the pipeline and refetches from `PC+4`, because instructions already fetched
   may be stale.
2. **The I-cache gets an `inv_all_i` input** that clears all valid bits (one cycle, since the
   valid bits are flip-flops) and an `inv_done_o` output.
3. **I-cache refills must see the newest data.** With Dragon this is the real issue: the newest
   copy of the code can sit dirty in *any* D-cache (M or Sm), and main memory is stale. There
   are two options:
   * **A. Write back on FENCE.I.** Each D-cache writes back all its M/Sm lines (a full cache
     walk), and refills keep using the separate memory port. This only works if the *writing*
     hart also flushes, so it needs software help on top of the ISA rule. It is slow
     (32 sets x 4 ways per fence) and does not follow the RISC-V cross-hart rule on its own.
   * **B. Coherent refills (recommended).** Send I-cache refills through `bus_interconnect` as a
     new command `CMD_RDONCE`: snooped like BUSRD, the owner Flushes the line, memory is
     inhibited, but **no state changes** in any D-cache (the I-cache is not a sharer, so it
     must not make an E line become Sc). `ifetch_arb` then feeds the bus instead of
     memory port B. With this, `FENCE.I` only needs steps 1 and 2, and it is correct for
     both same-hart and cross-hart code changes.

Cost of option B: instruction refills compete with data traffic on the bus, so it can be a
parameter (`COHERENT_IFETCH`) and measured with the performance counters. A fully coherent
I-cache (snooping BUSUPD) is not needed, because the ISA requires the `FENCE.I` anyway.
Planned for stage 5, after the base system works.

---

## 3. Review of the current repository

What exists:

| Path | What it is | Reuse |
|---|---|---|
| `rtl/RV32IM/` | VHDL 5-stage pipelined core (I, M and partial F extension, CSRs, several branch predictors, forwarding and hazard unit). Vivado project script targets `xc7z010clg400-1` (Zybo-class board). | **Reuse as the core.** Needs a data-side stall and a hart ID (below). |
| `rtl/icache/icache.sv` | 4-way, 16-set, 128-bit line, read-only I-cache, round-robin replacement | Reuse as a private, non-coherent I-cache (no self-modifying code). Small fixes. |
| `rtl/dcache/dcache.sv` | 2 KB, 4-way, 32-set, 128-bit line, write-back, write-allocate D-cache with an FSM | **Base for the coherent D-cache**, but needs a rewrite of the control path (below). |
| `verif/icache/icache_tb.sv` | Simple SV testbench for the I-cache | Keep; port to the new flow later. |
| `mas/` | I-cache and D-cache MAS documents (PDF), plus the intent of one MAS per block and a top-level `dragon_top` document | Keep this structure (see section 6). |

Issues to fix before building on top of the existing code:

**Core (`rtl/RV32IM`)**

* The data memory interface (`data_mem_address_o`, `data_mem_write_o`, `data_mem_we_o`,
  `data_mem_read_i`) has **no request/ready handshake**. It assumes a fixed-latency BRAM. A cache
  can miss and a coherent cache can wait for the bus, so we need `data_mem_req_o` and
  `data_mem_ready_i`, with "not ready" ORed into the existing `stall_i` path of the hazard unit
  (the same path the FPU and divider already use).
* No `mhartid` CSR. Parallel test programs need each core to know its ID.
* No `FENCE` or A-extension decode. FENCE can be a NOP under SC (section 1.5).
* The README says RV32IM, while the code also contains F-extension logic. Worth stating clearly
  which ISA the multi-core system targets (RV32IM is enough).

**D-cache (`rtl/dcache/dcache.sv`)**

* `req_addr_reg`, `req_we_reg`, `req_wdata_reg`, `evicted_data` and `evicted_addr` are assigned
  inside `always_comb` only in some states. That infers **latches**, not registers, and the
  captured request is lost once `cpu_addr` changes. They must be flip-flops written in
  `always_ff`.
* Variables declared with initialisers inside `always_comb` (`max_lru_val = 0`,
  `fill_way_idx = 0`, `temp_line = mem_rdata`) are static initialisations that run once. They do
  not behave as intended and Verilator warns about them.
* `REFILL` reads `mem_rdata` one cycle after `mem_valid` was seen. This only works if memory holds
  the data. Latch the line when `mem_valid` is high.
* No byte enables. The core issues byte and halfword stores (`data_mem_we_o` is 4 bits), so the
  cache and BusUpd need a 4-bit byte mask.
* "Pseudo-LRU" is actually saturating age counters that can tie. That's fine functionally, but
  the comment should match, or use a true tree-PLRU.
* `current_state` is `logic [3:0]` instead of the declared enum, and `mem_clk`/`mem_rst_n` are
  unused.
* `valid` + `dirty` must become a 2-bit or 3-bit coherence state {I, E, Sc, Sm, M}.

**I-cache (`rtl/icache/icache.sv`)**

* ~~`replace_way` is assigned with a blocking assignment inside `always_ff`~~ (fixed together with the Verilator lint warnings).
* `mem_addr_o` comes from the live `cpu_addr_i` during a miss, so the core must keep the address
  stable. Register it.

**Tooling**: there is no regression flow or CI yet, and the core is VHDL while the caches are SV.
Mixed-language simulation needs Vivado xsim, Questa or Riviera. Verilator is SV-only. cocotb works
with Verilator, Icarus, GHDL, Questa, Riviera and others, but not Vivado xsim [13].

---

## 4. Proposed architecture

```
 +---------+    +---------+          +---------+
 | core 0  |    | core 1  |   ...    | core N-1|      N = 2 first, then 4
 | RV32IM  |    | RV32IM  |          | RV32IM  |
 +--+---+--+    +--+---+--+          +--+---+--+
    |   |          |   |                |   |
 +--v+ +v-----+ +--v+ +v-----+       +--v+ +v-----+
 |I$ | |D$    | |I$ | |D$    |       |I$ | |D$    |    D$ = Dragon controller,
 +-+-+ |Dragon| +-+-+ |Dragon|       +-+-+ |Dragon|    processor side + snoop side
   |   +-+--^-+   |   +-+--^-+         |   +-+--^-+
   |     |  |snoop|     |  |snoop      |     |  |snoop
   |   ==v==+=====|=====v==+===========|=====v==+====  coherent bus: cmd, addr, upd word+be,
   |        |     |        |           |        |      shared (OR), owner (OR), line data
   |   +----v-----v--------v-----------v--------v--+
   +-->|  round-robin arbiter + memory controller  |
       +---------------------+---------------------+
                             |
                     shared main memory (BRAM model, configurable latency)
```

Key parameters (initial values): N cores = 2 (then 4); 2 KB 4-way D-cache with 16-byte lines
(as today); 128-bit bus data path so a block moves in one beat; BusUpd carries one 32-bit word
plus a 4-bit byte mask; instruction fetch from a separate read-only port (later, I-cache misses
can also go through the arbiter, without snooping).

Proposed bus signals (one cache = one bus agent):

| Signal | Dir (from cache) | Meaning |
|---|---|---|
| `bus_req`, `bus_gnt` | out / in | Arbitration |
| `bus_cmd` {IDLE, BUSRD, BUSUPD, WB} | out (muxed by grant) | Transaction type |
| `bus_addr` | out | Block address (BusRd, WB) or word address (BusUpd) |
| `bus_upd_data[31:0]`, `bus_upd_be[3:0]` | out | BusUpd payload |
| `bus_wb_data[127:0]` | out | WB payload |
| `snp_shared` | out, ORed | "I hold this block" |
| `snp_owner` | out, ORed | "I am the owner and will Flush; memory must not respond" |
| `snp_data[127:0]` | out, muxed by owner | Flushed block |
| `bus_line_data[127:0]`, `bus_done` | in | Result of the transaction |

---

## 5. Staged implementation plan

Each stage ends with something that runs and is tested, so problems are found early.

### Stage 0: Infrastructure and clean-up (about 1 to 2 weeks)
* Directory layout: `rtl/{core,cache,bus,mem,top}`, `verif/{unit,cache,system,litmus,formal}`,
  `docs/`, `sw/` (test programs and linker script).
* Simulation flow: Verilator + cocotb for all SV blocks (fast, free, Python). Vivado xsim with an
  SV testbench for full-system runs that include the VHDL core.
* A RISC-V GCC toolchain flow to build test programs into `.hex` files.
* GitHub Actions CI: Verilator lint plus unit tests on every push.
* Fix the D-cache and I-cache issues from section 3.

### Stage 1: Single core with caches, non-coherent
* Add the data-side handshake (`data_mem_req_o`, `data_mem_ready_i`) and stall to the core.
* Byte enables in the D-cache.
* Run the existing assembly tests (`RISCV_tb/test_source_codes`) through core + I$ + D$ + memory
  with random memory latency. **Exit:** all existing core tests pass with caches in the loop.

### Stage 2: Bus, arbiter and memory controller
* Implement the atomic bus, round-robin arbiter and memory controller from section 4, with
  BusRd and WB only.
* Hook up 1 to N non-snooping caches. **Exit:** arbiter fairness and bus protocol assertions pass;
  N caches with disjoint address ranges run random traffic correctly.

### Stage 3: Dragon D-cache controller (the core of the project)
* Coherence state per way: I, E, Sc, Sm, M.
* Snoop side: tag lookup, Shared/Owner assertion, Flush, BusUpd apply, state changes.
* Processor side: BusUpd on writes to Sc/Sm, fill-then-replay for write misses, WB of M/Sm on
  eviction, races R1 to R7 handled as in section 2.3.
* Verify the controllers **standalone**: N Dragon D-caches + bus + memory, driven by CPU-side
  bus functional models (BFMs) from cocotb, no real cores. This is where most bugs will be found,
  and it runs at Verilator speed.
* **Exit:** all directed transition tests pass, millions of constrained-random cycles with the
  golden model show no mismatch, and coverage of the state x event table is 100%.

### Stage 4: Multi-core system
* Instantiate N cores, each with a private I$ and Dragon D$, in `dragon_top`.
* Add `mhartid`, per-hart stacks, and a "finish" mechanism (for example a memory-mapped
  `tohost` word per core).
* **Exit:** litmus tests and parallel programs (section 6.5) pass on N = 2 and N = 4.

### Stage 5: Extensions (pick by interest and time)
* Performance counters (hits, misses, BusRd, BusUpd, Flush, WB per core) and a small benchmark
  study, update vs. invalidate traffic.
* A MESI variant behind a parameter so the two protocols can be compared on the same workloads.
  This makes a strong results chapter.
* A extension (AMOs and LR/SC, section 2.4).
* FPGA bring-up on the Zynq-7020 (Z7-20) board, `xc7z020clg400-1`, with UART output. See flow.md, "FPGA flow".
* Performance features: snoop-priority vs. dual-ported tags, write buffer, split-transaction bus
  (needs transient states, so only once everything else is solid).

---

## 6. Verification plan

### 6.1 Levels

| Level | DUT | Stimulus | Checks |
|---|---|---|---|
| Unit | Arbiter, tag/state array, memory controller | cocotb directed + random | SVA, expected values |
| Coherence subsystem | N Dragon D$ + bus + memory | cocotb CPU BFMs: directed + constrained-random | Golden model, scoreboard, SVA invariants, coverage |
| System | N cores + caches + memory | Compiled RISC-V programs | Litmus outcomes, self-checking programs, final memory dump |
| Formal (optional) | Small config: 2 caches, 1 set, 1 to 2 ways | SymbiYosys | Invariants I1 to I4 and bus properties |

### 6.2 Golden reference model

Because the system is SC (section 1.5) and the bus is atomic, the reference can be very simple:
**one flat reference memory, updated at each write's commit point.** A write commits when its
BusUpd is granted, or when it hits locally in E or M (no other copy exists then). A read must
return the reference value at the moment it completes. The cocotb scoreboard:

1. Monitors each CPU port: every load result is compared against the reference memory.
2. Monitors the bus: replays BusRd, BusUpd, Flush and WB into a Python Dragon model (per-cache
   state and data), and compares each cache's state against the RTL through a debug/peek port.
3. At the end of a test, flushes all caches and compares main memory with the reference.

Comparing *states* (not only data) catches bugs that would otherwise hide, like a cache wrongly
in Sc instead of E, which only costs performance and never corrupts data.

### 6.3 Assertions (SVA)

* Invariants I1 to I4 from section 1.4, checked every cycle the bus is idle.
* No BusUpd snooped by a cache holding the block in E or M.
* One-hot grant, grant held until `done`, and bounded fairness (every request is granted within
  N transactions).
* Owner and memory never both drive line data. `snp_owner` is asserted only by M/Sm.
* Processor side: no local write to an Sc/Sm block before the bus grant (race R1).

### 6.4 Constrained-random stimulus and coverage

* Tiny address footprint (for example 4 to 8 blocks that map to 1 or 2 sets) to force sharing,
  evictions and conflicts. Mixed read/write/byte/halfword traffic. Random memory latency and
  random gaps between CPU requests.
* Functional coverage:
  * every (state x event) pair from the tables in 1.4, including "impossible" ones as illegal bins;
  * Shared sampled high and low for each BusUpd source state;
  * each race R1 to R7 hit at least once (this needs targeted sequences, random alone rarely
    produces them);
  * eviction of each state, and Flush followed by WB of the same block.

### 6.5 System-level tests: litmus and parallel programs

Litmus tests run small multi-thread programs many times with random delays and record the
outcomes. Under SC, the following outcomes must **never** appear [12][14]:

| Test | Pattern | Forbidden outcome under SC |
|---|---|---|
| MP (message passing) | P0: x=1; y=1. P1: r1=y; r2=x | r1=1, r2=0 |
| SB (store buffering, Dekker) | P0: x=1; r1=y. P1: y=1; r2=x | r1=0, r2=0 |
| LB (load buffering) | P0: r1=x; y=1. P1: r2=y; x=1 | r1=1, r2=1 |
| CoRR (read-read coherence) | P0: x=1. P1: r1=x; r2=x | r1=1, r2=0 |
| IRIW (4 cores) | two writers, two readers in opposite order | readers disagree on order |
| 2+2W, WRC | see the RVWMO appendix | per the SC model |

The `litmus-tests-riscv` suite [14] gives a ready catalogue of shapes. Parallel programs:
Peterson's mutex incrementing a shared counter, producer/consumer ring buffer, parallel array
sum, false-sharing stress (cores writing different words of the same block, the worst case for
an update protocol and a good test of BusUpd byte masks).

### 6.6 Protocol-level model checking (optional, recommended before Stage 3)

Write the Dragon protocol (with our atomic bus and the race resolutions from 2.3) as a small
Murphi [7][10] or TLA+ model and check I1 to I4 exhaustively for 2 to 3 caches. This takes a
few days and finds protocol mistakes before any RTL is written.

### 6.7 Formal on the RTL (optional)

SymbiYosys with a 2-cache, 1-set config can prove I1, I2 and the bus properties for bounded
depths. Note that open-source Yosys supports only a subset of SVA (immediate assertions and
simple properties). Full concurrent SVA needs the commercial Verific front end.

---

## 7. Documentation plan

Build on the structure already started in `mas/` (one MAS per block, plus a top-level
`dragon_top` document).

* **Keep sources in the repo, not only PDFs.** Use LaTeX (the core already has `doc/doc.tex`) or
  Markdown, and generate PDFs in CI so the documents never drift from the RTL.
* **One MAS per block**: `core_changes`, `icache`, `dcache_dragon`, `bus_arbiter`, `mem_ctrl`,
  `dragon_top`. Each one has: features, parameters, interface table, block diagram, FSM diagram
  (Graphviz or TikZ), state transition table, timing diagrams (WaveDrom), corner cases and races,
  and verification hooks (debug ports, assertions).
* **Protocol specification** (`docs/protocol.md`): the transition tables from 1.4, the bus
  protocol from 2.2 and 4, the race resolutions from 2.3, and the memory model statement.
* **Verification plan and report** (`docs/verification.md`): test list, coverage goals,
  coverage results, and bugs found (a short bug log is useful later in a thesis).
* **Decision log** (`docs/decisions.md`): one paragraph per design decision, such as "Flush does
  not update memory", "fill-and-replay for write misses", "snoop priority over processor".
* **README**: how to build, run tests, and run the litmus suite.
* **Results** (Stage 5): bus traffic, hit rates, Dragon vs. MESI.

---

## 8. Immediate next steps

1. Agree on the decisions in this plan (atomic bus, Flush without memory update, fill-and-replay,
   snoop priority, Verilator + cocotb).
2. Stage 0: directory layout, Verilator + cocotb flow, CI, and the D-cache fixes.
3. In parallel: write the Murphi or TLA+ model of the protocol (6.6).
4. Stage 1: data-side stall in the core.

---

## Sources

1. V. Nagarajan, D. J. Sorin, M. D. Hill, D. A. Wood, *A Primer on Memory Consistency and Cache
   Coherence*, 2nd ed., Springer/Morgan & Claypool, 2020. Open access:
   https://library.oapen.org/handle/20.500.12657/61248
2. "Dragon protocol", Wikipedia: https://en.wikipedia.org/wiki/Dragon_protocol
3. R. Atkinson, E. McCreight, "The Dragon processor", ASPLOS II, 1987, doi:10.1145/36206.36185.
4. D. Culler, J. P. Singh, A. Gupta, *Parallel Computer Architecture: A Hardware/Software
   Approach*, Morgan Kaufmann, 1999, Ch. 5 (snooping protocols incl. Dragon) and Ch. 6
   (snoop-based multiprocessor design, races, atomic vs. split-transaction buses).
   https://www.educate.elsevier.com/book/details/9781558603431 ; Ch. 6 slides:
   https://www.ic.unicamp.br/~cortes/mo601/slides/Ch6_v3.pdf
5. J. Archibald, J.-L. Baer, "Cache Coherence Protocols: Evaluation Using a Multiprocessor
   Simulation Model", ACM TOCS 4(4), 1986, doi:10.1145/6513.6514.
   https://courses.cs.washington.edu/courses/cse548/05wi/files/Baer-Cache-Coherence.pdf
6. Xerox PARC, *DynaBus Logical Specifications* (Dragon project, 1986), Computer History Museum
   archive: https://xeroxparcarchive.computerhistory.org/_cd4_/dragon7.0/dynabus/.DynaBusLogicalSpecifications.tioga!9.html
   and Dragon overview: https://xeroxparcarchive.computerhistory.org/_cd4_/dragon/documentation/DragonOverview.tioga!10
7. Murphi verification system: https://en.wikipedia.org/wiki/Mur%CF%86
8. M. Wyse et al., "The BlackParrot BedRock Cache Coherence System", arXiv:2211.06390,
   https://arxiv.org/abs/2211.06390 ; and "The Open-Source BlackParrot-BedRock Cache Coherence
   System", arXiv:2505.00962, https://arxiv.org/pdf/2505.00962
9. J. Balkind et al., "OpenPiton: An Open Source Manycore Research Framework", ASPLOS 2016,
   https://mmatl.github.io/files/2016-open-piton.pdf
10. MIT 6.823 Lab 3 (cache coherence with Murphi): https://csg.csail.mit.edu/6.823F22/labs/lab3.pdf
11. SiFive TileLink Specification 1.8.1: https://starfivetech.com/uploads/tilelink_spec_1.8.1.pdf
12. RISC-V ISA manual, RVWMO explanatory material (litmus tests):
    https://docs.riscv.org/reference/isa/unpriv/mm-eplan.html ; formal model:
    https://docs.riscv.org/reference/isa/unpriv/mm-formal.html
13. cocotb: https://cocotb.org/ ; constrained random with cocotb: https://arxiv.org/pdf/2407.10312 ;
    list of open verification tools: https://github.com/ben-marshall/awesome-open-hardware-verification
14. litmus-tests-riscv (mirror): https://gitee.com/ianjiangict/litmus-tests-riscv
15. Y. Solihin, *Fundamentals of Parallel Multicore Architecture*, CRC Press, 2015
    (Dragon, pp. 205 to 206 and 231 to 232).
16. P. Stenström, "A Survey of Cache Coherence Schemes for Multiprocessors", IEEE Computer
    23(6), 1990, doi:10.1109/2.55497.
