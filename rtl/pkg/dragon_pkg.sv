// dragon_pkg.sv
//
// Shared parameters and types for the Dragon-coherent multi-core system.
// Every block in rtl/ imports this package. See docs/interfaces.md.

package dragon_pkg;

  // ---------------------------------------------------------------------------
  // Global parameters
  // ---------------------------------------------------------------------------
  localparam int XLEN           = 32;              // RV32
  localparam int ADDR_W         = 32;
  localparam int LINE_BYTES     = 16;              // 128-bit cache line
  localparam int LINE_BITS      = LINE_BYTES * 8;
  localparam int WORD_BYTES     = XLEN / 8;
  localparam int WORDS_PER_LINE = LINE_BYTES / WORD_BYTES;
  localparam int LINE_OFF_W     = $clog2(LINE_BYTES);   // 4
  localparam int MAX_CORES      = 8;
  localparam int CORE_ID_W      = $clog2(MAX_CORES);

  // Address map (byte addresses)
  //   0x0000_0000 .. MEM_SIZE-1 : cacheable main memory (code + data, one image)
  //   0xF000_0000 .. 0xFFFF_FFFF: uncached MMIO (sim_ctrl: tohost, putchar)
  localparam logic [ADDR_W-1:0] MMIO_BASE = 32'hF000_0000;

  // ---------------------------------------------------------------------------
  // Basic types
  // ---------------------------------------------------------------------------
  typedef logic [ADDR_W-1:0]     addr_t;
  typedef logic [XLEN-1:0]       word_t;
  typedef logic [WORD_BYTES-1:0] be_t;      // byte enables for one word
  typedef logic [LINE_BITS-1:0]  line_t;
  typedef logic [CORE_ID_W-1:0]  core_id_t;

  function automatic addr_t line_addr(addr_t a);
    return {a[ADDR_W-1:LINE_OFF_W], {LINE_OFF_W{1'b0}}};
  endfunction

  function automatic logic is_mmio(addr_t a);
    return a >= MMIO_BASE;
  endfunction

  // ---------------------------------------------------------------------------
  // Dragon coherence state of one cache way
  //   ST_I : way empty (Dragon itself has no Invalid state for present blocks)
  //   ST_E : exclusive clean      ST_SC: shared clean
  //   ST_SM: shared modified (owner)   ST_M: modified (exclusive, dirty)
  // ---------------------------------------------------------------------------
  typedef enum logic [2:0] {
    ST_I  = 3'd0,
    ST_E  = 3'd1,
    ST_SC = 3'd2,
    ST_SM = 3'd3,
    ST_M  = 3'd4
  } coh_state_e;

  function automatic logic is_owner(coh_state_e s);   // must Flush on BusRd, WB on evict
    return (s == ST_M) || (s == ST_SM);
  endfunction

  // ---------------------------------------------------------------------------
  // Coherent bus commands
  // ---------------------------------------------------------------------------
  typedef enum logic [1:0] {
    CMD_BUSRD  = 2'd0,  // read a whole line (owner Flushes it, else memory replies)
    CMD_BUSUPD = 2'd1,  // broadcast one word (+ byte enables) to all sharers
    CMD_WB     = 2'd2   // write back an evicted M/Sm line to memory (not snooped)
  } bus_cmd_e;

  // Cache (bus master) -> interconnect. Valid while the master holds the grant.
  typedef struct packed {
    bus_cmd_e cmd;
    addr_t    addr;       // line address for BUSRD/WB, word address for BUSUPD
    word_t    upd_data;   // BUSUPD payload
    be_t      upd_be;     // BUSUPD byte enables
    line_t    wb_data;    // WB payload
  } bus_req_t;

  // Interconnect -> cache (bus master). Meaningful when done = 1.
  typedef struct packed {
    logic  done;          // 1-cycle pulse: transaction finished, release the bus
    logic  shared;        // OR of all snoopers' shared outputs
    line_t data;          // BUSRD: line from owner or memory
  } bus_rsp_t;

  // Interconnect -> every cache except the requester (snoop request)
  typedef struct packed {
    logic     valid;      // 1-cycle pulse
    bus_cmd_e cmd;        // only BUSRD and BUSUPD are ever snooped
    addr_t    addr;
    word_t    upd_data;
    be_t      upd_be;
    core_id_t src;        // requester id (for debug/trace only)
  } snoop_req_t;

  // Cache -> interconnect (snoop response). Fixed latency: valid exactly
  // SNOOP_LAT cycles after snoop_req.valid.
  localparam int SNOOP_LAT = 1;
  typedef struct packed {
    logic shared;         // I hold this line (any state != ST_I)
    logic owner;          // I am M/Sm, I will Flush the line (memory inhibited)
  } snoop_rsp_t;

  // Owner's Flush data (variable latency, data-array read)
  typedef struct packed {
    logic  valid;
    line_t data;
  } flush_t;

  // ---------------------------------------------------------------------------
  // Memory port (mem_ctrl/ifetch_arb -> main_mem). valid/ready request,
  // rsp_valid response for reads and write acks, in order.
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic  valid;
    logic  we;
    addr_t addr;          // line address
    line_t wdata;
  } mem_req_t;

  typedef struct packed {
    logic  valid;
    line_t rdata;
  } mem_rsp_t;

endpackage
