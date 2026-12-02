// dcache_dragon.sv
//
// Private L1 data cache with the Dragon update protocol. One per core.
// Structural top only: it wires the sub-blocks below together.
//
//   dc_proc_ctrl       : processor-side FSM (hits, misses, BusUpd, WB, fill+replay)
//   dc_snoop_ctrl      : snoop-side logic (shared/owner response, Flush, apply BusUpd)
//   dc_tag_state_array : tags + Dragon state in flip-flops, 2 read ports, 2 write ports
//   dc_data_array      : line data, true dual-port RAM (port A = proc, port B = snoop)
//   dc_plru            : tree pseudo-LRU replacement
//
// Default geometry: 2 KB, 4-way, 16-byte lines -> 32 sets, 23-bit tag.
// Blocking cache: one CPU request at a time, cpu_req_i is held until cpu_ack_o.
// See docs/interfaces.md, section "dcache_dragon".

module dcache_dragon
  import dragon_pkg::*;
#(
  parameter int SIZE_BYTES = 2048,
  parameter int WAYS       = 4
) (
  input  logic        clk,
  input  logic        rst_n,
  input  core_id_t    core_id_i,

  // ---- CPU port (from core_tile) ----
  input  logic        cpu_req_i,     // request valid, held until cpu_ack_o
  input  logic        cpu_we_i,      // 1 = store, 0 = load
  input  be_t         cpu_be_i,      // byte enables (store); loads read the full word
  input  addr_t       cpu_addr_i,
  input  word_t       cpu_wdata_i,
  output logic        cpu_ack_o,     // 1-cycle pulse: request done (load data valid)
  output word_t       cpu_rdata_o,

  // ---- Coherent bus, master side ----
  output logic        arb_req_o,     // request the bus, held until arb_gnt_i
  input  logic        arb_gnt_i,     // grant, held by arbiter until bus_rsp_i.done
  output bus_req_t    bus_req_o,     // valid while granted
  input  bus_rsp_t    bus_rsp_i,

  // ---- Coherent bus, snoop side ----
  input  snoop_req_t  snp_req_i,
  output snoop_rsp_t  snp_rsp_o,
  output flush_t      flush_o,

  // ---- Debug / verification peek port (combinational, no side effects) ----
  input  addr_t       dbg_addr_i,
  output logic        dbg_hit_o,
  output coh_state_e  dbg_state_o,
  output line_t       dbg_line_o
);

  localparam int SETS  = SIZE_BYTES / (LINE_BYTES * WAYS);
  localparam int IDX_W = $clog2(SETS);
  localparam int WAY_W = $clog2(WAYS);
  localparam int TAG_W = ADDR_W - IDX_W - LINE_OFF_W;

  // ---- tag/state array wires ----
  logic [IDX_W-1:0] p_idx, s_idx, p_w_idx, s_w_idx;
  logic [TAG_W-1:0] p_tag   [WAYS];
  logic [TAG_W-1:0] s_tag   [WAYS];
  coh_state_e       p_state [WAYS];
  coh_state_e       s_state [WAYS];
  logic             p_we, s_we, p_w_conflict;
  logic [WAY_W-1:0] p_w_way, s_w_way;
  logic [TAG_W-1:0] p_w_tag;
  coh_state_e       p_w_state, s_w_state;

  // ---- data array wires ----
  logic                  da_en, db_en;
  logic [LINE_BYTES-1:0] da_we, db_we;
  logic [IDX_W-1:0]      da_idx, db_idx;
  logic [WAY_W-1:0]      da_way, db_way;
  line_t                 da_wdata, db_wdata, da_rdata, db_rdata;

  // ---- replacement ----
  logic             lru_touch;
  logic [IDX_W-1:0] lru_touch_idx, lru_victim_idx;
  logic [WAY_W-1:0] lru_touch_way, lru_victim_way;

  // ---- proc <-> snoop interlock ----
  logic             snp_busy;

  dc_proc_ctrl #(.WAYS(WAYS), .SETS(SETS)) u_proc (
    .clk, .rst_n, .core_id_i,
    .cpu_req_i, .cpu_we_i, .cpu_be_i, .cpu_addr_i, .cpu_wdata_i, .cpu_ack_o, .cpu_rdata_o,
    .arb_req_o, .arb_gnt_i, .bus_req_o, .bus_rsp_i,
    .snp_busy_i     (snp_busy),
    .p_idx_o        (p_idx),   .p_tag_i (p_tag), .p_state_i (p_state),
    .p_we_o         (p_we),    .p_w_idx_o (p_w_idx), .p_w_way_o (p_w_way),
    .p_w_tag_o      (p_w_tag), .p_w_state_o (p_w_state), .p_w_conflict_i (p_w_conflict),
    .da_en_o (da_en), .da_we_o (da_we), .da_idx_o (da_idx), .da_way_o (da_way),
    .da_wdata_o (da_wdata), .da_rdata_i (da_rdata),
    .lru_touch_o (lru_touch), .lru_touch_idx_o (lru_touch_idx), .lru_touch_way_o (lru_touch_way),
    .lru_victim_idx_o (lru_victim_idx), .lru_victim_way_i (lru_victim_way)
  );

  dc_snoop_ctrl #(.WAYS(WAYS), .SETS(SETS)) u_snoop (
    .clk, .rst_n,
    .snp_req_i, .snp_rsp_o, .flush_o,
    .snp_busy_o (snp_busy),
    .s_idx_o (s_idx), .s_tag_i (s_tag), .s_state_i (s_state),
    .s_we_o (s_we), .s_w_idx_o (s_w_idx), .s_w_way_o (s_w_way), .s_w_state_o (s_w_state),
    .db_en_o (db_en), .db_we_o (db_we), .db_idx_o (db_idx), .db_way_o (db_way),
    .db_wdata_o (db_wdata), .db_rdata_i (db_rdata)
  );

  dc_tag_state_array #(.WAYS(WAYS), .SETS(SETS), .TAG_W(TAG_W)) u_tags (
    .clk, .rst_n,
    .p_idx_i (p_idx), .p_tag_o (p_tag), .p_state_o (p_state),
    .s_idx_i (s_idx), .s_tag_o (s_tag), .s_state_o (s_state),
    .p_we_i (p_we), .p_w_idx_i (p_w_idx), .p_w_way_i (p_w_way),
    .p_w_tag_i (p_w_tag), .p_w_state_i (p_w_state), .p_w_conflict_o (p_w_conflict),
    .s_we_i (s_we), .s_w_idx_i (s_w_idx), .s_w_way_i (s_w_way), .s_w_state_i (s_w_state),
    .dbg_addr_i, .dbg_hit_o, .dbg_state_o, .dbg_way_o ()
  );

  dc_data_array #(.WAYS(WAYS), .SETS(SETS)) u_data (
    .clk,
    .a_en_i (da_en), .a_we_i (da_we), .a_idx_i (da_idx), .a_way_i (da_way),
    .a_wdata_i (da_wdata), .a_rdata_o (da_rdata),
    .b_en_i (db_en), .b_we_i (db_we), .b_idx_i (db_idx), .b_way_i (db_way),
    .b_wdata_i (db_wdata), .b_rdata_o (db_rdata)
  );

  dc_plru #(.WAYS(WAYS), .SETS(SETS)) u_plru (
    .clk, .rst_n,
    .touch_i (lru_touch), .touch_idx_i (lru_touch_idx), .touch_way_i (lru_touch_way),
    .victim_idx_i (lru_victim_idx), .victim_way_o (lru_victim_way)
  );

  // Debug line read is a simulation-only backdoor (hierarchical read of the
  // data array in the testbench is also fine). Tied off in the skeleton.
  assign dbg_line_o = '0;

endmodule
