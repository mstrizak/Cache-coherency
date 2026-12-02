// dc_proc_ctrl.sv
//
// Processor side of the Dragon D-cache.
//
// Role:
//  * Accepts one CPU load/store at a time, looks up tags/state (port P).
//  * Hits:  load -> return word.  Store in E/M -> write locally (E->M), no bus.
//           Store in Sc/Sm -> request bus, issue BUSUPD, write the word locally
//           ONLY after the grant (race R1), next state = shared ? Sm : M.
//  * Misses: pick victim (invalid way first, else PLRU). If victim is M/Sm,
//           request bus and WB it. Then BUSRD the line -> E or Sc.
//           A store miss is a fill followed by a replay of the store as a hit
//           (race R5).
//  * At every grant, re-read tag/state: snoops may have changed it while
//    waiting (R1, R3). While this cache holds the bus no snoop can arrive.
//  * If snp_busy_i or p_w_conflict_i: snoop has priority this cycle, retry (R2, R4).
//
// Suggested FSM: IDLE, LOOKUP, UPD_REQ, UPD_WAIT, WB_REQ, WB_WAIT,
//                FILL_REQ, FILL_WAIT, FILL_WRITE, REPLAY, RESP.

module dc_proc_ctrl
  import dragon_pkg::*;
#(
  parameter int WAYS  = 4,
  parameter int SETS  = 32,
  localparam int IDX_W = $clog2(SETS),
  localparam int WAY_W = $clog2(WAYS),
  localparam int TAG_W = ADDR_W - IDX_W - LINE_OFF_W
) (
  input  logic                  clk,
  input  logic                  rst_n,
  input  core_id_t              core_id_i,

  // CPU port
  input  logic                  cpu_req_i,
  input  logic                  cpu_we_i,
  input  be_t                   cpu_be_i,
  input  addr_t                 cpu_addr_i,
  input  word_t                 cpu_wdata_i,
  output logic                  cpu_ack_o,
  output word_t                 cpu_rdata_o,

  // Bus master
  output logic                  arb_req_o,
  input  logic                  arb_gnt_i,
  output bus_req_t              bus_req_o,
  input  bus_rsp_t              bus_rsp_i,

  // Interlock from snoop side
  input  logic                  snp_busy_i,

  // Tag/state array, port P
  output logic [IDX_W-1:0]      p_idx_o,
  input  logic [TAG_W-1:0]      p_tag_i   [WAYS],
  input  coh_state_e            p_state_i [WAYS],
  output logic                  p_we_o,
  output logic [IDX_W-1:0]      p_w_idx_o,
  output logic [WAY_W-1:0]      p_w_way_o,
  output logic [TAG_W-1:0]      p_w_tag_o,
  output coh_state_e            p_w_state_o,
  input  logic                  p_w_conflict_i,

  // Data array, port A (1-cycle read latency)
  output logic                  da_en_o,
  output logic [LINE_BYTES-1:0] da_we_o,
  output logic [IDX_W-1:0]      da_idx_o,
  output logic [WAY_W-1:0]      da_way_o,
  output line_t                 da_wdata_o,
  input  line_t                 da_rdata_i,

  // Replacement
  output logic                  lru_touch_o,
  output logic [IDX_W-1:0]      lru_touch_idx_o,
  output logic [WAY_W-1:0]      lru_touch_way_o,
  output logic [IDX_W-1:0]      lru_victim_idx_o,
  input  logic [WAY_W-1:0]      lru_victim_way_i
);

  // TODO(stage 3): implement. Outputs tied off so the skeleton lints.
  assign cpu_ack_o        = 1'b0;
  assign cpu_rdata_o      = '0;
  assign arb_req_o        = 1'b0;
  assign bus_req_o        = '0;
  assign p_idx_o          = '0;
  assign p_we_o           = 1'b0;
  assign p_w_idx_o        = '0;
  assign p_w_way_o        = '0;
  assign p_w_tag_o        = '0;
  assign p_w_state_o      = ST_I;
  assign da_en_o          = 1'b0;
  assign da_we_o          = '0;
  assign da_idx_o         = '0;
  assign da_way_o         = '0;
  assign da_wdata_o       = '0;
  assign lru_touch_o      = 1'b0;
  assign lru_touch_idx_o  = '0;
  assign lru_touch_way_o  = '0;
  assign lru_victim_idx_o = '0;

endmodule
