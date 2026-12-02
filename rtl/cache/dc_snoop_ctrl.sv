// dc_snoop_ctrl.sv
//
// Snoop side of the Dragon D-cache.
//
// Role (on snp_req_i.valid, tag lookup through port S):
//   BUSRD  hit E      -> shared=1, state E  -> Sc
//          hit Sc     -> shared=1
//          hit M/Sm   -> shared=1, owner=1, read line (port B), drive flush_o,
//                        state M -> Sm (Sm stays Sm). Memory is NOT updated.
//   BUSUPD hit Sc     -> shared=1, write word with byte enables (port B)
//          hit Sm     -> shared=1, write word, state Sm -> Sc (writer becomes owner)
//          hit E/M    -> impossible: assertion failure
//   miss              -> shared=0, owner=0
// snp_rsp_o is valid exactly SNOOP_LAT cycles after snp_req_i.valid.
// snp_busy_o is high in any cycle the snoop side writes state or data, so the
// processor side retries (snoop has priority).

module dc_snoop_ctrl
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

  input  snoop_req_t            snp_req_i,
  output snoop_rsp_t            snp_rsp_o,
  output flush_t                flush_o,
  output logic                  snp_busy_o,

  // Tag/state array, port S
  output logic [IDX_W-1:0]      s_idx_o,
  input  logic [TAG_W-1:0]      s_tag_i   [WAYS],
  input  coh_state_e            s_state_i [WAYS],
  output logic                  s_we_o,
  output logic [IDX_W-1:0]      s_w_idx_o,
  output logic [WAY_W-1:0]      s_w_way_o,
  output coh_state_e            s_w_state_o,

  // Data array, port B (1-cycle read latency)
  output logic                  db_en_o,
  output logic [LINE_BYTES-1:0] db_we_o,
  output logic [IDX_W-1:0]      db_idx_o,
  output logic [WAY_W-1:0]      db_way_o,
  output line_t                 db_wdata_o,
  input  line_t                 db_rdata_i
);

  // TODO(stage 3): implement. Outputs tied off so the skeleton lints.
  assign snp_rsp_o   = '0;
  assign flush_o     = '0;
  assign snp_busy_o  = 1'b0;
  assign s_idx_o     = '0;
  assign s_we_o      = 1'b0;
  assign s_w_idx_o   = '0;
  assign s_w_way_o   = '0;
  assign s_w_state_o = ST_I;
  assign db_en_o     = 1'b0;
  assign db_we_o     = '0;
  assign db_idx_o    = '0;
  assign db_way_o    = '0;
  assign db_wdata_o  = '0;

endmodule
