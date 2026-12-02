// dc_data_array.sv
//
// Cache line storage. True dual-port RAM (maps to BRAM on 7-series FPGAs),
// one line per (set, way), byte-write enables across the whole line so the
// same port can write one word (store, BusUpd) or a whole line (fill).
// Synchronous read: rdata is valid one cycle after en.
//   Port A: processor side.   Port B: snoop side (Flush read, BusUpd write).
// Same-address write on both ports in one cycle must not happen (the
// controllers guarantee it via snp_busy); an assertion checks it.

module dc_data_array
  import dragon_pkg::*;
#(
  parameter int WAYS  = 4,
  parameter int SETS  = 32,
  localparam int IDX_W = $clog2(SETS),
  localparam int WAY_W = $clog2(WAYS)
) (
  input  logic                  clk,

  input  logic                  a_en_i,
  input  logic [LINE_BYTES-1:0] a_we_i,
  input  logic [IDX_W-1:0]      a_idx_i,
  input  logic [WAY_W-1:0]      a_way_i,
  input  line_t                 a_wdata_i,
  output line_t                 a_rdata_o,

  input  logic                  b_en_i,
  input  logic [LINE_BYTES-1:0] b_we_i,
  input  logic [IDX_W-1:0]      b_idx_i,
  input  logic [WAY_W-1:0]      b_way_i,
  input  line_t                 b_wdata_i,
  output line_t                 b_rdata_o
);

  // TODO(stage 3): implement. Outputs tied off so the skeleton lints.
  assign a_rdata_o = '0;
  assign b_rdata_o = '0;

endmodule
