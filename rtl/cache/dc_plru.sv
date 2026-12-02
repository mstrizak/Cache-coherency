// dc_plru.sv
//
// Tree pseudo-LRU, one (WAYS-1)-bit tree per set.
// touch_i marks (touch_idx_i, touch_way_i) as most recently used.
// victim_way_o is the PLRU way of set victim_idx_i (combinational).
// The processor side prefers an ST_I way over the PLRU victim.

module dc_plru #(
  parameter int WAYS  = 4,
  parameter int SETS  = 32,
  localparam int IDX_W = $clog2(SETS),
  localparam int WAY_W = $clog2(WAYS)
) (
  input  logic             clk,
  input  logic             rst_n,
  input  logic             touch_i,
  input  logic [IDX_W-1:0] touch_idx_i,
  input  logic [WAY_W-1:0] touch_way_i,
  input  logic [IDX_W-1:0] victim_idx_i,
  output logic [WAY_W-1:0] victim_way_o
);

  // TODO(stage 3): implement. Output tied off so the skeleton lints.
  assign victim_way_o = '0;

endmodule
