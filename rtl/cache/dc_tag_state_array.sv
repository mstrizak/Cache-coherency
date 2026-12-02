// dc_tag_state_array.sv
//
// Tags and Dragon state for every set/way, in flip-flops so the processor
// side (port P) and the snoop side (port S) can both read combinationally in
// the same cycle.
//
// Writes: port P writes tag + state (fill, local state change),
//         port S writes state only (snoop transition).
// If both write the same set+way in one cycle, S wins and p_w_conflict_o is
// raised so the processor side retries.
// Reset: all ways ST_I.

module dc_tag_state_array
  import dragon_pkg::*;
#(
  parameter int WAYS  = 4,
  parameter int SETS  = 32,
  parameter int TAG_W = 23,
  localparam int IDX_W = $clog2(SETS),
  localparam int WAY_W = $clog2(WAYS)
) (
  input  logic             clk,
  input  logic             rst_n,

  // Read port P (processor)
  input  logic [IDX_W-1:0] p_idx_i,
  output logic [TAG_W-1:0] p_tag_o   [WAYS],
  output coh_state_e       p_state_o [WAYS],
  // Read port S (snoop)
  input  logic [IDX_W-1:0] s_idx_i,
  output logic [TAG_W-1:0] s_tag_o   [WAYS],
  output coh_state_e       s_state_o [WAYS],

  // Write port P
  input  logic             p_we_i,
  input  logic [IDX_W-1:0] p_w_idx_i,
  input  logic [WAY_W-1:0] p_w_way_i,
  input  logic [TAG_W-1:0] p_w_tag_i,
  input  coh_state_e       p_w_state_i,
  output logic             p_w_conflict_o,
  // Write port S (priority)
  input  logic             s_we_i,
  input  logic [IDX_W-1:0] s_w_idx_i,
  input  logic [WAY_W-1:0] s_w_way_i,
  input  coh_state_e       s_w_state_i,

  // Debug lookup
  input  addr_t            dbg_addr_i,
  output logic             dbg_hit_o,
  output coh_state_e       dbg_state_o,
  output logic [WAY_W-1:0] dbg_way_o
);

  // TODO(stage 3): implement. Outputs tied off so the skeleton lints.
  always_comb begin
    for (int w = 0; w < WAYS; w++) begin
      p_tag_o[w]   = '0;
      p_state_o[w] = ST_I;
      s_tag_o[w]   = '0;
      s_state_o[w] = ST_I;
    end
  end
  assign p_w_conflict_o = 1'b0;
  assign dbg_hit_o      = 1'b0;
  assign dbg_state_o    = ST_I;
  assign dbg_way_o      = '0;

endmodule
