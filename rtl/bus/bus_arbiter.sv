// bus_arbiter.sv
//
// Round-robin arbiter for the coherent bus.
//  * gnt_o is one-hot (or zero).
//  * Once granted, the grant is held until done_i (end of transaction), so a
//    transaction is atomic: no other master can start in between.
//  * The last granted master gets the lowest priority next time, so every
//    request is granted within N transactions (fairness, checked by an SVA).
// The grant order is the global order of all coherence events.

module bus_arbiter #(
  parameter int N = 2
) (
  input  logic         clk,
  input  logic         rst_n,
  input  logic [N-1:0] req_i,
  input  logic         done_i,     // current transaction finished
  output logic [N-1:0] gnt_o,
  output logic         busy_o      // a grant is active
);

  // TODO(stage 2): implement. Outputs tied off so the skeleton lints.
  assign gnt_o  = '0;
  assign busy_o = 1'b0;

endmodule
