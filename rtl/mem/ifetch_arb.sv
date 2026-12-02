// ifetch_arb.sv
//
// Round-robin arbiter that lets the N private I-caches share port B of
// main_mem for line refills. I-caches are NOT coherent: code is read-only
// (no self-modifying code), so no snooping is needed on this path.
// Uses the existing icache memory interface (mem_req_o / mem_addr_o /
// mem_valid_i / mem_inst_i): mem_req is held until mem_valid.

module ifetch_arb
  import dragon_pkg::*;
#(
  parameter int N = 2
) (
  input  logic     clk,
  input  logic     rst_n,

  // From each icache
  input  logic     ic_req_i   [N],
  input  addr_t    ic_addr_i  [N],
  output logic     ic_valid_o [N],
  output line_t    ic_line_o  [N],

  // To main_mem port B
  output mem_req_t mem_req_o,
  input  logic     mem_ready_i,
  input  mem_rsp_t mem_rsp_i
);

  // TODO(stage 4): implement. Outputs tied off so the skeleton lints.
  always_comb begin
    for (int i = 0; i < N; i++) begin
      ic_valid_o[i] = 1'b0;
      ic_line_o[i]  = '0;
    end
  end
  assign mem_req_o = '0;

endmodule
