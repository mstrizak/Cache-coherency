// sim_ctrl.sv
//
// Uncached MMIO block (addresses >= MMIO_BASE), used by test programs.
//   0xF000_0000 + 4*hart : TOHOST[hart]  write 1 = pass, other != 0 = fail code
//   0xF000_0100          : PUTCHAR       write low byte -> printed by testbench
//   0xF000_0200          : CYCLE         read free-running cycle counter
// done_o[h] goes high when hart h writes TOHOST. The testbench ends the run
// when all harts are done. Simulation / bring-up only (on FPGA, PUTCHAR can
// become a UART).

module sim_ctrl
  import dragon_pkg::*;
#(
  parameter int N = 2
) (
  input  logic  clk,
  input  logic  rst_n,

  input  logic  mmio_req_i   [N],   // held until ack
  input  logic  mmio_we_i    [N],
  input  be_t   mmio_be_i    [N],
  input  addr_t mmio_addr_i  [N],
  input  word_t mmio_wdata_i [N],
  output logic  mmio_ack_o   [N],
  output word_t mmio_rdata_o [N],

  output logic  done_o       [N],
  output word_t tohost_o     [N],
  output logic  putchar_valid_o,
  output logic [7:0] putchar_o
);

  // TODO(stage 4): implement. Outputs tied off so the skeleton lints.
  always_comb begin
    for (int i = 0; i < N; i++) begin
      mmio_ack_o[i]   = 1'b0;
      mmio_rdata_o[i] = '0;
      done_o[i]       = 1'b0;
      tohost_o[i]     = '0;
    end
  end
  assign putchar_valid_o = 1'b0;
  assign putchar_o       = '0;

endmodule
