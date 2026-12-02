// tb_main_mem.sv
// Thin wrapper that flattens the packed-struct ports of main_mem so cocotb
// can drive them as plain signals. No logic.

module tb_main_mem
  import dragon_pkg::*;
#(
  parameter int    MEM_BYTES = 4096,
  parameter string INIT_FILE = "",
  parameter int    LAT_MIN   = 1,
  parameter int    LAT_MAX   = 1
) (
  input  logic  clk,
  input  logic  rst_n,
  // port A
  input  logic  a_valid,
  input  logic  a_we,
  input  addr_t a_addr,
  input  line_t a_wdata,
  output logic  a_ready,
  output logic  a_rsp_valid,
  output line_t a_rsp_rdata,
  // port B
  input  logic  b_valid,
  input  logic  b_we,
  input  addr_t b_addr,
  input  line_t b_wdata,
  output logic  b_ready,
  output logic  b_rsp_valid,
  output line_t b_rsp_rdata
);

  mem_req_t a_req, b_req;
  mem_rsp_t a_rsp, b_rsp;

  assign a_req = '{valid: a_valid, we: a_we, addr: a_addr, wdata: a_wdata};
  assign b_req = '{valid: b_valid, we: b_we, addr: b_addr, wdata: b_wdata};

  main_mem #(
    .MEM_BYTES (MEM_BYTES),
    .INIT_FILE (INIT_FILE),
    .LAT_MIN   (LAT_MIN),
    .LAT_MAX   (LAT_MAX)
  ) dut (
    .clk, .rst_n,
    .a_req_i (a_req), .a_ready_o (a_ready), .a_rsp_o (a_rsp),
    .b_req_i (b_req), .b_ready_o (b_ready), .b_rsp_o (b_rsp)
  );

  assign a_rsp_valid = a_rsp.valid;
  assign a_rsp_rdata = a_rsp.rdata;
  assign b_rsp_valid = b_rsp.valid;
  assign b_rsp_rdata = b_rsp.rdata;

endmodule
