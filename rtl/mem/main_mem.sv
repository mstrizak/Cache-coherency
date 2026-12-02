// main_mem.sv
//
// Shared main memory holding one image (code + data), line-wide (128-bit).
// Two independent ports:
//   Port A: coherent data traffic from bus_interconnect (BUSRD fills, WB).
//   Port B: instruction refills from ifetch_arb (read-only in practice).
// Each port: request valid/ready, then rsp.valid after a latency of
// LAT_MIN..LAT_MAX cycles (random in simulation, to shake out timing bugs).
// Writes also return rsp.valid (acknowledge). Responses are in order.
// Initialised from INIT_FILE with $readmemh (word-per-line hex from objcopy).
// Simulation model first; on FPGA it maps to BRAM with LAT_MIN = LAT_MAX = 1.

module main_mem
  import dragon_pkg::*;
#(
  parameter int    MEM_BYTES = 64 * 1024,
  parameter string INIT_FILE = "",
  parameter int    LAT_MIN   = 1,
  parameter int    LAT_MAX   = 1
) (
  input  logic     clk,
  input  logic     rst_n,

  input  mem_req_t a_req_i,
  output logic     a_ready_o,
  output mem_rsp_t a_rsp_o,

  input  mem_req_t b_req_i,
  output logic     b_ready_o,
  output mem_rsp_t b_rsp_o
);

  // TODO(stage 1): implement. Outputs tied off so the skeleton lints.
  assign a_ready_o = 1'b0;
  assign a_rsp_o   = '0;
  assign b_ready_o = 1'b0;
  assign b_rsp_o   = '0;

endmodule
