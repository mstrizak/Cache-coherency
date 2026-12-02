// Lint-only stand-in for the VHDL core (rtl/RV32IM/TOP_RISCV.vhd) with the
// port changes proposed in docs/interfaces.md. Not used in real simulation.
module TOP_RISCV (
  input  logic        clk,
  input  logic        reset,               // active low
  input  logic [31:0] hart_id_i,           // NEW
  output logic [31:0] instr_mem_address_o,
  input  logic [31:0] instr_mem_read_i,
  output logic        instr_mem_req_o,
  input  logic        instr_mem_valid_i,
  output logic [31:0] data_mem_address_o,
  input  logic [31:0] data_mem_read_i,
  output logic [31:0] data_mem_write_o,
  output logic [3:0]  data_mem_we_o,
  output logic        data_mem_re_o,       // NEW
  input  logic        data_mem_ack_i       // NEW
);
  assign instr_mem_address_o = '0;
  assign instr_mem_req_o     = 1'b0;
  assign data_mem_address_o  = '0;
  assign data_mem_write_o    = '0;
  assign data_mem_we_o       = '0;
  assign data_mem_re_o       = 1'b0;
endmodule
