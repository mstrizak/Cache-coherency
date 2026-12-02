// core_tile.sv
//
// One processor tile = RV32 core (VHDL, rtl/RV32IM) + private I-cache
// + private Dragon D-cache + uncached-MMIO decode.
//
//   core instr port  -> icache -> refill port (to ifetch_arb)
//   core data port   -> addr <  MMIO_BASE -> dcache_dragon -> coherent bus
//                    -> addr >= MMIO_BASE -> mmio port (to sim_ctrl), uncached
//
// Required core changes (see docs/interfaces.md, "TOP_RISCV changes"):
//   * new input  hart_id_i  -> read by the mhartid CSR
//   * new output data_mem_re_o (load request)
//   * new input  data_mem_ack_i: while (re | we) && !ack the whole pipeline
//     stalls (ORed into the existing stall_i path of hazard_unit);
//     data_mem_read_i is valid in the ack cycle.

module core_tile
  import dragon_pkg::*;
#(
  parameter int DC_SIZE_BYTES = 2048,
  parameter int DC_WAYS       = 4,
  parameter int IC_SETS       = 16,
  parameter int IC_WAYS       = 4
) (
  input  logic        clk,
  input  logic        rst_n,
  input  core_id_t    hart_id_i,

  // I-cache refill (to ifetch_arb)
  output logic        ic_req_o,
  output addr_t       ic_addr_o,
  input  logic        ic_valid_i,
  input  line_t       ic_line_i,

  // Coherent bus (to bus_interconnect)
  output logic        arb_req_o,
  input  logic        arb_gnt_i,
  output bus_req_t    bus_req_o,
  input  bus_rsp_t    bus_rsp_i,
  input  snoop_req_t  snp_req_i,
  output snoop_rsp_t  snp_rsp_o,
  output flush_t      flush_o,

  // Uncached MMIO (to sim_ctrl)
  output logic        mmio_req_o,
  output logic        mmio_we_o,
  output be_t         mmio_be_o,
  output addr_t       mmio_addr_o,
  output word_t       mmio_wdata_o,
  input  logic        mmio_ack_i,
  input  word_t       mmio_rdata_i,

  // Debug peek into the D-cache
  input  addr_t       dbg_addr_i,
  output logic        dbg_hit_o,
  output coh_state_e  dbg_state_o,
  output line_t       dbg_line_o
);

  // ---- core <-> icache ----
  addr_t imem_addr;
  word_t imem_rdata;
  logic  imem_req, imem_valid;

  // ---- core data port ----
  addr_t dmem_addr;
  word_t dmem_wdata, dmem_rdata;
  be_t   dmem_we;
  logic  dmem_re, dmem_ack;

  // ---- decoded data request ----
  logic  d_req, d_is_mmio;
  logic  dc_ack;
  word_t dc_rdata;

  TOP_RISCV u_core (
    .clk                 (clk),
    .reset               (rst_n),            // core reset is active low
    .hart_id_i           (32'(hart_id_i)),   // NEW
    .instr_mem_address_o (imem_addr),
    .instr_mem_read_i    (imem_rdata),
    .instr_mem_req_o     (imem_req),
    .instr_mem_valid_i   (imem_valid),
    .data_mem_address_o  (dmem_addr),
    .data_mem_read_i     (dmem_rdata),
    .data_mem_write_o    (dmem_wdata),
    .data_mem_we_o       (dmem_we),
    .data_mem_re_o       (dmem_re),          // NEW
    .data_mem_ack_i      (dmem_ack)          // NEW
  );

  icache #(
    .LINE_WIDTH (LINE_BITS),
    .WORD_WIDTH (XLEN),
    .NUM_WAYS   (IC_WAYS),
    .NUM_SETS   (IC_SETS),
    .ADDR_WIDTH (ADDR_W)
  ) u_icache (
    .clk         (clk),
    .rst_n       (rst_n),
    .cpu_addr_i  (imem_addr),
    .cpu_inst_o  (imem_rdata),
    .cpu_valid_o (imem_valid),
    .cpu_req_i   (imem_req),
    .mem_req_o   (ic_req_o),
    .mem_addr_o  (ic_addr_o),
    .mem_valid_i (ic_valid_i),
    .mem_inst_i  (ic_line_i)
  );

  // ---- address decode: cacheable vs MMIO ----
  assign d_req     = dmem_re | (|dmem_we);
  assign d_is_mmio = is_mmio(dmem_addr);

  dcache_dragon #(
    .SIZE_BYTES (DC_SIZE_BYTES),
    .WAYS       (DC_WAYS)
  ) u_dcache (
    .clk, .rst_n,
    .core_id_i   (hart_id_i),
    .cpu_req_i   (d_req & ~d_is_mmio),
    .cpu_we_i    (|dmem_we),
    .cpu_be_i    ((|dmem_we) ? dmem_we : 4'hF),
    .cpu_addr_i  (dmem_addr),
    .cpu_wdata_i (dmem_wdata),
    .cpu_ack_o   (dc_ack),
    .cpu_rdata_o (dc_rdata),
    .arb_req_o, .arb_gnt_i, .bus_req_o, .bus_rsp_i,
    .snp_req_i, .snp_rsp_o, .flush_o,
    .dbg_addr_i, .dbg_hit_o, .dbg_state_o, .dbg_line_o
  );

  assign mmio_req_o   = d_req & d_is_mmio;
  assign mmio_we_o    = |dmem_we;
  assign mmio_be_o    = (|dmem_we) ? dmem_we : 4'hF;
  assign mmio_addr_o  = dmem_addr;
  assign mmio_wdata_o = dmem_wdata;

  assign dmem_ack   = d_is_mmio ? mmio_ack_i   : dc_ack;
  assign dmem_rdata = d_is_mmio ? mmio_rdata_i : dc_rdata;

endmodule
