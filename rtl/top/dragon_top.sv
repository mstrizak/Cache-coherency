// dragon_top.sv
//
// N-core Dragon-coherent system:
//
//   core_tile[0..N-1] --coherent bus--> bus_interconnect --port A--> main_mem
//   core_tile[0..N-1] --I$ refills----> ifetch_arb -------port B--> main_mem
//   core_tile[0..N-1] --uncached MMIO--> sim_ctrl
//
// See docs/interfaces.md for the block diagram and every signal.

module dragon_top
  import dragon_pkg::*;
#(
  parameter int    N_CORES   = 2,
  parameter int    MEM_BYTES = 64 * 1024,
  parameter string INIT_FILE = "",
  parameter int    MEM_LAT_MIN = 1,
  parameter int    MEM_LAT_MAX = 1
) (
  input  logic       clk,
  input  logic       rst_n,

  // Test status
  output logic       done_o   [N_CORES],
  output word_t      tohost_o [N_CORES],
  output logic       putchar_valid_o,
  output logic [7:0] putchar_o,

  // Debug peek into every D-cache (same address to all)
  input  addr_t      dbg_addr_i,
  output logic       dbg_hit_o   [N_CORES],
  output coh_state_e dbg_state_o [N_CORES],
  output line_t      dbg_line_o  [N_CORES],

  // Bus trace for monitors
  output logic       trace_valid_o,
  output bus_req_t   trace_req_o,
  output core_id_t   trace_src_o,
  output logic       trace_shared_o,
  output logic       trace_owner_o
);

  // Coherent bus
  logic       arb_req [N_CORES];
  logic       arb_gnt [N_CORES];
  bus_req_t   bus_req [N_CORES];
  bus_rsp_t   bus_rsp [N_CORES];
  snoop_req_t snp_req [N_CORES];
  snoop_rsp_t snp_rsp [N_CORES];
  flush_t     flush   [N_CORES];

  // I-cache refills
  logic  ic_req   [N_CORES];
  addr_t ic_addr  [N_CORES];
  logic  ic_valid [N_CORES];
  line_t ic_line  [N_CORES];

  // MMIO
  logic  mmio_req   [N_CORES];
  logic  mmio_we    [N_CORES];
  be_t   mmio_be    [N_CORES];
  addr_t mmio_addr  [N_CORES];
  word_t mmio_wdata [N_CORES];
  logic  mmio_ack   [N_CORES];
  word_t mmio_rdata [N_CORES];

  // Memory ports
  mem_req_t mem_a_req, mem_b_req;
  mem_rsp_t mem_a_rsp, mem_b_rsp;
  logic     mem_a_ready, mem_b_ready;

  for (genvar i = 0; i < N_CORES; i++) begin : g_tile
    core_tile u_tile (
      .clk, .rst_n,
      .hart_id_i    (core_id_t'(i)),
      .ic_req_o     (ic_req[i]),   .ic_addr_o (ic_addr[i]),
      .ic_valid_i   (ic_valid[i]), .ic_line_i (ic_line[i]),
      .arb_req_o    (arb_req[i]),  .arb_gnt_i (arb_gnt[i]),
      .bus_req_o    (bus_req[i]),  .bus_rsp_i (bus_rsp[i]),
      .snp_req_i    (snp_req[i]),  .snp_rsp_o (snp_rsp[i]), .flush_o (flush[i]),
      .mmio_req_o   (mmio_req[i]), .mmio_we_o (mmio_we[i]), .mmio_be_o (mmio_be[i]),
      .mmio_addr_o  (mmio_addr[i]), .mmio_wdata_o (mmio_wdata[i]),
      .mmio_ack_i   (mmio_ack[i]), .mmio_rdata_i (mmio_rdata[i]),
      .dbg_addr_i,
      .dbg_hit_o    (dbg_hit_o[i]), .dbg_state_o (dbg_state_o[i]), .dbg_line_o (dbg_line_o[i])
    );
  end

  bus_interconnect #(.N(N_CORES)) u_bus (
    .clk, .rst_n,
    .m_arb_req_i (arb_req), .m_arb_gnt_o (arb_gnt),
    .m_bus_req_i (bus_req), .m_bus_rsp_o (bus_rsp),
    .snp_req_o   (snp_req), .snp_rsp_i   (snp_rsp), .flush_i (flush),
    .mem_req_o   (mem_a_req), .mem_ready_i (mem_a_ready), .mem_rsp_i (mem_a_rsp),
    .trace_valid_o, .trace_req_o, .trace_src_o, .trace_shared_o, .trace_owner_o
  );

  ifetch_arb #(.N(N_CORES)) u_ifetch (
    .clk, .rst_n,
    .ic_req_i (ic_req), .ic_addr_i (ic_addr), .ic_valid_o (ic_valid), .ic_line_o (ic_line),
    .mem_req_o (mem_b_req), .mem_ready_i (mem_b_ready), .mem_rsp_i (mem_b_rsp)
  );

  main_mem #(
    .MEM_BYTES (MEM_BYTES), .INIT_FILE (INIT_FILE),
    .LAT_MIN (MEM_LAT_MIN), .LAT_MAX (MEM_LAT_MAX)
  ) u_mem (
    .clk, .rst_n,
    .a_req_i (mem_a_req), .a_ready_o (mem_a_ready), .a_rsp_o (mem_a_rsp),
    .b_req_i (mem_b_req), .b_ready_o (mem_b_ready), .b_rsp_o (mem_b_rsp)
  );

  sim_ctrl #(.N(N_CORES)) u_sim (
    .clk, .rst_n,
    .mmio_req_i (mmio_req), .mmio_we_i (mmio_we), .mmio_be_i (mmio_be),
    .mmio_addr_i (mmio_addr), .mmio_wdata_i (mmio_wdata),
    .mmio_ack_o (mmio_ack), .mmio_rdata_o (mmio_rdata),
    .done_o, .tohost_o, .putchar_valid_o, .putchar_o
  );

endmodule
