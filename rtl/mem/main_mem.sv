// main_mem.sv
//
// Shared main memory holding one image (code + data), line-wide (128-bit).
// Spec: docs/mas/main_mem.md
//
//   Port A: coherent data traffic from bus_interconnect (BUSRD fills, WB).
//   Port B: instruction refills from ifetch_arb.
//
// Each port: request accepted when req.valid && ready; rsp.valid (1 cycle)
// comes L cycles after the accept, LAT_MIN <= L <= LAT_MAX. L is random in
// simulation and LAT_MIN under SYNTHESIS. With L = 1 a port is fully
// pipelined; with L > 1 it has one outstanding request.
// Collision rule: read-first (a read in the same cycle as a write to the same
// line, on either port, returns the old line). Writes return an ack
// (rsp.valid) with undefined rdata.
// Initialised from INIT_FILE with $readmemh (one 128-bit line per text line).
// The array is written in the Vivado true-dual-port RAM template style so it
// maps to BRAM.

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

  localparam int LINES = MEM_BYTES / LINE_BYTES;
  localparam int IDX_W = $clog2(LINES);
  localparam int LAT_W = 8;

  // ---------------------------------------------------------------------------
  // Storage
  // ---------------------------------------------------------------------------
  line_t mem [LINES];

  initial begin
    if (INIT_FILE != "") $readmemh(INIT_FILE, mem);
  end

  // ---------------------------------------------------------------------------
  // Per-port controllers (index 0 = port A, 1 = port B)
  // ---------------------------------------------------------------------------
  mem_req_t         req      [2];
  logic             ready    [2];
  logic             acc_en   [2];   // array access this cycle
  logic             acc_we   [2];
  logic [IDX_W-1:0] acc_idx  [2];
  line_t            acc_wdata[2];
  logic             rsp_valid_q [2];
  line_t            rsp_rdata_q [2];

  assign req[0] = a_req_i;
  assign req[1] = b_req_i;

  // Latency for the next accepted request: random in simulation.
  function automatic logic [LAT_W-1:0] pick_lat();
`ifdef SYNTHESIS
    return LAT_W'(LAT_MIN);
`else
    if (LAT_MAX > LAT_MIN) return LAT_W'($urandom_range(LAT_MAX, LAT_MIN));
    else                   return LAT_W'(LAT_MIN);
`endif
  endfunction

  typedef enum logic {S_IDLE, S_WAIT} port_state_e;

  for (genvar p = 0; p < 2; p++) begin : g_port
    port_state_e      state;
    logic [LAT_W-1:0] cnt;
    logic [LAT_W-1:0] lat_next;   // latency the next accepted request gets
    /* verilator lint_off UNUSEDSIGNAL */
    mem_req_t         held;       // held.valid is not needed
    /* verilator lint_on UNUSEDSIGNAL */
    logic             accept;

    assign ready[p] = (state == S_IDLE);
    assign accept   = req[p].valid && ready[p];

    // Access now: either an L = 1 request being accepted, or a waiting
    // request whose counter has run out.
    always_comb begin
      acc_en[p]    = 1'b0;
      acc_we[p]    = 1'b0;
      acc_idx[p]   = req[p].addr[LINE_OFF_W +: IDX_W];
      acc_wdata[p] = req[p].wdata;
      if (state == S_IDLE && accept && lat_next == LAT_W'(1)) begin
        acc_en[p] = 1'b1;
        acc_we[p] = req[p].we;
      end else if (state == S_WAIT && cnt == LAT_W'(1)) begin
        acc_en[p]    = 1'b1;
        acc_we[p]    = held.we;
        acc_idx[p]   = held.addr[LINE_OFF_W +: IDX_W];
        acc_wdata[p] = held.wdata;
      end
    end

    always_ff @(posedge clk or negedge rst_n) begin
      if (!rst_n) begin
        state          <= S_IDLE;
        cnt            <= '0;
        lat_next       <= pick_lat();
        held           <= '0;
        rsp_valid_q[p] <= 1'b0;
      end else begin
        rsp_valid_q[p] <= acc_en[p];
        if (accept) begin
          lat_next <= pick_lat();
          if (lat_next > LAT_W'(1)) begin
            state <= S_WAIT;
            cnt   <= lat_next - LAT_W'(1);
            held  <= req[p];
          end
        end else if (state == S_WAIT) begin
          if (cnt == LAT_W'(1)) state <= S_IDLE;
          else                  cnt   <= cnt - LAT_W'(1);
        end
      end
    end
  end

  // ---------------------------------------------------------------------------
  // True dual-port array, read-first. One process per port (Vivado TDP
  // template); both write the shared array with non-blocking assignments, so
  // any read in the same cycle sees the old contents.
  // ---------------------------------------------------------------------------
  /* verilator lint_off MULTIDRIVEN */
  always @(posedge clk) begin
    if (acc_en[0]) begin
      rsp_rdata_q[0] <= mem[acc_idx[0]];
      if (acc_we[0]) mem[acc_idx[0]] <= acc_wdata[0];
    end
  end

  always @(posedge clk) begin
    if (acc_en[1]) begin
      rsp_rdata_q[1] <= mem[acc_idx[1]];
      if (acc_we[1]) mem[acc_idx[1]] <= acc_wdata[1];
    end
  end
  /* verilator lint_on MULTIDRIVEN */

  assign a_ready_o     = ready[0];
  assign a_rsp_o.valid = rsp_valid_q[0];
  assign a_rsp_o.rdata = rsp_rdata_q[0];
  assign b_ready_o     = ready[1];
  assign b_rsp_o.valid = rsp_valid_q[1];
  assign b_rsp_o.rdata = rsp_rdata_q[1];

  // ---------------------------------------------------------------------------
  // Simulation checks (MAS section 8)
  // ---------------------------------------------------------------------------
`ifndef SYNTHESIS
  initial begin  // A4
    if (LAT_MIN < 1 || LAT_MAX < LAT_MIN || LAT_MAX > 255)
      $fatal(1, "main_mem: bad latency parameters LAT_MIN=%0d LAT_MAX=%0d", LAT_MIN, LAT_MAX);
    if (MEM_BYTES < LINE_BYTES || (MEM_BYTES & (MEM_BYTES - 1)) != 0)
      $fatal(1, "main_mem: MEM_BYTES=%0d must be a power of 2 and >= %0d", MEM_BYTES, LINE_BYTES);
  end

  /* verilator lint_off SYNCASYNCNET */
  always @(posedge clk) begin
    if (rst_n) begin
      for (int p = 0; p < 2; p++) begin
        if (req[p].valid) begin
          // A1
          if (req[p].addr[LINE_OFF_W-1:0] != '0)
            $error("main_mem: port %0d unaligned address 0x%08x", p, req[p].addr);
          // A2
          if (req[p].addr >= ADDR_W'(MEM_BYTES))
            $error("main_mem: port %0d address 0x%08x out of range", p, req[p].addr);
        end
      end
      // A3
      if (acc_en[0] && acc_en[1] && acc_we[0] && acc_we[1] && acc_idx[0] == acc_idx[1])
        $error("main_mem: both ports write line %0d in the same cycle", acc_idx[0]);
    end
  end
  /* verilator lint_on SYNCASYNCNET */
`endif

endmodule
