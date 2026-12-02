// bus_interconnect.sv
//
// Atomic snooping bus. Owns the arbiter and sequences every transaction:
//
//   ARB   : bus_arbiter grants one master (held until DONE)
//   REQ   : latch the granted master's bus_req (cmd, addr, payload)
//   SNOOP : BUSRD/BUSUPD -> send snp_req to all caches except the requester,
//           collect snp_rsp after SNOOP_LAT cycles: shared = OR, owner = OR
//   DATA  : BUSRD + owner    -> wait for that cache's flush_i, memory inhibited
//           BUSRD + no owner -> read line from memory (mem port)
//           BUSUPD           -> nothing (memory is NOT updated in Dragon)
//           WB               -> write line to memory (not snooped)
//   DONE  : 1-cycle m_bus_rsp_o.done to the requester with shared + data,
//           arbiter released.
//
// This block also plays the "memory controller" role from the plan: it only
// sends a BUSRD to memory when no cache asserted owner.
// All "wired-OR" lines are OR-reductions and muxes, no tri-states.

module bus_interconnect
  import dragon_pkg::*;
#(
  parameter int N = 2
) (
  input  logic        clk,
  input  logic        rst_n,

  // Master side, one per cache
  input  logic        m_arb_req_i [N],
  output logic        m_arb_gnt_o [N],
  input  bus_req_t    m_bus_req_i [N],
  output bus_rsp_t    m_bus_rsp_o [N],

  // Snoop side, one per cache
  output snoop_req_t  snp_req_o   [N],
  input  snoop_rsp_t  snp_rsp_i   [N],
  input  flush_t      flush_i     [N],

  // Main memory (port A of main_mem)
  output mem_req_t    mem_req_o,
  input  logic        mem_ready_i,
  input  mem_rsp_t    mem_rsp_i,

  // Trace (for monitors / scoreboard): one pulse per completed transaction
  output logic        trace_valid_o,
  output bus_req_t    trace_req_o,
  output core_id_t    trace_src_o,
  output logic        trace_shared_o,
  output logic        trace_owner_o
);

  // TODO(stage 2/3): implement. bus_arbiter is instantiated here.
  always_comb begin
    for (int i = 0; i < N; i++) begin
      m_arb_gnt_o[i] = 1'b0;
      m_bus_rsp_o[i] = '0;
      snp_req_o[i]   = '0;
    end
  end
  assign mem_req_o      = '0;
  assign trace_valid_o  = 1'b0;
  assign trace_req_o    = '0;
  assign trace_src_o    = '0;
  assign trace_shared_o = 1'b0;
  assign trace_owner_o  = 1'b0;

endmodule
