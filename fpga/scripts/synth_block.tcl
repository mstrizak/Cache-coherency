# synth_block.tcl - out-of-context synthesis of one block on the Zynq-7020
# (docs/flow.md, step 5). Run from the repository root:
#
#   vivado -mode batch -source fpga/scripts/synth_block.tcl -tclargs main_mem [period_ns]
#
# Writes utilisation and timing reports to fpga/build/<block>/. Copy the
# numbers into docs/metrics.md.

set part   xc7z020clg400-1
set block  [lindex $argv 0]
set period [expr {[llength $argv] > 1 ? [lindex $argv 1] : 10.0}]

# Sources per block (dragon_pkg is always read first). Add an entry per block.
set sources [dict create \
  main_mem    {rtl/mem/main_mem.sv} \
  bus_arbiter {rtl/bus/bus_arbiter.sv} \
]
if {![dict exists $sources $block]} {
  puts "ERROR: unknown block '$block'. Known: [dict keys $sources]"
  exit 1
}

set out fpga/build/$block
file mkdir $out

read_verilog -sv rtl/pkg/dragon_pkg.sv
foreach f [dict get $sources $block] { read_verilog -sv $f }

synth_design -top $block -part $part -mode out_of_context
create_clock -name clk -period $period [get_ports clk]

report_utilization    -file $out/utilization.rpt
report_timing_summary -file $out/timing.rpt
report_ram_utilization -file $out/ram.rpt
check_timing          -file $out/check_timing.rpt

set wns [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -setup]]
puts "RESULT block=$block period=${period}ns WNS=${wns}ns"
puts "Reports in $out/"
