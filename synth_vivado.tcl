# ============================================================
# synth_vivado.tcl - optional vendor synthesis template.
#
# NOT VERIFIED in this environment (no Vivado installed). On a
# Windows machine with Vivado, run from a Vivado command prompt:
#   vivado -mode batch -source synth_vivado.tcl
#
# It runs out-of-context synthesis of frame_delivery for a generic
# UltraScale part and reports utilization. Replace the part number
# with your target device.
# ============================================================
read_verilog -sv [glob rtl/frame_fifo.sv rtl/frame_arbiter.sv rtl/frame_delivery.sv]
synth_design -top frame_delivery -part xcu250-figd2104-2L-e -mode out_of_context
# Latch audit: an empty report means no latches were inferred.
report_utilization -file work/vivado_utilization.rpt
set latches [all_latches]
if {[llength $latches] != 0} {
    puts "ERROR: inferred latches: $latches"
    exit 1
}
puts "Vivado latch audit: 0 latches"
write_checkpoint -force work/frame_delivery.dcp
