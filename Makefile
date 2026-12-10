# Local (Linux/macOS) convenience wrapper. Windows users use sim.bat / synth.bat.
RTL := rtl/frame_fifo.sv rtl/frame_arbiter.sv rtl/frame_delivery.sv
TB  := tb/tb_frame_delivery.sv

.PHONY: all sim synth clean

all: sim synth

work/sim.out: $(RTL) $(TB)
	mkdir -p work
	iverilog -g2012 -Wall -o $@ -s tb_frame_delivery $(RTL) $(TB)

sim: work/sim.out
	vvp work/sim.out

synth:
	mkdir -p work
	yosys -s synth.ys

clean:
	rm -rf work wave.vcd
