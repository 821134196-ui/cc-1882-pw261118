# Pointwise Frame Delivery — two-channel acquisition merger

Synthesizable SystemVerilog RTL plus a self-checking testbench for merging two
asynchronous-rate acquisition byte streams into one frame-atomic output.

## What it does

One channel streams continuously (fast, 32-byte frames); the other only
produces an occasional short frame (slow). The design guarantees:

- **Frame atomicity** — the output channel never changes in the middle of a
  frame. The scheduler re-arbitrates only on an EOF handshake.
- **No intentional idle cycles** — while a complete frame is buffered, the
  output presents a byte every ready cycle. There is no periodic "give the
  whole output a few idle beats" trick.
- **Bounded slow-side start latency** — when the output is always ready, a
  channel whose frame becomes complete waits at most *one in-flight frame plus
  one longest frame* before its first byte is emitted. With 32-byte frames the
  bound is `2 × 32 = 64` cycles (parameter `LAT_BOUND` in the testbench).
- **Fault isolation** — a frame flagged bad on its EOF byte is discarded at
  ingress and counted; it never occupies a readable slot and never stalls the
  healthy channel.
- **Bounded buffering** — each channel holds at most 4 frames of at most 32
  bytes. When full, new frame starts are refused (`ready` low) while a frame
  already in progress is always allowed to finish. Backpressure delays, never
  drops.

## Architecture

```
 s0 (fast) ─► frame_fifo ─┐
                          ├─► frame_arbiter ─► merged frame stream m_*
 s1 (slow) ─► frame_fifo ─┘
```

| File | Role |
|---|---|
| `rtl/frame_fifo.sv` | Per-channel frame buffer: 4 slots × 32 bytes, frame commit only at good EOF, bad-frame drop + counter, slot-based backpressure. |
| `rtl/frame_arbiter.sv` | Two-channel scheduler. Registered selection updated at EOF boundaries with strict alternation; combinational empty-channel fallback so an idle channel can never wedge the output. No state other than the selection register. |
| `rtl/frame_delivery.sv` | Top level wiring plus observability outputs (buffered frame counts, drop counters, head-valid flags). |

All storage is flip-flop based. Every combinational block assigns all of its
outputs on every path; synthesis reports zero transparent latches.

### Why the fallback logic exists

A selection register that only updates on EOF would latch onto a channel after
its last frame drains; if data later arrived only on the *other* channel, no
EOF event would ever fire to move the selection and the output would wedge
with data sitting in the FIFO. The arbiter therefore holds the selection while
the selected channel has data (frame atomicity) but combinationally falls back
to the other channel the instant the selected one is empty. The fallback uses
only the FIFO valid inputs, so there is no combinational loop.

## Testbench (`tb/tb_frame_delivery.sv`)

Fully self-checking, no acquisition device required. Payloads are deterministic
so frame numbers are visible in the waveform: byte 0 = frame ID, byte 1 = source
channel, byte k = `0x10 + k`. Five phases:

1. **Baseline** — fast channel sends back-to-back 32-byte frames; the slow
   4-byte frame completes in the middle of a fast frame. Checks continuous
   output utilization, the 64-cycle start bound, payload and SOF/EOF order, and
   that the channel is stable inside each frame.
2. **Bad head frame** — identical timing, but the next fast frame is marked
   bad. Re-checks the latency bound, confirms exactly one drop and that the
   healthy channel keeps advancing.
3. **Simultaneous arrivals + sustained backpressure** — both channels present
   frames in the same cycles; `m_ready` is held low for long stretches. The
   presented byte must remain bit-identical for every stalled cycle.
4. **Latency sweep** — slow frames committed at swept offsets across a fast
   frame to cover the whole arbitration phase space.
5. **Saturation** — output stalled while more than four frames are offered;
   verifies the buffer never exceeds four frames, `ready` deasserts when full,
   and every offered frame is eventually delivered after release.

The run prints per-phase results and ends with either `ALL CHECKS PASSED` or a
non-zero failure count. A VCD waveform (`wave.vcd`) is dumped.

## Running

### Windows (Icarus Verilog / Yosys installed and on PATH)

```bat
sim.bat        :: compile + run the self-checking testbench
synth.bat      :: yosys synthesis + zero-latch assertion
```

### Linux/macOS with the same tools

```sh
iverilog -g2012 -Wall -o work/sim.out -s tb_frame_delivery rtl/*.sv tb/*.sv
vvp work/sim.out
yosys -s synth.ys
```

(A `Makefile` with `make sim` / `make synth` targets is also provided for hosts
that have `make`.)

### Vendor synthesis

`synth_vivado.tcl` is an out-of-context Vivado template (`vivado -mode batch
-source synth_vivado.tcl`) including a latch audit. **It is not verified in this
environment because Vivado is not installed here**; the Yosys flow below is the
verified one.

## Verification status in this environment

Tools present: Icarus Verilog 11.0, Yosys 0.23. Not installed: Verilator,
Vivado, `make`.

- Icarus compile: clean (only a timescale notice on the RTL modules).
- Simulation: **ALL CHECKS PASSED** across all five phases; measured slow-frame
  start latency max 28 cycles against the 64-cycle bound, 100% utilization on
  every cycle where a frame was available, 130 backpressure-stalled cycles with
  an unchanged output, exact bad-frame drop count, buffer clamped at 4 frames.
- Yosys `check -assert`: 0 problems. Latch audit
  (`select -assert-count 0 t:$_DL*`): **0 transparent-latch cells**, only
  `$_DFFE_*` flip-flops.
- Unverified here: the Vivado batch flow (no Vivado), and Windows execution
  (the `.bat` files mirror the exact verified Icarus/Yosys commands but were not
  run on a Windows host).
