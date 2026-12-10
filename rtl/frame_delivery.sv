//==============================================================================
// frame_delivery.sv
//
// Top-level delivery block for two streaming acquisition channels.
//
//   ch0 (fast) / ch1 (slow): byte-stream ingress with valid/ready, EOF and
//   per-frame bad markers. Each channel owns a 4-frame x 32-byte buffer
//   (frame_fifo); bad frames are discarded at EOF and counted.
//
//   The two buffered streams are merged by frame_arbiter, which guarantees
//   frame-atomic output, no intentional idle cycles and a bounded slow-side
//   start latency (one in-progress frame + one longest frame, <= 64 cycles
//   when the output is always ready).
//
// Status: frame counts per channel and drop counters are exposed so a
// testbench (or system software) can observe health without extra probes.
//==============================================================================
module frame_delivery #(
    parameter int MAXLEN = 32,
    parameter int FRAMES = 4
) (
    input  logic        clk,
    input  logic        rst_n,

    // Channel 0 ingress
    input  logic        s0_valid,
    output logic        s0_ready,
    input  logic [7:0]  s0_data,
    input  logic        s0_eof,
    input  logic        s0_bad,

    // Channel 1 ingress
    input  logic        s1_valid,
    output logic        s1_ready,
    input  logic [7:0]  s1_data,
    input  logic        s1_eof,
    input  logic        s1_bad,

    // Merged output byte stream
    output logic        m_valid,
    input  logic        m_ready,
    output logic [7:0]  m_data,
    output logic        m_sof,
    output logic        m_eof,
    output logic        m_sel,      // 0 = channel 0, 1 = channel 1

    // Observability
    output logic [2:0]  s0_frames,  // committed frames buffered in channel 0
    output logic [2:0]  s1_frames,
    output logic        s0_valid_dbg, // head frame readable (observability)
    output logic        s1_valid_dbg,
    output logic [31:0] s0_drops,
    output logic [31:0] s1_drops
);
    logic f0_valid, f0_ready, f0_sof, f0_eof;
    logic f1_valid, f1_ready, f1_sof, f1_eof;
    logic [7:0] f0_data, f1_data;

    frame_fifo #(
        .MAXLEN (MAXLEN),
        .FRAMES (FRAMES)
    ) u_fifo0 (
        .clk        (clk),
        .rst_n      (rst_n),
        .in_valid   (s0_valid),
        .in_ready   (s0_ready),
        .in_data    (s0_data),
        .in_eof     (s0_eof),
        .in_bad     (s0_bad),
        .out_ready  (f0_ready),
        .out_valid  (f0_valid),
        .out_data   (f0_data),
        .out_sof    (f0_sof),
        .out_eof    (f0_eof),
        .drop_count (s0_drops),
        .frame_count(s0_frames)
    );

    frame_fifo #(
        .MAXLEN (MAXLEN),
        .FRAMES (FRAMES)
    ) u_fifo1 (
        .clk        (clk),
        .rst_n      (rst_n),
        .in_valid   (s1_valid),
        .in_ready   (s1_ready),
        .in_data    (s1_data),
        .in_eof     (s1_eof),
        .in_bad     (s1_bad),
        .out_ready  (f1_ready),
        .out_valid  (f1_valid),
        .out_data   (f1_data),
        .out_sof    (f1_sof),
        .out_eof    (f1_eof),
        .drop_count (s1_drops),
        .frame_count(s1_frames)
    );

    frame_arbiter #(
        .MAXLEN (MAXLEN)
    ) u_arb (
        .clk       (clk),
        .rst_n     (rst_n),
        .a_valid   (f0_valid),
        .a_ready   (f0_ready),
        .a_data    (f0_data),
        .a_sof     (f0_sof),
        .a_eof     (f0_eof),
        .b_valid   (f1_valid),
        .b_ready   (f1_ready),
        .b_data    (f1_data),
        .b_sof     (f1_sof),
        .b_eof     (f1_eof),
        .out_valid (m_valid),
        .out_ready (m_ready),
        .out_data  (m_data),
        .out_sof   (m_sof),
        .out_eof   (m_eof),
        .out_sel   (m_sel)
    );

    assign s0_valid_dbg = f0_valid;
    assign s1_valid_dbg = f1_valid;
endmodule
