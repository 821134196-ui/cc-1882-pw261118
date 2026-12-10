//==============================================================================
// frame_arbiter.sv
//
// Bounded two-channel frame scheduler.
//
// Rules:
//   * The output channel never changes inside a frame: while the selected
//     channel has data, cur_sel is held. Selection moves only at an EOF
//     boundary or when the selected channel is empty.
//   * No idle cycles are inserted on purpose. out_valid is the validity of
//     the selected channel; when an EOF is handshaked the upstream FIFO pops
//     in the same cycle, so the next frame's first byte is available on the
//     very next cycle with no bubble.
//   * Bounded service: at every frame boundary the scheduler re-arbitrates.
//     If both channels have frames, ownership strictly alternates, so a
//     channel whose frame becomes complete waits at most:
//         - the remainder of the frame currently being sent, then
//         - one further (at most MAXLEN-byte) frame
//     before its first byte is emitted. With MAXLEN = 32 the worst case is
//     2 * 32 = 64 output cycles, i.e. one in-flight frame plus one longest
//     frame as required.
//   * A channel whose head frame is dropped upstream does not stall the
//     other channel: arbitration only ever looks at committed frames.
//
// Structure:
//   sel      - registered selection, updated only when the selected channel's
//              EOF is handshaked (frame boundary).
//   cur_sel  - combinational, equal to sel while the selected channel has a
//              frame; falls back to the other channel when sel points at an
//              empty channel. This makes the idle->active recovery depend
//              only on the FIFO valid inputs, so an empty channel can never
//              wedge the output. cur_sel depends solely on sel and the FIFO
//              valids; eof_now is derived from the mux outputs, so there is
//              no combinational loop. All combinational outputs are fully
//              assigned -> no latches.
//==============================================================================
module frame_arbiter #(
    parameter int MAXLEN = 32
) (
    input  logic       clk,
    input  logic       rst_n,

    // Channel frame availability / stream interfaces
    input  logic       a_valid,
    output logic       a_ready,
    input  logic [7:0] a_data,
    input  logic       a_sof,
    input  logic       a_eof,

    input  logic       b_valid,
    output logic       b_ready,
    input  logic [7:0] b_data,
    input  logic       b_sof,
    input  logic       b_eof,

    // Output byte stream
    output logic       out_valid,
    input  logic       out_ready,
    output logic [7:0] out_data,
    output logic       out_sof,
    output logic       out_eof,
    output logic       out_sel      // 0 = channel A, 1 = channel B
);
    logic sel;          // registered channel selection
    logic cur_sel;      // effective selection (with empty-channel fallback)
    logic eof_now;      // EOF byte handshaked this cycle
    logic next_sel;     // owner after the current boundary

    // Empty-channel fallback. While sel points at a populated channel the
    // selection is frozen (frame atomicity); it can only move away when that
    // channel has no frame.
    always_comb begin
        if (!sel)
            cur_sel = a_valid ? 1'b0 : 1'b1;
        else
            cur_sel = b_valid ? 1'b1 : 1'b0;
    end

    // Boundary decision: strict alternation when both channels are
    // populated; otherwise follow whichever channel has data.
    always_comb begin
        if (!sel)
            next_sel = b_valid ? 1'b1 : 1'b0;
        else
            next_sel = a_valid ? 1'b0 : 1'b1;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            sel <= 1'b0;
        else if (eof_now)
            sel <= next_sel;
        else if (!out_valid)
            sel <= cur_sel;     // idle recovery: track any arriving frame
    end

    // ------------------------------------------------------------------
    // Output mux. Every signal is assigned in every branch.
    // ------------------------------------------------------------------
    always_comb begin
        a_ready   = 1'b0;
        b_ready   = 1'b0;
        out_valid = 1'b0;
        out_data  = '0;
        out_sof   = 1'b0;
        out_eof   = 1'b0;
        out_sel   = cur_sel;

        if (!cur_sel) begin
            a_ready   = out_ready;
            out_valid = a_valid;
            out_data  = a_data;
            out_sof   = a_sof;
            out_eof   = a_eof;
        end else begin
            b_ready   = out_ready;
            out_valid = b_valid;
            out_data  = b_data;
            out_sof   = b_sof;
            out_eof   = b_eof;
        end
    end

    assign eof_now = out_valid & out_ready & out_eof;
endmodule
