//==============================================================================
// frame_fifo.sv
//
// Per-channel frame-oriented ingress buffer.
//
//   * Stores up to FRAMES complete frames, each up to MAXLEN bytes.
//   * A frame becomes readable only after its last byte has been handshaked
//     (in_eof). A frame flagged in_bad on its EOF byte is dropped instead of
//     being committed, and never occupies a readable slot.
//   * Backpressure: in_ready is low once no free slot remains for a *new*
//     frame. A frame already in progress owns its slot and is always allowed
//     to finish.
//   * Read side is a simple byte stream with SOF/EOF framing; a frame is
//     popped only when its EOF byte is handshaked.
//
// Fully synchronous, single clock, active-low async reset. Every
// combinational block assigns all of its outputs for every input path so the
// block synthesizes without latches.
//==============================================================================
module frame_fifo #(
    parameter int MAXLEN = 32,
    parameter int FRAMES = 4
) (
    input  logic        clk,
    input  logic        rst_n,

    // Byte-stream ingress (valid/ready handshake)
    input  logic        in_valid,
    output logic        in_ready,
    input  logic [7:0]  in_data,
    input  logic        in_eof,   // asserted with the last byte of a frame
    input  logic        in_bad,   // valid together with the EOF byte

    // Frame read side (one byte per handshaked cycle)
    input  logic        out_ready,
    output logic        out_valid,
    output logic [7:0]  out_data,
    output logic        out_sof,
    output logic        out_eof,

    output logic [31:0] drop_count,
    output logic [$clog2(FRAMES+1)-1:0] frame_count
);
    localparam int SLOT_AW = $clog2(FRAMES);
    localparam int LEN_W   = $clog2(MAXLEN + 1);      // 6 bits for MAXLEN=32
    localparam int ADDR_W  = SLOT_AW + LEN_W;         // flat byte-memory index
    localparam int CNT_W   = $clog2(FRAMES + 1);

    // Flat byte memory: one MAXLEN region per frame slot.
    logic [7:0]            mem [0:FRAMES*MAXLEN-1];
    logic [LEN_W-1:0]      slot_len [0:FRAMES-1];

    logic [CNT_W-1:0]      count;     // committed frames, 0..FRAMES
    logic [SLOT_AW-1:0]    wr_slot;
    logic [SLOT_AW-1:0]    rd_slot;
    logic [LEN_W-1:0]      wr_idx;
    logic [LEN_W-1:0]      rd_idx;
    logic                  in_frame;

    logic wr_fire;
    logic rd_fire;
    logic frame_commit;
    logic frame_drop;
    logic frame_pop;

    assign wr_fire      = in_valid & in_ready;
    assign frame_commit = wr_fire & in_eof & ~in_bad;
    assign frame_drop   = wr_fire & in_eof &  in_bad;
    assign rd_fire      = out_valid & out_ready;
    assign frame_pop    = rd_fire & out_eof;

    assign frame_count  = count;

    // ------------------------------------------------------------------
    // Ingress backpressure.
    // A frame in progress has already acquired its slot; only new frame
    // starts are gated by the free-slot count.
    // ------------------------------------------------------------------
    always_comb begin
        in_ready = 1'b0;
        if (rst_n) begin
            if (in_frame)
                in_ready = 1'b1;
            else
                in_ready = (count < FRAMES);
        end
    end

    // ------------------------------------------------------------------
    // Read side. count/rd_slot/rd_idx are registers, so this is a clean
    // combinational read with no read-through-write tricks.
    // ------------------------------------------------------------------
    assign out_valid = (count != '0);
    assign out_data  = mem[ADDR_W'(rd_slot * MAXLEN) + rd_idx];
    assign out_sof   = (rd_idx == '0);
    assign out_eof   = (rd_idx == (slot_len[rd_slot] - 1'b1));

    // ------------------------------------------------------------------
    // Write / commit / drop / pop state.
    // ------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_slot    <= '0;
            rd_slot    <= '0;
            wr_idx     <= '0;
            rd_idx     <= '0;
            count      <= '0;
            in_frame   <= 1'b0;
            drop_count <= '0;
        end else begin
            // ---- Write side ----
            if (wr_fire) begin
                // Write at the current offset, then advance.
                mem[ADDR_W'(wr_slot * MAXLEN) + wr_idx] <= in_data;

                if (in_eof) begin
                    // Frame ends on this cycle.
                    in_frame <= 1'b0;
                    wr_idx   <= '0;
                    if (in_bad) begin
                        // Discard: slot is reused for the next frame, the
                        // committed-frame count is untouched.
                        drop_count <= drop_count + 1'd1;
                    end else begin
                        slot_len[wr_slot] <= wr_idx + 1'd1;
                        wr_slot           <= wr_slot + 1'd1;
                    end
                end else if (!in_frame) begin
                    // First byte of a new frame: slot acquired here.
                    in_frame <= 1'b1;
                    wr_idx   <= wr_idx + 1'd1;
                end else begin
                    wr_idx <= wr_idx + 1'd1;
                end
            end

            // ---- Read side ----
            if (rd_fire) begin
                if (out_eof) begin
                    rd_idx  <= '0;
                    rd_slot <= rd_slot + 1'd1;
                end else begin
                    rd_idx <= rd_idx + 1'd1;
                end
            end

            // ---- Committed-frame count ----
            if (frame_commit && !frame_pop)
                count <= count + 1'd1;
            else if (frame_pop && !frame_commit)
                count <= count - 1'd1;
        end
    end
endmodule
