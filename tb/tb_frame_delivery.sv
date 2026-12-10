//==============================================================================
// tb_frame_delivery.sv
//
// Self-checking testbench for frame_delivery. No acquisition device needed:
// everything is driven and checked from cycle-accurate tasks.
//
// Phase 1 (baseline):
//   Channel 0 (fast) streams 32-byte frames back-to-back forever while the
//   output is always ready. During fast frame #3 the channel 1 (slow) driver
//   completes one short 4-byte frame. Checks:
//     - the output never idles while the fast stream has data,
//     - slow-frame start latency <= 64 cycles (one in-flight + one longest),
//     - every payload byte, SOF/EOF marker and frame ordering is correct,
//     - the output channel is stable inside every frame.
//
// Phase 2 (bad head frame):
//   Same timing, but fast frame #4 is marked bad on its EOF. The buffer must
//   discard it (drop counter) while the slow frame still meets the same
//   latency bound and the healthy channel keeps advancing.
//
// Phase 3 (simultaneous arrivals + sustained backpressure):
//   Both channels present new frames in the same cycles; m_ready is then held
//   low for long stretches. The output must hold a frame byte unchanged while
//   stalled, and every accepted frame must still be delivered intact.
//==============================================================================
`timescale 1ns/1ps

module tb_frame_delivery;

    localparam int MAXLEN = 32;
    localparam int FRAMES = 4;
    localparam int LAT_BOUND = 2 * MAXLEN;   // 64 cycles

    logic        clk;
    logic        rst_n;

    logic        s0_valid, s0_ready, s0_eof, s0_bad;
    logic [7:0]  s0_data;
    logic        s1_valid, s1_ready, s1_eof, s1_bad;
    logic [7:0]  s1_data;

    logic        m_valid, m_ready, m_sof, m_eof, m_sel;
    logic [7:0]  m_data;

    logic [2:0]  s0_frames, s1_frames;
    logic        s0_v_dbg, s1_v_dbg;
    logic [31:0] s0_drops, s1_drops;

    int cycle;
    int errors;

    // Phase orchestration
    int  phase;                 // 0 = reset/idle, 1, 2, 3
    event p1_start, p2_start, p3_start, p4_start, p5_start;
    event fast_done;

    // Slow-frame latency bookkeeping (committed at EOF, started at output SOF)
    int slow_commit [0:31];
    int slow_fids   [0:31];
    int slow_head, slow_tail;
    int lat_min, lat_max;

    // Output utilization measurement. A cycle counts as "demand" whenever
    // either FIFO holds a complete frame (dut-internal availability), so
    // legitimate drain/idle gaps in the stimulus never dilute the result:
    // the check measures whether the arbiter ever wastes an output cycle
    // while data was available, not whether the stimulus kept data queued.
    int win_cycles, win_valid_cycles;
    int p5_peak;       // peak channel-0 buffered count during phase 5

    // Backpressure stability measurement
    int stall_cycles, stall_bad;
    logic stalled_q;
    // Backpressure reference: latched output held while m_ready is low.
    logic [7:0] ref_data;
    logic       ref_sof, ref_eof, ref_sel;

    // Watchdog
    initial begin
        #2_000_000;
        $display("FATAL: watchdog timeout");
        $finish;
    end

    // ----------------------------------------------------------------------
    // DUT
    // ----------------------------------------------------------------------
    frame_delivery #(
        .MAXLEN (MAXLEN),
        .FRAMES (FRAMES)
    ) dut (
        .clk       (clk),
        .rst_n     (rst_n),
        .s0_valid  (s0_valid),
        .s0_ready  (s0_ready),
        .s0_data   (s0_data),
        .s0_eof    (s0_eof),
        .s0_bad    (s0_bad),
        .s1_valid  (s1_valid),
        .s1_ready  (s1_ready),
        .s1_data   (s1_data),
        .s1_eof    (s1_eof),
        .s1_bad    (s1_bad),
        .m_valid   (m_valid),
        .m_ready   (m_ready),
        .m_data    (m_data),
        .m_sof     (m_sof),
        .m_eof     (m_eof),
        .m_sel     (m_sel),
        .s0_frames (s0_frames),
        .s1_frames (s1_frames),
        .s0_valid_dbg(s0_v_dbg),
        .s1_valid_dbg(s1_v_dbg),
        .s0_drops  (s0_drops),
        .s1_drops  (s1_drops)
    );

    always #5 clk = ~clk;

    always_ff @(posedge clk) cycle <= cycle + 1;

    // ----------------------------------------------------------------------
    // Driver tasks
    // ----------------------------------------------------------------------
    task automatic do_reset;
        begin
            s0_valid = 1'b0; s0_data = '0; s0_eof = 1'b0; s0_bad = 1'b0;
            s1_valid = 1'b0; s1_data = '0; s1_eof = 1'b0; s1_bad = 1'b0;
            m_ready  = 1'b1;
            rst_n    = 1'b0;
            // Reset testbench-side bookkeeping too, so a mid-test reset
            // cannot leave the monitor inside a phantom frame.
            in_frame       = 1'b0;
            mon_sel        = 0;
            mon_idx        = 0;
            mon_exp_fid    = '0;
            sof_cnt0       = 0;
            stalled_q      = 1'b0;
            stall_cycles   = 0;
            stall_bad      = 0;
            win_cycles     = 0;
            win_valid_cycles = 0;
            p5_peak        = 0;
            q_init();
            repeat (4) @(posedge clk);
            rst_n    = 1'b1;
            repeat (2) @(posedge clk);
        end
    endtask

    // One full frame on stream 0, back-to-back bytes, no gap between bytes.
    // Inputs are driven on the negedge so the DUT and the posedge monitor
    // never race with the driver.
    task automatic send_frame0(input int len, input int fid, input bit bad);
        int i;
        logic [7:0] fid_v;
        begin
            fid_v = fid;
            for (i = 0; i < len; i = i + 1) begin
                @(negedge clk);
                s0_valid = 1'b1;
                s0_data  = payload_byte(1'd0, fid_v, i[5:0]);
                s0_eof   = (i == len - 1);
                s0_bad   = bad && (i == len - 1);
                while (s0_ready !== 1'b1) @(negedge clk);
                // Handshake completes at the next posedge; keep outputs stable.
            end
            @(negedge clk);
            s0_valid = 1'b0;
            s0_eof   = 1'b0;
            s0_bad   = 1'b0;
        end
    endtask

    // Continuous fast stream: n_frames 32-byte frames with zero idle cycles
    // between them (valid stays asserted across frame boundaries).
    task automatic stream_fast(input int n_frames,
                               input int start_fid,
                               input int bad_fid);
        int i, f;
        logic [7:0] fid_v;
        begin
            for (f = 0; f < n_frames; f = f + 1) begin
                fid_v = start_fid + f;
                for (i = 0; i < MAXLEN; i = i + 1) begin
                    @(negedge clk);
                    s0_valid = 1'b1;
                    s0_data  = payload_byte(1'd0, fid_v, i[5:0]);
                    s0_eof   = (i == MAXLEN - 1);
                    s0_bad   = ((start_fid + f) == bad_fid) &&
                               (i == MAXLEN - 1);
                    while (s0_ready !== 1'b1) @(negedge clk);
                end
            end
            @(negedge clk);
            s0_valid = 1'b0;
            s0_eof   = 1'b0;
            s0_bad   = 1'b0;
        end
    endtask

    // One frame on stream 1, with an arbitrary pre-delay before its first byte.
    task automatic send_frame1(input int delay,
                               input int len,
                               input int fid,
                               input bit bad);
        int i;
        logic [7:0] fid_v;
        begin
            fid_v = fid;
            repeat (delay) @(negedge clk);
            for (i = 0; i < len; i = i + 1) begin
                @(negedge clk);
                s1_valid = 1'b1;
                s1_data  = payload_byte(1'd1, fid_v, i[5:0]);
                s1_eof   = (i == len - 1);
                s1_bad   = bad && (i == len - 1);
                while (s1_ready !== 1'b1) @(negedge clk);
            end
            @(negedge clk);
            s1_valid = 1'b0;
            s1_eof   = 1'b0;
            s1_bad   = 1'b0;
        end
    endtask

    // Deterministic payload encoding, so frame numbering is visible in the
    // waveform and every byte is checked:
    //   byte 0: frame ID (frame number)
    //   byte 1: source channel
    //   byte k: 0x10 + k
    function automatic logic [7:0] payload_byte(input bit       sid,
                                                input logic [7:0] fid,
                                                input logic [5:0] idx);
        if (idx == 6'd0)
            payload_byte = fid;
        else if (idx == 6'd1)
            payload_byte = {7'd0, sid};
        else
            payload_byte = 8'h10 + idx;
    endfunction

    // ----------------------------------------------------------------------
    // Scoreboards: expected frames in output order, one independent ring
    // buffer per channel (separate memories so the two channels can never
    // alias each other's entries when driven in parallel).
    // ----------------------------------------------------------------------
    localparam int QMAX = 64;
    int      q0_len [0:QMAX-1];
    bit [7:0] q0_fid [0:QMAX-1];
    bit      q0_bad [0:QMAX-1];
    int      q1_len [0:QMAX-1];
    bit [7:0] q1_fid [0:QMAX-1];
    bit      q1_bad [0:QMAX-1];
    int  q0_head, q0_tail, q1_head, q1_tail;

    function automatic void q_init();
        int k;
        begin
            q0_head = 0; q0_tail = 0;
            q1_head = 0; q1_tail = 0;
            slow_head = 0; slow_tail = 0;
            for (k = 0; k < QMAX; k = k + 1) begin
                q0_len[k] = 0; q0_fid[k] = '0; q0_bad[k] = 1'b0;
                q1_len[k] = 0; q1_fid[k] = '0; q1_bad[k] = 1'b0;
            end
            for (k = 0; k < 32; k = k + 1) begin
                slow_commit[k] = 0;
                slow_fids[k]   = 0;
            end
        end
    endfunction

    task automatic enqueue(input bit       sid,
                           input bit [7:0] fid,
                           input int       len,
                           input bit       bad);
        begin
            if (sid) begin
                q1_fid[q1_tail] = fid;
                q1_len[q1_tail] = len;
                q1_bad[q1_tail] = bad;
                q1_tail = (q1_tail + 1) % QMAX;
            end else begin
                q0_fid[q0_tail] = fid;
                q0_len[q0_tail] = len;
                q0_bad[q0_tail] = bad;
                q0_tail = (q0_tail + 1) % QMAX;
            end
        end
    endtask

    // ----------------------------------------------------------------------
    // Output monitor / checker
    // ----------------------------------------------------------------------
    int  mon_sel;
    int  mon_idx;
    int  mon_fid_cycles;
    bit [7:0] mon_exp_fid;
    bit  in_frame;
    int  h;

    // SOF counter on channel 0, used to trigger slow-frame injection mid-frame.
    int sof_cnt0;
    event slow_go_p1, slow_go_p2;

    // Record the slow-channel commit cycle as soon as its EOF is accepted.
    always_ff @(posedge clk) begin
        if (s1_valid && s1_ready && s1_eof && !s1_bad) begin
            slow_commit[slow_tail] = cycle + 1;
            slow_fids[slow_tail]   = s1_data;   // informational only
            slow_tail              = slow_tail + 1;
        end
    end

    initial begin
        in_frame      = 1'b0;
        mon_sel       = 0;
        mon_idx       = 0;
        mon_fid_cycles= 0;
        sof_cnt0      = 0;
        stalled_q     = 1'b0;
        stall_cycles  = 0;
        stall_bad     = 0;
        win_cycles    = 0;
        win_valid_cycles = 0;

        forever begin
            @(posedge clk);

            // ---- utilization: any cycle where a complete frame exists ----
            if ((phase == 1 || phase == 2) && m_ready) begin
                if (s0_v_dbg || s1_v_dbg) begin
                    win_cycles = win_cycles + 1;
                    if (m_valid) win_valid_cycles = win_valid_cycles + 1;
                end
            end

            // ---- saturation invariant: never exceed the per-channel cap ----
            if (phase == 5) begin
                if (s0_frames > p5_peak) p5_peak = s0_frames;
                if (s0_frames > FRAMES) begin
                    $display("ERROR [t=%0t] channel 0 buffered %0d frames > cap %0d",
                             $time, s0_frames, FRAMES);
                    errors = errors + 1;
                end
            end

            // ---- backpressure stability: once m_ready goes low while a
            // byte is presented, that exact byte must hold until the stall
            // ends. The reference is latched on the last accepted cycle, so
            // the check is independent of simulator scheduling order. ----
            if (m_valid && !m_ready) begin
                if (stalled_q) begin
                    stall_cycles = stall_cycles + 1;
                    if (m_data !== ref_data || m_sof !== ref_sof ||
                        m_eof  !== ref_eof  || m_sel !== ref_sel)
                        stall_bad = stall_bad + 1;
                end else begin
                    // First cycle of the stall: freeze the presented byte.
                    ref_data = m_data;
                    ref_sof  = m_sof;
                    ref_eof  = m_eof;
                    ref_sel  = m_sel;
                end
                stalled_q = 1'b1;
            end else
                stalled_q = 1'b0;

            // ---- frame assembly ----
            if (m_valid && m_ready) begin
                if (!in_frame) begin
                    if (!m_sof) begin
                        $display("ERROR [t=%0t] first byte without SOF", $time);
                        errors = errors + 1;
                    end
                    in_frame = 1'b1;
                    mon_sel  = m_sel;
                    mon_idx  = 0;
                    h        = m_sel ? q1_head : q0_head;
                    mon_exp_fid = (h == (m_sel ? q1_tail : q0_tail))
                                      ? 8'hxx
                                      : (m_sel ? q1_fid[h] : q0_fid[h]);
                    if (m_sel == 0) begin
                        sof_cnt0 = sof_cnt0 + 1;
                        if (phase == 1 && sof_cnt0 == 3) -> slow_go_p1;
                        if (phase == 2 && sof_cnt0 == 3) -> slow_go_p2;
                    end else begin
                        // Slow-channel start: evaluate latency bound.
                        if ((phase == 1 || phase == 2 || phase == 4) &&
                            slow_head < slow_tail) begin
                            int lat;
                            lat = (cycle + 1) - slow_commit[slow_head];
                            if (lat < lat_min) lat_min = lat;
                            if (lat > lat_max) lat_max = lat;
                            if (lat > LAT_BOUND) begin
                                $display("ERROR [t=%0t] slow frame latency %0d > bound %0d",
                                         $time, lat, LAT_BOUND);
                                errors = errors + 1;
                            end else begin
                                $display("  [phase %0d] slow start latency = %0d cycles (bound %0d)",
                                         phase, lat, LAT_BOUND);
                            end
                            slow_head = slow_head + 1;
                        end
                    end
                end else begin
                    if (m_sel !== mon_sel[0]) begin
                        $display("ERROR [t=%0t] channel switched inside a frame", $time);
                        errors = errors + 1;
                    end
                    if (m_sof) begin
                        $display("ERROR [t=%0t] unexpected SOF inside a frame", $time);
                        errors = errors + 1;
                    end
                    mon_idx = mon_idx + 1;
                end

                // Payload check (frame ID at byte 0, channel at byte 1)
                if (m_data !== payload_byte(mon_sel[0], mon_exp_fid, mon_idx[5:0])) begin
                    $display("ERROR [t=%0t] ch%0d byte %0d: got %02h, exp %02h",
                             $time, mon_sel, mon_idx, m_data,
                             payload_byte(mon_sel[0], mon_exp_fid, mon_idx[5:0]));
                    errors = errors + 1;
                end

                if (m_eof) begin
                    // Frame complete: pop that channel's scoreboard entry.
                    if (mon_sel == 0) begin
                        h = q0_head;
                        if (h == q0_tail) begin
                            $display("ERROR [t=%0t] unexpected frame on ch0", $time);
                            errors = errors + 1;
                        end else begin
                            if (mon_idx != q0_len[h] - 1) begin
                                $display("ERROR [t=%0t] length mismatch ch0: got %0d, exp %0d",
                                         $time, mon_idx + 1, q0_len[h]);
                                errors = errors + 1;
                            end
                            if (q0_bad[h]) begin
                                $display("ERROR [t=%0t] a bad frame was delivered", $time);
                                errors = errors + 1;
                            end
                        end
                        q0_head = (h + 1) % QMAX;
                    end else begin
                        h = q1_head;
                        if (h == q1_tail) begin
                            $display("ERROR [t=%0t] unexpected frame on ch1", $time);
                            errors = errors + 1;
                        end else begin
                            if (mon_idx != q1_len[h] - 1) begin
                                $display("ERROR [t=%0t] length mismatch ch1: got %0d, exp %0d",
                                         $time, mon_idx + 1, q1_len[h]);
                                errors = errors + 1;
                            end
                            if (q1_bad[h]) begin
                                $display("ERROR [t=%0t] a bad frame was delivered", $time);
                                errors = errors + 1;
                            end
                        end
                        q1_head = (h + 1) % QMAX;
                    end
                    in_frame = 1'b0;
                end
            end
        end
    end

    task automatic wait_drained;
        begin
            wait (q0_head == q0_tail && q1_head == q1_tail);
            // Let the output pipeline return to idle.
            repeat (4) @(posedge clk);
        end
    endtask

    // ----------------------------------------------------------------------
    // Producers
    // ----------------------------------------------------------------------
    // Phase 1 fast producer.
    initial begin
        @p1_start;
        for (int f = 0; f < 20; f = f + 1)
            enqueue(1'd0, f, MAXLEN, 1'b0);
        stream_fast(20, 0, -1);
        @p2_start;
        for (int f = 0; f < 20; f = f + 1) begin
            if (f != 3)                    // bad frames are never delivered
                enqueue(1'd0, 20 + f, MAXLEN, 1'b0);
        end
        stream_fast(20, 20, 23);   // global FID 23 = local frame #3, bad
        -> fast_done;
    end

    // Phase 1/2 slow producer: wait until fast frame #3 has started, then
    // send a short frame whose EOF lands in the middle of that fast frame.
    initial begin
        @p1_start;
        @slow_go_p1;
        enqueue(1'd1, 8'h80, 4, 1'b0);
        send_frame1(6, 4, 8'h80, 1'b0);

        @p2_start;
        @slow_go_p2;
        enqueue(1'd1, 8'h81, 4, 1'b0);
        send_frame1(6, 4, 8'h81, 1'b0);
    end

    // Phase 3 producers: simultaneous arrivals, then sustained backpressure.
    // Expected queues are pre-filled sequentially from the main sequence
    // before the drivers run, so the parallel producers never race on the
    // scoreboard pointers.
    initial begin
        @p3_start;
        fork
            begin
                for (int f = 0; f < 4; f = f + 1)
                    send_frame0(16, 40 + f, 1'b0);
            end
            begin
                for (int f = 0; f < 4; f = f + 1)
                    send_frame1(0, 8, 8'h90 + f, 1'b0);
            end
        join
    end

    // Phase 5: saturation. The output is held stalled while channel 0 is fed
    // more frames than it can hold. Exactly FRAMES frames must be accepted
    // and retained, the (FRAMES+1)th new frame must be refused by in_ready,
    // and once the output drains again every retained frame is delivered.
    initial begin
        @p5_start;
        // Backpressure delays rather than drops: all offered frames are
        // eventually delivered, so every one belongs in the scoreboard. The
        // cap is enforced at runtime (never more than FRAMES buffered at once).
        for (int f = 0; f < 6; f = f + 1)
            enqueue(1'd0, 8'hc0 + f, 8, 1'b0);
        for (int f = 0; f < 6; f = f + 1)
            send_frame0(8, 8'hc0 + f, 1'b0);
    end

    // Phase 4: latency sweep. One slow 4-byte frame per round is committed at
    // a swept offset across a fast frame, covering the whole phase space. The
    // main sequence arms each round via p4_round; the offset is in p4_off.
    int p4_off;
    event p4_round;
    initial begin
        @p4_start;
        for (int r = 0; r < 6; r = r + 1) begin
            @p4_round;
            enqueue(1'd1, 8'ha0 + r, 4, 1'b0);
            send_frame1(p4_off, 4, 8'ha0 + r, 1'b0);
        end
    end

    // ----------------------------------------------------------------------
    // Main stimulus / check sequence
    // ----------------------------------------------------------------------
    initial begin
        $dumpfile("wave.vcd");
        $dumpvars(0, tb_frame_delivery);

        errors  = 0;
        lat_min = 99999;
        lat_max = 0;
        cycle   = 0;
        phase   = 0;
        clk     = 1'b0;
        do_reset();
        q_init();

        // ---------------- Phase 1: baseline ----------------
        phase = 1;
        $display("=== Phase 1: continuous 32B fast frames, slow short frame injected mid-frame ===");
        -> p1_start;
        repeat (700) @(posedge clk);
        wait_drained();
        if (slow_head != slow_tail) begin
            $display("ERROR: phase 1 slow frame never started");
            errors = errors + 1;
        end
        if (win_valid_cycles != win_cycles) begin
            $display("ERROR: phase 1 utilization %0d/%0d cycles (expected no idle cycles)",
                     win_valid_cycles, win_cycles);
            errors = errors + 1;
        end else
            $display("  phase 1 output utilization: %0d/%0d = 100%% of cycles where a frame was available",
                     win_valid_cycles, win_cycles);

        // ---------------- Phase 2: bad frame at the fast head ----------------
        do_reset();
        q_init();
        phase = 2;
        sof_cnt0 = 0;
        $display("=== Phase 2: fast head frame replaced by a bad frame, same timing ===");
        -> p2_start;
        @fast_done;
        wait_drained();
        if (slow_head != slow_tail) begin
            $display("ERROR: phase 2 slow frame never started");
            errors = errors + 1;
        end
        if (s0_drops != 1) begin
            $display("ERROR: expected 1 dropped frame, got %0d", s0_drops);
            errors = errors + 1;
        end else
            $display("  bad frame discarded, s0_drops=%0d; healthy channels advanced", s0_drops);
        if (s1_drops != 0) begin
            $display("ERROR: channel 1 reports %0d unexpected drops", s1_drops);
            errors = errors + 1;
        end
        if (win_valid_cycles != win_cycles) begin
            $display("ERROR: phase 2 utilization %0d/%0d (expected no idle cycles)",
                     win_valid_cycles, win_cycles);
            errors = errors + 1;
        end else
            $display("  phase 2 output utilization: %0d/%0d = 100%% of cycles where a frame was available",
                     win_valid_cycles, win_cycles);

        // ---------------- Phase 3: simultaneous arrival + backpressure ----
        do_reset();
        q_init();
        phase = 3;
        $display("=== Phase 3: simultaneous arrivals and sustained backpressure ===");
        // Sequential pre-fill of both scoreboards before drivers run.
        for (int f = 0; f < 4; f = f + 1)
            enqueue(1'd0, 40 + f, 16, 1'b0);
        for (int f = 0; f < 4; f = f + 1)
            enqueue(1'd1, 8'h90 + f, 8, 1'b0);
        -> p3_start;
        m_ready = 1'b0;
        repeat (60) @(posedge clk);            // long stall while frames arrive
        m_ready = 1'b1;
        repeat (40) @(posedge clk);
        m_ready = 1'b0;
        repeat (80) @(posedge clk);
        m_ready = 1'b1;
        wait_drained();
        if (stall_cycles == 0) begin
            $display("ERROR: backpressure never observed");
            errors = errors + 1;
        end else if (stall_bad != 0) begin
            $display("ERROR: output changed %0d times while m_ready was low", stall_bad);
            errors = errors + 1;
        end else
            $display("  backpressure: %0d stalled cycles, output held stable every cycle",
                     stall_cycles);
        if (s0_drops != 0 || s1_drops != 0) begin
            $display("ERROR: unexpected drops in phase 3 (%0d/%0d)", s0_drops, s1_drops);
            errors = errors + 1;
        end

        // ---------------- Phase 4: worst-timing slow-start sweep ----------
        // Continuous fast traffic; one slow frame per round is committed at a
        // swept offset so every alignment between the slow EOF and the fast
        // frame boundary is exercised. The largest measured start latency is
        // reported and must stay within the 64-cycle bound.
        do_reset();
        q_init();
        phase = 4;
        $display("=== Phase 4: slow-frame start latency sweep over fast-frame phase ===");
        for (int f = 0; f < 48; f = f + 1)
            enqueue(1'd0, 60 + f, MAXLEN, 1'b0);
        -> p4_start;
        fork
            stream_fast(48, 60, -1);
        join_none
        for (int r = 0; r < 6; r = r + 1) begin
            p4_off = r * 5;                  // 0,5,10,15,20,25 cycle offsets
            -> p4_round;
            // Let this slow frame be fully delivered before arming the next.
            wait (slow_head == r + 1);
        end
        wait (q1_head == q1_tail);
        // Allow the remaining fast frames to drain.
        wait_drained();

        // ---------------- Phase 5: per-channel 4-frame saturation ---------
        // Stall the output, then offer more frames than the 4-slot buffer can
        // hold. Verify the buffer clamps at FRAMES, refuses further new frame
        // starts via s0_ready, and still delivers every retained frame after
        // the stall is released.
        do_reset();
        q_init();
        phase = 5;
        $display("=== Phase 5: ingress saturation (max %0d frames/channel) ===", FRAMES);
        m_ready = 1'b0;
        -> p5_start;
        // Wait until the producer has filled the buffer and is being held off.
        wait (s0_frames == FRAMES);
        repeat (20) @(posedge clk);
        if (s0_frames != FRAMES) begin
            $display("ERROR: buffered frame count %0d exceeded cap %0d",
                     s0_frames, FRAMES);
            errors = errors + 1;
        end
        if (s0_ready !== 1'b0) begin
            $display("ERROR: s0_ready stayed high while buffer was full");
            errors = errors + 1;
        end
        // Release the output and drain everything that was retained.
        m_ready = 1'b1;
        wait_drained();
        if (q0_head != q0_tail) begin
            $display("ERROR: not all offered frames were delivered");
            errors = errors + 1;
        end
        if (p5_peak != FRAMES) begin
            $display("ERROR: peak buffered count %0d != cap %0d", p5_peak, FRAMES);
            errors = errors + 1;
        end
        $display("  saturation: buffer clamped at %0d frames, backpressure asserted, all retained frames drained",
                 FRAMES);

        // ---------------- Summary ----------------
        $display("============================================================");
        $display(" slow-frame start latency across phases 1-2,4: min %0d, max %0d cycles (bound %0d)",
                 lat_min, lat_max, LAT_BOUND);
        if (lat_max > LAT_BOUND) begin
            $display("ERROR: latency bound violated");
            errors = errors + 1;
        end
        if (errors == 0) begin
            $display(" ALL CHECKS PASSED");
        end else begin
            $display(" FAILURES: %0d", errors);
        end
        $display("============================================================");
        $finish;
    end
endmodule
