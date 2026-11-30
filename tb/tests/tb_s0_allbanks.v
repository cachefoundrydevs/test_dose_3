// ============================================================================
// tb_s0_allbanks.v  -  hard S0 test 7: ALL FOUR BANKS at once (ports hop between banks, rings and skids of several banks)
// ============================================================================
// IN SIMPLE WORDS
//   The existing skid and ring tests put the ports on one or two banks. Here the three scalar ports hop between the four
//   banks, so a port's skid can hold requests for two different banks, the order rings of two banks fill in the same cycle
//   (a ring fills only when its bank's tracker is full: the 24 requests the three ports may have in flight are packed onto
//   two banks A and B, which changes every segment), and two banks drain their rings at once. Misses on all NT tags keep
//   the trackers full; the LSU sees the stop one cycle late in every other pair of segments. Segments of SEG cycles cycle
//   through four patterns:
//     0  all three ports to the SAME bank, A and B in turn every cycle
//     1  every request to a random bank of the four; all answers stalled 8 of every 64 cycles
//     2  P0 to A, P1 to B, P2 to A and B in turn
//     3  P0 and P1 to bank X, P2 to bank X + 1, X moves every 5 cycles; each port stops taking answers at a DIFFERENT time
//        (20 of every 32 cycles, shifted per port), the hardest case for the response credit of the booking
//   Answers are otherwise taken 90 % of the cycles. Loads, stores and AMOs (10 % of P2), both sets of every bank.
//   A directed tail (skid_one_bank) ends the test: all answers stalled, late stop, all three ports on ONE bank (three
//   sets), each of the four banks in turn, so every port's skid fills with any seed (the random segments fill P0's skid
//   only with some seeds: default sizes, SEED=3 did not; spreading the tail over two banks did not fill a tracker either).
//
// PASSES WHEN
//   no S0 monitor hit (skid overflow, ring overflow, tracker, booked request in R), no RTL "L1D ... ERROR" line, every
//   answer correct, memory equal after the flush; COVERAGE: every scalar port's skid held 2 requests (random segments
//   plus the directed tail), rings of 2 or more
//   banks held requests in the same cycle, a ring held 3 or more requests, and requests were granted from a ring.
//   The most rings busy at once, the cycles with drains in 2+ banks and the requests done per pattern are printed.
//
// DEFINES   TINY, SEED=n (default 1), NSEG=n (segments, default 24), SEG=n (cycles per segment, default 150)
// ============================================================================
`timescale 1ns/1ps
`include "l1d_defines.vh"
module tb_s0_allbanks;
`ifdef TINY
    localparam SETS = 4, WAYS = 2, LSU_BUF = 4, MSHR = 2, NCE = 1, VCS = 2, RFIFO = 2;
`else
    localparam SETS = `L1D_SETS, WAYS = `L1D_WAYS, LSU_BUF = `L1D_LSU_BUF_DEPTH,
               MSHR = `L1D_MSHR_ENTRIES, NCE = `L1D_MSHR_NC_ENTRIES, VCS = `L1D_VC_SLOTS,
               RFIFO = `L1D_RESP_FIFO_DEPTH;
`endif
`ifdef NSEG
    localparam N_SEGMENTS = `NSEG;                               // segments
`else
    localparam N_SEGMENTS = 24;
`endif
`ifdef SEG
    localparam SEG_CYCLES = `SEG;                                // cycles per segment
`else
    localparam SEG_CYCLES = 150;
`endif
`ifdef SEED
    localparam SEED0 = `SEED;
`else
    localparam SEED0 = 1;
`endif
`include "tb_ports_common.vh"
`include "tb_s0_common.vh"

    // ---- coverage over the banks: rings busy and drains in the same cycle ----
    wire [NB-1:0] ring_busy;                                     // bank b's order ring holds a request
    wire [NB-1:0] drain_taken;                                   // bank b drained a skidded request into its tracker
    genvar ring_gbank;
    generate
        for (ring_gbank = 0; ring_gbank < NB; ring_gbank = ring_gbank + 1) begin : g_ring_mon
            assign ring_busy[ring_gbank]   = (dut.u_dcache.u_front.g_bank[ring_gbank].u_order.order_count != 0);
            assign drain_taken[ring_gbank] = dut.u_dcache.g_bank[ring_gbank].u_bank.u_s0.drain_request &&
                                             dut.u_dcache.g_bank[ring_gbank].u_bank.u_s0.drain_allocated;
        end
    endgenerate
    integer cov_rings_busy_max;                                  // most rings busy in one cycle
    integer cov_rings_multi;                                     // cycles with 2 or more rings busy
    integer cov_drain_multi;                                     // cycles with drains in 2 or more banks
    integer rings_now, drains_now, ring_bank;                    // monitor counts and loop variable
    initial begin cov_rings_busy_max = 0; cov_rings_multi = 0; cov_drain_multi = 0; end
    always @(posedge clk) if (!rst) begin
        rings_now = 0; drains_now = 0;
        for (ring_bank = 0; ring_bank < NB; ring_bank = ring_bank + 1) begin
            rings_now  = rings_now + ring_busy[ring_bank];
            drains_now = drains_now + drain_taken[ring_bank];
        end
        if (rings_now > cov_rings_busy_max) cov_rings_busy_max = rings_now;
        if (rings_now >= 2) cov_rings_multi = cov_rings_multi + 1;
        if (drains_now >= 2) cov_drain_multi = cov_drain_multi + 1;
    end

    // the bank port p uses in this cycle of this segment (A = segment mod 4, B = A + 2)
    function integer pick_bank;
        input integer pattern, port_num, seg_num, step;
        integer bank_a, bank_b;
        begin
            bank_a = seg_num % NB;
            bank_b = (seg_num + 2) % NB;
            case (pattern)
                0:       pick_bank = (step % 2) ? bank_b : bank_a;
                1:       pick_bank = {$random(seed)} % NB;
                2:       pick_bank = (port_num == 0) ? bank_a : (port_num == 1) ? bank_b : ((step % 2) ? bank_b : bank_a);
                default: pick_bank = ((step / 5) + ((port_num == ST_PORT) ? 1 : 0)) % NB;
            endcase
        end
    endfunction

    // answers of this cycle: 90 % per port; pattern 1 stalls all 8 of every 64 cycles; pattern 3 stalls each port 20 of
    // every 32 cycles at a different time
    function answer_taken;
        input integer pattern, port_num, step;
        begin
            case (pattern)
                1:       answer_taken = ((step % 64) >= 8) && (({$random(seed)} % 100) < 90);
                3:       answer_taken = (((step + 11 * port_num) % 32) >= 20);
                default: answer_taken = (({$random(seed)} % 100) < 90);
            endcase
        end
    endfunction

    // directed tail: all answers stalled (released for 2 of every 40 cycles), the LSU sees the stop one cycle late, all
    // three scalar ports on bank bank_num (set = port): up to 24 requests in flight on one tracker of 8 entries, so the
    // tracker and the ring fill and the late request of every port lands in its skid (skid holds 2); the same mechanism
    // as scenario_skid of tb_s0_common.vh, here on every bank
    integer tail_step, tail_port;                                // loop variables of the directed tail
    task skid_one_bank;
        input integer bank_num, cycles_n;
        begin
            $display("=== directed tail: answers stalled, late stop, all ports on bank %0d, %0d cycles ===", bank_num, cycles_n);
            stop_lag    = 1;
            read_enable = {PORTS{1'b0}};
            for (tail_step = 0; tail_step < cycles_n; tail_step = tail_step + 1) begin
                tick;
                for (tail_port = 0; tail_port < SCALAR_PORTS; tail_port = tail_port + 1)
                    send_typed(tail_port, word_in_line(0, tail_port % NS, bank_num), 0);
                if (tail_step % 40 == 38) read_enable = {PORTS{1'b1}};   // let some answers out now and then
                if (tail_step % 40 == 0)  read_enable = {PORTS{1'b0}};
            end
            release_and_drain;
        end
    endtask

    integer seg_num, step, port_num;                             // loop variables
    integer done_per_pattern [0:3];                              // requests sent per pattern (throughput, information)
    integer issued_before;                                       // requests sent before this segment
    initial begin
        for (step = 0; step < 4; step = step + 1) done_per_pattern[step] = 0;
        init_tb;
        for (seg_num = 0; seg_num < N_SEGMENTS; seg_num = seg_num + 1) begin
            issued_before = issued;
            $display("=== segment %0d: pattern %0d, banks A %0d B %0d, late stop %0d ===", seg_num, seg_num % 4, seg_num % NB,
                     (seg_num + 2) % NB, (seg_num / 4) % 2);
            stop_lag = (seg_num / 4) % 2;
            for (step = 0; step < SEG_CYCLES; step = step + 1) begin
                tick;
                for (port_num = 0; port_num < SCALAR_PORTS; port_num = port_num + 1)
                    if (({$random(seed)} % 100) < 85)
                        send_typed(port_num, word_in_line({$random(seed)} % NT, {$random(seed)} % NS,
                                                          pick_bank(seg_num % 4, port_num, seg_num, step)), 10);
                for (port_num = 0; port_num < SCALAR_PORTS; port_num = port_num + 1)
                    read_enable[port_num] = answer_taken(seg_num % 4, port_num, step);
            end
            done_per_pattern[seg_num % 4] = done_per_pattern[seg_num % 4] + (issued - issued_before);
            if ((seg_num % 6) == 5) release_and_drain;            // empty everything now and then, else run on
        end
        release_and_drain;
        for (seg_num = 0; seg_num < NB; seg_num = seg_num + 1)    // directed tail, every bank
            skid_one_bank(seg_num, 100);
        s0_report;
        $display("coverage: rings busy at once up to %0d (2+ rings in %0d cycles), drains in 2+ banks in %0d cycles",
                 cov_rings_busy_max, cov_rings_multi, cov_drain_multi);
        $display("INFO: requests sent per pattern (same number of cycles each): 0 %0d, 1 %0d, 2 %0d, 3 (staggered answer stalls) %0d",
                 done_per_pattern[0], done_per_pattern[1], done_per_pattern[2], done_per_pattern[3]);
        check(cov_skid_full_port[0] > 0 && cov_skid_full_port[1] > 0 && cov_skid_full_port[2] > 0,
                                       "coverage: the skid of every scalar port held 2 requests");
        check(cov_rings_multi > 0,     "coverage: order rings of 2 or more banks held requests in one cycle");
        check(cov_ring_max >= 3,       "coverage: an order ring held 3 or more requests");
        check(cov_from_ring > 0,       "coverage: requests were granted from an order ring");
        finish_tb("tb_s0_allbanks");
    end
endmodule
