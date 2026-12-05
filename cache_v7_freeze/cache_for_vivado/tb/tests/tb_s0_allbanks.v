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
    localparam N_SEGMENTS = `NSEG;
`else
    localparam N_SEGMENTS = 24;
`endif
`ifdef SEG
    localparam SEG_CYCLES = `SEG;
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
    wire [NB-1:0] ring_busy;
    wire [NB-1:0] drain_taken;
    genvar ring_gbank;
    generate
        for (ring_gbank = 0; ring_gbank < NB; ring_gbank = ring_gbank + 1) begin : g_ring_mon
            assign ring_busy[ring_gbank]   = (dut.u_dcache.u_port_front.g_bank[ring_gbank].u_bank_order.order_count != 0);
            assign drain_taken[ring_gbank] = dut.u_dcache.g_bank[ring_gbank].u_bank.u_bank_s0.drain_request &&
                                             dut.u_dcache.g_bank[ring_gbank].u_bank.u_bank_s0.drain_allocated;
        end
    endgenerate
    integer cov_rings_busy_max;
    integer cov_rings_multi;
    integer cov_drain_multi;
    integer rings_now, drains_now, ring_bank;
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
    integer tail_step, tail_port;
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
                if (tail_step % 40 == 38) read_enable = {PORTS{1'b1}};
                if (tail_step % 40 == 0)  read_enable = {PORTS{1'b0}};
            end
            release_and_drain;
        end
    endtask
    integer seg_num, step, port_num;
    integer done_per_pattern [0:3];
    integer issued_before;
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
            if ((seg_num % 6) == 5) release_and_drain;
        end
        release_and_drain;
        for (seg_num = 0; seg_num < NB; seg_num = seg_num + 1)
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
