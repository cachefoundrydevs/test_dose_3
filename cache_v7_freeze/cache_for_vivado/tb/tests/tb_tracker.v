`timescale 1ns/1ps
`include "l1d_defines.vh"
module tb_tracker;
    localparam SETS = `L1D_SETS, WAYS = `L1D_WAYS, LSU_BUF = `L1D_LSU_BUF_DEPTH,
               MSHR = `L1D_MSHR_ENTRIES, NCE = `L1D_MSHR_NC_ENTRIES, VCS = `L1D_VC_SLOTS,
               RFIFO = `L1D_RESP_FIFO_DEPTH;
`ifdef SEED
    localparam SEED0 = `SEED;
`else
    localparam SEED0 = 1;
`endif
`ifdef NOPS
    localparam N_RANDOM = `NOPS;
`else
    localparam N_RANDOM = 3000;
`endif
`include "tb_ports_common.vh"
    integer cov_skid_push = 0;
    integer cov_trk_full  = 0;
    integer cov_multi_alloc = 0;
    integer cv_b, cv_n;
    always @(posedge clk) if (!rst) begin
        if (|dut.u_dcache.u_port_front.skid_push) cov_skid_push = cov_skid_push + 1;
        for (cv_b = 0; cv_b < NB; cv_b = cv_b + 1) begin
            cv_n = dut.u_dcache.u_port_front.allocate_predicted[cv_b*4 + 0] + dut.u_dcache.u_port_front.allocate_predicted[cv_b*4 + 1] +
                   dut.u_dcache.u_port_front.allocate_predicted[cv_b*4 + 2] + dut.u_dcache.u_port_front.allocate_predicted[cv_b*4 + 3];
            if (cv_n >= 2) cov_multi_alloc = cov_multi_alloc + 1;
        end
        if (dut.u_dcache.g_bank[2].u_bank.u_bank_s0.u_tracker.free_count_q == 0) cov_trk_full = cov_trk_full + 1;
    end
    integer e0, e1, e2, e3, lat0, lat1, lat2, n, pt, push_before;
    reg [ADDR_WIDTH-1:0] ra;
`ifdef CB7_COUNT
    localparam COUNT_W     = $clog2(`L1D_TRK_ENTRIES + 1);
    localparam ENTRIES     = `L1D_TRK_ENTRIES;
    localparam ALLOC_MAX   = `L1D_TRK_ALLOC_MAX;
    localparam CASE_N      = (ENTRIES + 1) * (ALLOC_MAX + 1) * 2;
    integer count_errors = 0;
    integer count_cases [0:CASE_N-1];
    integer case_idx;
    initial for (case_idx = 0; case_idx < CASE_N; case_idx = case_idx + 1) count_cases[case_idx] = 0;
    genvar count_bank;
    generate
        for (count_bank = 0; count_bank < NB; count_bank = count_bank + 1) begin : g_count_monitor
            reg     [COUNT_W-1:0] count_model;
            integer               alloc_now;
            integer               free_now;
            integer               source_idx;
            integer               entry_idx;
            always @(posedge clk) begin : count_model_proc
                if (rst) count_model <= ENTRIES;
                else begin
                    alloc_now = 0;
                    for (source_idx = 0; source_idx < `L1D_LSU_PORTS + 1; source_idx = source_idx + 1)
                        alloc_now = alloc_now + dut.u_dcache.g_bank[count_bank].u_bank.u_bank_s0.u_tracker.source_allocate[source_idx];
                    if (alloc_now <= ALLOC_MAX && dut.u_dcache.g_bank[count_bank].u_bank.u_bank_s0.u_tracker.free_count_q <= ENTRIES)
                        count_cases[(dut.u_dcache.g_bank[count_bank].u_bank.u_bank_s0.u_tracker.free_count_q * (ALLOC_MAX + 1) +
                                     alloc_now) * 2 + dut.u_dcache.g_bank[count_bank].u_bank.u_bank_s0.u_tracker.s2_frees] =
                            count_cases[(dut.u_dcache.g_bank[count_bank].u_bank.u_bank_s0.u_tracker.free_count_q * (ALLOC_MAX + 1) +
                                         alloc_now) * 2 + dut.u_dcache.g_bank[count_bank].u_bank.u_bank_s0.u_tracker.s2_frees] + 1;
                    count_model <= count_model + dut.u_dcache.g_bank[count_bank].u_bank.u_bank_s0.u_tracker.s2_frees - alloc_now;
                end
            end
            always @(negedge clk) begin : count_check_proc
                if (!rst) begin
                    free_now = 0;
                    for (entry_idx = 0; entry_idx < ENTRIES; entry_idx = entry_idx + 1)
                        free_now = free_now + !dut.u_dcache.g_bank[count_bank].u_bank.u_bank_s0.u_tracker.valid_q[entry_idx];
                    if ((dut.u_dcache.g_bank[count_bank].u_bank.u_bank_s0.u_tracker.free_count_q !== count_model) ||
                        (dut.u_dcache.g_bank[count_bank].u_bank.u_bank_s0.u_tracker.free_count_q != free_now)) begin
                        count_errors = count_errors + 1;
                        if (count_errors < 10)
                            $display("[%0t] ERROR CB7_COUNT bank %0d: free_count_q %0d, test counter %0d, free entries %0d", $time,
                                     count_bank, dut.u_dcache.g_bank[count_bank].u_bank.u_bank_s0.u_tracker.free_count_q,
                                     count_model, free_now);
                    end
                end
            end
        end
    endgenerate
    reg     [COUNT_W-1:0]   saved_count;
    reg     [ALLOC_MAX:0]   saved_onehot;
    reg                     saved_frees;
    reg     [COUNT_W-1:0]   expected_count;
    integer force_count;
    integer force_n;
    integer force_frees;
    integer forced_cases;
    task force_all_counts;
        begin
            forced_cases = 0;
            @(negedge clk); #0.5;
            saved_count  = dut.u_dcache.g_bank[2].u_bank.u_bank_s0.u_tracker.free_count_q;
            saved_onehot = dut.u_dcache.g_bank[2].u_bank.u_bank_s0.u_tracker.allocate_cnt_onehot;
            saved_frees  = dut.u_dcache.g_bank[2].u_bank.u_bank_s0.u_tracker.s2_frees;
            for (force_count = 0; force_count < (1 << COUNT_W); force_count = force_count + 1)
                for (force_n = 0; force_n <= ALLOC_MAX; force_n = force_n + 1)
                    for (force_frees = 0; force_frees < 2; force_frees = force_frees + 1) begin
                        force dut.u_dcache.g_bank[2].u_bank.u_bank_s0.u_tracker.free_count_q   = force_count;
                        force dut.u_dcache.g_bank[2].u_bank.u_bank_s0.u_tracker.allocate_cnt_onehot = 1 << force_n;
                        force dut.u_dcache.g_bank[2].u_bank.u_bank_s0.u_tracker.s2_frees       = force_frees;
                        #0.01;
                        expected_count = force_count + force_frees - force_n;
                        forced_cases = forced_cases + 1;
                        if (dut.u_dcache.g_bank[2].u_bank.u_bank_s0.u_tracker.free_count_next !== expected_count) begin
                            count_errors = count_errors + 1;
                            $display("[%0t] ERROR CB7_COUNT forced: count %0d n %0d frees %0d -> next %0d, expected %0d", $time,
                                     force_count, force_n, force_frees,
                                     dut.u_dcache.g_bank[2].u_bank.u_bank_s0.u_tracker.free_count_next, expected_count);
                        end
                    end
            force dut.u_dcache.g_bank[2].u_bank.u_bank_s0.u_tracker.free_count_q   = saved_count;
            force dut.u_dcache.g_bank[2].u_bank.u_bank_s0.u_tracker.allocate_cnt_onehot = saved_onehot;
            force dut.u_dcache.g_bank[2].u_bank.u_bank_s0.u_tracker.s2_frees       = saved_frees;
            #0.01;
            release dut.u_dcache.g_bank[2].u_bank.u_bank_s0.u_tracker.free_count_q;
            release dut.u_dcache.g_bank[2].u_bank.u_bank_s0.u_tracker.allocate_cnt_onehot;
            release dut.u_dcache.g_bank[2].u_bank.u_bank_s0.u_tracker.s2_frees;
        end
    endtask
    task report_counts;
        integer reached;
        begin
            reached = 0;
            for (case_idx = 0; case_idx < CASE_N; case_idx = case_idx + 1)
                if (count_cases[case_idx] > 0) reached = reached + 1;
            $display("CB7_COUNT: %0d of %0d (count, n, S2 free) cases reached in traffic; %0d cases forced; %0d mismatches",
                     reached, CASE_N, forced_cases, count_errors);
            check(count_errors == 0, "CB7_COUNT: free count = test counter = free entries; forced cases exact");
            check(forced_cases == (1 << COUNT_W) * (ALLOC_MAX + 1) * 2, "CB7_COUNT: every forced case ran");
        end
    endtask
`endif
    initial begin
        init_tb;
        for (n = 0; n < 3; n = n + 1) begin
            send(0, K_LD, 1'b0, 2'd3, line_addr(0, n, 1), 0, OP_ADD, e0); tick; wait_entry(e0);
        end
        repeat (10) tick;
        $display("=== A: three ports, three sets of bank 1, one cycle ===");
        push_before = cov_skid_push;
        send(0, K_LD, 1'b0, 2'd3, line_addr(0, 0, 1) + 8, 0, OP_ADD, e0);
        send(1, K_LD, 1'b0, 2'd3, line_addr(0, 1, 1) + 8, 0, OP_ADD, e1);
        send(2, K_ST, 1'b0, 2'd3, line_addr(0, 2, 1) + 8, 64'h1111_2222_3333_4444, OP_ADD, e2);
        tick; wait_entry(e0); wait_entry(e1); wait_entry(e2);
        lat0 = got_t[e0] - out_t[e0]; lat1 = got_t[e1] - out_t[e1]; lat2 = got_t[e2] - out_t[e2];
        $display("  latencies: P0 %0d, P1 %0d, P2 (store) %0d", lat0, lat1, lat2);
        check(lat0 == 4 && lat1 == 5 && lat2 == 6, "A: three requests to one bank in one cycle answer at 4, 5, 6 (port order)");
        check(cov_skid_push == push_before, "A: all three got a tracker entry in the arrival cycle (no skid push)");
        repeat (10) tick;
        send(0, K_LD, 1'b0, 2'd3, line_addr(1, 0, 1), 0, OP_ADD, e0); tick; wait_entry(e0);
        send(0, K_LD, 1'b0, 2'd3, line_addr(2, 0, 1), 0, OP_ADD, e0); tick; wait_entry(e0);
        repeat (10) tick;
        $display("=== B: three ports, ONE set of bank 1 (P0 load line X, P1 load line Y, P2 store line Z) ===");
        send(0, K_LD, 1'b0, 2'd3, line_addr(0, 0, 1) + 16, 0, OP_ADD, e0);
        send(1, K_LD, 1'b0, 2'd3, line_addr(1, 0, 1) + 16, 0, OP_ADD, e1);
        send(2, K_ST, 1'b0, 2'd3, line_addr(2, 0, 1) + 16, 64'h5555_6666_7777_8888, OP_ADD, e2);
        tick; wait_entry(e0); wait_entry(e1); wait_entry(e2);
        $display("  latencies: P0 %0d, P1 %0d, P2 (store) %0d", got_t[e0] - out_t[e0], got_t[e1] - out_t[e1], got_t[e2] - out_t[e2]);
        check(got_t[e2] > got_t[e0] && got_t[e2] > got_t[e1], "B: the store answers after both older loads of its set (deps at allocation)");
        check(got_t[e0] - out_t[e0] == 4 && got_t[e1] - out_t[e1] == 5, "B: both loads hit and answer at 4 and 5 (port order)");
        repeat (10) tick;
        $display("=== C: misses flood bank 2 from three ports until the tracker is full ===");
        push_before = cov_skid_push;
        for (n = 0; n < 60; n = n + 1) begin
            for (pt = 0; pt < 3; pt = pt + 1) begin
                ra = line_addr(10 + n * 3 + pt, (n + pt) % SETS, 2) + 8 * pt;
                if (can_send(pt))
                    send(pt, (pt == 2) ? K_ST : K_LD, 1'b0, 2'd3, ra, {32'hC0DE_0000 | n, 32'h0 | pt}, OP_ADD, e0);
            end
            tick;
        end
        wait_drained(0);
        $display("  skid pushes %0d, cycles with bank 2's tracker full %0d", cov_skid_push - push_before, cov_trk_full);
        check(cov_trk_full > 0, "C: coverage: bank 2's tracker reached 8 entries");
        check(cov_skid_push > push_before, "C: coverage: requests spilled into the port skids and drained in order");
        $display("=== D: P2 store, then P0 and P1 load the same bytes one cycle later ===");
        send(0, K_LD, 1'b0, 2'd3, line_addr(0, 3, 3), 0, OP_ADD, e0); tick; wait_entry(e0);
        repeat (6) tick;
        send(2, K_ST, 1'b0, 2'd3, line_addr(0, 3, 3) + 24, 64'hDEAD_BEEF_0123_4567, OP_ADD, e2); tick;
        send(0, K_LD, 1'b0, 2'd3, line_addr(0, 3, 3) + 24, 0, OP_ADD, e0);
        send(1, K_LD, 1'b0, 2'd3, line_addr(0, 3, 3) + 24, 0, OP_ADD, e1); tick;
        wait_entry(e2); wait_entry(e0); wait_entry(e1);
        $display("  store %0d cycles, loads %0d and %0d cycles (data checked by the reference model: %h)",
                 got_t[e2] - out_t[e2], got_t[e0] - out_t[e0], got_t[e1] - out_t[e1], got_d[e0]);
        check(got_d[e0] == 64'hDEAD_BEEF_0123_4567 && got_d[e1] == 64'hDEAD_BEEF_0123_4567, "D: both loads return the stored value");
        $display("=== E: random traffic to two hot banks (%0d requests) ===", N_RANDOM);
        for (n = 0; n < N_RANDOM; ) begin
            for (pt = 0; pt < 3; pt = pt + 1) begin
                ra = line_addr({$random(seed)} % 6, {$random(seed)} % 4, ({$random(seed)} % 2) ? 0 : 3) + ({$random(seed)} % 8) * 8;
                if (n < N_RANDOM && can_send(pt) && !rule_r3_clash(ra, pt == ST_PORT) && ({$random(seed)} % 100) < 60) begin
                    send(pt, (pt == 2) ? K_ST : K_LD, 1'b0, 2'd3, ra, {$random(seed), $random(seed)}, OP_ADD, e0);
                    n = n + 1;
                end
            end
            tick;
        end
        wait_drained(20);
        check(cov_multi_alloc > 0, "E: coverage: a tracker allocated 2 or more arrivals in one cycle");
        pulse_and_wait(1);
        check_memory("E: memory equal to the reference after the flush");
`ifdef CB7_COUNT
        $display("=== CB7_COUNT: forced next free count of bank 2, every count 0..15, n 0..%0d, S2 free 0/1 ===", ALLOC_MAX);
        force_all_counts;
        report_counts;
`endif
        finish_tb("tb_tracker");
    end
endmodule
