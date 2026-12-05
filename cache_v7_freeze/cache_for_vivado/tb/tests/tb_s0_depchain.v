`timescale 1ns/1ps
`include "l1d_defines.vh"
module tb_s0_depchain;
`ifdef TINY
    localparam SETS = 4, WAYS = 2, LSU_BUF = 4, MSHR = 2, NCE = 1, VCS = 2, RFIFO = 2;
`else
    localparam SETS = `L1D_SETS, WAYS = `L1D_WAYS, LSU_BUF = `L1D_LSU_BUF_DEPTH,
               MSHR = `L1D_MSHR_ENTRIES, NCE = `L1D_MSHR_NC_ENTRIES, VCS = `L1D_VC_SLOTS,
               RFIFO = `L1D_RESP_FIFO_DEPTH;
`endif
`ifdef NOPS
    localparam N_OPS = `NOPS;
`else
    localparam N_OPS = 3000;
`endif
`ifdef SEED
    localparam SEED0 = `SEED;
`else
    localparam SEED0 = 1;
`endif
`include "tb_ports_common.vh"
`include "tb_s0_common.vh"
    localparam HOT_BANK    = 1;
    localparam TRK_SOURCES = 5;
    localparam TRK_SIZE    = 8;
    integer cov_deps_max;
    integer cov_deps_three;
    integer cov_dep_same_cycle;
    integer cov_hot_full;
    integer cov_hot_multi;
    integer dep_src, dep_other, dep_bits, dep_count, alloc_count;
    initial begin
        cov_deps_max = 0; cov_deps_three = 0; cov_dep_same_cycle = 0; cov_hot_full = 0; cov_hot_multi = 0;
    end
    always @(posedge clk) if (!rst) begin
        alloc_count = 0;
        for (dep_src = 0; dep_src < TRK_SOURCES; dep_src = dep_src + 1)
            if (dut.u_dcache.g_bank[HOT_BANK].u_bank.u_bank_s0.u_tracker.source_allocate[dep_src]) begin
                alloc_count = alloc_count + 1;
                dep_count = 0;
                for (dep_bits = 0; dep_bits < TRK_SIZE; dep_bits = dep_bits + 1)
                    dep_count = dep_count + dut.u_dcache.g_bank[HOT_BANK].u_bank.u_bank_s0.u_tracker.new_dependency[dep_src][dep_bits];
                if (dep_count > cov_deps_max) cov_deps_max = dep_count;
                if (dep_count >= 3) cov_deps_three = cov_deps_three + 1;
                for (dep_other = 0; dep_other < TRK_SOURCES; dep_other = dep_other + 1)
                    if (dep_other != dep_src && dut.u_dcache.g_bank[HOT_BANK].u_bank.u_bank_s0.u_tracker.source_allocate[dep_other] &&
                        (|(dut.u_dcache.g_bank[HOT_BANK].u_bank.u_bank_s0.u_tracker.new_dependency[dep_src] &
                           dut.u_dcache.g_bank[HOT_BANK].u_bank.u_bank_s0.u_tracker.source_entry[dep_other])))
                        cov_dep_same_cycle = cov_dep_same_cycle + 1;
            end
        if (alloc_count >= 2) cov_hot_multi = cov_hot_multi + 1;
        if (dut.u_dcache.g_bank[HOT_BANK].u_bank.u_bank_s0.u_tracker.free_count_q == 0) cov_hot_full = cov_hot_full + 1;
    end
    task send_mixed;
        input integer      port_num;
        input [ADDR_WIDTH-1:0] word_addr;
        integer            size_sel, piece, req_entry;
        reg   [2:0]        kind;
        begin
            if (port_num != ST_PORT) begin
                kind     = (({$random(seed)} % 100) < 5) ? K_LR : K_LD;
                size_sel = (kind == K_LR) ? (2 + {$random(seed)} % 2) : ({$random(seed)} % 4);
            end else begin
                kind     = (({$random(seed)} % 100) < 30) ? K_AMO : K_ST;
                size_sel = (kind == K_AMO) ? (2 + {$random(seed)} % 2) : ({$random(seed)} % 4);
            end
            piece = ({$random(seed)} % (8 >> size_sel)) * (1 << size_sel);
            if (can_send(port_num) && !rule_r3_clash(word_addr, kind != K_LD && kind != K_LR))
                send(port_num, kind, 1'b0, size_sel, word_addr + piece, {$random(seed), $random(seed)},
                     (kind == K_AMO) ? ({$random(seed)} % 9) : OP_ADD, req_entry);
        end
    endtask
    task storm;
        input integer n_req;
        input integer tag_count;
        input integer late_stop;
        input integer take_pct;
        integer start_issued, phase_cycles, port_num, set_num;
        begin
            start_issued = issued;
            phase_cycles = 0;
            stop_lag     = late_stop;
            while (issued < start_issued + n_req && phase_cycles < 300000) begin
                tick;
                phase_cycles = phase_cycles + 1;
                for (port_num = 0; port_num < SCALAR_PORTS; port_num = port_num + 1)
                    if (({$random(seed)} % 100) < 85) begin
                        set_num = (({$random(seed)} % 8) == 0) ? 1 : 0;
                        send_mixed(port_num, line_addr({$random(seed)} % tag_count, set_num, HOT_BANK) + 8 * ({$random(seed)} % 8));
                    end
                for (port_num = 0; port_num < PORTS; port_num = port_num + 1)
                    read_enable[port_num] = (({$random(seed)} % 100) < take_pct);
            end
            release_and_drain;
        end
    endtask
    task triple_round;
        input integer round_num;
        integer tag_base, set_num, req_entry;
        begin
            tag_base = {$random(seed)} % NT;
            set_num  = round_num % NS;
            wait_drained(0);
            repeat (4) tick;
            send(0, K_LD, 1'b0, 2'd3, line_addr(tag_base, set_num, HOT_BANK) + 8 * ({$random(seed)} % 8), 64'd0, OP_ADD, req_entry);
            send(1, K_LD, 1'b0, 2'd3, line_addr((tag_base + 1) % NT, set_num, HOT_BANK) + 8 * ({$random(seed)} % 8), 64'd0, OP_ADD,
                 req_entry);
            if (round_num % 2)
                send(ST_PORT, K_AMO, 1'b0, 2'd3, line_addr((tag_base + 2) % NT, set_num, HOT_BANK) + 8 * ({$random(seed)} % 8),
                     {$random(seed), $random(seed)}, {$random(seed)} % 9, req_entry);
            else
                send(ST_PORT, K_ST, 1'b0, 2'd3, line_addr((tag_base + 2) % NT, set_num, HOT_BANK) + 8 * ({$random(seed)} % 8),
                     {$random(seed), $random(seed)}, OP_ADD, req_entry);
            tick;
            if (can_send(0)) send(0, K_LD, 1'b0, 2'd3, line_addr((tag_base + 2) % NT, set_num, HOT_BANK), 64'd0, OP_ADD, req_entry);
            if (can_send(1)) send(1, K_LD, 1'b0, 2'd3, line_addr((tag_base + 3) % NT, set_num, HOT_BANK), 64'd0, OP_ADD, req_entry);
            if (can_send(ST_PORT))
                send(ST_PORT, K_ST, 1'b0, 2'd2, line_addr((tag_base + 4) % NT, set_num, HOT_BANK) + 4 * ({$random(seed)} % 16),
                     {$random(seed), $random(seed)}, OP_ADD, req_entry);
            tick;
        end
    endtask
    integer warm_tag, warm_set, triple_num;
    initial begin
        init_tb;
        for (warm_set = 0; warm_set < NS; warm_set = warm_set + 1)
            for (warm_tag = 0; warm_tag < WAYS; warm_tag = warm_tag + 1) begin
                send_when_free(0, K_LD, line_addr(warm_tag, warm_set, HOT_BANK), 64'd0); tick;
            end
        wait_drained(0);
        $display("=== phase 0: 32 directed same-set triples (P0 load, P1 load, P2 store / AMO in one cycle) ===");
        for (triple_num = 0; triple_num < 32; triple_num = triple_num + 1) triple_round(triple_num);
        wait_drained(0);
        $display("  same-cycle dependencies so far %0d", cov_dep_same_cycle);
        $display("=== phase 1: same-set storm, hits (%0d tags) ===", WAYS);
        storm(N_OPS / 3, WAYS, 0, 100);
        $display("=== phase 2: same-set storm, misses (%0d tags), answers 85 %% ===", NT);
        storm(N_OPS / 3, NT, 0, 85);
        $display("=== phase 3: same-set storm, mixed, late stop, answers 60 %% ===");
        storm(N_OPS - 2 * (N_OPS / 3), NT, 1, 60);
        s0_report;
        $display("coverage bank %0d: most deps of one arrival %0d, arrivals with 3+ deps %0d, same-cycle deps %0d, tracker full %0d cycles, multi-alloc %0d cycles",
                 HOT_BANK, cov_deps_max, cov_deps_three, cov_dep_same_cycle, cov_hot_full, cov_hot_multi);
        check(cov_deps_max >= 3,       "coverage: an arrival depended on 3 or more older entries at once");
        check(cov_dep_same_cycle > 0,  "coverage: an arrival depended on another arrival of the same cycle");
        check(cov_hot_full > 0,        "coverage: the hot bank's tracker was full");
        check(mon_cancel_errors == 0,  "stage R never saw a hazard on a BOOKED request");
        finish_tb("tb_s0_depchain");
    end
endmodule
