`timescale 1ns/1ps
`include "l1d_defines.vh"
module tb_s0_credit;
`ifdef TINY
    localparam SETS = 4, WAYS = 2, LSU_BUF = 4, MSHR = 2, NCE = 1, VCS = 2, RFIFO = 2;
`else
    localparam SETS = `L1D_SETS, WAYS = `L1D_WAYS, LSU_BUF = `L1D_LSU_BUF_DEPTH,
               MSHR = `L1D_MSHR_ENTRIES, NCE = `L1D_MSHR_NC_ENTRIES, VCS = `L1D_VC_SLOTS,
               RFIFO = `L1D_RESP_FIFO_DEPTH;
`endif
`ifdef PHASE
    localparam PHASE_CYCLES = `PHASE;
`else
    localparam PHASE_CYCLES = 600;
`endif
`ifdef PROGRESS
    localparam MIN_PROGRESS = `PROGRESS;
`else
    localparam MIN_PROGRESS = -1;
`endif
`ifdef SEED
    localparam SEED0 = `SEED;
`else
    localparam SEED0 = 1;
`endif
`include "tb_ports_common.vh"
`include "tb_s0_common.vh"
    localparam HOT_BANK = 0;
    localparam TB_NE       = `L1D_TRK_ENTRIES;
    localparam TB_PORT_W   = (PORTS > 1) ? $clog2(PORTS) : 1;
    localparam TB_PORT_LSB = `L1D_WRITE_DATA_WIDTH + `L1D_ADDR_W + `L1D_IDX_BITS + `L1D_MASTER_ID_BITS +
                             `L1D_MEM_SIZE_BITS + 4 + 4;
    localparam TB_REQ_W    = TB_PORT_LSB + TB_PORT_W + 3;
    wire [TB_NE-1:0]          hot_ready_cand;
    wire [TB_NE*TB_NE-1:0]    hot_older_than;
    wire [TB_NE*TB_REQ_W-1:0] hot_entry_packets;
    wire [PORTS-1:0]          hot_credit;
    wire                      hot_book_entry;
    wire [TB_NE-1:0]          hot_new_pick;
    wire [TB_PORT_W-1:0]      hot_new_pick_port;
    assign hot_ready_cand    = dut.u_dcache.g_bank[HOT_BANK].u_bank.u_bank_s0.u_tracker.ready_candidate;
    assign hot_older_than    = dut.u_dcache.g_bank[HOT_BANK].u_bank.u_bank_s0.u_tracker.older_than_flat;
    assign hot_entry_packets = dut.u_dcache.g_bank[HOT_BANK].u_bank.u_bank_s0.entry_packet_flat;
    assign hot_credit        = dut.u_dcache.g_bank[HOT_BANK].u_bank.u_bank_s0.credit_book_next;
    assign hot_book_entry    = dut.u_dcache.g_bank[HOT_BANK].u_bank.u_bank_s0.book_now_entry;
    assign hot_new_pick      = dut.u_dcache.g_bank[HOT_BANK].u_bank.u_bank_s0.oldest_ready_onehot;
    assign hot_new_pick_port = dut.u_dcache.g_bank[HOT_BANK].u_bank.u_bank_s0.oldest_ready_port;
    integer cov_oldest_no_credit;
    integer cov_lowest_no_credit;
    integer cov_head_bypass;
    integer cov_head_bypass_booked;
    integer cov_field_mismatch;
    integer answers_port [0:PORTS-1];
    integer cr_port;
    integer pick_entry;
    integer pick_other;
    reg  [TB_NE-1:0]     old_pick_onehot;
    reg  [TB_NE-1:0]     entry_credit;
    reg  [TB_PORT_W-1:0] old_pick_port;
    reg                  old_pick_blocked;
    reg                  ready_credited;
    initial begin
        cov_oldest_no_credit = 0; cov_lowest_no_credit = 0;
        cov_head_bypass = 0; cov_head_bypass_booked = 0; cov_field_mismatch = 0;
        for (cr_port = 0; cr_port < PORTS; cr_port = cr_port + 1) answers_port[cr_port] = 0;
    end
    always @(posedge clk) if (!rst) begin
        old_pick_port = {TB_PORT_W{1'b0}};
        for (pick_entry = 0; pick_entry < TB_NE; pick_entry = pick_entry + 1) begin
            entry_credit[pick_entry]    = hot_credit[hot_entry_packets[pick_entry*TB_REQ_W + TB_PORT_LSB +: TB_PORT_W]];
            old_pick_onehot[pick_entry] = hot_ready_cand[pick_entry];
            for (pick_other = 0; pick_other < TB_NE; pick_other = pick_other + 1)
                if ((pick_other != pick_entry) && hot_ready_cand[pick_other] &&
                    hot_older_than[pick_other*TB_NE + pick_entry])
                    old_pick_onehot[pick_entry] = 1'b0;
        end
        for (pick_entry = 0; pick_entry < TB_NE; pick_entry = pick_entry + 1)
            if (old_pick_onehot[pick_entry])
                old_pick_port = old_pick_port | hot_entry_packets[pick_entry*TB_REQ_W + TB_PORT_LSB +: TB_PORT_W];
        old_pick_blocked = |(old_pick_onehot & ~entry_credit);
        ready_credited   = |(hot_ready_cand & entry_credit);
        if (old_pick_blocked)
            cov_oldest_no_credit = cov_oldest_no_credit + 1;
        if (old_pick_blocked && ready_credited) begin
            cov_head_bypass = cov_head_bypass + 1;
            if (hot_book_entry) cov_head_bypass_booked = cov_head_bypass_booked + 1;
        end
        if ((|old_pick_onehot) && (old_pick_onehot === hot_new_pick) && (old_pick_port !== hot_new_pick_port)) begin
            cov_field_mismatch = cov_field_mismatch + 1;
            if (cov_field_mismatch == 1)
                $display("ERROR %0t: tb_s0_credit port decode %0d, RTL oldest_ready_port %0d (TB_PORT_LSB wrong?)",
                         $time, old_pick_port, hot_new_pick_port);
        end
        if ((|dut.u_dcache.g_bank[HOT_BANK].u_bank.u_bank_s0.u_tracker.lowest_req) &&
            !dut.u_dcache.g_bank[HOT_BANK].u_bank.u_bank_s0.u_tracker.lowest_credit)
            cov_lowest_no_credit = cov_lowest_no_credit + 1;
        for (cr_port = 0; cr_port < PORTS; cr_port = cr_port + 1)
            if (rsp_valid[cr_port] === 1'b1 && read_enable[cr_port]) answers_port[cr_port] = answers_port[cr_port] + 1;
    end
    task traffic_cycle;
        input integer pct, p0_set, p12_set, tag_count, amo_pct;
        integer port_num;
        begin
            for (port_num = 0; port_num < SCALAR_PORTS; port_num = port_num + 1)
                if (({$random(seed)} % 100) < pct)
                    send_typed(port_num, word_in_line({$random(seed)} % tag_count, (port_num == 0) ? p0_set : p12_set, HOT_BANK),
                               amo_pct);
        end
    endtask
    integer step, warm_tag, warm_set, p1_before, p2_before;
    integer blocked_progress;
    initial begin
        init_tb;
        for (warm_set = 0; warm_set < NS; warm_set = warm_set + 1)
            for (warm_tag = 0; warm_tag < WAYS; warm_tag = warm_tag + 1) begin
                send_when_free(0, K_LD, line_addr(warm_tag, warm_set, HOT_BANK), 64'd0); tick;
            end
        wait_drained(0);
        $display("=== phase 1: P0 takes no answer for %0d cycles, P1 / P2 go on ===", PHASE_CYCLES);
        p1_before = answers_port[1]; p2_before = answers_port[2];
        for (step = 0; step < PHASE_CYCLES; step = step + 1) begin
            tick;
            read_enable = {PORTS{1'b1}};
            read_enable[0] = 1'b0;
            traffic_cycle(80, 0, 1, WAYS, 0);
        end
        blocked_progress = (answers_port[1] - p1_before) + (answers_port[2] - p2_before);
        $display("  INFO: while P0 was blocked: P1 got %0d answers, P2 got %0d (P0 outstanding %0d)",
                 answers_port[1] - p1_before, answers_port[2] - p2_before, n_out[0]);
        if (MIN_PROGRESS >= 0)
            check(blocked_progress >= MIN_PROGRESS, "PROGRESS: P1 + P2 got enough answers while P0 took none");
        release_and_drain;
        $display("=== phase 2: every port takes an answer every other cycle ===");
        for (step = 0; step < PHASE_CYCLES; step = step + 1) begin
            tick;
            read_enable = (step % 2) ? {PORTS{1'b1}} : {PORTS{1'b0}};
            traffic_cycle(80, {$random(seed)} % NS, {$random(seed)} % NS, WAYS, 10);
        end
        release_and_drain;
        $display("=== phase 3: P1 / P2 take an answer one cycle in four, P0 always ===");
        for (step = 0; step < PHASE_CYCLES; step = step + 1) begin
            tick;
            read_enable = {PORTS{1'b1}};
            read_enable[1] = ((step % 4) == 0);
            read_enable[2] = ((step % 4) == 2);
            traffic_cycle(85, {$random(seed)} % NS, {$random(seed)} % NS, WAYS, 10);
        end
        release_and_drain;
        $display("=== phase 4: no answers for %0d cycles (late LSU), then one-cycle pulses every 7 cycles ===", PHASE_CYCLES / 3);
        stop_lag = 1;
        for (step = 0; step < PHASE_CYCLES; step = step + 1) begin
            tick;
            read_enable = (step >= PHASE_CYCLES / 3 && (step % 7) == 0) ? {PORTS{1'b1}} : {PORTS{1'b0}};
            traffic_cycle(70, {$random(seed)} % NS, {$random(seed)} % NS, WAYS, 10);
        end
        release_and_drain;
        $display("=== phase 5: random 30 %% answers per port, hits and misses ===");
        for (step = 0; step < PHASE_CYCLES * 2; step = step + 1) begin
            tick;
            stop_lag = ((step / 100) % 2);
            traffic_cycle(70, {$random(seed)} % NS, {$random(seed)} % NS, NT, 15);
            read_enable[0] = (({$random(seed)} % 100) < 30);
            read_enable[1] = (({$random(seed)} % 100) < 30);
            read_enable[2] = (({$random(seed)} % 100) < 30);
        end
        release_and_drain;
        s0_report;
        $display("coverage bank %0d: oldest READY without credit %0d cycles, lowest arrival without credit %0d cycles; answers P0 %0d P1 %0d P2 %0d",
                 HOT_BANK, cov_oldest_no_credit, cov_lowest_no_credit, answers_port[0], answers_port[1], answers_port[2]);
        $display("coverage bank %0d (B-3): oldest READY without credit while another READY entry had one %0d cycles, a READY entry booked then %0d cycles (0 without the B-3 fix); port decode mismatches %0d",
                 HOT_BANK, cov_head_bypass, cov_head_bypass_booked, cov_field_mismatch);
        check(cov_oldest_no_credit > 0, "coverage: the oldest READY entry of bank 0 had no response credit");
        check(cov_lowest_no_credit > 0, "coverage: the lowest arrival of bank 0 had no response credit");
        check(cov_field_mismatch == 0, "probe: the test's packet field positions agree with the RTL");
        if (MIN_PROGRESS >= 0)
            check(cov_head_bypass_booked > 0, "PROGRESS (B-3 fix): a credited READY entry was booked past an uncredited older one");
        finish_tb("tb_s0_credit");
    end
endmodule
