// ============================================================================
// tb_s0_credit.v  -  hard S0 test 4: RESPONSE CREDIT edges (answers not taken: the booking and the fresh issue must wait)
// ============================================================================
// IN SIMPLE WORDS
//   A CPU request may enter the pipeline only if its port's response FIFO will have a free place when it answers (the
//   credit, from lsu_response_fifo_free and _free_next). The fresh issue reads credit_q of the arriving port. The booking
//   takes the oldest READY entry whose port has a credit (B-3 fix, rtl_tm_opt 2026-11-30); in an RTL tree without the
//   fix it reads the credit of the OLDEST READY entry only, so an entry whose port takes no answers holds back the
//   booking of younger entries of other ports (BUGS.md B-3). A wrong credit loses an answer (FIFO overflow) or answers
//   twice. This test keeps
//   bank 0 busy with hits (and some misses) from the three scalar ports while the LSU takes answers in hard patterns:
//     phase 1  P0 takes NO answer for PHASE cycles while P1 / P2 go on (P0 on set 0, P1 / P2 on set 1), then all taken
//     phase 2  every port takes an answer every OTHER cycle
//     phase 3  P1 and P2 take an answer one cycle in four, P0 always
//     phase 4  no answer at all for PHASE/3 cycles with a late LSU, then one single-cycle pulse every 7 cycles
//     phase 5  random 30 % per port, loads, stores and AMOs, hits and misses on sets 0 and 1
//   The answers P1 and P2 get while P0 is blocked are printed. The design promises no number. Without the B-3 fix a READY
//   entry of P0 holds back every younger READY entry of P1 / P2 in that bank (9 answers in TINY, BUGS.md B-3); with the
//   fix about 80 to 120 are expected in TINY (estimate of docs/B3_FIX_DESIGN.md 6.3, not simulated). -d PROGRESS=n turns
//   the number into a check (P1 + P2 answers during the block >= n) and also checks that the fixed path ran (a credited
//   READY entry was booked while the older, uncredited oldest READY entry waited). Both fail on trees without the fix
//   (the reproducer of B-3); without PROGRESS they are only printed.
//   The probes read only names that exist in every RTL tree this test is compiled against (rtl_tm_opt, cache_v6/rtl,
//   cache_for_vivado/rtl, rtl_frozen, rtl_pf_opt): the oldest READY entry (the OLD pick) is rebuilt here from
//   u_tracker.ready_cand and u_tracker.older_than_flat, its port from u_s0.entry_packet_flat (field positions of
//   l1d_fields.vh, cross-checked against u_s0.oldest_ready_port), its credit from u_s0.credit_book_next.
//
// PASSES WHEN
//   no S0 monitor hit, no RTL "L1D ... ERROR" line, every answer correct and exactly once, nothing lost, memory equal after
//   the flush; the packet field positions of this test agree with the RTL; COVERAGE on bank 0: the oldest READY entry had
//   no credit, and the lowest arrival had no credit; with PROGRESS=n also: P1 and P2 got n or more answers while P0 was
//   blocked, and a credited READY entry was booked past the uncredited oldest one (the B-3 fixed path).
//
// DEFINES   TINY, SEED=n (default 1), PHASE=n (cycles of phases 1 to 4, default 600), PROGRESS=n (off by default)
// ============================================================================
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
    localparam PHASE_CYCLES = `PHASE;                            // cycles of phases 1 to 4
`else
    localparam PHASE_CYCLES = 600;
`endif
`ifdef PROGRESS
    localparam MIN_PROGRESS = `PROGRESS;                         // answers P1 + P2 must get while P0 is blocked (check on)
`else
    localparam MIN_PROGRESS = -1;                                // -1: only printed
`endif
`ifdef SEED
    localparam SEED0 = `SEED;
`else
    localparam SEED0 = 1;
`endif
`include "tb_ports_common.vh"
`include "tb_s0_common.vh"

    localparam HOT_BANK = 0;                                     // the bank under test

    // ---- B-3 (2026-11-30): sizes and packet field positions for the tree-neutral probes ----
    // The DUT is built with the default TRK_ENTRIES and packet fields (tb_ports_common.vh overrides neither), so they come
    // from the l1d_defines.vh macros, with the arithmetic of l1d_fields.vh lines 82-101 (the same in every tree):
    //   port LSB = data + addr + idx + master id + size + 4 flag bits (cacheable, rd_wr, amo, seq) + AMO op (4 bits)
    //   packet   = port LSB + port field + 3 bits (line, prefetch, prefetch unique)
    // The probe block checks these positions against u_s0.oldest_ready_port in every cycle the two picks agree.
    localparam TB_NE       = `L1D_TRK_ENTRIES;                   // default 8: tracker entries per bank
    localparam TB_PORT_W   = (PORTS > 1) ? $clog2(PORTS) : 1;    // default 2: bits of the port field
    localparam TB_PORT_LSB = `L1D_WRITE_DATA_WIDTH + `L1D_ADDR_W + `L1D_IDX_BITS + `L1D_MASTER_ID_BITS +
                             `L1D_MEM_SIZE_BITS + 4 + 4;         // default 143: lowest bit of the port field
    localparam TB_REQ_W    = TB_PORT_LSB + TB_PORT_W + 3;        // default 148: bits of a request packet

    // ---- the hot bank's signals read by the probes (names that exist in every RTL tree) ----
    wire [TB_NE-1:0]          hot_ready_cand;                    // READY entries without deps (tracker flops), TB_NE = 8 bits
    wire [TB_NE*TB_NE-1:0]    hot_older_than;                    // age rows: bit b*TB_NE + a = entry b older than a, 64 bits
    wire [TB_NE*TB_REQ_W-1:0] hot_entry_packets;                 // every entry's packet, 8 x 148 bits
    wire [PORTS-1:0]          hot_credit;                        // booking credit of each port for the next cycle, 4 bits
    wire                      hot_book_entry;                    // the booking takes a READY entry this cycle
    wire [TB_NE-1:0]          hot_new_pick;                      // the RTL's pick (oldest_ready_onehot), 8 bits
    wire [TB_PORT_W-1:0]      hot_new_pick_port;                 // its port (oldest_ready_port), 2 bits
    assign hot_ready_cand    = dut.u_dcache.g_bank[HOT_BANK].u_bank.u_s0.u_tracker.ready_cand;
    assign hot_older_than    = dut.u_dcache.g_bank[HOT_BANK].u_bank.u_s0.u_tracker.older_than_flat;
    assign hot_entry_packets = dut.u_dcache.g_bank[HOT_BANK].u_bank.u_s0.entry_packet_flat;
    assign hot_credit        = dut.u_dcache.g_bank[HOT_BANK].u_bank.u_s0.credit_book_next;
    assign hot_book_entry    = dut.u_dcache.g_bank[HOT_BANK].u_bank.u_s0.book_now_entry;
    assign hot_new_pick      = dut.u_dcache.g_bank[HOT_BANK].u_bank.u_s0.oldest_ready_onehot;
    assign hot_new_pick_port = dut.u_dcache.g_bank[HOT_BANK].u_bank.u_s0.oldest_ready_port;

    // ---- coverage on the hot bank and answers per port ----
    integer cov_oldest_no_credit;                                // cycles: the oldest READY entry's port had no credit
    integer cov_lowest_no_credit;                                // cycles: the lowest arrival's port had no credit
    integer cov_head_bypass;                                     // cycles: that, while another READY entry had a credit (B-3 case)
    integer cov_head_bypass_booked;                              // ... and a READY entry was booked (only the B-3 fixed RTL does it)
    integer cov_field_mismatch;                                  // cycles: this test's port decode differed from the RTL's
    integer answers_port [0:PORTS-1];                            // answers taken per port (whole test)
    integer cr_port;                                             // monitor loop variable: port
    integer pick_entry;                                          // probe loop variable: entry
    integer pick_other;                                          // probe loop variable: another entry, maybe older
    reg  [TB_NE-1:0]     old_pick_onehot;                        // the OLD pick: oldest of ready_cand, TB_NE = 8 bits
    reg  [TB_NE-1:0]     entry_credit;                           // per entry: its port has a booking credit, 8 bits
    reg  [TB_PORT_W-1:0] old_pick_port;                          // port of the old pick, 2 bits
    reg                  old_pick_blocked;                       // the old pick exists and its port has no credit
    reg                  ready_credited;                         // some READY entry's port has a credit
    initial begin
        cov_oldest_no_credit = 0; cov_lowest_no_credit = 0;
        cov_head_bypass = 0; cov_head_bypass_booked = 0; cov_field_mismatch = 0;
        for (cr_port = 0; cr_port < PORTS; cr_port = cr_port + 1) answers_port[cr_port] = 0;
    end
    always @(posedge clk) if (!rst) begin
        // the OLD pick (as the RTL before B-3 chose it: oldest of ready_cand by the age rows) and every entry's credit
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
        // the probe of the old RTL's "oldest_ready_valid && !oldest_ready_credit_ok", on every tree
        if (old_pick_blocked)
            cov_oldest_no_credit = cov_oldest_no_credit + 1;
        // the B-3 case (iv): the oldest READY entry has no credit, a younger READY one has; the fixed RTL books it
        if (old_pick_blocked && ready_credited) begin
            cov_head_bypass = cov_head_bypass + 1;
            if (hot_book_entry) cov_head_bypass_booked = cov_head_bypass_booked + 1;
        end
        // self-check of the field positions: when the RTL picks the old pick, both must name the same port
        if ((|old_pick_onehot) && (old_pick_onehot === hot_new_pick) && (old_pick_port !== hot_new_pick_port)) begin
            cov_field_mismatch = cov_field_mismatch + 1;   // counted as an error by the check at the end
            if (cov_field_mismatch == 1)
                $display("ERROR %0t: tb_s0_credit port decode %0d, RTL oldest_ready_port %0d (TB_PORT_LSB wrong?)",
                         $time, old_pick_port, hot_new_pick_port);
        end
        if ((|dut.u_dcache.g_bank[HOT_BANK].u_bank.u_s0.u_tracker.lowest_req) &&
            !dut.u_dcache.g_bank[HOT_BANK].u_bank.u_s0.u_tracker.lowest_credit)
            cov_lowest_no_credit = cov_lowest_no_credit + 1;
        for (cr_port = 0; cr_port < PORTS; cr_port = cr_port + 1)
            if (rsp_valid[cr_port] === 1'b1 && read_enable[cr_port]) answers_port[cr_port] = answers_port[cr_port] + 1;
    end

    // one request per scalar port and cycle (pct % of the cycles): P0 to set p0_set, P1 / P2 to set p12_set, tags < tag_count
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

    integer step, warm_tag, warm_set, p1_before, p2_before;      // loop variables and answer counts
    integer blocked_progress;                                    // answers P1 + P2 got while P0 was blocked
    initial begin
        init_tb;
        // warm-up: tags 0 .. WAYS-1 of sets 0 and 1 of bank 0 are in the cache (phases 1 to 4 hit)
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
