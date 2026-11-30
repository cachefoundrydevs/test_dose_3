// ============================================================================
// tb_s0_snoopstorm.v  -  hard S0 test 6: SNOOP STORM on the hot set (booking priority snoop > refill > entry, starvation)
// ============================================================================
// IN SIMPLE WORDS
//   The S0 books at most one operation per cycle: snoop > refill token > flush/clean token > oldest READY tracker entry >
//   an arrival > prefetch. A snoop waits while a store-class operation is in R / S1 / S2 (store in flight), a refill token
//   may lose to snoops at most SNP_STARVE times in a row, and a booking is cancelled for one cycle when its source's offer
//   changed. The coherence tests send snoops to random lines of the pool; this test points them at the lines the CPU is
//   busy with: the snoop generator's focus line follows the last store / AMO of the hot bank (bank 3), so snoops hit lines
//   that have READY or waiting tracker entries, lines being refilled (snoop waits for the MSHR) and lines in the victim
//   cache, while misses keep refill tokens coming.
//     phase 1  random traffic (70 % to bank 3, mostly set 0), answers taken 80 % of the cycles
//     phase 2  the same with a late LSU and answers stalled in bursts (the tracker stays full while snoops arrive)
//   Then snoops off, drain, flush, memory compare. The snoop generator checks every snoop answer (contract C1..C3).
//
// PASSES WHEN
//   no S0 monitor hit, no RTL "L1D ... ERROR" line, no snoop contract error, every answer correct, memory equal after the
//   flush; COVERAGE on bank 3: snoops issued, a snoop issued while a READY entry was waiting, refill tokens issued, and the
//   snoop generator got a "present" answer. Booking cancels, starvation-rule cycles and dirty answers are printed.
//
// DEFINES   TINY, SEED=n (default 1), NOPS=n (requests, default 3000), SNP=n (% of cycles a snoop starts, default 30)
// ============================================================================
`timescale 1ns/1ps
`include "l1d_defines.vh"
module tb_s0_snoopstorm;
`ifdef TINY
    localparam SETS = 4, WAYS = 2, LSU_BUF = 4, MSHR = 2, NCE = 1, VCS = 2, RFIFO = 2;
`else
    localparam SETS = `L1D_SETS, WAYS = `L1D_WAYS, LSU_BUF = `L1D_LSU_BUF_DEPTH,
               MSHR = `L1D_MSHR_ENTRIES, NCE = `L1D_MSHR_NC_ENTRIES, VCS = `L1D_VC_SLOTS,
               RFIFO = `L1D_RESP_FIFO_DEPTH;
`endif
`ifdef NOPS
    localparam N_OPS = `NOPS;                                    // requests over both phases
`else
    localparam N_OPS = 3000;
`endif
`ifdef SEED
    localparam SEED0 = `SEED;
`else
    localparam SEED0 = 1;
`endif
`ifdef SNP
    localparam SNP_PCT = `SNP;                                   // % of cycles the snoop generator starts a snoop
`else
    localparam SNP_PCT = 30;
`endif
    // connect the snoop generator in tb_ports_common.vh
`define TBP_SNOOP
`include "tb_ports_common.vh"
`include "tb_s0_common.vh"

    localparam HOT_BANK = 3;                                     // the bank under attack

    // ---- coverage on the hot bank (l1d_bank_s0 / l1d_book_select signals) ----
    integer cov_snoop_issue;                                     // snoops issued
    integer cov_snoop_over_entry;                                // snoops issued while a READY entry without deps waited
    integer cov_refill_issue;                                    // refill tokens issued
    integer cov_book_cancel;                                     // bookings cancelled (source offer changed)
    integer cov_starve;                                          // cycles the refill-starvation rule was armed
    integer cov_snoop_waits;                                     // cycles a snoop waited for a store in flight
    initial begin
        cov_snoop_issue = 0; cov_snoop_over_entry = 0; cov_refill_issue = 0; cov_book_cancel = 0; cov_starve = 0; cov_snoop_waits = 0;
    end
    always @(posedge clk) if (!rst) begin
        if (dut.u_dcache.g_bank[HOT_BANK].u_bank.u_s0.snoop_issue) begin
            cov_snoop_issue = cov_snoop_issue + 1;
            // B-3 (2026-11-30): u_tracker.ready_cand (a name of every RTL tree) instead of oldest_ready_valid, which since the
            // B-3 fix of rtl_tm_opt counts only entries whose port has a booking credit; |ready_cand is the old meaning
            if (|dut.u_dcache.g_bank[HOT_BANK].u_bank.u_s0.u_tracker.ready_cand) cov_snoop_over_entry = cov_snoop_over_entry + 1;
        end
        if (dut.u_dcache.g_bank[HOT_BANK].u_bank.u_s0.refill_issue) cov_refill_issue = cov_refill_issue + 1;
        if (dut.u_dcache.g_bank[HOT_BANK].u_bank.u_s0.book_valid_q && !dut.u_dcache.g_bank[HOT_BANK].u_bank.u_s0.book_issue)
            cov_book_cancel = cov_book_cancel + 1;
        if (dut.u_dcache.g_bank[HOT_BANK].u_bank.u_s0.u_book.starve_q) cov_starve = cov_starve + 1;
        if (dut.u_dcache.g_bank[HOT_BANK].u_bank.u_s0.u_book.snoop_waits) cov_snoop_waits = cov_snoop_waits + 1;
    end

    // stop new snoops and wait until the snoop generator has nothing open
    task snoops_off;
        integer waited;
        begin
            snp_en = 1'b0;
            waited = 0;
            while (!sg_idle && waited < 100000) begin tick; waited = waited + 1; end
            if (!sg_idle) begin errors = errors + 1; $display("ERROR %0t: snoops never finished", $time); end
        end
    endtask

    // one phase of random traffic; the snoop focus follows the last write to the hot bank
    task storm_phase;
        input integer n_req;
        input integer late_stop;                                 // 1: the LSU sees the stop one cycle late
        input integer burst_stall;                               // 1: answers stalled 25 of every 40 cycles
        integer start_issued, phase_cycles, port_num, bank_num, set_num, req_entry, size_sel;
        reg [ADDR_W-1:0] req_addr;
        begin
            start_issued = issued;
            phase_cycles = 0;
            stop_lag     = late_stop;
            while (issued < start_issued + n_req && phase_cycles < 300000) begin
                tick;
                phase_cycles = phase_cycles + 1;
                for (port_num = 0; port_num < SCALAR_PORTS; port_num = port_num + 1)
                    if (({$random(seed)} % 100) < 70 && can_send(port_num)) begin
                        bank_num = (({$random(seed)} % 100) < 70) ? HOT_BANK : ({$random(seed)} % NB);
                        set_num  = (({$random(seed)} % 4) == 0) ? 1 : 0;
                        req_addr = word_in_line({$random(seed)} % NT, set_num, bank_num);
                        if (port_num != ST_PORT) begin
                            if (!rule_r3_clash(req_addr, 1'b0)) send(port_num, K_LD, 1'b0, 2'd3, req_addr, 64'd0, OP_ADD, req_entry);
                        end else if (!rule_r3_clash(req_addr, 1'b1)) begin
                            if (({$random(seed)} % 100) < 15) begin
                                size_sel = (({$random(seed)} % 2) == 0) ? 3 : 2;
                                send(ST_PORT, K_AMO, 1'b0, size_sel, req_addr + ((size_sel == 2) ? 4 * ({$random(seed)} % 2) : 0),
                                     {$random(seed), $random(seed)}, {$random(seed)} % 9, req_entry);
                            end else
                                send(ST_PORT, K_ST, 1'b0, 2'd3, req_addr, {$random(seed), $random(seed)}, OP_ADD, req_entry);
                            if (bank_num == HOT_BANK) begin focus_v = 1'b1; focus_a = line_of(req_addr); end
                        end
                    end
                for (port_num = 0; port_num < PORTS; port_num = port_num + 1)
                    read_enable[port_num] = burst_stall ? ((phase_cycles % 40) >= 25) : (({$random(seed)} % 100) < 80);
            end
            stop_lag    = 0;
            read_enable = {PORTS{1'b1}};
        end
    endtask

    initial begin
        init_tb;
        snp_en = 1'b1;
        $display("=== phase 1: snoop storm (%0d %% of cycles) on the hot set of bank %0d ===", SNP_PCT, HOT_BANK);
        storm_phase(N_OPS / 2, 0, 0);
        $display("=== phase 2: the same with a late LSU and answers stalled in bursts ===");
        storm_phase(N_OPS - N_OPS / 2, 1, 1);
        wait_drained(0);
        snoops_off;
        focus_v = 1'b0;
        s0_report;
        $display("snoops: %0d sent (%0d invalidate), %0d answered (%0d present, %0d dirty, %0d absent), %0d cancelled",
                 u_snp.n_sent, u_snp.n_inv, u_snp.n_ans, u_snp.n_present, u_snp.n_dirty, u_snp.n_absent, u_snp.n_cancel);
        $display("coverage bank %0d: snoops issued %0d (%0d over a READY entry), refills %0d, booking cancels %0d, starve armed %0d, snoop waits %0d",
                 HOT_BANK, cov_snoop_issue, cov_snoop_over_entry, cov_refill_issue, cov_book_cancel, cov_starve, cov_snoop_waits);
        check(cov_snoop_issue > 0,      "coverage: snoops were issued in the hot bank");
        check(cov_snoop_over_entry > 0, "coverage: a snoop was issued while a READY tracker entry waited");
        check(cov_refill_issue > 0,     "coverage: refill tokens were issued in the hot bank");
        check(u_snp.n_present > 0,      "coverage: a snoop found its line present");
        finish_tb("tb_s0_snoopstorm");
    end
endmodule
