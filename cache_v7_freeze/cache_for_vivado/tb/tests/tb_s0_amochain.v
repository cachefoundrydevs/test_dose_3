`timescale 1ns/1ps
`include "l1d_defines.vh"
module tb_s0_amochain;
`ifdef TINY
    localparam SETS = 4, WAYS = 2, LSU_BUF = 4, MSHR = 2, NCE = 1, VCS = 2, RFIFO = 2;
`else
    localparam SETS = `L1D_SETS, WAYS = `L1D_WAYS, LSU_BUF = `L1D_LSU_BUF_DEPTH,
               MSHR = `L1D_MSHR_ENTRIES, NCE = `L1D_MSHR_NC_ENTRIES, VCS = `L1D_VC_SLOTS,
               RFIFO = `L1D_RESP_FIFO_DEPTH;
`endif
`ifdef NBURST
    localparam N_BURSTS = `NBURST;
`else
    localparam N_BURSTS = 40;
`endif
`ifdef BLEN
    localparam BURST_CYCLES = `BLEN;
`else
    localparam BURST_CYCLES = 24;
`endif
`ifdef SEED
    localparam SEED0 = `SEED;
`else
    localparam SEED0 = 1;
`endif
`include "tb_ports_common.vh"
`include "tb_s0_common.vh"
    integer cov_amo_bubble;
    integer cov_amo_hit;
    initial begin cov_amo_bubble = 0; cov_amo_hit = 0; end
    genvar amo_gbank;
    generate
        for (amo_gbank = 0; amo_gbank < NB; amo_gbank = amo_gbank + 1) begin : g_amo_mon
            always @(posedge clk) if (!rst) begin
                if (dut.u_dcache.g_bank[amo_gbank].u_bank.u_bank_s0.amo_issued_now) cov_amo_bubble = cov_amo_bubble + 1;
                if (dut.u_dcache.g_bank[amo_gbank].u_bank.u_bank_r.amo_write_hit)        cov_amo_hit    = cov_amo_hit + 1;
            end
        end
    endgenerate
    task evict_line;
        input integer tag_num, set_num, bank_num;
        integer other_tag;
        begin
            for (other_tag = 0; other_tag < NT; other_tag = other_tag + 1)
                if (other_tag != tag_num) begin
                    send_when_free(other_tag % 2, K_LD, line_addr(other_tag, set_num, bank_num), 64'd0); tick;
                end
            wait_drained(0);
        end
    endtask
    task amo_burst;
        integer bank_num, set_num, tag_num, word_num, step, other_tag, req_entry, size_sel, half_sel;
        reg [ADDR_WIDTH-1:0] hot_line, hot_word, other_line;
        reg              p2_on_line;
        begin
            bank_num = {$random(seed)} % NB;
            set_num  = {$random(seed)} % NS;
            tag_num  = {$random(seed)} % NT;
            word_num = {$random(seed)} % 8;
            hot_line = line_addr(tag_num, set_num, bank_num);
            hot_word = hot_line + 8 * word_num;
            if (({$random(seed)} % 2) == 0) evict_line(tag_num, set_num, bank_num);
            for (step = 0; step < BURST_CYCLES; step = step + 1) begin
                p2_on_line = 1'b0;
                if (can_send(ST_PORT) && (({$random(seed)} % 100) < 90)) begin
                    p2_on_line = 1'b1;
                    if (({$random(seed)} % 100) < 89) begin
                        size_sel = (({$random(seed)} % 3) == 0) ? 2 : 3;
                        half_sel = {$random(seed)} % 2;
                        send(ST_PORT, K_AMO, 1'b0, size_sel, (size_sel == 2) ? hot_word + 4 * half_sel : hot_word,
                             {$random(seed), $random(seed)}, {$random(seed)} % 9, req_entry);
                    end else
                        send(ST_PORT, K_ST, 1'b0, 2'd3, hot_word, {$random(seed), $random(seed)}, OP_ADD, req_entry);
                end
                other_tag  = (tag_num + 1 + {$random(seed)} % (NT - 1)) % NT;
                other_line = line_addr(other_tag, set_num, bank_num);
                if (can_send(0) && (({$random(seed)} % 100) < 75))
                    send(0, K_LD, 1'b0, 2'd3, p2_on_line ? other_line + 8 * ({$random(seed)} % 8) : hot_word, 64'd0, OP_ADD, req_entry);
                if (can_send(1) && (({$random(seed)} % 100) < 75))
                    send(1, K_LD, 1'b0, (({$random(seed)} % 2) ? 2'd2 : 2'd3),
                         p2_on_line ? other_line + 8 * ({$random(seed)} % 8) : hot_line + 8 * ({$random(seed)} % 8), 64'd0, OP_ADD,
                         req_entry);
                tick;
            end
        end
    endtask
    integer burst_num;
    initial begin
        init_tb;
        for (burst_num = 0; burst_num < N_BURSTS; burst_num = burst_num + 1) begin
            amo_burst;
            if ((burst_num % 4) != 3) wait_drained(0);
        end
        wait_drained(0);
        s0_report;
        $display("coverage: AMOs %0d, AMO issue cycles (bubbles) %0d, amo_hit cycles in R %0d", n_kind[K_AMO], cov_amo_bubble, cov_amo_hit);
        check(n_kind[K_AMO] >= N_BURSTS * 2, "coverage: enough AMOs were sent (2 or more per burst on average)");
        check(cov_amo_bubble > 0,            "coverage: AMOs entered stage R (AMO bubbles)");
        check(cov_pipe_conflict > 0,         "coverage: a fresh request was cancelled in stage R (ghost, re-issued)");
        check(mon_cancel_errors == 0,        "stage R never saw a hazard on a BOOKED request");
        finish_tb("tb_s0_amochain");
    end
endmodule
