`timescale 1ns/1ps
`include "l1d_defines.vh"
module tb_s0_distance;
`ifdef TINY
    localparam SETS = 4, WAYS = 2, LSU_BUF = 4, MSHR = 2, NCE = 1, VCS = 2, RFIFO = 2;
`else
    localparam SETS = `L1D_SETS, WAYS = `L1D_WAYS, LSU_BUF = `L1D_LSU_BUF_DEPTH,
               MSHR = `L1D_MSHR_ENTRIES, NCE = `L1D_MSHR_NC_ENTRIES, VCS = `L1D_VC_SLOTS,
               RFIFO = `L1D_RESP_FIFO_DEPTH;
`endif
`ifdef NREP
    localparam SWEEPS = `NREP;
`else
    localparam SWEEPS = 1;
`endif
`ifdef SEED
    localparam SEED0 = `SEED;
`else
    localparam SEED0 = 1;
`endif
`include "tb_ports_common.vh"
`include "tb_s0_common.vh"
    localparam MAX_DIST = 8;
    integer kills_store [0:MAX_DIST-1];
    integer kills_amo   [0:MAX_DIST-1];
    integer cases_run;
    integer sweep_num, kind_num, relation_num, dist_num, hit_num;
    integer dist_init;
    task quiet;
        begin
            wait_drained(0);
            repeat (8) tick;
        end
    endtask
    task prime_line;
        input integer tag_num, set_num, bank_num;
        input integer want_hit;
        integer other_tag;
        begin
            if (want_hit != 0) begin
                send_when_free(0, K_LD, line_addr(tag_num, set_num, bank_num), 64'd0); tick;
            end else begin
                for (other_tag = 0; other_tag < NT; other_tag = other_tag + 1)
                    if (other_tag != tag_num) begin
                        send_when_free(other_tag % 2, K_LD, line_addr(other_tag, set_num, bank_num), 64'd0); tick;
                    end
            end
            quiet;
        end
    endtask
    task send_write;
        input integer      kind_sel;
        input [ADDR_WIDTH-1:0] write_addr;
        input integer      half_sel;
        input integer      size_sel;
        integer            write_entry;
        begin
            if (kind_sel == 0)
                send(ST_PORT, K_ST, 1'b0, 2'd3, write_addr, {$random(seed), $random(seed)}, OP_ADD, write_entry);
            else if (size_sel == 3)
                send(ST_PORT, K_AMO, 1'b0, 2'd3, write_addr, {$random(seed), $random(seed)}, {$random(seed)} % 9, write_entry);
            else
                send(ST_PORT, K_AMO, 1'b0, 2'd2, write_addr + 4 * half_sel, {$random(seed), $random(seed)}, {$random(seed)} % 9,
                     write_entry);
        end
    endtask
    task run_case;
        input integer kind_sel, relation, distance, want_hit;
        integer bank_num, set_num, tag_w, tag_r, word_w, word_r;
        integer two_readers, chain, half_sel, size_sel, kills_before, step;
        integer read_entry;
        reg [ADDR_WIDTH-1:0] write_addr, read_addr;
        begin
            bank_num    = {$random(seed)} % NB;
            set_num     = {$random(seed)} % NS;
            tag_w       = {$random(seed)} % NT;
            word_w      = {$random(seed)} % 8;
            two_readers = {$random(seed)} % 2;
            chain       = (({$random(seed)} % 4) == 0);
            half_sel    = {$random(seed)} % 2;
            size_sel    = (({$random(seed)} % 2) == 0) ? 3 : 2;
            write_addr  = line_addr(tag_w, set_num, bank_num) + 8 * word_w;
            case (relation)
                0: read_addr = write_addr;
                1: begin
                       word_r    = (word_w + 1 + {$random(seed)} % 7) % 8;
                       read_addr = line_addr(tag_w, set_num, bank_num) + 8 * word_r;
                   end
                2: begin
                       tag_r     = (tag_w + 1 + {$random(seed)} % (NT - 1)) % NT;
                       read_addr = line_addr(tag_r, set_num, bank_num) + 8 * ({$random(seed)} % 8);
                   end
                default: read_addr = line_addr({$random(seed)} % NT, (set_num + 1) % NS, bank_num) + 8 * ({$random(seed)} % 8);
            endcase
            prime_line(tag_w, set_num, bank_num, want_hit);
            kills_before = cov_pipe_conflict;
            send_write(kind_sel, write_addr, half_sel, size_sel);
            for (step = 0; step < distance; step = step + 1) tick;
            send(0, K_LD, 1'b0, 2'd3, read_addr, 64'd0, OP_ADD, read_entry);
            if (two_readers != 0) send(1, K_LD, 1'b0, 2'd3, read_addr, 64'd0, OP_ADD, read_entry);
            tick;
            if (chain != 0) begin
                send_write(kind_sel, write_addr, half_sel, size_sel); tick;
                send(1, K_LD, 1'b0, 2'd3, write_addr, 64'd0, OP_ADD, read_entry); tick;
            end
            quiet;
            if (kind_sel == 0) kills_store[distance] = kills_store[distance] + (cov_pipe_conflict - kills_before);
            else               kills_amo[distance]   = kills_amo[distance]   + (cov_pipe_conflict - kills_before);
            cases_run = cases_run + 1;
        end
    endtask
    initial begin
        for (dist_init = 0; dist_init < MAX_DIST; dist_init = dist_init + 1) begin
            kills_store[dist_init] = 0; kills_amo[dist_init] = 0;
        end
        cases_run = 0;
        init_tb;
        for (sweep_num = 0; sweep_num < SWEEPS; sweep_num = sweep_num + 1) begin
            $display("=== sweep %0d of %0d: write kind x relation x distance 0..%0d x hit/miss ===", sweep_num + 1, SWEEPS, MAX_DIST - 1);
            for (kind_num = 0; kind_num < 2; kind_num = kind_num + 1)
                for (relation_num = 0; relation_num < 4; relation_num = relation_num + 1)
                    for (dist_num = 0; dist_num < MAX_DIST; dist_num = dist_num + 1)
                        for (hit_num = 0; hit_num < 2; hit_num = hit_num + 1)
                            if (!(dist_num == 0 && relation_num < 2))
                                run_case(kind_num, relation_num, dist_num, hit_num);
        end
        $display("cases run: %0d", cases_run);
        $display("stage R cancels per distance (store): d0 %0d d1 %0d d2 %0d d3 %0d d4 %0d d5 %0d d6 %0d d7 %0d",
                 kills_store[0], kills_store[1], kills_store[2], kills_store[3], kills_store[4], kills_store[5], kills_store[6],
                 kills_store[7]);
        $display("stage R cancels per distance (AMO):   d0 %0d d1 %0d d2 %0d d3 %0d d4 %0d d5 %0d d6 %0d d7 %0d",
                 kills_amo[0], kills_amo[1], kills_amo[2], kills_amo[3], kills_amo[4], kills_amo[5], kills_amo[6], kills_amo[7]);
        s0_report;
        check(cov_pipe_conflict > 0,   "coverage: a fresh request was cancelled in stage R (ghost, re-issued)");
        check(cov_replay_conflict > 0, "coverage: an arriving request got a dependency on an older same-set entry");
        check(mon_cancel_errors == 0,  "stage R never saw a hazard on a BOOKED request");
        finish_tb("tb_s0_distance");
    end
endmodule
