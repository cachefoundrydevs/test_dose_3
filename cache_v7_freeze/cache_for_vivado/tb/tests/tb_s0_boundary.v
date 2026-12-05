`timescale 1ns/1ps
`include "l1d_defines.vh"
module tb_s0_boundary;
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
    localparam N_OPS = 2000;
`endif
`ifdef ROUNDS
    localparam N_ROUNDS = `ROUNDS;
`else
    localparam N_ROUNDS = 48;
`endif
`ifdef SEED
    localparam SEED0 = `SEED;
`else
    localparam SEED0 = 1;
`endif
`include "tb_ports_common.vh"
`include "tb_s0_common.vh"
    localparam HOT_BANK = 2;
    integer cov_partial;
    integer cov_none;
    integer cov_room1_multi;
    integer cov_room2_triple;
    integer cov_drain;
    integer cov_drain_wait;
    integer arrivals_now, allocated_now;
    wire [3:0] hot_room = dut.u_dcache.g_bank[HOT_BANK].u_bank.u_bank_s0.tracker_free_cnt;
    initial begin
        cov_partial = 0; cov_none = 0; cov_room1_multi = 0; cov_room2_triple = 0; cov_drain = 0; cov_drain_wait = 0;
    end
    always @(posedge clk) if (!rst) begin
        arrivals_now  = dut.u_dcache.g_bank[HOT_BANK].u_bank.u_bank_s0.arrival_request_0 +
                        dut.u_dcache.g_bank[HOT_BANK].u_bank.u_bank_s0.arrival_request_1 +
                        dut.u_dcache.g_bank[HOT_BANK].u_bank.u_bank_s0.arrival_request_2 +
                        dut.u_dcache.g_bank[HOT_BANK].u_bank.u_bank_s0.arrival_request_3;
        allocated_now = dut.u_dcache.g_bank[HOT_BANK].u_bank.u_bank_s0.arrival_allocated_0 +
                        dut.u_dcache.g_bank[HOT_BANK].u_bank.u_bank_s0.arrival_allocated_1 +
                        dut.u_dcache.g_bank[HOT_BANK].u_bank.u_bank_s0.arrival_allocated_2 +
                        dut.u_dcache.g_bank[HOT_BANK].u_bank.u_bank_s0.arrival_allocated_3;
        if (arrivals_now >= 2 && allocated_now >= 1 && allocated_now < arrivals_now) cov_partial = cov_partial + 1;
        if (arrivals_now >= 1 && allocated_now == 0) cov_none = cov_none + 1;
        if (hot_room == 1 && arrivals_now >= 2) cov_room1_multi = cov_room1_multi + 1;
        if (hot_room == 2 && arrivals_now >= 3) cov_room2_triple = cov_room2_triple + 1;
        if (dut.u_dcache.g_bank[HOT_BANK].u_bank.u_bank_s0.drain_request) begin
            if (dut.u_dcache.g_bank[HOT_BANK].u_bank.u_bank_s0.drain_allocated) cov_drain = cov_drain + 1;
            else                                                            cov_drain_wait = cov_drain_wait + 1;
        end
    end
    integer fill_tag;
    task boundary_round;
        input integer room_target;
        input integer one_set;
        integer       waited, fill_port, trip_set, trip_tag, req_entry;
        begin
            waited = 0;
            fill_port = 0;
            while (hot_room > room_target && waited < 2000) begin
                if (can_send(fill_port)) begin
                    fill_tag = (fill_tag + 1) % NT;
                    send(fill_port, K_LD, 1'b0, 2'd3, line_addr(fill_tag, 1, HOT_BANK) + 8 * ({$random(seed)} % 8), 64'd0, OP_ADD,
                         req_entry);
                end
                fill_port = 1 - fill_port;
                tick;
                waited = waited + 1;
            end
            trip_set = one_set ? 0 : ({$random(seed)} % NS);
            trip_tag = {$random(seed)} % NT;
            waited = 0;
            while (!(can_send(0) && can_send(1) && can_send(ST_PORT)) && waited < 2000) begin tick; waited = waited + 1; end
            send(0, K_LD, 1'b0, 2'd3, line_addr(trip_tag, trip_set, HOT_BANK) + 8 * ({$random(seed)} % 8), 64'd0, OP_ADD, req_entry);
            send(1, K_LD, 1'b0, 2'd3, line_addr((trip_tag + 1) % NT, one_set ? 0 : (trip_set + 1) % NS, HOT_BANK) +
                 8 * ({$random(seed)} % 8), 64'd0, OP_ADD, req_entry);
            send(ST_PORT, K_ST, 1'b0, 2'd3, line_addr((trip_tag + 2) % NT, trip_set, HOT_BANK) + 8 * ({$random(seed)} % 8),
                 {$random(seed), $random(seed)}, OP_ADD, req_entry);
            tick;
            if (({$random(seed)} % 2) == 0) begin
                if (can_send(0)) send(0, K_LD, 1'b0, 2'd3, line_addr(trip_tag, trip_set, HOT_BANK), 64'd0, OP_ADD, req_entry);
                if (can_send(1)) send(1, K_LD, 1'b0, 2'd3, line_addr((trip_tag + 3) % NT, trip_set, HOT_BANK), 64'd0, OP_ADD, req_entry);
                if (can_send(ST_PORT) && !rule_r3_clash(line_addr((trip_tag + 4) % NT, trip_set, HOT_BANK), 1'b1))
                    send(ST_PORT, K_AMO, 1'b0, 2'd3, line_addr((trip_tag + 4) % NT, trip_set, HOT_BANK), 64'd5, OP_ADD, req_entry);
                tick;
            end
            if (({$random(seed)} % 4) == 0) wait_drained(0);
        end
    endtask
    task random_hot;
        input integer n_req;
        input integer late_stop;
        input integer burst_stall;
        integer start_issued, phase_cycles, port_num;
        begin
            start_issued = issued;
            phase_cycles = 0;
            stop_lag     = late_stop;
            while (issued < start_issued + n_req && phase_cycles < 300000) begin
                tick;
                phase_cycles = phase_cycles + 1;
                for (port_num = 0; port_num < SCALAR_PORTS; port_num = port_num + 1)
                    if (({$random(seed)} % 100) < 90)
                        send_typed(port_num, word_in_line({$random(seed)} % NT, {$random(seed)} % NS, HOT_BANK), 15);
                for (port_num = 0; port_num < PORTS; port_num = port_num + 1)
                    read_enable[port_num] = burst_stall ? ((phase_cycles % 40) >= 30) : (({$random(seed)} % 100) < 90);
            end
            release_and_drain;
        end
    endtask
    integer round_num;
    initial begin
        fill_tag = 0;
        init_tb;
        $display("=== phase A: %0d directed rounds, room 1 / 2 / 3 then three arrivals in one cycle ===", N_ROUNDS);
        for (round_num = 0; round_num < N_ROUNDS; round_num = round_num + 1)
            boundary_round(1 + round_num % 3, round_num % 2);
        wait_drained(0);
        $display("  partial allocations %0d, room 1 with 2+ arrivals %0d, room 2 with 3 arrivals %0d", cov_partial, cov_room1_multi,
                 cov_room2_triple);
        $display("=== phase B: random traffic to bank %0d (%0d requests) ===", HOT_BANK, N_OPS / 2);
        random_hot(N_OPS / 2, 0, 0);
        $display("=== phase C: late stop, answers stalled in bursts (%0d requests) ===", N_OPS - N_OPS / 2);
        random_hot(N_OPS - N_OPS / 2, 1, 1);
        s0_report;
        $display("coverage bank %0d: partial %0d, none %0d, room1+multi %0d, room2+triple %0d, drained %0d, drain waits %0d",
                 HOT_BANK, cov_partial, cov_none, cov_room1_multi, cov_room2_triple, cov_drain, cov_drain_wait);
        check(cov_partial > 0,     "coverage: some arrivals of one cycle got an entry and the others were skidded");
        check(cov_room1_multi > 0, "coverage: two or more arrivals met a tracker with exactly 1 free entry");
        check(cov_drain > 0,       "coverage: a skidded request was drained into the tracker");
        finish_tb("tb_s0_boundary");
    end
endmodule
