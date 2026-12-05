`timescale 1ns/1ps
`include "l1d_defines.vh"
module tb_spec_coh;
`ifdef TINY
    localparam SETS = 4, WAYS = 2, LSU_BUF = 4, MSHR = 2, NCE = 1,
               VCS = 2, RFIFO = 2;
`else
    localparam SETS    = `L1D_SETS;
    localparam WAYS    = `L1D_WAYS;
    localparam LSU_BUF = `L1D_LSU_BUF_DEPTH;
    localparam MSHR    = `L1D_MSHR_ENTRIES;
    localparam NCE     = `L1D_MSHR_NC_ENTRIES;
    localparam VCS     = `L1D_VC_SLOTS;
    localparam RFIFO   = `L1D_RESP_FIFO_DEPTH;
`endif
`ifdef SEED
    localparam SEED0 = `SEED;
`else
    localparam SEED0 = 1;
`endif
`define TBP_SNOOP_DIRECT
`include "tb_ports_common.vh"
`include "tb_spec_common.vh"
    integer entry_load;
    integer entry_store;
    integer entry_lr;
    integer request_idx;
    integer line_idx;
    integer writes_before;
    reg              sc_ok;
    reg [ADDR_WIDTH-1:0] line_a;
    reg [WDW-1:0]    old_value;
    integer          answer_count;
    reg              answer_present;
    reg              answer_dirty;
    reg [LINE*8-1:0] answer_data;
    reg [ADDR_WIDTH-1:0] answer_line;
    integer          answers_present;
    integer          answers_dirty;
    reg              snoop_present;
    reg              snoop_dirty;
    reg [LINE*8-1:0] snoop_data;
    reg              snoop_busy;
    reg              maintenance_busy;
    initial begin : snoop_state_proc
        answer_count    = 0;
        answers_present = 0;
        answers_dirty   = 0;
        snoop_busy      = 1'b0;
        maintenance_busy = 1'b0;
    end
    always @(posedge clk) begin : snoop_answer_proc
        if (!rst && snpr_valid === 1'b1 && snpr_ready === 1'b1) begin
            answer_present = snpr_present;
            answer_dirty   = snpr_dirty;
            answer_data    = snpr_data;
            answer_line    = line_of(snpr_addr);
            answer_count   = answer_count + 1;
            if (snpr_present) answers_present = answers_present + 1;
            if (snpr_dirty)   answers_dirty   = answers_dirty + 1;
            if (snpr_dirty && !snpr_present) begin
                errors = errors + 1;
                $display("ERROR %0t: snoop answer dirty, not present",
                         $time);
            end
        end
    end
    function [LINE*8-1:0] ref_line;
        input [ADDR_WIDTH-1:0] a;
        integer byte_idx;
        begin
            for (byte_idx = 0; byte_idx < LINE; byte_idx = byte_idx + 1)
                ref_line[byte_idx*8 +: 8] =
                    ref_mem[line_of(a) + byte_idx];
        end
    endfunction
    function line_read_under_way;
        input [ADDR_WIDTH-1:0] a;
        integer slot_idx;
        begin
            line_read_under_way = (r_busy === 1'b1) &&
                                  (line_of(r_line) == line_of(a));
            for (slot_idx = 0; slot_idx < 256; slot_idx = slot_idx + 1)
                if (pend_v[slot_idx] === 1'b1 &&
                    line_of(pend_a[slot_idx*ADDR_WIDTH +: ADDR_WIDTH]) ==
                    line_of(a))
                    line_read_under_way = 1'b1;
        end
    endfunction
    function line_outstanding;
        input [ADDR_WIDTH-1:0] a;
        integer row_idx;
        begin
            line_outstanding = 1'b0;
            for (row_idx = 0; row_idx < NOUT; row_idx = row_idx + 1)
                if (out_v[row_idx] &&
                    line_of(out_addr[row_idx]) == line_of(a))
                    line_outstanding = 1'b1;
        end
    endfunction
    task snoop_and_wait;
        input [ADDR_WIDTH-1:0] a;
        input              invalidate;
        input              outside_write;
        integer waited;
        integer count_before;
        reg     ready_now;
        reg [WDW-1:0]    outside_value;
        reg [ADDR_WIDTH-1:0] outside_addr;
        integer byte_idx;
        begin
            snoop_busy = 1'b1;
            @(negedge clk);
            direct_hold_line  = line_of(a);
            direct_hold_valid = 1'b1;
            @(negedge clk);
            waited = 0;
            while (line_read_under_way(a) && waited < 20000) begin
                @(negedge clk);
                waited = waited + 1;
            end
            count_before       = answer_count;
            direct_snoop_addr  = a;
            direct_snoop_inv   = invalidate;
            direct_snoop_valid = 1'b1;
            ready_now = 1'b0;
            waited = 0;
            while (!ready_now && waited < 20000) begin
                #1;
                ready_now = (snp_ready === 1'b1);
                @(negedge clk);
                waited = waited + 1;
            end
            direct_snoop_valid = 1'b0;
            waited = 0;
            while (answer_count == count_before && waited < 20000) begin
                @(negedge clk);
                waited = waited + 1;
            end
            if (answer_count == count_before) begin
                errors = errors + 1;
                $display("ERROR %0t: snoop of %h never answered", $time, a);
            end
            snoop_present = answer_present;
            snoop_dirty   = answer_dirty;
            snoop_data    = answer_data;
            if (answer_line != line_of(a)) begin
                errors = errors + 1;
                $display("ERROR %0t: snoop answer for %h, sent for %h",
                         $time, answer_line, line_of(a));
            end
            @(posedge clk);
            if (outside_write && invalidate && !line_outstanding(a)) begin
                outside_addr  = line_of(a) + 8 * ({$random(seed)} % 8);
                outside_value = {$random(seed), $random(seed)};
                for (byte_idx = 0; byte_idx < 8; byte_idx = byte_idx + 1)
                begin
                    u_mem.mem[outside_addr[MEM_BITS-1:0] + byte_idx] =
                        outside_value[byte_idx*8 +: 8];
                    ref_mem[outside_addr[MEM_BITS-1:0] + byte_idx] =
                        outside_value[byte_idx*8 +: 8];
                end
            end
            repeat (2) @(negedge clk);
            direct_hold_valid = 1'b0;
            snoop_busy = 1'b0;
        end
    endtask
    task snoop_expect;
        input [ADDR_WIDTH-1:0] a;
        input              invalidate;
        input              expect_present;
        input              expect_dirty;
        input [8*64-1:0]   what;
        begin
            snoop_and_wait(a, invalidate, 1'b0);
            $display("  %0s snoop of %h: present %0d dirty %0d",
                     invalidate ? "invalidate" : "read", a, snoop_present,
                     snoop_dirty);
            check(snoop_present == expect_present &&
                  snoop_dirty == expect_dirty, what);
            if (expect_dirty && snoop_dirty)
                check(snoop_data == ref_line(a),
                      "the dirty snoop data is the latest line");
        end
    endtask
    task load_wait;
        input [ADDR_WIDTH-1:0] a;
        begin
            send_and_wait(0, K_LD, 1'b0, 2'd3, a, 0, OP_ADD, entry_load);
        end
    endtask
    task store_wait;
        input [ADDR_WIDTH-1:0] a;
        input [WDW-1:0]    value;
        begin
            send_and_wait(ST_PORT, K_ST, 1'b0, 2'd3, a, value, OP_ADD,
                          entry_store);
        end
    endtask
    function [ADDR_WIDTH-1:0] case_line;
        input integer k;
        begin
            case_line = line_addr(spread_tag(k), case_set(k % 3), k % NB);
        end
    endfunction
    task case_61;
        integer cycle_idx;
        begin
            case_begin(61, "reset with requests at the pins: ignored");
            flush_and_compare("TC61: before the reset");
            @(negedge clk);
            rst = 1'b1;
            for (cycle_idx = 0; cycle_idx < 20; cycle_idx = cycle_idx + 1)
            begin
                req_valid     = {PORTS{1'b0}};
                req_valid[2:0] = 3'b111;
                req_cacheable = {PORTS{1'b1}};
                req_is_write  = 4'b0100;
                req_atomic    = {PORTS{1'b0}};
                req_is_amo    = {PORTS{1'b0}};
                req_size      = {PORTS{2'd3}};
                req_addr      = {PORTS{case_line(cycle_idx % 5)}};
                req_data      = {PORTS{{$random(seed), $random(seed)}}};
                @(negedge clk);
            end
            req_valid = {PORTS{1'b0}};
            rst = 1'b0;
            window_reset;
            writes_before = axi_write_count;
            repeat (300) tick;
            check(window_answers[0] + window_answers[1] +
                  window_answers[2] == 0,
                  "TC61: no answer for a request seen during reset");
            check(axi_write_count == writes_before,
                  "TC61: no memory write after the reset");
            for (line_idx = 0; line_idx < 5; line_idx = line_idx + 1) begin
                store_wait(case_line(line_idx) + 8,
                           {32'h6161_0000 | line_idx, 32'h0});
                load_wait(case_line(line_idx) + 8);
            end
            flush_and_compare("TC61: after the reset and new traffic");
            case_end;
        end
    endtask
    task case_62;
        begin
            case_begin(62, "clean writes back and keeps the lines");
            for (line_idx = 0; line_idx < 8; line_idx = line_idx + 1)
                store_wait(case_line(line_idx) + 16,
                           {32'h6262_0000 | line_idx, 32'hC1EA_0000});
            clean_and_compare("TC62: after the clean");
            quiesce(QUIET_CYCLES);
            for (line_idx = 0; line_idx < 8; line_idx = line_idx + 1) begin
                load_wait(case_line(line_idx) + 16);
                check_latency_at_most(entry_load, LAT1_LIMIT,
                                      "TC62: a cleaned line still hits");
            end
            case_end;
        end
    endtask
    task case_63;
        begin
            case_begin(63, "flush writes back and empties the cache");
            for (line_idx = 0; line_idx < 8; line_idx = line_idx + 1)
                store_wait(case_line(line_idx) + 24,
                           {32'h6363_0000 | line_idx, 32'hF105_0000});
            flush_and_compare("TC63: after the flush");
            quiesce(QUIET_CYCLES);
            for (line_idx = 0; line_idx < 8; line_idx = line_idx + 1) begin
                load_wait(case_line(line_idx) + 24);
                check_latency_above(entry_load, LAT1_LIMIT,
                                    "TC63: a flushed line misses");
            end
            case_end;
        end
    endtask
    task case_64;
        begin
            case_begin(64, "clean and flush of a clean cache write nothing");
            empty_cache;
            for (line_idx = 0; line_idx < 8; line_idx = line_idx + 1)
                load_wait(case_line(line_idx));
            quiesce(QUIET_CYCLES);
            writes_before = axi_write_count;
            pulse_and_wait(1'b0);
            check(axi_write_count == writes_before,
                  "TC64: clean of unchanged lines writes nothing");
            pulse_and_wait(1'b1);
            check(axi_write_count == writes_before,
                  "TC64: flush of unchanged lines writes nothing");
            case_end;
        end
    endtask
    task case_65;
        begin
            case_begin(65, "flush while stores and loads are in flight");
            for (line_idx = 0; line_idx < 6; line_idx = line_idx + 1) begin
                send_when_free(ST_PORT, K_ST, 1'b0, 2'd3,
                               case_line(line_idx) + 32,
                               {32'h6565_0000 | line_idx, 32'hB05E_0000},
                               OP_ADD, entry_store);
                send_when_free(line_idx % 2, K_LD, 1'b0, 2'd3,
                               case_line(line_idx + 6) + 32, 0, OP_ADD,
                               entry_load);
            end
            pulse_and_wait(1'b1);
            quiesce(0);
            flush_and_compare("TC65: after the second flush");
            case_end;
        end
    endtask
    task case_66;
        begin
            case_begin(66, "read snoop of a changed line");
            line_a = case_line(0);
            store_wait(line_a + 8, 64'h6666_6666_0000_0001);
            quiesce(20);
            snoop_expect(line_a, 1'b0, 1'b1, 1'b1,
                         "TC66: present and dirty with the latest data");
            quiesce(QUIET_CYCLES);
            load_wait(line_a + 8);
            check_latency_at_most(entry_load, LAT1_LIMIT,
                                  "TC66: the line stayed (shared): a hit");
            flush_and_compare("TC66: after the flush");
            case_end;
        end
    endtask
    task case_67;
        begin
            case_begin(67, "invalidate snoop of a changed line");
            line_a = case_line(1);
            store_wait(line_a + 16, 64'h6767_6767_0000_0002);
            quiesce(20);
            snoop_expect(line_a, 1'b1, 1'b1, 1'b1,
                         "TC67: present and dirty with the latest data");
            quiesce(QUIET_CYCLES);
            load_wait(line_a + 16);
            check_latency_above(entry_load, LAT1_LIMIT,
                                "TC67: the line is gone: a miss");
            case_end;
        end
    endtask
    task case_68;
        begin
            case_begin(68, "invalidate snoop of an unchanged line");
            empty_cache;
            line_a = case_line(2);
            load_wait(line_a);
            quiesce(20);
            snoop_expect(line_a, 1'b1, 1'b1, 1'b0,
                         "TC68: present, not dirty");
            quiesce(QUIET_CYCLES);
            load_wait(line_a + 8);
            check_latency_above(entry_load, LAT1_LIMIT,
                                "TC68: the line is gone: a miss");
            case_end;
        end
    endtask
    task case_69;
        begin
            case_begin(69, "snoop of a line not in the cache");
            empty_cache;
            line_a = case_line(3);
            snoop_expect(line_a, 1'b0, 1'b0, 1'b0,
                         "TC69: read snoop: not present");
            snoop_expect(line_a, 1'b1, 1'b0, 1'b0,
                         "TC69: invalidate snoop: not present");
            case_end;
        end
    endtask
    task case_70;
        begin
            case_begin(70, "read snoop of a shared line");
            empty_cache;
            line_a = case_line(4);
            mem_sh_mode = 2'd2;
            load_wait(line_a);
            mem_sh_mode = 2'd0;
            quiesce(20);
            snoop_expect(line_a, 1'b0, 1'b1, 1'b0,
                         "TC70: present, not dirty");
            quiesce(QUIET_CYCLES);
            load_wait(line_a + 8);
            check_latency_at_most(entry_load, LAT1_LIMIT,
                                  "TC70: the shared line stayed: a hit");
            case_end;
        end
    endtask
    task case_71;
        begin
            case_begin(71, "store to a shared line upgrades it");
            empty_cache;
            line_a = case_line(5);
            mem_sh_mode = 2'd2;
            load_wait(line_a);
            mem_sh_mode = 2'd0;
            quiesce(QUIET_CYCLES);
            store_wait(line_a + 40, 64'h7171_7171_0000_0005);
            check_latency_above(entry_store, LAT1_LIMIT,
                                "TC71: the store waited for the upgrade");
            quiesce(20);
            snoop_expect(line_a, 1'b0, 1'b1, 1'b1,
                         "TC71: a read snoop then finds it dirty");
            flush_and_compare("TC71: after the flush");
            case_end;
        end
    endtask
    task case_72;
        begin
            case_begin(72, "invalidate, outside write, load sees new data");
            line_a = case_line(6);
            load_wait(line_a);
            quiesce(20);
            snoop_and_wait(line_a, 1'b1, 1'b1);
            check(snoop_present, "TC72: the line was present");
            quiesce(20);
            for (request_idx = 0; request_idx < 8;
                 request_idx = request_idx + 1)
                load_wait(line_a + 8 * request_idx);
            case_end;
        end
    endtask
    task case_73;
        begin
            case_begin(73, "read snoop then invalidate snoop, one line");
            line_a = case_line(7);
            store_wait(line_a + 48, 64'h7373_7373_0000_0007);
            quiesce(20);
            snoop_expect(line_a, 1'b0, 1'b1, 1'b1,
                         "TC73: read snoop: dirty data handed over");
            snoop_expect(line_a, 1'b1, 1'b1, 1'b0,
                         "TC73: invalidate snoop: present, now clean");
            quiesce(QUIET_CYCLES);
            load_wait(line_a + 48);
            check_latency_above(entry_load, LAT1_LIMIT,
                                "TC73: the line is gone: a miss");
            case_end;
        end
    endtask
    task case_74;
        begin
            case_begin(74, "LR, invalidate snoop, SC fails");
            line_a = case_line(8);
            load_wait(line_a);
            send_and_wait(0, K_LR, 1'b0, 2'd3, line_a + 8, 0, OP_ADD,
                          entry_lr);
            snoop_and_wait(line_a, 1'b1, 1'b0);
            old_value = ref_read(line_a + 8, 2'd3);
            sc_check(line_a + 8, 2'd3, ~old_value, 2,
                     "TC74: SC after an invalidate snoop fails", sc_ok);
            load_wait(line_a + 8);
            check(got_d[entry_load] == old_value,
                  "TC74: the failed SC wrote nothing");
            case_end;
        end
    endtask
    task case_75;
        begin
            case_begin(75, "LR, read snoop, SC (either outcome, OI-16)");
            line_a = case_line(9);
            load_wait(line_a);
            send_and_wait(0, K_LR, 1'b0, 2'd3, line_a + 16, 0, OP_ADD,
                          entry_lr);
            snoop_and_wait(line_a, 1'b0, 1'b0);
            sc_check(line_a + 16, 2'd3, got_d[entry_lr] + 64'd75, 0,
                     "TC75: SC after a read snoop (succeeds or fails, OI-16)", sc_ok);
            flush_and_compare("TC75: after the flush");
            case_end;
        end
    endtask
    task case_76;
        begin
            case_begin(76, "snoops after a flush find nothing");
            for (line_idx = 10; line_idx < 14; line_idx = line_idx + 1)
                store_wait(case_line(line_idx) + 8,
                           {32'h7676_0000 | line_idx, 32'h0});
            flush_and_compare("TC76: after the flush");
            for (line_idx = 10; line_idx < 14; line_idx = line_idx + 1)
                snoop_expect(case_line(line_idx), line_idx % 2, 1'b0, 1'b0,
                             "TC76: not present after the flush");
            case_end;
        end
    endtask
    task case_77;
        begin
            case_begin(77, "clean, then invalidate snoop: not dirty");
            line_a = case_line(14);
            store_wait(line_a + 56, 64'h7777_7777_0000_000E);
            clean_and_compare("TC77: after the clean");
            snoop_expect(line_a, 1'b1, 1'b1, 1'b0,
                         "TC77: present, clean after the clean");
            case_end;
        end
    endtask
    task case_78;
        integer gap_idx;
        reg [LINE*8-1:0] line_before;
        reg [LINE*8-1:0] line_after;
        begin
            case_begin(78, "store and read snoop of one line together");
            line_a = case_line(15);
            store_wait(line_a, 64'h7878_0000_0000_0000);
            quiesce(20);
            for (gap_idx = 0; gap_idx < 4; gap_idx = gap_idx + 1) begin
                line_before = ref_line(line_a);
                send_when_free(ST_PORT, K_ST, 1'b0, 2'd3,
                               line_a + 8 * (gap_idx + 1),
                               {32'h7878_0000 | gap_idx, 32'hABCD_0000},
                               OP_ADD, entry_store);
                line_after = ref_line(line_a);
                repeat (gap_idx) tick;
                snoop_and_wait(line_a, 1'b0, 1'b0);
                check(!snoop_dirty || snoop_data == line_before ||
                      snoop_data == line_after,
                      "TC78: snoop data is the line before or after");
                wait_entry(entry_store);
                quiesce(20);
                store_wait(line_a, {32'h7878_1111, gap_idx});
            end
            flush_and_compare("TC78: after the flush");
            case_end;
        end
    endtask
    task pool_traffic;
        input integer ops;
        input integer maintenance;
        integer sent;
        integer port_pick;
        integer maintenance_done;
        reg [ADDR_WIDTH-1:0] pool_addr;
        begin
            sent = 0;
            maintenance_done = 0;
            while (sent < ops) begin
                for (port_pick = 0; port_pick < 3; port_pick = port_pick + 1)
                begin
                    pool_addr = line_addr(spread_tag({$random(seed)} % 6),
                                          case_set({$random(seed)} % 2),
                                          {$random(seed)} % NB) +
                                8 * ({$random(seed)} % 8);
                    if (sent < ops && can_send(port_pick) &&
                        !rule_r3_clash(pool_addr, port_pick == ST_PORT) &&
                        ({$random(seed)} % 100) < 50) begin
                        send(port_pick,
                             (port_pick == ST_PORT) ? K_ST : K_LD, 1'b0,
                             2'd3, pool_addr,
                             {$random(seed), $random(seed)}, OP_ADD,
                             entry_load);
                        sent = sent + 1;
                    end
                end
                tick;
                if (maintenance != 0 && maintenance_done < 2 &&
                    sent >= ((maintenance_done + 1) * ops) / 3) begin
                    maintenance_busy = 1'b1;
                    while (snoop_busy) tick;
                    pulse_and_wait(maintenance_done == 1);
                    maintenance_busy = 1'b0;
                    maintenance_done = maintenance_done + 1;
                end
            end
            wait_drained(0);
        end
    endtask
    reg traffic_done;
    task pool_snoops;
        input outside_writes;
        integer pause;
        reg [ADDR_WIDTH-1:0] snoop_addr;
        begin
            while (!traffic_done) begin
                pause = {$random(seed)} % 12;
                repeat (pause) @(negedge clk);
                snoop_addr = line_addr(spread_tag({$random(seed)} % 6),
                                       case_set({$random(seed)} % 2),
                                       {$random(seed)} % NB) +
                             ({$random(seed)} % LINE);
                if (!maintenance_busy && !traffic_done)
                    snoop_and_wait(snoop_addr, ({$random(seed)} % 2),
                                   outside_writes);
            end
        end
    endtask
    task case_79;
        integer dirty_before;
        begin
            case_begin(79, "snoops while ports use the same lines");
            dirty_before = answers_dirty;
            traffic_done = 1'b0;
            fork
                begin : traffic_thread
                    pool_traffic(600, 0);
                    traffic_done = 1'b1;
                end
                pool_snoops(1'b0);
            join
            $display("  snoop answers so far %0d, dirty in this case %0d",
                     answer_count, answers_dirty - dirty_before);
            check(answers_dirty > dirty_before,
                  "TC79: some snoops found changed lines");
            flush_and_compare("TC79: after the flush");
            case_end;
        end
    endtask
    task case_80;
        begin
            case_begin(80, "snoops, outside writes, clean, flush, traffic");
            traffic_done = 1'b0;
            fork
                begin : traffic_thread
                    pool_traffic(900, 1);
                    traffic_done = 1'b1;
                end
                pool_snoops(1'b1);
            join
            flush_and_compare("TC80: after the final flush");
            case_end;
        end
    endtask
    initial begin : test_program_proc
        init_tb;
        if (case_wanted(61)) case_61;
        if (case_wanted(62)) case_62;
        if (case_wanted(63)) case_63;
        if (case_wanted(64)) case_64;
        if (case_wanted(65)) case_65;
        if (case_wanted(66)) case_66;
        if (case_wanted(67)) case_67;
        if (case_wanted(68)) case_68;
        if (case_wanted(69)) case_69;
        if (case_wanted(70)) case_70;
        if (case_wanted(71)) case_71;
        if (case_wanted(72)) case_72;
        if (case_wanted(73)) case_73;
        if (case_wanted(74)) case_74;
        if (case_wanted(75)) case_75;
        if (case_wanted(76)) case_76;
        if (case_wanted(77)) case_77;
        if (case_wanted(78)) case_78;
        if (case_wanted(79)) case_79;
        if (case_wanted(80)) case_80;
        spec_finish("tb_spec_coh");
    end
endmodule
