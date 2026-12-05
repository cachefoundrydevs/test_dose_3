`timescale 1ns/1ps
`include "l1d_defines.vh"
module tb_spec_vpu;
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
`define TBP_VPU
`include "tb_ports_common.vh"
`include "tb_spec_common.vh"
    integer entry_load;
    integer entry_load_b;
    integer entry_store;
    integer entry_vector;
    integer entry_vector_b;
    integer request_idx;
    integer line_idx;
    integer port_pick;
    integer sent_count;
    integer hold_cycle;
    integer late_sends;
    reg              sc_ok;
    reg [ADDR_WIDTH-1:0] line_a;
    reg [ADDR_WIDTH-1:0] line_b;
    reg [LINE*8-1:0] line_data;
    function [LINE*8-1:0] random_line;
        input integer dummy;
        integer word_idx;
        begin
            for (word_idx = 0; word_idx < LINE / 4; word_idx = word_idx + 1)
                random_line[word_idx*32 +: 32] = $random(seed);
        end
    endfunction
    function [ADDR_WIDTH-1:0] case_line;
        input integer k;
        begin
            case_line = line_addr(spread_tag(k), case_set(k % 3), k % NB);
        end
    endfunction
    function [ADDR_WIDTH-1:0] walk_line;
        input integer base_tag;
        input integer i;
        begin
            walk_line = base_tag * TAG_STRIDE + i * LINE;
        end
    endfunction
    task case_81;
        begin
            case_begin(81, "vector load of a cold line");
            empty_cache;
            line_a = case_line(0);
            vpu_send_and_wait(1'b0, line_a, {(LINE*8){1'b0}}, entry_vector);
            $display("  latency %0d", vpu_latency_of(entry_vector));
            check(vpu_latency_of(entry_vector) > MISS_ABOVE,
                  "TC81: the vector load of a cold line is a miss");
            case_end;
        end
    endtask
    task case_82;
        begin
            case_begin(82, "isolated vector load hit: 4 cycles");
            line_a = case_line(1);
            warm_line(line_a);
            quiesce(QUIET_CYCLES);
            vpu_send_and_wait(1'b0, line_a, {(LINE*8){1'b0}}, entry_vector);
            $display("  latency %0d", vpu_latency_of(entry_vector));
            check(vpu_latency_of(entry_vector) == HIT_CYCLES,
                  "TC82: vector load hit in 4 cycles");
            case_end;
        end
    endtask
    task case_83;
        begin
            case_begin(83, "vector store, then scalar loads of the line");
            line_a = case_line(2);
            warm_line(line_a);
            vpu_send_and_wait(1'b1, line_a, random_line(0), entry_vector);
            for (request_idx = 0; request_idx < 8;
                 request_idx = request_idx + 1)
                send_when_free(request_idx % 2, K_LD, 1'b0, 2'd3,
                               line_a + 8 * request_idx, 0, OP_ADD,
                               entry_load);
            quiesce(0);
            case_end;
        end
    endtask
    task case_84;
        begin
            case_begin(84, "scalar stores, then a vector load");
            line_a = case_line(3);
            warm_line(line_a);
            send_when_free(ST_PORT, K_ST, 1'b0, 2'd0, line_a + 3, 64'h84,
                           OP_ADD, entry_store);
            send_when_free(ST_PORT, K_ST, 1'b0, 2'd1, line_a + 18, 64'h8418,
                           OP_ADD, entry_store);
            send_when_free(ST_PORT, K_ST, 1'b0, 2'd2, line_a + 36,
                           64'h8436_8436, OP_ADD, entry_store);
            send_when_free(ST_PORT, K_ST, 1'b0, 2'd3, line_a + 56,
                           64'h8456_8456_8456_8456, OP_ADD, entry_store);
            vpu_send_when_free(1'b0, line_a, {(LINE*8){1'b0}},
                               entry_vector);
            quiesce(0);
            case_end;
        end
    endtask
    task case_85;
        begin
            case_begin(85, "vector store to a cold line");
            empty_cache;
            line_a = case_line(4);
            vpu_send_and_wait(1'b1, line_a, random_line(0), entry_vector);
            for (request_idx = 0; request_idx < 8;
                 request_idx = request_idx + 1)
                send_when_free(request_idx % 2, K_LD, 1'b0, 2'd3,
                               line_a + 8 * request_idx, 0, OP_ADD,
                               entry_load);
            flush_and_compare("TC85: after the flush");
            case_end;
        end
    endtask
    task case_86;
        begin
            case_begin(86, "vector store, vector load next cycle");
            line_a = case_line(5);
            warm_line(line_a);
            line_data = random_line(0);
            vpu_send_when_free(1'b1, line_a, line_data, entry_vector);
            tick;
            vpu_send_when_free(1'b0, line_a, {(LINE*8){1'b0}},
                               entry_vector_b);
            quiesce(0);
            check(vgot_t[entry_vector_b] >= vgot_t[entry_vector],
                  "TC86: the load answered after the store");
            case_end;
        end
    endtask
    task case_87;
        begin
            case_begin(87, "vector and scalar load of one line, one cycle");
            line_a = case_line(6);
            warm_line(line_a);
            quiesce(QUIET_CYCLES);
            send_vpu(1'b0, line_a, {(LINE*8){1'b0}}, entry_vector);
            send(0, K_LD, 1'b0, 2'd3, line_a + 40, 0, OP_ADD, entry_load);
            tick;
            quiesce(0);
            check(vgot_t[entry_vector] - vout_t[entry_vector] <= LAT1_LIMIT
                  && latency_of(entry_load) <= LAT1_LIMIT,
                  "TC87: both answered within LAT-1");
            case_end;
        end
    endtask
    task case_88;
        begin
            case_begin(88, "three vector stores in a row to one bank");
            for (line_idx = 0; line_idx < 3; line_idx = line_idx + 1)
                warm_line(line_addr(spread_tag(line_idx), case_set(line_idx),
                                    1));
            quiesce(20);
            for (line_idx = 0; line_idx < 3; line_idx = line_idx + 1)
                vpu_send_when_free(1'b1,
                                   line_addr(spread_tag(line_idx),
                                             case_set(line_idx), 1),
                                   random_line(0), entry_vector);
            for (line_idx = 0; line_idx < 3; line_idx = line_idx + 1)
                vpu_send_when_free(1'b0,
                                   line_addr(spread_tag(line_idx),
                                             case_set(line_idx), 1),
                                   {(LINE*8){1'b0}}, entry_vector);
            flush_and_compare("TC88: after the flush");
            case_end;
        end
    endtask
    task case_89;
        begin
            case_begin(89, "vector loads to 4 banks, one per cycle");
            for (line_idx = 0; line_idx < NB; line_idx = line_idx + 1)
                warm_line(line_addr(7, case_set(0), line_idx));
            quiesce(QUIET_CYCLES);
            window_reset;
            for (line_idx = 0; line_idx < NB; line_idx = line_idx + 1) begin
                send_vpu(1'b0, line_addr(7, case_set(0), line_idx),
                         {(LINE*8){1'b0}}, entry_vector);
                tick;
            end
            quiesce(0);
            $display("  vector answers %0d, max latency %0d",
                     window_answers[PORTS], window_max_latency[PORTS]);
            check(window_answers[PORTS] == NB &&
                  window_max_latency[PORTS] <= LAT1_LIMIT,
                  "TC89: every vector hit within LAT-1");
            case_end;
        end
    endtask
    task case_90;
        begin
            case_begin(90, "vector unit takes no answers: scalars go on");
            line_a = line_addr(8, case_set(0), 0);
            line_b = line_addr(8, case_set(0), 1);
            warm_line(line_a);
            warm_line(line_b);
            warm_line(line_b + LINE);
            quiesce(QUIET_CYCLES);
            window_reset;
            vread_enable = 1'b0;
            for (request_idx = 0; request_idx < 6;
                 request_idx = request_idx + 1)
                vpu_send_when_free(1'b0, line_a, {(LINE*8){1'b0}},
                                   entry_vector);
            for (hold_cycle = 0; hold_cycle < 200;
                 hold_cycle = hold_cycle + 1) begin
                if (can_send(0))
                    send(0, K_LD, 1'b0, 2'd3, line_b + 8 * (hold_cycle % 8),
                         0, OP_ADD, entry_load);
                if (can_send(1))
                    send(1, K_LD, 1'b0, 2'd3,
                         line_b + LINE + 8 * (hold_cycle % 8), 0, OP_ADD,
                         entry_load_b);
                tick;
                vread_enable = 1'b0;
            end
            $display("  during the hold: vector %0d, P0 %0d, P1 %0d",
                     window_answers[PORTS], window_answers[0],
                     window_answers[1]);
            check(window_answers[PORTS] == 0,
                  "TC90: the vector unit took no answer (held)");
            check(window_answers[0] + window_answers[1] >= 200,
                  "TC90: the scalar ports kept being answered");
            vread_enable = 1'b1;
            quiesce(0);
            check(window_answers[PORTS] == 6,
                  "TC90: the vector unit got its 6 answers later");
            case_end;
        end
    endtask
    task case_91;
        begin
            case_begin(91, "vector store to a shared line: upgrade");
            empty_cache;
            line_a = case_line(9);
            mem_sh_mode = 2'd2;
            warm_line(line_a);
            mem_sh_mode = 2'd0;
            quiesce(QUIET_CYCLES);
            vpu_send_and_wait(1'b1, line_a, random_line(0), entry_vector);
            $display("  latency %0d", vpu_latency_of(entry_vector));
            check(vpu_latency_of(entry_vector) > LAT1_LIMIT,
                  "TC91: the vector store waited for the upgrade");
            for (request_idx = 0; request_idx < 8;
                 request_idx = request_idx + 1)
                send_when_free(request_idx % 2, K_LD, 1'b0, 2'd3,
                               line_a + 8 * request_idx, 0, OP_ADD,
                               entry_load);
            flush_and_compare("TC91: after the flush");
            case_end;
        end
    endtask
    task case_92;
        begin
            case_begin(92, "vector stores to 32 lines, then a flush");
            for (line_idx = 0; line_idx < 32; line_idx = line_idx + 1)
                vpu_send_when_free(1'b1, walk_line(26, line_idx * 3),
                                   random_line(0), entry_vector);
            flush_and_compare("TC92: after the flush");
            case_end;
        end
    endtask
    task case_93;
        integer cycle_idx;
        begin
            case_begin(93, "vector unit sees stop late: nothing lost");
            empty_cache;
            stop_lag   = 1;
            sent_count = 0;
            late_sends = 0;
            for (cycle_idx = 0; cycle_idx < 120; cycle_idx = cycle_idx + 1)
            begin
                line_a = line_addr(10 + sent_count / SETS,
                                   sent_count % SETS, 2);
                if (can_send_vpu(0)) begin
                    if (port_stop[VPU_PORT] === 1'b1 || vpu_stop === 1'b1)
                        late_sends = late_sends + 1;
                    send_vpu(sent_count % 3 == 0, line_a, random_line(0),
                             entry_vector);
                    sent_count = sent_count + 1;
                end
                for (port_pick = 0; port_pick < 3; port_pick = port_pick + 1)
                    if (can_send(port_pick)) begin
                        line_b = line_addr(20 + sent_count / SETS,
                                           sent_count % SETS, 2);
                        send(port_pick, (port_pick == ST_PORT) ? K_ST : K_LD,
                             1'b0, 2'd3, line_b + 8 * port_pick,
                             {$random(seed), $random(seed)}, OP_ADD,
                             entry_load);
                        sent_count = sent_count + 1;
                    end
                tick;
            end
            stop_lag = 0;
            quiesce(0);
            $display("  %0d requests, %0d vector sends in a stop cycle",
                     sent_count, late_sends);
            check(late_sends > 0,
                  "TC93: vector requests were sent while stop was 1");
            flush_and_compare("TC93: after the flush");
            case_end;
        end
    endtask
    task case_94;
        begin
            case_begin(94, "isolated hit latency of every port: 4 each");
            for (line_idx = 0; line_idx < NB; line_idx = line_idx + 1)
                warm_line(line_addr(11, case_set(0), line_idx));
            quiesce(QUIET_CYCLES);
            send_and_wait(0, K_LD, 1'b0, 2'd3,
                          line_addr(11, case_set(0), 0) + 8, 0, OP_ADD,
                          entry_load);
            check_latency_exact(entry_load, HIT_CYCLES, "TC94: P0 load hit");
            quiesce(50);
            send_and_wait(1, K_LD, 1'b0, 2'd3,
                          line_addr(11, case_set(0), 1) + 8, 0, OP_ADD,
                          entry_load);
            check_latency_exact(entry_load, HIT_CYCLES, "TC94: P1 load hit");
            quiesce(50);
            send_and_wait(ST_PORT, K_ST, 1'b0, 2'd3,
                          line_addr(11, case_set(0), 2) + 8, 64'h94, OP_ADD,
                          entry_store);
            check_latency_exact(entry_store, HIT_CYCLES,
                                "TC94: P2 store hit");
            quiesce(50);
            vpu_send_and_wait(1'b0, line_addr(11, case_set(0), 3),
                              {(LINE*8){1'b0}}, entry_vector);
            $display("  vector load hit latency %0d",
                     vpu_latency_of(entry_vector));
            check(vpu_latency_of(entry_vector) == HIT_CYCLES,
                  "TC94: P3 vector load hit in 4 cycles");
            quiesce(50);
            vpu_send_and_wait(1'b1, line_addr(11, case_set(0), 3),
                              random_line(0), entry_vector);
            $display("  vector store hit latency %0d",
                     vpu_latency_of(entry_vector));
            check(vpu_latency_of(entry_vector) == HIT_CYCLES,
                  "TC94: P3 vector store hit in 4 cycles");
            case_end;
        end
    endtask
    task case_95;
        begin
            case_begin(95, "prefetch invisible: a walk with stores");
            empty_cache;
            for (line_idx = 0; line_idx < 64; line_idx = line_idx + 1) begin
                send_when_free(line_idx % 2, K_LD, 1'b0, 2'd3,
                               walk_line(28, line_idx) + 8, 0, OP_ADD,
                               entry_load);
                if (line_idx % 4 == 0)
                    send_when_free(ST_PORT, K_ST, 1'b0, 2'd3,
                                   walk_line(28, line_idx + 3) + 16,
                                   {32'h9595_0000 | line_idx, 32'h0},
                                   OP_ADD, entry_store);
            end
            flush_and_compare("TC95: after the flush");
            case_end;
        end
    endtask
    task case_96;
        integer fast_loads;
        begin
            case_begin(96, "prefetch helps: a 48-line walk mostly hits");
            empty_cache;
            fast_loads = 0;
            for (line_idx = 0; line_idx < 48; line_idx = line_idx + 1) begin
                send_and_wait(0, K_LD, 1'b0, 2'd3,
                              walk_line(24, line_idx) + 8, 0, OP_ADD,
                              entry_load);
                if (latency_of(entry_load) <= LAT1_LIMIT)
                    fast_loads = fast_loads + 1;
                repeat (2) tick;
            end
            $display("  %0d of 48 loads within LAT-1 (documents: 44)",
                     fast_loads);
            check(fast_loads >= 24,
                  "TC96: at least half of the walk was prefetched");
            case_end;
        end
    endtask
    task case_97;
        begin
            case_begin(97, "prefetches never overwrite changed lines");
            empty_cache;
            for (line_idx = 1; line_idx <= 12; line_idx = line_idx + 1)
                send_when_free(ST_PORT, K_ST, 1'b0, 2'd3,
                               walk_line(22, line_idx) + 24,
                               {32'h9797_0000 | line_idx, 32'hD1D1_0000},
                               OP_ADD, entry_store);
            quiesce(0);
            for (line_idx = 0; line_idx <= 14; line_idx = line_idx + 1)
                send_and_wait(line_idx % 2, K_LD, 1'b0, 2'd3,
                              walk_line(22, line_idx) + 24, 0, OP_ADD,
                              entry_load);
            flush_and_compare("TC97: after the flush");
            case_end;
        end
    endtask
    task case_98;
        integer cycle_idx;
        begin
            case_begin(98, "all four ports on one bank: none starved");
            for (line_idx = 0; line_idx < 4; line_idx = line_idx + 1)
                warm_line(line_addr(12 + line_idx, case_set(0), 0));
            quiesce(QUIET_CYCLES);
            window_reset;
            for (cycle_idx = 0; cycle_idx < 300; cycle_idx = cycle_idx + 1)
            begin
                if (can_send(0))
                    send(0, K_LD, 1'b0, 2'd3,
                         line_addr(12, case_set(0), 0) + 8 * (cycle_idx % 8),
                         0, OP_ADD, entry_load);
                if (can_send(1))
                    send(1, K_LD, 1'b0, 2'd3,
                         line_addr(13 + (cycle_idx % 4 == 0 ? 8 : 0),
                                   case_set(1), 0) + 8 * (cycle_idx % 8),
                         0, OP_ADD, entry_load_b);
                if (can_send(ST_PORT))
                    send(ST_PORT, K_ST, 1'b0, 2'd3,
                         line_addr(14, case_set(2), 0) + 8 * (cycle_idx % 8),
                         {$random(seed), $random(seed)}, OP_ADD,
                         entry_store);
                if (can_send_vpu(0))
                    send_vpu(1'b0, line_addr(15, case_set(0), 0),
                             {(LINE*8){1'b0}}, entry_vector);
                tick;
            end
            quiesce(0);
            $display("  answers: P0 %0d, P1 %0d, P2 %0d, vector %0d",
                     window_answers[0], window_answers[1],
                     window_answers[ST_PORT], window_answers[PORTS]);
            check(window_answers[0] >= 10 && window_answers[1] >= 10 &&
                  window_answers[ST_PORT] >= 10 &&
                  window_answers[PORTS] >= 10,
                  "TC98: every port got at least 10 answers");
            case_end;
        end
    endtask
    task random_request;
        input integer with_rare;
        reg [1:0]        size_pick;
        reg [ADDR_WIDTH-1:0] pick_addr;
        integer          kind_pick;
        begin
            kind_pick = {$random(seed)} % 100;
            size_pick = {$random(seed)} % 4;
            pick_addr = line_addr(spread_tag({$random(seed)} % 6),
                                  case_set({$random(seed)} % 2),
                                  {$random(seed)} % NB);
            if (kind_pick < 15) begin
                if (can_send_vpu(0) && !rule_r3_clash(pick_addr, kind_pick
                                                       < 7))
                    send_vpu(kind_pick < 7, pick_addr, random_line(0),
                             entry_vector);
            end else if (with_rare != 0 && kind_pick < 22) begin
                pick_addr = NC_BASE + ({$random(seed)} % NC_LINES) * LINE +
                            (({$random(seed)} % LINE) &
                             ~((1 << size_pick) - 1));
                port_pick = {$random(seed)} % 3;
                if (can_send(port_pick) &&
                    !rule_r3_clash(pick_addr, port_pick == ST_PORT))
                    send(port_pick, (port_pick == ST_PORT) ? K_ST : K_LD,
                         1'b1, size_pick, pick_addr,
                         {$random(seed), $random(seed)}, OP_ADD, entry_load);
            end else if (with_rare != 0 && kind_pick < 30) begin
                size_pick = 2'd2 + ({$random(seed)} % 2);
                pick_addr = pick_addr + 8 * ({$random(seed)} % 8);
                if (can_send(ST_PORT) && !rule_r3_clash(pick_addr, 1'b1))
                    send(ST_PORT, K_AMO, 1'b0, size_pick, pick_addr,
                         {$random(seed), $random(seed)},
                         {$random(seed)} % 9, entry_store);
            end else begin
                pick_addr = pick_addr + (({$random(seed)} % LINE) &
                                         ~((1 << size_pick) - 1));
                port_pick = {$random(seed)} % 3;
                if (can_send(port_pick) &&
                    !rule_r3_clash(pick_addr, port_pick == ST_PORT))
                    send(port_pick, (port_pick == ST_PORT) ? K_ST : K_LD,
                         1'b0, size_pick, pick_addr,
                         {$random(seed), $random(seed)}, OP_ADD, entry_load);
            end
        end
    endtask
    task random_traffic;
        input integer cycle_count;
        input integer with_rare;
        input integer take_pct;
        integer cycle_idx;
        begin
            for (cycle_idx = 0; cycle_idx < cycle_count;
                 cycle_idx = cycle_idx + 1) begin
                for (request_idx = 0; request_idx < 3;
                     request_idx = request_idx + 1)
                    random_request(with_rare);
                tick;
                for (port_pick = 0; port_pick < PORTS;
                     port_pick = port_pick + 1)
                    read_enable[port_pick] =
                        (({$random(seed)} % 100) < take_pct);
                vread_enable = (({$random(seed)} % 100) < take_pct);
            end
            wait_drained(take_pct);
        end
    endtask
    task case_99;
        begin
            case_begin(99, "random scalar + vector traffic, back-pressure");
            random_traffic(1200, 0, 70);
            flush_and_compare("TC99: after the flush");
            case_end;
        end
    endtask
    task case_100;
        integer round_idx;
        integer entry_lr;
        begin
            case_begin(100, "every request kind mixed, clean, flush");
            random_traffic(800, 1, 80);
            for (round_idx = 0; round_idx < 6; round_idx = round_idx + 1)
            begin
                line_a = line_addr(spread_tag(round_idx),
                                   case_set(round_idx % 2),
                                   round_idx % NB) + 8 * round_idx;
                send_and_wait(round_idx % 2, K_LR, 1'b0, 2'd3, line_a, 0,
                              OP_ADD, entry_lr);
                sc_check(line_a, 2'd3, got_d[entry_lr] + 64'd100, 1,
                         "TC100: SC right after its LR succeeds", sc_ok);
            end
            random_traffic(800, 1, 80);
            clean_and_compare("TC100: after the clean");
            random_traffic(400, 1, 90);
            flush_and_compare("TC100: after the flush");
            window_reset;
            repeat (500) tick;
            check(window_answers[0] + window_answers[1] +
                  window_answers[2] + window_answers[PORTS] == 0,
                  "TC100: no answer appears without a request");
            case_end;
        end
    endtask
    initial begin : test_program_proc
        init_tb;
        if (case_wanted(81))  case_81;
        if (case_wanted(82))  case_82;
        if (case_wanted(83))  case_83;
        if (case_wanted(84))  case_84;
        if (case_wanted(85))  case_85;
        if (case_wanted(86))  case_86;
        if (case_wanted(87))  case_87;
        if (case_wanted(88))  case_88;
        if (case_wanted(89))  case_89;
        if (case_wanted(90))  case_90;
        if (case_wanted(91))  case_91;
        if (case_wanted(92))  case_92;
        if (case_wanted(93))  case_93;
        if (case_wanted(94))  case_94;
        if (case_wanted(95))  case_95;
        if (case_wanted(96))  case_96;
        if (case_wanted(97))  case_97;
        if (case_wanted(98))  case_98;
        if (case_wanted(99))  case_99;
        if (case_wanted(100)) case_100;
        spec_finish("tb_spec_vpu");
    end
endmodule
