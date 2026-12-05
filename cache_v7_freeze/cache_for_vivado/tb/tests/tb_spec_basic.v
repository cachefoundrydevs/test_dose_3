`timescale 1ns/1ps
`include "l1d_defines.vh"
module tb_spec_basic;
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
`include "tb_ports_common.vh"
`include "tb_spec_common.vh"
    integer entry_load;
    integer entry_load_b;
    integer entry_store;
    integer entry_list [0:63];
    integer request_idx;
    integer word_idx;
    integer size_idx;
    integer offset_idx;
    integer port_pick;
    integer gap_idx;
    integer sent_count;
    integer first_send_cycle;
    integer max_out_port0;
    integer max_out_port1;
    reg [ADDR_WIDTH-1:0] line_a;
    reg [ADDR_WIDTH-1:0] line_b;
    reg [ADDR_WIDTH-1:0] line_c;
    reg [WDW-1:0]    store_value;
    task case_01;
        begin
            case_begin(1, "cold load miss returns the memory data");
            empty_cache;
            line_a = line_addr(1, case_set(0), 0);
            send_and_wait(0, K_LD, 1'b0, 2'd3, line_a, 0, OP_ADD,
                          entry_load);
            check_latency_above(entry_load, MISS_ABOVE,
                                "TC1: the first load of a cold line misses");
            for (word_idx = 1; word_idx < 8; word_idx = word_idx + 1)
                send_and_wait(word_idx % 2, K_LD, 1'b0, 2'd3,
                              line_a + 8 * word_idx, 0, OP_ADD, entry_load);
            case_end;
        end
    endtask
    task case_02;
        begin
            case_begin(2, "isolated load hit on P0 and P1: 4 cycles");
            line_a = line_addr(2, case_set(0), 1);
            warm_line(line_a);
            quiesce(QUIET_CYCLES);
            send_and_wait(0, K_LD, 1'b0, 2'd3, line_a + 8, 0, OP_ADD,
                          entry_load);
            check_latency_exact(entry_load, HIT_CYCLES,
                                "TC2: P0 load hit in 4 cycles");
            quiesce(50);
            send_and_wait(1, K_LD, 1'b0, 2'd3, line_a + 16, 0, OP_ADD,
                          entry_load);
            check_latency_exact(entry_load, HIT_CYCLES,
                                "TC2: P1 load hit in 4 cycles");
            case_end;
        end
    endtask
    task case_03;
        begin
            case_begin(3, "isolated store hit: write ack in 4 cycles");
            line_a = line_addr(3, case_set(0), 2);
            warm_line(line_a);
            quiesce(QUIET_CYCLES);
            send_and_wait(ST_PORT, K_ST, 1'b0, 2'd3, line_a + 24,
                          64'h0123_4567_89AB_CDEF, OP_ADD, entry_store);
            check_latency_exact(entry_store, HIT_CYCLES,
                                "TC3: store hit acknowledged in 4 cycles");
            send_and_wait(0, K_LD, 1'b0, 2'd3, line_a + 24, 0, OP_ADD,
                          entry_load);
            check(got_d[entry_load] == 64'h0123_4567_89AB_CDEF,
                  "TC3: the load after the store returns the stored value");
            case_end;
        end
    endtask
    task case_04;
        begin
            case_begin(4, "store miss: line fetched, store bytes merged");
            empty_cache;
            line_a = line_addr(4, case_set(0), 3);
            send_and_wait(ST_PORT, K_ST, 1'b0, 2'd2, line_a + 12,
                          64'h0000_0000_CAFE_F00D, OP_ADD, entry_store);
            check_latency_above(entry_store, MISS_ABOVE,
                                "TC4: the store to a cold line is a miss");
            for (word_idx = 0; word_idx < 8; word_idx = word_idx + 1)
                send_and_wait(word_idx % 2, K_LD, 1'b0, 2'd3,
                              line_a + 8 * word_idx, 0, OP_ADD, entry_load);
            flush_and_compare("TC4: after the flush");
            case_end;
        end
    endtask
    task case_05;
        begin
            case_begin(5, "every load size at every aligned offset");
            line_a = line_addr(5, case_set(0), 0);
            warm_line(line_a);
            sent_count = 0;
            for (size_idx = 0; size_idx < 4; size_idx = size_idx + 1)
                for (offset_idx = 0; offset_idx < LINE;
                     offset_idx = offset_idx + (1 << size_idx)) begin
                    port_pick = sent_count % 2;
                    send_when_free(port_pick, K_LD, 1'b0, size_idx,
                                   line_a + offset_idx, 0, OP_ADD,
                                   entry_load);
                    sent_count = sent_count + 1;
                end
            quiesce(0);
            check(sent_count == 120, "TC5: 120 loads of 4 sizes were sent");
            case_end;
        end
    endtask
    task case_06;
        begin
            case_begin(6, "every store size at every aligned offset");
            line_a = line_addr(6, case_set(0), 1);
            warm_line(line_a);
            for (size_idx = 0; size_idx < 4; size_idx = size_idx + 1) begin
                for (offset_idx = 0; offset_idx < LINE;
                     offset_idx = offset_idx + (1 << size_idx))
                    send_when_free(ST_PORT, K_ST, 1'b0, size_idx,
                                   line_a + offset_idx,
                                   {$random(seed), $random(seed)}, OP_ADD,
                                   entry_store);
                for (word_idx = 0; word_idx < 8; word_idx = word_idx + 1)
                    send_when_free(word_idx % 2, K_LD, 1'b0, 2'd3,
                                   line_a + 8 * word_idx, 0, OP_ADD,
                                   entry_load);
            end
            flush_and_compare("TC6: after the flush");
            case_end;
        end
    endtask
    task case_07;
        begin
            case_begin(7, "64 one-byte stores: byte lanes independent");
            line_a = line_addr(7, case_set(0), 2);
            warm_line(line_a);
            for (offset_idx = 0; offset_idx < LINE;
                 offset_idx = offset_idx + 1)
                send_when_free(ST_PORT, K_ST, 1'b0, 2'd0,
                               line_a + offset_idx,
                               {56'd0, offset_idx[7:0] ^ 8'hA5}, OP_ADD,
                               entry_store);
            for (word_idx = 0; word_idx < 8; word_idx = word_idx + 1)
                send_when_free(word_idx % 2, K_LD, 1'b0, 2'd3,
                               line_a + 8 * word_idx, 0, OP_ADD, entry_load);
            quiesce(0);
            check(ref_read(line_a + 8, 2'd3) == 64'hAAAB_A8A9_AEAF_ACAD,
                  "TC7: reference holds offset ^ A5 in every byte");
            case_end;
        end
    endtask
    task case_08;
        begin
            case_begin(8, "store, then loads of its bytes 1, 2, 3 cycles on");
            line_a = line_addr(8, case_set(0), 3);
            warm_line(line_a);
            quiesce(50);
            for (gap_idx = 1; gap_idx <= 3; gap_idx = gap_idx + 1) begin
                store_value = {32'h5100_0000 | gap_idx, 32'h7E57_0008};
                send(ST_PORT, K_ST, 1'b0, 2'd3, line_a + 8 * gap_idx,
                     store_value, OP_ADD, entry_store);
                repeat (gap_idx) tick;
                send(0, K_LD, 1'b0, 2'd3, line_a + 8 * gap_idx, 0, OP_ADD,
                     entry_load);
                send(1, K_LD, 1'b0, 2'd3, line_a + 8 * gap_idx, 0, OP_ADD,
                     entry_load_b);
                tick;
                wait_entry(entry_store);
                wait_entry(entry_load);
                wait_entry(entry_load_b);
                $display("  gap %0d: store %0d, loads %0d and %0d cycles",
                         gap_idx, latency_of(entry_store),
                         latency_of(entry_load), latency_of(entry_load_b));
                check(got_d[entry_load] == store_value &&
                      got_d[entry_load_b] == store_value,
                      "TC8: both loads return the stored value");
                check(got_t[entry_load] >= got_t[entry_store] &&
                      got_t[entry_load_b] >= got_t[entry_store],
                      "TC8: same line answered in arrival order");
                quiesce(20);
            end
            case_end;
        end
    endtask
    task case_09;
        reg [WDW-1:0] old_value;
        begin
            case_begin(9, "load, then a store to its bytes next cycle");
            line_a = line_addr(9, case_set(0), 0);
            warm_line(line_a);
            quiesce(50);
            old_value = ref_read(line_a + 40, 2'd3);
            send(0, K_LD, 1'b0, 2'd3, line_a + 40, 0, OP_ADD, entry_load);
            tick;
            send(ST_PORT, K_ST, 1'b0, 2'd3, line_a + 40, ~old_value, OP_ADD,
                 entry_store);
            tick;
            wait_entry(entry_load);
            wait_entry(entry_store);
            check(got_d[entry_load] == old_value,
                  "TC9: the older load returns the old value");
            check(got_t[entry_store] >= got_t[entry_load],
                  "TC9: same line answered in arrival order");
            send_and_wait(1, K_LD, 1'b0, 2'd3, line_a + 40, 0, OP_ADD,
                          entry_load);
            check(got_d[entry_load] == ~old_value,
                  "TC9: a later load returns the new value");
            case_end;
        end
    endtask
    task case_10;
        begin
            case_begin(10, "back-to-back stores to one dword");
            line_a = line_addr(10, case_set(0), 1);
            warm_line(line_a);
            for (request_idx = 0; request_idx < 4;
                 request_idx = request_idx + 1)
                send_when_free(ST_PORT, K_ST, 1'b0, 2'd3, line_a + 48,
                               {32'hBAC0_0000 | request_idx, 32'h0000_1010},
                               OP_ADD, entry_store);
            send_when_free(ST_PORT, K_ST, 1'b0, 2'd0, line_a + 49,
                           64'h0000_0000_0000_00EE, OP_ADD, entry_store);
            send_when_free(ST_PORT, K_ST, 1'b0, 2'd2, line_a + 52,
                           64'h0000_0000_1234_5678, OP_ADD, entry_store);
            send_when_free(0, K_LD, 1'b0, 2'd3, line_a + 48, 0, OP_ADD,
                           entry_load);
            tick;
            wait_entry(entry_load);
            check(got_d[entry_load] == 64'h1234_5678_0000_EE10,
                  "TC10: the dword holds the last value of every byte");
            case_end;
        end
    endtask
    task case_11;
        begin
            case_begin(11, "hit stream on one bank: 1 per cycle, LAT-1");
            line_a = line_addr(11, case_set(0), 2);
            warm_line(line_a);
            quiesce(QUIET_CYCLES);
            window_reset;
            sent_count = 0;
            first_send_cycle = cyc;
            while (sent_count < 64) begin
                if (can_send(0)) begin
                    send(0, K_LD, 1'b0, 2'd3,
                         line_a + 8 * (sent_count % 8), 0, OP_ADD,
                         entry_load);
                    sent_count = sent_count + 1;
                end
                tick;
            end
            quiesce(0);
            $display("  64 hits: %0d at 4 cycles, max %0d, %0d cycles",
                     window_at_hit[0], window_max_latency[0],
                     window_last_cycle[0] - first_send_cycle);
            check(window_answers[0] == 64, "TC11: 64 answers on P0");
            check(window_max_latency[0] <= LAT1_LIMIT,
                  "TC11: every hit of the stream within LAT-1 (6)");
            check(window_last_cycle[0] - first_send_cycle <= 64 + 8,
                  "TC11: 64 hits finish in 64 + 8 cycles (1 per cycle)");
            case_end;
        end
    endtask
    task case_12;
        begin
            case_begin(12, "three ports, three banks, one cycle: all 4");
            line_a = line_addr(12, case_set(0), 0);
            line_b = line_addr(12, case_set(0), 1);
            line_c = line_addr(12, case_set(0), 2);
            warm_line(line_a);
            warm_line(line_b);
            warm_line(line_c);
            quiesce(QUIET_CYCLES);
            send(0, K_LD, 1'b0, 2'd3, line_a + 8, 0, OP_ADD, entry_load);
            send(1, K_LD, 1'b0, 2'd3, line_b + 8, 0, OP_ADD, entry_load_b);
            send(ST_PORT, K_ST, 1'b0, 2'd3, line_c + 8,
                 64'hC0C1_C2C3_C4C5_C6C7, OP_ADD, entry_store);
            tick;
            wait_entry(entry_load);
            wait_entry(entry_load_b);
            wait_entry(entry_store);
            check_latency_exact(entry_load, HIT_CYCLES,
                                "TC12: P0 to bank 0 in 4 cycles");
            check_latency_exact(entry_load_b, HIT_CYCLES,
                                "TC12: P1 to bank 1 in 4 cycles");
            check_latency_exact(entry_store, HIT_CYCLES,
                                "TC12: P2 to bank 2 in 4 cycles");
            case_end;
        end
    endtask
    task case_13;
        integer stop_before;
        begin
            case_begin(13, "three ports, one bank, three sets: 4, 5, 6");
            line_a = line_addr(13, case_set(0), 3);
            line_b = line_addr(13, case_set(1), 3);
            line_c = line_addr(13, case_set(2), 3);
            warm_line(line_a);
            warm_line(line_b);
            warm_line(line_c);
            quiesce(QUIET_CYCLES);
            stop_before = stop_cycle_count[0] + stop_cycle_count[1] +
                          stop_cycle_count[2];
            send(0, K_LD, 1'b0, 2'd3, line_a + 16, 0, OP_ADD, entry_load);
            send(1, K_LD, 1'b0, 2'd3, line_b + 16, 0, OP_ADD, entry_load_b);
            send(ST_PORT, K_ST, 1'b0, 2'd3, line_c + 16,
                 64'h1313_1313_1313_1313, OP_ADD, entry_store);
            tick;
            wait_entry(entry_load);
            wait_entry(entry_load_b);
            wait_entry(entry_store);
            check_latency_exact(entry_load, HIT_CYCLES,
                                "TC13: P0 answered first, in 4 cycles");
            check_latency_exact(entry_load_b, HIT_CYCLES + 1,
                                "TC13: P1 answered in 5 cycles");
            check_latency_exact(entry_store, HIT_CYCLES + 2,
                                "TC13: P2 answered in 6 cycles");
            check(stop_cycle_count[0] + stop_cycle_count[1] +
                  stop_cycle_count[2] == stop_before,
                  "TC13: no port was stopped");
            case_end;
        end
    endtask
    task case_14;
        begin
            case_begin(14, "P0 and P1 load the same line in one cycle");
            line_a = line_addr(14, case_set(0), 0);
            warm_line(line_a);
            quiesce(QUIET_CYCLES);
            send(0, K_LD, 1'b0, 2'd3, line_a + 32, 0, OP_ADD, entry_load);
            send(1, K_LD, 1'b0, 2'd2, line_a + 36, 0, OP_ADD, entry_load_b);
            tick;
            wait_entry(entry_load);
            wait_entry(entry_load_b);
            check_latency_at_most(entry_load, LAT1_LIMIT,
                                  "TC14: P0 within LAT-1");
            check_latency_at_most(entry_load_b, LAT1_LIMIT,
                                  "TC14: P1 within LAT-1");
            case_end;
        end
    endtask
    task case_15;
        begin
            case_begin(15, "out-of-order answers matched by ROB index");
            empty_cache;
            line_a = line_addr(20, case_set(0), 0);
            line_b = line_addr(15, case_set(1), 1);
            warm_line(line_b);
            quiesce(QUIET_CYCLES);
            send(0, K_LD, 1'b0, 2'd3, line_a, 0, OP_ADD, entry_load);
            tick;
            send(0, K_LD, 1'b0, 2'd3, line_b + 8, 0, OP_ADD, entry_load_b);
            tick;
            wait_entry(entry_load);
            wait_entry(entry_load_b);
            check(got_t[entry_load_b] < got_t[entry_load],
                  "TC15: the younger hit answered before the older miss");
            check_latency_at_most(entry_load_b, LAT1_LIMIT,
                                  "TC15: the hit was not held by the miss");
            case_end;
        end
    endtask
    task case_16;
        integer round_idx;
        begin
            case_begin(16, "all 8 ROB indexes of P0 and P1 used by misses");
            empty_cache;
            max_out_port0 = 0;
            max_out_port1 = 0;
            for (round_idx = 0; round_idx < 2; round_idx = round_idx + 1) begin
                sent_count = 0;
                while (sent_count < 2 * NIDX) begin
                    for (port_pick = 0; port_pick < 2;
                         port_pick = port_pick + 1)
                        if (can_send(port_pick) && sent_count < 2 * NIDX) begin
                            send(port_pick, K_LD, 1'b0, 2'd3,
                                 line_addr(16 + round_idx * 4 +
                                           sent_count / 4,
                                           case_set(sent_count % 3),
                                           sent_count % 4) + 8,
                                 0, OP_ADD, entry_load);
                            sent_count = sent_count + 1;
                        end
                    if (n_out[0] > max_out_port0) max_out_port0 = n_out[0];
                    if (n_out[1] > max_out_port1) max_out_port1 = n_out[1];
                    tick;
                end
                quiesce(0);
            end
            $display("  most in flight: P0 %0d, P1 %0d", max_out_port0,
                     max_out_port1);
            check(max_out_port0 == NIDX && max_out_port1 == NIDX,
                  "TC16: 8 requests were in flight on P0 and on P1");
            case_end;
        end
    endtask
    task case_17;
        integer bank_idx;
        begin
            case_begin(17, "bank select: same set and offset, 4 banks");
            for (bank_idx = 0; bank_idx < NB; bank_idx = bank_idx + 1)
                send_when_free(bank_idx % 2, K_LD, 1'b0, 2'd3,
                               line_addr(17, case_set(0), bank_idx) + 40,
                               0, OP_ADD, entry_load);
            for (bank_idx = 0; bank_idx < NB; bank_idx = bank_idx + 1)
                send_when_free(ST_PORT, K_ST, 1'b0, 2'd3,
                               line_addr(17, case_set(0), bank_idx) + 40,
                               {32'hBA00_0000 | bank_idx, 32'h1717_1717},
                               OP_ADD, entry_store);
            for (bank_idx = 0; bank_idx < NB; bank_idx = bank_idx + 1)
                send_when_free(bank_idx % 2, K_LD, 1'b0, 2'd3,
                               line_addr(17, case_set(0), bank_idx) + 40,
                               0, OP_ADD, entry_load);
            quiesce(0);
            flush_and_compare("TC17: after the flush");
            case_end;
        end
    endtask
    task case_18;
        integer bit_idx;
        begin
            case_begin(18, "tag select: one tag bit apart, no aliasing");
            for (bit_idx = 0; bit_idx < 5; bit_idx = bit_idx + 1)
                send_when_free(bit_idx % 2, K_LD, 1'b0, 2'd3,
                               line_addr(1 << bit_idx, case_set(0), 1) + 16,
                               0, OP_ADD, entry_load);
            for (bit_idx = 0; bit_idx < 5; bit_idx = bit_idx + 1)
                send_when_free(ST_PORT, K_ST, 1'b0, 2'd3,
                               line_addr(1 << bit_idx, case_set(0), 1) + 16,
                               {32'hDA00_0000 | bit_idx, 32'h1818_1818},
                               OP_ADD, entry_store);
            for (bit_idx = 0; bit_idx < 5; bit_idx = bit_idx + 1)
                send_when_free(bit_idx % 2, K_LD, 1'b0, 2'd3,
                               line_addr(1 << bit_idx, case_set(0), 1) + 16,
                               0, OP_ADD, entry_load);
            flush_and_compare("TC18: after the flush");
            case_end;
        end
    endtask
    task case_19;
        begin
            case_begin(19, "address edges: byte 0, last set and bank");
            line_a = line_addr(0, SETS - 1, NB - 1);
            line_b = NC_BASE - LINE;
            send_when_free(ST_PORT, K_ST, 1'b0, 2'd0, 0, 64'h19, OP_ADD,
                           entry_store);
            send_when_free(ST_PORT, K_ST, 1'b0, 2'd0, line_a + 63, 64'hE1,
                           OP_ADD, entry_store);
            send_when_free(ST_PORT, K_ST, 1'b0, 2'd1, line_a + 62, 64'hD2D3,
                           OP_ADD, entry_store);
            send_when_free(ST_PORT, K_ST, 1'b0, 2'd2, line_a + 56,
                           64'hA4A5_A6A7, OP_ADD, entry_store);
            send_when_free(ST_PORT, K_ST, 1'b0, 2'd3, line_b + 56,
                           64'hF8F9_FAFB_FCFD_FEFF, OP_ADD, entry_store);
            send_when_free(0, K_LD, 1'b0, 2'd0, 0, 0, OP_ADD, entry_load);
            send_when_free(1, K_LD, 1'b0, 2'd3, line_a + 56, 0, OP_ADD,
                           entry_load);
            send_when_free(0, K_LD, 1'b0, 2'd0, line_a + 63, 0, OP_ADD,
                           entry_load);
            send_when_free(1, K_LD, 1'b0, 2'd1, line_a + 62, 0, OP_ADD,
                           entry_load);
            send_when_free(0, K_LD, 1'b0, 2'd3, line_b + 56, 0, OP_ADD,
                           entry_load);
            flush_and_compare("TC19: after the flush");
            case_end;
        end
    endtask
    task case_20;
        begin
            case_begin(20, "hit under miss in one bank");
            empty_cache;
            line_a = line_addr(21, case_set(0), 0);
            line_b = line_addr(20, case_set(1), 0);
            warm_line(line_b);
            quiesce(QUIET_CYCLES);
            send(0, K_LD, 1'b0, 2'd3, line_a, 0, OP_ADD, entry_load);
            tick;
            for (request_idx = 0; request_idx < 5;
                 request_idx = request_idx + 1) begin
                send_when_free(1, K_LD, 1'b0, 2'd3,
                               line_b + 8 * request_idx, 0, OP_ADD,
                               entry_list[request_idx]);
                tick;
                tick;
            end
            quiesce(0);
            for (request_idx = 0; request_idx < 5;
                 request_idx = request_idx + 1)
                check_latency_at_most(entry_list[request_idx], LAT1_LIMIT,
                                      "TC20: a hit under the miss");
            check(got_t[entry_list[0]] < got_t[entry_load],
                  "TC20: the first hit answered before the miss");
            case_end;
        end
    endtask
    initial begin : test_program_proc
        init_tb;
        if (case_wanted(1))  case_01;
        if (case_wanted(2))  case_02;
        if (case_wanted(3))  case_03;
        if (case_wanted(4))  case_04;
        if (case_wanted(5))  case_05;
        if (case_wanted(6))  case_06;
        if (case_wanted(7))  case_07;
        if (case_wanted(8))  case_08;
        if (case_wanted(9))  case_09;
        if (case_wanted(10)) case_10;
        if (case_wanted(11)) case_11;
        if (case_wanted(12)) case_12;
        if (case_wanted(13)) case_13;
        if (case_wanted(14)) case_14;
        if (case_wanted(15)) case_15;
        if (case_wanted(16)) case_16;
        if (case_wanted(17)) case_17;
        if (case_wanted(18)) case_18;
        if (case_wanted(19)) case_19;
        if (case_wanted(20)) case_20;
        spec_finish("tb_spec_basic");
    end
endmodule
