// ============================================================================
// tb_spec_vpu.v  -  spec test cases TC81 .. TC100: the vector port, the
//                   prefetcher, fairness of the four ports, and end-to-end
// ============================================================================
// IN SIMPLE WORDS
//   Port 3 is the vector unit's door: it reads or writes a whole 64-byte
//   line at once. The prefetcher guesses lines before they are asked for;
//   it must never change what a program sees, only make it faster. These
//   twenty cases check the vector port alone and mixed with the scalar
//   ports, the prefetcher's promises, that no port is starved when all
//   four use one bank, and finish with long mixed runs of every request
//   kind. Written from the documents only (WORKING_v6 sections 5 and 7,
//   SIMPLE_GUIDE section 7, PSEUDO_v5 CC-14, CC-15, CC-19, CC-23,
//   DESIGN_RULES.md section 4 and F-0), never from the RTL.
//
// THE CASES
//   TC81  vector load of a cold line: the whole line, right
//   TC82  isolated vector load hit: exactly 4 cycles
//   TC83  vector store of a line, then scalar loads of all 8 dwords
//   TC84  scalar stores into a line, then a vector load of it
//   TC85  vector store to a cold line (CC-15)
//   TC86  vector store, then vector load of the same line next cycle
//   TC87  vector load and scalar load of one line in one cycle
//   TC88  three vector stores in a row to one bank (more than the 2
//         vector data places)
//   TC89  vector loads to the four banks, one per cycle: each within
//         LAT-1
//   TC90  the vector unit takes no answers: the scalar ports go on
//   TC91  vector store to a shared line: upgrade first (CC-14)
//   TC92  vector stores to 32 lines, then a flush
//   TC93  the vector unit sees stop one cycle late: nothing is lost
//   TC94  isolated hit latency of every port: 4 cycles each
//   TC95  the prefetcher is invisible: a walk with stores, all right
//   TC96  the prefetcher helps: a 48-line walk mostly hits
//   TC97  prefetches to changed lines never overwrite them (CC-19)
//   TC98  all four ports on one bank: none is starved (CC-23)
//   TC99  random scalar and vector traffic with back-pressure
//   TC100 every request kind mixed (load, store, AMO, LR / SC, NC,
//         vector), clean, flush, then the cache stays quiet
//
// PASSES WHEN
//   every check holds, every answer matches the reference model, the
//   memory equals the reference after every flush, and TEST PASSED.
// DEFINES   TC=n (one case, default all), SEED=n, TINY (small cache)
// RUN TIME  +TC=n chooses the case without a new compile
// ============================================================================
`timescale 1ns/1ps
`include "l1d_defines.vh"
module tb_spec_vpu;
`ifdef TINY
    localparam SETS = 4, WAYS = 2, LSU_BUF = 4, MSHR = 2, NCE = 1,
               VCS = 2, RFIFO = 2;
`else
    localparam SETS    = `L1D_SETS;            // default 64 sets per bank
    localparam WAYS    = `L1D_WAYS;            // default 4 ways per set
    localparam LSU_BUF = `L1D_LSU_BUF_DEPTH;   // port buffer places
    localparam MSHR    = `L1D_MSHR_ENTRIES;    // default 8 per bank
    localparam NCE     = `L1D_MSHR_NC_ENTRIES; // default 2 per bank
    localparam VCS     = `L1D_VC_SLOTS;        // default 8 per bank
    localparam RFIFO   = `L1D_RESP_FIFO_DEPTH; // answer FIFO places
`endif
`ifdef SEED
    localparam SEED0 = `SEED;                  // random seed
`else
    localparam SEED0 = 1;                      // default 1
`endif
    // the cache is built with the vector port (port 3)
`define TBP_VPU
`include "tb_ports_common.vh"
`include "tb_spec_common.vh"

    // ---- rows, values and addresses used by the cases ----
    integer entry_load;               // row of a scalar load
    integer entry_load_b;             // row of a second scalar load
    integer entry_store;              // row of a scalar store
    integer entry_vector;             // row of a vector request
    integer entry_vector_b;           // row of a second vector request
    integer request_idx;              // loop variable over requests
    integer line_idx;                 // loop variable over lines
    integer port_pick;                // port chosen for a request
    integer sent_count;               // requests sent so far
    integer hold_cycle;               // loop variable over a hold
    integer late_sends;               // sends while stop was already 1
    reg              sc_ok;           // 1 = the last SC succeeded
    reg [ADDR_W-1:0] line_a;          // ADDR_W = 64 bits: a line address
    reg [ADDR_W-1:0] line_b;          // a second line
    reg [LINE*8-1:0] line_data;       // LINE * 8 = 512 bits: line data

    // 64 random bytes for a vector store
    function [LINE*8-1:0] random_line;
        input integer dummy;
        integer word_idx;             // loop variable over 32-bit words
        begin
            for (word_idx = 0; word_idx < LINE / 4; word_idx = word_idx + 1)
                random_line[word_idx*32 +: 32] = $random(seed);
        end
    endfunction

    // the k-th line of the case (spread tag k, the case's set, bank k % NB)
    function [ADDR_W-1:0] case_line;
        input integer k;
        begin
            case_line = line_addr(spread_tag(k), case_set(k % 3), k % NB);
        end
    endfunction

    // line i of a sequential walk that starts at tag 24 (lines in a row)
    function [ADDR_W-1:0] walk_line;
        input integer base_tag;
        input integer i;
        begin
            walk_line = base_tag * TAG_STRIDE + i * LINE;
        end
    endfunction

    // ---- TC81: vector load of a cold line ----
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

    // ---- TC82: isolated vector load hit: exactly 4 cycles ----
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

    // ---- TC83: vector store, then scalar loads of all 8 dwords ----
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

    // ---- TC84: scalar stores, then a vector load of the line ----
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

    // ---- TC85 (CC-15): vector store to a cold line ----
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

    // ---- TC86: vector store, then vector load of the line next cycle --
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

    // ---- TC87: vector load and scalar load of one line, one cycle ----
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

    // ---- TC88: three vector stores in a row to one bank ----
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

    // ---- TC89: vector loads to the four banks, one per cycle ----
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
            end // for (banks)
            quiesce(0);
            $display("  vector answers %0d, max latency %0d",
                     window_answers[PORTS], window_max_latency[PORTS]);
            check(window_answers[PORTS] == NB &&
                  window_max_latency[PORTS] <= LAT1_LIMIT,
                  "TC89: every vector hit within LAT-1");
            case_end;
        end
    endtask

    // ---- TC90: the vector unit holds its answers; scalars go on ----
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
            end // for (hold)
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

    // ---- TC91 (CC-14): vector store to a shared line ----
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

    // ---- TC92: vector stores to 32 lines, then a flush ----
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

    // ---- TC93: the vector unit sees stop one cycle late ----
    task case_93;
        integer cycle_idx;            // loop variable over the cycles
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
                end // if (vector port free)
                for (port_pick = 0; port_pick < 3; port_pick = port_pick + 1)
                    if (can_send(port_pick)) begin
                        line_b = line_addr(20 + sent_count / SETS,
                                           sent_count % SETS, 2);
                        send(port_pick, (port_pick == ST_PORT) ? K_ST : K_LD,
                             1'b0, 2'd3, line_b + 8 * port_pick,
                             {$random(seed), $random(seed)}, OP_ADD,
                             entry_load);
                        sent_count = sent_count + 1;
                    end // if (scalar port free)
                tick;
            end // for (cycles)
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

    // ---- TC94: isolated hit latency of every port: 4 each ----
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

    // ---- TC95: the prefetcher is invisible: a walk with stores ----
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
            end // for (lines)
            flush_and_compare("TC95: after the flush");
            case_end;
        end
    endtask

    // ---- TC96: the prefetcher helps a sequential walk ----
    task case_96;
        integer fast_loads;           // loads answered within LAT-1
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
            end // for (lines)
            $display("  %0d of 48 loads within LAT-1 (documents: 44)",
                     fast_loads);
            check(fast_loads >= 24,
                  "TC96: at least half of the walk was prefetched");
            case_end;
        end
    endtask

    // ---- TC97 (CC-19): prefetches never overwrite changed lines ----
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

    // ---- TC98 (CC-23): all four ports on one bank: none starved ----
    task case_98;
        integer cycle_idx;            // loop variable over the cycles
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
            end // for (cycles)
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

    // one random request on a random port of the mixed pool;
    // with_rare = 1 adds AMOs, NC accesses and vector requests
    task random_request;
        input integer with_rare;
        reg [1:0]        size_pick;   // random size 0..3
        reg [ADDR_W-1:0] pick_addr;   // ADDR_W = 64 bits: the address
        integer          kind_pick;   // random number for the kind
        begin
            kind_pick = {$random(seed)} % 100;
            size_pick = {$random(seed)} % 4;
            pick_addr = line_addr(spread_tag({$random(seed)} % 6),
                                  case_set({$random(seed)} % 2),
                                  {$random(seed)} % NB);
            if (kind_pick < 15) begin
                // a vector load or store of a whole line
                if (can_send_vpu(0) && !rule_r3_clash(pick_addr, kind_pick
                                                       < 7))
                    send_vpu(kind_pick < 7, pick_addr, random_line(0),
                             entry_vector);
            end else if (with_rare != 0 && kind_pick < 22) begin
                // a non-cacheable load or store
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
                // an AMO of 4 or 8 bytes on the store port
                size_pick = 2'd2 + ({$random(seed)} % 2);
                pick_addr = pick_addr + 8 * ({$random(seed)} % 8);
                if (can_send(ST_PORT) && !rule_r3_clash(pick_addr, 1'b1))
                    send(ST_PORT, K_AMO, 1'b0, size_pick, pick_addr,
                         {$random(seed), $random(seed)},
                         {$random(seed)} % 9, entry_store);
            end else begin
                // a scalar load (P0 / P1) or store (P2) of a random size
                pick_addr = pick_addr + (({$random(seed)} % LINE) &
                                         ~((1 << size_pick) - 1));
                port_pick = {$random(seed)} % 3;
                if (can_send(port_pick) &&
                    !rule_r3_clash(pick_addr, port_pick == ST_PORT))
                    send(port_pick, (port_pick == ST_PORT) ? K_ST : K_LD,
                         1'b0, size_pick, pick_addr,
                         {$random(seed), $random(seed)}, OP_ADD, entry_load);
            end // else (scalar)
        end
    endtask

    // random traffic: count requests over cycles, answers taken at
    // random (take_pct % of the cycles per port)
    task random_traffic;
        input integer cycle_count;
        input integer with_rare;
        input integer take_pct;
        integer cycle_idx;            // loop variable over the cycles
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
            end // for (cycles)
            wait_drained(take_pct);
        end
    endtask

    // ---- TC99: random scalar and vector traffic with back-pressure ----
    task case_99;
        begin
            case_begin(99, "random scalar + vector traffic, back-pressure");
            random_traffic(1200, 0, 70);
            flush_and_compare("TC99: after the flush");
            case_end;
        end
    endtask

    // ---- TC100: every request kind mixed, clean, flush, then quiet ----
    task case_100;
        integer round_idx;            // loop variable over LR / SC rounds
        integer entry_lr;             // row of an LR
        begin
            case_begin(100, "every request kind mixed, clean, flush");
            random_traffic(800, 1, 80);
            // LR / SC pairs in between (the SC result decides the model)
            for (round_idx = 0; round_idx < 6; round_idx = round_idx + 1)
            begin
                line_a = line_addr(spread_tag(round_idx),
                                   case_set(round_idx % 2),
                                   round_idx % NB) + 8 * round_idx;
                send_and_wait(round_idx % 2, K_LR, 1'b0, 2'd3, line_a, 0,
                              OP_ADD, entry_lr);
                sc_check(line_a, 2'd3, got_d[entry_lr] + 64'd100, 1,
                         "TC100: SC right after its LR succeeds", sc_ok);
            end // for (rounds)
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

    // ---- the test program ----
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
    end // initial test_program_proc
endmodule
