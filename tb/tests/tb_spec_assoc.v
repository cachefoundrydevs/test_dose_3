// ============================================================================
// tb_spec_assoc.v  -  spec test cases TC21 .. TC40: ways, eviction, victim
//                     cache, write-back, MSHR, tracker / stop, back-pressure
// ============================================================================
// IN SIMPLE WORDS
//   A set holds 4 lines (ways). When a fifth comes, one line moves to the
//   "return trolley" (victim cache) and changed lines go back to memory.
//   A bank has 8 order forms (MSHR) and 8 waiting seats (tracker); when
//   they are full, a port is told to stop. These twenty cases check that
//   no data is lost or mixed up on the way, that the promised short cuts
//   work (a victim-cache hit needs no trip to memory), and that one busy
//   port does not starve the others. Written from the documents only
//   (cache_v6 WORKING / SIMPLE_GUIDE, BUGS.md, DESIGN_RULES.md,
//   Doc_Resources/CONFLICT_CORNER_CASES.md), never from the RTL.
//
// THE CASES
//   TC21  fill the 4 ways of a set: all 4 lines then hit in 4 cycles
//   TC22  a fifth line: every line still right, the evicted one comes
//         back from the victim cache without an L2 read (SIMPLE_GUIDE 4)
//   TC23  victim-cache load hit within the rare-case limit of 7 cycles
//   TC24  victim-cache store hit: no L2 read, faster than a miss
//   TC25  dirty lines pushed out of a set and the victim cache: written
//         back, read again right, memory right after a flush
//   TC26  clean lines pushed out are dropped silently: no AXI write
//         (CONFLICT_CORNER_CASES E-5)
//   TC27  flush also writes back dirty lines held in the victim cache
//         (CONFLICT_CORNER_CASES E-14)
//   TC28  a store to a line while refills of its set choose victims
//         (CONFLICT_CORNER_CASES A-9): the store is never lost
//   TC29  twice as many misses to one bank as MSHR entries: all answered
//   TC30  second load to a line already being fetched: one L2 read only
//   TC31  load miss, store and load to the same bytes while the line is
//         being fetched: answers in arrival order
//   TC32  more misses to one set than ways (B-4), then stores to them
//   TC33  tracker full: the stop pin rises, nothing is lost
//   TC34  an LSU that sees stop one cycle late: the skid takes the extra
//         request (CC-6), nothing is lost
//   TC35  a port that takes no answers does not stop another bank
//   TC36  ... nor other ports of its own bank (BUGS.md B-3, S-1)
//   TC37  same set, one writes: the newer request answers after the older
//   TC38  random traffic with random answer back-pressure on all ports
//   TC39  two groups of 6 lines thrash one set, with stores
//   TC40  read more lines than the cache holds, then read the first again
//
// PASSES WHEN
//   every check holds, every answer matches the reference model, and the
//   run prints TEST PASSED. TC36 fails on an RTL tree without the B-3
//   fix (rtl_tm_opt has it since 2026-11-30, not yet measured); its
//   threshold is 150 answers (was 200, user decision 2026-11-30).
// DEFINES   TC=n (one case, default all), SEED=n, TINY (small cache)
// RUN TIME  +TC=n chooses the case without a new compile
// ============================================================================
`timescale 1ns/1ps
`include "l1d_defines.vh"
module tb_spec_assoc;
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
`include "tb_ports_common.vh"
`include "tb_spec_common.vh"

    // ---- rows, counters and addresses used by the cases ----
    integer entry_load;               // row of a load
    integer entry_load_b;             // row of a second load
    integer entry_store;              // row of a store
    integer entry_list [0:31];        // rows of a group of requests
    integer request_idx;              // loop variable over requests
    integer tag_idx;                  // loop variable over tags
    integer round_idx;                // loop variable over rounds
    integer port_pick;                // port chosen for a request
    integer sent_count;               // requests sent so far
    integer writes_before;            // axi_write_count before a phase
    integer lines_in_set;             // lines a case puts into one set
    integer miss_latency;             // measured latency of a cold miss
    integer hold_cycle;               // cycles of an answer hold
    integer late_sends;               // sends while stop was already 1
    integer stops_before;             // stop cycles before a phase
    integer last_count;               // axi_read_last_count before
    reg [ADDR_W-1:0] line_a;          // ADDR_W = 64 bits: a line address
    reg [ADDR_W-1:0] line_b;          // a second line
    reg [ADDR_W-1:0] rand_addr;       // a random address
    reg [WDW-1:0]    store_value;     // WDW = 64 bits: data of a store

    // line i of the set a case fills (bank b, the case's first set)
    function [ADDR_W-1:0] set_line;
        input integer i;
        input integer b;
        begin
            set_line = line_addr(spread_tag(i), case_set(0), b);
        end
    endfunction

    // load every line 0 .. count-1 of the case's set in bank b, one at a time
    task load_set_lines;
        input integer count;
        input integer b;
        begin
            for (tag_idx = 0; tag_idx < count; tag_idx = tag_idx + 1)
                send_and_wait(tag_idx % 2, K_LD, 1'b0, 2'd3,
                              set_line(tag_idx, b) + 8, 0, OP_ADD,
                              entry_load);
        end
    endtask

    // ---- TC21: fill the 4 ways of one set; all 4 then hit in 4 cycles
    task case_21;
        begin
            case_begin(21, "fill all ways of a set: every line hits");
            empty_cache;
            load_set_lines(WAYS, 2);
            quiesce(QUIET_CYCLES);
            for (tag_idx = 0; tag_idx < WAYS; tag_idx = tag_idx + 1) begin
                send_and_wait(0, K_LD, 1'b0, 2'd3, set_line(tag_idx, 2) + 16,
                              0, OP_ADD, entry_load);
                check_latency_exact(entry_load, HIT_CYCLES,
                                    "TC21: a line of the full set hits");
                quiesce(20);
            end // for (ways)
            case_end;
        end
    endtask

    // ---- TC22: a fifth line; the evicted line comes back from the
    //      victim cache: no L2 read for any of the five lines ----
    task case_22;
        begin
            case_begin(22, "fifth line: evicted line back without L2 read");
            empty_cache;
            lines_in_set = WAYS + 1;
            load_set_lines(lines_in_set, 0);
            quiesce(QUIET_CYCLES);
            count_reads_reset;
            for (tag_idx = 0; tag_idx < lines_in_set; tag_idx = tag_idx + 1)
                watch_line_add(set_line(tag_idx, 0));
            load_set_lines(lines_in_set, 0);       // data checked by model
            quiesce(0);
            $display("  L2 reads of the %0d lines: %0d", lines_in_set,
                     watch_reads);
            check(watch_reads == 0,
                  "TC22: no L2 read: the evicted line was in the VC");
            case_end;
        end
    endtask

    // ---- TC23: victim-cache load hit within the rare-case limit (7) ----
    task case_23;
        begin
            case_begin(23, "victim-cache load hit within 7 cycles");
            empty_cache;
            lines_in_set = WAYS + 1;
            load_set_lines(lines_in_set, 1);
            quiesce(QUIET_CYCLES);
            for (tag_idx = 0; tag_idx < lines_in_set; tag_idx = tag_idx + 1)
            begin
                send_and_wait(1, K_LD, 1'b0, 2'd3, set_line(tag_idx, 1) + 24,
                              0, OP_ADD, entry_load);
                check_latency_at_most(entry_load, RARE_LIMIT,
                                      "TC23: line in cache or VC: <= 7");
                quiesce(QUIET_CYCLES);
            end // for (lines)
            case_end;
        end
    endtask

    // ---- TC24: victim-cache store hit: no L2 read, faster than a miss
    task case_24;
        begin
            case_begin(24, "victim-cache store hit: no L2, faster than miss");
            empty_cache;
            // a cold miss of a line elsewhere gives the miss latency
            send_and_wait(0, K_LD, 1'b0, 2'd3,
                          line_addr(30, case_set(2), 3), 0, OP_ADD,
                          entry_load);
            miss_latency = latency_of(entry_load);
            lines_in_set = WAYS + 1;
            load_set_lines(lines_in_set, 3);
            quiesce(QUIET_CYCLES);
            count_reads_reset;
            for (tag_idx = 0; tag_idx < lines_in_set; tag_idx = tag_idx + 1)
                watch_line_add(set_line(tag_idx, 3));
            for (tag_idx = 0; tag_idx < lines_in_set; tag_idx = tag_idx + 1)
            begin
                send_and_wait(ST_PORT, K_ST, 1'b0, 2'd3,
                              set_line(tag_idx, 3) + 32,
                              {32'h2424_0000 | tag_idx, 32'h5707_E000},
                              OP_ADD, entry_store);
                $display("  store %0d: %0d cycles (miss %0d)", tag_idx,
                         latency_of(entry_store), miss_latency);
                check(latency_of(entry_store) < miss_latency,
                      "TC24: store to a cached / VC line beats a miss");
                quiesce(20);
            end // for (lines)
            check(watch_reads == 0, "TC24: no L2 read for the five lines");
            flush_and_compare("TC24: after the flush");
            case_end;
        end
    endtask

    // ---- TC25: more dirty lines than ways + VC slots in one set:
    //      write-backs happen, every line reads back right ----
    task case_25;
        begin
            case_begin(25, "dirty lines pushed out: written back, kept");
            empty_cache;
            writes_before = axi_write_count;
            lines_in_set  = WAYS + VCS + 4;
            for (tag_idx = 0; tag_idx < lines_in_set; tag_idx = tag_idx + 1)
                send_when_free(ST_PORT, K_ST, 1'b0, 2'd3,
                               set_line(tag_idx, 1) + 40,
                               {32'h2525_0000 | tag_idx, 32'hD1A7_0000},
                               OP_ADD, entry_store);
            quiesce(0);
            load_set_lines(lines_in_set, 1);
            for (tag_idx = 0; tag_idx < lines_in_set; tag_idx = tag_idx + 1)
                send_and_wait(0, K_LD, 1'b0, 2'd3,
                              set_line(tag_idx, 1) + 40, 0, OP_ADD,
                              entry_load);
            $display("  write bursts: %0d", axi_write_count - writes_before);
            check(axi_write_count > writes_before,
                  "TC25: dirty lines were written back to the L2");
            flush_and_compare("TC25: after the flush");
            case_end;
        end
    endtask

    // ---- TC26: clean lines pushed out cause no AXI write (E-5) ----
    task case_26;
        begin
            case_begin(26, "clean lines pushed out: no write-back");
            empty_cache;
            check_whole_memory("TC26: memory right before the case");
            writes_before = axi_write_count;
            lines_in_set  = WAYS + VCS + 6;
            if (lines_in_set > 20) lines_in_set = 20;
            load_set_lines(lines_in_set, 2);
            quiesce(QUIET_CYCLES);
            $display("  write bursts: %0d", axi_write_count - writes_before);
            check(axi_write_count == writes_before,
                  "TC26: no write burst for clean evicted lines");
            case_end;
        end
    endtask

    // ---- TC27 (E-14): flush writes back dirty lines in the VC too ----
    task case_27;
        begin
            case_begin(27, "flush writes back dirty lines in the VC");
            empty_cache;
            lines_in_set = WAYS + 2;               // 2 dirty lines to VC
            for (tag_idx = 0; tag_idx < lines_in_set; tag_idx = tag_idx + 1)
                send_and_wait(ST_PORT, K_ST, 1'b0, 2'd3,
                              set_line(tag_idx, 3) + 48,
                              {32'h2727_0000 | tag_idx, 32'hF1A5_4000},
                              OP_ADD, entry_store);
            quiesce(QUIET_CYCLES);
            flush_and_compare("TC27: after the flush (VC included)");
            case_end;
        end
    endtask

    // ---- TC28 (A-9): stores to a full set's line raced against refills
    //      of the same set that pick victims: no store is lost ----
    task case_28;
        integer delay_idx;            // cycles from refill data to store
        integer waited;               // cycles waited for the refill
        begin
            case_begin(28, "store raced against refill victim choice");
            empty_cache;
            load_set_lines(WAYS, 0);
            quiesce(QUIET_CYCLES);
            for (round_idx = 0; round_idx < 8; round_idx = round_idx + 1)
            begin
                delay_idx = round_idx % 4;
                line_a = set_line(round_idx % WAYS, 0);     // a resident
                line_b = set_line(WAYS + round_idx, 0);     // new: a miss
                last_count = axi_read_last_count;
                send_when_free(round_idx % 2, K_LD, 1'b0, 2'd3, line_b,
                               0, OP_ADD, entry_load);
                tick;
                waited = 0;
                while (axi_read_last_count == last_count && waited < 2000)
                begin
                    tick;
                    waited = waited + 1;
                end // while (refill data not complete)
                repeat (delay_idx) tick;
                send_when_free(ST_PORT, K_ST, 1'b0, 2'd3,
                               line_a + 8 * round_idx,
                               {32'h2828_0000 | round_idx, 32'hA9A9_0000},
                               OP_ADD, entry_store);
                tick;
                quiesce(10);
                send_and_wait(1, K_LD, 1'b0, 2'd3, line_a + 8 * round_idx,
                              0, OP_ADD, entry_load_b);   // checked by model
            end // for (rounds)
            flush_and_compare("TC28: after the flush");
            case_end;
        end
    endtask

    // ---- TC29: 2 x MSHR misses to one bank in flight: all answered ----
    task case_29;
        begin
            case_begin(29, "twice as many misses as MSHR entries");
            empty_cache;
            window_reset;
            sent_count = 0;
            while (sent_count < 2 * MSHR && sent_count < 2 * NIDX) begin
                for (port_pick = 0; port_pick < 2; port_pick = port_pick + 1)
                    if (can_send(port_pick) && sent_count < 2 * MSHR &&
                        sent_count < 2 * NIDX) begin
                        send(port_pick, K_LD, 1'b0, 2'd3,
                             line_addr(spread_tag(sent_count),
                                       case_set(sent_count % 3), 1) + 8,
                             0, OP_ADD, entry_load);
                        sent_count = sent_count + 1;
                    end // if (port free)
                tick;
            end // while (sending)
            quiesce(0);
            $display("  %0d misses, answers P0 %0d P1 %0d, max latency %0d",
                     sent_count, window_answers[0], window_answers[1],
                     window_max_latency[0] > window_max_latency[1] ?
                     window_max_latency[0] : window_max_latency[1]);
            check(window_answers[0] + window_answers[1] == sent_count,
                  "TC29: every miss was answered");
            case_end;
        end
    endtask

    // ---- TC30: a second load to a line in flight waits for the first
    //      order: exactly one L2 read of the line (SIMPLE_GUIDE 4) ----
    task case_30;
        begin
            case_begin(30, "second load to a line in flight: one L2 read");
            empty_cache;
            line_a = line_addr(26, case_set(0), 2);
            count_reads_reset;
            watch_line_add(line_a);
            send(0, K_LD, 1'b0, 2'd3, line_a, 0, OP_ADD, entry_load);
            tick;
            send(1, K_LD, 1'b0, 2'd3, line_a + 56, 0, OP_ADD, entry_load_b);
            tick;
            wait_entry(entry_load);
            wait_entry(entry_load_b);
            quiesce(0);
            $display("  L2 reads of the line: %0d (latencies %0d, %0d)",
                     watch_reads, latency_of(entry_load),
                     latency_of(entry_load_b));
            check(watch_reads == 1, "TC30: the line was read from L2 once");
            case_end;
        end
    endtask

    // ---- TC31: load miss, store, load of the same bytes, one per cycle,
    //      while the line is being fetched: arrival order kept ----
    task case_31;
        reg [WDW-1:0] old_value;      // WDW = 64 bits: memory value
        begin
            case_begin(31, "load, store, load of one dword during a miss");
            empty_cache;
            line_a = line_addr(27, case_set(0), 3);
            old_value = ref_read(line_a + 16, 2'd3);
            send(0, K_LD, 1'b0, 2'd3, line_a + 16, 0, OP_ADD, entry_load);
            tick;
            send(ST_PORT, K_ST, 1'b0, 2'd3, line_a + 16, ~old_value, OP_ADD,
                 entry_store);
            tick;
            send(1, K_LD, 1'b0, 2'd3, line_a + 16, 0, OP_ADD, entry_load_b);
            tick;
            wait_entry(entry_load);
            wait_entry(entry_store);
            wait_entry(entry_load_b);
            check(got_d[entry_load] == old_value,
                  "TC31: the first load returns the old value");
            check(got_d[entry_load_b] == ~old_value,
                  "TC31: the last load returns the stored value");
            check(got_t[entry_store] >= got_t[entry_load] &&
                  got_t[entry_load_b] >= got_t[entry_store],
                  "TC31: answered in arrival order");
            case_end;
        end
    endtask

    // ---- TC32 (B-4): more misses to one set than ways, then stores ----
    task case_32;
        begin
            case_begin(32, "more misses to one set than ways, then stores");
            empty_cache;
            lines_in_set = WAYS + 2;
            for (tag_idx = 0; tag_idx < lines_in_set; tag_idx = tag_idx + 1)
                send_when_free(tag_idx % 2, K_LD, 1'b0, 2'd3,
                               set_line(tag_idx, 2), 0, OP_ADD,
                               entry_list[tag_idx]);
            quiesce(0);
            for (tag_idx = 0; tag_idx < lines_in_set; tag_idx = tag_idx + 1)
                send_when_free(ST_PORT, K_ST, 1'b0, 2'd3,
                               set_line(tag_idx, 2) + 8,
                               {32'h3232_0000 | tag_idx, 32'hB4B4_0000},
                               OP_ADD, entry_store);
            for (tag_idx = 0; tag_idx < lines_in_set; tag_idx = tag_idx + 1)
                send_when_free(tag_idx % 2, K_LD, 1'b0, 2'd3,
                               set_line(tag_idx, 2) + 8, 0, OP_ADD,
                               entry_load);
            flush_and_compare("TC32: after the flush");
            case_end;
        end
    endtask

    // flood bank b from the three scalar ports with misses to new lines
    // for flood_cycles cycles; counts sends made while stop was already 1
    task flood_bank;
        input integer b;
        input integer flood_cycles;
        input integer first_tag;
        integer cycle_idx;            // loop variable over the cycles
        begin
            sent_count = 0;
            late_sends = 0;
            for (cycle_idx = 0; cycle_idx < flood_cycles;
                 cycle_idx = cycle_idx + 1) begin
                for (port_pick = 0; port_pick < 3; port_pick = port_pick + 1)
                    if (can_send(port_pick)) begin
                        if (port_stop[port_pick] === 1'b1)
                            late_sends = late_sends + 1;
                        line_a = line_addr(first_tag + sent_count / SETS,
                                           sent_count % SETS, b);
                        if (port_pick == ST_PORT)
                            send(port_pick, K_ST, 1'b0, 2'd3, line_a + 8,
                                 {$random(seed), $random(seed)}, OP_ADD,
                                 entry_store);
                        else
                            send(port_pick, K_LD, 1'b0, 2'd3, line_a, 0,
                                 OP_ADD, entry_load);
                        sent_count = sent_count + 1;
                    end // if (port free)
                tick;
            end // for (cycles)
            quiesce(0);
        end
    endtask

    // ---- TC33: tracker full: the stop pin rises, nothing is lost ----
    task case_33;
        begin
            case_begin(33, "tracker full: stop pin rises, nothing lost");
            empty_cache;
            stops_before = stop_cycle_count[0] + stop_cycle_count[1] +
                           stop_cycle_count[2];
            flood_bank(2, 100, 1);
            $display("  %0d requests, %0d stop cycles", sent_count,
                     stop_cycle_count[0] + stop_cycle_count[1] +
                     stop_cycle_count[2] - stops_before);
            check(stop_cycle_count[0] + stop_cycle_count[1] +
                  stop_cycle_count[2] > stops_before,
                  "TC33: a port was stopped while the bank was full");
            flush_and_compare("TC33: after the flush");
            case_end;
        end
    endtask

    // ---- TC34 (CC-6): the LSU sees stop one cycle late: the request
    //      sent in the stop cycle is taken by the skid, nothing is lost ----
    task case_34;
        begin
            case_begin(34, "late stop: the skid takes the extra request");
            empty_cache;
            stop_lag = 1;
            flood_bank(3, 100, 5);
            stop_lag = 0;
            $display("  %0d requests, %0d sent in a stop cycle", sent_count,
                     late_sends);
            check(late_sends > 0, "TC34: requests were sent while stop was 1");
            flush_and_compare("TC34: after the flush");
            case_end;
        end
    endtask

    // ---- TC35: P0 takes no answers for 300 cycles; P1 to another bank
    //      keeps being answered; P0 gets everything afterwards ----
    task case_35;
        begin
            case_begin(35, "a held port does not stop another bank");
            line_a = line_addr(28, case_set(0), 0);
            line_b = line_addr(28, case_set(0), 1);
            warm_line(line_a);
            warm_line(line_b);
            quiesce(QUIET_CYCLES);
            window_reset;
            read_enable[0] = 1'b0;
            for (request_idx = 0; request_idx < 6;
                 request_idx = request_idx + 1)
                send_when_free(0, K_LD, 1'b0, 2'd3, line_a + 8 * request_idx,
                               0, OP_ADD, entry_list[request_idx]);
            for (hold_cycle = 0; hold_cycle < 300;
                 hold_cycle = hold_cycle + 1) begin
                if (can_send(1))
                    send(1, K_LD, 1'b0, 2'd3,
                         line_b + 8 * (hold_cycle % 8), 0, OP_ADD,
                         entry_load);
                tick;
                read_enable[0] = 1'b0;
            end // for (hold)
            $display("  during the hold: P0 %0d answers, P1 %0d answers",
                     window_answers[0], window_answers[1]);
            check(window_answers[0] == 0, "TC35: P0 took no answer (held)");
            check(window_answers[1] >= 150,
                  "TC35: P1 (other bank) kept being answered");
            read_enable[0] = 1'b1;
            quiesce(0);
            check(window_answers[0] == 6, "TC35: P0 got its 6 answers later");
            case_end;
        end
    endtask

    // ---- TC36 (B-3, rule S-1): P0 takes no answers; P1 and P2 use other
    //      sets of the SAME bank and must keep being answered ----
    task case_36;
        begin
            case_begin(36, "a held port does not stop its own bank");
            line_a = line_addr(29, case_set(0), 2);   // P0, held answers
            line_b = line_addr(29, case_set(1), 2);   // P1 loads
            rand_addr = line_addr(29, case_set(2), 2); // P2 stores
            warm_line(line_a);
            warm_line(line_b);
            warm_line(rand_addr);
            quiesce(QUIET_CYCLES);
            window_reset;
            read_enable[0] = 1'b0;
            for (request_idx = 0; request_idx < NIDX;
                 request_idx = request_idx + 1)
                send_when_free(0, K_LD, 1'b0, 2'd3,
                               line_a + 8 * (request_idx % 8), 0, OP_ADD,
                               entry_list[request_idx]);
            for (hold_cycle = 0; hold_cycle < 400;
                 hold_cycle = hold_cycle + 1) begin
                if (can_send(1))
                    send(1, K_LD, 1'b0, 2'd3,
                         line_b + 8 * (hold_cycle % 4), 0, OP_ADD,
                         entry_load);
                if (can_send(ST_PORT))
                    send(ST_PORT, K_ST, 1'b0, 2'd3,
                         rand_addr + 8 * (hold_cycle % 4),
                         {$random(seed), $random(seed)}, OP_ADD,
                         entry_store);
                tick;
                read_enable[0] = 1'b0;
            end // for (hold)
            $display("  during the hold: P1 %0d answers, P2 %0d answers",
                     window_answers[1], window_answers[ST_PORT]);
            // threshold 150, was 200 (user decision, 2026-11-30): with the
            // B-3 fix about 160 answers are expected (range 150 to 185, an
            // estimate of docs/B3_FIX_REVIEW.md 5, not simulated). P0 still
            // holds 4 to 5 of the 8 tracker entries and P2's stores to one
            // line form a serial chain (at most about 80 answers), so 200
            // is out of reach even when the head-of-line block is gone.
            // Without the B-3 fix the count is 4 (B-3 present: fails).
            check(window_answers[1] + window_answers[ST_PORT] >= 150,
                  "TC36: P1 and P2 of the same bank kept being answered");
            read_enable[0] = 1'b1;
            quiesce(0);
            case_end;
        end
    endtask

    // ---- TC37: same set, one of the two writes: the newer request is
    //      answered after the older one (SIMPLE_GUIDE 5, fair order rule)
    task case_37;
        begin
            case_begin(37, "same set, one writes: newer answers after older");
            line_a = line_addr(30, case_set(0), 3);
            line_b = line_addr(31, case_set(0), 3);
            warm_line(line_a);
            warm_line(line_b);
            quiesce(QUIET_CYCLES);
            // older store (P2), newer load (P0) one cycle later
            send(ST_PORT, K_ST, 1'b0, 2'd3, line_b + 8, 64'h3737_3737,
                 OP_ADD, entry_store);
            tick;
            send(0, K_LD, 1'b0, 2'd3, line_a + 8, 0, OP_ADD, entry_load);
            tick;
            wait_entry(entry_store);
            wait_entry(entry_load);
            check(got_t[entry_load] > got_t[entry_store],
                  "TC37: the newer load answered after the older store");
            quiesce(50);
            // same cycle: P0 load (rank 0, older) and P2 store
            send(0, K_LD, 1'b0, 2'd3, line_a + 16, 0, OP_ADD, entry_load);
            send(ST_PORT, K_ST, 1'b0, 2'd3, line_b + 16, 64'h3838_3838,
                 OP_ADD, entry_store);
            tick;
            wait_entry(entry_load);
            wait_entry(entry_store);
            check(got_t[entry_store] > got_t[entry_load],
                  "TC37: the store answered after the older P0 load");
            case_end;
        end
    endtask

    // ---- TC38: random traffic with random answer back-pressure ----
    task case_38;
        reg [1:0] size_pick;          // random access size 0..3
        begin
            case_begin(38, "random traffic, random answer back-pressure");
            sent_count = 0;
            while (sent_count < 800) begin
                for (port_pick = 0; port_pick < 3; port_pick = port_pick + 1)
                begin
                    size_pick = {$random(seed)} % 4;
                    rand_addr = line_addr(spread_tag({$random(seed)} % 6),
                                          case_set({$random(seed)} % 4),
                                          {$random(seed)} % NB) +
                                (({$random(seed)} % LINE) &
                                 ~((1 << size_pick) - 1));
                    if (sent_count < 800 && can_send(port_pick) &&
                        !rule_r3_clash(rand_addr, port_pick == ST_PORT) &&
                        ({$random(seed)} % 100) < 70) begin
                        send(port_pick,
                             (port_pick == ST_PORT) ? K_ST : K_LD, 1'b0,
                             size_pick, rand_addr,
                             {$random(seed), $random(seed)}, OP_ADD,
                             entry_load);
                        sent_count = sent_count + 1;
                    end // if (send)
                end // for (ports)
                tick;
                for (port_pick = 0; port_pick < PORTS;
                     port_pick = port_pick + 1)
                    read_enable[port_pick] = (({$random(seed)} % 100) >= 30);
            end // while (sending)
            wait_drained(70);
            flush_and_compare("TC38: after the flush");
            case_end;
        end
    endtask

    // ---- TC39: two groups of 6 lines thrash one set, 30 % stores ----
    task case_39;
        integer group_pick;           // 0 = first group, 1 = second
        begin
            case_begin(39, "two groups of 6 lines thrash one set");
            for (request_idx = 0; request_idx < 400;
                 request_idx = request_idx + 1) begin
                group_pick = (request_idx / 10) % 2;
                line_a = set_line(group_pick * 6 + {$random(seed)} % 6, 1) +
                         8 * ({$random(seed)} % 8);
                if (({$random(seed)} % 100) < 30)
                    send_when_free(ST_PORT, K_ST, 1'b0, 2'd3, line_a,
                                   {$random(seed), $random(seed)}, OP_ADD,
                                   entry_store);
                else
                    send_when_free(request_idx % 2, K_LD, 1'b0, 2'd3, line_a,
                                   0, OP_ADD, entry_load);
            end // for (accesses)
            flush_and_compare("TC39: after the flush");
            case_end;
        end
    endtask

    // ---- TC40: read 1.25 x the cache, then the first lines again ----
    task case_40;
        integer line_count;           // lines read: 1.25 x the capacity
        begin
            case_begin(40, "read more lines than the cache holds");
            empty_cache;
            line_count = (NB * SETS * WAYS * 5) / 4;
            for (request_idx = 0; request_idx < line_count;
                 request_idx = request_idx + 1)
                send_when_free(request_idx % 2, K_LD, 1'b0, 2'd3,
                               request_idx * LINE + 8, 0, OP_ADD, entry_load);
            for (request_idx = 0; request_idx < 64;
                 request_idx = request_idx + 1)
                send_when_free(request_idx % 2, K_LD, 1'b0, 2'd3,
                               request_idx * LINE + 16, 0, OP_ADD,
                               entry_load);
            for (request_idx = 100; request_idx < 164;
                 request_idx = request_idx + 1)
                send_when_free(ST_PORT, K_ST, 1'b0, 2'd3,
                               request_idx * LINE + 24,
                               {32'h4040_0000 | request_idx, 32'h0}, OP_ADD,
                               entry_store);
            flush_and_compare("TC40: after the flush");
            case_end;
        end
    endtask

    // ---- the test program ----
    initial begin : test_program_proc
        init_tb;
        if (case_wanted(21)) case_21;
        if (case_wanted(22)) case_22;
        if (case_wanted(23)) case_23;
        if (case_wanted(24)) case_24;
        if (case_wanted(25)) case_25;
        if (case_wanted(26)) case_26;
        if (case_wanted(27)) case_27;
        if (case_wanted(28)) case_28;
        if (case_wanted(29)) case_29;
        if (case_wanted(30)) case_30;
        if (case_wanted(31)) case_31;
        if (case_wanted(32)) case_32;
        if (case_wanted(33)) case_33;
        if (case_wanted(34)) case_34;
        if (case_wanted(35)) case_35;
        if (case_wanted(36)) case_36;
        if (case_wanted(37)) case_37;
        if (case_wanted(38)) case_38;
        if (case_wanted(39)) case_39;
        if (case_wanted(40)) case_40;
        spec_finish("tb_spec_assoc");
    end // initial test_program_proc
endmodule
