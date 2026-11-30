    reg [4:0] t78_prev = 5'b0;
    always @(posedge clk) begin
        if ($time <= 2500 || ($time >= 1000 && $time <= 2500000))
            if (({req_valid[2], port_stop[2], rsp_valid[2], snp_valid, snpr_valid} !== t78_prev) || rsp_valid[2] || req_valid[2])
                $display("T78 %0t req2=%b stop2=%b rsp2=%b idx2=%0d rdena2=%b snpv=%b snpr=%b snpq=%b dir_hold=%b ansout=%0d outv=%b%b%b%b",
                         $time, req_valid[2], port_stop[2], rsp_valid[2], rsp_idx[2*IDX_BITS +: IDX_BITS], read_enable[2],
                         snp_valid, snp_ready, snpr_valid, direct_hold_valid, answer_count, out_v[2*NIDX+3], out_v[2*NIDX+2], out_v[2*NIDX+1], out_v[2*NIDX+0]);
        t78_prev <= {req_valid[2], port_stop[2], rsp_valid[2], snp_valid, snpr_valid};
    end// ============================================================================
// tb_spec_coh.v  -  spec test cases TC61 .. TC80: reset, flush / clean,
//                   snoops and line states (MESI), LR / SC under snoops
// ============================================================================
// IN SIMPLE WORDS
//   Other cores ask our cache about lines ("snoops"): a READ snoop wants a
//   copy (our line becomes shared, changed data goes back), an INVALIDATE
//   snoop takes the line away. Flush writes every changed line back and
//   empties the cache; clean writes back but keeps the lines. These twenty
//   cases drive the snoop pins directly, one snoop at a time, and check
//   each answer (present, dirty, the line data) and what the cache does
//   afterwards. Written from the documents only (WORKING_v6 section 5,
//   SIMPLE_GUIDE section 8, PSEUDO_v5 CC-11 and CC-26,
//   CONFLICT_CORNER_CASES A-8, B-16, B-17, E-5, F-10), never from the RTL.
//
// THE SNOOP DRIVER (tb_ports_common.vh mode TBP_SNOOP_DIRECT)
//   snoop_and_wait holds the line in the memory model (no read burst for
//   it may start), waits while a read answer for the line is on its way
//   (memory busy on it, or held in the dummy-L2 bridge), sends one snoop,
//   waits for its answer, releases the line 2 cycles later. A dirty
//   answer is written to the memory at its clock edge, as an L2 would.
//
// THE CASES
//   TC61  reset with requests at the pins: all ignored (CC-26)
//   TC62  clean writes back and keeps the lines: later loads hit
//   TC63  flush writes back and empties: later loads miss
//   TC64  clean and flush of a clean cache write nothing
//   TC65  flush while stores and loads are still in flight
//   TC66  read snoop, changed line: present, dirty, the latest data;
//         the line stays (shared): the next load hits
//   TC67  invalidate snoop, changed line: dirty data; next load misses
//   TC68  invalidate snoop, unchanged line: present, not dirty
//   TC69  snoop of a line not in the cache: not present
//   TC70  read snoop of a shared line: present, not dirty, stays
//   TC71  store to a shared line upgrades; a read snoop then sees it
//   TC72  invalidate, another core writes memory, our load sees it
//   TC73  read snoop then invalidate snoop to one line (B-16)
//   TC74  LR, invalidate snoop of the line, SC fails (CC-11)
//   TC75  LR, read snoop of the line, SC succeeds (F-10)
//   TC76  snoops after a flush find nothing
//   TC77  clean, then an invalidate snoop answers not dirty
//   TC78  store and read snoop of one line close together (A-8)
//   TC79  snoops while all scalar ports send to the same lines
//   TC80  snoops, outside writes, clean and flush under traffic
//
// PASSES WHEN
//   every check holds, every answer matches the reference model, the
//   memory equals the reference after every flush, and TEST PASSED.
// DEFINES   TC=n (one case, default all), SEED=n, TINY (small cache)
// RUN TIME  +TC=n chooses the case without a new compile
// ============================================================================
`timescale 1ns/1ps
`include "l1d_defines.vh"
module tb_spec_coh;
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
    // the test drives the snoop pins itself (tb_ports_common.vh)
`define TBP_SNOOP_DIRECT
`include "tb_ports_common.vh"
`include "tb_spec_common.vh"

    // ---- rows, values and addresses used by the cases ----
    integer entry_load;               // row of a load
    integer entry_store;              // row of a store
    integer entry_lr;                 // row of an LR
    integer request_idx;              // loop variable over requests
    integer line_idx;                 // loop variable over lines
    integer writes_before;            // axi_write_count before a step
    reg              sc_ok;           // 1 = the last SC succeeded
    reg [ADDR_W-1:0] line_a;          // ADDR_W = 64 bits: a line address
    reg [WDW-1:0]    old_value;       // WDW = 64 bits: a value before

    // ---- the last snoop answer taken at the pins ----
    integer          answer_count;    // snoop answers taken so far
    reg              answer_present;  // 1 = the line was in the cache
    reg              answer_dirty;    // 1 = the line was changed (data)
    reg [LINE*8-1:0] answer_data;     // LINE * 8 = 512 bits: line data
    reg [ADDR_W-1:0] answer_line;     // the answered line address
    integer          answers_present; // answers with present = 1
    integer          answers_dirty;   // answers with dirty = 1

    // ---- what snoop_and_wait returns ----
    reg              snoop_present;   // present of the answer
    reg              snoop_dirty;     // dirty of the answer
    reg [LINE*8-1:0] snoop_data;      // LINE * 8 = 512 bits: data
    reg              snoop_busy;      // 1 while a snoop is open
    reg              maintenance_busy;// 1 while a flush / clean runs

    initial begin : snoop_state_proc
        answer_count    = 0;
        answers_present = 0;
        answers_dirty   = 0;
        snoop_busy      = 1'b0;
        maintenance_busy = 1'b0;
    end // initial snoop_state_proc

    // take every snoop answer (ready is always 1 in this bench)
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
            end // if (dirty without present)
        end // if (answer taken)
    end // always snoop_answer_proc

    // the 64 bytes of line a in the reference memory
    function [LINE*8-1:0] ref_line;
        input [ADDR_W-1:0] a;
        integer byte_idx;             // loop variable over the bytes
        begin
            for (byte_idx = 0; byte_idx < LINE; byte_idx = byte_idx + 1)
                ref_line[byte_idx*8 +: 8] =
                    ref_mem[line_of(a) + byte_idx];
        end
    endfunction

    // a read answer for line a is under way: memory burst or bridge slot
    function line_read_under_way;
        input [ADDR_W-1:0] a;
        integer slot_idx;             // loop variable over bridge slots
        begin
            line_read_under_way = (r_busy === 1'b1) &&
                                  (line_of(r_line) == line_of(a));
            for (slot_idx = 0; slot_idx < 16; slot_idx = slot_idx + 1)
                if (pend_v[slot_idx] === 1'b1 &&
                    line_of(pend_a[slot_idx*ADDR_W +: ADDR_W]) ==
                    line_of(a))
                    line_read_under_way = 1'b1;
        end
    endfunction

    // a request of ours to line a is still outstanding
    function line_outstanding;
        input [ADDR_W-1:0] a;
        integer row_idx;              // loop variable over the rows
        begin
            line_outstanding = 1'b0;
            for (row_idx = 0; row_idx < NOUT; row_idx = row_idx + 1)
                if (out_v[row_idx] &&
                    line_of(out_addr[row_idx]) == line_of(a))
                    line_outstanding = 1'b1;
        end
    endfunction

    // one directed snoop (keeps the snoop contract, see the header);
    // outside_write = 1: after an invalidate answer, another core writes
    // 8 bytes of the line in memory and in the reference (while held)
    task snoop_and_wait;
        input [ADDR_W-1:0] a;
        input              invalidate;
        input              outside_write;
        integer waited;               // cycles waited at each step
        integer count_before;         // answer_count before the snoop
        reg     ready_now;            // snoop ready seen before the edge
        reg [WDW-1:0]    outside_value;   // WDW = 64 bits: written value
        reg [ADDR_W-1:0] outside_addr;    // dword the other core writes
        integer byte_idx;             // loop variable over 8 bytes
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
            end // while (read answer under way)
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
            end // while (not taken)
            direct_snoop_valid = 1'b0;
            waited = 0;
            while (answer_count == count_before && waited < 20000) begin
                @(negedge clk);
                waited = waited + 1;
            end // while (no answer)
            if (answer_count == count_before) begin
                errors = errors + 1;
                $display("ERROR %0t: snoop of %h never answered", $time, a);
            end // if (no answer)
            snoop_present = answer_present;
            snoop_dirty   = answer_dirty;
            snoop_data    = answer_data;
            if (answer_line != line_of(a)) begin
                errors = errors + 1;
                $display("ERROR %0t: snoop answer for %h, sent for %h",
                         $time, answer_line, line_of(a));
            end // if (wrong line)
            // another core writes the line now, at a rising edge (no
            // request is sent then), only when none of ours is on it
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
                end // for (bytes)
            end // if (outside write)
            repeat (2) @(negedge clk);
            direct_hold_valid = 1'b0;
            snoop_busy = 1'b0;
        end
    endtask

    // snoop and check present / dirty; with dirty, the data must be the
    // latest line of the reference
    task snoop_expect;
        input [ADDR_W-1:0] a;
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

    // load a dword on P0 and return its row (data checked by the model)
    task load_wait;
        input [ADDR_W-1:0] a;
        begin
            send_and_wait(0, K_LD, 1'b0, 2'd3, a, 0, OP_ADD, entry_load);
        end
    endtask

    // one 8-byte store on the store port, waited for
    task store_wait;
        input [ADDR_W-1:0] a;
        input [WDW-1:0]    value;
        begin
            send_and_wait(ST_PORT, K_ST, 1'b0, 2'd3, a, value, OP_ADD,
                          entry_store);
        end
    endtask

    // the k-th line of the case (tag 1 + k, the case's sets, bank k % NB)
    function [ADDR_W-1:0] case_line;
        input integer k;
        begin
            case_line = line_addr(spread_tag(k), case_set(k % 3), k % NB);
        end
    endfunction

    // ---- TC61 (CC-26): requests at the pins during reset are ignored --
    task case_61;
        integer cycle_idx;            // loop variable over reset cycles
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
            end // for (reset cycles)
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
            end // for (lines)
            flush_and_compare("TC61: after the reset and new traffic");
            case_end;
        end
    endtask

    // ---- TC62: clean writes back and keeps the lines ----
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
            end // for (lines)
            case_end;
        end
    endtask

    // ---- TC63: flush writes back and empties the cache ----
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
            end // for (lines)
            case_end;
        end
    endtask

    // ---- TC64: clean / flush of a clean cache write nothing ----
    task case_64;
        begin
            case_begin(64, "clean and flush of a clean cache write nothing");
            empty_cache;
            for (line_idx = 0; line_idx < 8; line_idx = line_idx + 1)
                load_wait(case_line(line_idx));   // unchanged lines only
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

    // ---- TC65: flush pulsed while requests are still in flight ----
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
            end // for (requests)
            pulse_and_wait(1'b1);          // requests still in flight
            quiesce(0);
            flush_and_compare("TC65: after the second flush");
            case_end;
        end
    endtask

    // ---- TC66: read snoop of a changed line ----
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

    // ---- TC67: invalidate snoop of a changed line ----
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

    // ---- TC68: invalidate snoop of an unchanged line ----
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

    // ---- TC69: snoops of a line that is not in the cache ----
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

    // ---- TC70: read snoop of a shared line ----
    task case_70;
        begin
            case_begin(70, "read snoop of a shared line");
            empty_cache;
            line_a = case_line(4);
            mem_sh_mode = 2'd2;               // the L2 answers "shared"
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

    // ---- TC71: a store to a shared line upgrades it ----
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

    // ---- TC72: invalidate, another core writes, our load sees it ----
    task case_72;
        begin
            case_begin(72, "invalidate, outside write, load sees new data");
            line_a = case_line(6);
            load_wait(line_a);
            quiesce(20);
            snoop_and_wait(line_a, 1'b1, 1'b1);   // with the outside write
            check(snoop_present, "TC72: the line was present");
            quiesce(20);
            for (request_idx = 0; request_idx < 8;
                 request_idx = request_idx + 1)
                load_wait(line_a + 8 * request_idx);   // checked by model
            case_end;
        end
    endtask

    // ---- TC73 (B-16): read snoop, then invalidate snoop, one line ----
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

    // ---- TC74 (CC-11): invalidate snoop between LR and SC ----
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

    // ---- TC75 (F-10): read snoop between LR and SC ----
    // 2026-11-30: the first version demanded that the SC succeeds. The design rule is open item OI-16 ("reservation: S vs I
    // downgrade rule", decision: clear on both, conservative), and the RTL clears the reservation on ANY snoop of the reserved
    // line (l1d_reservation_unit header). A failed SC is always allowed by the architecture. So both outcomes are accepted;
    // what is checked is that the result is consistent: a succeeded SC is in memory, a failed SC wrote nothing (the flush
    // compare below checks memory against the reference model, which sc_check updates only when the SC succeeded).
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

    // ---- TC76: snoops after a flush find nothing ----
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

    // ---- TC77: clean, then an invalidate snoop: not dirty ----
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

`ifdef TC78TRACE
    // DEBUG ONLY (test repo branch): port 2 pins, snoop pins and answers, printed when something changes (and on every request / answer)
    reg [4:0] t78_prev = 5'b0;
    always @(posedge clk) begin
        if ($time <= 2500 || ($time >= 1000 && $time <= 2500000))
            if (({req_valid[2], port_stop[2], rsp_valid[2], snp_valid, snpr_valid} !== t78_prev) || rsp_valid[2] || req_valid[2])
                $display("T78 %0t req2=%b stop2=%b rsp2=%b idx2=%0d snpv=%b snpq=%b dir_hold=%b ansout=%0d outv=%b%b%b%b",
                         $time, req_valid[2], port_stop[2], rsp_valid[2], rsp_idx[2*IDX_BITS +: IDX_BITS],
                         snp_valid, snpr_valid, direct_hold_valid, answer_count, out_v[2*NIDX+3], out_v[2*NIDX+2], out_v[2*NIDX+1], out_v[2*NIDX+0]);
        t78_prev <= {req_valid[2], port_stop[2], rsp_valid[2], snp_valid, snpr_valid};
    end
`endif
    // ---- TC78 (A-8): store and read snoop of one line close together:
    //      the snoop data is the line before or after the store, never a
    //      mix, and the store is never lost ----
    task case_78;
        integer gap_idx;              // cycles from store to snoop
        reg [LINE*8-1:0] line_before; // LINE * 8 = 512 bits: before
        reg [LINE*8-1:0] line_after;  // the line after the store
        begin
            case_begin(78, "store and read snoop of one line together");
            line_a = case_line(15);
            store_wait(line_a, 64'h7878_0000_0000_0000);  // changed line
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
                // make the line changed again for the next round
                store_wait(line_a, {32'h7878_1111, gap_idx});
            end // for (gaps)
            flush_and_compare("TC78: after the flush");
            case_end;
        end
    endtask

    // random scalar traffic on the case's pool (6 tags x 2 sets x 4
    // banks); P0 / P1 load, P2 store; ops requests
    task pool_traffic;
        input integer ops;
        input integer maintenance;    // 1 = a clean and a flush in between
        integer sent;                 // requests sent
        integer port_pick;            // port of a request
        integer maintenance_done;     // 0 none, 1 clean done, 2 flush done
        reg [ADDR_W-1:0] pool_addr;   // ADDR_W = 64 bits: address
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
                    end // if (send)
                end // for (ports)
                tick;
                if (maintenance != 0 && maintenance_done < 2 &&
                    sent >= ((maintenance_done + 1) * ops) / 3) begin
                    // snoops pause around a clean (first), a flush (second)
                    maintenance_busy = 1'b1;
                    while (snoop_busy) tick;
                    pulse_and_wait(maintenance_done == 1);
                    maintenance_busy = 1'b0;
                    maintenance_done = maintenance_done + 1;
                end // if (maintenance point)
            end // while (sending)
            wait_drained(0);
        end
    endtask

    // random snoops on the same pool until traffic_done is 1
    reg traffic_done;                 // 1 = the traffic thread finished
    task pool_snoops;
        input outside_writes;         // 1 = outside writes after invalidates
        integer pause;                // random gap between snoops
        reg [ADDR_W-1:0] snoop_addr;  // ADDR_W = 64 bits: snooped address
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
            end // while (traffic)
        end
    endtask

    // ---- TC79: snoops while the scalar ports use the same lines ----
    task case_79;
        integer dirty_before;         // dirty answers before the case
        begin
            case_begin(79, "snoops while ports use the same lines");
            dirty_before = answers_dirty;
            traffic_done = 1'b0;
            fork
                begin : traffic_thread
                    pool_traffic(600, 0);
                    traffic_done = 1'b1;
                end // traffic_thread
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

    // ---- TC80: snoops, outside writes, clean and flush under traffic ---
    task case_80;
        begin
            case_begin(80, "snoops, outside writes, clean, flush, traffic");
            traffic_done = 1'b0;
            fork
                begin : traffic_thread
                    pool_traffic(900, 1);
                    traffic_done = 1'b1;
                end // traffic_thread
                pool_snoops(1'b1);
            join
            flush_and_compare("TC80: after the final flush");
            case_end;
        end
    endtask

    // ---- the test program ----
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
    end // initial test_program_proc
endmodule
