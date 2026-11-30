// ============================================================================
// tb_spec_common.vh  -  shared helpers of the 100 spec test cases
//                       (tb_spec_basic, tb_spec_assoc, tb_spec_atomic,
//                        tb_spec_coh, tb_spec_vpu: TC01 .. TC100)
// ============================================================================
// IN SIMPLE WORDS
//   The spec tests were written from the documents only (cache_v6 *.md,
//   Doc_Resources/CONFLICT_CORNER_CASES.md, the CC table of PSEUDO_v5.md,
//   DESIGN_RULES.md), never from the RTL. They treat the cache as a black
//   box: requests go in at the port pins, answers come out, and only the
//   pins (AXI bus, snoop pins, stop pins) are watched. No case reads a
//   signal inside the cache. This file holds what the five benches share:
//     - which case to run: `define TC=n (test lists: -d TC=n), or the
//       run-time switch +TC=n (one compile, many runs); none = all cases
//     - per-case bookkeeping: "CASE TCn PASS / FAIL" lines and a summary
//     - helpers: wait until idle, send when the port is free, latency
//       checks, whole-memory compare, AXI burst counters, an SC checker
//
// STAGE / CYCLE   : testbench only, no hardware.
// INCLUDED BY     : every tb_spec_*.v, right after tb_ports_common.vh
//                   (it uses that file's tables, tasks and signals).
//
// TASKS AND FUNCTIONS
//   case_wanted(n)            1 if case n runs in this simulation
//   case_begin(n, title)      start case n: note the error count
//   case_end                  print CASE TCn PASS or FAIL
//   spec_finish(name)         summary of the cases, then finish_tb
//   quiesce(cycles)           wait until nothing is outstanding, then idle
//   send_when_free(...)       wait until the port may send, then send()
//   send_and_wait(...)        send_when_free, then wait for the answer
//   vpu_send_when_free(...)   the same for the vector port (TBP_VPU)
//   vpu_send_and_wait(...)
//   latency_of(entry)         answer cycle - send cycle of a scalar row
//   vpu_latency_of(entry)     the same for a vector row
//   check_latency_exact / check_latency_at_most / check_latency_above
//   check_whole_memory(text)  test memory == reference, every byte
//   flush_and_compare(text)   flush, then check_whole_memory
//   clean_and_compare(text)   clean, then check_whole_memory
//   sc_check(...)             send an SC, check success / failure, update
//                             the reference when it succeeded
//   case_set(k)               set k of the running case (own sets per case)
//   count_reads_reset / line_read_count: AXI reads of watched lines
//
// WORKED EXAMPLE
//   case_begin(2, "isolated load hit");  warm the line, quiesce(200),
//   send_and_wait(0, K_LD, 0, 3, a, 0, 0, entry_load);
//   check_latency_exact(entry_load, HIT_CYCLES, "TC02: load hit 4");
//   case_end;                    -> "CASE TC2 PASS"
//
// ASSUMPTIONS
//   - the including bench declared SETS, WAYS, ... and included
//     tb_ports_common.vh first; ports follow its rules R1 .. R3.
//   - cases are independent: each one sets up what it needs (warm a line,
//     flush for a cold cache, quiesce before a latency check).
// ============================================================================

    // ---- numbers from the documents (DESIGN_RULES.md section 4, LAT-1) ----
    localparam HIT_CYCLES     = 4;    // default 4: load / store hit, pins
    localparam LAT1_LIMIT     = 6;    // default 6: LAT-1 hard limit
    localparam RARE_LIMIT     = 7;    // default 7: CE / VC-hit rare limit
    localparam MISS_ABOVE     = 8;    // default 8: a miss needs the L2,
                                      //   whose first beat alone takes 8
    localparam QUIET_CYCLES   = 200;  // default 200: idle gap before a
                                      //   latency check (prefetch settles)
    localparam WATCH_LINES    = 8;    // default 8: AXI-read watch list

    localparam MAX_CASES      = 20;   // default 20: cases per bench

    // ---- case selection and bookkeeping ----
    integer case_select;              // 0 = all cases, n = only case TCn
    integer case_number;              // number of the case running now
    integer case_error_start;         // errors when the case began
    integer cases_run;                // cases started in this run
    integer cases_failed;             // cases that ended with an error
    integer cases_failed_list [0:MAX_CASES-1]; // MAX_CASES = 20 numbers
    integer case_list_idx;            // loop variable over that list

    // ---- AXI and stop counters (watched at the pins, never inside) ----
    integer axi_write_count;          // AW handshakes = write bursts
    integer axi_read_count;           // AR handshakes = read bursts
    integer axi_read_last_count;      // last R beats = read bursts done
    integer stop_cycle_count [0:PORTS-1]; // PORTS = 4: stop cycles
    integer stop_port_idx;            // loop variable over the ports

    // ---- latency window: answers since window_reset, per port, and the
    //      VPU in row PORTS. Taken at the pins when an answer is read, so a
    //      long stream needs no table of its own (harness rows are reused).
    integer window_answers     [0:PORTS]; // PORTS + 1 = 5 rows: answers
    integer window_max_latency [0:PORTS]; // the largest latency seen
    integer window_at_hit      [0:PORTS]; // answers in HIT_CYCLES exactly
    integer window_within_lat1 [0:PORTS]; // answers in LAT1_LIMIT or less
    integer window_last_cycle  [0:PORTS]; // cycle of the latest answer
    integer window_row_idx;           // loop variable over the rows
    integer window_latency;           // latency of the answer seen now
    reg  [ADDR_W-1:0] watch_line [0:WATCH_LINES-1]; // ADDR_W = 64 bits
    reg               watch_valid[0:WATCH_LINES-1]; // 1 = slot in use
    integer           watch_reads;    // AR bursts to a watched line
    integer           watch_idx;      // loop variable over the slots

    // ---- the case to run: compile-time define first, run-time switch wins
    initial begin : case_select_proc
`ifdef TC
        case_select = `TC;
`else
        case_select = 0;
`endif
        if ($value$plusargs("TC=%d", case_select))
            $display("case selected at run time: TC%0d", case_select);
        cases_run    = 0;
        cases_failed = 0;
        case_number  = 0;
        case_error_start = 0;
        axi_write_count  = 0;
        axi_read_count   = 0;
        axi_read_last_count = 0;
        watch_reads      = 0;
        for (watch_idx = 0; watch_idx < WATCH_LINES;
             watch_idx = watch_idx + 1)
            watch_valid[watch_idx] = 1'b0;
        for (stop_port_idx = 0; stop_port_idx < PORTS;
             stop_port_idx = stop_port_idx + 1)
            stop_cycle_count[stop_port_idx] = 0;
        window_reset;
    end // initial case_select_proc

    // ---- latency window: every answer taken at the pins is counted ----
    always @(posedge clk) begin : latency_window_proc
        if (!rst) begin
            // scalar ports: row = port * NIDX + ROB index (send cycle out_t)
            for (window_row_idx = 0; window_row_idx < PORTS;
                 window_row_idx = window_row_idx + 1)
                if (rsp_valid[window_row_idx] === 1'b1 &&
                    read_enable[window_row_idx]) begin
                    window_latency = cyc - out_t[window_row_idx * NIDX +
                        rsp_idx[window_row_idx*IDX_BITS +: IDX_BITS]];
                    window_note(window_row_idx, window_latency);
                end // if (answer taken)
            // the vector port (row PORTS), only when it is built
            if (HAS_VPU_TB != 0 && vrsp_valid === 1'b1 && vread_enable) begin
                window_latency = cyc - vout_t[vrsp_idx];
                window_note(PORTS, window_latency);
            end // if (vector answer taken)
        end // if (!rst)
    end // always latency_window_proc

    // ---- a progress line every PROGRESS_CYCLES cycles: a long run shows
    //      that it moves, a hang shows where it stopped ----
    localparam PROGRESS_CYCLES = 5000; // default 5000 cycles between lines
    always @(posedge clk) begin : progress_proc
        if (!rst && cyc > 0 && (cyc % PROGRESS_CYCLES) == 0)
            $display("progress: TC%0d cycle %0d, %0d sent, %0d answered,%0s",
                     case_number, cyc, issued, answered,
                     (total_out != 0) ? " requests outstanding" : " idle");
    end // always progress_proc

    // add one answer of row to the window
    task window_note;
        input integer row;
        input integer latency;
        begin
            window_answers[row] = window_answers[row] + 1;
            if (latency > window_max_latency[row])
                window_max_latency[row] = latency;
            if (latency == HIT_CYCLES)
                window_at_hit[row] = window_at_hit[row] + 1;
            if (latency <= LAT1_LIMIT)
                window_within_lat1[row] = window_within_lat1[row] + 1;
            window_last_cycle[row] = cyc;
        end
    endtask

    // start a new latency window (all rows)
    task window_reset;
        integer row_idx;              // loop variable over the rows
        begin
            for (row_idx = 0; row_idx <= PORTS; row_idx = row_idx + 1) begin
                window_answers[row_idx]     = 0;
                window_max_latency[row_idx] = 0;
                window_at_hit[row_idx]      = 0;
                window_within_lat1[row_idx] = 0;
                window_last_cycle[row_idx]  = 0;
            end // for (rows)
        end
    endtask

    // ---- pin watchers: AXI bursts, reads of watched lines, stop cycles ----
    always @(posedge clk) begin : pin_watch_proc
        if (!rst) begin
            // a write burst starts when AW is taken (write-back or NC store)
            if (awvalid === 1'b1 && awready === 1'b1)
                axi_write_count = axi_write_count + 1;
            // a read burst starts when AR is taken (miss, prefetch, NC load)
            if (arvalid === 1'b1 && arready === 1'b1) begin
                axi_read_count = axi_read_count + 1;
                for (watch_idx = 0; watch_idx < WATCH_LINES;
                     watch_idx = watch_idx + 1)
                    if (watch_valid[watch_idx] &&
                        line_of(araddr) == watch_line[watch_idx])
                        watch_reads = watch_reads + 1;
            end // if (AR taken)
            // a read burst ends with its last R beat (the line is complete)
            if (rvalid === 1'b1 && rready === 1'b1 && rlast === 1'b1)
                axi_read_last_count = axi_read_last_count + 1;
            // stop = input_queue_full of each port, counted per cycle
            for (stop_port_idx = 0; stop_port_idx < PORTS;
                 stop_port_idx = stop_port_idx + 1)
                if (port_stop[stop_port_idx] === 1'b1)
                    stop_cycle_count[stop_port_idx] =
                        stop_cycle_count[stop_port_idx] + 1;
        end // if (!rst)
    end // always pin_watch_proc

    // 1 if case number runs in this simulation
    function case_wanted;
        input integer number;
        begin
            case_wanted = (case_select == 0) || (case_select == number);
        end
    endfunction

    // the k-th set of the running case: cases use their own sets, so in a
    // run of all cases one case does not evict the lines of another
    function integer case_set;
        input integer k;
        begin
            case_set = (case_number * 3 + k) % SETS;
        end
    endfunction

    // the i-th of 20 tags with uneven steps (1, 4, 2, 9, ...): a walk over
    // them is not a constant stride, so the stride prefetcher does not
    // fetch extra lines into the set a case is filling. All below 32, so
    // the lines stay under the non-cacheable area (NC_BASE).
    function integer spread_tag;
        input integer i;
        begin
            case (i % 20)
                0:  spread_tag = 1;
                1:  spread_tag = 4;
                2:  spread_tag = 2;
                3:  spread_tag = 9;
                4:  spread_tag = 5;
                5:  spread_tag = 13;
                6:  spread_tag = 3;
                7:  spread_tag = 11;
                8:  spread_tag = 7;
                9:  spread_tag = 15;
                10: spread_tag = 6;
                11: spread_tag = 17;
                12: spread_tag = 10;
                13: spread_tag = 19;
                14: spread_tag = 8;
                15: spread_tag = 21;
                16: spread_tag = 12;
                17: spread_tag = 23;
                18: spread_tag = 14;
                default: spread_tag = 25;
            endcase
        end
    endfunction

    // start a case: remember the error count, print its title
    task case_begin;
        input integer      number;
        input [8*72-1:0]   title;
        begin
            case_number      = number;
            case_error_start = errors;
            cases_run        = cases_run + 1;
            $display("=== TC%0d: %0s (cycle %0d) ===", number, title, cyc);
        end
    endtask

    // end a case: PASS when it added no error
    task case_end;
        begin
            if (errors == case_error_start) begin
                $display("CASE TC%0d PASS", case_number);
            end else begin
                if (cases_failed < 20)
                    cases_failed_list[cases_failed] = case_number;
                cases_failed = cases_failed + 1;
                $display("CASE TC%0d FAIL (%0d errors)", case_number,
                         errors - case_error_start);
            end // else (errors in the case)
        end
    endtask

    // the summary of all cases, then the common end of the test
    task spec_finish;
        input [8*24-1:0] name;
        begin
            wait_drained(0);
            $display("spec cases: %0d run, %0d passed, %0d failed",
                     cases_run, cases_run - cases_failed, cases_failed);
            for (case_list_idx = 0;
                 case_list_idx < cases_failed && case_list_idx < 20;
                 case_list_idx = case_list_idx + 1)
                $display("  failed: TC%0d", cases_failed_list[case_list_idx]);
            if (cases_run == 0) begin
                errors = errors + 1;
                $display("ERROR: no case ran (TC=%0d is not in this bench)",
                         case_select);
            end // if (no case ran)
            finish_tb(name);
        end
    endtask

    // wait until nothing is outstanding, then stay idle for idle_cycles
    task quiesce;
        input integer idle_cycles;
        begin
            tick;
            wait_drained(0);
            repeat (idle_cycles) tick;
        end
    endtask

    // wait (at most 20000 cycles) until port pt may send to line a, then
    // send; several calls in a row may send on several ports in one cycle
    task send_when_free;
        input integer      pt;
        input [2:0]        kind;
        input              nc;
        input [1:0]        size;
        input [ADDR_W-1:0] a;
        input [WDW-1:0]    wd;
        input [3:0]        op;
        output integer     entry;
        integer            waited;    // cycles waited for the port
        reg                writes;    // 1 = the request writes the line
        begin
            writes = (kind == K_ST) || (kind == K_SC) || (kind == K_AMO);
            waited = 0;
            while ((!can_send(pt) || rule_r3_clash(a, writes)) &&
                   waited < 20000) begin
                tick;
                waited = waited + 1;
            end // while (port busy)
            send(pt, kind, nc, size, a, wd, op, entry);
        end
    endtask

    // send one request and wait until it is answered
    task send_and_wait;
        input integer      pt;
        input [2:0]        kind;
        input              nc;
        input [1:0]        size;
        input [ADDR_W-1:0] a;
        input [WDW-1:0]    wd;
        input [3:0]        op;
        output integer     entry;
        begin
            send_when_free(pt, kind, nc, size, a, wd, op, entry);
            tick;
            wait_entry(entry);
        end
    endtask

    // the same for the vector port (whole line, needs TBP_VPU)
    task vpu_send_when_free;
        input              is_write;
        input [ADDR_W-1:0] a;
        input [LINE*8-1:0] wd;        // LINE * 8 = 512 bits
        output integer     entry;
        integer            waited;    // cycles waited for the VPU port
        begin
            waited = 0;
            while ((!can_send_vpu(0) || rule_r3_clash(a, is_write)) &&
                   waited < 20000) begin
                tick;
                waited = waited + 1;
            end // while (VPU port busy)
            send_vpu(is_write, a, wd, entry);
        end
    endtask

    task vpu_send_and_wait;
        input              is_write;
        input [ADDR_W-1:0] a;
        input [LINE*8-1:0] wd;        // LINE * 8 = 512 bits
        output integer     entry;
        integer            waited;    // cycles waited for the answer
        begin
            vpu_send_when_free(is_write, a, wd, entry);
            tick;
            waited = 0;
            while (vgot_t[entry] < 0 && waited < 30000) begin
                tick;
                waited = waited + 1;
            end // while (not answered)
            if (vgot_t[entry] < 0) begin
                errors = errors + 1;
                $display("ERROR %0t: VPU idx %0d never answered", $time,
                         entry);
            end // if (never answered)
        end
    endtask

    // cycles from send to answer of a scalar row / a vector row
    function integer latency_of;
        input integer entry;
        begin
            latency_of = got_t[entry] - out_t[entry];
        end
    endfunction

    function integer vpu_latency_of;
        input integer entry;
        begin
            vpu_latency_of = vgot_t[entry] - vout_t[entry];
        end
    endfunction

    // latency checks; each prints the measured value with the text
    task check_latency_exact;
        input integer    entry;
        input integer    expected;
        input [8*64-1:0] what;
        begin
            $display("  latency %0d (expected %0d): %0s",
                     latency_of(entry), expected, what);
            check(latency_of(entry) == expected, what);
        end
    endtask

    task check_latency_at_most;
        input integer    entry;
        input integer    limit;
        input [8*64-1:0] what;
        begin
            $display("  latency %0d (limit %0d): %0s",
                     latency_of(entry), limit, what);
            check(got_t[entry] >= 0 && latency_of(entry) <= limit, what);
        end
    endtask

    task check_latency_above;
        input integer    entry;
        input integer    limit;
        input [8*64-1:0] what;
        begin
            $display("  latency %0d (must be above %0d): %0s",
                     latency_of(entry), limit, what);
            check(latency_of(entry) > limit, what);
        end
    endtask

    // every byte of the test memory equals the reference
    task check_whole_memory;
        input [8*48-1:0] when;
        integer byte_addr;            // address of the byte compared
        integer bad_bytes;            // bytes that differ
        begin
            bad_bytes = 0;
            for (byte_addr = 0; byte_addr < (1 << MEM_BITS);
                 byte_addr = byte_addr + 1)
                if (u_mem.mem[byte_addr] !== ref_mem[byte_addr]) begin
                    bad_bytes = bad_bytes + 1;
                    if (bad_bytes <= 6)
                        $display("  differs: %h memory %h reference %h",
                                 byte_addr, u_mem.mem[byte_addr],
                                 ref_mem[byte_addr]);
                end // if (byte differs)
            if (bad_bytes != 0) begin
                errors = errors + 1;
                $display("ERROR: memory differs in %0d bytes: %0s",
                         bad_bytes, when);
            end else begin
                $display("  ok: memory equals the reference: %0s", when);
            end // else (memory equal)
        end
    endtask

    // flush (write back and empty) or clean (write back, keep), then compare
    task flush_and_compare;
        input [8*48-1:0] when;
        begin
            quiesce(0);
            pulse_and_wait(1'b1);
            check_whole_memory(when);
        end
    endtask

    task clean_and_compare;
        input [8*48-1:0] when;
        begin
            quiesce(0);
            pulse_and_wait(1'b0);
            check_whole_memory(when);
        end
    endtask

    // empty the cache (flush) so the next access is a cold miss
    task empty_cache;
        begin
            quiesce(0);
            pulse_and_wait(1'b1);
            repeat (QUIET_CYCLES) tick;
        end
    endtask

    // load 8 bytes of line a on a load port and wait: the line is cached
    task warm_line;
        input [ADDR_W-1:0] a;
        integer entry_warm;           // row of the warming load
        begin
            send_and_wait(0, K_LD, 1'b0, 2'd3, a, {WDW{1'b0}}, OP_ADD,
                          entry_warm);
        end
    endtask

    // send an SC on the store port and check its result:
    // must = 1 has to succeed, 2 has to fail, 0 either. On success the
    // reference is written here (send() cannot know the result).
    task sc_check;
        input [ADDR_W-1:0] a;
        input [1:0]        size;
        input [WDW-1:0]    value;
        input integer      must;
        input [8*64-1:0]   what;
        output             succeeded;
        integer            entry_sc;  // row of the SC
        begin
            send_and_wait(ST_PORT, K_SC, 1'b0, size, a, value, OP_ADD,
                          entry_sc);
            succeeded = (got_d[entry_sc] == {WDW{1'b0}});
            if (succeeded) ref_write(a, size, value);
            $display("  SC %0s: %0s", succeeded ? "succeeded" : "failed",
                     what);
            if (must == 1) check(succeeded, what);
            if (must == 2) check(!succeeded, what);
        end
    endtask

    // AXI read watch: forget all watched lines / watch one more line
    task count_reads_reset;
        begin
            watch_reads = 0;
            for (watch_idx = 0; watch_idx < WATCH_LINES;
                 watch_idx = watch_idx + 1)
                watch_valid[watch_idx] = 1'b0;
        end
    endtask

    task watch_line_add;
        input [ADDR_W-1:0] a;
        integer free_slot;            // first unused watch slot
        integer slot_idx;             // loop variable over the slots
        begin
            free_slot = -1;
            for (slot_idx = WATCH_LINES - 1; slot_idx >= 0;
                 slot_idx = slot_idx - 1)
                if (!watch_valid[slot_idx]) free_slot = slot_idx;
            if (free_slot >= 0) begin
                watch_valid[free_slot] = 1'b1;
                watch_line[free_slot]  = line_of(a);
            end // if (slot found)
        end
    endtask
