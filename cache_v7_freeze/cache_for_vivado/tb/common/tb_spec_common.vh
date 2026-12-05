    localparam HIT_CYCLES     = 4;
    localparam LAT1_LIMIT     = 6;
    localparam RARE_LIMIT     = 7;
    localparam MISS_ABOVE     = 8;
    localparam QUIET_CYCLES   = 200;
    localparam WATCH_LINES    = 8;
    localparam MAX_CASES      = 20;
    integer case_select;
    integer case_number;
    integer case_error_start;
    integer cases_run;
    integer cases_failed;
    integer cases_failed_list [0:MAX_CASES-1];
    integer case_list_idx;
    integer axi_write_count;
    integer axi_read_count;
    integer axi_read_last_count;
    integer stop_cycle_count [0:PORTS-1];
    integer stop_port_idx;
    integer window_answers     [0:PORTS];
    integer window_max_latency [0:PORTS];
    integer window_at_hit      [0:PORTS];
    integer window_within_lat1 [0:PORTS];
    integer window_last_cycle  [0:PORTS];
    integer window_row_idx;
    integer window_latency;
    reg  [ADDR_WIDTH-1:0] watch_line [0:WATCH_LINES-1];
    reg               watch_valid[0:WATCH_LINES-1];
    integer           watch_reads;
    integer           watch_idx;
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
    end
    always @(posedge clk) begin : latency_window_proc
        if (!rst) begin
            for (window_row_idx = 0; window_row_idx < PORTS;
                 window_row_idx = window_row_idx + 1)
                if (rsp_valid[window_row_idx] === 1'b1 &&
                    read_enable[window_row_idx]) begin
                    window_latency = cyc - out_t[window_row_idx * NIDX +
                        rsp_idx[window_row_idx*ROB_IDX_WIDTH +: ROB_IDX_WIDTH]];
                    window_note(window_row_idx, window_latency);
                end
            if (HAS_VPU_TB != 0 && vrsp_valid === 1'b1 && vread_enable) begin
                window_latency = cyc - vout_t[vrsp_idx];
                window_note(PORTS, window_latency);
            end
        end
    end
    localparam PROGRESS_CYCLES = 5000;
    always @(posedge clk) begin : progress_proc
        if (!rst && cyc > 0 && (cyc % PROGRESS_CYCLES) == 0)
            $display("progress: TC%0d cycle %0d, %0d sent, %0d answered,%0s",
                     case_number, cyc, issued, answered,
                     (total_out != 0) ? " requests outstanding" : " idle");
    end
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
    task window_reset;
        integer row_idx;
        begin
            for (row_idx = 0; row_idx <= PORTS; row_idx = row_idx + 1) begin
                window_answers[row_idx]     = 0;
                window_max_latency[row_idx] = 0;
                window_at_hit[row_idx]      = 0;
                window_within_lat1[row_idx] = 0;
                window_last_cycle[row_idx]  = 0;
            end
        end
    endtask
    always @(posedge clk) begin : pin_watch_proc
        if (!rst) begin
            if (awvalid === 1'b1 && awready === 1'b1)
                axi_write_count = axi_write_count + 1;
            if (arvalid === 1'b1 && arready === 1'b1) begin
                axi_read_count = axi_read_count + 1;
                for (watch_idx = 0; watch_idx < WATCH_LINES;
                     watch_idx = watch_idx + 1)
                    if (watch_valid[watch_idx] &&
                        line_of(araddr) == watch_line[watch_idx])
                        watch_reads = watch_reads + 1;
            end
            if (rvalid === 1'b1 && rready === 1'b1 && rlast === 1'b1)
                axi_read_last_count = axi_read_last_count + 1;
            for (stop_port_idx = 0; stop_port_idx < PORTS;
                 stop_port_idx = stop_port_idx + 1)
                if (port_stop[stop_port_idx] === 1'b1)
                    stop_cycle_count[stop_port_idx] =
                        stop_cycle_count[stop_port_idx] + 1;
        end
    end
    function case_wanted;
        input integer number;
        begin
            case_wanted = (case_select == 0) || (case_select == number);
        end
    endfunction
    function integer case_set;
        input integer k;
        begin
            case_set = (case_number * 3 + k) % SETS;
        end
    endfunction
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
            end
        end
    endtask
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
            end
            finish_tb(name);
        end
    endtask
    task quiesce;
        input integer idle_cycles;
        begin
            tick;
            wait_drained(0);
            repeat (idle_cycles) tick;
        end
    endtask
    task send_when_free;
        input integer      pt;
        input [2:0]        kind;
        input              nc;
        input [1:0]        size;
        input [ADDR_WIDTH-1:0] a;
        input [WDW-1:0]    wd;
        input [3:0]        op;
        output integer     entry;
        integer            waited;
        reg                writes;
        begin
            writes = (kind == K_ST) || (kind == K_SC) || (kind == K_AMO);
            waited = 0;
            while ((!can_send(pt) || rule_r3_clash(a, writes)) &&
                   waited < 20000) begin
                tick;
                waited = waited + 1;
            end
            send(pt, kind, nc, size, a, wd, op, entry);
        end
    endtask
    task send_and_wait;
        input integer      pt;
        input [2:0]        kind;
        input              nc;
        input [1:0]        size;
        input [ADDR_WIDTH-1:0] a;
        input [WDW-1:0]    wd;
        input [3:0]        op;
        output integer     entry;
        begin
            send_when_free(pt, kind, nc, size, a, wd, op, entry);
            tick;
            wait_entry(entry);
        end
    endtask
    task vpu_send_when_free;
        input              is_write;
        input [ADDR_WIDTH-1:0] a;
        input [LINE*8-1:0] wd;
        output integer     entry;
        integer            waited;
        begin
            waited = 0;
            while ((!can_send_vpu(0) || rule_r3_clash(a, is_write)) &&
                   waited < 20000) begin
                tick;
                waited = waited + 1;
            end
            send_vpu(is_write, a, wd, entry);
        end
    endtask
    task vpu_send_and_wait;
        input              is_write;
        input [ADDR_WIDTH-1:0] a;
        input [LINE*8-1:0] wd;
        output integer     entry;
        integer            waited;
        begin
            vpu_send_when_free(is_write, a, wd, entry);
            tick;
            waited = 0;
            while (vgot_t[entry] < 0 && waited < 30000) begin
                tick;
                waited = waited + 1;
            end
            if (vgot_t[entry] < 0) begin
                errors = errors + 1;
                $display("ERROR %0t: VPU idx %0d never answered", $time,
                         entry);
            end
        end
    endtask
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
    task check_whole_memory;
        input [8*48-1:0] when;
        integer byte_addr;
        integer bad_bytes;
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
                end
            if (bad_bytes != 0) begin
                errors = errors + 1;
                $display("ERROR: memory differs in %0d bytes: %0s",
                         bad_bytes, when);
            end else begin
                $display("  ok: memory equals the reference: %0s", when);
            end
        end
    endtask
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
    task empty_cache;
        begin
            quiesce(0);
            pulse_and_wait(1'b1);
            repeat (QUIET_CYCLES) tick;
        end
    endtask
    task warm_line;
        input [ADDR_WIDTH-1:0] a;
        integer entry_warm;
        begin
            send_and_wait(0, K_LD, 1'b0, 2'd3, a, {WDW{1'b0}}, OP_ADD,
                          entry_warm);
        end
    endtask
    task sc_check;
        input [ADDR_WIDTH-1:0] a;
        input [1:0]        size;
        input [WDW-1:0]    value;
        input integer      must;
        input [8*64-1:0]   what;
        output             succeeded;
        integer            entry_sc;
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
    task count_reads_reset;
        begin
            watch_reads = 0;
            for (watch_idx = 0; watch_idx < WATCH_LINES;
                 watch_idx = watch_idx + 1)
                watch_valid[watch_idx] = 1'b0;
        end
    endtask
    task watch_line_add;
        input [ADDR_WIDTH-1:0] a;
        integer free_slot;
        integer slot_idx;
        begin
            free_slot = -1;
            for (slot_idx = WATCH_LINES - 1; slot_idx >= 0;
                 slot_idx = slot_idx - 1)
                if (!watch_valid[slot_idx]) free_slot = slot_idx;
            if (free_slot >= 0) begin
                watch_valid[free_slot] = 1'b1;
                watch_line[free_slot]  = line_of(a);
            end
        end
    endtask
