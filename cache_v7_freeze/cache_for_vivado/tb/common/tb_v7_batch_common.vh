    localparam MAX_TC      = 64;
    localparam SETTLE_N    = 50;
    integer tc_count;
    integer tc_id    [0:MAX_TC-1];
    integer tc_scen  [0:MAX_TC-1];
    integer tc_p1    [0:MAX_TC-1];
    integer tc_p2    [0:MAX_TC-1];
    integer tc_p3    [0:MAX_TC-1];
    integer tc_p4    [0:MAX_TC-1];
    integer tc_p5    [0:MAX_TC-1];
    integer tc_p6    [0:MAX_TC-1];
    reg [8*100-1:0] tc_text [0:MAX_TC-1];
    integer batch_no;
    integer only_id;
    integer first_id;
    integer cur_id;
    integer cur_scen;
    integer cur_p1, cur_p2, cur_p3, cur_p4, cur_p5, cur_p6;
    integer batch_failed;
    integer batch_ran;
    reg [8*200-1:0] tc_dir;
    reg [8*260-1:0] tc_file;
    reg [8*100-1:0] tc_name_part;
    integer tc_fd;
    integer tc_code;
    reg [8*240-1:0] tc_line_buf;
    integer tc_n_read;
    integer t_id, t_scen, t_p1, t_p2, t_p3, t_p4, t_p5, t_p6;
    integer tc_line_no;
    integer tc_semi;
    integer tc_k;
    reg  [WDW-1:0]  last_data;
    integer         last_lat;
    integer         last_entry;
    reg             last_sc_ok;
    integer         cset;
    integer         cbank;
    integer         rnd_state;
    task batch_file_name;
        input integer b;
        output [8*100-1:0] nm;
        begin
            case (b)
                1:  nm = "batch_01_loads.tc";
                2:  nm = "batch_02_stores.tc";
                3:  nm = "batch_03_hit_latency.tc";
                4:  nm = "batch_04_ways_replacement.tc";
                5:  nm = "batch_05_victim_cache.tc";
                6:  nm = "batch_06_writeback_flush_clean.tc";
                7:  nm = "batch_07_line_states.tc";
                8:  nm = "batch_08_snoop_read.tc";
                9:  nm = "batch_09_snoop_invalidate.tc";
                10: nm = "batch_10_snoop_races.tc";
                11: nm = "batch_11_ecc_data.tc";
                12: nm = "batch_12_ecc_tag_scrub.tc";
                13: nm = "batch_13_mshr_miss.tc";
                14: nm = "batch_14_noncacheable.tc";
                15: nm = "batch_15_amo.tc";
                16: nm = "batch_16_lr_sc.tc";
                17: nm = "batch_17_prefetch.tc";
                18: nm = "batch_18_ports_banks.tc";
                19: nm = "batch_19_vpu.tc";
                default: nm = "batch_20_random_stress.tc";
            endcase
        end
    endtask
    task tc_load;
        reg [8*100-1:0] nm;
        begin
            tc_dir = "tb/testcases";
            if ($value$plusargs("TCDIR=%s", tc_dir)) ;
            batch_file_name(batch_no, nm);
            $sformat(tc_file, "%0s/%0s", tc_dir, nm);
            tc_fd = $fopen(tc_file, "r");
            tc_count = 0;
            tc_line_no = 0;
            if (tc_fd == 0) begin
                errors = errors + 1;
                $display("ERROR: cannot open the case file %0s", tc_file);
            end else begin
                tc_code = 1;
                while (tc_code != 0 && !$feof(tc_fd)) begin
                    tc_code = $fgets(tc_line_buf, tc_fd);
                    tc_line_no = tc_line_no + 1;
                    if (tc_code != 0) begin
                        tc_n_read = $sscanf(tc_line_buf, "%d %d %d %d %d %d %d %d",
                                            t_id, t_scen, t_p1, t_p2, t_p3, t_p4, t_p5, t_p6);
                        if (tc_n_read == 8 && tc_count < MAX_TC) begin
                            tc_id[tc_count]   = t_id;
                            tc_scen[tc_count] = t_scen;
                            tc_p1[tc_count]   = t_p1;
                            tc_p2[tc_count]   = t_p2;
                            tc_p3[tc_count]   = t_p3;
                            tc_p4[tc_count]   = t_p4;
                            tc_p5[tc_count]   = t_p5;
                            tc_p6[tc_count]   = t_p6;
                            tc_text[tc_count] = tc_line_buf[8*100-1:0];
                            tc_count = tc_count + 1;
                        end
                    end
                end
                $fclose(tc_fd);
            end
            $display("batch %0d: %0d cases read from %0s", batch_no, tc_count, tc_file);
        end
    endtask
    function integer case_set_of;
        input integer id;
        begin
            case_set_of = (id + 1) % SETS;
        end
    endfunction
    function [ADDR_WIDTH-1:0] cline;
        input integer t;
        input integer b;
        begin
            cline = line_addr(t, cset, b % NB);
        end
    endfunction
    function [ADDR_WIDTH-1:0] cline_d;
        input integer t;
        input integer b;
        input integer d;
        begin
            cline_d = line_addr(t, (cset + d) % SETS, b % NB);
        end
    endfunction
    task cold_start;
        begin
            if (SETS < 16) empty_cache;
        end
    endtask
    task clean_slate;
        begin
            quiesce(0);
            pulse_and_wait(1'b1);
            repeat (20) tick;
        end
    endtask
    function [31:0] lcg_next;
        input [31:0] x;
        begin
            lcg_next = x * 32'd1664525 + 32'd1013904223;
        end
    endfunction
    task rnd_step;
        begin
            rnd_state = lcg_next(rnd_state);
        end
    endtask
    function [WDW-1:0] pat64;
        input integer a;
        input integer b;
        reg [63:0] x;
        begin
            x = 64'h9E37_79B9_7F4A_7C15 * (a + 1) + 64'hC2B2_AE3D_27D4_EB4F * (b + 7);
            x = x ^ (x >> 29);
            x = x * 64'hBF58_476D_1CE4_E5B9;
            x = x ^ (x >> 32);
            pat64 = x;
        end
    endfunction
    function [WDW-1:0] size_mask;
        input [1:0] size;
        begin
            case (size)
                2'd0: size_mask = 64'hFF;
                2'd1: size_mask = 64'hFFFF;
                2'd2: size_mask = 64'hFFFF_FFFF;
                default: size_mask = 64'hFFFF_FFFF_FFFF_FFFF;
            endcase
        end
    endfunction
    task ld;
        input integer pt;
        input [ADDR_WIDTH-1:0] a;
        input [1:0] size;
        begin
            send_and_wait(pt, K_LD, 1'b0, size, a, {WDW{1'b0}}, OP_ADD, last_entry);
            last_data = got_d[last_entry];
            last_lat  = latency_of(last_entry);
        end
    endtask
    integer damaged_wait;
    task ld_damaged;
        input integer pt;
        input [ADDR_WIDTH-1:0] a;
        input [1:0] size;
        begin
            send_when_free(pt, K_LD, 1'b0, size, a, {WDW{1'b0}}, OP_ADD, last_entry);
            out_chk[last_entry] = 1'b0;
            tick;
            damaged_wait = 0;
            while (got_t[last_entry] < 0 && damaged_wait < 600) begin tick; damaged_wait = damaged_wait + 1; end
            if (got_t[last_entry] < 0) begin
                errors = errors + 1;
                $display("ERROR: the load of a line with an uncorrectable error was never answered (600 cycles): the request hangs");
                out_v[last_entry] = 1'b0;
                n_out[last_entry / NIDX] = n_out[last_entry / NIDX] - 1;
                total_out = total_out - 1;
                last_data = 0;
                last_lat  = 600;
            end else begin
                last_data = got_d[last_entry];
                last_lat  = latency_of(last_entry);
            end
        end
    endtask
    task st;
        input [ADDR_WIDTH-1:0] a;
        input [1:0] size;
        input [WDW-1:0] v;
        begin
            send_and_wait(ST_PORT, K_ST, 1'b0, size, a, v, OP_ADD, last_entry);
            last_lat = latency_of(last_entry);
        end
    endtask
    task amo;
        input [ADDR_WIDTH-1:0] a;
        input [1:0] size;
        input [3:0] op;
        input [WDW-1:0] v;
        begin
            send_and_wait(ST_PORT, K_AMO, 1'b0, size, a, v, op, last_entry);
            last_data = got_d[last_entry];
            last_lat  = latency_of(last_entry);
        end
    endtask
    task lr;
        input integer pt;
        input [ADDR_WIDTH-1:0] a;
        input [1:0] size;
        begin
            send_and_wait(pt, K_LR, 1'b0, size, a, {WDW{1'b0}}, OP_ADD, last_entry);
            last_data = got_d[last_entry];
            last_lat  = latency_of(last_entry);
        end
    endtask
    task sc;
        input [ADDR_WIDTH-1:0] a;
        input [1:0] size;
        input [WDW-1:0] v;
        begin
            send_and_wait(ST_PORT, K_SC, 1'b0, size, a, v, OP_ADD, last_entry);
            last_sc_ok = (got_d[last_entry] == {WDW{1'b0}});
            if (last_sc_ok) ref_write(a, size, v);
            last_lat = latency_of(last_entry);
        end
    endtask
    task ld_nc;
        input integer pt;
        input [ADDR_WIDTH-1:0] a;
        input [1:0] size;
        begin
            send_and_wait(pt, K_LD, 1'b1, size, a, {WDW{1'b0}}, OP_ADD, last_entry);
            last_data = got_d[last_entry];
            last_lat  = latency_of(last_entry);
        end
    endtask
    task st_nc;
        input [ADDR_WIDTH-1:0] a;
        input [1:0] size;
        input [WDW-1:0] v;
        begin
            send_and_wait(ST_PORT, K_ST, 1'b1, size, a, v, OP_ADD, last_entry);
            last_lat = latency_of(last_entry);
        end
    endtask
    task expect_last;
        input [WDW-1:0] expected;
        input [1:0]     size;
        input [8*80-1:0] what;
        begin
            if ((last_data & size_mask(size)) !== (expected & size_mask(size))) begin
                errors = errors + 1;
                $display("ERROR: %0s: got %h expected %h", what, last_data & size_mask(size), expected & size_mask(size));
            end
        end
    endtask
    task settle;
        input integer idle_cycles;
        begin
            quiesce(idle_cycles);
        end
    endtask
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
    integer snoop_diff_i;
    reg              snoop_busy;
    integer          snoops_done;
    initial begin : snoop_state_proc
        answer_count    = 0;
        answers_present = 0;
        answers_dirty   = 0;
        snoop_busy      = 1'b0;
        snoops_done     = 0;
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
                $display("ERROR %0t: snoop answer dirty, not present", $time);
            end
        end
    end
    function [LINE*8-1:0] ref_line;
        input [ADDR_WIDTH-1:0] a;
        integer byte_idx;
        begin
            for (byte_idx = 0; byte_idx < LINE; byte_idx = byte_idx + 1)
                ref_line[byte_idx*8 +: 8] = ref_mem[line_of(a) + byte_idx];
        end
    endfunction
    function [LINE*8-1:0] mem_line;
        input [ADDR_WIDTH-1:0] a;
        integer byte_idx;
        begin
            for (byte_idx = 0; byte_idx < LINE; byte_idx = byte_idx + 1)
                mem_line[byte_idx*8 +: 8] = u_mem.mem[line_of(a) + byte_idx];
        end
    endfunction
    function line_read_under_way;
        input [ADDR_WIDTH-1:0] a;
        integer slot_idx;
        begin
            line_read_under_way = (r_busy === 1'b1) && (line_of(r_line) == line_of(a));
            for (slot_idx = 0; slot_idx < 256; slot_idx = slot_idx + 1)
                if (pend_v[slot_idx] === 1'b1 && line_of(pend_a[slot_idx*ADDR_WIDTH +: ADDR_WIDTH]) == line_of(a))
                    line_read_under_way = 1'b1;
        end
    endfunction
    function line_outstanding;
        input [ADDR_WIDTH-1:0] a;
        integer row_idx;
        begin
            line_outstanding = 1'b0;
            for (row_idx = 0; row_idx < NOUT; row_idx = row_idx + 1)
                if (out_v[row_idx] && line_of(out_addr[row_idx]) == line_of(a))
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
            snoops_done = snoops_done + 1;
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
                $display("ERROR %0t: snoop answer for %h, sent for %h", $time, answer_line, line_of(a));
            end
            @(posedge clk);
            if (outside_write && invalidate && !line_outstanding(a)) begin
                outside_addr  = line_of(a) + 8 * ({$random(seed)} % 8);
                outside_value = {$random(seed), $random(seed)};
                for (byte_idx = 0; byte_idx < 8; byte_idx = byte_idx + 1) begin
                    u_mem.mem[outside_addr[MEM_BITS-1:0] + byte_idx] = outside_value[byte_idx*8 +: 8];
                    ref_mem[outside_addr[MEM_BITS-1:0] + byte_idx]   = outside_value[byte_idx*8 +: 8];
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
        input [8*80-1:0]   what;
        begin
            snoop_and_wait(a, invalidate, 1'b0);
            $display("  %0s snoop of %h: present %0d dirty %0d (expected %0d %0d)", invalidate ? "invalidate" : "read",
                     a, snoop_present, snoop_dirty, expect_present, expect_dirty);
            check(snoop_present == expect_present && snoop_dirty == expect_dirty, what);
            if (expect_dirty && snoop_dirty) begin
                if (snoop_data != ref_line(a))
                    for (snoop_diff_i = 0; snoop_diff_i < LINE * 8; snoop_diff_i = snoop_diff_i + 1)
                        if (snoop_data[snoop_diff_i] !== ((ref_line(a) >> snoop_diff_i) & 1'b1))
                            $display("  info: snoop data bit %0d differs from the reference", snoop_diff_i);
                check(snoop_data == ref_line(a), "the dirty snoop data is the latest line");
            end
        end
    endtask
    task outside_write;
        input [ADDR_WIDTH-1:0] a;
        input [WDW-1:0]        v;
        integer byte_idx;
        begin
            for (byte_idx = 0; byte_idx < 8; byte_idx = byte_idx + 1) begin
                u_mem.mem[a[MEM_BITS-1:0] + byte_idx] = v[byte_idx*8 +: 8];
                ref_mem[a[MEM_BITS-1:0] + byte_idx]   = v[byte_idx*8 +: 8];
            end
        end
    endtask
    task set_share_mode;
        input [1:0] m;
        begin
            mem_sh_mode = m;
        end
    endtask
    integer axi_unique_reads;
    integer ecc_ce_events;
    integer ecc_ue_events;
    initial begin axi_unique_reads = 0; ecc_ce_events = 0; ecc_ue_events = 0; end
    always @(posedge clk) begin : extra_counters_proc
        if (!rst) begin
            if (arvalid === 1'b1 && arready === 1'b1 && aruser === 1'b1) axi_unique_reads = axi_unique_reads + 1;
            if (dut.u_dcache.ecc_correctable_pulse === 1'b1) ecc_ce_events = ecc_ce_events + 1;
            if ((|dut.u_dcache.bank_ecc_uncorrectable) === 1'b1) ecc_ue_events = ecc_ue_events + 1;
        end
    end
    function [ADDR_WIDTH-1:0] sline;
        input integer i;
        input integer b;
        begin
            sline = line_addr(spread_tag(i), cset, b % NB);
        end
    endfunction
    function mem_ok;
        input [ADDR_WIDTH-1:0] a;
        begin
            mem_ok = (mem_line(a) == ref_line(a));
        end
    endfunction
    integer bp_pct = 0;
    integer bp_seed = 77;
    integer bp_port;
    always @(negedge clk) begin
        if (bp_pct != 0)
            for (bp_port = 0; bp_port < PORTS; bp_port = bp_port + 1)
                read_enable[bp_port] = (({$random(bp_seed)} % 100) < bp_pct);
    end
    integer diff_bit, diff_shown;
    task report_mem_diff;
        input [ADDR_WIDTH-1:0] a;
        reg [LINE*8-1:0] m, r;
        begin
            m = mem_line(a);
            r = ref_line(a);
            diff_shown = 0;
            for (diff_bit = 0; diff_bit < LINE * 8; diff_bit = diff_bit + 1)
                if (m[diff_bit] !== r[diff_bit] && diff_shown < 8) begin
                    $display("  info: memory line %h differs from the reference at bit %0d", a, diff_bit);
                    diff_shown = diff_shown + 1;
                end
            if (diff_shown == 0) $display("  info: memory line %h equals the reference", a);
        end
    endtask
    integer mark_reads, mark_writes, mark_unique;
    task mark_axi;
        begin
            mark_reads  = axi_read_count;
            mark_writes = axi_write_count;
            mark_unique = axi_unique_reads;
        end
    endtask
    task load_set_lines_b;
        input integer count;
        input integer b;
        input integer first;
        integer li;
        begin
            for (li = first; li < first + count; li = li + 1)
                ld(li % 2, sline(li, b) + 8 * (li % 8), 2'd3);
        end
    endtask
    task store_set_lines_b;
        input integer count;
        input integer b;
        input integer first;
        input integer salt;
        integer li;
        begin
            for (li = first; li < first + count; li = li + 1)
                st(sline(li, b) + 8 * ((li + 3) % 8), 2'd3, pat64(salt, li));
        end
    endtask
    task run_one_case;
        input integer idx;
        integer err_before;
        begin
            cur_id   = tc_id[idx];
            cur_scen = tc_scen[idx];
            cur_p1 = tc_p1[idx]; cur_p2 = tc_p2[idx]; cur_p3 = tc_p3[idx];
            cur_p4 = tc_p4[idx]; cur_p5 = tc_p5[idx]; cur_p6 = tc_p6[idx];
            cset        = case_set_of(cur_id);
            case_number = cur_id;
            rnd_state   = 32'h1234_5678 + cur_id * 977 + cur_scen * 31 + batch_no * 7919;
            err_before  = errors;
            $display("=== B%02d.%02d scenario %0d (%0d %0d %0d %0d %0d %0d) cycle %0d: %0s", batch_no, cur_id, cur_scen,
                     cur_p1, cur_p2, cur_p3, cur_p4, cur_p5, cur_p6, cyc, tc_text[idx]);
            batch_ran = batch_ran + 1;
            run_batch_case(batch_no, cur_scen);
            quiesce(2);
            if (errors == err_before) begin
                $display("CASE B%02d.%02d PASS", batch_no, cur_id);
            end else begin
                batch_failed = batch_failed + 1;
                $display("CASE B%02d.%02d FAIL (%0d errors)", batch_no, cur_id, errors - err_before);
            end
        end
    endtask
    task run_batch;
        integer i;
        begin
            batch_failed = 0;
            batch_ran    = 0;
            for (i = 0; i < tc_count; i = i + 1)
                if ((only_id == 0 || only_id == tc_id[i]) && tc_id[i] >= first_id)
                    run_one_case(i);
            wait_drained(0);
            $display("batch %0d: %0d cases run, %0d passed, %0d failed", batch_no, batch_ran, batch_ran - batch_failed, batch_failed);
            if (batch_ran == 0) begin
                errors = errors + 1;
                $display("ERROR: no case ran");
            end
        end
    endtask
