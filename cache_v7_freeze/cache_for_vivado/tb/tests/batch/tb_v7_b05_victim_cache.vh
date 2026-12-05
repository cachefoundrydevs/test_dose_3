    integer b5_i, b5_j, b5_n, b5_m, b5_r;
    integer b5_reads;
    reg [ADDR_WIDTH-1:0] b5_a;
    task scen_b05;
        input integer s;
        begin
            case (s)
                1: begin
                    cold_start;
                    b5_n = WAYS + cur_p2;
                    load_set_lines_b(b5_n, cur_p1, 0);
                    settle(SETTLE_N);
                    count_reads_reset;
                    watch_line_add(sline(cur_p3 % b5_n, cur_p1));
                    ld(0, sline(cur_p3 % b5_n, cur_p1) + 24, 2'd3);
                    expect_last(ref_read(sline(cur_p3 % b5_n, cur_p1) + 24, 2'd3), 2'd3, "line from the victim cache");
                    quiesce(0);
                    check(watch_reads == 0, "no L2 read for a line that sits in the victim cache");
                    check(last_lat <= RARE_LIMIT, "hit in the ways or the victim cache within the rare limit of 7 cycles");
                end
                2: begin
                    cold_start;
                    b5_n = WAYS + cur_p2;
                    load_set_lines_b(b5_n, cur_p1, 0);
                    settle(SETTLE_N);
                    count_reads_reset;
                    for (b5_i = 0; b5_i < b5_n && b5_i < WATCH_LINES; b5_i = b5_i + 1) watch_line_add(sline(b5_i, cur_p1));
                    for (b5_i = 0; b5_i < b5_n; b5_i = b5_i + 1) ld(b5_i % 2, sline(b5_i, cur_p1) + 40, 2'd3);
                    quiesce(0);
                    if (b5_n <= WATCH_LINES) check(watch_reads == 0, "no L2 read for any line: ways plus victim cache hold them");
                end
                3: begin
                    cold_start;
                    b5_n = WAYS + cur_p2;
                    store_set_lines_b(b5_n, cur_p1, 0, cur_id);
                    settle(SETTLE_N);
                    for (b5_i = 0; b5_i < b5_n; b5_i = b5_i + 1) begin
                        ld(b5_i % 2, sline(b5_i, cur_p1) + 8 * ((b5_i + 3) % 8), 2'd3);
                        expect_last(pat64(cur_id, b5_i), 2'd3, "dirty dword after eviction into the VC");
                    end
                end
                4: begin
                    cold_start;
                    b5_n = WAYS + VCS + cur_p2;
                    store_set_lines_b(b5_n, cur_p1, 0, cur_id);
                    settle(SETTLE_N);
                    mark_axi;
                    for (b5_i = 0; b5_i < b5_n; b5_i = b5_i + 1) begin
                        ld(b5_i % 2, sline(b5_i, cur_p1) + 8 * ((b5_i + 3) % 8), 2'd3);
                        expect_last(pat64(cur_id, b5_i), 2'd3, "dirty dword after the VC overflowed");
                    end
                    quiesce(0);
                    pulse_and_wait(1'b0);
                    for (b5_i = 0; b5_i < b5_n; b5_i = b5_i + 1) check(mem_ok(sline(b5_i, cur_p1)), "memory holds the dirty line");
                end
                5: begin
                    cold_start;
                    b5_n = WAYS + 1;
                    load_set_lines_b(b5_n, cur_p1, 0);
                    settle(SETTLE_N);
                    b5_a = sline(cur_p2 % (b5_n - WAYS) , cur_p1);
                    st(b5_a + 48, 2'd3, pat64(cur_id, 3));
                    ld(0, b5_a + 48, 2'd3);
                    expect_last(pat64(cur_id, 3), 2'd3, "load after the store to a VC line");
                    quiesce(0);
                    pulse_and_wait(1'b0);
                    check(mem_ok(b5_a), "memory holds the store after clean");
                end
                6: begin
                    cold_start;
                    load_set_lines_b(WAYS + 1, cur_p1, 0);
                    for (b5_r = 0; b5_r < cur_p2; b5_r = b5_r + 1) begin
                        ld(0, sline(0, cur_p1) + 8 * (b5_r % 8), 2'd3);
                        ld(1, sline(WAYS, cur_p1) + 8 * (b5_r % 8), 2'd3);
                    end
                end
                7: begin
                    cold_start;
                    b5_a = sline(cur_p2 % 2, cur_p1);
                    st(b5_a + 56, 2'd3, pat64(cur_id, 4));
                    load_set_lines_b(WAYS + 1, cur_p1, 2);
                    settle(SETTLE_N);
                    ld(0, b5_a + 56, 2'd3);
                    expect_last(pat64(cur_id, 4), 2'd3, "dirty data back from the victim cache");
                    quiesce(0);
                    pulse_and_wait(1'b0);
                    check(mem_ok(b5_a), "the line is still dirty after the swap back: memory right after clean");
                end
                8: begin
                    cold_start;
                    for (b5_i = 0; b5_i < WAYS + cur_p1; b5_i = b5_i + 1)
                        for (b5_j = 0; b5_j < NB; b5_j = b5_j + 1)
                            ld((b5_i + b5_j) % 2, sline(b5_i, b5_j) + 8 * b5_j, 2'd3);
                    for (b5_i = 0; b5_i < WAYS + cur_p1; b5_i = b5_i + 1)
                        for (b5_j = 0; b5_j < NB; b5_j = b5_j + 1)
                            ld((b5_i + b5_j) % 2, sline(b5_i, b5_j) + 8 * b5_j + 8, 2'd3);
                end
                default: begin
                    errors = errors + 1;
                    $display("ERROR: batch 5 has no scenario %0d", s);
                end
            endcase
        end
    endtask
