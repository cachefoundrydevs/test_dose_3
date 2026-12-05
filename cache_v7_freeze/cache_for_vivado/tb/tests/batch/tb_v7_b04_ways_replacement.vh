    integer b4_i, b4_j, b4_n, b4_r, b4_hits;
    reg [ADDR_WIDTH-1:0] b4_a;
    reg [ADDR_WIDTH-1:0] b4_b;
    reg [ADDR_WIDTH-1:0] b4_c;
    task scen_b04;
        input integer s;
        begin
            case (s)
                1: begin
                    cold_start;
                    b4_n = WAYS + cur_p1;
                    load_set_lines_b(b4_n, cur_p2, cur_p3);
                    settle(SETTLE_N);
                    ld(0, sline(cur_p3 + b4_n - 1, cur_p2) + 16, 2'd3);
                    check(last_lat == HIT_CYCLES, "the line loaded last hits in 4 cycles");
                    if (cur_p1 == 1) begin
                        ld(1, sline(cur_p3, cur_p2) + 24, 2'd3);
                        $display("  info: first line latency %0d", last_lat);
                        check(last_lat >= HIT_CYCLES, "the first line (maybe the victim, maybe still held: tree PLRU picks the victim) is answered");
                    end
                    for (b4_i = 0; b4_i < b4_n; b4_i = b4_i + 1) begin
                        ld(b4_i % 2, sline(cur_p3 + b4_i, cur_p2) + 32, 2'd3);
                        expect_last(ref_read(sline(cur_p3 + b4_i, cur_p2) + 32, 2'd3), 2'd3, "line data after the overflow");
                    end
                end
                2: begin
                    cold_start;
                    load_set_lines_b(WAYS, cur_p2, 0);
                    settle(SETTLE_N);
                    ld(0, sline(cur_p1, cur_p2) + 8, 2'd3);
                    load_set_lines_b(1, cur_p2, WAYS);
                    settle(SETTLE_N);
                    ld(0, sline(cur_p1, cur_p2) + 16, 2'd3);
                    check(last_lat == HIT_CYCLES, "the line touched last before the new line is kept (4 cycles)");
                    ld(1, sline(WAYS, cur_p2) + 16, 2'd3);
                    check(last_lat == HIT_CYCLES, "the new line hits in 4 cycles");
                end
                3: begin
                    cold_start;
                    b4_n = WAYS + cur_p1;
                    for (b4_r = 0; b4_r < cur_p2; b4_r = b4_r + 1)
                        for (b4_i = 0; b4_i < b4_n; b4_i = b4_i + 1) begin
                            if (((cur_p4 >> (b4_i % 8)) & 1) != 0)
                                st(sline(b4_i, cur_p3) + 8 * (b4_r + 1), 2'd3, pat64(cur_id * 16 + b4_r, b4_i));
                            else begin
                                ld(b4_i % 2, sline(b4_i, cur_p3) + 8 * (b4_r + 2), 2'd3);
                            end
                        end
                    for (b4_i = 0; b4_i < b4_n; b4_i = b4_i + 1) begin
                        ld(b4_i % 2, sline(b4_i, cur_p3) + 8, 2'd3);
                        expect_last(ref_read(sline(b4_i, cur_p3) + 8, 2'd3), 2'd3, "dword after the thrash");
                    end
                    quiesce(0);
                    pulse_and_wait(1'b0);
                    for (b4_i = 0; b4_i < b4_n; b4_i = b4_i + 1)
                        check(mem_ok(sline(b4_i, cur_p3)), "memory holds the line after clean");
                end
                4: begin
                    cold_start;
                    b4_a = line_addr(8, cset, cur_p2);
                    b4_b = line_addr(8 ^ (1 << cur_p1), cset, cur_p2);
                    st(b4_a + 8, 2'd3, pat64(cur_id, 1));
                    st(b4_b + 8, 2'd3, pat64(cur_id, 2));
                    ld(0, b4_a + 8, 2'd3);
                    expect_last(pat64(cur_id, 1), 2'd3, "line A keeps its value");
                    ld(1, b4_b + 8, 2'd3);
                    expect_last(pat64(cur_id, 2), 2'd3, "line B keeps its value");
                    ld(0, b4_a + 16, 2'd3);
                    ld(1, b4_b + 16, 2'd3);
                end
                5: begin
                    cold_start;
                    for (b4_i = 0; b4_i < NB; b4_i = b4_i + 1)
                        st(line_addr(spread_tag(cur_p1), cset, (cur_p2 + b4_i) % NB) + 8 * b4_i, 2'd3, pat64(cur_id, b4_i));
                    for (b4_i = 0; b4_i < NB; b4_i = b4_i + 1) begin
                        ld(b4_i % 2, line_addr(spread_tag(cur_p1), cset, (cur_p2 + b4_i) % NB) + 8 * b4_i, 2'd3);
                        expect_last(pat64(cur_id, b4_i), 2'd3, "each bank keeps its own value");
                    end
                end
                6: begin
                    cold_start;
                    b4_n = cur_p1;
                    for (b4_i = 0; b4_i < b4_n; b4_i = b4_i + 1)
                        ld(b4_i % 2, sline(cur_p3 == 0 ? b4_i : b4_n - 1 - b4_i, cur_p2) + 8, 2'd3);
                    for (b4_i = 0; b4_i < b4_n; b4_i = b4_i + 1)
                        ld(b4_i % 2, sline(cur_p3 == 0 ? b4_n - 1 - b4_i : b4_i, cur_p2) + 16, 2'd3);
                end
                7: begin
                    cold_start;
                    b4_n = WAYS + cur_p1;
                    for (b4_i = 0; b4_i < b4_n; b4_i = b4_i + 1) begin
                        ld(0, line_addr(spread_tag(b4_i), cset, cur_p2) + 8, 2'd3);
                        ld(1, line_addr(spread_tag(b4_i), (cset + 1) % SETS, cur_p2) + 16, 2'd3);
                    end
                    for (b4_i = b4_n - 1; b4_i >= 0; b4_i = b4_i - 1) begin
                        ld(0, line_addr(spread_tag(b4_i), cset, cur_p2) + 24, 2'd3);
                        ld(1, line_addr(spread_tag(b4_i), (cset + 1) % SETS, cur_p2) + 32, 2'd3);
                    end
                end
                8: begin
                    cold_start;
                    b4_n = WAYS + cur_p2;
                    for (b4_i = 0; b4_i < b4_n; b4_i = b4_i + 1)
                        st(sline(b4_i, cur_p1) + 8 * (b4_i % 8), 2'd3, pat64(cur_id, b4_i));
                    for (b4_i = 0; b4_i < b4_n; b4_i = b4_i + 1) begin
                        ld(b4_i % 2, sline(b4_i, cur_p1) + 8 * (b4_i % 8), 2'd3);
                        expect_last(pat64(cur_id, b4_i), 2'd3, "stored dword after the overflow");
                    end
                    quiesce(0);
                    pulse_and_wait(1'b0);
                    for (b4_i = 0; b4_i < b4_n; b4_i = b4_i + 1)
                        check(mem_ok(sline(b4_i, cur_p1)), "memory holds the stored line after clean");
                end
                default: begin
                    errors = errors + 1;
                    $display("ERROR: batch 4 has no scenario %0d", s);
                end
            endcase
        end
    endtask
