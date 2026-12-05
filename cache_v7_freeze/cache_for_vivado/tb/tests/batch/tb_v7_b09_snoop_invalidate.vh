    integer b9_i, b9_k, b9_n;
    reg [ADDR_WIDTH-1:0] b9_a;
    reg [ADDR_WIDTH-1:0] b9_line [0:7];
    task b9_make_state;
        input [ADDR_WIDTH-1:0] a;
        input integer          st_code;
        input integer          size;
        input integer          off_idx;
        begin
            case (st_code)
                1: begin set_share_mode(2'd1); ld(0, a + 8, 2'd3); end
                2: begin set_share_mode(2'd1); st(a + off_idx * (1 << size), size[1:0], pat64(cur_id, 77 + st_code)); end
                3: begin set_share_mode(2'd2); ld(0, a + 8, 2'd3); end
                default: ;
            endcase
            set_share_mode(2'd1);
        end
    endtask
    task scen_b09;
        input integer s;
        begin
            case (s)
                1: begin
                    clean_slate;
                    b9_a = sline(cur_p3, cur_p2);
                    b9_make_state(b9_a, cur_p1, cur_p4, cur_p5);
                    settle(SETTLE_N);
                    snoop_expect(b9_a, 1'b1, cur_p1 != 0, cur_p1 == 2, "invalidate answer matches the line state");
                    ld(1, b9_a + 8, 2'd3);
                    check(last_lat > MISS_ABOVE, "after the invalidate the load misses");
                end
                2: begin
                    clean_slate;
                    b9_a = sline(cur_p3, cur_p2);
                    b9_make_state(b9_a, cur_p1, 3, 3);
                    settle(SETTLE_N);
                    snoop_and_wait(b9_a, 1'b1, 1'b1);
                    check(snoop_present, "the line was present");
                    ld(0, b9_a, 2'd3);
                    check(last_lat > MISS_ABOVE, "load after the invalidate misses");
                    for (b9_i = 0; b9_i < 8; b9_i = b9_i + 1) begin
                        ld(b9_i % 2, b9_a + 8 * b9_i, 2'd3);
                        expect_last(ref_read(b9_a + 8 * b9_i, 2'd3), 2'd3, "data after the other core's write");
                    end
                end
                3: begin
                    clean_slate;
                    b9_a = sline(2, cur_p2);
                    b9_make_state(b9_a, cur_p1, 3, 2);
                    settle(SETTLE_N);
                    snoop_expect(b9_a, 1'b1, 1'b1, cur_p1 == 2, "first invalidate");
                    snoop_expect(b9_a, 1'b1, 1'b0, 1'b0, "second invalidate: not present");
                    snoop_expect(b9_a, 1'b0, 1'b0, 1'b0, "read snoop: not present");
                end
                4: begin
                    clean_slate;
                    for (b9_k = 0; b9_k < NB; b9_k = b9_k + 1) begin
                        b9_line[b9_k] = sline(cur_p2 + 3 * b9_k, (cur_p1 + b9_k) % NB);
                        b9_make_state(b9_line[b9_k], b9_k, 3, b9_k);
                    end
                    settle(SETTLE_N);
                    for (b9_k = 0; b9_k < NB; b9_k = b9_k + 1)
                        snoop_expect(b9_line[b9_k], 1'b1, b9_k != 0, b9_k == 2, "invalidate answer of the bank follows its state");
                    for (b9_k = 0; b9_k < NB; b9_k = b9_k + 1) begin
                        ld(b9_k % 2, b9_line[b9_k] + 8, 2'd3);
                        check(last_lat > MISS_ABOVE, "every line is gone");
                    end
                end
                5: begin
                    clean_slate;
                    set_share_mode(2'd1);
                    if (cur_p2 != 0) st(sline(0, cur_p1) + 8, 2'd3, pat64(cur_id, 5)); else ld(0, sline(0, cur_p1) + 8, 2'd3);
                    load_set_lines_b(WAYS, cur_p1, 1);
                    settle(SETTLE_N);
                    snoop_expect(sline(0, cur_p1), 1'b1, 1'b1, cur_p2 != 0, "invalidate of a line in the victim cache");
                    ld(0, sline(0, cur_p1) + 8, 2'd3);
                    check(last_lat > MISS_ABOVE, "the victim cache line is gone: miss");
                end
                6: begin
                    clean_slate;
                    for (b9_k = 0; b9_k < cur_p1; b9_k = b9_k + 1) begin
                        b9_line[b9_k] = sline(b9_k + 1, cur_p2);
                        b9_make_state(b9_line[b9_k], 1 + (b9_k % 3), 3, b9_k);
                    end
                    settle(SETTLE_N);
                    for (b9_k = 0; b9_k < cur_p1; b9_k = b9_k + 1)
                        snoop_expect(b9_line[b9_k], 1'b1, 1'b1, (b9_k % 3) == 1, "invalidate of every line");
                    for (b9_k = 0; b9_k < cur_p1; b9_k = b9_k + 1) begin
                        ld(b9_k % 2, b9_line[b9_k] + 8, 2'd3);
                        check(last_lat > MISS_ABOVE, "load after the invalidate misses");
                    end
                end
                7: begin
                    clean_slate;
                    b9_a = sline(3, cur_p2);
                    b9_make_state(b9_a, cur_p1, 3, 1);
                    snoop_expect(b9_a, 1'b1, 1'b1, cur_p1 == 2, "invalidate");
                    st(b9_a + 32, 2'd3, pat64(cur_id, 7));
                    snoop_expect(b9_a, 1'b0, 1'b1, 1'b1, "store after the invalidate: present and dirty");
                end
                8: begin
                    clean_slate;
                    b9_a = sline(1, cur_p2);
                    for (b9_i = 0; b9_i < cur_p1; b9_i = b9_i + 1) st(b9_a + (8 * b9_i) % 64, b9_i % 4, pat64(cur_id, b9_i));
                    snoop_expect(b9_a, 1'b1, 1'b1, 1'b1, "invalidate of a dirty line");
                    check(mem_ok(b9_a), "the dirty line reached memory");
                end
                10: begin
                end
                default: begin
                    if (s == 9) begin
                        clean_slate;
                        b9_a = sline(2, cur_p3);
                        b9_make_state(b9_a, cur_p2, 3, 1);
                        settle(SETTLE_N);
                        snoop_and_wait(b9_a + cur_p1, 1'b1, 1'b0);
                        check(snoop_present == (cur_p2 != 0) && snoop_dirty == (cur_p2 == 2), "snoop address inside the line: same answer");
                    end else begin
                        errors = errors + 1;
                        $display("ERROR: batch 9 has no scenario %0d", s);
                    end
                end
            endcase
        end
    endtask
