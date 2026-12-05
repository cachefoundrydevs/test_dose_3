    integer b8_i, b8_k, b8_n;
    reg [ADDR_WIDTH-1:0] b8_a;
    reg [ADDR_WIDTH-1:0] b8_line [0:7];
    reg [1:0] b8_st [0:7];
    task b8_make_state;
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
    task scen_b08;
        input integer s;
        begin
            case (s)
                1: begin
                    clean_slate;
                    b8_a = sline(cur_p3, cur_p2);
                    b8_make_state(b8_a, cur_p1, cur_p4, cur_p5);
                    settle(SETTLE_N);
                    snoop_expect(b8_a, 1'b0, cur_p1 != 0, cur_p1 == 2, "read snoop answer matches the line state");
                    ld(1, b8_a + 8, 2'd3);
                    if (cur_p1 != 0) check(last_lat <= LAT1_LIMIT, "line still there after the read snoop");
                    else check(last_lat > MISS_ABOVE, "absent line misses");
                end
                2: begin
                    clean_slate;
                    b8_a = sline(2, cur_p3);
                    b8_make_state(b8_a, cur_p2, 3, 2);
                    settle(SETTLE_N);
                    for (b8_i = 0; b8_i < cur_p1; b8_i = b8_i + 1)
                        snoop_expect(b8_a, 1'b0, 1'b1, (b8_i == 0) && (cur_p2 == 2), "repeated read snoop: dirty only the first time");
                end
                3: begin
                    clean_slate;
                    b8_a = sline(cur_p2, cur_p1);
                    b8_make_state(b8_a, 1, 3, 0);
                    snoop_expect(b8_a, 1'b0, 1'b1, 1'b0, "clean snoop");
                    st(b8_a + 16, 2'd3, pat64(cur_id, 3));
                    snoop_expect(b8_a, 1'b0, 1'b1, 1'b1, "store after the snoop makes the line dirty again");
                    ld(0, b8_a + 16, 2'd3);
                    expect_last(pat64(cur_id, 3), 2'd3, "the store value");
                end
                4: begin
                    clean_slate;
                    for (b8_k = 0; b8_k < NB; b8_k = b8_k + 1) begin
                        b8_line[b8_k] = sline(cur_p2 + 3 * b8_k, (cur_p1 + b8_k) % NB);
                        b8_make_state(b8_line[b8_k], b8_k, 3, b8_k);
                    end
                    settle(SETTLE_N);
                    for (b8_k = 0; b8_k < NB; b8_k = b8_k + 1)
                        snoop_expect(b8_line[b8_k], 1'b0, b8_k != 0, b8_k == 2, "answer of the bank follows its state");
                end
                5: begin
                    clean_slate;
                    set_share_mode(2'd1);
                    if (cur_p2 != 0) st(sline(0, cur_p1) + 8, 2'd3, pat64(cur_id, 5)); else ld(0, sline(0, cur_p1) + 8, 2'd3);
                    load_set_lines_b(WAYS, cur_p1, 1);
                    settle(SETTLE_N);
                    snoop_expect(sline(0, cur_p1), 1'b0, 1'b1, cur_p2 != 0, "the line in the victim cache answers the snoop");
                end
                6: begin
                    clean_slate;
                    b8_n = cur_p1;
                    for (b8_k = 0; b8_k < b8_n; b8_k = b8_k + 1) begin
                        b8_line[b8_k] = sline(b8_k + 1, cur_p2);
                        b8_st[b8_k]   = b8_k % 4;
                        b8_make_state(b8_line[b8_k], b8_k % 4, 3, b8_k);
                    end
                    settle(SETTLE_N);
                    for (b8_k = 0; b8_k < b8_n; b8_k = b8_k + 1)
                        snoop_expect(b8_line[b8_k], 1'b0, (b8_k % 4) != 0, (b8_k % 4) == 2, "back-to-back snoop answer");
                end
                7: begin
                    clean_slate;
                    b8_a = sline(cur_p2 + 1, 0);
                    b8_a = sline(1, cur_p2);
                    for (b8_i = 0; b8_i < cur_p1; b8_i = b8_i + 1)
                        st(b8_a + (8 * b8_i) % 64, b8_i % 4, pat64(cur_id, b8_i));
                    snoop_expect(b8_a, 1'b0, 1'b1, 1'b1, "dirty line with several partial stores");
                end
                8: begin
                    clean_slate;
                    ld(0, sline(cur_p2, cur_p1) + 8, 2'd3);
                    ld(1, sline(cur_p2, (cur_p1 + 1) % NB) + 8, 2'd3);
                    snoop_expect(sline(cur_p2 + 1, cur_p1), 1'b0, 1'b0, 1'b0, "a line that was never loaded is not present");
                    snoop_expect(sline(cur_p2, (cur_p1 + 2) % NB), 1'b0, 1'b0, 1'b0, "the same tag in another bank is not present");
                end
                9: begin
                    clean_slate;
                    b8_a = sline(cur_p3 + 2, cur_p3);
                    b8_a = sline(2, cur_p3);
                    b8_make_state(b8_a, cur_p2, 3, 1);
                    settle(SETTLE_N);
                    snoop_and_wait(b8_a + cur_p1, 1'b0, 1'b0);
                    check(snoop_present == (cur_p2 != 0) && snoop_dirty == (cur_p2 == 2), "snoop address inside the line: same answer");
                end
                default: begin
                    errors = errors + 1;
                    $display("ERROR: batch 8 has no scenario %0d", s);
                end
            endcase
        end
    endtask
