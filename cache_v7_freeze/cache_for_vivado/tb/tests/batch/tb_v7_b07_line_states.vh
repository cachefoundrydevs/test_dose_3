    localparam [1:0] S_I = 2'd0, S_UC = 2'd1, S_UD = 2'd2, S_SC = 2'd3;
    reg [1:0] b7_state [0:3];
    reg [ADDR_WIDTH-1:0] b7_a;
    reg [ADDR_WIDTH-1:0] b7_line [0:3];
    integer b7_i, b7_k, b7_act, b7_n;
    reg b7_exp_present, b7_exp_dirty;
    integer b7_ent [0:7];
    task scen_b07;
        input integer s;
        begin
            case (s)
                1, 2: begin
                    clean_slate;
                    set_share_mode(s == 2 ? 2'd2 : 2'd1);
                    b7_a = sline(cur_p2, cur_p1);
                    ld(0, b7_a + 8, 2'd3);
                    set_share_mode(2'd1);
                    settle(SETTLE_N);
                    snoop_expect(b7_a, cur_p3 != 0, 1'b1, 1'b0, "a loaded line (UC or SC) is present and clean");
                    if (cur_p3 == 0) begin
                        ld(1, b7_a + 16, 2'd3);
                        check(last_lat <= LAT1_LIMIT, "after a read snoop the line is still there");
                        snoop_expect(b7_a, 1'b1, 1'b1, 1'b0, "invalidate: present, clean");
                    end
                    snoop_expect(b7_a, 1'b0, 1'b0, 1'b0, "after the invalidate the line is gone");
                    ld(0, b7_a + 8, 2'd3);
                    check(last_lat > MISS_ABOVE, "load after an invalidate misses");
                end
                3: begin
                    clean_slate;
                    set_share_mode(2'd1);
                    b7_a = sline(cur_p2, cur_p1);
                    ld(0, b7_a, 2'd3);
                    st(b7_a + 8 * (1 + cur_p3), cur_p3[1:0], pat64(cur_id, 1));
                    snoop_expect(b7_a, 1'b0, 1'b1, 1'b1, "UC then store: UD, read snoop answers present and dirty");
                    ld(1, b7_a + 8, 2'd3);
                    check(last_lat <= LAT1_LIMIT, "the line stays after a read snoop");
                    st(b7_a + 16, 2'd3, pat64(cur_id, 2));
                    snoop_expect(b7_a, 1'b0, 1'b1, 1'b1, "store again after the snoop: dirty again");
                end
                4: begin
                    clean_slate;
                    set_share_mode(2'd1);
                    b7_a = sline(cur_p2, cur_p1);
                    st(b7_a + 8 * (cur_p3 + 1), cur_p3[1:0], pat64(cur_id, 3));
                    snoop_expect(b7_a, 1'b1, 1'b1, 1'b1, "store miss makes the line UD: invalidate snoop answers dirty");
                    ld(0, b7_a + 8 * (cur_p3 + 1), cur_p3[1:0]);
                    check(last_lat > MISS_ABOVE, "the line is gone after the invalidate");
                    expect_last(ref_read(b7_a + 8 * (cur_p3 + 1), cur_p3[1:0]), cur_p3[1:0], "the written-back data comes back");
                end
                5: begin
                    clean_slate;
                    set_share_mode(2'd2);
                    b7_a = sline(cur_p2, cur_p1);
                    ld(0, b7_a, 2'd3);
                    set_share_mode(2'd1);
                    settle(SETTLE_N);
                    st(b7_a + 8, 2'd3, pat64(cur_id, 4));
                    snoop_expect(b7_a, 1'b0, 1'b1, 1'b1, "SC then store (upgrade): dirty");
                    ld(0, b7_a + 8, 2'd3);
                    expect_last(pat64(cur_id, 4), 2'd3, "the stored value");
                end
                6: begin
                    clean_slate;
                    rnd_state = rnd_state + cur_p1 * 7;
                    for (b7_k = 0; b7_k < cur_p4; b7_k = b7_k + 1) begin
                        b7_line[b7_k]  = sline(b7_k + 1, cur_p3);
                        b7_state[b7_k] = S_I;
                    end
                    for (b7_i = 0; b7_i < cur_p2; b7_i = b7_i + 1) begin
                        rnd_step;
                        b7_k   = (rnd_state >> 12) % cur_p4;
                        rnd_step;
                        b7_act = (rnd_state >> 14) % 6;
                        case (b7_act)
                            0, 1: begin
                                set_share_mode((cur_p5 != 0 && ((rnd_state >> 3) & 1)) ? 2'd2 : 2'd1);
                                ld(b7_i % 2, b7_line[b7_k] + 8 * (b7_i % 8), 2'd3);
                                set_share_mode(2'd1);
                                if (b7_state[b7_k] == S_I) b7_state[b7_k] = (cur_p5 != 0 && ((rnd_state >> 3) & 1)) ? S_SC : S_UC;
                            end
                            2, 3: begin
                                st(b7_line[b7_k] + 8 * (b7_i % 8), 2'd3, pat64(cur_id, b7_i));
                                b7_state[b7_k] = S_UD;
                            end
                            4: begin
                                b7_exp_present = (b7_state[b7_k] != S_I);
                                b7_exp_dirty   = (b7_state[b7_k] == S_UD);
                                snoop_expect(b7_line[b7_k], 1'b0, b7_exp_present, b7_exp_dirty, "walk: read snoop answer");
                                if (b7_state[b7_k] != S_I) b7_state[b7_k] = S_SC;
                            end
                            default: begin
                                b7_exp_present = (b7_state[b7_k] != S_I);
                                b7_exp_dirty   = (b7_state[b7_k] == S_UD);
                                snoop_expect(b7_line[b7_k], 1'b1, b7_exp_present, b7_exp_dirty, "walk: invalidate snoop answer");
                                b7_state[b7_k] = S_I;
                            end
                        endcase
                    end
                    for (b7_k = 0; b7_k < cur_p4; b7_k = b7_k + 1) begin
                        ld(b7_k % 2, b7_line[b7_k] + 24, 2'd3);
                        expect_last(ref_read(b7_line[b7_k] + 24, 2'd3), 2'd3, "end of the walk: data");
                    end
                end
                7: begin
                    clean_slate;
                    set_share_mode(2'd1);
                    for (b7_k = 0; b7_k < NB; b7_k = b7_k + 1) b7_line[b7_k] = sline(cur_p2 + 3 * b7_k, (cur_p1 + b7_k) % NB);
                    ld(0, b7_line[1] + 8, 2'd3);
                    st(b7_line[2] + 8, 2'd3, pat64(cur_id, 5));
                    set_share_mode(2'd2);
                    ld(1, b7_line[3] + 8, 2'd3);
                    set_share_mode(2'd1);
                    settle(SETTLE_N);
                    snoop_expect(b7_line[0], 1'b0, 1'b0, 1'b0, "bank k+0 (never touched): not present");
                    snoop_expect(b7_line[1], 1'b0, 1'b1, 1'b0, "bank k+1 (loaded): present, clean");
                    snoop_expect(b7_line[2], 1'b0, 1'b1, 1'b1, "bank k+2 (stored): present, dirty");
                    snoop_expect(b7_line[3], 1'b0, 1'b1, 1'b0, "bank k+3 (shared load): present, clean");
                end
                8: begin
                    clean_slate;
                    set_share_mode(2'd1);
                    b7_a = sline(cur_p2, cur_p1);
                    st(b7_a + 8, 2'd3, pat64(cur_id, 6));
                    snoop_expect(b7_a, 1'b0, 1'b1, 1'b1, "dirty line, read snoop");
                    check(mem_ok(b7_a), "the dirty answer was written to memory");
                    quiesce(0);
                    mark_axi;
                    pulse_and_wait(1'b0);
                    repeat (20) tick;
                    check(axi_write_count == mark_writes, "the line is clean after the snoop: clean writes no burst");
                end
                default: begin
                    errors = errors + 1;
                    $display("ERROR: batch 7 has no scenario %0d", s);
                end
            endcase
        end
    endtask
