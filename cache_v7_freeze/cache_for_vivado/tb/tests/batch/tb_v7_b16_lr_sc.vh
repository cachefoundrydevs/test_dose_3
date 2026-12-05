    integer b16_i;
    reg [ADDR_WIDTH-1:0] b16_a, b16_b;
    reg [WDW-1:0] b16_v;
    task scen_b16;
        input integer s;
        begin
            case (s)
                1: begin
                    clean_slate;
                    set_share_mode(2'd1);
                    b16_a = sline(cur_id % 8 + 1, cur_p2) + 8;
                    if (cur_p3 == 1) warm_line(b16_a);
                    if (cur_p3 == 2) begin set_share_mode(2'd2); warm_line(b16_a); set_share_mode(2'd1); end
                    lr(0, b16_a, cur_p1[1:0]);
                    expect_last(ref_read(b16_a, cur_p1[1:0]), cur_p1[1:0], "LR data");
                    sc(b16_a, cur_p1[1:0], pat64(cur_id, 1));
                    check(last_sc_ok, "SC after LR succeeds");
                    ld(1, b16_a, cur_p1[1:0]);
                    expect_last(pat64(cur_id, 1), cur_p1[1:0], "the SC value");
                end
                2: begin
                    clean_slate;
                    b16_a = sline(cur_id % 8 + 1, cur_p2) + 16;
                    ld(0, b16_a, 2'd3);
                    sc(b16_a, cur_p1[1:0], pat64(cur_id, 2));
                    check(!last_sc_ok, "SC without LR fails");
                    ld(1, b16_a, 2'd3);
                    expect_last(ref_read(b16_a, 2'd3), 2'd3, "the line is unchanged");
                end
                3: begin
                    clean_slate;
                    b16_a = sline(cur_id % 8 + 1, cur_p2) + 8;
                    lr(0, b16_a, cur_p1[1:0]);
                    st(b16_a + (cur_p3 == 0 ? 0 : 16), 2'd3, pat64(cur_id, 3));
                    sc(b16_a, cur_p1[1:0], pat64(cur_id, 4));
                    check(!last_sc_ok, "SC after a store to the reserved line fails");
                    ld(1, b16_a, 2'd3);
                    expect_last(ref_read(b16_a, 2'd3), 2'd3, "the stored value, not the SC value");
                end
                4: begin
                    clean_slate;
                    b16_a = sline(cur_id % 8 + 1, cur_p1) + 8;
                    b16_b = (cur_p2 == 0) ? sline(cur_id % 8 + 11, cur_p1) + 8 : sline(cur_id % 8 + 1, (cur_p1 + 1) % NB) + 8;
                    lr(0, b16_a, 2'd3);
                    ld(1, b16_b, 2'd3);
                    sc(b16_b, 2'd3, pat64(cur_id, 5));
                    check(!last_sc_ok, "SC to an address other than the reserved one fails");
                end
                5: begin
                    clean_slate;
                    b16_a = sline(cur_id % 8 + 1, cur_p1) + 8;
                    b16_b = sline(cur_id % 8 + 1, (cur_p1 + 1) % NB) + 8;
                    lr(0, b16_a, 2'd3);
                    lr(1, b16_b, 2'd3);
                    sc(b16_b, 2'd3, pat64(cur_id, 6));
                    check(last_sc_ok, "SC B succeeds (last LR)");
                    sc(b16_a, 2'd3, pat64(cur_id, 7));
                    check(!last_sc_ok, "SC A fails (its reservation was replaced)");
                end
                6: begin
                    clean_slate;
                    set_share_mode(2'd1);
                    b16_a = sline(cur_id % 8 + 1, cur_p2) + 8;
                    lr(0, b16_a, 2'd3);
                    snoop_and_wait(b16_a, cur_p1 != 0, 1'b0);
                    sc(b16_a, 2'd3, pat64(cur_id, 8));
                    check(!last_sc_ok, "SC after a snoop (read or invalidate) on the reserved line fails");
                    ld(1, b16_a, 2'd3);
                    expect_last(ref_read(b16_a, 2'd3), 2'd3, "the dword");
                end
                7: begin
                    clean_slate;
                    b16_a = sline(0, cur_p1) + 8;
                    lr(0, b16_a, 2'd3);
                    load_set_lines_b(WAYS + VCS + 2, cur_p1, 1);
                    sc(b16_a, 2'd3, pat64(cur_id, 9));
                    check(!last_sc_ok, "SC after the reserved line was evicted fails");
                end
                8: begin
                    clean_slate;
                    b16_a = sline(cur_id % 8 + 1, cur_p1) + 8;
                    b16_b = sline(cur_id % 8 + 11, (cur_p1 + 1) % NB) + 8;
                    lr(0, b16_a, 2'd3);
                    st(b16_b, 2'd3, pat64(cur_id, 10));
                    sc(b16_a, 2'd3, pat64(cur_id, 11));
                    check(last_sc_ok, "a store to another line leaves the reservation");
                end
                9: begin
                    clean_slate;
                    b16_a = sline(cur_id % 8 + 1, cur_p2) + 8;
                    lr(0, b16_a, cur_p1[1:0]);
                    sc(b16_a, cur_p1[1:0], pat64(cur_id, 12));
                    check(last_sc_ok, "first SC succeeds");
                    sc(b16_a, cur_p1[1:0], pat64(cur_id, 13));
                    check(!last_sc_ok, "second SC fails");
                    ld(1, b16_a, cur_p1[1:0]);
                    expect_last(pat64(cur_id, 12), cur_p1[1:0], "the first SC value");
                end
                10: begin
                    clean_slate;
                    b16_a = sline(cur_id % 8 + 1, cur_p1) + 8;
                    lr(0, b16_a, 2'd3);
                    quiesce(0);
                    pulse_and_wait(1'b1);
                    sc(b16_a, 2'd3, pat64(cur_id, 14));
                    check(!last_sc_ok, "SC after a flush fails");
                end
                11: begin
                    clean_slate;
                    b16_a = sline(cur_id % 8 + 1, cur_p2) + 8;
                    st(b16_a, 2'd3, 64'd0);
                    for (b16_i = 0; b16_i < cur_p1; b16_i = b16_i + 1) begin
                        lr(0, b16_a, 2'd3);
                        sc(b16_a, 2'd3, last_data + 64'd1);
                        check(last_sc_ok, "SC of the LR/SC counter succeeds");
                    end
                    ld(1, b16_a, 2'd3);
                    expect_last(cur_p1, 2'd3, "the counter value after the loop");
                end
                default: begin
                    errors = errors + 1;
                    $display("ERROR: batch 16 has no scenario %0d", s);
                end
            endcase
        end
    endtask
