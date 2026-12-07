    reg [ADDR_WIDTH-1:0] b12_a, b12_b;
    integer b12_i, b12_ce0, b12_ue0, b12_ent0, b12_ent1;
    reg [CODED_TAG_W-1:0] b12_tw [0:3];
    task b12_save_tags;
        input integer bank;
        integer wy;
        begin
            for (wy = 0; wy < WAYS; wy = wy + 1) b12_tw[wy] = sram_tag_get(bank, wy, cset);
        end
    endtask
    function integer b12_same_tags;
        input integer bank;
        integer wy;
        begin
            b12_same_tags = 0;
            for (wy = 0; wy < WAYS; wy = wy + 1)
                if (sram_tag_get(bank, wy, cset) === b12_tw[wy]) b12_same_tags = b12_same_tags + 1;
        end
    endfunction
    task scen_b12;
        input integer s;
        begin
            case (s)
                1, 2, 3: begin
                    clean_slate;
                    b12_a = sline(cur_p3, cur_p1);
                    ld(0, b12_a + 8, 2'd3);
                    settle(SETTLE_N);
                    b12_save_tags(cur_p1);
                    b12_ce0 = ecc_ce_events; b12_ue0 = ecc_ue_events;
                    flip_tag_all_ways(cur_p1, cset, (s == 1) ? cur_p2 : (s == 2) ? (50 + cur_p2) : 56);
                    ld(0, b12_a + 8, 2'd3);
                    expect_last(ref_read(b12_a + 8, 2'd3), 2'd3, "right data despite the wrong tag bit");
                    settle(SETTLE_N);
                    check(ecc_ce_events >= b12_ce0 + 1, "a correctable event was reported");
                    check(ecc_ue_events == b12_ue0, "no uncorrectable event");
                    check(b12_same_tags(cur_p1) >= 1, "the tag of the hit way is repaired");
                    ld(1, b12_a + 16, 2'd3);
                    check(last_lat <= LAT1_LIMIT, "after the scrub the line hits");
                end
                4: begin
                    clean_slate;
                    b12_a = sline(cur_id % 8 + 1, cur_p1);
                    if (cur_p4 != 0) st(b12_a + 8, 2'd3, pat64(cur_id, 1)); else ld(0, b12_a + 8, 2'd3);
                    settle(SETTLE_N);
                    flip_tag_all_ways(cur_p1, cset, cur_p2);
                    snoop_expect(b12_a, cur_p3 != 0, 1'b1, cur_p4 != 0, "the snoop finds the line with a wrong tag bit");
                    if (!snoop_present) begin
                        snoop_and_wait(b12_a, 1'b0, 1'b0);
                        $display("  info: second read snoop of the same line: present %0d dirty %0d", snoop_present, snoop_dirty);
                        ld(0, b12_a + 8, 2'd3);
                        $display("  info: load of the same line afterwards: latency %0d", last_lat);
                    end
                end
                5: begin
                    clean_slate;
                    b12_a = sline(cur_id % 8 + 1, cur_p1);
                    st(b12_a + 8, 2'd3, pat64(cur_id, 2));
                    settle(SETTLE_N);
                    flip_tag_all_ways(cur_p1, cset, cur_p2);
                    quiesce(0);
                    pulse_and_wait(1'b1);
                    if (!mem_ok(b12_a)) report_mem_diff(b12_a);
                    if (!mem_ok(b12_a)) begin
                        b12_b = b12_a ^ (64'd1 << (14 + cur_p2));
                        $display("  info: dword of the store at the right line %h, at the line of the flipped tag %h: %h (stored %h)",
                                 mem_line(b12_a) >> 64 & 64'hFFFF_FFFF_FFFF_FFFF, b12_b,
                                 (mem_line(b12_b) >> 64) & 64'hFFFF_FFFF_FFFF_FFFF, pat64(cur_id, 2));
                    end
                    check(mem_ok(b12_a), "the write-back of a line with a wrong tag bit lands at the right address");
                    for (b12_i = 0; b12_i < 4; b12_i = b12_i + 1) begin
                        b12_b = line_addr(spread_tag(b12_i + 9), cset, cur_p1);
                        check(mem_ok(b12_b), "no other line of the set was damaged");
                    end
                end
                6: begin
                    clean_slate;
                    b12_a = sline(cur_id % 8 + 1, cur_p1);
                    ld(0, b12_a + 8, 2'd3);
                    settle(SETTLE_N);
                    b12_ue0 = ecc_ue_events;
                    flip_tag_all_ways(cur_p1, cset, cur_p2);
                    flip_tag_all_ways(cur_p1, cset, cur_p3);
                    ld_damaged(0, b12_a + 8, 2'd3);
                    settle(SETTLE_N);
                    check(ecc_ue_events > b12_ue0, "two wrong tag bits give an uncorrectable event");
                end
                7: begin
                    clean_slate;
                    b12_a = sline(1, cur_p1);
                    b12_b = sline(2, cur_p1);
                    ld(0, b12_a + 8, 2'd3);
                    settle(SETTLE_N);
                    flip_tag_all_ways(cur_p1, cset, cur_p2);
                    ld(1, b12_b + 8, 2'd3);
                    expect_last(ref_read(b12_b + 8, 2'd3), 2'd3, "the other line of the set");
                    ld(0, b12_a + 16, 2'd3);
                    expect_last(ref_read(b12_a + 16, 2'd3), 2'd3, "the line with the wrong tag bit");
                    ld(1, b12_b + 16, 2'd3);
                    expect_last(ref_read(b12_b + 16, 2'd3), 2'd3, "the other line again");
                end
                8: begin
                    clean_slate;
                    b12_a = sline(cur_id % 8 + 1, cur_p1);
                    ld(0, b12_a + 8 * cur_p4, 2'd3);
                    settle(SETTLE_N);
                    b12_ue0 = ecc_ue_events;
                    flip_tag_all_ways(cur_p1, cset, cur_p2);
                    flip_data_all_ways(cur_p1, cset, cur_p4 * 64 + cur_p3);
                    ld(0, b12_a + 8 * cur_p4, 2'd3);
                    expect_last(ref_read(b12_a + 8 * cur_p4, 2'd3), 2'd3, "right data with a wrong tag bit and a wrong data bit");
                    settle(SETTLE_N);
                    ld(1, b12_a + 8 * cur_p4, 2'd3);
                    expect_last(ref_read(b12_a + 8 * cur_p4, 2'd3), 2'd3, "right data again");
                    check(ecc_ue_events == b12_ue0, "no uncorrectable event");
                end
                9: begin
                    clean_slate;
                    b12_a = sline(cur_id % 8 + 1, cur_p1);
                    ld(0, b12_a + 8, 2'd3);
                    settle(SETTLE_N);
                    flip_tag_all_ways(cur_p1, cset, cur_p2);
                    send_when_free(0, K_LD, 1'b0, 2'd3, b12_a + 8, 0, OP_ADD, b12_ent0);
                    repeat (cur_p3 + 1) tick;
                    send_when_free(ST_PORT, K_ST, 1'b0, 2'd3, b12_a + 24, pat64(cur_id, 3), OP_ADD, b12_ent1);
                    tick;
                    wait_entry(b12_ent0);
                    wait_entry(b12_ent1);
                    ld(1, b12_a + 24, 2'd3);
                    expect_last(pat64(cur_id, 3), 2'd3, "the store next to a scrub is kept");
                    ld(0, b12_a + 8, 2'd3);
                    expect_last(ref_read(b12_a + 8, 2'd3), 2'd3, "the loaded dword is right");
                end
                10: begin
                    clean_slate;
                    for (b12_i = 0; b12_i < cur_p2; b12_i = b12_i + 1) ld(b12_i % 2, cline_d(spread_tag(b12_i + 1), cur_p1, b12_i) + 8, 2'd3);
                    settle(SETTLE_N);
                    b12_ce0 = ecc_ce_events;
                    for (b12_i = 0; b12_i < cur_p2; b12_i = b12_i + 1) begin
                        flip_tag_all_ways(cur_p1, (cset + b12_i) % SETS, (cur_p3 + b12_i * 7) % 50);
                    end
                    for (b12_i = 0; b12_i < cur_p2; b12_i = b12_i + 1) begin
                        ld(b12_i % 2, cline_d(spread_tag(b12_i + 1), cur_p1, b12_i) + 8, 2'd3);
                        expect_last(ref_read(cline_d(spread_tag(b12_i + 1), cur_p1, b12_i) + 8, 2'd3), 2'd3, "data of a line with a wrong tag bit");
                    end
                    settle(SETTLE_N);
                end
                default: begin
                    errors = errors + 1;
                    $display("ERROR: batch 12 has no scenario %0d", s);
                end
            endcase
        end
    endtask
