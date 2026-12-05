    reg [ADDR_WIDTH-1:0] b11_a;
    reg [CODED_LINE_W-1:0] b11_good [0:3];
    integer b11_i, b11_w, b11_ce0, b11_ue0, b11_fix, b11_way;
    reg [CODED_TAG_W-1:0] b11_tw;
    reg [CODED_LINE_W-1:0] b11_word;
    task b11_save_words;
        input integer bank;
        begin
            for (b11_w = 0; b11_w < WAYS; b11_w = b11_w + 1) b11_good[b11_w] = sram_data_get(bank, b11_w, cset);
        end
    endtask
    function integer b11_same_ways;
        input integer bank;
        integer wy;
        begin
            b11_same_ways = 0;
            for (wy = 0; wy < WAYS; wy = wy + 1)
                if (sram_data_get(bank, wy, cset) === b11_good[wy]) b11_same_ways = b11_same_ways + 1;
        end
    endfunction
    function integer b11_find_way;
        input integer bank;
        input integer tagno;
        integer wy;
        reg [CODED_TAG_W-1:0] tw;
        reg [63:0] tag_wide;
        begin
            b11_find_way = -1;
            tag_wide = tagno;
            for (wy = WAYS - 1; wy >= 0; wy = wy - 1) begin
                tw = sram_tag_get(bank, wy, cset);
                if (tw[49:0] === tag_wide[49:0]) b11_find_way = wy;
            end
        end
    endfunction
    task scen_b11;
        input integer s;
        begin
            case (s)
                1, 2: begin
                    clean_slate;
                    b11_a = sline(cur_p4, cur_p1);
                    ld(0, b11_a + 8 * cur_p2, 2'd3);
                    settle(SETTLE_N);
                    b11_save_words(cur_p1);
                    b11_ce0 = ecc_ce_events; b11_ue0 = ecc_ue_events;
                    flip_data_all_ways(cur_p1, cset, (s == 1) ? (cur_p2 * 64 + cur_p3) : (512 + cur_p2 * 8 + cur_p3));
                    ld(0, b11_a + 8 * cur_p2, 2'd3);
                    expect_last(ref_read(b11_a + 8 * cur_p2, 2'd3), 2'd3, "the CPU gets the right data despite the flipped bit");
                    settle(SETTLE_N);
                    check(ecc_ce_events == b11_ce0 + 1, "exactly one correctable event");
                    check(ecc_ue_events == b11_ue0, "no uncorrectable event");
                    check(b11_same_ways(cur_p1) >= 1, "the scrub repaired the word of the hit way");
                    b11_ce0 = ecc_ce_events;
                    ld(0, b11_a + 8 * cur_p2, 2'd3);
                    check(last_lat == HIT_CYCLES, "after the scrub the load hits in 4 cycles");
                    settle(10);
                    check(ecc_ce_events == b11_ce0, "no new event after the scrub");
                end
                3: begin
                    clean_slate;
                    b11_a = sline(cur_id % 8 + 1, cur_p1);
                    ld(0, b11_a + 8 * cur_p2, 2'd3);
                    settle(SETTLE_N);
                    b11_ue0 = ecc_ue_events;
                    flip_data_all_ways(cur_p1, cset, cur_p2 * 64 + cur_p3);
                    flip_data_all_ways(cur_p1, cset, cur_p2 * 64 + cur_p4);
                    ld_damaged(0, b11_a + 8 * cur_p2, 2'd3);
                    settle(SETTLE_N);
                    check(ecc_ue_events > b11_ue0, "two wrong bits in one granule give an uncorrectable event");
                    errors = errors - 0;
                end
                4: begin
                    clean_slate;
                    b11_a = sline(cur_id % 8 + 1, cur_p1);
                    ld(0, b11_a, 2'd3);
                    settle(SETTLE_N);
                    b11_ue0 = ecc_ue_events;
                    flip_data_all_ways(cur_p1, cset, cur_p2 * 64 + cur_p4);
                    flip_data_all_ways(cur_p1, cset, cur_p3 * 64 + 63 - cur_p4);
                    ld(0, b11_a + 8 * cur_p2, 2'd3);
                    expect_last(ref_read(b11_a + 8 * cur_p2, 2'd3), 2'd3, "granule one right");
                    settle(SETTLE_N);
                    ld(1, b11_a + 8 * cur_p3, 2'd3);
                    expect_last(ref_read(b11_a + 8 * cur_p3, 2'd3), 2'd3, "granule two right");
                    check(ecc_ue_events == b11_ue0, "two single errors in two granules are no uncorrectable error");
                end
                5: begin
                    clean_slate;
                    b11_a = sline(cur_id % 8 + 1, cur_p1);
                    st(b11_a + 8 * cur_p2, 2'd3, pat64(cur_id, 1));
                    settle(SETTLE_N);
                    flip_data_all_ways(cur_p1, cset, cur_p2 * 64 + cur_p3);
                    snoop_expect(b11_a, cur_p4 != 0, 1'b1, 1'b1, "dirty snoop answer carries the corrected line");
                end
                6: begin
                    clean_slate;
                    b11_a = sline(cur_id % 8 + 1, cur_p1);
                    st(b11_a + 8 * cur_p2, 2'd3, pat64(cur_id, 2));
                    settle(SETTLE_N);
                    flip_data_all_ways(cur_p1, cset, cur_p2 * 64 + cur_p3);
                    quiesce(0);
                    pulse_and_wait(1'b1);
                    if (!mem_ok(b11_a)) report_mem_diff(b11_a);
                    check(mem_ok(b11_a), "the write-back of a line with a wrong bit carries the corrected data");
                end
                7: begin
                    clean_slate;
                    b11_a = sline(cur_id % 8 + 1, cur_p1);
                    ld(0, b11_a, 2'd3);
                    settle(SETTLE_N);
                    flip_data_all_ways(cur_p1, cset, cur_p2 * 64 + cur_p3);
                    st(b11_a + 8 * cur_p2 + ((cur_p4 == 0) ? 3 : (cur_p4 == 1) ? 2 : 4), cur_p4[1:0], pat64(cur_id, 3));
                    ld(0, b11_a + 8 * cur_p2, 2'd3);
                    expect_last(ref_read(b11_a + 8 * cur_p2, 2'd3), 2'd3, "granule after a partial store over a wrong bit");
                    settle(SETTLE_N);
                    quiesce(0);
                    pulse_and_wait(1'b0);
                    check(mem_ok(b11_a), "memory holds the corrected, merged line");
                end
                8: begin
                    clean_slate;
                    b11_a = sline(cur_id % 8 + 1, cur_p1);
                    st(b11_a + 8 * cur_p2, 2'd3, 64'd1000);
                    settle(SETTLE_N);
                    flip_data_all_ways(cur_p1, cset, cur_p2 * 64 + cur_p3);
                    amo(b11_a + 8 * cur_p2, 2'd3, OP_ADD, 64'd7);
                    check(last_data == 64'd1000, "AMO returns the corrected old value");
                    ld(0, b11_a + 8 * cur_p2, 2'd3);
                    expect_last(64'd1007, 2'd3, "AMO result");
                end
                9: begin
                    clean_slate;
                    load_set_lines_b(WAYS, cur_p1, 0);
                    settle(SETTLE_N);
                    b11_way = b11_find_way(cur_p1, spread_tag(cur_p2));
                    check(b11_way >= 0, "the line is in one way (tag found)");
                    if (b11_way >= 0) begin
                        b11_save_words(cur_p1);
                        b11_ce0 = ecc_ce_events;
                        flip_data_way(cur_p1, b11_way, cset, cur_p3 * 64 + cur_p4);
                        ld(0, sline(cur_p2, cur_p1) + 8 * cur_p3, 2'd3);
                        expect_last(ref_read(sline(cur_p2, cur_p1) + 8 * cur_p3, 2'd3), 2'd3, "data of the flipped way");
                        settle(SETTLE_N);
                        check(ecc_ce_events == b11_ce0 + 1, "one event");
                        check(b11_same_ways(cur_p1) == WAYS, "all ways equal their saved words: the hit way is repaired, the others untouched");
                    end
                end
                10: begin
                    clean_slate;
                    b11_a = sline(cur_id % 8 + 1, cur_p1);
                    ld(0, b11_a + 8 * cur_p2, 2'd3);
                    settle(SETTLE_N);
                    b11_ce0 = ecc_ce_events;
                    flip_data_all_ways(cur_p1, cset, cur_p2 * 64 + cur_p3);
                    ld(0, b11_a + 8 * cur_p2, 2'd3);
                    expect_last(ref_read(b11_a + 8 * cur_p2, 2'd3), 2'd3, "first error corrected");
                    settle(SETTLE_N);
                    flip_data_all_ways(cur_p1, cset, cur_p2 * 64 + cur_p3);
                    ld(1, b11_a + 8 * cur_p2, 2'd3);
                    expect_last(ref_read(b11_a + 8 * cur_p2, 2'd3), 2'd3, "second error corrected");
                    settle(SETTLE_N);
                    check(ecc_ce_events == b11_ce0 + 2, "two events for two errors");
                end
                default: begin
                    errors = errors + 1;
                    $display("ERROR: batch 11 has no scenario %0d", s);
                end
            endcase
        end
    endtask
