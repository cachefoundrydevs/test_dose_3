    integer b13_i, b13_n, b13_reads;
    integer b13_ent [0:31];
    reg [ADDR_WIDTH-1:0] b13_a;
    task scen_b13;
        input integer s;
        begin
            case (s)
                1: begin
                    cold_start;
                    b13_a = sline(cur_p3, cur_p2);
                    count_reads_reset;
                    watch_line_add(b13_a);
                    for (b13_i = 0; b13_i < cur_p1; b13_i = b13_i + 1) begin
                        send_when_free(b13_i % 2, K_LD, 1'b0, 2'd3, b13_a + 8 * b13_i, 0, OP_ADD, b13_ent[b13_i]);
                        if (b13_i % 2 == 1) tick;
                    end
                    tick;
                    for (b13_i = 0; b13_i < cur_p1; b13_i = b13_i + 1) wait_entry(b13_ent[b13_i]);
                    quiesce(0);
                    check(watch_reads == 1, "one L2 read for all the loads of the line");
                end
                2: begin
                    cold_start;
                    b13_n = cur_p1;
                    for (b13_i = 0; b13_i < b13_n; b13_i = b13_i + 1) begin
                        send_when_free(b13_i % 2, K_LD, 1'b0, 2'd3, cline_d(spread_tag(b13_i), cur_p2, b13_i % 16) + 8 * (b13_i % 8), 0, OP_ADD, b13_ent[b13_i % 32]);
                        if (b13_i % 2 == 1) tick;
                        if (b13_i % 8 == 7) begin
                            tick;
                            wait_drained(0);
                        end
                    end
                    tick;
                    wait_drained(0);
                end
                3: begin
                    cold_start;
                    b13_a = sline(1, cur_p1);
                    warm_line(b13_a);
                    settle(SETTLE_N);
                    send_when_free(1, K_LD, 1'b0, 2'd3, sline(7, cur_p1) + 8, 0, OP_ADD, b13_ent[0]);
                    tick;
                    for (b13_i = 0; b13_i < cur_p2; b13_i = b13_i + 1) begin
                        send_when_free(0, K_LD, 1'b0, 2'd3, b13_a + 8 * b13_i, 0, OP_ADD, b13_ent[1 + b13_i]);
                        tick;
                    end
                    for (b13_i = 0; b13_i < cur_p2; b13_i = b13_i + 1) begin
                        wait_entry(b13_ent[1 + b13_i]);
                        check(latency_of(b13_ent[1 + b13_i]) <= LAT1_LIMIT + 2, "hit while a miss is open: at most 8 cycles");
                    end
                    wait_entry(b13_ent[0]);
                end
                4: begin
                    cold_start;
                    b13_a = sline(2, cur_p3) + 16;
                    send_when_free(ST_PORT, K_ST, 1'b0, cur_p2[1:0], b13_a, pat64(cur_id, 1), OP_ADD, b13_ent[0]);
                    repeat (cur_p1 + 1) tick;
                    send_when_free(0, K_LD, 1'b0, cur_p2[1:0], b13_a, 0, OP_ADD, b13_ent[1]);
                    tick;
                    wait_entry(b13_ent[0]);
                    wait_entry(b13_ent[1]);
                    check(got_d[b13_ent[1]] == (pat64(cur_id, 1) & size_mask(cur_p2[1:0])), "the load behind the store miss sees the stored bytes");
                end
                5: begin
                    cold_start;
                    b13_a = sline(3, cur_p3) + 32;
                    send_when_free(0, K_LD, 1'b0, cur_p2[1:0], b13_a, 0, OP_ADD, b13_ent[0]);
                    repeat (cur_p1 + 1) tick;
                    send_when_free(ST_PORT, K_ST, 1'b0, cur_p2[1:0], b13_a, pat64(cur_id, 2), OP_ADD, b13_ent[1]);
                    tick;
                    wait_entry(b13_ent[0]);
                    wait_entry(b13_ent[1]);
                    ld(1, b13_a, cur_p2[1:0]);
                    expect_last(pat64(cur_id, 2), cur_p2[1:0], "a later load sees the new bytes");
                end
                6: begin
                    cold_start;
                    for (b13_i = 0; b13_i < cur_p1; b13_i = b13_i + 1) begin
                        send_when_free(b13_i % 2, K_LD, 1'b0, 2'd3, sline(b13_i, cur_p2) + 8, 0, OP_ADD, b13_ent[b13_i]);
                        if (b13_i % 2 == 1) tick;
                    end
                    tick;
                    for (b13_i = 0; b13_i < cur_p1; b13_i = b13_i + 1) wait_entry(b13_ent[b13_i]);
                    for (b13_i = 0; b13_i < cur_p1; b13_i = b13_i + 1) begin
                        ld(b13_i % 2, sline(b13_i, cur_p2) + 16, 2'd3);
                    end
                end
                7: begin
                    cold_start;
                    b13_a = sline(4, cur_p2);
                    send_when_free(0, K_LD, 1'b0, 2'd3, b13_a, 0, OP_ADD, b13_ent[0]);
                    tick;
                    for (b13_i = 0; b13_i < cur_p1; b13_i = b13_i + 1) begin
                        send_when_free(ST_PORT, K_ST, 1'b0, 2'd3, b13_a + 8 * (b13_i + 1), pat64(cur_id, b13_i), OP_ADD, b13_ent[1 + b13_i]);
                        tick;
                    end
                    wait_entry(b13_ent[0]);
                    for (b13_i = 0; b13_i < cur_p1; b13_i = b13_i + 1) wait_entry(b13_ent[1 + b13_i]);
                    for (b13_i = 0; b13_i < cur_p1; b13_i = b13_i + 1) begin
                        ld(b13_i % 2, b13_a + 8 * (b13_i + 1), 2'd3);
                        expect_last(pat64(cur_id, b13_i), 2'd3, "a store made during the refill is kept");
                    end
                end
                8: begin
                    cold_start;
                    for (b13_i = 0; b13_i < cur_p1; b13_i = b13_i + 1) begin
                        send_when_free(b13_i % 2, K_LD, 1'b0, 2'd3, cline_d(spread_tag(b13_i / NB), b13_i % NB, b13_i / NB) + 8, 0, OP_ADD, b13_ent[b13_i % 32]);
                        if (b13_i % 2 == 1) tick;
                        if (b13_i % 12 == 11) begin tick; wait_drained(0); end
                    end
                    tick;
                    wait_drained(0);
                    for (b13_i = 0; b13_i < cur_p1; b13_i = b13_i + 1)
                        ld(b13_i % 2, cline_d(spread_tag(b13_i / NB), b13_i % NB, b13_i / NB) + 16, 2'd3);
                end
                9: begin
                    cold_start;
                    for (b13_i = 0; b13_i < cur_p2; b13_i = b13_i + 1) begin
                        send_when_free(b13_i % 2, K_LD, 1'b0, 2'd3, cline_d(spread_tag(b13_i), (cur_p2 + b13_i) % NB, b13_i % 16) + 8, 0, OP_ADD, b13_ent[b13_i]);
                        if (b13_i % 2 == 1) tick;
                    end
                    tick;
                    wait_drained(cur_p1);
                end
                default: begin
                    errors = errors + 1;
                    $display("ERROR: batch 13 has no scenario %0d", s);
                end
            endcase
        end
    endtask
