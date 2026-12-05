    integer b6_i, b6_n, b6_w0, b6_k;
    reg [ADDR_WIDTH-1:0] b6_a;
    integer b6_ent [0:15];
    task scen_b06;
        input integer s;
        begin
            case (s)
                1: begin
                    cold_start;
                    b6_n = cur_p1;
                    for (b6_i = 0; b6_i < b6_n; b6_i = b6_i + 1)
                        st(sline(b6_i, cur_p2) + 8 * b6_i, cur_p3[1:0], pat64(cur_id, b6_i));
                    quiesce(0);
                    pulse_and_wait(1'b1);
                    for (b6_i = 0; b6_i < b6_n; b6_i = b6_i + 1) check(mem_ok(sline(b6_i, cur_p2)), "memory holds the stored line after flush");
                    ld(0, sline(0, cur_p2), 2'd3);
                    check(last_lat > MISS_ABOVE, "the first load after a flush misses");
                end
                2: begin
                    cold_start;
                    b6_n = cur_p1;
                    for (b6_i = 0; b6_i < b6_n; b6_i = b6_i + 1)
                        st(sline(b6_i, cur_p2) + 8 * b6_i, cur_p3[1:0], pat64(cur_id, b6_i));
                    quiesce(0);
                    pulse_and_wait(1'b0);
                    for (b6_i = 0; b6_i < b6_n; b6_i = b6_i + 1) check(mem_ok(sline(b6_i, cur_p2)), "memory holds the stored line after clean");
                    settle(SETTLE_N);
                    b6_k = (b6_n > WAYS) ? (b6_n - 1) : 0;
                    ld(0, sline(b6_k, cur_p2) + 8 * b6_k, 2'd3);
                    check(last_lat == HIT_CYCLES, "the line is kept after clean: hit in 4 cycles");
                end
                3: begin
                    clean_slate;
                    for (b6_i = 0; b6_i < cur_p2; b6_i = b6_i + 1) ld(b6_i % 2, sline(b6_i, cur_p1) + 8 * b6_i, 2'd3);
                    quiesce(0);
                    mark_axi;
                    pulse_and_wait(cur_p3 == 0 ? 1'b1 : 1'b0);
                    repeat (20) tick;
                    check(axi_write_count == mark_writes, "flush / clean of clean lines writes no burst");
                end
                4: begin
                    clean_slate;
                    for (b6_i = 0; b6_i < cur_p1; b6_i = b6_i + 1) st(sline(b6_i, cur_p2) + 8 * b6_i, 2'd3, pat64(cur_id, b6_i));
                    quiesce(0);
                    pulse_and_wait(1'b0);
                    repeat (20) tick;
                    mark_axi;
                    pulse_and_wait(1'b0);
                    repeat (20) tick;
                    check(axi_write_count == mark_writes, "the second clean writes no burst");
                    for (b6_i = 0; b6_i < cur_p1; b6_i = b6_i + 1) check(mem_ok(sline(b6_i, cur_p2)), "memory right");
                end
                5: begin
                    cold_start;
                    for (b6_i = 0; b6_i < cur_p1; b6_i = b6_i + 1) begin
                        send_when_free(ST_PORT, K_ST, 1'b0, 2'd3, sline(b6_i, cur_p2) + 8 * b6_i, pat64(cur_id, b6_i), OP_ADD, b6_ent[b6_i]);
                        tick;
                    end
                    for (b6_i = 0; b6_i < cur_p1; b6_i = b6_i + 1) wait_entry(b6_ent[b6_i]);
                    pulse_and_wait(1'b1);
                    for (b6_i = 0; b6_i < cur_p1; b6_i = b6_i + 1) check(mem_ok(sline(b6_i, cur_p2)), "memory holds the line stored just before the flush");
                end
                6: begin
                    cold_start;
                    b6_a = sline(1, cur_p3) + cur_p2 * (1 << cur_p1);
                    ld(0, b6_a, cur_p1[1:0]);
                    st(b6_a, cur_p1[1:0], pat64(cur_id, 9));
                    quiesce(0);
                    pulse_and_wait(1'b0);
                    check(mem_ok(b6_a), "memory differs from the old line in the stored bytes only");
                end
                7: begin
                    cold_start;
                    for (b6_i = 0; b6_i < cur_p2; b6_i = b6_i + 1) st(sline(b6_i, cur_p1) + 8, 2'd3, pat64(cur_id, b6_i));
                    quiesce(0);
                    pulse_and_wait(1'b1);
                    for (b6_i = 0; b6_i < cur_p2; b6_i = b6_i + 1) begin
                        st(sline(b6_i, cur_p1) + 16, 2'd3, pat64(cur_id, 20 + b6_i));
                        ld(b6_i % 2, sline(b6_i, cur_p1) + 8, 2'd3);
                        expect_last(pat64(cur_id, b6_i), 2'd3, "the stored dword survived the flush");
                    end
                    quiesce(0);
                    pulse_and_wait(1'b1);
                    for (b6_i = 0; b6_i < cur_p2; b6_i = b6_i + 1) check(mem_ok(sline(b6_i, cur_p1)), "memory right after the second flush");
                end
                8: begin
                    clean_slate;
                    for (b6_i = 0; b6_i < cur_p1; b6_i = b6_i + 1) st(sline(b6_i, cur_p2) + 8, 2'd3, pat64(cur_id, b6_i));
                    quiesce(0);
                    mark_axi;
                    pulse_and_wait(1'b0);
                    repeat (30) tick;
                    check(axi_write_count - mark_writes == cur_p1, "one AXI write burst per changed line");
                end
                default: begin
                    errors = errors + 1;
                    $display("ERROR: batch 6 has no scenario %0d", s);
                end
            endcase
        end
    endtask
