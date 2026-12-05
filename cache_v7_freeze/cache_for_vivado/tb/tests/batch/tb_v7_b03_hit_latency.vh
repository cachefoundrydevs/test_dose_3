    reg [ADDR_WIDTH-1:0] b3_line;
    reg [ADDR_WIDTH-1:0] b3_line2;
    reg [ADDR_WIDTH-1:0] b3_addr;
    integer b3_i, b3_n, b3_bad;
    integer b3_ent [0:15];
    task scen_b03;
        input integer s;
        begin
            case (s)
                1: begin
                    b3_line = cline(cur_p4, cur_p1);
                    warm_line(b3_line);
                    settle(SETTLE_N);
                    b3_addr = b3_line + (cur_p3 == 0 ? 3 : cur_p3 == 1 ? 6 : cur_p3 == 2 ? 12 : 40);
                    ld(cur_p2, b3_addr, cur_p3[1:0]);
                    check(last_lat == HIT_CYCLES, "isolated load hit is exactly 4 cycles");
                    expect_last(ref_read(b3_addr, cur_p3[1:0]), cur_p3[1:0], "data");
                end
                2: begin
                    b3_line = cline(cur_p3, cur_p1);
                    warm_line(b3_line);
                    settle(SETTLE_N);
                    b3_addr = b3_line + (cur_p2 == 0 ? 5 : cur_p2 == 1 ? 10 : cur_p2 == 2 ? 20 : 56);
                    st(b3_addr, cur_p2[1:0], pat64(cur_id, 1));
                    check(last_lat == HIT_CYCLES, "isolated store hit is exactly 4 cycles");
                end
                3: begin
                    b3_line = cline(cur_p2 + 3, cur_p2);
                    warm_line(b3_line);
                    settle(SETTLE_N);
                    b3_n = cur_p1;
                    for (b3_i = 0; b3_i < b3_n; b3_i = b3_i + 1) begin
                        send_when_free(cur_p3, K_LD, 1'b0, 2'd3, b3_line + 8 * (b3_i % 8), 0, OP_ADD, b3_ent[b3_i]);
                        tick;
                    end
                    for (b3_i = 0; b3_i < b3_n; b3_i = b3_i + 1) begin
                        wait_entry(b3_ent[b3_i]);
                        check(latency_of(b3_ent[b3_i]) <= LAT1_LIMIT, "stream load hit within 6 cycles");
                    end
                    check(latency_of(b3_ent[0]) == HIT_CYCLES, "the first load of the stream takes 4 cycles");
                end
                4: begin
                    for (b3_i = 0; b3_i < 3; b3_i = b3_i + 1) begin
                        warm_line(cline(cur_p2, (cur_p1 + b3_i) % NB));
                    end
                    settle(SETTLE_N);
                    send_when_free(0, K_LD, 1'b0, 2'd3, cline(cur_p2, cur_p1) + 8, 0, OP_ADD, b3_ent[0]);
                    send_when_free(1, K_LD, 1'b0, 2'd3, cline(cur_p2, cur_p1 + 1) + 16, 0, OP_ADD, b3_ent[1]);
                    send_when_free(ST_PORT, K_ST, 1'b0, 2'd3, cline(cur_p2, cur_p1 + 2) + 24, pat64(cur_id, 4), OP_ADD, b3_ent[2]);
                    tick;
                    for (b3_i = 0; b3_i < 3; b3_i = b3_i + 1) begin
                        wait_entry(b3_ent[b3_i]);
                        check(latency_of(b3_ent[b3_i]) == HIT_CYCLES, "three hits to three banks in one cycle: 4 cycles each");
                    end
                end
                5: begin
                    for (b3_i = 0; b3_i < 3; b3_i = b3_i + 1) warm_line(cline_d(cur_p2, cur_p1, b3_i));
                    settle(SETTLE_N);
                    send_when_free(0, K_LD, 1'b0, 2'd3, cline_d(cur_p2, cur_p1, 0) + 8, 0, OP_ADD, b3_ent[0]);
                    send_when_free(1, K_LD, 1'b0, 2'd3, cline_d(cur_p2, cur_p1, 1) + 8, 0, OP_ADD, b3_ent[1]);
                    send_when_free(ST_PORT, K_ST, 1'b0, 2'd3, cline_d(cur_p2, cur_p1, 2) + 8, pat64(cur_id, 5), OP_ADD, b3_ent[2]);
                    tick;
                    b3_bad = 0;
                    for (b3_i = 0; b3_i < 3; b3_i = b3_i + 1) begin
                        wait_entry(b3_ent[b3_i]);
                        check(latency_of(b3_ent[b3_i]) <= LAT1_LIMIT, "three hits to one bank in one cycle: each within 6");
                    end
                end
                6: begin
                    b3_line = cline(cur_p3, cur_p2);
                    warm_line(b3_line);
                    settle(SETTLE_N);
                    for (b3_i = 0; b3_i < cur_p1; b3_i = b3_i + 1) begin
                        if (b3_i % 2 == 0) begin
                            ld(0, b3_line + 8 * (b3_i % 8), 2'd3);
                            check(last_lat <= LAT1_LIMIT, "load hit within 6 in a mixed run");
                        end else begin
                            st(b3_line + 8 * (b3_i % 8), 2'd3, pat64(cur_id, b3_i));
                            check(last_lat <= LAT1_LIMIT, "store hit within 6 in a mixed run");
                        end
                    end
                end
                7: begin
                    b3_line  = cline(cur_p2, cur_p1);
                    b3_line2 = cline(cur_p2 + 1, cur_p1 + 0);
                    warm_line(b3_line);
                    settle(SETTLE_N);
                    send_when_free(1, K_LD, 1'b0, 2'd3, cline_d(cur_p2 + 2, cur_p1, 5), 0, OP_ADD, b3_ent[0]);
                    tick;
                    wait_entry(b3_ent[0]);
                    repeat (cur_p3) tick;
                    ld(0, b3_line + 8, 2'd3);
                    $display("  info: latency %0d, gap %0d after the refill answer", last_lat, cur_p3);
                    check(last_lat <= RARE_LIMIT, "hit right after another refill: within 7 cycles");
                end
                8: begin
                    b3_line  = cline(cur_p2, cur_p1);
                    b3_line2 = cline_d(cur_p2, cur_p1, 7);
                    warm_line(b3_line);
                    warm_line(b3_line2);
                    settle(SETTLE_N);
                    for (b3_i = 0; b3_i < cur_p3; b3_i = b3_i + 1) begin
                        ld(b3_i % 2, (b3_i % 2 == 0 ? b3_line : b3_line2) + 8 * (b3_i % 8), 2'd3);
                        check(last_lat <= LAT1_LIMIT, "ping-pong hit within 6");
                    end
                end
                default: begin
                    errors = errors + 1;
                    $display("ERROR: batch 3 has no scenario %0d", s);
                end
            endcase
        end
    endtask
