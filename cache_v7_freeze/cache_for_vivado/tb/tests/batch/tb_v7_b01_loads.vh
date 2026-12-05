    reg [ADDR_WIDTH-1:0] b1_addr;
    reg [ADDR_WIDTH-1:0] b1_line;
    integer b1_i, b1_j, b1_n, b1_port;
    integer b1_ent [0:15];
    reg [LINE*8-1:0] b1_acc;
    task scen_b01;
        input integer s;
        begin
            case (s)
                1: begin
                    cold_start;
                    b1_line = cline(cur_p4, cur_p3);
                    b1_addr = b1_line + cur_p2 * (1 << cur_p1);
                    b1_port = cur_p5;
                    ld(b1_port, b1_addr, cur_p1[1:0]);
                    expect_last(ref_read(b1_addr, cur_p1[1:0]), cur_p1[1:0], "cold load data");
                    check(last_lat > MISS_ABOVE, "cold load is a miss (slower than 8 cycles)");
                    settle(SETTLE_N);
                    ld(b1_port, b1_addr, cur_p1[1:0]);
                    expect_last(ref_read(b1_addr, cur_p1[1:0]), cur_p1[1:0], "hit load data");
                    check(last_lat == HIT_CYCLES, "load hit is exactly 4 cycles");
                end
                2: begin
                    b1_line = cline(cur_p3, cur_p2);
                    warm_line(b1_line);
                    settle(SETTLE_N);
                    for (b1_i = 0; b1_i < LINE / (1 << cur_p1); b1_i = b1_i + 1) begin
                        b1_addr = b1_line + b1_i * (1 << cur_p1);
                        ld(cur_p4, b1_addr, cur_p1[1:0]);
                        expect_last(ref_read(b1_addr, cur_p1[1:0]), cur_p1[1:0], "sweep load data");
                        check(last_lat <= LAT1_LIMIT, "sweep load hit within 6 cycles");
                    end
                end
                3: begin
                    b1_line = cline(cur_p2, cur_p1);
                    if (cur_p5 != 0) begin warm_line(b1_line); settle(SETTLE_N); end
                    send_when_free(0, K_LD, 1'b0, 2'd3, b1_line + 8 * cur_p3, 0, OP_ADD, b1_ent[0]);
                    send_when_free(1, K_LD, 1'b0, 2'd3, b1_line + 8 * cur_p4, 0, OP_ADD, b1_ent[1]);
                    tick;
                    wait_entry(b1_ent[0]);
                    wait_entry(b1_ent[1]);
                    check(got_d[b1_ent[0]] == ref_read(b1_line + 8 * cur_p3, 2'd3), "P0 data");
                    check(got_d[b1_ent[1]] == ref_read(b1_line + 8 * cur_p4, 2'd3), "P1 data");
                    if (cur_p5 != 0) begin
                        check(latency_of(b1_ent[0]) <= LAT1_LIMIT, "P0 hit within 6 cycles");
                        check(latency_of(b1_ent[1]) <= LAT1_LIMIT, "P1 hit within 6 cycles");
                    end
                end
                4: begin
                    b1_line = cline(cur_p3, cur_p2);
                    warm_line(b1_line);
                    settle(SETTLE_N);
                    b1_n = cur_p1;
                    for (b1_i = 0; b1_i < b1_n; b1_i = b1_i + 1) begin
                        b1_addr = b1_line + ((b1_i * 8) % LINE);
                        if (cur_p4 < 3) b1_addr = b1_line + ((b1_i * (1 << cur_p4)) % LINE);
                        send_when_free(0, K_LD, 1'b0, cur_p4[1:0], b1_addr, 0, OP_ADD, b1_ent[b1_i]);
                        tick;
                    end
                    for (b1_i = 0; b1_i < b1_n; b1_i = b1_i + 1) begin
                        wait_entry(b1_ent[b1_i]);
                        check(latency_of(b1_ent[b1_i]) <= LAT1_LIMIT, "stream load hit within 6 cycles");
                    end
                end
                5: begin
                    cold_start;
                    for (b1_i = 0; b1_i < NB; b1_i = b1_i + 1) begin
                        b1_addr = cline(cur_p1, b1_i) + 8 * b1_i;
                        send_when_free((cur_p3 + b1_i) % 2, K_LD, 1'b0, cur_p2[1:0], b1_addr, 0, OP_ADD, b1_ent[b1_i]);
                        if (b1_i % 2 == 1) tick;
                    end
                    tick;
                    for (b1_i = 0; b1_i < NB; b1_i = b1_i + 1) wait_entry(b1_ent[b1_i]);
                    settle(SETTLE_N);
                    for (b1_i = 0; b1_i < NB; b1_i = b1_i + 1) begin
                        b1_addr = cline(cur_p1, b1_i) + 8 * b1_i;
                        ld((cur_p3 + b1_i) % 2, b1_addr, cur_p2[1:0]);
                        check(last_lat == HIT_CYCLES, "second touch of each bank hits in 4 cycles");
                    end
                end
                6: begin
                    cold_start;
                    b1_line = cline(cur_p2, cur_p1);
                    b1_addr = b1_line + 8 * cur_p3;
                    outside_write(b1_addr, pat64(cur_id, 5));
                    ld(0, b1_addr, 2'd3);
                    expect_last(pat64(cur_id, 5), 2'd3, "load returns the value another core wrote");
                    ld(1, b1_addr, 2'd3);
                    expect_last(pat64(cur_id, 5), 2'd3, "second load (other port) returns it too");
                end
                7: begin
                    cold_start;
                    b1_n = cur_p1;
                    for (b1_i = 0; b1_i < b1_n; b1_i = b1_i + 1) begin
                        b1_addr = cline_d(cur_p3, cur_p2, b1_i) + 8 * b1_i;
                        send_when_free(b1_i % 2, K_LD, 1'b0, cur_p4[1:0], b1_addr, 0, OP_ADD, b1_ent[b1_i]);
                        if (b1_i % 2 == 1) tick;
                    end
                    tick;
                    for (b1_i = 0; b1_i < b1_n; b1_i = b1_i + 1) wait_entry(b1_ent[b1_i]);
                end
                8: begin
                    cold_start;
                    b1_line = cline(cur_p2, cur_p1);
                    b1_acc = 0;
                    for (b1_i = 0; b1_i < LINE / (1 << cur_p3); b1_i = b1_i + 1) begin
                        ld(b1_i % 2, b1_line + b1_i * (1 << cur_p3), cur_p3[1:0]);
                        for (b1_j = 0; b1_j < (1 << cur_p3); b1_j = b1_j + 1)
                            b1_acc[(b1_i * (1 << cur_p3) + b1_j) * 8 +: 8] = last_data[b1_j * 8 +: 8];
                    end
                    check(b1_acc == ref_line(b1_line), "pieces together equal the line");
                end
                default: begin
                    errors = errors + 1;
                    $display("ERROR: batch 1 has no scenario %0d", s);
                end
            endcase
        end
    endtask
