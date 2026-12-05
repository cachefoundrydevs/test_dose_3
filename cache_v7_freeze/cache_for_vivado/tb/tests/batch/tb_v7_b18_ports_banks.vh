    integer b18_i, b18_r, b18_n, b18_t0, b18_t1;
    integer b18_ent [0:63];
    reg [ADDR_WIDTH-1:0] b18_a;
    reg [ADDR_WIDTH-1:0] b18_b;
    task scen_b18;
        input integer s;
        begin
            case (s)
                1: begin
                    cold_start;
                    for (b18_i = 0; b18_i < 3; b18_i = b18_i + 1) warm_line(sline(b18_i + 1, (cur_p2 + b18_i) % NB));
                    settle(SETTLE_N);
                    for (b18_r = 0; b18_r < cur_p1; b18_r = b18_r + 1) begin
                        send_when_free(0, K_LD, 1'b0, 2'd3, sline(1, cur_p2) + 8 * (b18_r % 8), 0, OP_ADD, b18_ent[b18_r % 8]);
                        send_when_free(1, K_LD, 1'b0, 2'd3, sline(2, (cur_p2 + 1) % NB) + 8 * (b18_r % 8), 0, OP_ADD, b18_ent[8 + b18_r % 8]);
                        send_when_free(ST_PORT, K_ST, 1'b0, 2'd3, sline(3, (cur_p2 + 2) % NB) + 8 * (b18_r % 8), pat64(cur_id, b18_r), OP_ADD, b18_ent[16 + b18_r % 8]);
                        tick;
                        wait_drained(0);
                    end
                    for (b18_i = 0; b18_i < 3; b18_i = b18_i + 1) begin
                        ld(b18_i % 2, sline(b18_i + 1, (cur_p2 + b18_i) % NB), 2'd3);
                    end
                end
                2: begin
                    cold_start;
                    b18_a = sline(4, cur_p2);
                    warm_line(b18_a);
                    for (b18_r = 0; b18_r < cur_p1; b18_r = b18_r + 1) begin
                        send_when_free(0, K_LD, 1'b0, 2'd3, b18_a + 8 * (b18_r % 8), 0, OP_ADD, b18_ent[0]);
                        send_when_free(ST_PORT, K_ST, 1'b0, 2'd3, b18_a + 8 * ((b18_r + 3) % 8), pat64(cur_id, b18_r), OP_ADD, b18_ent[1]);
                        send_when_free(1, K_LD, 1'b0, 2'd3, b18_a + 8 * ((b18_r + 5) % 8), 0, OP_ADD, b18_ent[2]);
                        tick;
                    end
                    wait_drained(0);
                end
                3: begin
                    cold_start;
                    for (b18_r = 0; b18_r < cur_p1; b18_r = b18_r + 1) begin
                        send_when_free(b18_r % 2, K_LD, 1'b0, 2'd3, cline_d(spread_tag(b18_r % 20), cur_p2, b18_r % 16) + 8, 0, OP_ADD, b18_ent[b18_r % 64]);
                        tick;
                    end
                    wait_drained(0);
                end
                4: begin
                    cold_start;
                    for (b18_r = 0; b18_r < cur_p2; b18_r = b18_r + 1) begin
                        b18_a = sline(b18_r + 1, cur_p1) + 8;
                        send_when_free(0, K_LD, 1'b0, 2'd3, b18_a, 0, OP_ADD, b18_ent[0]);
                        tick;
                        send_when_free(ST_PORT, K_ST, 1'b0, 2'd3, b18_a, pat64(cur_id, b18_r), OP_ADD, b18_ent[1]);
                        tick;
                        send_when_free(1, K_LD, 1'b0, 2'd3, b18_a, 0, OP_ADD, b18_ent[2]);
                        tick;
                        wait_entry(b18_ent[0]); wait_entry(b18_ent[1]); wait_entry(b18_ent[2]);
                        check(got_d[b18_ent[2]] == pat64(cur_id, b18_r), "the load behind the store sees its value");
                    end
                end
                5: begin
                    cold_start;
                    for (b18_r = 0; b18_r < cur_p2; b18_r = b18_r + 1) begin
                        b18_a = sline(b18_r % 6, b18_r % NB) + 8 * (b18_r % 8);
                        if (b18_r % 3 == 2) send_when_free(ST_PORT, K_ST, 1'b0, 2'd3, b18_a, pat64(cur_id, b18_r), OP_ADD, b18_ent[b18_r % 64]);
                        else send_when_free(b18_r % 2, K_LD, 1'b0, 2'd3, b18_a, 0, OP_ADD, b18_ent[b18_r % 64]);
                        if (b18_r % 2 == 1) tick;
                    end
                    tick;
                    wait_drained(cur_p1);
                end
                6: begin
                    cold_start;
                    stop_lag = 1;
                    for (b18_r = 0; b18_r < cur_p1; b18_r = b18_r + 1) begin
                        b18_a = sline(b18_r % 5, (b18_r + 1) % NB) + 8 * (b18_r % 8);
                        if (b18_r % 3 == 2) send_when_free(ST_PORT, K_ST, 1'b0, 2'd3, b18_a, pat64(cur_id, b18_r), OP_ADD, b18_ent[b18_r % 64]);
                        else send_when_free(b18_r % 2, K_LD, 1'b0, 2'd3, b18_a, 0, OP_ADD, b18_ent[b18_r % 64]);
                        tick;
                    end
                    wait_drained(0);
                    stop_lag = 0;
                end
                7: begin
                    cold_start;
                    for (b18_r = 0; b18_r < cur_p1; b18_r = b18_r + 1) begin
                        b18_a = sline(b18_r % 7, b18_r % NB) + 8 * (b18_r % 8);
                        if (b18_r % 4 == 3) send_when_free(ST_PORT, K_ST, 1'b0, 2'd3, b18_a, pat64(cur_id, b18_r), OP_ADD, b18_ent[b18_r % 64]);
                        else send_when_free(b18_r % 2, K_LD, 1'b0, 2'd3, b18_a, 0, OP_ADD, b18_ent[b18_r % 64]);
                        if (b18_r % 3 == 2) tick;
                    end
                    tick;
                    wait_drained(0);
                end
                8: begin
                    cold_start;
                    b18_a = sline(2, cur_p2);
                    b18_b = sline(3, (cur_p2 + 1) % NB);
                    warm_line(b18_b);
                    settle(SETTLE_N);
                    read_enable[0] = 1'b0;
                    send_when_free(0, K_LD, 1'b0, 2'd3, b18_a + 8, 0, OP_ADD, b18_ent[0]);
                    tick;
                    b18_t0 = cyc;
                    send_when_free(1, K_LD, 1'b0, 2'd3, b18_b + 8, 0, OP_ADD, b18_ent[1]);
                    tick;
                    wait_entry(b18_ent[1]);
                    check(latency_of(b18_ent[1]) <= LAT1_LIMIT + 4, "P1 is not held up by the stuck P0");
                    repeat (cur_p1) tick;
                    read_enable[0] = 1'b1;
                    wait_entry(b18_ent[0]);
                end
                9: begin
                    cold_start;
                    for (b18_i = 0; b18_i < 3; b18_i = b18_i + 1) warm_line(sline(b18_i, cur_p1));
                    settle(SETTLE_N);
                    for (b18_r = 0; b18_r < cur_p2; b18_r = b18_r + 1) begin
                        send_when_free(0, K_LD, 1'b0, 2'd3, sline(0, cur_p1) + 8 * (b18_r % 8), 0, OP_ADD, b18_ent[0]);
                        send_when_free(1, K_LD, 1'b0, 2'd3, sline(1, cur_p1) + 8 * (b18_r % 8), 0, OP_ADD, b18_ent[1]);
                        send_when_free(ST_PORT, K_ST, 1'b0, 2'd3, sline(2, cur_p1) + 8 * (b18_r % 8), pat64(cur_id, b18_r), OP_ADD, b18_ent[2]);
                        tick;
                        wait_drained(0);
                    end
                end
                default: begin
                    errors = errors + 1;
                    $display("ERROR: batch 18 has no scenario %0d", s);
                end
            endcase
        end
    endtask
