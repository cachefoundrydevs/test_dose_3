    reg [ADDR_WIDTH-1:0] b2_addr;
    reg [ADDR_WIDTH-1:0] b2_line;
    reg [WDW-1:0]        b2_val;
    integer b2_i, b2_j, b2_n;
    integer b2_ent [0:15];
    integer b2_order [0:7];
    reg [LINE*8-1:0] b2_before;
    task scen_b02;
        input integer s;
        begin
            case (s)
                1: begin
                    b2_line = cline(cur_p4, cur_p3);
                    b2_addr = b2_line + cur_p2 * (1 << cur_p1);
                    warm_line(b2_line);
                    settle(SETTLE_N);
                    b2_val = pat64(cur_id, 1);
                    st(b2_addr, cur_p1[1:0], b2_val);
                    check(last_lat == HIT_CYCLES, "store hit acknowledged in exactly 4 cycles");
                    for (b2_i = 0; b2_i < LINE / 8; b2_i = b2_i + 1) begin
                        ld(0, b2_line + 8 * b2_i, 2'd3);
                        expect_last(ref_read(b2_line + 8 * b2_i, 2'd3), 2'd3, "dword after the store (all 8 checked)");
                    end
                end
                2: begin
                    cold_start;
                    b2_line = cline(cur_p4, cur_p3);
                    b2_addr = b2_line + cur_p2 * (1 << cur_p1);
                    b2_val = pat64(cur_id, 2);
                    st(b2_addr, cur_p1[1:0], b2_val);
                    for (b2_i = 0; b2_i < LINE / 8; b2_i = b2_i + 1) begin
                        ld(b2_i % 2, b2_line + 8 * b2_i, 2'd3);
                        expect_last(ref_read(b2_line + 8 * b2_i, 2'd3), 2'd3, "dword after the store miss");
                    end
                end
                3: begin
                    cold_start;
                    b2_line = cline(cur_p2, cur_p1);
                    rnd_state = rnd_state + cur_p3;
                    for (b2_i = 0; b2_i < 8; b2_i = b2_i + 1) b2_order[b2_i] = b2_i;
                    for (b2_i = 7; b2_i > 0; b2_i = b2_i - 1) begin
                        rnd_step;
                        b2_j = (rnd_state >> 8) % (b2_i + 1);
                        b2_n = b2_order[b2_i]; b2_order[b2_i] = b2_order[b2_j]; b2_order[b2_j] = b2_n;
                    end
                    for (b2_i = 0; b2_i < 8; b2_i = b2_i + 1)
                        st(b2_line + 8 + b2_order[b2_i], 2'd0, pat64(cur_id, b2_i));
                    ld(0, b2_line + 8, 2'd3);
                    expect_last(ref_read(b2_line + 8, 2'd3), 2'd3, "dword of eight one-byte stores");
                    ld(1, b2_line, 2'd3);
                    expect_last(ref_read(b2_line, 2'd3), 2'd3, "neighbour dword before untouched");
                    ld(1, b2_line + 16, 2'd3);
                    expect_last(ref_read(b2_line + 16, 2'd3), 2'd3, "neighbour dword after untouched");
                end
                4: begin
                    cold_start;
                    b2_line = cline(cur_p4, cur_p3);
                    b2_addr = b2_line + 16;
                    st(b2_addr, 2'd3, pat64(cur_id, 3));
                    b2_val = pat64(cur_id, 4 + cur_p5);
                    st(b2_addr + cur_p2 * (1 << cur_p1), cur_p1[1:0], b2_val);
                    ld(0, b2_addr, 2'd3);
                    expect_last(ref_read(b2_addr, 2'd3), 2'd3, "dword after the overlay store");
                end
                5: begin
                    cold_start;
                    b2_line = cline(cur_p3, cur_p2);
                    b2_addr = b2_line + 24;
                    b2_n = cur_p1;
                    for (b2_i = 0; b2_i < b2_n; b2_i = b2_i + 1) begin
                        send_when_free(ST_PORT, K_ST, 1'b0, cur_p4[1:0], b2_addr, pat64(cur_id, b2_i), OP_ADD, b2_ent[b2_i]);
                        tick;
                    end
                    for (b2_i = 0; b2_i < b2_n; b2_i = b2_i + 1) wait_entry(b2_ent[b2_i]);
                    ld(0, b2_addr, cur_p4[1:0]);
                    expect_last(ref_read(b2_addr, cur_p4[1:0]), cur_p4[1:0], "the last store wins");
                end
                6: begin
                    cold_start;
                    b2_line = cline(cur_p3, cur_p2);
                    warm_line(b2_line);
                    settle(SETTLE_N);
                    b2_addr = b2_line + 32;
                    send_when_free(ST_PORT, K_ST, 1'b0, cur_p4[1:0], b2_addr, pat64(cur_id, 6), OP_ADD, b2_ent[0]);
                    repeat (cur_p1 + 1) tick;
                    send_when_free(0, K_LD, 1'b0, cur_p4[1:0], b2_addr, 0, OP_ADD, b2_ent[1]);
                    tick;
                    wait_entry(b2_ent[0]);
                    wait_entry(b2_ent[1]);
                    check(got_d[b2_ent[1]] == (pat64(cur_id, 6) & size_mask(cur_p4[1:0])), "the load sees the store");
                    $display("  info: load latency %0d, gap %0d after the store", latency_of(b2_ent[1]), cur_p1);
                    check(latency_of(b2_ent[1]) <= LAT1_LIMIT + 1, "load after store, hit, within 7 cycles");
                end
                7: begin
                    cold_start;
                    b2_line = cline(cur_p2, cur_p1);
                    for (b2_i = 0; b2_i < LINE / (1 << cur_p3); b2_i = b2_i + 1)
                        st(b2_line + b2_i * (1 << cur_p3), cur_p3[1:0], pat64(cur_id, b2_i));
                    ld(0, b2_line, 2'd3);
                    check(1'b1, "line stored piece by piece");
                    for (b2_i = 0; b2_i < LINE / 8; b2_i = b2_i + 1) begin
                        ld(b2_i % 2, b2_line + 8 * b2_i, 2'd3);
                        expect_last(ref_read(b2_line + 8 * b2_i, 2'd3), 2'd3, "dword of the stored line");
                    end
                    if (cur_p4 != 0) begin
                        quiesce(0);
                        pulse_and_wait(1'b0);
                        check(mem_line(b2_line) == ref_line(b2_line), "clean wrote the stored line to memory");
                    end
                end
                8: begin
                    cold_start;
                    b2_line = cline(cur_p3, cur_p2);
                    warm_line(b2_line);
                    settle(SETTLE_N);
                    b2_addr = b2_line + 40;
                    send_when_free(0, K_LD, 1'b0, cur_p4[1:0], b2_addr, 0, OP_ADD, b2_ent[0]);
                    repeat (cur_p1 + 1) tick;
                    send_when_free(ST_PORT, K_ST, 1'b0, cur_p4[1:0], b2_addr, pat64(cur_id, 8), OP_ADD, b2_ent[1]);
                    tick;
                    wait_entry(b2_ent[0]);
                    wait_entry(b2_ent[1]);
                    ld(1, b2_addr, cur_p4[1:0]);
                    expect_last(ref_read(b2_addr, cur_p4[1:0]), cur_p4[1:0], "the store after the load is kept");
                end
                default: begin
                    errors = errors + 1;
                    $display("ERROR: batch 2 has no scenario %0d", s);
                end
            endcase
        end
    endtask
