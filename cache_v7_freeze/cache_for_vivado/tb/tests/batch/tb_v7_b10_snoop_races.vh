    reg [ADDR_WIDTH-1:0] b10_a;
    reg [ADDR_WIDTH-1:0] b10_v;
    reg [LINE*8-1:0] b10_old;
    reg [LINE*8-1:0] b10_new;
    reg [LINE*8-1:0] b10_old2;
    integer b10_i, b10_k, b10_ent [0:15];
    integer b10_act, b10_line;
    reg b10_pres, b10_dirt;
    task b10_snoop_later;
        input integer d;
        input [ADDR_WIDTH-1:0] a;
        input          inv;
        begin
            repeat (d) @(negedge clk);
            snoop_and_wait(a, inv, 1'b0);
        end
    endtask
    task b10_check_answer;
        input [8*80-1:0] what;
        begin
            if (snoop_dirty) begin
                check(snoop_data == b10_old || snoop_data == b10_new || snoop_data == b10_old2, what);
            end
        end
    endtask
    task scen_b10;
        input integer s;
        begin
            case (s)
                1: begin
                    clean_slate;
                    set_share_mode(2'd1);
                    b10_a = sline(cur_id % 5 + 1, cur_p3);
                    b8_make_state(b10_a, cur_p4, 3, 3);
                    settle(SETTLE_N);
                    b10_old = ref_line(b10_a);
                    b10_old2 = b10_old;
                    fork
                        begin
                            send_when_free(ST_PORT, K_ST, 1'b0, 2'd3, b10_a + 24, pat64(cur_id, 1), OP_ADD, b10_ent[0]);
                            tick;
                            wait_entry(b10_ent[0]);
                        end
                        begin
                            b10_snoop_later(cur_p1, b10_a, cur_p2 != 0);
                        end
                    join
                    b10_new = ref_line(b10_a);
                    b10_check_answer("snoop data is the old or the new line");
                    ld(0, b10_a + 24, 2'd3);
                    expect_last(pat64(cur_id, 1), 2'd3, "the store is not lost");
                end
                2: begin
                    clean_slate;
                    set_share_mode(2'd1);
                    b10_a = sline(cur_id % 5 + 1, cur_p3);
                    b10_old = ref_line(b10_a); b10_new = b10_old; b10_old2 = b10_old;
                    fork
                        begin
                            send_when_free(0, K_LD, 1'b0, 2'd3, b10_a + 8, 0, OP_ADD, b10_ent[0]);
                            tick;
                            wait_entry(b10_ent[0]);
                        end
                        begin
                            b10_snoop_later(cur_p1, b10_a, cur_p2 != 0);
                        end
                    join
                    check(!snoop_dirty, "a line that was never written is not dirty");
                    ld(1, b10_a + 16, 2'd3);
                    expect_last(ref_read(b10_a + 16, 2'd3), 2'd3, "the load after the race");
                end
                3: begin
                    clean_slate;
                    set_share_mode(2'd1);
                    b10_a = sline(0, cur_p3);
                    if (cur_p4 != 0) st(b10_a + 8, 2'd3, pat64(cur_id, 3)); else ld(0, b10_a + 8, 2'd3);
                    load_set_lines_b(WAYS - 1, cur_p3, 1);
                    settle(SETTLE_N);
                    b10_old = ref_line(b10_a); b10_new = b10_old; b10_old2 = b10_old;
                    fork
                        begin
                            send_when_free(1, K_LD, 1'b0, 2'd3, sline(WAYS, cur_p3) + 8, 0, OP_ADD, b10_ent[0]);
                            tick;
                            wait_entry(b10_ent[0]);
                        end
                        begin
                            b10_snoop_later(cur_p1, b10_a, cur_p2 != 0);
                        end
                    join
                    b10_check_answer("snoop of the line being evicted: data is the line");
                    ld(0, b10_a + 8, 2'd3);
                    expect_last(ref_read(b10_a + 8, 2'd3), 2'd3, "the evicted or snooped line reads back right");
                end
                4: begin
                    clean_slate;
                    set_share_mode(2'd1);
                    rnd_state = rnd_state + cur_p1 * 131;
                    b10_old = 0; b10_new = 0; b10_old2 = 0;
                    fork
                        begin : req_thread
                            for (b10_i = 0; b10_i < cur_p2; b10_i = b10_i + 1) begin
                                rnd_step;
                                b10_line = (rnd_state >> 10) % 3;
                                rnd_step;
                                b10_act = (rnd_state >> 12) % 4;
                                if (b10_act < 2) ld(b10_i % 2, sline(b10_line + 1, cur_p4) + 8 * (b10_i % 8), 2'd3);
                                else st(sline(b10_line + 1, cur_p4) + 8 * (b10_i % 8), 2'd3, pat64(cur_id, b10_i));
                            end
                        end
                        begin : snoop_thread
                            for (b10_k = 0; b10_k < cur_p3; b10_k = b10_k + 1) begin
                                rnd_step;
                                repeat ((rnd_state >> 8) % 12) @(negedge clk);
                                rnd_step;
                                snoop_and_wait(sline((rnd_state >> 9) % 3 + 1, cur_p4), ((rnd_state >> 20) & 1) != 0, 1'b0);
                            end
                        end
                    join
                    quiesce(0);
                    pulse_and_wait(1'b1);
                    for (b10_i = 1; b10_i <= 3; b10_i = b10_i + 1) check(mem_ok(sline(b10_i, cur_p4)), "memory right after the storm and a flush");
                end
                5: begin
                    clean_slate;
                    set_share_mode(2'd1);
                    for (b10_i = 0; b10_i < 4; b10_i = b10_i + 1) st(sline(b10_i + 1, cur_p3) + 8, 2'd3, pat64(cur_id, b10_i));
                    b10_a = sline(1, cur_p3);
                    fork
                        begin
                            pulse_and_wait(1'b0);
                        end
                        begin
                            b10_snoop_later(cur_p1, b10_a, cur_p2 != 0);
                        end
                    join
                    quiesce(0);
                    pulse_and_wait(1'b1);
                    for (b10_i = 0; b10_i < 4; b10_i = b10_i + 1) check(mem_ok(sline(b10_i + 1, cur_p3)), "memory right after clean raced with a snoop");
                end
                6: begin
                    clean_slate;
                    set_share_mode(2'd1);
                    b10_a = sline(2, cur_p3);
                    st(b10_a + 8, 2'd3, 64'd100);
                    b10_old = ref_line(b10_a); b10_old2 = b10_old;
                    fork
                        begin
                            send_when_free(ST_PORT, K_AMO, 1'b0, 2'd3, b10_a + 8, 64'd5, OP_ADD, b10_ent[0]);
                            tick;
                            wait_entry(b10_ent[0]);
                        end
                        begin
                            b10_snoop_later(cur_p1, b10_a, cur_p2 != 0);
                        end
                    join
                    b10_new = ref_line(b10_a);
                    check(got_d[b10_ent[0]] == 64'd100, "AMO returns the old value");
                    b10_check_answer("snoop data is the old or the new line");
                    ld(0, b10_a + 8, 2'd3);
                    expect_last(64'd105, 2'd3, "AMO result survives the snoop");
                end
                7: begin
                    clean_slate;
                    set_share_mode(2'd1);
                    b10_a = sline(1, cur_p3);
                    b8_make_state(b10_a, cur_p4, 3, 1);
                    settle(SETTLE_N);
                    b10_old = ref_line(b10_a); b10_new = b10_old; b10_old2 = b10_old;
                    fork
                        begin
                            for (b10_i = 0; b10_i < 6; b10_i = b10_i + 1) begin
                                send_when_free(b10_i % 2, K_LD, 1'b0, 2'd3, b10_a + 8 * b10_i, 0, OP_ADD, b10_ent[b10_i]);
                                tick;
                            end
                            for (b10_i = 0; b10_i < 6; b10_i = b10_i + 1) wait_entry(b10_ent[b10_i]);
                        end
                        begin
                            b10_snoop_later(cur_p1, b10_a, cur_p2 != 0);
                        end
                    join
                    b10_check_answer("snoop data is the line");
                end
                8: begin
                    clean_slate;
                    set_share_mode(2'd1);
                    b10_a = sline(3, cur_p3);
                    b10_old = ref_line(b10_a); b10_old2 = b10_old;
                    fork
                        begin
                            for (b10_i = 0; b10_i < cur_p1; b10_i = b10_i + 1) begin
                                send_when_free(ST_PORT, K_ST, 1'b0, 2'd3, b10_a + 8 * b10_i, pat64(cur_id, b10_i), OP_ADD, b10_ent[b10_i]);
                                tick;
                            end
                            for (b10_i = 0; b10_i < cur_p1; b10_i = b10_i + 1) wait_entry(b10_ent[b10_i]);
                        end
                        begin
                            b10_snoop_later(3, b10_a, cur_p2 != 0);
                        end
                    join
                    b10_new = ref_line(b10_a);
                    b10_check_answer("snoop data is a version of the line");
                    for (b10_i = 0; b10_i < cur_p1; b10_i = b10_i + 1) begin
                        ld(b10_i % 2, b10_a + 8 * b10_i, 2'd3);
                        expect_last(pat64(cur_id, b10_i), 2'd3, "all stores kept");
                    end
                end
                default: begin
                    errors = errors + 1;
                    $display("ERROR: batch 10 has no scenario %0d", s);
                end
            endcase
        end
    endtask
