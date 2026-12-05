    integer b17_i, b17_n, b17_hit4, b17_hit6, b17_lat_sum;
    reg [ADDR_WIDTH-1:0] b17_a, b17_b;
    function [ADDR_WIDTH-1:0] b17_line;
        input integer base;
        input integer idx;
        input integer step;
        begin
            b17_line = (base * 4 + 1) * 4096 * 4 + (cur_id % 8) * 16384 + idx * step * 64;
        end
    endfunction
    task b17_stat;
        begin
            $display("  prefetch info: %0d loads, %0d answered in 4 cycles, %0d within 6, mean latency %0d", b17_n, b17_hit4, b17_hit6,
                     (b17_n != 0) ? b17_lat_sum / b17_n : 0);
        end
    endtask
    task scen_b17;
        input integer s;
        begin
            b17_hit4 = 0; b17_hit6 = 0; b17_lat_sum = 0;
            case (s)
                1, 2: begin
                    cold_start;
                    b17_n = cur_p1;
                    for (b17_i = 0; b17_i < b17_n; b17_i = b17_i + 1) begin
                        b17_a = (s == 1) ? b17_line(cur_p3, b17_i, cur_p2) : b17_line(cur_p3, b17_n - 1 - b17_i, cur_p2);
                        ld(0, b17_a + 8 * (b17_i % 8), 2'd3);
                        if (last_lat == 4) b17_hit4 = b17_hit4 + 1;
                        if (last_lat <= 6) b17_hit6 = b17_hit6 + 1;
                        b17_lat_sum = b17_lat_sum + last_lat;
                        repeat (6) tick;
                    end
                    b17_stat;
                end
                3: begin
                    cold_start;
                    b17_n = cur_p1;
                    for (b17_i = 0; b17_i < b17_n; b17_i = b17_i + 1) begin
                        ld(0, line_addr(1 + b17_i, cset, cur_p2) + 8, 2'd3);
                        repeat (6) tick;
                    end
                    for (b17_i = 0; b17_i < b17_n; b17_i = b17_i + 1) begin
                        ld(1, line_addr(1 + b17_i, cset, cur_p2) + 16, 2'd3);
                    end
                end
                4: begin
                    clean_slate;
                    b17_n = cur_p1;
                    for (b17_i = 0; b17_i < b17_n; b17_i = b17_i + 1) begin
                        ld(0, b17_line(0, b17_i, cur_p2) + 8, 2'd3);
                        repeat (4) tick;
                    end
                    for (b17_i = 0; b17_i < b17_n + 3; b17_i = b17_i + 1)
                        st(b17_line(0, b17_i, cur_p2) + 16, 2'd3, pat64(cur_id, b17_i));
                    quiesce(0);
                    pulse_and_wait(1'b0);
                    for (b17_i = 0; b17_i < b17_n + 3; b17_i = b17_i + 1) check(mem_ok(b17_line(0, b17_i, cur_p2)), "memory right after clean");
                end
                5: begin
                    clean_slate;
                    set_share_mode(2'd1);
                    b17_n = cur_p1;
                    for (b17_i = 0; b17_i < b17_n; b17_i = b17_i + 1) begin
                        ld(0, b17_line(1, b17_i, 1) + 8, 2'd3);
                        repeat (4) tick;
                    end
                    settle(SETTLE_N);
                    b17_a = b17_line(1, cur_p3 % b17_n, 1);
                    snoop_and_wait(b17_a, cur_p2 != 0, 1'b0);
                    check(!snoop_dirty, "a stream line is not dirty");
                    ld(1, b17_a + 8, 2'd3);
                    expect_last(ref_read(b17_a + 8, 2'd3), 2'd3, "data after the snoop");
                end
                6: begin
                    clean_slate;
                    b17_n = cur_p1;
                    b17_a = 32'h0004_0000 - cur_p2 * 64;
                    for (b17_i = 0; b17_i < b17_n; b17_i = b17_i + 1) begin
                        ld(0, b17_a + b17_i * 64 + 8, 2'd3);
                        repeat (4) tick;
                    end
                    for (b17_i = 0; b17_i < b17_n; b17_i = b17_i + 1) ld(1, b17_a + b17_i * 64 + 16, 2'd3);
                end
                7: begin
                    clean_slate;
                    b17_n = cur_p1;
                    for (b17_i = 0; b17_i < b17_n; b17_i = b17_i + 1) begin
                        ld(0, b17_line(2, b17_i, cur_p2) + 8, 2'd3);
                        repeat (4) tick;
                    end
                    st(b17_line(2, 0, cur_p2) + 32, 2'd3, pat64(cur_id, 1));
                    settle(SETTLE_N);
                    quiesce(0);
                    mark_axi;
                    pulse_and_wait(1'b1);
                    repeat (30) tick;
                    check(axi_write_count - mark_writes == 1, "flush wrote exactly the one changed line");
                    check(mem_ok(b17_line(2, 0, cur_p2)), "memory right");
                end
                8: begin
                    clean_slate;
                    b17_n = cur_p1;
                    for (b17_i = 0; b17_i < b17_n; b17_i = b17_i + 1) begin
                        ld(0, b17_line(3, b17_i, cur_p2) + 8, 2'd3);
                        ld(1, b17_line(4, b17_i, cur_p3) + 8, 2'd3);
                        repeat (3) tick;
                    end
                end
                9: begin
                    clean_slate;
                    b17_n = cur_p1;
                    for (b17_i = 0; b17_i < b17_n; b17_i = b17_i + 1) begin
                        ld(b17_i % 2, b17_line(5, b17_i, 1) + 8 * (b17_i % 8), 2'd3);
                        repeat (2) tick;
                    end
                end
                default: begin
                    errors = errors + 1;
                    $display("ERROR: batch 17 has no scenario %0d", s);
                end
            endcase
        end
    endtask
