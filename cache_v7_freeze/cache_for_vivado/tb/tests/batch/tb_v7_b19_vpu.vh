    integer b19_i, b19_n, b19_ve, b19_ve2;
    reg [ADDR_WIDTH-1:0] b19_a;
    reg [LINE*8-1:0] b19_data;
    integer b19_lat;
    function [LINE*8-1:0] b19_line_data;
        input integer salt;
        integer k;
        begin
            for (k = 0; k < 8; k = k + 1) b19_line_data[k*64 +: 64] = pat64(salt, k);
        end
    endfunction
    task scen_b19;
        input integer s;
        begin
            case (s)
                1: begin
                    clean_slate;
                    b19_a = sline(cur_p2, cur_p1);
                    vpu_send_and_wait(1'b0, b19_a, {LINE*8{1'b0}}, b19_ve);
                    check(vpu_latency_of(b19_ve) > MISS_ABOVE, "cold vector load is a miss");
                end
                2: begin
                    clean_slate;
                    b19_a = sline(cur_p2, cur_p1);
                    vpu_send_and_wait(1'b0, b19_a, {LINE*8{1'b0}}, b19_ve);
                    settle(SETTLE_N);
                    vpu_send_and_wait(1'b0, b19_a, {LINE*8{1'b0}}, b19_ve);
                    check(vpu_latency_of(b19_ve) <= LAT1_LIMIT, "vector load hit within 6 cycles");
                end
                3: begin
                    clean_slate;
                    b19_a = sline(cur_p2, cur_p1);
                    if (cur_p3 != 0) begin vpu_send_and_wait(1'b0, b19_a, {LINE*8{1'b0}}, b19_ve); settle(SETTLE_N); end
                    b19_data = b19_line_data(cur_id);
                    vpu_send_and_wait(1'b1, b19_a, b19_data, b19_ve);
                    if (cur_p3 != 0) check(vpu_latency_of(b19_ve) <= LAT1_LIMIT, "vector store hit within 6 cycles");
                    vpu_send_and_wait(1'b0, b19_a, {LINE*8{1'b0}}, b19_ve2);
                end
                4: begin
                    clean_slate;
                    b19_a = sline(cur_p2, cur_p1);
                    b19_data = b19_line_data(cur_id + 100);
                    vpu_send_and_wait(1'b1, b19_a, b19_data, b19_ve);
                    ld(0, b19_a + 8 * cur_p4, 2'd3);
                    expect_last(b19_data[cur_p4 * 64 +: 64], 2'd3, "scalar load sees the vector store");
                    st(b19_a + 8 * ((cur_p4 + 1) % 8), cur_p3[1:0], pat64(cur_id, 1));
                    vpu_send_and_wait(1'b0, b19_a, {LINE*8{1'b0}}, b19_ve2);
                end
                5: begin
                    clean_slate;
                    set_share_mode(2'd1);
                    b19_a = sline(cur_id % 8 + 1, cur_p1);
                    if (cur_p3 == 1) warm_line(b19_a);
                    if (cur_p3 == 2) begin set_share_mode(2'd2); warm_line(b19_a); set_share_mode(2'd1); end
                    settle(SETTLE_N);
                    b19_data = b19_line_data(cur_id + 200);
                    vpu_send_and_wait(1'b1, b19_a, b19_data, b19_ve);
                    snoop_expect(b19_a, cur_p2 != 0, 1'b1, 1'b1, "vector store makes the line dirty; the snoop returns it");
                    check(snoop_data == b19_data, "the snoop data is the vector-stored line");
                end
                6: begin
                    clean_slate;
                    for (b19_i = 0; b19_i < cur_p2; b19_i = b19_i + 1)
                        vpu_send_and_wait(1'b1, sline(b19_i + 1, (cur_p1 + b19_i) % NB), b19_line_data(cur_id * 8 + b19_i), b19_ve);
                    quiesce(0);
                    pulse_and_wait(1'b0);
                    for (b19_i = 0; b19_i < cur_p2; b19_i = b19_i + 1) check(mem_ok(sline(b19_i + 1, (cur_p1 + b19_i) % NB)), "memory holds the vector-stored line");
                end
                7: begin
                    clean_slate;
                    for (b19_i = 0; b19_i < cur_p1; b19_i = b19_i + 1) begin
                        b19_a = sline(b19_i % 3 + 1, cur_p2);
                        case (b19_i % 4)
                            0: vpu_send_and_wait(1'b1, b19_a, b19_line_data(cur_id * 32 + b19_i), b19_ve);
                            1: ld(0, b19_a + 8 * (b19_i % 8), 2'd3);
                            2: st(b19_a + 8 * (b19_i % 8), 2'd3, pat64(cur_id, b19_i));
                            default: vpu_send_and_wait(1'b0, b19_a, {LINE*8{1'b0}}, b19_ve);
                        endcase
                    end
                end
                8: begin
                    clean_slate;
                    for (b19_i = 0; b19_i < cur_p1; b19_i = b19_i + 1) vpu_send_and_wait(1'b1, sline(b19_i, cur_p2), b19_line_data(cur_id * 32 + b19_i), b19_ve);
                    for (b19_i = 0; b19_i < cur_p1; b19_i = b19_i + 1) vpu_send_and_wait(1'b0, sline(b19_i, cur_p2), {LINE*8{1'b0}}, b19_ve);
                    quiesce(0);
                    pulse_and_wait(1'b1);
                    for (b19_i = 0; b19_i < cur_p1; b19_i = b19_i + 1) check(mem_ok(sline(b19_i, cur_p2)), "memory right after the evictions and flush");
                end
                9: begin
                    clean_slate;
                    b19_a = sline(2, cur_p1);
                    for (b19_i = 0; b19_i < cur_p2; b19_i = b19_i + 1) st(b19_a + 8 * (b19_i * 2 + 1), b19_i % 4, pat64(cur_id, b19_i));
                    vpu_send_and_wait(1'b0, b19_a, {LINE*8{1'b0}}, b19_ve);
                end
                default: begin
                    errors = errors + 1;
                    $display("ERROR: batch 19 has no scenario %0d", s);
                end
            endcase
        end
    endtask
