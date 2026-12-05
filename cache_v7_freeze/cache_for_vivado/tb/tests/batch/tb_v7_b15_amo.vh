    integer b15_i, b15_n;
    reg [ADDR_WIDTH-1:0] b15_a;
    reg [WDW-1:0] b15_v;
    reg [WDW-1:0] b15_old;
    function [WDW-1:0] b15_class;
        input integer c;
        input integer salt;
        begin
            case (c)
                0: b15_class = 64'd0;
                1: b15_class = 64'hFFFF_FFFF_FFFF_FFFF;
                2: b15_class = 64'd1000 + salt;
                3: b15_class = 64'hFFFF_FFFF_FFFF_F000 + salt;
                4: b15_class = (salt % 2 == 0) ? 64'h7FFF_FFFF_7FFF_FFFF : 64'h8000_0000_8000_0000;
                default: b15_class = pat64(salt, 3);
            endcase
        end
    endfunction
    task scen_b15;
        input integer s;
        begin
            case (s)
                1: begin
                    clean_slate;
                    set_share_mode(2'd1);
                    b15_a = sline(cur_p3 % 8 + 1, cur_p6) + 8 * (cur_id % 8);
                    b15_old = b15_class(cur_p4, cur_id);
                    b15_v   = b15_class(cur_p3, cur_id + 1);
                    case (cur_p5)
                        0: outside_write(b15_a, b15_old);
                        1: begin outside_write(b15_a, b15_old); warm_line(b15_a); end
                        2: begin outside_write(b15_a, b15_old); set_share_mode(2'd2); warm_line(b15_a); set_share_mode(2'd1); end
                        default: begin st(b15_a, 2'd3, b15_old); end
                    endcase
                    settle(SETTLE_N);
                    amo(b15_a, cur_p2[1:0], cur_p1[3:0], b15_v);
                    ld(0, b15_a, 2'd3);
                    expect_last(ref_read(b15_a, 2'd3), 2'd3, "the dword after the AMO");
                end
                2: begin
                    clean_slate;
                    b15_a = sline(5, cur_p3) + 16;
                    st(b15_a, 2'd3, 64'd1);
                    for (b15_i = 0; b15_i < cur_p1; b15_i = b15_i + 1) begin
                        amo(b15_a, 2'd3, cur_p2[3:0], pat64(cur_id, b15_i) | 64'd1);
                        if (b15_i % 3 == 2) begin
                            ld(1, b15_a, 2'd3);
                            expect_last(ref_read(b15_a, 2'd3), 2'd3, "the counter between the AMOs");
                        end
                    end
                end
                3: begin
                    clean_slate;
                    b15_a = sline(6, cur_p3);
                    for (b15_i = 0; b15_i < LINE / (1 << cur_p2); b15_i = b15_i + 1) begin
                        amo(b15_a + b15_i * (1 << cur_p2), cur_p2[1:0], cur_p1[3:0], pat64(cur_id, b15_i));
                    end
                    for (b15_i = 0; b15_i < 8; b15_i = b15_i + 1) begin
                        ld(b15_i % 2, b15_a + 8 * b15_i, 2'd3);
                        expect_last(ref_read(b15_a + 8 * b15_i, 2'd3), 2'd3, "dword after the AMOs");
                    end
                end
                4: begin
                    clean_slate;
                    for (b15_i = 0; b15_i < 8; b15_i = b15_i + 1) begin
                        b15_a = sline(7, b15_i % NB) + 8 * (b15_i / NB);
                        amo(b15_a, cur_p2[1:0], cur_p1[3:0], pat64(cur_id, b15_i));
                        ld(b15_i % 2, b15_a, 2'd3);
                        expect_last(ref_read(b15_a, 2'd3), 2'd3, "dword after the AMO");
                    end
                end
                5: begin
                    clean_slate;
                    b15_a = sline(8, cur_p2) + 24;
                    st(b15_a, 2'd3, pat64(cur_id, 0));
                    amo(b15_a, 2'd3, cur_p1[3:0], pat64(cur_id, 1));
                    ld(0, b15_a, 2'd3);
                    expect_last(ref_read(b15_a, 2'd3), 2'd3, "load after store and AMO");
                    st(b15_a, 2'd3, pat64(cur_id, 2));
                    ld(1, b15_a, 2'd3);
                    expect_last(pat64(cur_id, 2), 2'd3, "load after the store behind the AMO");
                    amo(b15_a, 2'd3, cur_p1[3:0], pat64(cur_id, 3));
                    ld(0, b15_a, 2'd3);
                    expect_last(ref_read(b15_a, 2'd3), 2'd3, "load after the second AMO");
                end
                6: begin
                    clean_slate;
                    b15_a = sline(9, cur_p2) + 32;
                    st(b15_a, 2'd3, pat64(cur_id, 5));
                    amo(b15_a, 2'd2, cur_p1[3:0], pat64(cur_id, 6));
                    amo(b15_a + 4, 2'd2, cur_p1[3:0], pat64(cur_id, 7));
                    ld(0, b15_a, 2'd3);
                    expect_last(ref_read(b15_a, 2'd3), 2'd3, "both words after two 32-bit AMOs");
                end
                7: begin
                    clean_slate;
                    for (b15_i = 0; b15_i < cur_p1; b15_i = b15_i + 1) begin
                        b15_a = sline(b15_i, cur_p3) + 8;
                        amo(b15_a, 2'd3, cur_p2[3:0], pat64(cur_id, b15_i));
                    end
                    for (b15_i = 0; b15_i < cur_p1; b15_i = b15_i + 1) begin
                        ld(b15_i % 2, sline(b15_i, cur_p3) + 8, 2'd3);
                        expect_last(ref_read(sline(b15_i, cur_p3) + 8, 2'd3), 2'd3, "result of the AMO on a cold line");
                    end
                end
                default: begin
                    errors = errors + 1;
                    $display("ERROR: batch 15 has no scenario %0d", s);
                end
            endcase
        end
    endtask
