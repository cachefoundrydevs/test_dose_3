    integer b14_i, b14_n, b14_r0;
    integer b14_ent [0:15];
    reg [ADDR_WIDTH-1:0] b14_a;
    reg [WDW-1:0] b14_v;
    function [ADDR_WIDTH-1:0] nc_addr;
        input integer k;
        input integer b;
        input integer o;
        begin
            nc_addr = NC_BASE + (k % NC_LINES) * 256 + (b % NB) * 64 + o;
        end
    endfunction
    task scen_b14;
        input integer s;
        begin
            case (s)
                1: begin
                    b14_a = nc_addr(cur_id, cur_p3, cur_p2 * (1 << cur_p1));
                    mark_axi;
                    ld_nc(cur_p4, b14_a, cur_p1[1:0]);
                    expect_last(ref_read(b14_a, cur_p1[1:0]), cur_p1[1:0], "NC load data");
                    check(axi_read_count == mark_reads + 1, "one AXI read for the NC load");
                    ld_nc(cur_p4, b14_a, cur_p1[1:0]);
                    expect_last(ref_read(b14_a, cur_p1[1:0]), cur_p1[1:0], "second NC load data");
                    check(axi_read_count == mark_reads + 2, "the second NC load reads memory again (not cached)");
                end
                2: begin
                    b14_a = nc_addr(cur_id, cur_p3, cur_p2 * (1 << cur_p1));
                    b14_v = pat64(cur_id, 1);
                    st_nc(b14_a, cur_p1[1:0], b14_v);
                    ld_nc(0, b14_a, cur_p1[1:0]);
                    expect_last(b14_v, cur_p1[1:0], "NC load returns the NC store");
                    for (b14_i = 0; b14_i < (1 << cur_p1); b14_i = b14_i + 1)
                        check(u_mem.mem[b14_a[MEM_BITS-1:0] + b14_i] === ref_mem[b14_a[MEM_BITS-1:0] + b14_i], "memory byte holds the NC store");
                end
                3: begin
                    b14_a = nc_addr(cur_id, cur_p2, 8);
                    for (b14_i = 0; b14_i < cur_p1; b14_i = b14_i + 1) begin
                        st_nc(b14_a, 2'd3, pat64(cur_id, b14_i));
                        ld_nc(b14_i % 2, b14_a, 2'd3);
                        expect_last(pat64(cur_id, b14_i), 2'd3, "NC load sees the NC store before it");
                    end
                end
                4: begin
                    for (b14_i = 0; b14_i < cur_p1; b14_i = b14_i + 1) begin
                        send_when_free(b14_i % 2, K_LD, 1'b1, 2'd3, nc_addr(cur_id, cur_p2, 8 * (b14_i % 8)), 0, OP_ADD, b14_ent[b14_i]);
                        if (b14_i % 2 == 1) tick;
                    end
                    tick;
                    for (b14_i = 0; b14_i < cur_p1; b14_i = b14_i + 1) wait_entry(b14_ent[b14_i]);
                end
                5: begin
                    for (b14_i = 0; b14_i < 8 / (1 << cur_p1); b14_i = b14_i + 1) begin
                        b14_a = nc_addr(cur_id, cur_p2, 16 + b14_i * (1 << cur_p1));
                        st_nc(b14_a, cur_p1[1:0], pat64(cur_id, b14_i));
                    end
                    for (b14_i = 0; b14_i < 8 / (1 << cur_p1); b14_i = b14_i + 1) begin
                        b14_a = nc_addr(cur_id, cur_p2, 16 + b14_i * (1 << cur_p1));
                        ld_nc(b14_i % 2, b14_a, cur_p1[1:0]);
                        expect_last(pat64(cur_id, b14_i), cur_p1[1:0], "NC piece");
                    end
                    ld_nc(0, nc_addr(cur_id, cur_p2, 16), 2'd3);
                end
                6: begin
                    b14_a = sline(1, cur_p1);
                    warm_line(b14_a);
                    settle(SETTLE_N);
                    for (b14_i = 0; b14_i < cur_p2; b14_i = b14_i + 1) begin
                        ld_nc(1, nc_addr(cur_id, cur_p1, 8 * b14_i), 2'd3);
                        settle(4);
                        ld(0, b14_a + 8 * b14_i, 2'd3);
                        check(last_lat <= LAT1_LIMIT, "cached hit between NC accesses");
                    end
                end
                7: begin
                    b14_a = nc_addr(cur_id, cur_p1, 8 + cur_p3 * (1 << cur_p2));
                    st_nc(b14_a, cur_p2[1:0], pat64(cur_id, 7));
                    for (b14_i = 0; b14_i < 16; b14_i = b14_i + 1)
                        check(u_mem.mem[(b14_a[MEM_BITS-1:0] & ~20'hF) + b14_i] === ref_mem[(b14_a[MEM_BITS-1:0] & ~20'hF) + b14_i], "memory byte next to an NC store");
                end
                8: begin
                    for (b14_i = 0; b14_i < NB; b14_i = b14_i + 1) begin
                        b14_a = nc_addr(cur_p1 + b14_i, b14_i, 24);
                        st_nc(b14_a, 2'd3, pat64(cur_id, b14_i));
                    end
                    for (b14_i = 0; b14_i < NB; b14_i = b14_i + 1) begin
                        b14_a = nc_addr(cur_p1 + b14_i, b14_i, 24);
                        ld_nc(b14_i % 2, b14_a, 2'd3);
                        expect_last(pat64(cur_id, b14_i), 2'd3, "NC data of bank");
                    end
                end
                9: begin
                    b14_a = sline(2, cur_p1);
                    warm_line(b14_a);
                    settle(SETTLE_N);
                    ld(0, b14_a, 2'd3);
                    b14_n = last_lat;
                    ld_nc(0, nc_addr(cur_id, cur_p1, 0), 2'd3);
                    check(last_lat > b14_n, "an NC load takes longer than a hit");
                    check(last_lat > HIT_CYCLES, "an NC load is not a 4-cycle hit");
                end
                default: begin
                    errors = errors + 1;
                    $display("ERROR: batch 14 has no scenario %0d", s);
                end
            endcase
        end
    endtask
