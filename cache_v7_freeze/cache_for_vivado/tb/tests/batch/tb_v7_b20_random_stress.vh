    integer b20_i, b20_k, b20_n, b20_line, b20_kind, b20_size, b20_pt, b20_gap;
    integer b20_ent [0:63];
    integer b20_slot, b20_amo_size;
    reg [ADDR_WIDTH-1:0] b20_amo_a;
    reg [31:0] b20_srnd;
    reg [ADDR_WIDTH-1:0] b20_a;
    reg [WDW-1:0] b20_v;
    function [ADDR_WIDTH-1:0] b20_pool_line;
        input integer k;
        input integer banks;
        begin
            b20_pool_line = line_addr(spread_tag(k / banks), (cset + (k / (banks * 20))) % SETS, k % banks);
        end
    endfunction
    task scen_b20;
        input integer s;
        begin
            clean_slate;
            set_share_mode(2'd1);
            rnd_state = 32'h2468_ACE1 + cur_p1 * 2531 + cur_id * 17;
            b20_srnd  = 32'h1357_9BDF + cur_p1 * 4093 + cur_id * 29;
            bp_pct = cur_p5;
            fork
                begin : traffic_thread
                    for (b20_i = 0; b20_i < cur_p2; b20_i = b20_i + 1) begin
                        rnd_step;
                        b20_line = (rnd_state >> 8) % cur_p3;
                        rnd_step;
                        b20_kind = (rnd_state >> 10) % 16;
                        b20_size = (rnd_state >> 20) % 4;
                        rnd_step;
                        b20_a = b20_pool_line(b20_line, cur_p6) + 8 * ((rnd_state >> 9) % 8);
                        b20_a = b20_a + (((rnd_state >> 20) & 7) & ~((1 << b20_size) - 1));
                        b20_v = {rnd_state, rnd_state ^ 32'h5A5A_1234};
                        b20_gap = (rnd_state >> 4) % 3;
                        if (b20_kind < 6) begin
                            send_when_free(b20_i % 2, K_LD, 1'b0, b20_size[1:0], b20_a, 0, OP_ADD, b20_ent[b20_i % 64]);
                        end else if (b20_kind < 11) begin
                            send_when_free(ST_PORT, K_ST, 1'b0, b20_size[1:0], b20_a, b20_v, OP_ADD, b20_ent[b20_i % 64]);
                        end else if (b20_kind == 11 && cur_p4 >= 1) begin
                            b20_amo_size = (b20_size < 2) ? 2 : b20_size;
                            b20_amo_a    = b20_a & ~((1 << b20_amo_size) - 1);
                            send_when_free(ST_PORT, K_AMO, 1'b0, b20_amo_size[1:0], b20_amo_a, b20_v, ((rnd_state >> 14) % 9), b20_ent[b20_i % 64]);
                        end else if (b20_kind == 12 && cur_p4 >= 2) begin
                            tick;
                            wait_drained(0);
                            b20_amo_a = b20_a & ~64'd7;
                            lr(0, b20_amo_a, 2'd3);
                            sc(b20_amo_a, 2'd3, b20_v);
                        end else if (b20_kind == 13 && cur_p4 >= 3) begin
                            if (b20_i % 2 == 0) send_when_free(0, K_LD, 1'b1, b20_size[1:0], NC_BASE + ((b20_a & 64'h3FF) & ~((1 << b20_size) - 1)), 0, OP_ADD, b20_ent[b20_i % 64]);
                            else send_when_free(ST_PORT, K_ST, 1'b1, b20_size[1:0], NC_BASE + ((b20_a & 64'h3FF) & ~((1 << b20_size) - 1)), b20_v, OP_ADD, b20_ent[b20_i % 64]);
                        end else if (b20_kind == 14 && cur_p4 >= 5 && ((rnd_state >> 24) % 8) == 0) begin
                            tick;
                            wait_drained(0);
                            pulse_and_wait(((rnd_state >> 28) & 1) != 0);
                        end else begin
                            send_when_free(b20_i % 2, K_LD, 1'b0, b20_size[1:0], b20_a, 0, OP_ADD, b20_ent[b20_i % 64]);
                        end
                        repeat (b20_gap + 1) tick;
                    end
                    bp_pct = 0;
                    read_enable = {PORTS{1'b1}};
                    wait_drained(0);
                end
                begin : snoop_thread
                    if (cur_p4 >= 4) begin
                        for (b20_k = 0; b20_k < cur_p2 / 8; b20_k = b20_k + 1) begin
                            b20_srnd = lcg_next(b20_srnd);
                            repeat ((b20_srnd >> 6) % 24) @(negedge clk);
                            b20_srnd = lcg_next(b20_srnd);
                            snoop_and_wait(b20_pool_line((b20_srnd >> 8) % cur_p3, cur_p6), ((b20_srnd >> 20) & 1) != 0, 1'b0);
                        end
                    end
                end
            join
            read_enable = {PORTS{1'b1}};
            quiesce(0);
            pulse_and_wait(1'b1);
            for (b20_k = 0; b20_k < cur_p3; b20_k = b20_k + 1) check(mem_ok(b20_pool_line(b20_k, cur_p6)), "pool line in memory equals the reference after the final flush");
        end
    endtask
