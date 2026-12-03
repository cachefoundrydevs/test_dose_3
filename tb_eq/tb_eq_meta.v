// tb_eq_meta.v - 2g5 timing work: l1d_meta_flops WRITE_BEHIND = 3 (early read, new) against WRITE_BEHIND = 1 (the v7 file,
// renamed l1d_meta_flops_gold). As in the bank: read_set(t+1) = read_set_next(t) outside reset, read_set holds in reset
// (s1_line_addr is not loaded in reset). Random per-way writes to a few sets (many same-set hits), random resets. Every
// output compared in every cycle.
`timescale 1ns/1ps
`default_nettype none
module tb_eq_meta;
    localparam SETS = 64, WAYS = 4, IW = 6, CYCLES = 300000;
    reg clk = 0, rst = 1;
    always #1 clk = ~clk;
    reg [IW-1:0] read_set = 0, read_set_next = 0, wset = 0;
    reg [WAYS-1:0] st_en = 0, plru_en = 0, pf_en = 0;
    reg [2*WAYS-1:0] st_val = 0;
    reg [WAYS*3-1:0] plru_val = 0;
    reg pf_val = 0;
    wire [2*WAYS-1:0] s_n, s_g; wire [WAYS-1:0] v_n, v_g, pf_n, pf_g, fi_n, fi_g; wire [2:0] p_n, p_g; wire ai_n, ai_g;
    l1d_meta_flops #(.SETS(SETS), .WAYS(WAYS), .READ_ONEHOT(1), .WRITE_ONEHOT(1), .PLRU_ONEHOT(1), .WRITE_BEHIND(3)) u_new (
        .clk(clk), .rst(rst), .read_set(read_set), .read_set_next(read_set_next),
        .read_way_states_flat(s_n), .read_way_valid(v_n), .read_plru_bits(p_n), .read_pf_bits(pf_n), .read_first_invalid_onehot(fi_n), .read_any_invalid(ai_n),
        .state_write_enable(|st_en), .state_write_set(wset), .state_write_way(2'd0), .state_write_value(2'd0), .state_write_way_enable(st_en), .state_write_way_value(st_val),
        .plru_write_enable(|plru_en), .plru_write_set(wset), .plru_write_value(3'd0), .plru_write_way_enable(plru_en), .plru_write_way_value(plru_val),
        .pf_write_enable(|pf_en), .pf_write_set(wset), .pf_write_way(2'd0), .pf_write_value(pf_val), .pf_write_way_enable(pf_en));
    l1d_meta_flops_gold #(.SETS(SETS), .WAYS(WAYS), .READ_ONEHOT(1), .WRITE_ONEHOT(1), .PLRU_ONEHOT(1), .WRITE_BEHIND(1)) u_gold (
        .clk(clk), .rst(rst), .read_set(read_set),
        .read_way_states_flat(s_g), .read_way_valid(v_g), .read_plru_bits(p_g), .read_pf_bits(pf_g), .read_first_invalid_onehot(fi_g), .read_any_invalid(ai_g),
        .state_write_enable(|st_en), .state_write_set(wset), .state_write_way(2'd0), .state_write_value(2'd0), .state_write_way_enable(st_en), .state_write_way_value(st_val),
        .plru_write_enable(|plru_en), .plru_write_set(wset), .plru_write_value(3'd0), .plru_write_way_enable(plru_en), .plru_write_way_value(plru_val),
        .pf_write_enable(|pf_en), .pf_write_set(wset), .pf_write_way(2'd0), .pf_write_value(pf_val), .pf_write_way_enable(pf_en));
    integer seed, cyc, errors, hits;
    initial begin
        errors = 0; hits = 0;
        if (!$value$plusargs("seed=%d", seed)) seed = 5;
        repeat (3) @(posedge clk);
        for (cyc = 0; cyc < CYCLES; cyc = cyc + 1) begin
            @(posedge clk);
            // the bank: s1 set follows the R set except in reset (s1 registers hold)
            if (!rst) read_set = read_set_next;
            #0.1;
            rst = (($random(seed) & 4095) == 0) || (cyc < 2);
            read_set_next = ($random(seed) & 1) ? read_set : (($random(seed) & 7) | ((($random(seed) & 3) == 0) ? ($random(seed) & 63) : 0));
            wset = ($random(seed) & 1) ? read_set : read_set_next;      // the writer is S1 (read_set), sometimes another set
            if (($random(seed) & 7) == 0) wset = $random(seed) & 7;
            st_en = $random(seed); st_en = (($random(seed) & 1) ? st_en : 0);
            st_val = $random(seed);
            plru_en = 1 << ($random(seed) & 3); plru_en = (($random(seed) & 1) ? plru_en : 0);
            plru_val = $random(seed);
            pf_en = $random(seed); pf_en = (($random(seed) & 3) == 0) ? pf_en : 0;
            pf_val = $random(seed);
        end
        $display("cycles %0d, mismatches %0d, valid reads %0d", CYCLES, errors, hits);
        if (errors == 0 && hits > 1000) $display("TEST PASSED"); else $display("TEST FAILED");
        $finish;
    end
    always @(negedge clk) begin
        if (|v_g) hits = hits + 1;
        if ({s_n, v_n, p_n, pf_n, fi_n, ai_n} !== {s_g, v_g, p_g, pf_g, fi_g, ai_g}) begin
            errors = errors + 1;
            if (errors <= 10) $display("ERROR t=%0t rst=%b set=%0d new %h %h %h %h gold %h %h %h %h", $time, rst, read_set, s_n, v_n, p_n, pf_n, s_g, v_g, p_g, pf_g);
        end
    end
endmodule
`default_nettype wire
