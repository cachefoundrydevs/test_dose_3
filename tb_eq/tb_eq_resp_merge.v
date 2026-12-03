// tb_eq_resp_merge.v - 2g5 timing work: the changed l1d_resp_merge (+ l1d_fifo with data_write) against the unchanged
// pair (l1d_resp_merge_gold / l1d_fifo_gold, renamed v7 files). Random bank answers (sometimes beyond the credit), random
// LSU reads; every output compared in every cycle after reset. EXTRA_WIDTH 0 (scalar port) and 512 (VPU port).
`timescale 1ns/1ps
`default_nettype none
`include "l1d_defines.vh"
module tb_eq_resp_merge;
    localparam NB = `L1D_NUM_BANKS;
    localparam CYCLES = 200000;
    reg clk = 0, rst = 1;
    always #1 clk = ~clk;
    reg [NB-1:0] valid = 0;
    reg lsu_read = 0;
    reg [NB*(74+512)-1:0] packets = 0;
    integer seed, cyc, b, errors, outs;
    // scalar port (EXTRA_WIDTH 0)
    wire [NB*3-1:0] f0_n, f0_g, fn0_n, fn0_g;
    wire mv0_n, mv0_g;
    wire [73:0] mp0_n, mp0_g;
    l1d_resp_merge      #(.EXTRA_WIDTH(0)) u0_new  (.clk(clk), .rst(rst), .bank_response_valid(valid), .bank_response_packet(packets[NB*74-1:0]),
        .bank_response_fifo_free(f0_n), .bank_response_fifo_free_next(fn0_n), .merged_response_valid(mv0_n), .merged_response_packet(mp0_n), .lsu_read_enable(lsu_read));
    l1d_resp_merge_gold #(.EXTRA_WIDTH(0)) u0_gold (.clk(clk), .rst(rst), .bank_response_valid(valid), .bank_response_packet(packets[NB*74-1:0]),
        .bank_response_fifo_free(f0_g), .bank_response_fifo_free_next(fn0_g), .merged_response_valid(mv0_g), .merged_response_packet(mp0_g), .lsu_read_enable(lsu_read));
    // VPU port (EXTRA_WIDTH 512)
    wire [NB*3-1:0] f1_n, f1_g, fn1_n, fn1_g;
    wire mv1_n, mv1_g;
    wire [74+512-1:0] mp1_n, mp1_g;
    l1d_resp_merge      #(.EXTRA_WIDTH(512)) u1_new  (.clk(clk), .rst(rst), .bank_response_valid(valid), .bank_response_packet(packets),
        .bank_response_fifo_free(f1_n), .bank_response_fifo_free_next(fn1_n), .merged_response_valid(mv1_n), .merged_response_packet(mp1_n), .lsu_read_enable(lsu_read));
    l1d_resp_merge_gold #(.EXTRA_WIDTH(512)) u1_gold (.clk(clk), .rst(rst), .bank_response_valid(valid), .bank_response_packet(packets),
        .bank_response_fifo_free(f1_g), .bank_response_fifo_free_next(fn1_g), .merged_response_valid(mv1_g), .merged_response_packet(mp1_g), .lsu_read_enable(lsu_read));
    initial begin
        errors = 0; outs = 0;
        if (!$value$plusargs("seed=%d", seed)) seed = 11;
        repeat (3) @(posedge clk);
        #0.1 rst = 0;
        for (cyc = 0; cyc < CYCLES; cyc = cyc + 1) begin
            @(posedge clk); #0.1;
            for (b = 0; b < NB; b = b + 1) valid[b] = (($random(seed) & 3) == 0) || ((cyc / 997) % 3 == 0 && ($random(seed) & 1));
            for (b = 0; b < NB*(74+512)/32 + 1; b = b + 1) packets = {packets, $random(seed)};
            lsu_read = ((cyc / 1500) % 2) ? (($random(seed) & 3) != 0) : (($random(seed) & 3) == 0);
        end
        $display("cycles %0d, outputs taken %0d, mismatches %0d", CYCLES, outs, errors);
        if (errors == 0 && outs > 1000) $display("TEST PASSED"); else $display("TEST FAILED");
        $finish;
    end
    always @(negedge clk) if (!rst) begin
        if (mv0_g && lsu_read) outs = outs + 1;
        if ({f0_n, fn0_n, mv0_n, mp0_n, f1_n, fn1_n, mv1_n, mp1_n} !== {f0_g, fn0_g, mv0_g, mp0_g, f1_g, fn1_g, mv1_g, mp1_g}) begin
            errors = errors + 1;
            if (errors <= 10) $display("ERROR t=%0t mismatch: scalar %b/%b %h/%h vpu %b/%b", $time, mv0_n, mv0_g, mp0_n, mp0_g, mv1_n, mv1_g);
        end
    end
endmodule
`default_nettype wire
