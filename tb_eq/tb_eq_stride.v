// tb_eq_stride.v - 2g5 timing work: the changed l1d_pf3_stride against the unchanged one (l1d_pf3_stride_gold,
// made from the v7 file by renaming the module). Both get the same random training traffic (PC streams with
// strides, page changes, clears, enable toggles) and every output is compared in every cycle after reset.
// Prints TEST PASSED when no output differs and the stride table produced candidates (coverage check).
`timescale 1ns/1ps
`default_nettype none
module tb_eq_stride;
    localparam BANKS = 4, PC_WIDTH = 64, ADDR_WIDTH = 64, CYCLES = 8000;
    reg clk = 0, rst = 1, pf_enable = 1, clear = 0;
    reg [BANKS-1:0] train_valid = 0, train_no_train = 0, train_is_store = 0;
    reg [BANKS*PC_WIDTH-1:0] train_pc = 0;
    reg [BANKS*ADDR_WIDTH-1:0] train_addr = 0;
    // 2g5-5: the bank's train_triple_offset = 3 x page offset of each lane's train_addr (registered with it in the bank)
    wire [BANKS*14-1:0] train_triple_offset;
    genvar triple_lane;
    generate for (triple_lane = 0; triple_lane < BANKS; triple_lane = triple_lane + 1) begin : g_triple
        assign train_triple_offset[triple_lane*14 +: 14] = 14'd3 * {2'b00, train_addr[triple_lane*ADDR_WIDTH +: 12]};
    end endgenerate
    wire cv_n, cv_g, cu_n, cu_g;
    wire [BANKS:0] cvc_n, cvc_g;
    wire [ADDR_WIDTH-6-1:0] cl_n, cl_g;
    wire [BANKS-1:0] cb_n, cb_g;
    l1d_pf3_stride      u_new  (.clk(clk), .rst(rst), .pf_enable(pf_enable), .clear(clear), .train_valid(train_valid),
        .train_no_train(train_no_train), .train_is_store(train_is_store), .train_pc(train_pc), .train_addr(train_addr), .train_triple_offset(train_triple_offset),
        .candidate_valid(cv_n), .candidate_valid_copies(cvc_n), .candidate_line_addr(cl_n), .candidate_bank_onehot(cb_n), .candidate_unique(cu_n));
    l1d_pf3_stride_gold u_gold (.clk(clk), .rst(rst), .pf_enable(pf_enable), .clear(clear), .train_valid(train_valid),
        .train_no_train(train_no_train), .train_is_store(train_is_store), .train_pc(train_pc), .train_addr(train_addr),
        .candidate_valid(cv_g), .candidate_valid_copies(cvc_g), .candidate_line_addr(cl_g), .candidate_bank_onehot(cb_g), .candidate_unique(cu_g));
    always #1 clk = ~clk;
    // 12 PC streams: PC, next address, stride
    reg [63:0] pc_pool [0:11];
    reg [63:0] next_addr [0:11];
    reg signed [63:0] stride [0:11];
    integer cyc, lane, k, errors, cands, seed;
    initial begin
        seed = 7; errors = 0; cands = 0;
        if (!$value$plusargs("seed=%d", seed)) seed = 7;
        for (k = 0; k < 12; k = k + 1) begin
            pc_pool[k] = {$random(seed), $random(seed)} & 64'h0000_0000_00FF_FFFE;
            next_addr[k] = {$random(seed), $random(seed)} & 64'h00FF_FFFF_FFFF_FFC0;
            case (k % 6)
                0: stride[k] = 64; 1: stride[k] = 128; 2: stride[k] = -64; 3: stride[k] = 192; 4: stride[k] = 8; default: stride[k] = 0;
            endcase
        end
        repeat (4) @(posedge clk);
        #0.1 rst = 0;
        for (cyc = 0; cyc < CYCLES; cyc = cyc + 1) begin
            @(posedge clk); #0.1;
            clear = (($random(seed) & 1023) == 0);
            if (($random(seed) & 4095) == 0) pf_enable = ~pf_enable;
            if (!pf_enable && (($random(seed) & 63) == 0)) pf_enable = 1;
            for (lane = 0; lane < BANKS; lane = lane + 1) begin
                k = ($random(seed) & 32'h7fffffff) % 12;
                train_valid[lane] = (($random(seed) & 3) != 0);
                train_no_train[lane] = (($random(seed) & 15) == 0);
                train_is_store[lane] = (k >= 9) ^ (($random(seed) & 63) == 0);
                train_pc[lane*PC_WIDTH +: PC_WIDTH] = pc_pool[k];
                train_addr[lane*ADDR_WIDTH +: ADDR_WIDTH] = next_addr[k];
                if (train_valid[lane]) begin
                    next_addr[k] = next_addr[k] + stride[k];
                    if (($random(seed) & 255) == 0) next_addr[k] = {$random(seed), $random(seed)} & 64'h00FF_FFFF_FFFF_FFF8;
                    if (($random(seed) & 511) == 0) stride[k] = (($random(seed) & 15) - 8) * 64;
                end
            end
        end
        $display("cycles %0d, candidates %0d, mismatches %0d", CYCLES, cands, errors);
        if (errors == 0 && cands > 100) $display("TEST PASSED"); else $display("TEST FAILED");
        $finish;
    end
    always @(negedge clk) if (!rst) begin
        if (cv_g === 1'b1) cands = cands + 1;
        if ({cv_n, cvc_n, cl_n, cb_n, cu_n} !== {cv_g, cvc_g, cl_g, cb_g, cu_g}) begin
            errors = errors + 1;
            if (errors <= 10) $display("ERROR t=%0t new %b %b %h %b %b gold %b %b %h %b %b", $time, cv_n, cvc_n, cl_n, cb_n, cu_n, cv_g, cvc_g, cl_g, cb_g, cu_g);
        end
    end
endmodule
`default_nettype wire
