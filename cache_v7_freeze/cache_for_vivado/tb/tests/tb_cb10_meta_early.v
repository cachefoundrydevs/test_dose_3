`timescale 1ns/1ps
`default_nettype none
`include "l1d_meta_flops_cb10_old.v"
module tb_cb10_meta_early;
`ifdef META_SETS
    localparam SETS = `META_SETS;
`else
    localparam SETS = 64;
`endif
`ifdef TIE
    localparam TIE = `TIE;
`else
    localparam TIE = 1;
`endif
`ifdef NCYC
    localparam N_CYCLES = `NCYC;
`else
    localparam N_CYCLES = 100000;
`endif
`ifdef SEED
    localparam SEED0 = `SEED;
`else
    localparam SEED0 = 1;
`endif
    localparam WAYS    = 4;
    localparam INDEX_WIDTH = $clog2(SETS);
    localparam WAY_WIDTH   = $clog2(WAYS);
    localparam NB      = WAYS - 1;
    localparam OUT_W   = 2*WAYS + WAYS + NB + WAYS + WAYS + 1;
    reg clk = 1'b0;
    reg rst = 1'b1;
    always #1 clk = ~clk;
    reg  [INDEX_WIDTH-1:0] next_read_set = {INDEX_WIDTH{1'b0}};
    reg  [INDEX_WIDTH-1:0] read_set = {INDEX_WIDTH{1'b0}};
    reg  [INDEX_WIDTH-1:0] random_state_set = {INDEX_WIDTH{1'b0}};
    reg  [INDEX_WIDTH-1:0] random_plru_set = {INDEX_WIDTH{1'b0}};
    reg  [INDEX_WIDTH-1:0] random_pf_set = {INDEX_WIDTH{1'b0}};
    wire [INDEX_WIDTH-1:0] state_write_set = (TIE != 0) ? read_set : random_state_set;
    wire [INDEX_WIDTH-1:0] plru_write_set  = (TIE != 0) ? read_set : random_plru_set;
    wire [INDEX_WIDTH-1:0] pf_write_set    = (TIE != 0) ? read_set : random_pf_set;
    reg  [WAYS-1:0]    state_write_way_enable = {WAYS{1'b0}};
    reg  [2*WAYS-1:0]  state_write_way_value = {2*WAYS{1'b0}};
    reg  [WAYS-1:0]    plru_write_way_enable = {WAYS{1'b0}};
    reg  [WAYS*NB-1:0] plru_write_way_value = {WAYS*NB{1'b0}};
    reg  [WAYS-1:0]    pf_write_way_enable = {WAYS{1'b0}};
    reg                pf_write_value = 1'b0;
    always @(posedge clk) begin : parent_rule_proc
        if (!rst)
            read_set <= next_read_set;
    end
    wire [OUT_W-1:0] old_read;
    wire [OUT_W-1:0] early_read;
    wire [OUT_W-1:0] late_read;
    l1d_meta_flops_cb10_old #(.SETS(SETS), .WAYS(WAYS), .INDEX_WIDTH(INDEX_WIDTH), .WAY_WIDTH(WAY_WIDTH), .READ_ONEHOT(1),
                              .WRITE_ONEHOT(1), .PLRU_ONEHOT(1), .WRITE_BEHIND(1)) u_old (
        .clk (clk), .rst (rst), .read_set (read_set),
        .read_way_states_flat (old_read[OUT_W-1 -: 2*WAYS]), .read_way_valid (old_read[OUT_W-2*WAYS-1 -: WAYS]),
        .read_plru_bits (old_read[2*WAYS+1 +: NB]), .read_pf_bits (old_read[WAYS+1 +: WAYS]),
        .read_inv_first (old_read[1 +: WAYS]), .read_any_invalid (old_read[0]),
        .state_write_enable (|state_write_way_enable), .state_write_set (state_write_set), .state_write_way ({WAY_WIDTH{1'b0}}),
        .state_write_value (2'd0), .state_write_way_enable (state_write_way_enable),
        .state_write_way_value (state_write_way_value),
        .plru_write_enable (|plru_write_way_enable), .plru_write_set (plru_write_set), .plru_write_value ({NB{1'b0}}),
        .plru_write_way_enable (plru_write_way_enable), .plru_write_way_value (plru_write_way_value),
        .pf_write_enable (|pf_write_way_enable), .pf_write_set (pf_write_set), .pf_write_way ({WAY_WIDTH{1'b0}}),
        .pf_write_value (pf_write_value), .pf_write_way_enable (pf_write_way_enable)
    );
    l1d_meta_flops #(.SETS(SETS), .WAYS(WAYS), .INDEX_WIDTH(INDEX_WIDTH), .WAY_WIDTH(WAY_WIDTH), .READ_ONEHOT(1), .WRITE_ONEHOT(1),
                     .PLRU_ONEHOT(1), .WRITE_BEHIND(1), .READ_EARLY(1)) u_early (
        .clk (clk), .rst (rst), .read_set (read_set), .next_read_set (next_read_set),
        .read_way_states_flat (early_read[OUT_W-1 -: 2*WAYS]), .read_way_valid (early_read[OUT_W-2*WAYS-1 -: WAYS]),
        .read_plru_bits (early_read[2*WAYS+1 +: NB]), .read_pf_bits (early_read[WAYS+1 +: WAYS]),
        .read_first_invalid_onehot (early_read[1 +: WAYS]), .read_any_invalid (early_read[0]),
        .state_write_enable (|state_write_way_enable), .state_write_set (state_write_set), .state_write_way ({WAY_WIDTH{1'b0}}),
        .state_write_value (2'd0), .state_write_way_enable (state_write_way_enable),
        .state_write_way_value (state_write_way_value),
        .plru_write_enable (|plru_write_way_enable), .plru_write_set (plru_write_set), .plru_write_value ({NB{1'b0}}),
        .plru_write_way_enable (plru_write_way_enable), .plru_write_way_value (plru_write_way_value),
        .pf_write_enable (|pf_write_way_enable), .pf_write_set (pf_write_set), .pf_write_way ({WAY_WIDTH{1'b0}}),
        .pf_write_value (pf_write_value), .pf_write_way_enable (pf_write_way_enable)
    );
    l1d_meta_flops #(.SETS(SETS), .WAYS(WAYS), .INDEX_WIDTH(INDEX_WIDTH), .WAY_WIDTH(WAY_WIDTH), .READ_ONEHOT(1), .WRITE_ONEHOT(1),
                     .PLRU_ONEHOT(1), .WRITE_BEHIND(1)) u_late (
        .clk (clk), .rst (rst), .read_set (read_set), .next_read_set (next_read_set),
        .read_way_states_flat (late_read[OUT_W-1 -: 2*WAYS]), .read_way_valid (late_read[OUT_W-2*WAYS-1 -: WAYS]),
        .read_plru_bits (late_read[2*WAYS+1 +: NB]), .read_pf_bits (late_read[WAYS+1 +: WAYS]),
        .read_first_invalid_onehot (late_read[1 +: WAYS]), .read_any_invalid (late_read[0]),
        .state_write_enable (|state_write_way_enable), .state_write_set (state_write_set), .state_write_way ({WAY_WIDTH{1'b0}}),
        .state_write_value (2'd0), .state_write_way_enable (state_write_way_enable),
        .state_write_way_value (state_write_way_value),
        .plru_write_enable (|plru_write_way_enable), .plru_write_set (plru_write_set), .plru_write_value ({NB{1'b0}}),
        .plru_write_way_enable (plru_write_way_enable), .plru_write_way_value (plru_write_way_value),
        .pf_write_enable (|pf_write_way_enable), .pf_write_set (pf_write_set), .pf_write_way ({WAY_WIDTH{1'b0}}),
        .pf_write_value (pf_write_value), .pf_write_way_enable (pf_write_way_enable)
    );
    integer seed;
    integer cycle_count;
    integer compared_count;
    integer early_errors;
    integer late_errors;
    integer forward_hits;
    integer reset_edges;
    integer valid_reads;
    function [INDEX_WIDTH-1:0] pick_set;
        input unused;
        begin
            pick_set = (($random(seed) & 3) != 0) ? ($random(seed) & 3) : $random(seed);
        end
    endfunction
    initial begin : init_proc
        seed           = SEED0;
        cycle_count    = 0;
        compared_count = 0;
        early_errors   = 0;
        late_errors    = 0;
        forward_hits   = 0;
        reset_edges    = 0;
        valid_reads    = 0;
    end
    always @(negedge clk) begin : drive_check_proc
        cycle_count = cycle_count + 1;
        if (cycle_count > 3) begin
            compared_count = compared_count + 1;
            if (early_read !== old_read) begin
                early_errors = early_errors + 1;
                if (early_errors < 10)
                    $display("MISMATCH early: cycle %0d set %0d old %h early %h", cycle_count, read_set, old_read, early_read);
            end
            if (late_read !== old_read) begin
                late_errors = late_errors + 1;
                if (late_errors < 10)
                    $display("MISMATCH late: cycle %0d set %0d old %h late %h", cycle_count, read_set, old_read, late_read);
            end
            if (!rst && (u_old.pend_state_set == read_set) && (|u_old.pend_state_en))
                forward_hits = forward_hits + 1;
            if (rst)
                reset_edges = reset_edges + 1;
            if (|old_read[OUT_W-2*WAYS-1 -: WAYS])
                valid_reads = valid_reads + 1;
        end
        rst                    <= (cycle_count < 3) || (($random(seed) % 97) == 0);
        next_read_set          <= pick_set(1'b0);
        random_state_set       <= pick_set(1'b0);
        random_plru_set        <= pick_set(1'b0);
        random_pf_set          <= pick_set(1'b0);
        state_write_way_enable <= $random(seed);
        state_write_way_value  <= $random(seed);
        plru_write_way_value   <= $random(seed);
        pf_write_value         <= $random(seed);
        pf_write_way_enable    <= $random(seed);
        case ($random(seed) & 3)
            0:       plru_write_way_enable <= 4'b0001;
            1:       plru_write_way_enable <= 4'b0100;
            2:       plru_write_way_enable <= 4'b0000;
            default: plru_write_way_enable <= $random(seed);
        endcase
        if (cycle_count == N_CYCLES) begin
            if ((early_errors == 0) && (late_errors == 0) && (forward_hits > 0) && (reset_edges > 0) && (valid_reads > 0))
                $display("TEST PASSED tb_cb10_meta_early SETS=%0d TIE=%0d: %0d cycles compared (forward %0d, reset %0d, valid %0d)",
                         SETS, TIE, compared_count, forward_hits, reset_edges, valid_reads);
            else
                $display("TEST FAILED tb_cb10_meta_early SETS=%0d TIE=%0d: early %0d, late %0d mismatches; corners %0d %0d %0d",
                         SETS, TIE, early_errors, late_errors, forward_hits, reset_edges, valid_reads);
            $finish;
        end
    end
endmodule
`default_nettype wire
