`ifndef L1D_PF3_SMS_EXPAND_V
`define L1D_PF3_SMS_EXPAND_V
`default_nettype none
module l1d_pf3_sms_expand (
    input  wire                      clk,
    input  wire                      rst,
    input  wire                      pf_enable,
    input  wire                      load_valid,
    input  wire [44:0]   load_region,
    input  wire [4:0]          load_trigger_line,
    input  wire [4:0]          load_first_line,
    input  wire [3:0]             load_first_bank_onehot,
    input  wire [4:0]          load_second_line,
    input  wire [31:0]     load_rest_mask,
    input  wire                      offer_held,
    output wire                      candidate_valid,
    output wire [57:0]         candidate_line,
    output reg  [3:0]             candidate_bank,
    output wire                      candidate_valid_data,
    output wire [57:0]         candidate_line_scan,
    output wire [57:0]         candidate_line_direct,
    output wire                      candidate_pick_scan
);
    reg  [3:0]              slot_vld;
    reg  [179:0] slot_region;
    reg  [127:0]    slot_pend;
    reg  [127:0]    slot_above_trigger;
    reg  [127:0]    slot_next_onehot;
    wire [127:0]    after_next_pend;
    wire [127:0]    after_next_onehot;
    wire [3:0]              after_next_empty;
    reg  [3:0]              free_slot_onehot;
    reg                        free_slot_seen;
    reg  [31:0]       load_above_trigger;
    reg  [4:0]           bit_number;
    reg  [4:0]           scan_bit_number;
    wire [31:0]       first_line_onehot;
    wire [31:0]       second_line_onehot;
    reg                        direct_ok_q;
    wire                       direct_go;
    wire                       load_slot;
    reg  [3:0]              round_robin_mask_q;
    reg  [3:0]              scan_sel_q;
    reg                        scan_sel_vld_q;
    reg  [3:0]              scan_after_mask;
    reg  [3:0]              scan_search_base;
    reg  [3:0]              scan_pick_onehot;
    reg  [3:0]              scan_mask_next;
    reg                        scan_pick_seen;
    reg                        scan_slot_vld;
    reg  [44:0]    scan_region;
    reg  [31:0]       scan_next_onehot;
    reg  [4:0]           scan_line;
    wire                       offer_slot_free;
    wire                       scan_take;
    wire                       scan_ok;
    reg  [127:0]    pend_if_direct;
    reg  [127:0]    pend_if_no_direct;
    reg  [127:0]    next_if_direct;
    reg  [127:0]    next_if_no_direct;
    wire [127:0]    pend_picked;
    wire [127:0]    next_picked;
    reg                        scan_offer_q;
    wire [4:0]            scan_offer_copies;
    reg  [44:0]    scan_region_q;
    reg  [4:0]           scan_line_q;
    genvar search_slot_idx;
    generate
        for (search_slot_idx = 0; search_slot_idx < 4; search_slot_idx = search_slot_idx + 1) begin : g_slot_next_search
            wire [31:0] pend_above_trigger;
            wire [31:0] pend_below_trigger;
            wire [31:0] lowest_above;
            wire [31:0] second_lowest_above;
            wire [31:0] lowest_below;
            wire [31:0] second_lowest_below;
            wire                 any_above;
            wire                 two_above;
            wire                 any_below;
            wire                 two_below;
            assign pend_above_trigger = slot_pend[search_slot_idx*32 +: 32]
                                & slot_above_trigger[search_slot_idx*32 +: 32];
            assign pend_below_trigger = slot_pend[search_slot_idx*32 +: 32]
                                & ~slot_above_trigger[search_slot_idx*32 +: 32];
            l1d_pf3_ffs #(.WIDTH (32)) u_above_first_set (
                .in_bits (pend_above_trigger), .lowest_onehot (lowest_above), .second_lowest_onehot (second_lowest_above),
                .any_set (any_above), .two_or_more_set (two_above)
            );
            l1d_pf3_ffs #(.WIDTH (32)) u_below_first_set (
                .in_bits (pend_below_trigger), .lowest_onehot (lowest_below), .second_lowest_onehot (second_lowest_below),
                .any_set (any_below), .two_or_more_set (two_below)
            );
            assign after_next_pend[search_slot_idx*32 +: 32] =
                slot_pend[search_slot_idx*32 +: 32]
                & ~slot_next_onehot[search_slot_idx*32 +: 32];
            assign after_next_onehot[search_slot_idx*32 +: 32] =
                two_above ? second_lowest_above : (any_above ? lowest_below : second_lowest_below);
            assign after_next_empty[search_slot_idx] = ~(two_above | two_below
                                           | (any_above & any_below));
        end
    endgenerate
    assign direct_go = load_valid & direct_ok_q;
    assign first_line_onehot  = {{(32-1){1'b0}}, 1'b1} << load_first_line;
    assign second_line_onehot = {{(32-1){1'b0}}, 1'b1} << load_second_line;
    always @* begin : free_slot_proc
        integer slot_idx;
        integer bit_idx;
        free_slot_onehot  = {4{1'b0}};
        free_slot_seen = 1'b0;
        for (slot_idx = 0; slot_idx < 4; slot_idx = slot_idx + 1) begin
            if (!slot_vld[slot_idx] && !free_slot_seen) begin
                free_slot_onehot[slot_idx] = 1'b1;
                free_slot_seen          = 1'b1;
            end
        end
        for (bit_idx = 0; bit_idx < 32; bit_idx = bit_idx + 1) begin
            bit_number         = bit_idx[4:0];
            load_above_trigger[bit_idx] = (bit_number > load_trigger_line);
        end
    end
    assign load_slot = load_valid & pf_enable
                       & ((|load_rest_mask) | ~direct_ok_q);
    always @* begin : scan_pick_proc
        integer slot_idx;
        scan_after_mask = slot_vld & round_robin_mask_q;
        scan_search_base = (|scan_after_mask) ? scan_after_mask : slot_vld;
        scan_pick_onehot  = {4{1'b0}};
        scan_pick_seen = 1'b0;
        for (slot_idx = 0; slot_idx < 4; slot_idx = slot_idx + 1) begin
            if (scan_search_base[slot_idx] && !scan_pick_seen) begin
                scan_pick_onehot[slot_idx] = 1'b1;
                scan_pick_seen          = 1'b1;
            end
        end
        scan_mask_next = {4{1'b0}};
        scan_pick_seen  = 1'b0;
        for (slot_idx = 0; slot_idx < 4; slot_idx = slot_idx + 1) begin
            scan_mask_next[slot_idx] = scan_pick_seen;
            scan_pick_seen            = scan_pick_seen | scan_pick_onehot[slot_idx];
        end
    end
    always @* begin : scan_read_proc
        integer slot_idx;
        integer bit_idx;
        scan_slot_vld    = 1'b0;
        scan_region = {45{1'b0}};
        scan_next_onehot   = {32{1'b0}};
        for (slot_idx = 0; slot_idx < 4; slot_idx = slot_idx + 1) begin
            scan_slot_vld    = scan_slot_vld | (slot_vld[slot_idx] & scan_sel_q[slot_idx]);
            scan_region = scan_region | ({45{scan_sel_q[slot_idx]}}
                        & slot_region[slot_idx*45 +: 45]);
            scan_next_onehot   = scan_next_onehot | ({32{scan_sel_q[slot_idx]}}
                        & slot_next_onehot[slot_idx*32 +: 32]);
        end
        scan_line = {5{1'b0}};
        for (bit_idx = 0; bit_idx < 32; bit_idx = bit_idx + 1) begin
            scan_bit_number = bit_idx[4:0];
            scan_line  = scan_line | ({5{scan_next_onehot[bit_idx]}} & scan_bit_number);
        end
    end
    assign offer_slot_free = ~candidate_valid & ~offer_held;
    assign scan_ok   = scan_sel_vld_q & scan_slot_vld & ~scan_offer_q & ~offer_held & pf_enable;
    assign scan_take = scan_ok & ~direct_go;
    assign candidate_valid    = scan_offer_copies[0] | direct_go;
    assign candidate_valid_data = scan_offer_copies[3] | direct_go;
    assign candidate_line  = scan_offer_copies[1] ? {{8{1'b0}}, scan_region_q, scan_line_q}
                                 : {{8{1'b0}}, load_region, load_first_line};
    assign candidate_line_scan   = {{8{1'b0}}, scan_region_q, scan_line_q};
    assign candidate_line_direct = {{8{1'b0}}, load_region, load_first_line};
    assign candidate_pick_scan   = scan_offer_copies[4];
    always @* begin : candidate_bank_proc
        integer bank_idx;
        for (bank_idx = 0; bank_idx < 4; bank_idx = bank_idx + 1) begin
            candidate_bank[bank_idx] = scan_offer_copies[2]
                ? (scan_line_q[1:0] == bank_idx[1:0])
                : load_first_bank_onehot[bank_idx];
        end
    end
    always @* begin : slot_next_proc
        integer slot_idx;
        for (slot_idx = 0; slot_idx < 4; slot_idx = slot_idx + 1) begin
            if (!slot_vld[slot_idx]) begin
                pend_if_direct[slot_idx*32 +: 32] = load_rest_mask;
                next_if_direct[slot_idx*32 +: 32] = second_line_onehot;
                pend_if_no_direct[slot_idx*32 +: 32] = load_rest_mask | first_line_onehot;
                next_if_no_direct[slot_idx*32 +: 32] = first_line_onehot;
            end
            else begin
                pend_if_direct[slot_idx*32 +: 32] =
                    slot_pend[slot_idx*32 +: 32];
                next_if_direct[slot_idx*32 +: 32] =
                    slot_next_onehot[slot_idx*32 +: 32];
                if (scan_ok && scan_sel_q[slot_idx]) begin
                    pend_if_no_direct[slot_idx*32 +: 32] =
                        after_next_pend[slot_idx*32 +: 32];
                    next_if_no_direct[slot_idx*32 +: 32] =
                        after_next_onehot[slot_idx*32 +: 32];
                end
                else begin
                    pend_if_no_direct[slot_idx*32 +: 32] =
                        slot_pend[slot_idx*32 +: 32];
                    next_if_no_direct[slot_idx*32 +: 32] =
                        slot_next_onehot[slot_idx*32 +: 32];
                end
            end
        end
    end
    genvar mux_slot_idx;
    generate
        for (mux_slot_idx = 0; mux_slot_idx < 4; mux_slot_idx = mux_slot_idx + 1) begin : g_direct_go_mux
            l1d_pf3_mux2 #(.WIDTH (32)) u_pend_mux (
                .sel (direct_go),
                .value_if_sel (pend_if_direct[mux_slot_idx*32 +: 32]),
                .value_if_not_sel (pend_if_no_direct[mux_slot_idx*32 +: 32]),
                .selected_value (pend_picked[mux_slot_idx*32 +: 32])
            );
            l1d_pf3_mux2 #(.WIDTH (32)) u_next_mux (
                .sel (direct_go),
                .value_if_sel (next_if_direct[mux_slot_idx*32 +: 32]),
                .value_if_not_sel (next_if_no_direct[mux_slot_idx*32 +: 32]),
                .selected_value (next_picked[mux_slot_idx*32 +: 32])
            );
        end
    endgenerate
    l1d_pf3_rep #(.WIDTH(5), .HAS_RESET(1), .HAS_LOAD_EN(0)) u_scan_offer_reg (
        .clk (clk),
        .rst (rst | ~pf_enable),
        .load_en  (1'b1),
        .stage_value   ({5{scan_take}}),
        .copy_q   (scan_offer_copies)
    );
    always @(posedge clk) begin : slot_state_proc
        integer slot_idx;
        if (rst || !pf_enable) begin
            slot_vld    <= {4{1'b0}};
            scan_sel_vld_q   <= 1'b0;
            scan_sel_q       <= {4{1'b0}};
            round_robin_mask_q   <= {4{1'b1}};
            scan_offer_q    <= 1'b0;
            direct_ok_q <= 1'b0;
        end
        else begin
            for (slot_idx = 0; slot_idx < 4; slot_idx = slot_idx + 1) begin
                if (load_slot && free_slot_onehot[slot_idx]) begin
                    slot_vld[slot_idx] <= 1'b1;
                end
            end
            for (slot_idx = 0; slot_idx < 4; slot_idx = slot_idx + 1) begin
                if (scan_take && scan_sel_q[slot_idx] && after_next_empty[slot_idx]) begin
                    slot_vld[slot_idx] <= 1'b0;
                end
            end
            if (!scan_sel_vld_q || scan_take) begin
                scan_sel_vld_q <= |slot_vld;
                scan_sel_q     <= scan_pick_onehot;
                if (|slot_vld) begin
                    round_robin_mask_q <= scan_mask_next;
                end
            end
            scan_offer_q    <= scan_take;
            direct_ok_q <= offer_slot_free & ~scan_sel_vld_q;
        end
        scan_region_q <= scan_region;
        scan_line_q   <= scan_line;
        for (slot_idx = 0; slot_idx < 4; slot_idx = slot_idx + 1) begin
            if (!slot_vld[slot_idx]) begin
                slot_region[slot_idx*45 +: 45] <= load_region;
                slot_above_trigger[slot_idx*32 +: 32]         <= load_above_trigger;
            end
        end
        slot_pend <= pend_picked;
        slot_next_onehot <= next_picked;
    end
endmodule
`default_nettype wire
`endif
