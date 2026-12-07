`ifndef L1D_PF3_STREAM_V
`define L1D_PF3_STREAM_V
`default_nettype none
module l1d_pf3_stream #(
    parameter LEAD_DEPTH       = 4,
    parameter FRONT_TRAIN    = 0
) (
    input  wire                      clk,
    input  wire                      rst,
    input  wire                      pf_enable,
    input  wire [3:0]             train_valid,
    input  wire [3:0]             train_no_train,
    input  wire [255:0]      train_addr,
    input  wire [3:0]             train_is_store,
    input  wire [3:0]             train_miss,
    input  wire [3:0]             train_pf_hit,
    input  wire [3:0]             push_valid,
    input  wire [255:0]  push_addr,
    input  wire                      offer_held,
    output wire                      candidate_valid,
    output wire [4:0]               candidate_valid_data,
    output wire [57:0] candidate_line,
    output wire [57:0] candidate_line_scan,
    output wire [57:0] candidate_line_direct,
    output wire                      candidate_pick_scan,
    output reg  [3:0]             candidate_bank,
    output wire                      candidate_unique
);
    localparam [7:0] LEAD_DEPTH_WIDE = LEAD_DEPTH;
    localparam [5:0]  LEAD_DEPTH_LINE  = LEAD_DEPTH;
    reg  [3:0]            lane_pick_onehot;
    reg                      lower_lane_seen;
    reg  [47:0]      lane_page_tag;
    reg  [47:0]      push_page_tag;
    wire [3:0]                     push_valid_on;
    wire [23:0]      lane_line;
    wire [27:0]  lane_line_plus_one;
    reg  [23:0]      lane_target_up;
    reg  [23:0]      lane_target_down;
    reg  [7:0]        line_wide;
    reg  [7:0]        target_up_sum;
    reg  [5:0]         target_down_difference;
    reg                      event_picked;
    reg  [11:0]         pick_page_tag;
    reg  [43:0]    pick_page;
    reg  [5:0]         pick_line;
    reg  [5:0]         pick_target_up;
    reg  [5:0]         pick_target_down;
    wire [6:0]           pick_line_plus_one_sum;
    wire [6:0]           pick_line_plus_two_sum;
    reg                      pick_miss_or_pf_hit;
    reg                      pick_miss;
    reg                      pick_store;
    reg                      pick_same_tag;
    reg                      pick_same_line;
    reg                      pick_line_up;
    reg                      pick_line_down;
    reg                      event_vld_q;
    reg  [11:0]         event_tag_q;
    reg  [43:0]    event_page_q;
    reg  [5:0]         event_line_q;
    reg  [6:0]           event_line_plus_one_wide_q;
    reg  [5:0]         event_line_plus_one_q;
    reg  [5:0]         event_line_minus_one_q;
    reg  [5:0]         event_line_plus_two_q;
    reg  [5:0]         event_line_minus_two_q;
    reg                      event_line_is_last_q;
    reg                      event_line_is_first_q;
    reg  [5:0]         event_target_down_q;
    wire [135:0]     event_copy_word;
    wire [16:0]              offer_flags;
    wire [3:0]          candidate_valid_copies;
    wire [10:0]          offer_valid_copies;
    wire [3:0]          offer_slot_go_copies;
    reg                      event_miss_or_pf_hit_q;
    reg                      event_miss_q;
    reg                      event_store_q;
    reg  [15:0]            prev_card_mask_q;
    wire [15:0]            card_hit;
    wire [15:0]            card_pend;
    wire [79:0]       card_victim_class;
    wire [15:0]            card_direct_vld;
    wire [15:0]            card_direct_from_event;
    wire [15:0]            card_direct_step_up;
    wire [95:0]      card_direct_kept_line;
    wire [95:0]      card_kept_line_plus_one;
    wire [95:0]      card_kept_line_minus_one;
    wire [15:0]            card_direct_duplicate;
    wire [15:0]            card_direct_store;
    wire [15:0]            card_scan_go;
    wire [95:0]      card_scan_line;
    wire [95:0]      card_scan_line_plus_one;
    wire [95:0]      card_scan_line_minus_one;
    wire [15:0]            card_scan_duplicate;
    wire [703:0] card_page;
    wire [191:0]      card_tag;
    wire [15:0]            card_store;
    wire [15:0]            card_allocate;
    wire [15:0]            prev_wrote_card;
    wire                     any_card_hit;
    wire                     allocate_card;
    reg  [79:0]       class_card_mask;
    reg  [4:0]          lower_class_has_card;
    wire [79:0]       class_first_card;
    wire [4:0]          class_has_card;
    reg  [15:0]            victim_card_onehot;
    reg  [3:0]       recent_vld_q;
    reg  [47:0] recent_tag_q;
    reg  [23:0] recent_line_q;
    reg  [23:0] recent_line_plus_one_q;
    reg  [23:0] recent_line_minus_one_q;
    wire [3:0]       recent_tag_match;
    wire [3:0]       recent_is_event_plus_one;
    wire [3:0]       recent_is_event_minus_one;
    wire                      event_line_plus_one_duplicate;
    wire                      event_line_minus_one_duplicate;
    reg  [15:0]            round_robin_mask_q;
    reg  [15:0]            scan_sel_onehot_q;
    reg                      scan_sel_vld_q;
    reg  [15:0]            scan_after_mask;
    reg  [15:0]            scan_search_base;
    reg  [15:0]            scan_pick_onehot;
    reg  [15:0]            scan_mask_next;
    reg                      scan_pick_seen;
    wire                     offer_slot_free;
    wire                     scan_take;
    reg                      scan_go;
    reg  [5:0]         scan_line;
    reg                      scan_duplicate;
    reg  [43:0]    scan_page;
    reg  [11:0]         scan_tag;
    reg                      scan_store;
    reg  [5:0]         direct_line;
    wire                     direct_from_event;
    reg                      direct_step_up;
    reg  [5:0]         direct_kept_line;
    reg  [5:0]         direct_kept_plus_one;
    reg  [5:0]         direct_kept_minus_one;
    reg  [5:0]         scan_line_plus_one;
    reg  [5:0]         scan_line_minus_one;
    reg  [5:0]         direct_plus_one_event;
    reg  [5:0]         direct_minus_one_event;
    reg                      direct_from_event_q;
    reg  [5:0]         direct_plus_one_event_q;
    reg  [5:0]         direct_plus_one_kept_q;
    reg  [5:0]         direct_minus_one_event_q;
    reg  [5:0]         direct_minus_one_kept_q;
    reg  [5:0]         scan_line_plus_one_q;
    reg  [5:0]         scan_line_minus_one_q;
    reg                      direct_store;
    reg  [15:0]            direct_vld_q;
    reg  [15:0]            direct_duplicate_q;
    wire [15:0]            direct_offer;
    reg  [5:0]         direct_line_q;
    reg                      direct_store_q;
    reg  [11:0]         prev_tag_q;
    reg  [43:0]    prev_page_q;
    reg  [5:0]         prev_line_q;
    reg  [6:0]           prev_line_plus_one_wide_q;
    reg  [5:0]         prev_target_down_q;
    reg                      prev_store_q;
    reg                      scan_duplicate_q;
    wire                     scan_offer;
    wire                     scan_offer_copy;
    wire [4:0]          scan_go_copies;
    wire [16:0]              offer_flags_copy;
    reg  [5:0]         scan_line_q;
    reg  [43:0]    scan_page_q;
    reg  [11:0]         scan_tag_q;
    reg                      scan_store_q;
    wire [11:0]         offer_tag;
    wire [5:0]         offer_line;
    wire [5:0]         offer_line_plus_one;
    wire [5:0]         offer_line_minus_one;
    genvar train_lane_idx;
    generate
        for (train_lane_idx = 0; train_lane_idx < 4; train_lane_idx = train_lane_idx + 1) begin : g_lane_line
            assign lane_line[train_lane_idx*6 +: 6] =
                train_addr[train_lane_idx*64 + 6 +: 6];
            assign lane_line_plus_one[train_lane_idx*(6+1) +: 6+1] =
                {1'b0, train_addr[train_lane_idx*64 + 6 +: 6]}
                + {{6{1'b0}}, 1'b1};
        end
    endgenerate
    always @* begin : lane_tag_target_proc
        integer lane_idx;
        integer bit_idx;
        lane_page_tag = {(4*12){1'b0}};
        for (lane_idx = 0; lane_idx < 4; lane_idx = lane_idx + 1) begin
            for (bit_idx = 0; bit_idx < 44; bit_idx = bit_idx + 1) begin
                lane_page_tag[lane_idx*12 + (bit_idx % 12)] =
                    lane_page_tag[lane_idx*12 + (bit_idx % 12)]
                    ^ train_addr[lane_idx*64 + 12 + bit_idx];
            end
            line_wide = {{(8-6){1'b0}},
                         lane_line[lane_idx*6 +: 6]};
            target_up_sum    = line_wide + LEAD_DEPTH_WIDE;
            lane_target_up[lane_idx*6 +: 6] =
                (target_up_sum > 8'd63) ? 6'd63 : target_up_sum[5:0];
            target_down_difference   = lane_line[lane_idx*6 +: 6] - LEAD_DEPTH_LINE;
            lane_target_down[lane_idx*6 +: 6] =
                (line_wide >= LEAD_DEPTH_WIDE) ? target_down_difference
                                          : {6{1'b0}};
        end
    end
    always @* begin : push_tag_proc
        integer lane_idx;
        integer bit_idx;
        push_page_tag = {(4*12){1'b0}};
        for (lane_idx = 0; lane_idx < 4; lane_idx = lane_idx + 1) begin
            for (bit_idx = 0; bit_idx < 44; bit_idx = bit_idx + 1) begin
                push_page_tag[lane_idx*12 + (bit_idx % 12)] =
                    push_page_tag[lane_idx*12 + (bit_idx % 12)]
                    ^ push_addr[lane_idx*64 + 12 + bit_idx];
            end
        end
    end
    assign push_valid_on = push_valid & {4{pf_enable}};
    always @* begin : lane_pick_proc
        integer lane_idx;
        lower_lane_seen = 1'b0;
        for (lane_idx = 0; lane_idx < 4; lane_idx = lane_idx + 1) begin
            lane_pick_onehot[lane_idx] = train_valid[lane_idx]
                                  & ~train_no_train[lane_idx] & ~lower_lane_seen;
            lower_lane_seen = lower_lane_seen
                        | (train_valid[lane_idx] & ~train_no_train[lane_idx]);
        end
        event_picked      = 1'b0;
        pick_page_tag      = {12{1'b0}};
        pick_page     = {44{1'b0}};
        pick_line     = {6{1'b0}};
        pick_target_up   = {6{1'b0}};
        pick_target_down   = {6{1'b0}};
        pick_miss_or_pf_hit     = 1'b0;
        pick_miss     = 1'b0;
        pick_store    = 1'b0;
        pick_same_tag = 1'b0;
        pick_same_line     = 1'b0;
        pick_line_up       = 1'b0;
        pick_line_down       = 1'b0;
        for (lane_idx = 0; lane_idx < 4; lane_idx = lane_idx + 1) begin
            event_picked    = event_picked | lane_pick_onehot[lane_idx];
            pick_page_tag    = pick_page_tag | ({12{lane_pick_onehot[lane_idx]}}
                          & lane_page_tag[lane_idx*12 +: 12]);
            pick_page   = pick_page | ({44{lane_pick_onehot[lane_idx]}}
                          & train_addr[lane_idx*64 + 12 +: 44]);
            pick_line   = pick_line | ({6{lane_pick_onehot[lane_idx]}}
                          & lane_line[lane_idx*6 +: 6]);
            pick_target_up = pick_target_up | ({6{lane_pick_onehot[lane_idx]}}
                          & lane_target_up[lane_idx*6 +: 6]);
            pick_target_down = pick_target_down | ({6{lane_pick_onehot[lane_idx]}}
                          & lane_target_down[lane_idx*6 +: 6]);
            pick_miss_or_pf_hit   = pick_miss_or_pf_hit | (lane_pick_onehot[lane_idx]
                          & (train_miss[lane_idx] | train_pf_hit[lane_idx])
                          & (FRONT_TRAIN == 0));
            pick_miss   = pick_miss | (lane_pick_onehot[lane_idx]
                          & (train_miss[lane_idx] | (FRONT_TRAIN != 0)));
            pick_store  = pick_store | (lane_pick_onehot[lane_idx]
                          & train_is_store[lane_idx]);
            pick_same_tag = pick_same_tag | (lane_pick_onehot[lane_idx]
                & (lane_page_tag[lane_idx*12 +: 12] == event_tag_q));
            pick_same_line = pick_same_line | (lane_pick_onehot[lane_idx]
                & (lane_line[lane_idx*6 +: 6] == event_line_q));
            pick_line_up   = pick_line_up | (lane_pick_onehot[lane_idx]
                & ({1'b0, lane_line[lane_idx*6 +: 6]} == event_line_plus_one_wide_q));
            pick_line_down   = pick_line_down | (lane_pick_onehot[lane_idx]
                & (lane_line_plus_one[lane_idx*(6+1) +: 6+1]
                   == {1'b0, event_line_q}));
        end
    end
    assign pick_line_plus_one_sum = {1'b0, pick_line} + {1'b0, 6'd1};
    assign pick_line_plus_two_sum = {1'b0, pick_line} + {1'b0, 6'd2};
    always @(posedge clk) begin : s1_reg_proc
        if (rst) begin
            event_vld_q <= 1'b0;
        end
        else begin
            event_vld_q <= event_picked & pf_enable;
        end
        event_tag_q      <= pick_page_tag;
        event_page_q     <= pick_page;
        event_line_q     <= pick_line;
        event_line_plus_one_wide_q <= {1'b0, pick_line} + {{6{1'b0}}, 1'b1};
        event_line_plus_one_q  <= pick_line_plus_one_sum[5:0];
        event_line_minus_one_q  <= pick_line - 6'd1;
        event_line_plus_two_q  <= pick_line_plus_two_sum[5:0];
        event_line_minus_two_q  <= pick_line - 6'd2;
        event_line_is_last_q      <= (pick_line == 6'd63);
        event_line_is_first_q      <= (pick_line == {6{1'b0}});
        event_target_down_q   <= pick_target_down;
        event_miss_or_pf_hit_q     <= pick_miss_or_pf_hit;
        event_miss_q     <= pick_miss;
        event_store_q    <= pick_store;
    end
    assign offer_tag  = scan_go_copies[3] ? scan_tag_q  : prev_tag_q;
    assign offer_line = scan_go_copies[3] ? scan_line_q : direct_line_q;
    assign offer_line_plus_one = scan_go_copies[3] ? scan_line_plus_one_q
                     : (direct_from_event_q ? direct_plus_one_event_q
                                            : direct_plus_one_kept_q);
    assign offer_line_minus_one = scan_go_copies[3] ? scan_line_minus_one_q
                     : (direct_from_event_q ? direct_minus_one_event_q
                                            : direct_minus_one_kept_q);
    genvar key_idx;
    generate
        for (key_idx = 0; key_idx < 4; key_idx = key_idx + 1) begin : g_recent_match
            assign recent_tag_match[key_idx] = (recent_tag_q[key_idx*12 +: 12] == event_tag_q);
            assign recent_is_event_plus_one[key_idx] = recent_vld_q[key_idx] & recent_tag_match[key_idx]
                & (recent_line_q[key_idx*6 +: 6] == event_line_plus_one_q);
            assign recent_is_event_minus_one[key_idx] = recent_vld_q[key_idx] & recent_tag_match[key_idx]
                & (recent_line_q[key_idx*6 +: 6] == event_line_minus_one_q);
        end
    endgenerate
    assign event_line_plus_one_duplicate = |recent_is_event_plus_one;
    assign event_line_minus_one_duplicate = |recent_is_event_minus_one;
    genvar event_copy_idx;
    generate
        for (event_copy_idx = 0; event_copy_idx < 4; event_copy_idx = event_copy_idx + 1) begin : g_event_copy
            l1d_pf3_or_rows #(.ROW_WIDTH (1), .ROWS (16 + 1)) u_candidate_valid_or (
                .rows   (offer_flags),
                .rows_or (candidate_valid_copies[event_copy_idx])
            );
            assign offer_slot_go_copies[event_copy_idx] = ~candidate_valid_copies[event_copy_idx] & ~offer_held & pf_enable;
            l1d_pf3_rep #(.WIDTH (34), .HAS_RESET (0), .HAS_LOAD_EN (0)) u_event_copy_reg (
                .clk (clk), .rst (1'b0), .load_en (1'b1),
                .stage_value   ({pick_same_tag, pick_same_line, pick_line_up, pick_line_down,
                       pick_line,
                       pick_line_plus_one_sum[5:0],
                       pick_line - 6'd1,
                       pick_target_up, pick_target_down}),
                .copy_q   (event_copy_word[event_copy_idx*34 +: 34])
            );
        end
    endgenerate
    genvar stream_card_idx;
    generate
        for (stream_card_idx = 0; stream_card_idx < 16; stream_card_idx = stream_card_idx + 1) begin : g_stream_card
            assign prev_wrote_card[stream_card_idx]  = prev_card_mask_q[stream_card_idx];
            assign card_allocate[stream_card_idx] = allocate_card & victim_card_onehot[stream_card_idx];
            l1d_pf3_stream_card #(
                .LEAD_DEPTH      (LEAD_DEPTH)
            ) u_stream_card (
                .clk           (clk),
                .rst           (rst),
                .flush         (~pf_enable),
                .lane_pick_onehot     (lane_pick_onehot),
                .lane_page_tag      (lane_page_tag),
                .lane_line     (lane_line),
                .lane_line_plus_one  (lane_line_plus_one),
                .push_valid     (push_valid_on),
                .push_page_tag  (push_page_tag),
                .event_vld        (event_vld_q),
                .event_page       (event_page_q),
                .event_line       (event_copy_word[(stream_card_idx/4)*34 + 4*6 +: 6]),
                .event_line_plus_one    (event_copy_word[(stream_card_idx/4)*34 + 3*6 +: 6]),
                .event_line_minus_one    (event_copy_word[(stream_card_idx/4)*34 + 2*6 +: 6]),
                .event_line_is_last        (event_line_is_last_q),
                .event_line_is_first        (event_line_is_first_q),
                .event_target_up     (event_copy_word[(stream_card_idx/4)*34 + 6 +: 6]),
                .event_target_down     (event_copy_word[(stream_card_idx/4)*34 +: 6]),
                .event_miss_or_pf_hit       (event_miss_or_pf_hit_q),
                .prev_wrote_card     (prev_wrote_card[stream_card_idx]),
                .same_tag_as_prev (event_copy_word[(stream_card_idx/4)*34 + 5*6 + 3]),
                .same_line_as_prev     (event_copy_word[(stream_card_idx/4)*34 + 5*6 + 2]),
                .line_up_from_prev       (event_copy_word[(stream_card_idx/4)*34 + 5*6 + 1]),
                .line_down_from_prev       (event_copy_word[(stream_card_idx/4)*34 + 5*6]),
                .allocate_en      (card_allocate[stream_card_idx]),
                .prev_tag         (prev_tag_q),
                .prev_page        (prev_page_q),
                .prev_line        (prev_line_q),
                .prev_line_plus_one_wide    (prev_line_plus_one_wide_q),
                .prev_target_down      (prev_target_down_q),
                .prev_store       (prev_store_q),
                .scan_idle     (~scan_sel_vld_q),
                .scan_sel      (scan_sel_onehot_q[stream_card_idx]),
                .offer_slot_go       (offer_slot_go_copies[stream_card_idx/4]),
                .recent_tag_match (recent_tag_match),
                .event_line_plus_one_duplicate     (event_line_plus_one_duplicate),
                .event_line_minus_one_duplicate     (event_line_minus_one_duplicate),
                .recent_line_plus_one    (recent_line_plus_one_q),
                .recent_line_minus_one    (recent_line_minus_one_q),
                .recent_tag    (recent_tag_q),
                .recent_vld    (recent_vld_q),
                .event_hit           (card_hit[stream_card_idx]),
                .pend_out      (card_pend[stream_card_idx]),
                .victim_class_out     (card_victim_class[stream_card_idx*5 +: 5]),
                .direct_vld       (card_direct_vld[stream_card_idx]),
                .direct_from_event       (card_direct_from_event[stream_card_idx]),
                .direct_step_up        (card_direct_step_up[stream_card_idx]),
                .direct_kept_line        (card_direct_kept_line[stream_card_idx*6 +: 6]),
                .direct_kept_line_plus_one     (card_kept_line_plus_one[stream_card_idx*6 +: 6]),
                .direct_kept_line_minus_one     (card_kept_line_minus_one[stream_card_idx*6 +: 6]),
                .direct_duplicate       (card_direct_duplicate[stream_card_idx]),
                .direct_store     (card_direct_store[stream_card_idx]),
                .scan_go       (card_scan_go[stream_card_idx]),
                .scan_line     (card_scan_line[stream_card_idx*6 +: 6]),
                .scan_line_plus_one      (card_scan_line_plus_one[stream_card_idx*6 +: 6]),
                .scan_line_minus_one      (card_scan_line_minus_one[stream_card_idx*6 +: 6]),
                .scan_duplicate      (card_scan_duplicate[stream_card_idx]),
                .page_out      (card_page[stream_card_idx*44 +: 44]),
                .tag_out       (card_tag[stream_card_idx*12 +: 12]),
                .store_out     (card_store[stream_card_idx])
            );
        end
    endgenerate
    assign any_card_hit = |card_hit;
    assign allocate_card   = event_vld_q & ~any_card_hit & event_miss_q;
    always @* begin : class_card_mask_proc
        integer card_idx;
        integer class_idx;
        for (class_idx = 0; class_idx < 5; class_idx = class_idx + 1) begin
            for (card_idx = 0; card_idx < 16; card_idx = card_idx + 1) begin
                class_card_mask[class_idx*16 + card_idx] =
                    card_victim_class[card_idx*5 + class_idx];
            end
        end
    end
    genvar victim_class_idx;
    generate
        for (victim_class_idx = 0; victim_class_idx < 5; victim_class_idx = victim_class_idx + 1) begin : g_victim_class
            l1d_pf3_ffs #(.WIDTH (16)) u_class_first_card (
                .in_bits  (class_card_mask[victim_class_idx*16 +: 16]),
                .lowest_onehot  (class_first_card[victim_class_idx*16 +: 16]),
                .second_lowest_onehot (),
                .any_set (class_has_card[victim_class_idx]),
                .two_or_more_set ()
            );
        end
    endgenerate
    always @* begin : victim_card_proc
        integer class_idx;
        lower_class_has_card[0] = 1'b0;
        for (class_idx = 1; class_idx < 5; class_idx = class_idx + 1) begin
            lower_class_has_card[class_idx] = lower_class_has_card[class_idx-1]
                | class_has_card[class_idx-1];
        end
        victim_card_onehot = {16{1'b0}};
        for (class_idx = 0; class_idx < 5; class_idx = class_idx + 1) begin
            victim_card_onehot = victim_card_onehot | (class_first_card[class_idx*16 +: 16]
                               & {16{~lower_class_has_card[class_idx]}});
        end
    end
    l1d_pf3_keep_or #(.TERMS (16)) u_direct_event_or (
        .keep_terms   (card_hit),
        .drop_terms (~card_direct_from_event),
        .any_kept  (direct_from_event)
    );
    assign offer_slot_free = ~offer_valid_copies[6] & ~offer_held;
    assign scan_take = offer_slot_free & pf_enable;
    always @* begin : offer_select_proc
        integer card_idx;
        scan_go    = 1'b0;
        scan_line  = {6{1'b0}};
        scan_duplicate   = 1'b0;
        scan_page  = {44{1'b0}};
        scan_tag   = {12{1'b0}};
        scan_store = 1'b0;
        direct_step_up    = 1'b0;
        direct_kept_line    = {6{1'b0}};
        direct_kept_plus_one = {6{1'b0}};
        direct_kept_minus_one = {6{1'b0}};
        scan_line_plus_one   = {6{1'b0}};
        scan_line_minus_one   = {6{1'b0}};
        direct_store = 1'b0;
        for (card_idx = 0; card_idx < 16; card_idx = card_idx + 1) begin
            scan_go    = scan_go | card_scan_go[card_idx];
            scan_line  = scan_line | ({6{scan_sel_onehot_q[card_idx]}}
                      & card_scan_line[card_idx*6 +: 6]);
            scan_line_plus_one   = scan_line_plus_one | ({6{scan_sel_onehot_q[card_idx]}}
                      & card_scan_line_plus_one[card_idx*6 +: 6]);
            scan_line_minus_one   = scan_line_minus_one | ({6{scan_sel_onehot_q[card_idx]}}
                      & card_scan_line_minus_one[card_idx*6 +: 6]);
            scan_duplicate   = scan_duplicate | (scan_sel_onehot_q[card_idx] & card_scan_duplicate[card_idx]);
            scan_page  = scan_page | ({44{scan_sel_onehot_q[card_idx]}}
                      & card_page[card_idx*44 +: 44]);
            scan_tag   = scan_tag | ({12{scan_sel_onehot_q[card_idx]}}
                      & card_tag[card_idx*12 +: 12]);
            scan_store = scan_store | (scan_sel_onehot_q[card_idx] & card_store[card_idx]);
            direct_step_up    = direct_step_up | (card_hit[card_idx] & card_direct_step_up[card_idx]);
            direct_kept_line    = direct_kept_line | ({6{card_hit[card_idx]}}
                      & card_direct_kept_line[card_idx*6 +: 6]);
            direct_kept_plus_one = direct_kept_plus_one | ({6{card_hit[card_idx]}}
                      & card_kept_line_plus_one[card_idx*6 +: 6]);
            direct_kept_minus_one = direct_kept_minus_one | ({6{card_hit[card_idx]}}
                      & card_kept_line_minus_one[card_idx*6 +: 6]);
            direct_store = direct_store | (card_hit[card_idx] & card_direct_store[card_idx]);
        end
        direct_plus_one_event = direct_step_up ? event_line_plus_two_q : event_line_q;
        direct_minus_one_event = direct_step_up ? event_line_q    : event_line_minus_two_q;
        direct_line = direct_from_event ? (direct_step_up ? event_line_plus_one_q : event_line_minus_one_q) : direct_kept_line;
    end
    always @* begin : scan_pick_proc
        integer card_idx;
        scan_after_mask = card_pend & round_robin_mask_q;
        scan_search_base = (|scan_after_mask) ? scan_after_mask : card_pend;
        scan_pick_onehot  = {16{1'b0}};
        scan_pick_seen = 1'b0;
        for (card_idx = 0; card_idx < 16; card_idx = card_idx + 1) begin
            if (scan_search_base[card_idx] && !scan_pick_seen) begin
                scan_pick_onehot[card_idx] = 1'b1;
                scan_pick_seen          = 1'b1;
            end
        end
        scan_mask_next = {16{1'b0}};
        scan_pick_seen  = 1'b0;
        for (card_idx = 0; card_idx < 16; card_idx = card_idx + 1) begin
            scan_mask_next[card_idx] = scan_pick_seen;
            scan_pick_seen            = scan_pick_seen | scan_pick_onehot[card_idx];
        end
    end
    always @(posedge clk) begin : s2_reg_proc
        if (rst || !pf_enable) begin
            scan_sel_vld_q <= 1'b0;
            scan_sel_onehot_q     <= {16{1'b0}};
            round_robin_mask_q <= {16{1'b1}};
            direct_vld_q    <= {16{1'b0}};
            direct_duplicate_q    <= {16{1'b0}};
            scan_duplicate_q    <= 1'b0;
            prev_card_mask_q   <= {16{1'b0}};
        end
        else begin
            if (!scan_sel_vld_q || scan_take) begin
                scan_sel_vld_q <= |card_pend;
                scan_sel_onehot_q     <= scan_pick_onehot;
                if (|card_pend) begin
                    round_robin_mask_q <= scan_mask_next;
                end
            end
            scan_duplicate_q <= scan_duplicate;
            direct_vld_q <= card_direct_vld;
            direct_duplicate_q <= card_direct_duplicate;
            prev_card_mask_q  <= card_hit | card_allocate;
        end
        direct_line_q  <= direct_line;
        direct_from_event_q <= direct_from_event;
        direct_plus_one_event_q  <= direct_plus_one_event;
        direct_plus_one_kept_q   <= direct_kept_plus_one;
        direct_minus_one_event_q  <= direct_minus_one_event;
        direct_minus_one_kept_q   <= direct_kept_minus_one;
        scan_line_plus_one_q   <= scan_line_plus_one;
        scan_line_minus_one_q   <= scan_line_minus_one;
        direct_store_q <= direct_store;
        prev_tag_q    <= event_tag_q;
        prev_page_q   <= event_page_q;
        prev_line_q   <= event_line_q;
        prev_line_plus_one_wide_q <= event_line_plus_one_wide_q;
        prev_target_down_q <= event_target_down_q;
        prev_store_q  <= event_store_q;
        scan_line_q  <= scan_line;
        scan_page_q  <= scan_page;
        scan_tag_q   <= scan_tag;
        scan_store_q <= scan_store;
    end
    l1d_pf3_rep #(.WIDTH(5), .HAS_RESET(1), .HAS_LOAD_EN(0)) u_scan_go_reg (
        .clk (clk),
        .rst (rst | ~pf_enable),
        .load_en  (1'b1),
        .stage_value   ({5{scan_take & scan_go}}),
        .copy_q   (scan_go_copies)
    );
    assign scan_offer       = scan_go_copies[0] & ~scan_duplicate_q;
    assign scan_offer_copy     = scan_go_copies[1] & ~scan_duplicate_q;
    assign direct_offer       = direct_vld_q & ~direct_duplicate_q;
    assign offer_flags   = {scan_offer, direct_offer};
    assign offer_flags_copy = {scan_offer_copy, direct_offer};
    genvar offer_copy_idx;
    generate
        for (offer_copy_idx = 0; offer_copy_idx < 11; offer_copy_idx = offer_copy_idx + 1) begin : g_offer_copy
            l1d_pf3_or_rows #(.ROW_WIDTH (1), .ROWS (16 + 1)) u_offer_valid_or (
                .rows   ((offer_copy_idx <= 4) ? offer_flags : offer_flags_copy),
                .rows_or (offer_valid_copies[offer_copy_idx])
            );
        end
    endgenerate
    assign candidate_valid    = offer_valid_copies[0];
    assign candidate_valid_data = offer_valid_copies[5:1];
    assign candidate_line   = {{8{1'b0}}, (scan_go_copies[2] ? scan_page_q : prev_page_q),
                          offer_line};
    assign candidate_unique = scan_go_copies[2] ? scan_store_q : direct_store_q;
    assign candidate_line_scan   = {{8{1'b0}}, scan_page_q, scan_line_q};
    assign candidate_line_direct = {{8{1'b0}}, prev_page_q, direct_line_q};
    assign candidate_pick_scan   = scan_go_copies[4];
    always @* begin : bank_proc
        integer bank_idx;
        for (bank_idx = 0; bank_idx < 4; bank_idx = bank_idx + 1) begin
            candidate_bank[bank_idx] = (offer_line[1:0] == bank_idx[1:0]);
        end
    end
    always @(posedge clk) begin : recent_key_proc
        if (rst || !pf_enable) begin
            recent_vld_q <= {4{1'b0}};
        end
        else if (offer_valid_copies[7]) begin
            recent_vld_q <= {recent_vld_q[2:0], 1'b1};
        end
        if (offer_valid_copies[7]) begin
            recent_tag_q  <= {recent_tag_q[35:0], offer_tag};
        end
        if (offer_valid_copies[8]) begin
            recent_line_q <= {recent_line_q[17:0], offer_line};
        end
        if (offer_valid_copies[9]) begin
            recent_line_plus_one_q  <= {recent_line_plus_one_q[17:0], offer_line_plus_one};
        end
        if (offer_valid_copies[10]) begin
            recent_line_minus_one_q  <= {recent_line_minus_one_q[17:0], offer_line_minus_one};
        end
    end
endmodule
`default_nettype wire
`endif
