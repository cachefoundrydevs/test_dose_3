`ifndef L1D_PF3_STREAM_V
`define L1D_PF3_STREAM_V
`default_nettype none
module l1d_pf3_stream #(
    parameter BANKS          = 4,
    parameter ADDR_WIDTH      = 64,
    parameter PHYSICAL_ADDR_WIDTH        = 56,
    parameter LINE_BYTES  = 64,
    parameter PAGE_BYTES  = 4096,
    parameter STREAM_ENTRIES = 16,
    parameter PAGE_TAG_WIDTH       = 12,
    parameter LEAD_DEPTH       = 4,
    parameter CONFIDENCE_START     = 2,
    parameter CONFIDENCE_MAX    = 3,
    parameter NUM_RECENT_KEYS    = 4,
    parameter FRONT_TRAIN    = 0
) (
    input  wire                      clk,
    input  wire                      rst,
    input  wire                      pf_enable,
    input  wire [BANKS-1:0]             train_valid,
    input  wire [BANKS-1:0]             train_no_train,
    input  wire [BANKS*ADDR_WIDTH-1:0]      train_addr,
    input  wire [BANKS-1:0]             train_is_store,
    input  wire [BANKS-1:0]             train_miss,
    input  wire [BANKS-1:0]             train_pf_hit,
    input  wire [BANKS-1:0]             push_valid,
    input  wire [BANKS*ADDR_WIDTH-1:0]  push_addr,
    input  wire                      offer_held,
    output wire                      candidate_valid,
    output wire [BANKS:0]               candidate_valid_data,
    output wire [ADDR_WIDTH-$clog2(LINE_BYTES)-1:0] candidate_line,
    output wire [ADDR_WIDTH-$clog2(LINE_BYTES)-1:0] candidate_line_scan,
    output wire [ADDR_WIDTH-$clog2(LINE_BYTES)-1:0] candidate_line_direct,
    output wire                      candidate_pick_scan,
    output reg  [BANKS-1:0]             candidate_bank,
    output wire                      candidate_unique
);
    localparam NUM_CARDS         = STREAM_ENTRIES;
    localparam OFFSET_WIDTH   = $clog2(LINE_BYTES);
    localparam PAGE_OFFSET_WIDTH     = $clog2(PAGE_BYTES);
    localparam LINE_IN_PAGE_WIDTH      = PAGE_OFFSET_WIDTH - OFFSET_WIDTH;
    localparam PAGE_NUMBER_WIDTH = PHYSICAL_ADDR_WIDTH - PAGE_OFFSET_WIDTH;
    localparam PAD_WIDTH      = ADDR_WIDTH - PHYSICAL_ADDR_WIDTH;
    localparam CONFIDENCE_WIDTH     = $clog2(CONFIDENCE_MAX + 1);
    localparam NUM_VICTIM_CLASSES       = CONFIDENCE_MAX + 2;
    localparam BANK_WIDTH     = $clog2(BANKS);
    localparam WIDE_LINE_WIDTH     = LINE_IN_PAGE_WIDTH + 2;
    localparam [LINE_IN_PAGE_WIDTH-1:0] LINE_TWO = 2;
    localparam NUM_EVENT_COPIES       = 4;
    localparam NUM_OFFER_COPIES       = BANKS + 7;
    localparam NUM_SCAN_GO_COPIES       = 5;
    localparam CARDS_PER_COPY        = NUM_CARDS / NUM_EVENT_COPIES;
    localparam EVENT_COPY_WIDTH       = 5 * LINE_IN_PAGE_WIDTH + 4;
    localparam [WIDE_LINE_WIDTH-1:0] LEAD_DEPTH_WIDE = LEAD_DEPTH;
    localparam [LINE_IN_PAGE_WIDTH-1:0]  LEAD_DEPTH_LINE  = LEAD_DEPTH;
    localparam [WIDE_LINE_WIDTH-1:0] LAST_LINE_WIDE  = (1 << LINE_IN_PAGE_WIDTH) - 1;
    localparam [LINE_IN_PAGE_WIDTH-1:0]  LAST_LINE  = (1 << LINE_IN_PAGE_WIDTH) - 1;
    localparam [LINE_IN_PAGE_WIDTH-1:0]  LINE_ONE    = 1;
    reg  [BANKS-1:0]            lane_pick_onehot;
    reg                      lower_lane_seen;
    reg  [BANKS*PAGE_TAG_WIDTH-1:0]      lane_page_tag;
    reg  [BANKS*PAGE_TAG_WIDTH-1:0]      push_page_tag;
    wire [BANKS-1:0]                     push_valid_on;
    wire [BANKS*LINE_IN_PAGE_WIDTH-1:0]      lane_line;
    wire [BANKS*(LINE_IN_PAGE_WIDTH+1)-1:0]  lane_line_plus_one;
    reg  [BANKS*LINE_IN_PAGE_WIDTH-1:0]      lane_target_up;
    reg  [BANKS*LINE_IN_PAGE_WIDTH-1:0]      lane_target_down;
    reg  [WIDE_LINE_WIDTH-1:0]        line_wide;
    reg  [WIDE_LINE_WIDTH-1:0]        target_up_sum;
    reg  [LINE_IN_PAGE_WIDTH-1:0]         target_down_difference;
    reg                      event_picked;
    reg  [PAGE_TAG_WIDTH-1:0]         pick_page_tag;
    reg  [PAGE_NUMBER_WIDTH-1:0]    pick_page;
    reg  [LINE_IN_PAGE_WIDTH-1:0]         pick_line;
    reg  [LINE_IN_PAGE_WIDTH-1:0]         pick_target_up;
    reg  [LINE_IN_PAGE_WIDTH-1:0]         pick_target_down;
    wire [LINE_IN_PAGE_WIDTH:0]           pick_line_plus_one_sum;
    wire [LINE_IN_PAGE_WIDTH:0]           pick_line_plus_two_sum;
    reg                      pick_miss_or_pf_hit;
    reg                      pick_miss;
    reg                      pick_store;
    reg                      pick_same_tag;
    reg                      pick_same_line;
    reg                      pick_line_up;
    reg                      pick_line_down;
    reg                      event_vld_q;
    reg  [PAGE_TAG_WIDTH-1:0]         event_tag_q;
    reg  [PAGE_NUMBER_WIDTH-1:0]    event_page_q;
    reg  [LINE_IN_PAGE_WIDTH-1:0]         event_line_q;
    reg  [LINE_IN_PAGE_WIDTH:0]           event_line_plus_one_wide_q;
    reg  [LINE_IN_PAGE_WIDTH-1:0]         event_line_plus_one_q;
    reg  [LINE_IN_PAGE_WIDTH-1:0]         event_line_minus_one_q;
    reg  [LINE_IN_PAGE_WIDTH-1:0]         event_line_plus_two_q;
    reg  [LINE_IN_PAGE_WIDTH-1:0]         event_line_minus_two_q;
    reg                      event_line_is_last_q;
    reg                      event_line_is_first_q;
    reg  [LINE_IN_PAGE_WIDTH-1:0]         event_target_down_q;
    wire [NUM_EVENT_COPIES*EVENT_COPY_WIDTH-1:0]     event_copy_word;
    wire [NUM_CARDS:0]              offer_flags;
    wire [NUM_EVENT_COPIES-1:0]          candidate_valid_copies;
    wire [NUM_OFFER_COPIES-1:0]          offer_valid_copies;
    wire [NUM_EVENT_COPIES-1:0]          offer_slot_go_copies;
    reg                      event_miss_or_pf_hit_q;
    reg                      event_miss_q;
    reg                      event_store_q;
    reg  [NUM_CARDS-1:0]            prev_card_mask_q;
    wire [NUM_CARDS-1:0]            card_hit;
    wire [NUM_CARDS-1:0]            card_pend;
    wire [NUM_CARDS*NUM_VICTIM_CLASSES-1:0]       card_victim_class;
    wire [NUM_CARDS-1:0]            card_direct_vld;
    wire [NUM_CARDS-1:0]            card_direct_from_event;
    wire [NUM_CARDS-1:0]            card_direct_step_up;
    wire [NUM_CARDS*LINE_IN_PAGE_WIDTH-1:0]      card_direct_kept_line;
    wire [NUM_CARDS*LINE_IN_PAGE_WIDTH-1:0]      card_kept_line_plus_one;
    wire [NUM_CARDS*LINE_IN_PAGE_WIDTH-1:0]      card_kept_line_minus_one;
    wire [NUM_CARDS-1:0]            card_direct_duplicate;
    wire [NUM_CARDS-1:0]            card_direct_store;
    wire [NUM_CARDS-1:0]            card_scan_go;
    wire [NUM_CARDS*LINE_IN_PAGE_WIDTH-1:0]      card_scan_line;
    wire [NUM_CARDS*LINE_IN_PAGE_WIDTH-1:0]      card_scan_line_plus_one;
    wire [NUM_CARDS*LINE_IN_PAGE_WIDTH-1:0]      card_scan_line_minus_one;
    wire [NUM_CARDS-1:0]            card_scan_duplicate;
    wire [NUM_CARDS*PAGE_NUMBER_WIDTH-1:0] card_page;
    wire [NUM_CARDS*PAGE_TAG_WIDTH-1:0]      card_tag;
    wire [NUM_CARDS-1:0]            card_store;
    wire [NUM_CARDS-1:0]            card_allocate;
    wire [NUM_CARDS-1:0]            prev_wrote_card;
    wire                     any_card_hit;
    wire                     allocate_card;
    reg  [NUM_VICTIM_CLASSES*NUM_CARDS-1:0]       class_card_mask;
    reg  [NUM_VICTIM_CLASSES-1:0]          lower_class_has_card;
    wire [NUM_VICTIM_CLASSES*NUM_CARDS-1:0]       class_first_card;
    wire [NUM_VICTIM_CLASSES-1:0]          class_has_card;
    reg  [NUM_CARDS-1:0]            victim_card_onehot;
    reg  [NUM_RECENT_KEYS-1:0]       recent_vld_q;
    reg  [NUM_RECENT_KEYS*PAGE_TAG_WIDTH-1:0] recent_tag_q;
    reg  [NUM_RECENT_KEYS*LINE_IN_PAGE_WIDTH-1:0] recent_line_q;
    reg  [NUM_RECENT_KEYS*LINE_IN_PAGE_WIDTH-1:0] recent_line_plus_one_q;
    reg  [NUM_RECENT_KEYS*LINE_IN_PAGE_WIDTH-1:0] recent_line_minus_one_q;
    wire [NUM_RECENT_KEYS-1:0]       recent_tag_match;
    wire [NUM_RECENT_KEYS-1:0]       recent_is_event_plus_one;
    wire [NUM_RECENT_KEYS-1:0]       recent_is_event_minus_one;
    wire                      event_line_plus_one_duplicate;
    wire                      event_line_minus_one_duplicate;
    reg  [NUM_CARDS-1:0]            round_robin_mask_q;
    reg  [NUM_CARDS-1:0]            scan_sel_onehot_q;
    reg                      scan_sel_vld_q;
    reg  [NUM_CARDS-1:0]            scan_after_mask;
    reg  [NUM_CARDS-1:0]            scan_search_base;
    reg  [NUM_CARDS-1:0]            scan_pick_onehot;
    reg  [NUM_CARDS-1:0]            scan_mask_next;
    reg                      scan_pick_seen;
    wire                     offer_slot_free;
    wire                     scan_take;
    reg                      scan_go;
    reg  [LINE_IN_PAGE_WIDTH-1:0]         scan_line;
    reg                      scan_duplicate;
    reg  [PAGE_NUMBER_WIDTH-1:0]    scan_page;
    reg  [PAGE_TAG_WIDTH-1:0]         scan_tag;
    reg                      scan_store;
    reg  [LINE_IN_PAGE_WIDTH-1:0]         direct_line;
    wire                     direct_from_event;
    reg                      direct_step_up;
    reg  [LINE_IN_PAGE_WIDTH-1:0]         direct_kept_line;
    reg  [LINE_IN_PAGE_WIDTH-1:0]         direct_kept_plus_one;
    reg  [LINE_IN_PAGE_WIDTH-1:0]         direct_kept_minus_one;
    reg  [LINE_IN_PAGE_WIDTH-1:0]         scan_line_plus_one;
    reg  [LINE_IN_PAGE_WIDTH-1:0]         scan_line_minus_one;
    reg  [LINE_IN_PAGE_WIDTH-1:0]         direct_plus_one_event;
    reg  [LINE_IN_PAGE_WIDTH-1:0]         direct_minus_one_event;
    reg                      direct_from_event_q;
    reg  [LINE_IN_PAGE_WIDTH-1:0]         direct_plus_one_event_q;
    reg  [LINE_IN_PAGE_WIDTH-1:0]         direct_plus_one_kept_q;
    reg  [LINE_IN_PAGE_WIDTH-1:0]         direct_minus_one_event_q;
    reg  [LINE_IN_PAGE_WIDTH-1:0]         direct_minus_one_kept_q;
    reg  [LINE_IN_PAGE_WIDTH-1:0]         scan_line_plus_one_q;
    reg  [LINE_IN_PAGE_WIDTH-1:0]         scan_line_minus_one_q;
    reg                      direct_store;
    reg  [NUM_CARDS-1:0]            direct_vld_q;
    reg  [NUM_CARDS-1:0]            direct_duplicate_q;
    wire [NUM_CARDS-1:0]            direct_offer;
    reg  [LINE_IN_PAGE_WIDTH-1:0]         direct_line_q;
    reg                      direct_store_q;
    reg  [PAGE_TAG_WIDTH-1:0]         prev_tag_q;
    reg  [PAGE_NUMBER_WIDTH-1:0]    prev_page_q;
    reg  [LINE_IN_PAGE_WIDTH-1:0]         prev_line_q;
    reg  [LINE_IN_PAGE_WIDTH:0]           prev_line_plus_one_wide_q;
    reg  [LINE_IN_PAGE_WIDTH-1:0]         prev_target_down_q;
    reg                      prev_store_q;
    reg                      scan_duplicate_q;
    wire                     scan_offer;
    wire                     scan_offer_copy;
    wire [NUM_SCAN_GO_COPIES-1:0]          scan_go_copies;
    wire [NUM_CARDS:0]              offer_flags_copy;
    reg  [LINE_IN_PAGE_WIDTH-1:0]         scan_line_q;
    reg  [PAGE_NUMBER_WIDTH-1:0]    scan_page_q;
    reg  [PAGE_TAG_WIDTH-1:0]         scan_tag_q;
    reg                      scan_store_q;
    wire [PAGE_TAG_WIDTH-1:0]         offer_tag;
    wire [LINE_IN_PAGE_WIDTH-1:0]         offer_line;
    wire [LINE_IN_PAGE_WIDTH-1:0]         offer_line_plus_one;
    wire [LINE_IN_PAGE_WIDTH-1:0]         offer_line_minus_one;
    genvar train_lane_idx;
    generate
        for (train_lane_idx = 0; train_lane_idx < BANKS; train_lane_idx = train_lane_idx + 1) begin : g_lane_line
            assign lane_line[train_lane_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH] =
                train_addr[train_lane_idx*ADDR_WIDTH + OFFSET_WIDTH +: LINE_IN_PAGE_WIDTH];
            assign lane_line_plus_one[train_lane_idx*(LINE_IN_PAGE_WIDTH+1) +: LINE_IN_PAGE_WIDTH+1] =
                {1'b0, train_addr[train_lane_idx*ADDR_WIDTH + OFFSET_WIDTH +: LINE_IN_PAGE_WIDTH]}
                + {{LINE_IN_PAGE_WIDTH{1'b0}}, 1'b1};
        end
    endgenerate
    always @* begin : lane_tag_target_proc
        integer lane_idx;
        integer bit_idx;
        lane_page_tag = {(BANKS*PAGE_TAG_WIDTH){1'b0}};
        for (lane_idx = 0; lane_idx < BANKS; lane_idx = lane_idx + 1) begin
            for (bit_idx = 0; bit_idx < PAGE_NUMBER_WIDTH; bit_idx = bit_idx + 1) begin
                lane_page_tag[lane_idx*PAGE_TAG_WIDTH + (bit_idx % PAGE_TAG_WIDTH)] =
                    lane_page_tag[lane_idx*PAGE_TAG_WIDTH + (bit_idx % PAGE_TAG_WIDTH)]
                    ^ train_addr[lane_idx*ADDR_WIDTH + PAGE_OFFSET_WIDTH + bit_idx];
            end
            line_wide = {{(WIDE_LINE_WIDTH-LINE_IN_PAGE_WIDTH){1'b0}},
                         lane_line[lane_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH]};
            target_up_sum    = line_wide + LEAD_DEPTH_WIDE;
            lane_target_up[lane_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH] =
                (target_up_sum > LAST_LINE_WIDE) ? LAST_LINE : target_up_sum[LINE_IN_PAGE_WIDTH-1:0];
            target_down_difference   = lane_line[lane_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH] - LEAD_DEPTH_LINE;
            lane_target_down[lane_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH] =
                (line_wide >= LEAD_DEPTH_WIDE) ? target_down_difference
                                          : {LINE_IN_PAGE_WIDTH{1'b0}};
        end
    end
    always @* begin : push_tag_proc
        integer lane_idx;
        integer bit_idx;
        push_page_tag = {(BANKS*PAGE_TAG_WIDTH){1'b0}};
        for (lane_idx = 0; lane_idx < BANKS; lane_idx = lane_idx + 1) begin
            for (bit_idx = 0; bit_idx < PAGE_NUMBER_WIDTH; bit_idx = bit_idx + 1) begin
                push_page_tag[lane_idx*PAGE_TAG_WIDTH + (bit_idx % PAGE_TAG_WIDTH)] =
                    push_page_tag[lane_idx*PAGE_TAG_WIDTH + (bit_idx % PAGE_TAG_WIDTH)]
                    ^ push_addr[lane_idx*ADDR_WIDTH + PAGE_OFFSET_WIDTH + bit_idx];
            end
        end
    end
    assign push_valid_on = push_valid & {BANKS{pf_enable}};
    always @* begin : lane_pick_proc
        integer lane_idx;
        lower_lane_seen = 1'b0;
        for (lane_idx = 0; lane_idx < BANKS; lane_idx = lane_idx + 1) begin
            lane_pick_onehot[lane_idx] = train_valid[lane_idx]
                                  & ~train_no_train[lane_idx] & ~lower_lane_seen;
            lower_lane_seen = lower_lane_seen
                        | (train_valid[lane_idx] & ~train_no_train[lane_idx]);
        end
        event_picked      = 1'b0;
        pick_page_tag      = {PAGE_TAG_WIDTH{1'b0}};
        pick_page     = {PAGE_NUMBER_WIDTH{1'b0}};
        pick_line     = {LINE_IN_PAGE_WIDTH{1'b0}};
        pick_target_up   = {LINE_IN_PAGE_WIDTH{1'b0}};
        pick_target_down   = {LINE_IN_PAGE_WIDTH{1'b0}};
        pick_miss_or_pf_hit     = 1'b0;
        pick_miss     = 1'b0;
        pick_store    = 1'b0;
        pick_same_tag = 1'b0;
        pick_same_line     = 1'b0;
        pick_line_up       = 1'b0;
        pick_line_down       = 1'b0;
        for (lane_idx = 0; lane_idx < BANKS; lane_idx = lane_idx + 1) begin
            event_picked    = event_picked | lane_pick_onehot[lane_idx];
            pick_page_tag    = pick_page_tag | ({PAGE_TAG_WIDTH{lane_pick_onehot[lane_idx]}}
                          & lane_page_tag[lane_idx*PAGE_TAG_WIDTH +: PAGE_TAG_WIDTH]);
            pick_page   = pick_page | ({PAGE_NUMBER_WIDTH{lane_pick_onehot[lane_idx]}}
                          & train_addr[lane_idx*ADDR_WIDTH + PAGE_OFFSET_WIDTH +: PAGE_NUMBER_WIDTH]);
            pick_line   = pick_line | ({LINE_IN_PAGE_WIDTH{lane_pick_onehot[lane_idx]}}
                          & lane_line[lane_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH]);
            pick_target_up = pick_target_up | ({LINE_IN_PAGE_WIDTH{lane_pick_onehot[lane_idx]}}
                          & lane_target_up[lane_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH]);
            pick_target_down = pick_target_down | ({LINE_IN_PAGE_WIDTH{lane_pick_onehot[lane_idx]}}
                          & lane_target_down[lane_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH]);
            pick_miss_or_pf_hit   = pick_miss_or_pf_hit | (lane_pick_onehot[lane_idx]
                          & (train_miss[lane_idx] | train_pf_hit[lane_idx])
                          & (FRONT_TRAIN == 0));
            pick_miss   = pick_miss | (lane_pick_onehot[lane_idx]
                          & (train_miss[lane_idx] | (FRONT_TRAIN != 0)));
            pick_store  = pick_store | (lane_pick_onehot[lane_idx]
                          & train_is_store[lane_idx]);
            pick_same_tag = pick_same_tag | (lane_pick_onehot[lane_idx]
                & (lane_page_tag[lane_idx*PAGE_TAG_WIDTH +: PAGE_TAG_WIDTH] == event_tag_q));
            pick_same_line = pick_same_line | (lane_pick_onehot[lane_idx]
                & (lane_line[lane_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH] == event_line_q));
            pick_line_up   = pick_line_up | (lane_pick_onehot[lane_idx]
                & ({1'b0, lane_line[lane_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH]} == event_line_plus_one_wide_q));
            pick_line_down   = pick_line_down | (lane_pick_onehot[lane_idx]
                & (lane_line_plus_one[lane_idx*(LINE_IN_PAGE_WIDTH+1) +: LINE_IN_PAGE_WIDTH+1]
                   == {1'b0, event_line_q}));
        end
    end
    assign pick_line_plus_one_sum = {1'b0, pick_line} + {1'b0, LINE_ONE};
    assign pick_line_plus_two_sum = {1'b0, pick_line} + {1'b0, LINE_TWO};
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
        event_line_plus_one_wide_q <= {1'b0, pick_line} + {{LINE_IN_PAGE_WIDTH{1'b0}}, 1'b1};
        event_line_plus_one_q  <= pick_line_plus_one_sum[LINE_IN_PAGE_WIDTH-1:0];
        event_line_minus_one_q  <= pick_line - LINE_ONE;
        event_line_plus_two_q  <= pick_line_plus_two_sum[LINE_IN_PAGE_WIDTH-1:0];
        event_line_minus_two_q  <= pick_line - LINE_TWO;
        event_line_is_last_q      <= (pick_line == LAST_LINE);
        event_line_is_first_q      <= (pick_line == {LINE_IN_PAGE_WIDTH{1'b0}});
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
        for (key_idx = 0; key_idx < NUM_RECENT_KEYS; key_idx = key_idx + 1) begin : g_recent_match
            assign recent_tag_match[key_idx] = (recent_tag_q[key_idx*PAGE_TAG_WIDTH +: PAGE_TAG_WIDTH] == event_tag_q);
            assign recent_is_event_plus_one[key_idx] = recent_vld_q[key_idx] & recent_tag_match[key_idx]
                & (recent_line_q[key_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH] == event_line_plus_one_q);
            assign recent_is_event_minus_one[key_idx] = recent_vld_q[key_idx] & recent_tag_match[key_idx]
                & (recent_line_q[key_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH] == event_line_minus_one_q);
        end
    endgenerate
    assign event_line_plus_one_duplicate = |recent_is_event_plus_one;
    assign event_line_minus_one_duplicate = |recent_is_event_minus_one;
    genvar event_copy_idx;
    generate
        for (event_copy_idx = 0; event_copy_idx < NUM_EVENT_COPIES; event_copy_idx = event_copy_idx + 1) begin : g_event_copy
            l1d_pf3_or_rows #(.ROW_WIDTH (1), .ROWS (NUM_CARDS + 1)) u_candidate_valid_or (
                .rows   (offer_flags),
                .rows_or (candidate_valid_copies[event_copy_idx])
            );
            assign offer_slot_go_copies[event_copy_idx] = ~candidate_valid_copies[event_copy_idx] & ~offer_held & pf_enable;
            l1d_pf3_rep #(.WIDTH (EVENT_COPY_WIDTH), .HAS_RESET (0), .HAS_LOAD_EN (0)) u_event_copy_reg (
                .clk (clk), .rst (1'b0), .load_en (1'b1),
                .stage_value   ({pick_same_tag, pick_same_line, pick_line_up, pick_line_down,
                       pick_line,
                       pick_line_plus_one_sum[LINE_IN_PAGE_WIDTH-1:0],
                       pick_line - LINE_ONE,
                       pick_target_up, pick_target_down}),
                .copy_q   (event_copy_word[event_copy_idx*EVENT_COPY_WIDTH +: EVENT_COPY_WIDTH])
            );
        end
    endgenerate
    genvar stream_card_idx;
    generate
        for (stream_card_idx = 0; stream_card_idx < NUM_CARDS; stream_card_idx = stream_card_idx + 1) begin : g_stream_card
            assign prev_wrote_card[stream_card_idx]  = prev_card_mask_q[stream_card_idx];
            assign card_allocate[stream_card_idx] = allocate_card & victim_card_onehot[stream_card_idx];
            l1d_pf3_stream_card #(
                .BANKS         (BANKS),
                .PAGE_TAG_WIDTH      (PAGE_TAG_WIDTH),
                .PAGE_NUMBER_WIDTH (PAGE_NUMBER_WIDTH),
                .LINE_IN_PAGE_WIDTH      (LINE_IN_PAGE_WIDTH),
                .CONFIDENCE_WIDTH     (CONFIDENCE_WIDTH),
                .CONFIDENCE_START    (CONFIDENCE_START),
                .CONFIDENCE_MAX   (CONFIDENCE_MAX),
                .NUM_RECENT_KEYS   (NUM_RECENT_KEYS),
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
                .event_line       (event_copy_word[(stream_card_idx/CARDS_PER_COPY)*EVENT_COPY_WIDTH + 4*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH]),
                .event_line_plus_one    (event_copy_word[(stream_card_idx/CARDS_PER_COPY)*EVENT_COPY_WIDTH + 3*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH]),
                .event_line_minus_one    (event_copy_word[(stream_card_idx/CARDS_PER_COPY)*EVENT_COPY_WIDTH + 2*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH]),
                .event_line_is_last        (event_line_is_last_q),
                .event_line_is_first        (event_line_is_first_q),
                .event_target_up     (event_copy_word[(stream_card_idx/CARDS_PER_COPY)*EVENT_COPY_WIDTH + LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH]),
                .event_target_down     (event_copy_word[(stream_card_idx/CARDS_PER_COPY)*EVENT_COPY_WIDTH +: LINE_IN_PAGE_WIDTH]),
                .event_miss_or_pf_hit       (event_miss_or_pf_hit_q),
                .prev_wrote_card     (prev_wrote_card[stream_card_idx]),
                .same_tag_as_prev (event_copy_word[(stream_card_idx/CARDS_PER_COPY)*EVENT_COPY_WIDTH + 5*LINE_IN_PAGE_WIDTH + 3]),
                .same_line_as_prev     (event_copy_word[(stream_card_idx/CARDS_PER_COPY)*EVENT_COPY_WIDTH + 5*LINE_IN_PAGE_WIDTH + 2]),
                .line_up_from_prev       (event_copy_word[(stream_card_idx/CARDS_PER_COPY)*EVENT_COPY_WIDTH + 5*LINE_IN_PAGE_WIDTH + 1]),
                .line_down_from_prev       (event_copy_word[(stream_card_idx/CARDS_PER_COPY)*EVENT_COPY_WIDTH + 5*LINE_IN_PAGE_WIDTH]),
                .allocate_en      (card_allocate[stream_card_idx]),
                .prev_tag         (prev_tag_q),
                .prev_page        (prev_page_q),
                .prev_line        (prev_line_q),
                .prev_line_plus_one_wide    (prev_line_plus_one_wide_q),
                .prev_target_down      (prev_target_down_q),
                .prev_store       (prev_store_q),
                .scan_idle     (~scan_sel_vld_q),
                .scan_sel      (scan_sel_onehot_q[stream_card_idx]),
                .offer_slot_go       (offer_slot_go_copies[stream_card_idx/CARDS_PER_COPY]),
                .recent_tag_match (recent_tag_match),
                .event_line_plus_one_duplicate     (event_line_plus_one_duplicate),
                .event_line_minus_one_duplicate     (event_line_minus_one_duplicate),
                .recent_line_plus_one    (recent_line_plus_one_q),
                .recent_line_minus_one    (recent_line_minus_one_q),
                .recent_tag    (recent_tag_q),
                .recent_vld    (recent_vld_q),
                .event_hit           (card_hit[stream_card_idx]),
                .pend_out      (card_pend[stream_card_idx]),
                .victim_class_out     (card_victim_class[stream_card_idx*NUM_VICTIM_CLASSES +: NUM_VICTIM_CLASSES]),
                .direct_vld       (card_direct_vld[stream_card_idx]),
                .direct_from_event       (card_direct_from_event[stream_card_idx]),
                .direct_step_up        (card_direct_step_up[stream_card_idx]),
                .direct_kept_line        (card_direct_kept_line[stream_card_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH]),
                .direct_kept_line_plus_one     (card_kept_line_plus_one[stream_card_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH]),
                .direct_kept_line_minus_one     (card_kept_line_minus_one[stream_card_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH]),
                .direct_duplicate       (card_direct_duplicate[stream_card_idx]),
                .direct_store     (card_direct_store[stream_card_idx]),
                .scan_go       (card_scan_go[stream_card_idx]),
                .scan_line     (card_scan_line[stream_card_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH]),
                .scan_line_plus_one      (card_scan_line_plus_one[stream_card_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH]),
                .scan_line_minus_one      (card_scan_line_minus_one[stream_card_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH]),
                .scan_duplicate      (card_scan_duplicate[stream_card_idx]),
                .page_out      (card_page[stream_card_idx*PAGE_NUMBER_WIDTH +: PAGE_NUMBER_WIDTH]),
                .tag_out       (card_tag[stream_card_idx*PAGE_TAG_WIDTH +: PAGE_TAG_WIDTH]),
                .store_out     (card_store[stream_card_idx])
            );
        end
    endgenerate
    assign any_card_hit = |card_hit;
    assign allocate_card   = event_vld_q & ~any_card_hit & event_miss_q;
    always @* begin : class_card_mask_proc
        integer card_idx;
        integer class_idx;
        for (class_idx = 0; class_idx < NUM_VICTIM_CLASSES; class_idx = class_idx + 1) begin
            for (card_idx = 0; card_idx < NUM_CARDS; card_idx = card_idx + 1) begin
                class_card_mask[class_idx*NUM_CARDS + card_idx] =
                    card_victim_class[card_idx*NUM_VICTIM_CLASSES + class_idx];
            end
        end
    end
    genvar victim_class_idx;
    generate
        for (victim_class_idx = 0; victim_class_idx < NUM_VICTIM_CLASSES; victim_class_idx = victim_class_idx + 1) begin : g_victim_class
            l1d_pf3_ffs #(.WIDTH (NUM_CARDS)) u_class_first_card (
                .in_bits  (class_card_mask[victim_class_idx*NUM_CARDS +: NUM_CARDS]),
                .lowest_onehot  (class_first_card[victim_class_idx*NUM_CARDS +: NUM_CARDS]),
                .second_lowest_onehot (),
                .any_set (class_has_card[victim_class_idx]),
                .two_or_more_set ()
            );
        end
    endgenerate
    always @* begin : victim_card_proc
        integer class_idx;
        lower_class_has_card[0] = 1'b0;
        for (class_idx = 1; class_idx < NUM_VICTIM_CLASSES; class_idx = class_idx + 1) begin
            lower_class_has_card[class_idx] = lower_class_has_card[class_idx-1]
                | class_has_card[class_idx-1];
        end
        victim_card_onehot = {NUM_CARDS{1'b0}};
        for (class_idx = 0; class_idx < NUM_VICTIM_CLASSES; class_idx = class_idx + 1) begin
            victim_card_onehot = victim_card_onehot | (class_first_card[class_idx*NUM_CARDS +: NUM_CARDS]
                               & {NUM_CARDS{~lower_class_has_card[class_idx]}});
        end
    end
    l1d_pf3_keep_or #(.TERMS (NUM_CARDS)) u_direct_event_or (
        .keep_terms   (card_hit),
        .drop_terms (~card_direct_from_event),
        .any_kept  (direct_from_event)
    );
    assign offer_slot_free = ~offer_valid_copies[BANKS+2] & ~offer_held;
    assign scan_take = offer_slot_free & pf_enable;
    always @* begin : offer_select_proc
        integer card_idx;
        scan_go    = 1'b0;
        scan_line  = {LINE_IN_PAGE_WIDTH{1'b0}};
        scan_duplicate   = 1'b0;
        scan_page  = {PAGE_NUMBER_WIDTH{1'b0}};
        scan_tag   = {PAGE_TAG_WIDTH{1'b0}};
        scan_store = 1'b0;
        direct_step_up    = 1'b0;
        direct_kept_line    = {LINE_IN_PAGE_WIDTH{1'b0}};
        direct_kept_plus_one = {LINE_IN_PAGE_WIDTH{1'b0}};
        direct_kept_minus_one = {LINE_IN_PAGE_WIDTH{1'b0}};
        scan_line_plus_one   = {LINE_IN_PAGE_WIDTH{1'b0}};
        scan_line_minus_one   = {LINE_IN_PAGE_WIDTH{1'b0}};
        direct_store = 1'b0;
        for (card_idx = 0; card_idx < NUM_CARDS; card_idx = card_idx + 1) begin
            scan_go    = scan_go | card_scan_go[card_idx];
            scan_line  = scan_line | ({LINE_IN_PAGE_WIDTH{scan_sel_onehot_q[card_idx]}}
                      & card_scan_line[card_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH]);
            scan_line_plus_one   = scan_line_plus_one | ({LINE_IN_PAGE_WIDTH{scan_sel_onehot_q[card_idx]}}
                      & card_scan_line_plus_one[card_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH]);
            scan_line_minus_one   = scan_line_minus_one | ({LINE_IN_PAGE_WIDTH{scan_sel_onehot_q[card_idx]}}
                      & card_scan_line_minus_one[card_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH]);
            scan_duplicate   = scan_duplicate | (scan_sel_onehot_q[card_idx] & card_scan_duplicate[card_idx]);
            scan_page  = scan_page | ({PAGE_NUMBER_WIDTH{scan_sel_onehot_q[card_idx]}}
                      & card_page[card_idx*PAGE_NUMBER_WIDTH +: PAGE_NUMBER_WIDTH]);
            scan_tag   = scan_tag | ({PAGE_TAG_WIDTH{scan_sel_onehot_q[card_idx]}}
                      & card_tag[card_idx*PAGE_TAG_WIDTH +: PAGE_TAG_WIDTH]);
            scan_store = scan_store | (scan_sel_onehot_q[card_idx] & card_store[card_idx]);
            direct_step_up    = direct_step_up | (card_hit[card_idx] & card_direct_step_up[card_idx]);
            direct_kept_line    = direct_kept_line | ({LINE_IN_PAGE_WIDTH{card_hit[card_idx]}}
                      & card_direct_kept_line[card_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH]);
            direct_kept_plus_one = direct_kept_plus_one | ({LINE_IN_PAGE_WIDTH{card_hit[card_idx]}}
                      & card_kept_line_plus_one[card_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH]);
            direct_kept_minus_one = direct_kept_minus_one | ({LINE_IN_PAGE_WIDTH{card_hit[card_idx]}}
                      & card_kept_line_minus_one[card_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH]);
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
        scan_pick_onehot  = {NUM_CARDS{1'b0}};
        scan_pick_seen = 1'b0;
        for (card_idx = 0; card_idx < NUM_CARDS; card_idx = card_idx + 1) begin
            if (scan_search_base[card_idx] && !scan_pick_seen) begin
                scan_pick_onehot[card_idx] = 1'b1;
                scan_pick_seen          = 1'b1;
            end
        end
        scan_mask_next = {NUM_CARDS{1'b0}};
        scan_pick_seen  = 1'b0;
        for (card_idx = 0; card_idx < NUM_CARDS; card_idx = card_idx + 1) begin
            scan_mask_next[card_idx] = scan_pick_seen;
            scan_pick_seen            = scan_pick_seen | scan_pick_onehot[card_idx];
        end
    end
    always @(posedge clk) begin : s2_reg_proc
        if (rst || !pf_enable) begin
            scan_sel_vld_q <= 1'b0;
            scan_sel_onehot_q     <= {NUM_CARDS{1'b0}};
            round_robin_mask_q <= {NUM_CARDS{1'b1}};
            direct_vld_q    <= {NUM_CARDS{1'b0}};
            direct_duplicate_q    <= {NUM_CARDS{1'b0}};
            scan_duplicate_q    <= 1'b0;
            prev_card_mask_q   <= {NUM_CARDS{1'b0}};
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
    l1d_pf3_rep #(.WIDTH(NUM_SCAN_GO_COPIES), .HAS_RESET(1), .HAS_LOAD_EN(0)) u_scan_go_reg (
        .clk (clk),
        .rst (rst | ~pf_enable),
        .load_en  (1'b1),
        .stage_value   ({NUM_SCAN_GO_COPIES{scan_take & scan_go}}),
        .copy_q   (scan_go_copies)
    );
    assign scan_offer       = scan_go_copies[0] & ~scan_duplicate_q;
    assign scan_offer_copy     = scan_go_copies[1] & ~scan_duplicate_q;
    assign direct_offer       = direct_vld_q & ~direct_duplicate_q;
    assign offer_flags   = {scan_offer, direct_offer};
    assign offer_flags_copy = {scan_offer_copy, direct_offer};
    genvar offer_copy_idx;
    generate
        for (offer_copy_idx = 0; offer_copy_idx < NUM_OFFER_COPIES; offer_copy_idx = offer_copy_idx + 1) begin : g_offer_copy
            l1d_pf3_or_rows #(.ROW_WIDTH (1), .ROWS (NUM_CARDS + 1)) u_offer_valid_or (
                .rows   ((offer_copy_idx <= BANKS) ? offer_flags : offer_flags_copy),
                .rows_or (offer_valid_copies[offer_copy_idx])
            );
        end
    endgenerate
    assign candidate_valid    = offer_valid_copies[0];
    assign candidate_valid_data = offer_valid_copies[BANKS+1:1];
    assign candidate_line   = {{PAD_WIDTH{1'b0}}, (scan_go_copies[2] ? scan_page_q : prev_page_q),
                          offer_line};
    assign candidate_unique = scan_go_copies[2] ? scan_store_q : direct_store_q;
    assign candidate_line_scan   = {{PAD_WIDTH{1'b0}}, scan_page_q, scan_line_q};
    assign candidate_line_direct = {{PAD_WIDTH{1'b0}}, prev_page_q, direct_line_q};
    assign candidate_pick_scan   = scan_go_copies[4];
    always @* begin : bank_proc
        integer bank_idx;
        for (bank_idx = 0; bank_idx < BANKS; bank_idx = bank_idx + 1) begin
            candidate_bank[bank_idx] = (offer_line[BANK_WIDTH-1:0] == bank_idx[BANK_WIDTH-1:0]);
        end
    end
    always @(posedge clk) begin : recent_key_proc
        if (rst || !pf_enable) begin
            recent_vld_q <= {NUM_RECENT_KEYS{1'b0}};
        end
        else if (offer_valid_copies[BANKS+3]) begin
            recent_vld_q <= {recent_vld_q[NUM_RECENT_KEYS-2:0], 1'b1};
        end
        if (offer_valid_copies[BANKS+3]) begin
            recent_tag_q  <= {recent_tag_q[(NUM_RECENT_KEYS-1)*PAGE_TAG_WIDTH-1:0], offer_tag};
        end
        if (offer_valid_copies[BANKS+4]) begin
            recent_line_q <= {recent_line_q[(NUM_RECENT_KEYS-1)*LINE_IN_PAGE_WIDTH-1:0], offer_line};
        end
        if (offer_valid_copies[BANKS+5]) begin
            recent_line_plus_one_q  <= {recent_line_plus_one_q[(NUM_RECENT_KEYS-1)*LINE_IN_PAGE_WIDTH-1:0], offer_line_plus_one};
        end
        if (offer_valid_copies[BANKS+6]) begin
            recent_line_minus_one_q  <= {recent_line_minus_one_q[(NUM_RECENT_KEYS-1)*LINE_IN_PAGE_WIDTH-1:0], offer_line_minus_one};
        end
    end
endmodule
`default_nettype wire
`endif
