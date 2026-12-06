`ifndef L1D_PF3_STREAM_CARD_V
`define L1D_PF3_STREAM_CARD_V
`default_nettype none
module l1d_pf3_stream_card #(
    parameter BANKS         = 4,
    parameter PAGE_TAG_WIDTH      = 12,
    parameter PAGE_NUMBER_WIDTH = 44,
    parameter LINE_IN_PAGE_WIDTH      = 6,
    parameter CONFIDENCE_WIDTH     = 2,
    parameter CONFIDENCE_START    = 2,
    parameter CONFIDENCE_MAX   = 3,
    parameter NUM_RECENT_KEYS   = 4,
    parameter LEAD_DEPTH      = 4
) (
    input  wire                      clk,
    input  wire                      rst,
    input  wire                      flush,
    input  wire [BANKS-1:0]             lane_pick_onehot,
    input  wire [BANKS*PAGE_TAG_WIDTH-1:0]       lane_page_tag,
    input  wire [BANKS*LINE_IN_PAGE_WIDTH-1:0]       lane_line,
    input  wire [BANKS*(LINE_IN_PAGE_WIDTH+1)-1:0]   lane_line_plus_one,
    input  wire [BANKS-1:0]             push_valid,
    input  wire [BANKS*PAGE_TAG_WIDTH-1:0] push_page_tag,
    input  wire                      event_vld,
    input  wire [PAGE_NUMBER_WIDTH-1:0]     event_page,
    input  wire [LINE_IN_PAGE_WIDTH-1:0]          event_line,
    input  wire [LINE_IN_PAGE_WIDTH-1:0]          event_line_plus_one,
    input  wire [LINE_IN_PAGE_WIDTH-1:0]          event_line_minus_one,
    input  wire                      event_line_is_last,
    input  wire                      event_line_is_first,
    input  wire                      event_miss_or_pf_hit,
    input  wire                      prev_wrote_card,
    input  wire                      same_tag_as_prev,
    input  wire                      same_line_as_prev,
    input  wire                      line_up_from_prev,
    input  wire                      line_down_from_prev,
    input  wire                      allocate_en,
    input  wire [PAGE_TAG_WIDTH-1:0]          prev_tag,
    input  wire [PAGE_NUMBER_WIDTH-1:0]     prev_page,
    input  wire [LINE_IN_PAGE_WIDTH-1:0]          prev_line,
    input  wire [LINE_IN_PAGE_WIDTH:0]            prev_line_plus_one_wide,
    input  wire                      prev_store,
    input  wire                      scan_idle,
    input  wire                      scan_sel,
    input  wire                      offer_slot_go,
    input  wire [NUM_RECENT_KEYS-1:0]       recent_tag_match,
    input  wire                      event_line_plus_one_duplicate,
    input  wire                      event_line_minus_one_duplicate,
    input  wire [NUM_RECENT_KEYS*LINE_IN_PAGE_WIDTH-1:0] recent_line_plus_one,
    input  wire [NUM_RECENT_KEYS*LINE_IN_PAGE_WIDTH-1:0] recent_line_minus_one,
    input  wire [NUM_RECENT_KEYS*PAGE_TAG_WIDTH-1:0] recent_tag,
    input  wire [NUM_RECENT_KEYS-1:0]       recent_vld,
    output wire                      event_hit,
    output wire                      pend_out,
    output wire [CONFIDENCE_MAX+1:0]       victim_class_out,
    output wire                      direct_vld,
    output wire                      direct_from_event,
    output wire                      direct_step_up,
    output wire [LINE_IN_PAGE_WIDTH-1:0]          direct_kept_line,
    output wire [LINE_IN_PAGE_WIDTH-1:0]          direct_kept_line_plus_one,
    output wire [LINE_IN_PAGE_WIDTH-1:0]          direct_kept_line_minus_one,
    output wire                      direct_duplicate,
    output wire                      direct_store,
    output wire                      scan_go,
    output wire [LINE_IN_PAGE_WIDTH-1:0]          scan_line,
    output wire [LINE_IN_PAGE_WIDTH-1:0]          scan_line_plus_one,
    output wire [LINE_IN_PAGE_WIDTH-1:0]          scan_line_minus_one,
    output wire                      scan_duplicate,
    output wire [PAGE_NUMBER_WIDTH-1:0]     page_out,
    output wire [PAGE_TAG_WIDTH-1:0]          tag_out,
    output wire                      store_out
);
    localparam [CONFIDENCE_WIDTH-1:0] CONFIDENCE_START_VALUE  = CONFIDENCE_START;
    localparam [CONFIDENCE_WIDTH-1:0] CONFIDENCE_MAX_VALUE = CONFIDENCE_MAX;
    localparam [CONFIDENCE_WIDTH-1:0] CONFIDENCE_ONE   = 1;
    localparam [LINE_IN_PAGE_WIDTH-1:0]  LINE_ONE    = 1;
    localparam [LINE_IN_PAGE_WIDTH-1:0]  LINE_TWO    = 2;
    localparam NUM_VICTIM_CLASSES = CONFIDENCE_MAX + 2;
    localparam [NUM_VICTIM_CLASSES-1:0] CLASS_FREE = 1;
    localparam [NUM_VICTIM_CLASSES-1:0] CLASS_NEW  = 2;
    localparam LEAD_WIDTH = LINE_IN_PAGE_WIDTH + 1;
    localparam [LEAD_WIDTH-1:0] LEAD_ZERO  = 0;
    localparam [LEAD_WIDTH-1:0] LEAD_ONE   = 1;
    localparam [LEAD_WIDTH-1:0] LEAD_MINUS_ONE = {LEAD_WIDTH{1'b1}};
    localparam signed [LEAD_WIDTH-1:0] LEAD_TARGET_UP     = LEAD_DEPTH;
    localparam signed [LEAD_WIDTH-1:0] LEAD_TARGET_DOWN   = -LEAD_DEPTH;
    localparam signed [LEAD_WIDTH-1:0] LEAD_STEP_UP       = LEAD_DEPTH + 1;
    localparam signed [LEAD_WIDTH-1:0] LEAD_STEP_DOWN     = -(LEAD_DEPTH + 1);
    localparam LEAD_FLAGS_WIDTH = 4;
    localparam AHEAD_FLAGS_WIDTH = 2;
    localparam [LINE_IN_PAGE_WIDTH-1:0] LINE_LAST = {LINE_IN_PAGE_WIDTH{1'b1}};
    localparam LEAD_STATE_WIDTH = LEAD_FLAGS_WIDTH + LEAD_WIDTH + 2;
    localparam [LEAD_FLAGS_WIDTH-1:0] LEAD_FLAGS_OF_ZERO = {($signed(LEAD_ZERO) >= LEAD_STEP_UP),
                                                       ($signed(LEAD_ZERO) <= LEAD_STEP_DOWN),
                                                       ($signed(LEAD_ZERO) >= LEAD_TARGET_UP),
                                                       ($signed(LEAD_ZERO) <= LEAD_TARGET_DOWN)};
    localparam [LEAD_STATE_WIDTH-1:0] LEAD_STATE_ALLOCATED = {LEAD_FLAGS_OF_ZERO, 1'b1, 1'b1, LEAD_ZERO};
    function [LEAD_FLAGS_WIDTH-1:0] lead_flags_of;
        input [LEAD_WIDTH-1:0] lead_value;
        begin
            lead_flags_of = {($signed(lead_value) >= LEAD_STEP_UP),
                             ($signed(lead_value) <= LEAD_STEP_DOWN),
                             ($signed(lead_value) >= LEAD_TARGET_UP),
                             ($signed(lead_value) <= LEAD_TARGET_DOWN)};
        end
    endfunction
    function [AHEAD_FLAGS_WIDTH-1:0] ahead_flags_of;
        input [LINE_IN_PAGE_WIDTH-1:0] line_value;
        begin
            ahead_flags_of = {(line_value == LINE_LAST),
                              (line_value == {LINE_IN_PAGE_WIDTH{1'b0}})};
        end
    endfunction
    reg                   valid_q;
    reg  [PAGE_TAG_WIDTH-1:0]      tag_q;
    reg  [PAGE_NUMBER_WIDTH-1:0] page_q;
    reg  [LINE_IN_PAGE_WIDTH-1:0]      last_line_q;
    reg  [LINE_IN_PAGE_WIDTH:0]        last_line_plus_one_q;
    reg                   direction_up_q;
    reg  [CONFIDENCE_WIDTH-1:0]     confidence_q;
    reg  [NUM_VICTIM_CLASSES-1:0]       victim_class_q;
    reg  [NUM_VICTIM_CLASSES-1:0]       victim_class_next;
    reg  [CONFIDENCE_WIDTH-1:0]     confidence_next;
    reg  [CONFIDENCE_WIDTH-1:0]     class_confidence;
    reg  [LINE_IN_PAGE_WIDTH-1:0]      ahead_line_q;
    reg  [LINE_IN_PAGE_WIDTH-1:0]      ahead_line_n_q;
    reg                   store_q;
    reg                   pend_q;
    reg  [LEAD_WIDTH-1:0]     lead_q;
    reg                   behind_up_q;
    reg                   behind_down_q;
    reg  [AHEAD_FLAGS_WIDTH-1:0] ahead_flags_q;
    reg  [LEAD_FLAGS_WIDTH-1:0]  lead_flags_q;
    reg                   allocate_view_q;
    reg                   allocate_view_n_q;
    wire                  allocate_data_view;
    wire                  allocate_next;
    wire                  view_valid;
    wire [PAGE_TAG_WIDTH-1:0]      view_tag;
    wire [PAGE_NUMBER_WIDTH-1:0] view_page;
    wire [LINE_IN_PAGE_WIDTH-1:0]      view_last_line;
    wire [LINE_IN_PAGE_WIDTH:0]        view_last_line_plus_one;
    wire                  view_direction_up;
    wire [CONFIDENCE_WIDTH-1:0]     view_confidence;
    wire [LINE_IN_PAGE_WIDTH-1:0]      view_ahead_line;
    wire                  view_store;
    wire                  view_pend;
    reg                   s1_tag_hit_q;
    reg                   s1_same_line_q;
    reg                   s1_line_up_q;
    reg                   s1_line_down_q;
    reg  [BANKS-1:0]         lane_tag_hit;
    reg  [BANKS-1:0]         lane_same_line;
    reg  [BANKS-1:0]         lane_line_up;
    reg  [BANKS-1:0]         lane_line_down;
    reg  [BANKS-1:0]         push_lane_hit;
    reg                      push_q;
    wire                  same_line;
    wire                  line_up;
    wire                  line_down;
    wire                  behind_up;
    wire                  behind_down;
    wire                  confidence_zero;
    wire                  step_up;
    wire                  step_down;
    wire                  step_in_direction;
    wire                  step_against_direction;
    wire                  ahead_passed;
    reg  [CONFIDENCE_WIDTH-1:0]     new_confidence;
    reg                   new_direction_up;
    wire                  new_pend;
    wire                  confidence_on_view;
    wire                  push_set;
    wire                  pend_kept;
    wire [LINE_IN_PAGE_WIDTH-1:0]      ahead_plus_one;
    wire [LINE_IN_PAGE_WIDTH-1:0]      ahead_minus_one;
    wire [LINE_IN_PAGE_WIDTH-1:0]      ahead_plus_two;
    wire [LINE_IN_PAGE_WIDTH-1:0]      ahead_minus_two;
    wire [LINE_IN_PAGE_WIDTH:0]        ahead_plus_one_sum;
    wire [LINE_IN_PAGE_WIDTH:0]        ahead_plus_two_sum;
    wire [LINE_IN_PAGE_WIDTH-1:0]      event_next_line;
    wire                  event_leaves_page;
    wire                  event_next_duplicate;
    wire                  kept_direction_up;
    wire [LINE_IN_PAGE_WIDTH-1:0]      kept_next_line;
    wire                  kept_done;
    wire                  kept_next_duplicate;
    wire [LINE_IN_PAGE_WIDTH-1:0]      kept_next_plus_one;
    wire [LINE_IN_PAGE_WIDTH-1:0]      kept_next_minus_one;
    wire                  direct_wanted;
    wire                  make_from_event;
    wire                  make_from_kept;
    wire                  direct_make;
    wire [LINE_IN_PAGE_WIDTH:0]        pend_ahead_next;
    wire [AHEAD_FLAGS_WIDTH-1:0] ahead_flags_now;
    wire [AHEAD_FLAGS_WIDTH-1:0] ahead_flags_plus_one;
    wire [AHEAD_FLAGS_WIDTH-1:0] ahead_flags_minus_one;
    wire [AHEAD_FLAGS_WIDTH-1:0] view_ahead_flags;
    wire [AHEAD_FLAGS_WIDTH-1:0] event_next_flags;
    wire [AHEAD_FLAGS_WIDTH-1:0] event_line_flags;
    wire [AHEAD_FLAGS_WIDTH-1:0] kept_next_flags;
    wire [AHEAD_FLAGS_WIDTH-1:0] scan_next_flags;
    wire [AHEAD_FLAGS_WIDTH-1:0] ahead_flags_next_event;
    wire [AHEAD_FLAGS_WIDTH-1:0] ahead_flags_if_go;
    wire [AHEAD_FLAGS_WIDTH-1:0] ahead_flags_next_other;
    wire [AHEAD_FLAGS_WIDTH-1:0] ahead_flags_next;
    wire                  event_path_hit;
    wire [LINE_IN_PAGE_WIDTH-1:0]      ahead_next_event;
    wire                  pend_next_event;
    wire [LINE_IN_PAGE_WIDTH-1:0]      ahead_next_other;
    wire                  pend_next_other;
    wire [LINE_IN_PAGE_WIDTH-1:0]      ahead_other_if_go;
    wire                  pend_other_if_go;
    wire                  pend_other_if_stop;
    wire                  ahead_at_target;
    wire                  scan_done;
    wire [LINE_IN_PAGE_WIDTH-1:0]      ahead_next_line;
    wire                  use_event_line;
    wire                  ahead_is_last;
    wire                  ahead_is_first;
    wire                  ahead_reached_up;
    wire                  ahead_reached_down;
    wire                  kept_done_up;
    wire                  kept_done_down;
    reg                   ahead_plus_one_duplicate;
    reg                   ahead_minus_one_duplicate;
    reg                   own_ahead_plus_one_duplicate;
    reg                   own_ahead_minus_one_duplicate;
    reg                   scan_line_duplicate;
    wire [LEAD_WIDTH-1:0]       lead_view;
    wire [LEAD_WIDTH-1:0]       lead_plus_one;
    wire [LEAD_WIDTH:0]         lead_plus_one_sum;
    wire [LEAD_WIDTH-1:0]       lead_minus_one;
    wire                    lead_negative;
    wire                    lead_is_zero;
    wire                    lead_is_one;
    wire                    lead_is_minus_one;
    wire [LEAD_STATE_WIDTH-1:0] lead_state_same;
    wire [LEAD_STATE_WIDTH-1:0] lead_state_up;
    wire [LEAD_STATE_WIDTH-1:0] lead_state_down;
    wire [LEAD_STATE_WIDTH-1:0] lead_state_ahead;
    wire [LEAD_STATE_WIDTH-1:0] lead_state_kept_go;
    wire [LEAD_STATE_WIDTH-1:0] lead_state_kept_stay;
    wire [LEAD_STATE_WIDTH-1:0] lead_state_if_go;
    wire [LEAD_STATE_WIDTH-1:0] lead_state_if_stop;
    wire [LEAD_STATE_WIDTH-1:0] lead_state_if_other;
    wire [LEAD_STATE_WIDTH-1:0] lead_state_if_event;
    wire [LEAD_STATE_WIDTH-1:0] lead_state_next;
    wire [LEAD_STATE_WIDTH-1:0] lead_state_write;
    assign allocate_next = allocate_en & ~flush;
    always @(posedge clk) begin : allocate_view_proc
        if (rst) begin
            allocate_view_q   <= 1'b0;
            allocate_view_n_q <= 1'b1;
        end
        else begin
            allocate_view_q   <= allocate_next;
            allocate_view_n_q <= ~allocate_next;
        end
    end
    assign allocate_data_view = ~allocate_view_n_q;
    assign view_valid   = valid_q | allocate_view_q;
    assign view_tag     = allocate_view_q ? prev_tag      : tag_q;
    assign view_page    = allocate_data_view ? prev_page     : page_q;
    assign view_last_line    = allocate_view_q ? prev_line     : last_line_q;
    assign view_last_line_plus_one = allocate_view_q ? prev_line_plus_one_wide : last_line_plus_one_q;
    assign view_direction_up     = allocate_data_view ? 1'b0       : direction_up_q;
    assign view_confidence    = confidence_q;
    assign view_ahead_line   = allocate_data_view ? prev_line     : ahead_line_q;
    assign view_store   = allocate_data_view ? prev_store    : store_q;
    assign view_pend    = pend_q;
    always @* begin : s1_compare_proc
        integer lane_idx;
        for (lane_idx = 0; lane_idx < BANKS; lane_idx = lane_idx + 1) begin
            lane_tag_hit[lane_idx]  = view_valid
                & (view_tag == lane_page_tag[lane_idx*PAGE_TAG_WIDTH +: PAGE_TAG_WIDTH]);
            lane_same_line[lane_idx] = (view_last_line == lane_line[lane_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH]);
            lane_line_up[lane_idx]   = ({1'b0, lane_line[lane_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH]}
                                   == view_last_line_plus_one);
            lane_line_down[lane_idx]   = (lane_line_plus_one[lane_idx*(LINE_IN_PAGE_WIDTH+1) +: LINE_IN_PAGE_WIDTH+1]
                                   == {1'b0, view_last_line});
            push_lane_hit[lane_idx] = push_valid[lane_idx] & view_valid
                & (view_tag == push_page_tag[lane_idx*PAGE_TAG_WIDTH +: PAGE_TAG_WIDTH]);
        end
    end
    always @(posedge clk) begin : push_reg_proc
        if (rst) begin
            push_q <= 1'b0;
        end
        else begin
            push_q <= (|push_lane_hit) & ~flush;
        end
    end
    always @(posedge clk) begin : s1_reg_proc
        s1_tag_hit_q  <= |(lane_pick_onehot & lane_tag_hit);
        s1_same_line_q <= |(lane_pick_onehot & lane_same_line);
        s1_line_up_q   <= |(lane_pick_onehot & lane_line_up);
        s1_line_down_q   <= |(lane_pick_onehot & lane_line_down);
    end
    assign event_hit    = event_vld & (prev_wrote_card ? same_tag_as_prev : s1_tag_hit_q);
    assign same_line = prev_wrote_card ? same_line_as_prev : s1_same_line_q;
    assign line_up   = prev_wrote_card ? line_up_from_prev   : s1_line_up_q;
    assign line_down   = prev_wrote_card ? line_down_from_prev   : s1_line_down_q;
    assign behind_up = behind_up_q;
    assign behind_down = behind_down_q;
    assign confidence_zero   = (view_confidence == {CONFIDENCE_WIDTH{1'b0}});
    assign step_up      = line_up & (confidence_zero | direction_up_q);
    assign step_down      = line_down & (confidence_zero | ~direction_up_q);
    assign step_in_direction      = step_up | step_down;
    assign step_against_direction      = (line_up | line_down) & ~step_in_direction;
    assign ahead_passed = line_up ? behind_up : behind_down;
    always @* begin : step_rule_proc
        if (same_line) begin
            new_confidence  = view_confidence;
            new_direction_up   = view_direction_up;
        end
        else if (step_in_direction) begin
            new_confidence  = (view_confidence == CONFIDENCE_MAX_VALUE) ? view_confidence : (view_confidence + CONFIDENCE_ONE);
            new_direction_up   = line_up;
        end
        else if (step_against_direction) begin
            new_confidence  = {CONFIDENCE_WIDTH{1'b0}};
            new_direction_up   = line_up;
        end
        else begin
            new_confidence  = {CONFIDENCE_WIDTH{1'b0}};
            new_direction_up   = 1'b0;
        end
    end
    assign new_pend = (new_confidence >= CONFIDENCE_START_VALUE) & (event_miss_or_pf_hit | push_q | view_pend);
    assign confidence_on_view = (view_confidence >= CONFIDENCE_START_VALUE);
    assign push_set           = push_q & confidence_on_view;
    assign pend_kept          = view_pend | push_set;
    assign ahead_plus_one_sum = {1'b0, ahead_line_q} + {1'b0, LINE_ONE};
    assign ahead_plus_two_sum = {1'b0, ahead_line_q} + {1'b0, LINE_TWO};
    assign ahead_plus_one = ahead_plus_one_sum[LINE_IN_PAGE_WIDTH-1:0];
    assign ahead_minus_one = ahead_line_q - LINE_ONE;
    assign ahead_plus_two = ahead_plus_two_sum[LINE_IN_PAGE_WIDTH-1:0];
    assign ahead_minus_two = ahead_line_q - LINE_TWO;
    always @* begin : duplicate_proc
        integer key_idx;
        ahead_plus_one_duplicate  = 1'b0;
        ahead_minus_one_duplicate  = 1'b0;
        own_ahead_plus_one_duplicate = 1'b0;
        own_ahead_minus_one_duplicate = 1'b0;
        for (key_idx = 0; key_idx < NUM_RECENT_KEYS; key_idx = key_idx + 1) begin
            ahead_plus_one_duplicate = ahead_plus_one_duplicate | (recent_vld[key_idx] & recent_tag_match[key_idx]
                & (recent_line_minus_one[key_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH] == ~ahead_line_n_q));
            ahead_minus_one_duplicate = ahead_minus_one_duplicate | (recent_vld[key_idx] & recent_tag_match[key_idx]
                & (recent_line_plus_one[key_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH] == ~ahead_line_n_q));
            own_ahead_plus_one_duplicate = own_ahead_plus_one_duplicate | (recent_vld[key_idx]
                & (recent_tag[key_idx*PAGE_TAG_WIDTH +: PAGE_TAG_WIDTH] == tag_q)
                & (recent_line_minus_one[key_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH] == ~ahead_line_n_q));
            own_ahead_minus_one_duplicate = own_ahead_minus_one_duplicate | (recent_vld[key_idx]
                & (recent_tag[key_idx*PAGE_TAG_WIDTH +: PAGE_TAG_WIDTH] == tag_q)
                & (recent_line_plus_one[key_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH] == ~ahead_line_n_q));
        end
    end
    assign use_event_line = ~same_line & (~step_in_direction | (view_confidence < CONFIDENCE_START_VALUE) | ahead_passed);
    assign ahead_is_last     = ahead_flags_q[1];
    assign ahead_is_first    = ahead_flags_q[0];
    assign kept_done_up   = ahead_is_last  | lead_flags_q[3];
    assign kept_done_down = ahead_is_first | lead_flags_q[2];
    assign event_next_line = line_up ? event_line_plus_one : event_line_minus_one;
    assign event_leaves_page = line_up ? event_line_is_last : event_line_is_first;
    assign event_next_duplicate  = line_up ? event_line_plus_one_duplicate : event_line_minus_one_duplicate;
    assign kept_direction_up = same_line ? direction_up_q : line_up;
    assign kept_next_line  = kept_direction_up ? ahead_plus_one : ahead_minus_one;
    assign kept_done  = same_line ? ahead_at_target : (line_up ? kept_done_up : kept_done_down);
    assign kept_next_duplicate   = kept_direction_up ? ahead_plus_one_duplicate : ahead_minus_one_duplicate;
    assign kept_next_plus_one   = kept_direction_up ? ahead_plus_two : ahead_line_q;
    assign kept_next_minus_one   = kept_direction_up ? ahead_line_q : ahead_minus_two;
    assign direct_wanted  = event_hit & new_pend & scan_idle;
    assign make_from_event    = direct_wanted & ~event_leaves_page;
    assign make_from_kept    = direct_wanted & ~kept_done;
    assign direct_make   = use_event_line ? make_from_event : make_from_kept;
    assign direct_vld   = offer_slot_go & direct_make;
    assign direct_from_event   = use_event_line;
    assign direct_step_up    = line_up;
    assign direct_kept_line    = kept_next_line;
    assign direct_kept_line_plus_one = kept_next_plus_one;
    assign direct_kept_line_minus_one = kept_next_minus_one;
    assign direct_duplicate   = use_event_line ? event_next_duplicate  : kept_next_duplicate;
    assign direct_store = view_store;
    assign ahead_reached_up   = ahead_is_last  | lead_flags_q[1];
    assign ahead_reached_down = ahead_is_first | lead_flags_q[0];
    assign ahead_at_target = direction_up_q ? ahead_reached_up : ahead_reached_down;
    assign ahead_next_line = direction_up_q ? ahead_plus_one : ahead_minus_one;
    always @* scan_line_duplicate = direction_up_q ? own_ahead_plus_one_duplicate : own_ahead_minus_one_duplicate;
    assign scan_go   = scan_sel & view_pend & ~ahead_at_target;
    assign scan_done = scan_sel & view_pend & ahead_at_target;
    assign scan_line = ahead_next_line;
    assign scan_line_plus_one  = direction_up_q ? ahead_plus_two : ahead_line_q;
    assign scan_line_minus_one  = direction_up_q ? ahead_line_q : ahead_minus_two;
    assign scan_duplicate  = scan_line_duplicate;
    assign event_path_hit    = event_hit & use_event_line;
    assign ahead_next_event     = (offer_slot_go & make_from_event) ? event_next_line : event_line;
    assign pend_next_event   = new_pend & ~event_leaves_page;
    assign ahead_other_if_go    = event_hit ? (make_from_kept ? kept_next_line : view_ahead_line)
                           : (scan_go ? ahead_next_line : view_ahead_line);
    assign pend_other_if_go   = event_hit ? (new_pend & ~kept_done)
                                          : (pend_kept & ~scan_done);
    assign pend_other_if_stop = event_hit ? (new_pend & ~kept_done) : pend_kept;
    assign ahead_next_other    = offer_slot_go ? ahead_other_if_go : view_ahead_line;
    assign pend_next_other  = offer_slot_go ? pend_other_if_go : pend_other_if_stop;
    l1d_pf3_mux2 #(.WIDTH (LINE_IN_PAGE_WIDTH + 1)) u_pend_ahead_mux (
        .sel (event_path_hit),
        .value_if_sel ({pend_next_event, ahead_next_event}),
        .value_if_not_sel ({pend_next_other, ahead_next_other}),
        .selected_value (pend_ahead_next)
    );
    assign ahead_flags_now       = ahead_flags_q;
    assign ahead_flags_plus_one  = ahead_flags_of(ahead_plus_one);
    assign ahead_flags_minus_one = ahead_flags_of(ahead_minus_one);
    assign view_ahead_flags      = allocate_data_view ? ahead_flags_of(prev_line) : ahead_flags_now;
    assign event_line_flags      = {event_line_is_last, event_line_is_first};
    assign event_next_flags      = line_up ? ahead_flags_of(event_line_plus_one)
                                           : ahead_flags_of(event_line_minus_one);
    assign kept_next_flags       = kept_direction_up ? ahead_flags_plus_one : ahead_flags_minus_one;
    assign scan_next_flags       = direction_up_q ? ahead_flags_plus_one : ahead_flags_minus_one;
    assign ahead_flags_next_event = (offer_slot_go & make_from_event) ? event_next_flags : event_line_flags;
    assign ahead_flags_if_go     = event_hit ? (make_from_kept ? kept_next_flags : view_ahead_flags)
                                             : (scan_go ? scan_next_flags : view_ahead_flags);
    assign ahead_flags_next_other = offer_slot_go ? ahead_flags_if_go : view_ahead_flags;
    l1d_pf3_mux2 #(.WIDTH (AHEAD_FLAGS_WIDTH)) u_ahead_flags_mux (
        .sel (event_path_hit),
        .value_if_sel (ahead_flags_next_event),
        .value_if_not_sel (ahead_flags_next_other),
        .selected_value (ahead_flags_next)
    );
    assign lead_view         = lead_q;
    assign lead_plus_one_sum = {1'b0, lead_view}
                               + {{LEAD_WIDTH{1'b0}}, 1'b1};
    assign lead_plus_one     = lead_plus_one_sum[LEAD_WIDTH-1:0];
    assign lead_minus_one    = lead_view - LEAD_ONE;
    assign lead_negative     = lead_view[LEAD_WIDTH-1];
    assign lead_is_zero      = (lead_view == LEAD_ZERO);
    assign lead_is_one       = (lead_view == LEAD_ONE);
    assign lead_is_minus_one = (lead_view == LEAD_MINUS_ONE);
    assign lead_state_same = {lead_flags_q,
                              lead_negative | lead_is_zero,
                              ~lead_negative,
                              lead_view};
    assign lead_state_up   = {lead_flags_of(lead_plus_one),
                              lead_negative,
                              ~lead_negative | lead_is_minus_one,
                              lead_plus_one};
    assign lead_state_down = {lead_flags_of(lead_minus_one),
                              lead_negative | lead_is_zero | lead_is_one,
                              ~lead_negative & ~lead_is_zero,
                              lead_minus_one};
    assign lead_state_ahead = direction_up_q ? lead_state_up : lead_state_down;
    assign lead_state_kept_go   = same_line ? lead_state_ahead
                                         : lead_state_same;
    assign lead_state_kept_stay = line_up ? lead_state_down
                                       : (line_down ? lead_state_up
                                               : lead_state_same);
    assign lead_state_if_go     = event_hit ? (make_from_kept ? lead_state_kept_go
                                               : lead_state_kept_stay)
                                      : (scan_go ? lead_state_ahead
                                                 : lead_state_same);
    assign lead_state_if_stop   = event_hit ? lead_state_kept_stay
                                      : lead_state_same;
    assign lead_state_if_other  = offer_slot_go ? lead_state_if_go
                                          : lead_state_if_stop;
    assign lead_state_if_event  = (offer_slot_go & make_from_event)
                                  ? (line_up ? {lead_flags_of(LEAD_ONE), 1'b0, 1'b1, LEAD_ONE}
                                          : {lead_flags_of(LEAD_MINUS_ONE), 1'b1, 1'b0, LEAD_MINUS_ONE})
                                  : {LEAD_FLAGS_OF_ZERO, 1'b1, 1'b1, LEAD_ZERO};
    l1d_pf3_mux2 #(.WIDTH (LEAD_STATE_WIDTH)) u_lead_state_mux (
        .sel (event_path_hit),
        .value_if_sel (lead_state_if_event),
        .value_if_not_sel (lead_state_if_other),
        .selected_value (lead_state_next)
    );
    assign lead_state_write = allocate_next ? LEAD_STATE_ALLOCATED : lead_state_next;
    always @* begin : class_next_proc
        integer class_idx;
        confidence_next    = event_hit ? new_confidence : view_confidence;
        class_confidence = {CONFIDENCE_WIDTH{1'b0}};
        victim_class_next   = {NUM_VICTIM_CLASSES{1'b0}};
        victim_class_next[0] = ~view_valid;
        for (class_idx = 1; class_idx < NUM_VICTIM_CLASSES; class_idx = class_idx + 1) begin
            victim_class_next[class_idx] = view_valid & (confidence_next == class_confidence);
            class_confidence = class_confidence + CONFIDENCE_ONE;
        end
    end
    always @(posedge clk) begin : victim_class_proc
        if (rst) begin
            victim_class_q <= CLASS_FREE;
        end
        else if (allocate_next) begin
            victim_class_q <= CLASS_NEW;
        end
        else begin
            victim_class_q <= victim_class_next;
        end
    end
    always @(posedge clk) begin : card_control_proc
        if (rst) begin
            valid_q <= 1'b0;
            pend_q  <= 1'b0;
        end
        else begin
            valid_q <= view_valid;
            if (flush || allocate_en) begin
                pend_q <= 1'b0;
            end
            else begin
                pend_q <= pend_ahead_next[LINE_IN_PAGE_WIDTH];
            end
        end
    end
    always @(posedge clk) begin : card_data_proc
        tag_q   <= view_tag;
        store_q <= view_store;
        if (event_hit) begin
            page_q    <= event_page;
            last_line_q    <= event_line;
            last_line_plus_one_q <= {1'b0, event_line} + {{LINE_IN_PAGE_WIDTH{1'b0}}, 1'b1};
            direction_up_q     <= new_direction_up;
            confidence_q    <= new_confidence;
        end
        else begin
            page_q    <= view_page;
            last_line_q    <= view_last_line;
            last_line_plus_one_q <= view_last_line_plus_one;
            direction_up_q     <= view_direction_up;
            confidence_q    <= allocate_next ? {CONFIDENCE_WIDTH{1'b0}} : view_confidence;
        end
        ahead_line_q <= pend_ahead_next[LINE_IN_PAGE_WIDTH-1:0];
        ahead_line_n_q <= ~pend_ahead_next[LINE_IN_PAGE_WIDTH-1:0];
        lead_q      <= lead_state_write[LEAD_WIDTH-1:0];
        behind_down_q <= lead_state_write[LEAD_WIDTH];
        behind_up_q <= lead_state_write[LEAD_WIDTH+1];
        lead_flags_q  <= lead_state_write[LEAD_STATE_WIDTH-1 -: LEAD_FLAGS_WIDTH];
        ahead_flags_q <= ahead_flags_next;
    end
    assign pend_out  = view_pend;
    assign victim_class_out = victim_class_q;
    assign page_out  = view_page;
    assign tag_out   = view_tag;
    assign store_out = view_store;
endmodule
`default_nettype wire
`endif
