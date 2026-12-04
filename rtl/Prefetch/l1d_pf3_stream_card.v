// ==========================================================================
// l1d_pf3_stream_card.v - one card of the stream table, with its own
//                         compare (S1) and update (S2) logic
// ==========================================================================
// IN SIMPLE WORDS : one "note card" of the stream prefetcher: one 4 KB
//   page the program walks line after line. The card keeps the page, the
//   last line seen, the direction, a confidence counter, how far ahead
//   requests were already made (ahead) and the line to reach (target).
//   The card compares the new training event with itself (S1), applies
//   the step rule and stores the result (S2), and offers the first
//   request of a newly confirmed stream (direct candidate) in S2, so
//   that request reaches the unit's output three cycles after training.
//   Later requests of the card come from the scan of l1d_pf3_stream.
//   A card chosen to be allocated only notes it (alloc_q, a flop kept
//   in 4 copies) and
//   is written in the next cycle from the parent's flops of that event
//   (p_*); meanwhile every read of the card goes through a "view" that
//   already shows the new contents (2:1 select by alloc_q), so the late
//   allocation decision drives one flop instead of the card's data flops.
//
// STAGE / CYCLE   : S1 (compare against the lane records, registered),
//   S2 (step rule, write, direct candidate, scan values; from flops).
// INSTANTIATED BY : l1d_pf3_stream, generate g_stream_card, STREAM_ENTRIES = 16
//   copies, index passed as CARD_ID.
//
// PARAMETERS:
//   name        default unit    meaning
//   BANKS          4       lanes   training lanes (banks)
//   PAGE_TAG_WIDTH       12      bits    hashed page tag
//   PAGE_NUMBER_WIDTH  44      bits    page number
//   LINE_IN_PAGE_WIDTH       6       bits    line in page
//   CONFIDENCE_WIDTH      2       bits    confidence counter
//   CONFIDENCE_START     2       count   confidence at which requests start
//   CONFIDENCE_MAX    3       count   confidence saturation
//   NUM_RECENT_KEYS    4       keys    duplicate window: the stream's last sent
//                               keys
//
// PORTS (default widths; "event" = training record; S1 = lanes from the
//   unit pins, S2 = the event register e1_* of the parent):
//   clk, rst, flush      in  1     clock, reset, flush (prefetch off)
//   lane_pick_onehot            in  4     S1: the lane the parent picks (one-hot)
//   lane_page_tag, lane_line  in  4x12, 4x6  S1: each lane's page tag, line
//   lane_line_plus_one         in  4x7   S1: each lane's line + 1 (7 bits)
//   push_valid, push_page_tag  in  4, 4x12  S1: cache-side push events
//                                  (bank b saw a miss or a first use of a
//                                  prefetched line in page tag b); 0 when
//                                  training comes from the banks
//   event_vld               in  1     S2: an event is in S2
//   event_page              in  44    S2: the event's page
//   event_line              in  6     S2: its line in the page
//   event_line_plus_one, _m1      in  6, 6  S2: line + 1, line - 1
//   event_line_is_last, event_line_is_first       in  1, 1  S2: line is 63 / line is 0
//   event_target_up, _dn       in  6, 6  S2: line + LEAD_DEPTH / - LEAD_DEPTH, clamped
//   event_miss_or_pf_hit              in  1     S2: miss or prefetched hit
//   prev_wrote_card            in  1     S2: E-1 wrote this card (flop)
//   same_tag_as_prev        in  1     S2: E's tag == E-1's tag (flop)
//   same_line_as_prev, _up, _dn  in  1     S2: E's line vs E-1's line (flops)
//   allocate_en             in  1     S2: the event allocates this card
//   prev_tag, prev_page        in  12,44 the event before (written if alloc_q)
//   prev_line, prev_line_plus_one_wide   in  6, 7  its line and line + 1
//   prev_target_down, prev_store    in  6, 1  its down target and store bit
//   scan_idle            in  1     S2: no card has lines left (a direct
//                                  candidate may be made)
//   scan_sel             in  1     S2: the scan picked this card (flop)
//   offer_slot_go              in  1     S2: the offer place is free, prefetch
//                                  on (a candidate made now is used)
//   recent_*             in        S2: the key window, 4 keys (vld, tag,
//                                  tag == event tag, line + 1, line - 1)
//   event_line_plus_one_duplicate, _m1       in  1, 1  S2: event line +/- 1 is in the window
//   hit                  out 1     S2: the event is this card's
//   pend_out             out 1     the card has lines left to ask
//   victim_class_out            out 5     victim class, one-hot (a flop): bit 0
//                                  = free, bit k = valid with confidence
//                                  k - 1 (NUM_VICTIM_CLASSES = CONFIDENCE_MAX + 2 classes)
//   direct_vld, direct_from_event,    out       S2: direct candidate of this card: valid,
//   direct_step_up, direct_kept_line,                from the event line (and up / down) or
//   direct_kept_line_plus_one, _m1,                the kept ahead line (+1, -1), duplicate,
//   direct_duplicate, direct_store             store stream
//   scan_go, scan_line,  out       S2: scan values of this card: a line to
//   scan_line_plus_one, _lm1,                ask, the line, +1, -1, duplicate
//   scan_duplicate
//   page_out, tag_out,   out 44,12,1  the card's page, tag, store bit
//   store_out
//
// STEP RULE (same as l1d_pf_stream, README section 5):
//   same line     -> card unchanged
//   +1 / -1 in the direction (or confidence 0) -> confidence + 1,
//                    ahead = line if confidence was < CONFIDENCE_START or the
//                    program passed it, target = line +/- LEAD_DEPTH
//   +1 / -1 against the direction -> confidence 0, direction flips
//   any other jump -> confidence 0, direction unset, ahead = line
//   pending = confidence >= CONFIDENCE_START and (miss or prefetched hit or it
//             was pending already)
//
// WORKED EXAMPLE (LEAD_DEPTH 4, lines 50, 51, 52, all misses):
//   50: allocate (conf 0). 51: step up, conf 1, ahead 51. 52: step up,
//   conf 2 = CONFIDENCE_START, ahead 52, target 56, pending: the direct
//   candidate asks line 53 in S2 and ahead becomes 53; the scan asks
//   54, 55, 56 later and clears pending.
//
//   PUSH (L1D_PF_TRAIN_FRONT, 2026-12-03): with training from the port
//   front the record does not know hit or miss (event_miss_or_pf_hit =
//   0). The banks' miss / prefetched-hit outcomes arrive as push events,
//   every lane compared in S1 (none is dropped): a push on this card's
//   page sets pending in S2 when confidence >= CONFIDENCE_START (it also
//   counts as the trigger of an event on the card in the same cycle).
//   Without push events (push_valid = 0) the card works exactly as
//   before. Estimate: push path S1 compare 4 + OR of 4 lanes 2 + AND 1
//   = about 7 levels to push_q; S2 pending gains one OR term (pend_kept
//   = view_pend | push_set) in front of the existing selects.
//
// LOGIC LEVELS (T-9, estimate): S1 compare 4 (+ lane select 2 in the
//   register mux, + view select 1); S2: ahead compares 4 from flops (in
//   parallel: done, key +/- 1 duplicates), compare select 1, rule
//   3, line / duplicate select 2, write select 1 = about 10; allocate_en ->
//   alloc_q (1 flop). CB-9: the behind compares are flops (behind_up_q,
//   behind_down_q, kept with lead_q = ahead - last), so use_event_line is about
//   4 levels from flops (compare select 1 + rule 2 + OR 1); the lead
//   next is 2:1 selects like pend_ahead_next (event_path_hit last).
//
// TIMING OPT (CB-9 R1, docs/CB9_DESIGN.md): the S2 behind compares
//   (ahead_line_q <= last_line_q, ahead_line_q >= last_line_q) left the use_event_line cone: the
//   card keeps lead_q = ahead_line_q - last_line_q (LEAD_WIDTH = 7 bits, signed) and
//   the two results behind_up_q / behind_down_q as flops, written every
//   cycle with ahead_line_q (u_lead_state_mux, event_path_hit last). A fourth alloc_q copy
//   (NUM_ALLOCATE_COPIES = 4) drives lead_view. No port, stage or cycle changed.
//
// INVARIANT I-LEAD (CB-9): on a valid card outside the allocation view
//   lead_q = ahead_line_q - last_line_q (signed, no wrap), behind_up_q = (ahead_line_q
//   <= last_line_q), behind_down_q = (ahead_line_q >= last_line_q); checked under
//   L1D_DEBUG ("ERROR lead != ahead - last").
//
// ASSUMPTIONS (V-9.2): A1 allocate_en and hit are never 1 together (a hit
//   on a card with alloc_q updates the view). A2 the
//   training update wins over the scan write in the same cycle (as the
//   5-stage RTL: "scan side loses to S1"). A3 CONFIDENCE_START >= 1 (an allocated
//   card, confidence 0, then never makes a request in its first S2, so
//   the request paths read the stored ahead / target / tag flops, not the
//   view).
// ==========================================================================
`ifndef L1D_PF3_STREAM_CARD_V
`define L1D_PF3_STREAM_CARD_V
`default_nettype none

module l1d_pf3_stream_card #(
    // ---- parameters first, each with its default (V-7.10) ----
    parameter BANKS         = 4,  // default 4 lanes
    parameter PAGE_TAG_WIDTH      = 12, // default 12 bits: page tag
    parameter PAGE_NUMBER_WIDTH = 44, // default 44 bits: page number
    parameter LINE_IN_PAGE_WIDTH      = 6,  // default 6 bits: line in page
    parameter CONFIDENCE_WIDTH     = 2,  // default 2 bits: confidence
    parameter CONFIDENCE_START    = 2,  // default 2: confidence to start
    parameter CONFIDENCE_MAX   = 3,  // default 3: confidence maximum
    parameter NUM_RECENT_KEYS   = 4,  // default 4 keys: duplicate window
    parameter LEAD_DEPTH      = 4   // default 4 lines: lead kept ahead
) (
    // ---- clock and reset ----
    input  wire                      clk,           // clock
    input  wire                      rst,           // sync reset, high
    input  wire                      flush,         // prefetch off: clear pend
    // ---- S1: the lane records ----
    input  wire [BANKS-1:0]             lane_pick_onehot,     // 4: chosen lane
    input  wire [BANKS*PAGE_TAG_WIDTH-1:0]       lane_page_tag,      // 4 x 12
    input  wire [BANKS*LINE_IN_PAGE_WIDTH-1:0]       lane_line,     // 4 x 6
    input  wire [BANKS*(LINE_IN_PAGE_WIDTH+1)-1:0]   lane_line_plus_one,  // 4 x 7, line + 1
    // ---- S1: cache-side push events (L1D_PF_TRAIN_FRONT) ----
    input  wire [BANKS-1:0]             push_valid,    // BANKS = 4: lane b pushes
    input  wire [BANKS*PAGE_TAG_WIDTH-1:0] push_page_tag, // 4 x 12: its page tag
    // ---- S2: the event ----
    input  wire                      event_vld,        // event in S2
    input  wire [PAGE_NUMBER_WIDTH-1:0]     event_page,       // 44 bits
    input  wire [LINE_IN_PAGE_WIDTH-1:0]          event_line,       // 6 bits
    input  wire [LINE_IN_PAGE_WIDTH-1:0]          event_line_plus_one,    // 6 bits, line + 1
    input  wire [LINE_IN_PAGE_WIDTH-1:0]          event_line_minus_one,    // 6 bits, line - 1
    input  wire                      event_line_is_last,        // line is the last
    input  wire                      event_line_is_first,        // line is 0
    input  wire [LINE_IN_PAGE_WIDTH-1:0]          event_target_up,     // 6 bits
    input  wire [LINE_IN_PAGE_WIDTH-1:0]          event_target_down,     // 6 bits
    input  wire                      event_miss_or_pf_hit,       // miss or pf hit
    input  wire                      prev_wrote_card,     // E-1 wrote this card
    input  wire                      same_tag_as_prev, // E tag == E-1 tag
    input  wire                      same_line_as_prev,     // E line == E-1 line
    input  wire                      line_up_from_prev,       // E line == E-1 + 1
    input  wire                      line_down_from_prev,       // E line == E-1 - 1
    input  wire                      allocate_en,      // allocate this card
    input  wire [PAGE_TAG_WIDTH-1:0]          prev_tag,         // 12 bits: event before
    input  wire [PAGE_NUMBER_WIDTH-1:0]     prev_page,        // 44 bits
    input  wire [LINE_IN_PAGE_WIDTH-1:0]          prev_line,        // 6 bits
    input  wire [LINE_IN_PAGE_WIDTH:0]            prev_line_plus_one_wide,    // 7 bits, line + 1
    input  wire [LINE_IN_PAGE_WIDTH-1:0]          prev_target_down,      // 6 bits
    input  wire                      prev_store,       // store access
    input  wire                      scan_idle,     // no scan card picked
                                                    //   (flop): direct allowed
    input  wire                      scan_sel,      // scan picked this card
    input  wire                      offer_slot_go,       // the offer place is free
                                                    //   (late, S3 flags): the
                                                    //   scan line goes, a
                                                    //   direct line may go
    input  wire [NUM_RECENT_KEYS-1:0]       recent_tag_match, // 4: recent tag == event_pc_tag
    input  wire                      event_line_plus_one_duplicate,     // event line + 1 was sent
    input  wire                      event_line_minus_one_duplicate,     // event line - 1 was sent
    input  wire [NUM_RECENT_KEYS*LINE_IN_PAGE_WIDTH-1:0] recent_line_plus_one,    // 4 x 6: key line + 1
    input  wire [NUM_RECENT_KEYS*LINE_IN_PAGE_WIDTH-1:0] recent_line_minus_one,    // 4 x 6: key line - 1
    input  wire [NUM_RECENT_KEYS*PAGE_TAG_WIDTH-1:0] recent_tag,    // 4 x 12
    input  wire [NUM_RECENT_KEYS-1:0]       recent_vld,    // 4
    // ---- outputs ----
    output wire                      event_hit,           // S2: event's card
    output wire                      pend_out,      // lines left to ask
    output wire [CONFIDENCE_MAX+1:0]       victim_class_out,     // NUM_VICTIM_CLASSES = 5: victim class
    output wire                      direct_vld,       // S2: direct candidate
    output wire                      direct_from_event,       // S2: line from the event
                                                    //     line (else kept ahead)
    output wire                      direct_step_up,        // S2: the event steps up
    output wire [LINE_IN_PAGE_WIDTH-1:0]          direct_kept_line,        // S2: kept: ahead +/- 1
    output wire [LINE_IN_PAGE_WIDTH-1:0]          direct_kept_line_plus_one,     // S2: kept: that + 1
    output wire [LINE_IN_PAGE_WIDTH-1:0]          direct_kept_line_minus_one,     // S2: kept: that - 1
    output wire                      direct_duplicate,       // S2: it is a duplicate
    output wire                      direct_store,     // S2: store stream
    output wire                      scan_go,       // S2: scan: a line to ask
    output wire [LINE_IN_PAGE_WIDTH-1:0]          scan_line,     // S2: scan: the line
    output wire [LINE_IN_PAGE_WIDTH-1:0]          scan_line_plus_one,      // S2: scan: line + 1
    output wire [LINE_IN_PAGE_WIDTH-1:0]          scan_line_minus_one,      // S2: scan: line - 1
    output wire                      scan_duplicate,      // S2: scan: duplicate
    output wire [PAGE_NUMBER_WIDTH-1:0]     page_out,      // card's page
    output wire [PAGE_TAG_WIDTH-1:0]          tag_out,       // card's tag
    output wire                      store_out      // card's store bit
);

    // ---- local constants (value at the default) ----
    localparam [CONFIDENCE_WIDTH-1:0] CONFIDENCE_START_VALUE  = CONFIDENCE_START;   // 2
    localparam [CONFIDENCE_WIDTH-1:0] CONFIDENCE_MAX_VALUE = CONFIDENCE_MAX;  // 3
    localparam [CONFIDENCE_WIDTH-1:0] CONFIDENCE_ONE   = 1;         // 1
    localparam [LINE_IN_PAGE_WIDTH-1:0]  LINE_ONE    = 1;         // 1
    localparam [LINE_IN_PAGE_WIDTH-1:0]  LINE_TWO    = 2;         // 2
    localparam NUM_ALLOCATE_COPIES = 4;                            // 4 copies of alloc_q
    localparam NUM_VICTIM_CLASSES = CONFIDENCE_MAX + 2;                 // 5 victim classes
    localparam [NUM_VICTIM_CLASSES-1:0] CLASS_FREE = 1;           // 5 bits: free card
    localparam [NUM_VICTIM_CLASSES-1:0] CLASS_NEW  = 2;           // 5 bits: valid, conf 0
    localparam WIDE_LINE_WIDTH = LINE_IN_PAGE_WIDTH + 2;                  // 8 bits: no wrap
    localparam [WIDE_LINE_WIDTH-1:0] STEP_LEAD = LEAD_DEPTH + 1;  // 5: target of last +/- 1
    localparam [WIDE_LINE_WIDTH-1:0] LAST_LINE_WIDE = (1 << LINE_IN_PAGE_WIDTH) - 1; // 63
    localparam [LINE_IN_PAGE_WIDTH-1:0]  LAST_LINE = (1 << LINE_IN_PAGE_WIDTH) - 1; // 63
    // CB-9: the signed lead ahead - last (both 0..63, no wrap: -63..+63)
    localparam LEAD_WIDTH = LINE_IN_PAGE_WIDTH + 1;                  // 7 bits: signed lead
    localparam [LEAD_WIDTH-1:0] LEAD_ZERO  = 0;         // LEAD_WIDTH = 7 bits: 0
    localparam [LEAD_WIDTH-1:0] LEAD_ONE   = 1;         // LEAD_WIDTH = 7 bits: +1
    localparam [LEAD_WIDTH-1:0] LEAD_MINUS_ONE = {LEAD_WIDTH{1'b1}}; // 7 bits: -1
    // the lead state: {behind up, behind down, lead}
    localparam LEAD_STATE_WIDTH = LEAD_WIDTH + 2;           // 9 bits

    // ---- the card (flops) ----
    reg                   valid_q;   // card in use
    reg  [PAGE_TAG_WIDTH-1:0]      tag_q;     // 12 bits, hashed page
    reg  [PAGE_NUMBER_WIDTH-1:0] page_q;    // 44 bits, latest page number
    reg  [LINE_IN_PAGE_WIDTH-1:0]      last_line_q;    // 6 bits, latest line
    reg  [LINE_IN_PAGE_WIDTH:0]        last_line_plus_one_q; // 7 bits, latest line + 1
    reg                   direction_up_q;     // 1 = up, 0 = down
    reg  [CONFIDENCE_WIDTH-1:0]     confidence_q;    // 2 bits, confidence
    // the victim class of the card's next state, kept as a flop so the
    // parent's victim pick starts from flops (not from the view)
    reg  [NUM_VICTIM_CLASSES-1:0]       victim_class_q;   // 5: class, one-hot
    reg  [NUM_VICTIM_CLASSES-1:0]       victim_class_next;  // 5: class of the next state
    reg  [CONFIDENCE_WIDTH-1:0]     confidence_next;   // 2 bits: next confidence
    reg  [CONFIDENCE_WIDTH-1:0]     class_confidence;// scratch: confidence of class k
    reg  [LINE_IN_PAGE_WIDTH-1:0]      ahead_line_q;   // 6 bits, furthest line asked
    reg  [LINE_IN_PAGE_WIDTH-1:0]      target_line_q;     // 6 bits, line to reach
    // the targets a step from last_line_q would set (up: line last + 1, down:
    // line last - 1), written with last_line_q, so the kept-ahead done check
    // compares two card flops (rule T-9)
    reg  [LINE_IN_PAGE_WIDTH-1:0]      step_target_up_q;     // 6 bits: min(last + 1 + LEAD_DEPTH, 63)
    reg  [LINE_IN_PAGE_WIDTH-1:0]      step_target_down_q;     // 6 bits: max(last - 1 - LEAD_DEPTH, 0)
    reg  [LINE_IN_PAGE_WIDTH-1:0]      event_step_target_up;    // 6 bits: tup of the event line
    reg  [LINE_IN_PAGE_WIDTH-1:0]      event_step_target_down;    // 6 bits: tdn of the event line
    reg  [LINE_IN_PAGE_WIDTH-1:0]      prev_step_target_up;     // 6 bits: tup of the line before
    reg  [LINE_IN_PAGE_WIDTH-1:0]      prev_step_target_down;     // 6 bits: tdn of the line before
    wire [LINE_IN_PAGE_WIDTH-1:0]      view_step_target_up;     // 6 bits: view of step_target_up_q
    wire [LINE_IN_PAGE_WIDTH-1:0]      view_step_target_down;     // 6 bits: view of step_target_down_q
    reg                   store_q;   // store stream
    reg                   pend_q;    // lines still to ask
    // CB-9: lead = ahead - last (signed, LEAD_WIDTH = 7 bits), written with
    // ahead_line_q and last_line_q every cycle; valid on a valid card outside the
    // allocation view (invariant I-LEAD, checked under L1D_DEBUG)
    reg  [LEAD_WIDTH-1:0]     lead_q;      // LEAD_WIDTH = 7 bits: ahead_line_q - last_line_q
    reg                   behind_up_q; // ahead_line_q <= last_line_q (lead <= 0)
    reg                   behind_down_q; // ahead_line_q >= last_line_q (lead >= 0)
    // allocated by the event before: NUM_ALLOCATE_COPIES copies (rule T-6)
    wire [NUM_ALLOCATE_COPIES-1:0]       allocate_copies;  // NUM_ALLOCATE_COPIES = 4 copies
    wire                  allocate_next;   // next value: allocate, not while off
    // ---- view: the card as written (alloc_q: the new contents) ----
    wire                  view_valid;   // card in use
    wire [PAGE_TAG_WIDTH-1:0]      view_tag;     // 12 bits
    wire [PAGE_NUMBER_WIDTH-1:0] view_page;    // 44 bits
    wire [LINE_IN_PAGE_WIDTH-1:0]      view_last_line;    // 6 bits
    wire [LINE_IN_PAGE_WIDTH:0]        view_last_line_plus_one; // 7 bits
    wire                  view_direction_up;     // direction
    wire [CONFIDENCE_WIDTH-1:0]     view_confidence;    // 2 bits
    wire [LINE_IN_PAGE_WIDTH-1:0]      view_ahead_line;   // 6 bits
    wire [LINE_IN_PAGE_WIDTH-1:0]      view_target_line;     // 6 bits
    wire                  view_store;   // store stream
    wire                  view_pend;    // lines still to ask

    // ---- S1 compare results (vs the picked lane), registered ----
    reg                   s1_tag_hit_q;  // tag equal
    reg                   s1_same_line_q; // same line as last
    reg                   s1_line_up_q;   // last + 1
    reg                   s1_line_down_q;   // last - 1
    reg  [BANKS-1:0]         lane_tag_hit;  // 4: per lane tag equal
    reg  [BANKS-1:0]         lane_same_line; // 4: per lane same line
    reg  [BANKS-1:0]         lane_line_up;   // 4: per lane last + 1
    reg  [BANKS-1:0]         lane_line_down;   // 4: per lane last - 1
    reg  [BANKS-1:0]         push_lane_hit;    // BANKS = 4: push lane b is this page
    reg                      push_q;           // S2: a push on this card (flop)

    // ---- S2 ----
    wire                  same_line;       // same line (selected source)
    wire                  line_up;         // step up
    wire                  line_down;         // step down
    wire                  behind_up;    // ahead < line
    wire                  behind_down;    // ahead > line
    wire                  confidence_zero;   // confidence 0
    wire                  step_up;      // counts as a step up
    wire                  step_down;      // counts as a step down
    wire                  step_in_direction;      // step in the direction
    wire                  step_against_direction;      // step against the direction
    wire                  ahead_passed; // program passed the ahead line
    reg  [CONFIDENCE_WIDTH-1:0]     new_confidence;     // 2 bits
    reg                   new_direction_up;      // direction after
    reg  [LINE_IN_PAGE_WIDTH-1:0]      new_target_line;      // 6 bits
    wire                  new_pend;     // pending after the rule
    wire                  confidence_on_view; // view confidence >= CONFIDENCE_START
    wire                  push_set;     // a push sets pending (no event)
    wire                  pend_kept;    // pending without an event
    wire [LINE_IN_PAGE_WIDTH-1:0]      ahead_plus_one;     // 6 bits, ahead + 1
    wire [LINE_IN_PAGE_WIDTH-1:0]      ahead_minus_one;     // 6 bits, ahead - 1
    wire [LINE_IN_PAGE_WIDTH-1:0]      ahead_plus_two;     // 6 bits, ahead + 2
    wire [LINE_IN_PAGE_WIDTH-1:0]      ahead_minus_two;     // 6 bits, ahead - 2
    // ahead + 1 / + 2 without overflow (the low LINE_IN_PAGE_WIDTH bits are
    // ahead_plus_one / ahead_plus_two, the 6-bit wrap)
    wire [LINE_IN_PAGE_WIDTH:0]        ahead_plus_one_sum; // LINE_IN_PAGE_WIDTH + 1 = 7 bits: ahead + 1
    wire [LINE_IN_PAGE_WIDTH:0]        ahead_plus_two_sum; // LINE_IN_PAGE_WIDTH + 1 = 7 bits: ahead + 2
    // the direct line from the event line (ev_*) or from the kept ahead
    // (kp_*), both ready before use_event_line picks one (rule T-9)
    wire [LINE_IN_PAGE_WIDTH-1:0]      event_next_line;      // 6 bits: event line +/- 1
    wire                  event_leaves_page;      // it leaves the page
    wire                  event_next_duplicate;       // it was sent
    wire                  kept_direction_up;     // direction when ahead is kept
    wire [LINE_IN_PAGE_WIDTH-1:0]      kept_next_line;      // 6 bits: ahead +/- 1
    wire                  kept_done;      // ahead reached the target
    wire                  kept_next_duplicate;       // it was sent
    wire [LINE_IN_PAGE_WIDTH-1:0]      kept_next_plus_one;       // 6 bits: kept_next_line + 1
    wire [LINE_IN_PAGE_WIDTH-1:0]      kept_next_minus_one;       // 6 bits: kept_next_line - 1
    wire                  direct_wanted;      // hit, pending after, scan idle
    wire                  make_from_event;        // direct line made if offer_slot_go, event
    wire                  make_from_kept;        // direct line made if offer_slot_go, kept
    wire                  direct_make;       // made if offer_slot_go
    wire [LINE_IN_PAGE_WIDTH:0]        pend_ahead_next;      // 7 bits: {pending, ahead} picked
                                        //   by the late event_path_hit
    wire                  event_path_hit;       // hit and ahead from the event line
    wire [LINE_IN_PAGE_WIDTH-1:0]      ahead_next_event;        // 6 bits: next ahead if event_path_hit
    wire                  pend_next_event;      // next pending if event_path_hit
    wire [LINE_IN_PAGE_WIDTH-1:0]      ahead_next_other;       // 6 bits: next ahead if not event_path_hit
    wire                  pend_next_other;     // next pending if not event_path_hit
    wire [LINE_IN_PAGE_WIDTH-1:0]      ahead_other_if_go;       // 6 bits: not event_path_hit, offer_slot_go
    wire                  pend_other_if_go;      // pending: not event_path_hit, offer_slot_go
    wire                  pend_other_if_stop;    // pending: not event_path_hit, no offer_slot_go
    wire                  ahead_at_target;     // scan: ahead reached the target
    wire                  scan_done;    // S2: scan: card finished (this cycle's line is the last)
    wire [LINE_IN_PAGE_WIDTH-1:0]      ahead_next_line;     // scan: next line
    wire                  use_event_line;      // direct line from the event line
    wire                  kept_done_up; // ahead kept, up: target reached
    wire                  kept_done_down; // ahead kept, down: target reached
    reg                   ahead_plus_one_duplicate;    // {event tag, ahead + 1} was sent
    reg                   ahead_minus_one_duplicate;    // {event tag, ahead - 1} was sent
    reg                   own_ahead_plus_one_duplicate;   // {card tag, ahead + 1} was sent
    reg                   own_ahead_minus_one_duplicate;   // {card tag, ahead - 1} was sent
    reg                   scan_line_duplicate;      // scan candidate duplicate
    // CB-9: the lead state next (see the lead block in S2); each
    // lead_state_* is LEAD_STATE_WIDTH = 9 bits {ahead <= last, ahead >= last,
    // lead}
    wire [LEAD_WIDTH-1:0]       lead_view;       // LEAD_WIDTH = 7 bits: lead as written
                                             //   (allocation view: 0)
    wire [LEAD_WIDTH-1:0]       lead_plus_one;   // LEAD_WIDTH = 7 bits: lead_view + 1
    wire [LEAD_WIDTH:0]         lead_plus_one_sum; // LEAD_WIDTH + 1 = 8 bits:
                                               //   lead_view + 1, zero-
                                               //   extended, no overflow
    wire [LEAD_WIDTH-1:0]       lead_minus_one;  // LEAD_WIDTH = 7 bits: lead_view - 1
    wire                    lead_negative;   // lead_view < 0
    wire                    lead_is_zero;    // lead_view == 0
    wire                    lead_is_one;     // lead_view == +1
    wire                    lead_is_minus_one; // lead_view == -1
    wire [LEAD_STATE_WIDTH-1:0] lead_state_same;  // LEAD_STATE_WIDTH = 9 bits: lead_view
    wire [LEAD_STATE_WIDTH-1:0] lead_state_up;    // LEAD_STATE_WIDTH = 9 bits: lead_view + 1
    wire [LEAD_STATE_WIDTH-1:0] lead_state_down;  // LEAD_STATE_WIDTH = 9 bits: lead_view - 1
    wire [LEAD_STATE_WIDTH-1:0] lead_state_ahead; // LEAD_STATE_WIDTH = 9 bits: ahead +/- 1
                                              //   by direction_up_q, last kept
    wire [LEAD_STATE_WIDTH-1:0] lead_state_kept_go;   // LEAD_STATE_WIDTH = 9 bits: hit, kept,
                                                  //   a line goes
    wire [LEAD_STATE_WIDTH-1:0] lead_state_kept_stay; // LEAD_STATE_WIDTH = 9 bits: hit, kept,
                                                  //   no line
    wire [LEAD_STATE_WIDTH-1:0] lead_state_if_go;    // LEAD_STATE_WIDTH = 9 bits: not event_path_hit,
                                                 //   offer_slot_go = 1
    wire [LEAD_STATE_WIDTH-1:0] lead_state_if_stop;  // LEAD_STATE_WIDTH = 9 bits: not event_path_hit,
                                                 //   offer_slot_go = 0
    wire [LEAD_STATE_WIDTH-1:0] lead_state_if_other; // LEAD_STATE_WIDTH = 9 bits: not event_path_hit
    wire [LEAD_STATE_WIDTH-1:0] lead_state_if_event; // LEAD_STATE_WIDTH = 9 bits: event_path_hit
    wire [LEAD_STATE_WIDTH-1:0] lead_state_next;     // LEAD_STATE_WIDTH = 9 bits: picked by
                                                 //   event_path_hit (to flops)

    // ======================================================================
    // S1: compare the lanes with this card, keep the picked lane's result
    // ======================================================================
    // ---- view: allocation of the event before (conf 0, down, ahead =
    //      its line, target = its down target) ----
    assign allocate_next = allocate_en & ~flush;
    genvar copy_idx; // generate index: alloc_q copy
    generate
        for (copy_idx = 0; copy_idx < NUM_ALLOCATE_COPIES; copy_idx = copy_idx + 1) begin : g_allocate_copy
            l1d_pf3_rep #(.WIDTH (1), .HAS_RESET (1), .HAS_LOAD_EN (0)) u_allocate_reg (
                .clk (clk), .rst (rst), .load_en (1'b1),
                .stage_value   (allocate_next), .copy_q (allocate_copies[copy_idx])
            );
        end // for copy_idx
    endgenerate
    // copy 0: identity and last line (S1 compares, hit), 1: step rule
    // state, 2: page, store bit, pending, 3 (CB-9): the lead view
    assign view_valid   = valid_q | allocate_copies[0];
    assign view_tag     = allocate_copies[0] ? prev_tag      : tag_q;
    assign view_page    = allocate_copies[2] ? prev_page     : page_q;
    assign view_last_line    = allocate_copies[0] ? prev_line     : last_line_q;
    assign view_last_line_plus_one = allocate_copies[0] ? prev_line_plus_one_wide : last_line_plus_one_q;
    assign view_direction_up     = allocate_copies[1] ? 1'b0       : direction_up_q;
    assign view_confidence    = allocate_copies[1] ? {CONFIDENCE_WIDTH{1'b0}} : confidence_q;
    assign view_ahead_line   = allocate_copies[1] ? prev_line     : ahead_line_q;
    assign view_target_line     = allocate_copies[1] ? prev_target_down   : target_line_q;
    assign view_store   = allocate_copies[2] ? prev_store    : store_q;
    assign view_pend    = allocate_copies[2] ? 1'b0       : pend_q;
    assign view_step_target_up     = allocate_copies[1] ? prev_step_target_up      : step_target_up_q;
    assign view_step_target_down     = allocate_copies[1] ? prev_step_target_down      : step_target_down_q;

    // targets of a step from a line x: up min(x + 1 + LEAD_DEPTH, 63), down
    // max(x - 1 - LEAD_DEPTH, 0) (the parent's ev_tgt_* of line x +/- 1)
    always @* begin : step_target_proc
        reg [WIDE_LINE_WIDTH-1:0] event_line_wide; // 8 bits: event line, no wrap
        reg [WIDE_LINE_WIDTH-1:0] prev_line_wide;  // 8 bits: line before, no wrap
        reg [WIDE_LINE_WIDTH-1:0] event_up_sum;  // 8 bits: event line + LEAD_DEPTH + 1
        reg [WIDE_LINE_WIDTH-1:0] prev_up_sum;   // 8 bits: line before + LEAD_DEPTH + 1
        reg [LINE_IN_PAGE_WIDTH-1:0]  event_down_difference;  // 6 bits: event line - LEAD_DEPTH - 1
        reg [LINE_IN_PAGE_WIDTH-1:0]  prev_down_difference;   // 6 bits: line before - LEAD_DEPTH - 1
        event_line_wide = {{(WIDE_LINE_WIDTH-LINE_IN_PAGE_WIDTH){1'b0}}, event_line};
        prev_line_wide  = {{(WIDE_LINE_WIDTH-LINE_IN_PAGE_WIDTH){1'b0}}, prev_line};
        event_up_sum  = event_line_wide + STEP_LEAD;
        prev_up_sum   = prev_line_wide + STEP_LEAD;
        event_down_difference  = event_line - STEP_LEAD[LINE_IN_PAGE_WIDTH-1:0];
        prev_down_difference   = prev_line - STEP_LEAD[LINE_IN_PAGE_WIDTH-1:0];
        event_step_target_up  = (event_up_sum > LAST_LINE_WIDE) ? LAST_LINE : event_up_sum[LINE_IN_PAGE_WIDTH-1:0];
        prev_step_target_up   = (prev_up_sum > LAST_LINE_WIDE) ? LAST_LINE : prev_up_sum[LINE_IN_PAGE_WIDTH-1:0];
        event_step_target_down  = (event_line_wide >= STEP_LEAD) ? event_down_difference : {LINE_IN_PAGE_WIDTH{1'b0}};
        prev_step_target_down   = (prev_line_wide >= STEP_LEAD) ? prev_down_difference : {LINE_IN_PAGE_WIDTH{1'b0}};
    end // always step_target_proc

    always @* begin : s1_compare_proc
        integer lane_idx; // walks the lanes
        for (lane_idx = 0; lane_idx < BANKS; lane_idx = lane_idx + 1) begin
            lane_tag_hit[lane_idx]  = view_valid
                & (view_tag == lane_page_tag[lane_idx*PAGE_TAG_WIDTH +: PAGE_TAG_WIDTH]);
            lane_same_line[lane_idx] = (view_last_line == lane_line[lane_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH]);
            lane_line_up[lane_idx]   = ({1'b0, lane_line[lane_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH]}
                                   == view_last_line_plus_one);
            lane_line_down[lane_idx]   = (lane_line_plus_one[lane_idx*(LINE_IN_PAGE_WIDTH+1) +: LINE_IN_PAGE_WIDTH+1]
                                   == {1'b0, view_last_line});
            // push: every lane compared (none dropped), same tag compare
            push_lane_hit[lane_idx] = push_valid[lane_idx] & view_valid
                & (view_tag == push_page_tag[lane_idx*PAGE_TAG_WIDTH +: PAGE_TAG_WIDTH]);
        end // for lane_idx
    end // always s1_compare_proc

    // ---- S1 -> S2: any push lane on this card (reset: no push) ----
    always @(posedge clk) begin : push_reg_proc
        if (rst) begin
            push_q <= 1'b0;
        end
        else begin
            // a push while prefetching is off is ignored
            push_q <= (|push_lane_hit) & ~flush;
        end // else (rst)
    end // always push_reg_proc

    always @(posedge clk) begin : s1_reg_proc
        s1_tag_hit_q  <= |(lane_pick_onehot & lane_tag_hit);
        s1_same_line_q <= |(lane_pick_onehot & lane_same_line);
        s1_line_up_q   <= |(lane_pick_onehot & lane_line_up);
        s1_line_down_q   <= |(lane_pick_onehot & lane_line_down);
    end // always s1_reg_proc

    // ======================================================================
    // S2: the compare bits (E-1 wrote this card: use the event compares)
    // ======================================================================
    assign event_hit    = event_vld & (prev_wrote_card ? same_tag_as_prev : s1_tag_hit_q);
    assign same_line = prev_wrote_card ? same_line_as_prev : s1_same_line_q;
    assign line_up   = prev_wrote_card ? line_up_from_prev   : s1_line_up_q;
    assign line_down   = prev_wrote_card ? line_down_from_prev   : s1_line_down_q;
    // Raw flops instead of the view for ahead / target / direction / tag
    // where they decide a request (A3): an allocated view has confidence 0
    // and no pending, so with CONFIDENCE_START >= 1 its direct line comes from the
    // event line and it makes no scan line; the view select is then off
    // these paths (rule T-9).
    // "behind" is used only on a step (line_up: line = last + 1, line_down: line =
    // last - 1, no wrap), so ahead < line is ahead <= last and ahead > line
    // is ahead >= last: two card flops, not the event copy (rule T-9)
    // CB-9: both compares come from flops (lead flags, I-LEAD)
    assign behind_up = behind_up_q;
    assign behind_down = behind_down_q;

    assign confidence_zero   = (view_confidence == {CONFIDENCE_WIDTH{1'b0}});
    assign step_up      = line_up & (confidence_zero | view_direction_up);
    assign step_down      = line_down & (confidence_zero | ~view_direction_up);
    assign step_in_direction      = step_up | step_down;
    assign step_against_direction      = (line_up | line_down) & ~step_in_direction;
    assign ahead_passed = line_up ? behind_up : behind_down;

    always @* begin : step_rule_proc
        if (same_line) begin
            // same line again: card unchanged
            new_confidence  = view_confidence;
            new_direction_up   = view_direction_up;
            new_target_line   = view_target_line;
        end
        else if (step_in_direction) begin
            // a step in the direction (or the first step)
            new_confidence  = (view_confidence == CONFIDENCE_MAX_VALUE) ? view_confidence : (view_confidence + CONFIDENCE_ONE);
            new_direction_up   = line_up;
            new_target_line   = line_up ? event_target_up : event_target_down;
        end
        else if (step_against_direction) begin
            // a step against the direction: restart, direction flips
            new_confidence  = {CONFIDENCE_WIDTH{1'b0}};
            new_direction_up   = line_up;
            new_target_line   = line_up ? event_target_up : event_target_down;
        end
        else begin
            // any other jump: restart in place, direction unset
            new_confidence  = {CONFIDENCE_WIDTH{1'b0}};
            new_direction_up   = 1'b0;
            new_target_line   = event_target_down;
        end // else (jump)
    end // always step_rule_proc
    // a push in the same cycle counts as the event's trigger
    assign new_pend = (new_confidence >= CONFIDENCE_START_VALUE) & (event_miss_or_pf_hit | push_q | view_pend);
    // no event on the card: a push on a confirmed stream sets pending
    assign confidence_on_view = (view_confidence >= CONFIDENCE_START_VALUE);
    assign push_set           = push_q & confidence_on_view;
    assign pend_kept          = view_pend | push_set;

    // ======================================================================
    // S2: the direct candidate (the first request right after training)
    // ======================================================================
    // ahead + 1 / + 2 as LINE_IN_PAGE_WIDTH + 1 = 7-bit sums; the line in the page
    // wraps at 64 on purpose (63 + 1 = 0, the 6-bit wrap the duplicate
    // compares below rely on), so the low LINE_IN_PAGE_WIDTH = 6 bits are kept. The
    // top bit is unused: the same 6-bit add as before, no new logic level
    assign ahead_plus_one_sum = {1'b0, ahead_line_q} + {1'b0, LINE_ONE};
    assign ahead_plus_two_sum = {1'b0, ahead_line_q} + {1'b0, LINE_TWO};
    assign ahead_plus_one = ahead_plus_one_sum[LINE_IN_PAGE_WIDTH-1:0]; // 6 bits, wraps
    assign ahead_minus_one = ahead_line_q - LINE_ONE;
    assign ahead_plus_two = ahead_plus_two_sum[LINE_IN_PAGE_WIDTH-1:0]; // 6 bits, wraps
    assign ahead_minus_two = ahead_line_q - LINE_TWO;

    // ---- duplicates, before the rule picks the line: ahead + 1 == key
    //      is ahead == key - 1 (6-bit wrap), so the stored ahead is compared
    //      with the parent's key +/- 1 directly ----
    always @* begin : duplicate_proc
        integer key_idx; // walks the recent keys
        ahead_plus_one_duplicate  = 1'b0;
        ahead_minus_one_duplicate  = 1'b0;
        own_ahead_plus_one_duplicate = 1'b0;
        own_ahead_minus_one_duplicate = 1'b0;
        for (key_idx = 0; key_idx < NUM_RECENT_KEYS; key_idx = key_idx + 1) begin
            ahead_plus_one_duplicate = ahead_plus_one_duplicate | (recent_vld[key_idx] & recent_tag_match[key_idx]
                & (recent_line_minus_one[key_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH] == ahead_line_q));
            ahead_minus_one_duplicate = ahead_minus_one_duplicate | (recent_vld[key_idx] & recent_tag_match[key_idx]
                & (recent_line_plus_one[key_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH] == ahead_line_q));
            own_ahead_plus_one_duplicate = own_ahead_plus_one_duplicate | (recent_vld[key_idx]
                & (recent_tag[key_idx*PAGE_TAG_WIDTH +: PAGE_TAG_WIDTH] == tag_q)
                & (recent_line_minus_one[key_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH] == ahead_line_q));
            own_ahead_minus_one_duplicate = own_ahead_minus_one_duplicate | (recent_vld[key_idx]
                & (recent_tag[key_idx*PAGE_TAG_WIDTH +: PAGE_TAG_WIDTH] == tag_q)
                & (recent_line_plus_one[key_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH] == ahead_line_q));
        end // for key_idx
    end // always duplicate_proc

    // the next line and the done check, from the rule's outcome:
    // ahead = event line (ahead reset) or ahead = card's ahead (kept)
    assign use_event_line = ~same_line & (~step_in_direction | (view_confidence < CONFIDENCE_START_VALUE) | ahead_passed);
    // ahead kept after a step: new target = event target, direction = line_up;
    // on a step the event target is the step target of last_line_q (step_target_up_q,
    // step_target_down_q), so the check compares two card flops (rule T-9)
    assign kept_done_up = (ahead_line_q >= step_target_up_q);
    assign kept_done_down = (ahead_line_q <= step_target_down_q);

    // event branch: the rule restarts ahead at the event line; the new
    // direction is line_up (a step or flip sets it, a jump has line_up = 0)
    assign event_next_line = line_up ? event_line_plus_one : event_line_minus_one;
    assign event_leaves_page = line_up ? event_line_is_last : event_line_is_first;
    assign event_next_duplicate  = line_up ? event_line_plus_one_duplicate : event_line_minus_one_duplicate;
    // kept branch: same line (card unchanged) or a step with ahead kept
    assign kept_direction_up = same_line ? direction_up_q : line_up;
    assign kept_next_line  = kept_direction_up ? ahead_plus_one : ahead_minus_one;
    assign kept_done  = same_line ? ahead_at_target : (line_up ? kept_done_up : kept_done_down);
    assign kept_next_duplicate   = kept_direction_up ? ahead_plus_one_duplicate : ahead_minus_one_duplicate;
    assign kept_next_plus_one   = kept_direction_up ? ahead_plus_two : ahead_line_q;
    assign kept_next_minus_one   = kept_direction_up ? ahead_line_q : ahead_minus_two;
    // the late use_event_line picks a branch last
    // the late offer_slot_go (S3 offer flags) is kept to the last 2:1 select:
    // every next value is built for both of its values first (rule T-9)
    assign direct_wanted  = event_hit & new_pend & scan_idle;
    assign make_from_event    = direct_wanted & ~event_leaves_page;
    assign make_from_kept    = direct_wanted & ~kept_done;
    assign direct_make   = use_event_line ? make_from_event : make_from_kept;

    assign direct_vld   = offer_slot_go & direct_make;
    // the line itself is put together by the parent: one late bit
    // (use_event_line) per card instead of a 6-bit select per card (rule T-9)
    assign direct_from_event   = use_event_line;
    assign direct_step_up    = line_up;
    assign direct_kept_line    = kept_next_line;
    assign direct_kept_line_plus_one = kept_next_plus_one;
    assign direct_kept_line_minus_one = kept_next_minus_one;
    assign direct_duplicate   = use_event_line ? event_next_duplicate  : kept_next_duplicate;
    assign direct_store = view_store;

    // ======================================================================
    // S2: the scan values of this card (used when the scan picked it)
    // ======================================================================
    assign ahead_at_target = direction_up_q ? (ahead_line_q >= target_line_q) : (ahead_line_q <= target_line_q);
    assign ahead_next_line = direction_up_q ? ahead_plus_one : ahead_minus_one;
    always @* scan_line_duplicate = direction_up_q ? own_ahead_plus_one_duplicate : own_ahead_minus_one_duplicate;

    assign scan_go   = scan_sel & view_pend & ~ahead_at_target;
    assign scan_done = scan_sel & view_pend & ahead_at_target;
    assign scan_line = ahead_next_line;
    assign scan_line_plus_one  = direction_up_q ? ahead_plus_two : ahead_line_q;
    assign scan_line_minus_one  = direction_up_q ? ahead_line_q : ahead_minus_two;
    assign scan_duplicate  = scan_line_duplicate;

    // {pending, ahead} next: the late bit is event_path_hit (the behind compare
    // and the rule), offer_slot_go is early; so both event_path_hit values are built
    // first and a kept-hierarchy 2:1 by event_path_hit is the last gate (rule T-9)
    //   event_path_hit = 1: ahead = event line +/- 1 if a line goes, else the
    //               event line; pending = new_pend & ~event_leaves_page
    //   event_path_hit = 0: hit: kept ahead +/- 1 if a line goes, else the view;
    //               no hit: the scan line if it goes, else the view;
    //               pending ends when the kept ahead or the scan is done
    assign event_path_hit    = event_hit & use_event_line;
    assign ahead_next_event     = (offer_slot_go & make_from_event) ? event_next_line : event_line;
    assign pend_next_event   = new_pend & ~event_leaves_page;
    assign ahead_other_if_go    = event_hit ? (make_from_kept ? kept_next_line : view_ahead_line)
                           : (scan_go ? ahead_next_line : view_ahead_line);
    // no event on the card: a push (push_set) keeps / sets pending too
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

    // ======================================================================
    // CB-9: the lead state next {behind up, behind down, ahead - last},
    // built like pend_ahead_next: three candidates from the lead flop (view, +1,
    // -1) with their flags, the same early selects, event_path_hit last
    // ======================================================================
    assign lead_view         = allocate_copies[3] ? LEAD_ZERO : lead_q;
    // lead + 1 as a zero-extended LEAD_WIDTH + 1 = 8-bit sum (maximum 127 + 1
    // = 128, fits in 8 bits), kept to the low LEAD_WIDTH = 7 bits: the low
    // bits of an add do not depend on the extension, so the value is the
    // same as before for every input (the same 7-bit add; the top bit is
    // unused, no new logic level). A lead of +63 plus 1 would still wrap
    // to -64 here; whether lead = +63 can occur on this path is an open
    // question (not proven). LEAD_WIDTH is not widened.
    assign lead_plus_one_sum = {1'b0, lead_view}
                               + {{LEAD_WIDTH{1'b0}}, 1'b1}; // 8-bit add
    assign lead_plus_one     = lead_plus_one_sum[LEAD_WIDTH-1:0]; // 7 bits
    assign lead_minus_one    = lead_view - LEAD_ONE;
    assign lead_negative     = lead_view[LEAD_WIDTH-1];
    assign lead_is_zero      = (lead_view == LEAD_ZERO);
    assign lead_is_one       = (lead_view == LEAD_ONE);
    assign lead_is_minus_one = (lead_view == LEAD_MINUS_ONE);
    // the flags of each candidate from the view's bits (no adder in
    // front): x + 1 <= 0 is x < 0, x + 1 >= 0 is x >= -1,
    // x - 1 <= 0 is x <= 1, x - 1 >= 0 is x >= 1
    assign lead_state_same = {lead_negative | lead_is_zero,
                              ~lead_negative,
                              lead_view};
    assign lead_state_up   = {lead_negative,
                              ~lead_negative | lead_is_minus_one,
                              lead_plus_one};
    assign lead_state_down = {lead_negative | lead_is_zero | lead_is_one,
                              ~lead_negative & ~lead_is_zero,
                              lead_minus_one};
    // ahead +/- 1 by direction_up_q, last kept (scan line; same line kept)
    assign lead_state_ahead = direction_up_q ? lead_state_up : lead_state_down;
    // kept branch (hit, not use_event_line): last = event line = last + 0 / +1
    // / -1 (same_line / line_up / line_down)
    //   a line goes: ahead moves with last on a step (lead unchanged),
    //                ahead +/- 1 by direction_up_q on the same line
    //   no line:     ahead stays: lead - 1 on a step up, + 1 down
    assign lead_state_kept_go   = same_line ? lead_state_ahead
                                         : lead_state_same;
    assign lead_state_kept_stay = line_up ? lead_state_down
                                       : (line_down ? lead_state_up
                                               : lead_state_same);
    // the same selects as ahead_other_if_go / ahead_next_other, offer_slot_go after hit
    assign lead_state_if_go     = event_hit ? (make_from_kept ? lead_state_kept_go
                                               : lead_state_kept_stay)
                                      : (scan_go ? lead_state_ahead
                                                 : lead_state_same);
    assign lead_state_if_stop   = event_hit ? lead_state_kept_stay
                                      : lead_state_same;
    assign lead_state_if_other  = offer_slot_go ? lead_state_if_go
                                          : lead_state_if_stop;
    // event branch: ahead = event line +/- 1 (a line goes) or the event
    // line, last = event line: lead +1 / -1 / 0 (as ahead_next_event)
    assign lead_state_if_event  = (offer_slot_go & make_from_event)
                                  ? (line_up ? {1'b0, 1'b1, LEAD_ONE}
                                          : {1'b1, 1'b0, LEAD_MINUS_ONE})
                                  : {1'b1, 1'b1, LEAD_ZERO};
    l1d_pf3_mux2 #(.WIDTH (LEAD_STATE_WIDTH)) u_lead_state_mux (
        .sel (event_path_hit),
        .value_if_sel (lead_state_if_event),
        .value_if_not_sel (lead_state_if_other),
        .selected_value (lead_state_next)
    );

    // ======================================================================
    // the card's flops: training update (wins), scan write, allocation
    // ======================================================================
    // next victim class: an allocation now -> valid, confidence 0 (class
    // 1); else from the next valid bit and confidence (as the flops below)
    always @* begin : class_next_proc
        integer class_idx; // victim class
        confidence_next    = event_hit ? new_confidence : view_confidence;
        class_confidence = {CONFIDENCE_WIDTH{1'b0}};
        victim_class_next   = {NUM_VICTIM_CLASSES{1'b0}};
        victim_class_next[0] = ~view_valid;
        for (class_idx = 1; class_idx < NUM_VICTIM_CLASSES; class_idx = class_idx + 1) begin
            victim_class_next[class_idx] = view_valid & (confidence_next == class_confidence);
            class_confidence = class_confidence + CONFIDENCE_ONE;
        end // for class_idx
    end // always class_next_proc

    always @(posedge clk) begin : victim_class_proc
        if (rst) begin
            victim_class_q <= CLASS_FREE;
        end
        else if (allocate_next) begin
            victim_class_q <= CLASS_NEW;
        end
        else begin
            victim_class_q <= victim_class_next;
        end // else (no allocation)
    end // always victim_class_proc

    always @(posedge clk) begin : card_control_proc
        if (rst) begin
            valid_q <= 1'b0;
            pend_q  <= 1'b0;
        end
        else begin
            valid_q <= view_valid;
            if (flush) begin
                pend_q <= 1'b0;
            end
            else begin
                pend_q <= pend_ahead_next[LINE_IN_PAGE_WIDTH];
            end // else (hit / scan / hold / allocation)
        end // else (run)
    end // always card_control_proc

    always @(posedge clk) begin : card_data_proc
        // identity: the view (written by an allocation of the event before)
        tag_q   <= view_tag;
        store_q <= view_store;
        if (event_hit) begin
            page_q    <= event_page;
            last_line_q    <= event_line;
            last_line_plus_one_q <= {1'b0, event_line} + {{LINE_IN_PAGE_WIDTH{1'b0}}, 1'b1};
            direction_up_q     <= new_direction_up;
            confidence_q    <= new_confidence;
            target_line_q     <= new_target_line;
            step_target_up_q     <= event_step_target_up;
            step_target_down_q     <= event_step_target_down;
        end
        else begin
            page_q    <= view_page;
            last_line_q    <= view_last_line;
            last_line_plus_one_q <= view_last_line_plus_one;
            direction_up_q     <= view_direction_up;
            confidence_q    <= view_confidence;
            target_line_q     <= view_target_line;
            step_target_up_q     <= view_step_target_up;
            step_target_down_q     <= view_step_target_down;
        end // else (scan / hold / allocation)
        ahead_line_q <= pend_ahead_next[LINE_IN_PAGE_WIDTH-1:0];
        // CB-9: the lead state, written with ahead_line_q (same selects)
        lead_q      <= lead_state_next[LEAD_WIDTH-1:0];
        behind_down_q <= lead_state_next[LEAD_WIDTH];
        behind_up_q <= lead_state_next[LEAD_WIDTH+1];
    end // always card_data_proc

    assign pend_out  = view_pend;
    assign victim_class_out = victim_class_q;
    assign page_out  = view_page;
    assign tag_out   = view_tag;
    assign store_out = view_store;


endmodule

`default_nettype wire
`endif // L1D_PF3_STREAM_CARD_V
