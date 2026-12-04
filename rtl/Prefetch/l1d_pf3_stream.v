// ==========================================================================
// l1d_pf3_stream.v - stream prefetcher, 3-cycle version (training record
//                    at the unit pins -> request in the unit's output
//                    register three clock edges later)
// ==========================================================================
// IN SIMPLE WORDS : the same stream prefetcher as l1d_pf_stream: one note
//   card per 4 KB page (16 cards), a confidence counter per card, LEAD_DEPTH
//   lines asked ahead of the program in its direction, one request per
//   cycle at most, a duplicate filter of the last NUM_RECENT_KEYS requests, no PC
//   needed. What changed is the structure: every card compares itself
//   with the training lanes in S1 and updates itself in S2
//   (l1d_pf3_stream_card), and the first request of a stream comes
//   straight out of S2 (direct candidate) instead of waiting for the
//   scan. The scan (round robin over the pending cards) asks the rest.
//
// STAGES (one clock each):
//   S1  lowest-lane pick, page tag fold, line maths; every card compares
//       itself with the lanes; compares with the event before -> e1_*
//       (and NUM_EVENT_COPIES = 4 copies of the line / target operands, one per 4
//       cards, rule T-6)
//   S2  cards: step rule, write, direct candidate; scan: build the line
//       of the card picked one cycle before; victim for a miss -> the
//       offer flops: one flag per card (direct offer), the direct line
//       picked by the hit vector (one-hot, early) and put together from
//       one late bit (event line or kept ahead), the scan offer; the
//       offer's line + 1 and - 1 are registered too (key window; for
//       the direct offer both forms, event and kept, plus the late bit)
//   S3  offer = OR of the flags (cand_*, from flops; a duplicate flag
//       drops its line here); the direct key's line +/- 1 is picked
//       here from two flops by direct_from_event_q (CB-9);
//       l1d_pf3_rank sends
//       it (output register pf_req_*); the recent keys take the offer at
//       the end of S3. The cards of the event now in S2 check only the
//       recent keys: an S2 offer is made only when S3 is empty, so the
//       window of the last NUM_RECENT_KEYS sent keys is exactly as before.
//       Every key carries its line + 1 and - 1, so a card compares its
//       stored ahead line directly (ahead + 1 == key is ahead == key - 1).
//   Scan pick (X1) runs in parallel: it picks the next pending card one
//   cycle ahead (scan_sel_onehot_q), from flops.
//   PUSH lanes (L1D_PF_TRAIN_FRONT, 2026-12-03): when the training
//   record comes from the port front it carries no hit / miss. The
//   banks' outcomes come in on push_valid / push_addr (one lane per
//   bank, a miss or the first use of a prefetched line). Their page tags
//   are folded here like the training lanes and EVERY lane goes to
//   every card (no lane is picked, none dropped); a card whose page is
//   pushed sets pending if its confidence is on. push_valid = 0 gives
//   the old behaviour exactly.
//
// INSTANTIATED BY : l1d_prefetch_unit, instance u_stream, 1 copy.
//
// PARAMETERS:
//   name         default unit    meaning
//   BANKS           4       lanes   training lanes = banks
//   ADDR_WIDTH       64      bits    cache byte address
//   PHYSICAL_ADDR_WIDTH         56      bits    physical address bits used
//   LINE_BYTES   64      bytes   cache line
//   PAGE_BYTES   4096    bytes   prefetch never leaves this page
//   STREAM_ENTRIES  16      cards   stream table size (>= 2)
//   PAGE_TAG_WIDTH        12      bits    hashed page tag
//   LEAD_DEPTH        4       lines   lead kept ahead of the program (>= 1)
//   CONFIDENCE_START      2       count   confidence at which requests start (>=1)
//   CONFIDENCE_MAX     3       count   confidence saturation value
//   NUM_RECENT_KEYS     4       keys    last requested lines kept for dedupe
//   FRONT_TRAIN  0       flag    1 = records from the port front: no
//                                hit / miss on them, so a record on a
//                                page with no card allocates one, and
//                                the trigger comes only from push lanes
//
// PORTS (default widths; b = lane, bus slice [b*W +: W]):
//   clk, rst          in  1      clock, synchronous reset (high)
//   pf_enable         in  1      1 = on; 0 flushes (as l1d_pf_stream)
//   train_valid       in  4      training record per lane
//   train_no_train    in  4      do not train
//   train_addr        in  4x64   byte address
//   train_is_store    in  4      store access (unique stream)
//   train_miss        in  4      the access missed
//   train_pf_hit      in  4      the access hit a prefetched line
//   push_valid        in  4      FRONT_TRAIN: bank b saw a miss or a
//                                first use of a prefetched line (else 0)
//   push_addr         in  4x64   its byte address
//   held              in  1      rank still holds the stream's offer
//   candidate_valid        out 1      S3 offer: OR of 16 card flags + scan flag
//                                (copy for the rank's control logic)
//   candidate_valid_data     out 5      the same, BANKS+1 copies for the rank's
//                                data: bit b = bank b's line select, bit
//                                BANKS = the hold loads
//   candidate_line         out 58     its line address (flops, 2:1 by a flop)
//   candidate_line_scan    out 58     the scan offer's line (flops)
//   candidate_line_direct  out 58     the direct offer's line (flops)
//   candidate_pick_scan    out 1      1 = candidate_line is candidate_line_scan (own
//                                copy of the select flop): the rank
//                                compares both lines and picks last
//   candidate_bank         out 4      its bank, one-hot
//   candidate_unique       out 1      ask unique
//
// WORKED EXAMPLE (LEAD_DEPTH 4, page P, lines 50, 51, 52 all misses, idle):
//   52 at the pins in cycle t: S1 (t) compares; S2 (t+1) confirms the
//   stream (conf 2) and makes the direct candidate line 53 (bank 1);
//   S3 (t+2): rank sends it, pf_req_valid[1] = 1 in cycle t+3. The scan
//   then asks 54, 55, 56, one every second cycle (the candidate place is
//   free again after the rank decided).
//
// LOGIC LEVELS (T-9, estimates): S1 fold 2 + card compare 4 + lane AND-OR
//   2 = 8; S2 card about 9 -> per card offer flag; direct line: hit 1 +
//   16-input AND-OR 4 (parallel); late bit: kept AND-OR 3
//   (u_direct_event_or) + 2:1 1, fan-out 7; scan pick (round
//   robin over 16) about 6; victim (one-hot classes, lowest card of the
//   lowest class) about 7 + alloc AND 1; S3 offer OR of 17 flags 3,
//   built NUM_OFFER_COPIES = 11 times (rank control, rank data x 5, slot free, 4 key
//   loads); the key
//   window is flops only (the S3 offer is never in it when it counts).
//
// TIMING OPT (CB-9 R2, docs/CB9_DESIGN.md): direct_from_event (= OR of card_hit &
//   card_direct_from_event) is its own kept AND-OR, u_direct_event_or, so it does not
//   share the cards' event_path_hit AND; only direct_line (6 bits) waits for it in S2.
//   The direct key's line +/- 1 is registered in both forms
//   (direct_lp1_* / direct_lm1_*, event and kept) with direct_from_event
//   (direct_from_event_q) and picked in S3; d_lp1_q / d_lm1_q are gone.
//   Exact: offer_line_plus_one / offer_line_minus_one equal the old ones in every cycle.
//
// ASSUMPTIONS (V-9.2): A1 one record per cycle (lowest lane). A2 sizes
//   powers of two, CONFIDENCE_START <= CONFIDENCE_MAX, CONFIDENCE_START >= 1. A3 a prefetch is a
//   hint: dropping or repeating one costs speed only. A4 a card's
//   confidence never exceeds CONFIDENCE_MAX (it saturates).
// DIFFERENCES FROM l1d_pf_stream (no function removed):
//   D1 the first request of a stream comes directly from S2 when the
//      scan is idle; the order between streams can differ from the pure
//      round robin.
//   D2 the 2-entry output queue is replaced by the rank's hold place:
//      a candidate is made only when the place is free, so nothing is
//      overwritten (same as D3 of l1d_pf_stream).
// ==========================================================================
`ifndef L1D_PF3_STREAM_V
`define L1D_PF3_STREAM_V
`default_nettype none

module l1d_pf3_stream #(
    // ---- parameters first, each with its default (V-7.10) ----
    parameter BANKS          = 4,    // default 4 lanes
    parameter ADDR_WIDTH      = 64,   // default 64 bits: cache address
    parameter PHYSICAL_ADDR_WIDTH        = 56,   // default 56 bits: physical address
    parameter LINE_BYTES  = 64,   // default 64 bytes: cache line
    parameter PAGE_BYTES  = 4096, // default 4096 bytes: page limit
    parameter STREAM_ENTRIES = 16,   // default 16 cards
    parameter PAGE_TAG_WIDTH       = 12,   // default 12 bits: page tag
    parameter LEAD_DEPTH       = 4,    // default 4 lines: lead
    parameter CONFIDENCE_START     = 2,    // default 2: confidence to start
    parameter CONFIDENCE_MAX    = 3,    // default 3: confidence maximum
    parameter NUM_RECENT_KEYS    = 4,    // default 4: dedupe keys
    parameter FRONT_TRAIN    = 0     // default 0: bank-lane training
) (
    // ---- clock and reset ----
    input  wire                      clk,            // clock
    input  wire                      rst,            // sync reset, high
    input  wire                      pf_enable,      // 1 = on
    // ---- training records ----
    input  wire [BANKS-1:0]             train_valid,    // 4
    input  wire [BANKS-1:0]             train_no_train, // 4
    input  wire [BANKS*ADDR_WIDTH-1:0]      train_addr,     // 4 x 64
    input  wire [BANKS-1:0]             train_is_store, // 4
    input  wire [BANKS-1:0]             train_miss,     // 4
    input  wire [BANKS-1:0]             train_pf_hit,   // 4
    // ---- cache-side push events (front training; else 0) ----
    input  wire [BANKS-1:0]             push_valid,     // BANKS = 4: bank b pushes
    input  wire [BANKS*ADDR_WIDTH-1:0]  push_addr,      // 4 x 64: its address
    // ---- rank ----
    input  wire                      offer_held,           // offer still held
    // ---- offer (S3, from flops) ----
    output wire                      candidate_valid,     // offer
    output wire [BANKS:0]               candidate_valid_data,  // BANKS+1 = 5: same, data
                                                     //   copies (one per
                                                     //   bank + one)
    output wire [ADDR_WIDTH-$clog2(LINE_BYTES)-1:0] candidate_line, // 58 bits
    output wire [ADDR_WIDTH-$clog2(LINE_BYTES)-1:0] candidate_line_scan,   // 58 bits
    output wire [ADDR_WIDTH-$clog2(LINE_BYTES)-1:0] candidate_line_direct, // 58 bits
    output wire                      candidate_pick_scan, // 1 = scan line
    output reg  [BANKS-1:0]             candidate_bank,      // 4: one-hot
    output wire                      candidate_unique     // ask unique
);

    // ---- local constants (value at the default) ----
    localparam NUM_CARDS         = STREAM_ENTRIES;            // 16 cards
    localparam OFFSET_WIDTH   = $clog2(LINE_BYTES);     // 6 bits
    localparam PAGE_OFFSET_WIDTH     = $clog2(PAGE_BYTES);     // 12 bits
    localparam LINE_IN_PAGE_WIDTH      = PAGE_OFFSET_WIDTH - OFFSET_WIDTH;      // 6 bits line in page
    localparam PAGE_NUMBER_WIDTH = PHYSICAL_ADDR_WIDTH - PAGE_OFFSET_WIDTH;          // 44 bits
    localparam PAD_WIDTH      = ADDR_WIDTH - PHYSICAL_ADDR_WIDTH;          // 8 bits
    localparam CONFIDENCE_WIDTH     = $clog2(CONFIDENCE_MAX + 1);   // 2 bits
    localparam NUM_VICTIM_CLASSES       = CONFIDENCE_MAX + 2;           // 5 victim classes
    localparam BANK_WIDTH     = $clog2(BANKS);             // 2 bits
    localparam WIDE_LINE_WIDTH     = LINE_IN_PAGE_WIDTH + 2;              // 8 bits: no wrap
    localparam [LINE_IN_PAGE_WIDTH-1:0] LINE_TWO = 2;             // 2 lines
    localparam NUM_EVENT_COPIES       = 4;                      // 4 copies of the event
    localparam NUM_OFFER_COPIES       = BANKS + 7;                 // 11 copies of the offer
    // copies of the scan-offer flop sgo_q (fanout split, T-6): 0 = the
    // offer OR copies for the rank (control + data), 1 = the other offer
    // OR copies (slot free, key loads), 2 = the candidate_line page / unique
    // selects, 3 = the offer line / +-1 / tag selects and the bank
    // decode, 4 = candidate_pick_scan (the rank's compare selects)
    localparam NUM_SCAN_GO_COPIES       = 5;                      // 5 copies of sgo_q
                                                    //   compare operands
    localparam CARDS_PER_COPY        = NUM_CARDS / NUM_EVENT_COPIES;              // 4 cards per copy
    localparam EVENT_COPY_WIDTH       = 5 * LINE_IN_PAGE_WIDTH + 4;          // 34 bits per copy: 5
                                                    //   lines + 4 E-1 flags
    localparam [WIDE_LINE_WIDTH-1:0] LEAD_DEPTH_WIDE = LEAD_DEPTH;     // 4
    localparam [LINE_IN_PAGE_WIDTH-1:0]  LEAD_DEPTH_LINE  = LEAD_DEPTH;     // 4, LINE_IN_PAGE_WIDTH = 6 bits
    localparam [WIDE_LINE_WIDTH-1:0] LAST_LINE_WIDE  = (1 << LINE_IN_PAGE_WIDTH) - 1; // 63
    localparam [LINE_IN_PAGE_WIDTH-1:0]  LAST_LINE  = (1 << LINE_IN_PAGE_WIDTH) - 1; // 63
    localparam [LINE_IN_PAGE_WIDTH-1:0]  LINE_ONE    = 1;         // 1

    // ---- S1: lanes ----
    reg  [BANKS-1:0]            lane_pick_onehot;      // 4: chosen lane
    reg                      lower_lane_seen;      // a lower lane has one
    reg  [BANKS*PAGE_TAG_WIDTH-1:0]      lane_page_tag;       // 4 x 12
    reg  [BANKS*PAGE_TAG_WIDTH-1:0]      push_page_tag;       // BANKS x PAGE_TAG_WIDTH = 4 x 12: push page tags
    wire [BANKS-1:0]                     push_valid_on;       // BANKS = 4: push lanes, gated by pf_enable
    wire [BANKS*LINE_IN_PAGE_WIDTH-1:0]      lane_line;      // 4 x 6
    wire [BANKS*(LINE_IN_PAGE_WIDTH+1)-1:0]  lane_line_plus_one;   // 4 x 7
    reg  [BANKS*LINE_IN_PAGE_WIDTH-1:0]      lane_target_up;    // 4 x 6
    reg  [BANKS*LINE_IN_PAGE_WIDTH-1:0]      lane_target_down;    // 4 x 6
    reg  [WIDE_LINE_WIDTH-1:0]        line_wide;      // scratch, 8 bits
    reg  [WIDE_LINE_WIDTH-1:0]        target_up_sum;         // scratch, 8 bits
    reg  [LINE_IN_PAGE_WIDTH-1:0]         target_down_difference;        // scratch, LINE_IN_PAGE_WIDTH = 6 bits
    reg                      event_picked;       // a record is chosen
    reg  [PAGE_TAG_WIDTH-1:0]         pick_page_tag;       // 12 bits
    reg  [PAGE_NUMBER_WIDTH-1:0]    pick_page;      // 44 bits
    reg  [LINE_IN_PAGE_WIDTH-1:0]         pick_line;      // 6 bits
    reg  [LINE_IN_PAGE_WIDTH-1:0]         pick_target_up;    // 6 bits
    reg  [LINE_IN_PAGE_WIDTH-1:0]         pick_target_down;    // 6 bits
    // the picked line + 1 / + 2 without overflow (the low LINE_IN_PAGE_WIDTH bits are
    // the wrapped line, see the assigns after lane_pick_proc)
    wire [LINE_IN_PAGE_WIDTH:0]           pick_line_plus_one_sum; // LINE_IN_PAGE_WIDTH + 1 = 7 bits: + 1
    wire [LINE_IN_PAGE_WIDTH:0]           pick_line_plus_two_sum; // LINE_IN_PAGE_WIDTH + 1 = 7 bits: + 2
    reg                      pick_miss_or_pf_hit;      // miss or pf hit
    reg                      pick_miss;      // missed
    reg                      pick_store;     // store
    reg                      pick_same_tag;  // tag == E-1's tag
    reg                      pick_same_line;      // line == E-1's line
    reg                      pick_line_up;        // line == E-1's line + 1
    reg                      pick_line_down;        // line == E-1's line - 1

    // ---- S1 -> S2 registers ----
    reg                      event_vld_q;         // event valid
    reg  [PAGE_TAG_WIDTH-1:0]         event_tag_q;         // 12 bits
    reg  [PAGE_NUMBER_WIDTH-1:0]    event_page_q;        // 44 bits
    reg  [LINE_IN_PAGE_WIDTH-1:0]         event_line_q;        // 6 bits
    reg  [LINE_IN_PAGE_WIDTH:0]           event_line_plus_one_wide_q;    // 7 bits, line + 1
    reg  [LINE_IN_PAGE_WIDTH-1:0]         event_line_plus_one_q;     // 6 bits
    reg  [LINE_IN_PAGE_WIDTH-1:0]         event_line_minus_one_q;     // 6 bits
    reg  [LINE_IN_PAGE_WIDTH-1:0]         event_line_plus_two_q;     // 6 bits, line + 2
    reg  [LINE_IN_PAGE_WIDTH-1:0]         event_line_minus_two_q;     // 6 bits, line - 2
    reg                      event_line_is_last_q;         // line is 63
    reg                      event_line_is_first_q;         // line is 0
    reg  [LINE_IN_PAGE_WIDTH-1:0]         event_target_down_q;      // 6 bits
    // copies of {E-1 same tag, same, up, down, line, line + 1, line - 1,
    // target up, target down} for the cards (fanout CARDS_PER_COPY each, rule T-6)
    wire [NUM_EVENT_COPIES*EVENT_COPY_WIDTH-1:0]     event_copy_word;        // 4 x 34 bits
    // copies of offer_slot_free & pf_enable for the cards (one per CARDS_PER_COPY cards):
    // the S3 offer OR is built in each copy (kept hierarchy)
    wire [NUM_CARDS:0]              offer_flags;     // 17: scan + 16 direct flags
    wire [NUM_EVENT_COPIES-1:0]          candidate_valid_copies;        // 4: copies of candidate_valid
    // more copies of the S3 offer flag, each its own OR (kept hierarchy):
    // 0 = rank control, 1 = rank data, 2 = slot free here, 3..6 = the
    // recent-key loads (valid + tag, line, line + 1, line - 1); rule T-6
    wire [NUM_OFFER_COPIES-1:0]          offer_valid_copies;       // 11: copies of candidate_valid
    wire [NUM_EVENT_COPIES-1:0]          offer_slot_go_copies;     // 4: the offer place is free
    reg                      event_miss_or_pf_hit_q;        // miss or pf hit
    reg                      event_miss_q;        // missed
    reg                      event_store_q;       // store
    reg  [NUM_CARDS-1:0]            prev_card_mask_q;        // 16: cards E-1 wrote

    // ---- cards ----
    wire [NUM_CARDS-1:0]            card_hit;       // 16
    wire [NUM_CARDS-1:0]            card_pend;      // 16
    wire [NUM_CARDS*NUM_VICTIM_CLASSES-1:0]       card_victim_class;     // 16 x 5: victim class
    wire [NUM_CARDS-1:0]            card_direct_vld;      // 16: direct candidate
    wire [NUM_CARDS-1:0]            card_direct_from_event;      // 16: line from the event line
    wire [NUM_CARDS-1:0]            card_direct_step_up;       // 16: the event steps up
    wire [NUM_CARDS*LINE_IN_PAGE_WIDTH-1:0]      card_direct_kept_line;     // 16 x 6: kept-ahead line
    wire [NUM_CARDS*LINE_IN_PAGE_WIDTH-1:0]      card_kept_line_plus_one;      // 16 x 6: line + 1
    wire [NUM_CARDS*LINE_IN_PAGE_WIDTH-1:0]      card_kept_line_minus_one;      // 16 x 6: line - 1
    wire [NUM_CARDS-1:0]            card_direct_duplicate;      // 16
    wire [NUM_CARDS-1:0]            card_direct_store;    // 16
    wire [NUM_CARDS-1:0]            card_scan_go;       // 16: scan: line to ask
    wire [NUM_CARDS*LINE_IN_PAGE_WIDTH-1:0]      card_scan_line;     // 16 x 6
    wire [NUM_CARDS*LINE_IN_PAGE_WIDTH-1:0]      card_scan_line_plus_one;      // 16 x 6: line + 1
    wire [NUM_CARDS*LINE_IN_PAGE_WIDTH-1:0]      card_scan_line_minus_one;      // 16 x 6: line - 1
    wire [NUM_CARDS-1:0]            card_scan_duplicate;      // 16
    wire [NUM_CARDS*PAGE_NUMBER_WIDTH-1:0] card_page;      // 16 x 44
    wire [NUM_CARDS*PAGE_TAG_WIDTH-1:0]      card_tag;       // 16 x 12
    wire [NUM_CARDS-1:0]            card_store;     // 16
    wire [NUM_CARDS-1:0]            card_allocate;     // 16: allocate now
    wire [NUM_CARDS-1:0]            prev_wrote_card;      // 16: E-1 wrote the card

    // ---- S2: allocation ----
    wire                     any_card_hit;        // a card is the event's
    wire                     allocate_card;          // allocate a card
    // victim order as one-hot classes: class 0 = free card, class k =
    // valid with confidence k - 1 (old rank order: free first, then lowest
    // confidence, then lowest index)
    reg  [NUM_VICTIM_CLASSES*NUM_CARDS-1:0]       class_card_mask;    // 5 x 16: cards of class k
    reg  [NUM_VICTIM_CLASSES-1:0]          lower_class_has_card;    // 5: a lower class has a card
    wire [NUM_VICTIM_CLASSES*NUM_CARDS-1:0]       class_first_card;    // 5 x 16: lowest card of class k
    wire [NUM_VICTIM_CLASSES-1:0]          class_has_card;      // 5: class k has a card
    reg  [NUM_CARDS-1:0]            victim_card_onehot;         // 16: one-hot

    // ---- recent keys (written at the end of S3) and the key window ----
    reg  [NUM_RECENT_KEYS-1:0]       recent_vld_q;    // 4
    reg  [NUM_RECENT_KEYS*PAGE_TAG_WIDTH-1:0] recent_tag_q;    // 4 x 12
    reg  [NUM_RECENT_KEYS*LINE_IN_PAGE_WIDTH-1:0] recent_line_q;   // 4 x 6
    reg  [NUM_RECENT_KEYS*LINE_IN_PAGE_WIDTH-1:0] recent_line_plus_one_q;    // 4 x 6: each key line + 1
    reg  [NUM_RECENT_KEYS*LINE_IN_PAGE_WIDTH-1:0] recent_line_minus_one_q;    // 4 x 6: each key line - 1
    wire [NUM_RECENT_KEYS-1:0]       recent_tag_match;    // 4: key tag == event_tag_q
    wire [NUM_RECENT_KEYS-1:0]       recent_is_event_plus_one;     // 4: key == {e1 tag, line + 1}
    wire [NUM_RECENT_KEYS-1:0]       recent_is_event_minus_one;     // 4: key == {e1 tag, line - 1}
    wire                      event_line_plus_one_duplicate;     // e1 line + 1 was sent
    wire                      event_line_minus_one_duplicate;     // e1 line - 1 was sent

    // ---- scan (round robin over pending cards, one cycle ahead) ----
    reg  [NUM_CARDS-1:0]            round_robin_mask_q;      // 16: cards after the last
    reg  [NUM_CARDS-1:0]            scan_sel_onehot_q;          // 16: picked card, one-hot
    reg                      scan_sel_vld_q;      // a card is picked
    reg  [NUM_CARDS-1:0]            scan_after_mask;      // 16: pending after mask
    reg  [NUM_CARDS-1:0]            scan_search_base;      // 16: where to search
    reg  [NUM_CARDS-1:0]            scan_pick_onehot;       // 16: next pick
    reg  [NUM_CARDS-1:0]            scan_mask_next;     // 16: next mask
    reg                      scan_pick_seen;      // scratch
    wire                     offer_slot_free;      // the offer place is free
    wire                     scan_take;      // the scan line may go
    reg                      scan_go;           // scan: a line to ask
    reg  [LINE_IN_PAGE_WIDTH-1:0]         scan_line;         // 6 bits
    reg                      scan_duplicate;          // duplicate
    reg  [PAGE_NUMBER_WIDTH-1:0]    scan_page;         // 44 bits
    reg  [PAGE_TAG_WIDTH-1:0]         scan_tag;          // 12 bits
    reg                      scan_store;        // store stream
    reg  [LINE_IN_PAGE_WIDTH-1:0]         direct_line;         // 6 bits: hit card's line
    wire                     direct_from_event;          // it comes from the event line
                                             //   (CB-9: u_direct_event_or)
    reg                      direct_step_up;           // the event steps up
    reg  [LINE_IN_PAGE_WIDTH-1:0]         direct_kept_line;           // 6 bits: kept-ahead line
    reg  [LINE_IN_PAGE_WIDTH-1:0]         direct_kept_plus_one;        // 6 bits: + 1
    reg  [LINE_IN_PAGE_WIDTH-1:0]         direct_kept_minus_one;        // 6 bits: - 1
    reg  [LINE_IN_PAGE_WIDTH-1:0]         scan_line_plus_one;          // 6 bits: scan line + 1
    reg  [LINE_IN_PAGE_WIDTH-1:0]         scan_line_minus_one;          // 6 bits: scan line - 1
    // CB-9: the direct key's line +/- 1 in both forms (S2 -> S3 flops);
    // S3 picks by direct_from_event_q (the old S2 select, one flop later)
    reg  [LINE_IN_PAGE_WIDTH-1:0]         direct_plus_one_event; // LINE_IN_PAGE_WIDTH = 6 bits: event form + 1
    reg  [LINE_IN_PAGE_WIDTH-1:0]         direct_minus_one_event; // LINE_IN_PAGE_WIDTH = 6 bits: event form - 1
    reg                      direct_from_event_q; // direct_from_event (flop)
    reg  [LINE_IN_PAGE_WIDTH-1:0]         direct_plus_one_event_q;  // LINE_IN_PAGE_WIDTH = 6 bits
    reg  [LINE_IN_PAGE_WIDTH-1:0]         direct_plus_one_kept_q;   // LINE_IN_PAGE_WIDTH = 6 bits
    reg  [LINE_IN_PAGE_WIDTH-1:0]         direct_minus_one_event_q;  // LINE_IN_PAGE_WIDTH = 6 bits
    reg  [LINE_IN_PAGE_WIDTH-1:0]         direct_minus_one_kept_q;   // LINE_IN_PAGE_WIDTH = 6 bits
    reg  [LINE_IN_PAGE_WIDTH-1:0]         scan_line_plus_one_q;        // 6 bits (flop)
    reg  [LINE_IN_PAGE_WIDTH-1:0]         scan_line_minus_one_q;        // 6 bits (flop)
    reg                      direct_store;        // hit card's store bit

    // ---- offer flops (S2 -> S3) ----
    reg  [NUM_CARDS-1:0]            direct_vld_q;         // 16: direct line per card
    reg  [NUM_CARDS-1:0]            direct_duplicate_q;         // 16: it is a duplicate
    wire [NUM_CARDS-1:0]            direct_offer;         // 16: S3 direct offer per card
    reg  [LINE_IN_PAGE_WIDTH-1:0]         direct_line_q;       // 6 bits: direct line
    reg                      direct_store_q;      // direct: store stream
    reg  [PAGE_TAG_WIDTH-1:0]         prev_tag_q;         // 12 bits: direct key tag
    reg  [PAGE_NUMBER_WIDTH-1:0]    prev_page_q;        // 44 bits: direct page
    reg  [LINE_IN_PAGE_WIDTH-1:0]         prev_line_q;        // 6 bits: event before's line
    reg  [LINE_IN_PAGE_WIDTH:0]           prev_line_plus_one_wide_q;    // 7 bits: its line + 1
    reg  [LINE_IN_PAGE_WIDTH-1:0]         prev_target_down_q;      // 6 bits: its down target
    reg                      prev_store_q;       // its store bit
    reg                      scan_duplicate_q;         // it is a duplicate
    wire                     scan_offer;         // S3 scan offer (rank
                                             //   offer OR copies)
    wire                     scan_offer_copy;       // the same from copy 1 (the
                                             //   other offer OR copies)
    wire [NUM_SCAN_GO_COPIES-1:0]          scan_go_copies;         // 5: copies of sgo_q
    wire [NUM_CARDS:0]              offer_flags_copy;   // 17: {scan_offer_copy, doffer}
    reg  [LINE_IN_PAGE_WIDTH-1:0]         scan_line_q;       // 6 bits
    reg  [PAGE_NUMBER_WIDTH-1:0]    scan_page_q;       // 44 bits
    reg  [PAGE_TAG_WIDTH-1:0]         scan_tag_q;        // 12 bits
    reg                      scan_store_q;      // store stream
    wire [PAGE_TAG_WIDTH-1:0]         offer_tag;      // 12 bits: offer key tag
    wire [LINE_IN_PAGE_WIDTH-1:0]         offer_line;     // 6 bits: offer key line
    wire [LINE_IN_PAGE_WIDTH-1:0]         offer_line_plus_one;      // 6 bits: offer line + 1
    wire [LINE_IN_PAGE_WIDTH-1:0]         offer_line_minus_one;      // 6 bits: offer line - 1

    // ======================================================================
    // S1: lane values (from the pins)
    // ======================================================================
    genvar train_lane_idx; // training lane
    generate
        for (train_lane_idx = 0; train_lane_idx < BANKS; train_lane_idx = train_lane_idx + 1) begin : g_lane_line
            assign lane_line[train_lane_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH] =
                train_addr[train_lane_idx*ADDR_WIDTH + OFFSET_WIDTH +: LINE_IN_PAGE_WIDTH];
            assign lane_line_plus_one[train_lane_idx*(LINE_IN_PAGE_WIDTH+1) +: LINE_IN_PAGE_WIDTH+1] =
                {1'b0, train_addr[train_lane_idx*ADDR_WIDTH + OFFSET_WIDTH +: LINE_IN_PAGE_WIDTH]}
                + {{LINE_IN_PAGE_WIDTH{1'b0}}, 1'b1};
        end // for train_lane_idx
    endgenerate

    always @* begin : lane_tag_target_proc
        integer lane_idx; // training lane
        integer bit_idx;  // page number bit
        lane_page_tag = {(BANKS*PAGE_TAG_WIDTH){1'b0}};
        for (lane_idx = 0; lane_idx < BANKS; lane_idx = lane_idx + 1) begin
            // page tag: page number XOR-folded into PAGE_TAG_WIDTH bits
            for (bit_idx = 0; bit_idx < PAGE_NUMBER_WIDTH; bit_idx = bit_idx + 1) begin
                lane_page_tag[lane_idx*PAGE_TAG_WIDTH + (bit_idx % PAGE_TAG_WIDTH)] =
                    lane_page_tag[lane_idx*PAGE_TAG_WIDTH + (bit_idx % PAGE_TAG_WIDTH)]
                    ^ train_addr[lane_idx*ADDR_WIDTH + PAGE_OFFSET_WIDTH + bit_idx];
            end // for bit_idx
            // stream end targets: line + LEAD_DEPTH (capped) and line - LEAD_DEPTH
            line_wide = {{(WIDE_LINE_WIDTH-LINE_IN_PAGE_WIDTH){1'b0}},
                         lane_line[lane_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH]};
            target_up_sum    = line_wide + LEAD_DEPTH_WIDE;
            lane_target_up[lane_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH] =
                (target_up_sum > LAST_LINE_WIDE) ? LAST_LINE : target_up_sum[LINE_IN_PAGE_WIDTH-1:0];
            target_down_difference   = lane_line[lane_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH] - LEAD_DEPTH_LINE;
            lane_target_down[lane_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH] =
                (line_wide >= LEAD_DEPTH_WIDE) ? target_down_difference
                                          : {LINE_IN_PAGE_WIDTH{1'b0}};
        end // for lane_idx
    end // always lane_tag_target_proc

    // ---- push lanes: the same XOR fold of the page number (1 copy) ----
    always @* begin : push_tag_proc
        integer lane_idx; // push lane
        integer bit_idx;  // page number bit
        push_page_tag = {(BANKS*PAGE_TAG_WIDTH){1'b0}};
        for (lane_idx = 0; lane_idx < BANKS; lane_idx = lane_idx + 1) begin
            for (bit_idx = 0; bit_idx < PAGE_NUMBER_WIDTH; bit_idx = bit_idx + 1) begin
                // fold bit b of the page number into tag bit b % PAGE_TAG_WIDTH
                push_page_tag[lane_idx*PAGE_TAG_WIDTH + (bit_idx % PAGE_TAG_WIDTH)] =
                    push_page_tag[lane_idx*PAGE_TAG_WIDTH + (bit_idx % PAGE_TAG_WIDTH)]
                    ^ push_addr[lane_idx*ADDR_WIDTH + PAGE_OFFSET_WIDTH + bit_idx];
            end // for bit_idx
        end // for lane_idx
    end // always push_tag_proc
    // a push only while prefetching is on
    assign push_valid_on = push_valid & {BANKS{pf_enable}};

    // ---- S1: lowest trainable lane, its values, compares with E-1 ----
    always @* begin : lane_pick_proc
        integer lane_idx; // training lane
        lower_lane_seen = 1'b0;
        for (lane_idx = 0; lane_idx < BANKS; lane_idx = lane_idx + 1) begin
            lane_pick_onehot[lane_idx] = train_valid[lane_idx]
                                  & ~train_no_train[lane_idx] & ~lower_lane_seen;
            lower_lane_seen = lower_lane_seen
                        | (train_valid[lane_idx] & ~train_no_train[lane_idx]);
        end // for lane_idx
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
            // FRONT_TRAIN: no trigger on the record (push lanes give
            // it), and any record may allocate (its miss is unknown)
            pick_miss_or_pf_hit   = pick_miss_or_pf_hit | (lane_pick_onehot[lane_idx]
                          & (train_miss[lane_idx] | train_pf_hit[lane_idx])
                          & (FRONT_TRAIN == 0));
            pick_miss   = pick_miss | (lane_pick_onehot[lane_idx]
                          & (train_miss[lane_idx] | (FRONT_TRAIN != 0)));
            pick_store  = pick_store | (lane_pick_onehot[lane_idx]
                          & train_is_store[lane_idx]);
            // compares with the event now in S2 (its card is being written,
            // so the cards' own S1 compares are stale for that card)
            pick_same_tag = pick_same_tag | (lane_pick_onehot[lane_idx]
                & (lane_page_tag[lane_idx*PAGE_TAG_WIDTH +: PAGE_TAG_WIDTH] == event_tag_q));
            pick_same_line = pick_same_line | (lane_pick_onehot[lane_idx]
                & (lane_line[lane_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH] == event_line_q));
            pick_line_up   = pick_line_up | (lane_pick_onehot[lane_idx]
                & ({1'b0, lane_line[lane_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH]} == event_line_plus_one_wide_q));
            pick_line_down   = pick_line_down | (lane_pick_onehot[lane_idx]
                & (lane_line_plus_one[lane_idx*(LINE_IN_PAGE_WIDTH+1) +: LINE_IN_PAGE_WIDTH+1]
                   == {1'b0, event_line_q}));
        end // for lane_idx
    end // always lane_pick_proc

    // ---- S1: the picked line + 1 / + 2 as LINE_IN_PAGE_WIDTH + 1 = 7-bit sums ----
    // the line in the page wraps at 64 on purpose (63 + 1 = 0): the low
    // LINE_IN_PAGE_WIDTH = 6 bits are kept (event_line_plus_one_q, event_line_plus_two_q and the event copy
    // u_event_copy_reg); the top bit is unused, so it is the same 6-bit add as before
    // (no new logic level). event_line_plus_one_wide_q keeps the unwrapped line + 1.
    assign pick_line_plus_one_sum = {1'b0, pick_line} + {1'b0, LINE_ONE};
    assign pick_line_plus_two_sum = {1'b0, pick_line} + {1'b0, LINE_TWO};

    always @(posedge clk) begin : s1_reg_proc
        if (rst) begin
            event_vld_q <= 1'b0;
        end
        else begin
            event_vld_q <= event_picked & pf_enable;
        end // rst
        event_tag_q      <= pick_page_tag;
        event_page_q     <= pick_page;
        event_line_q     <= pick_line;
        event_line_plus_one_wide_q <= {1'b0, pick_line} + {{LINE_IN_PAGE_WIDTH{1'b0}}, 1'b1};
        event_line_plus_one_q  <= pick_line_plus_one_sum[LINE_IN_PAGE_WIDTH-1:0]; // 6 bits, wraps
        event_line_minus_one_q  <= pick_line - LINE_ONE;
        event_line_plus_two_q  <= pick_line_plus_two_sum[LINE_IN_PAGE_WIDTH-1:0]; // 6 bits, wraps
        event_line_minus_two_q  <= pick_line - LINE_TWO;
        event_line_is_last_q      <= (pick_line == LAST_LINE);
        event_line_is_first_q      <= (pick_line == {LINE_IN_PAGE_WIDTH{1'b0}});
        event_target_down_q   <= pick_target_down;
        event_miss_or_pf_hit_q     <= pick_miss_or_pf_hit;
        event_miss_q     <= pick_miss;
        event_store_q    <= pick_store;
    end // always s1_reg_proc

    // ======================================================================
    // S2: key window = the NUM_RECENT_KEYS sent keys (flops only). The offer now
    // in S3 is not in it: an S2 offer (scan or direct) is made only when
    // the S3 place is empty (scan_take and offer_slot_go need ~candidate_valid), so
    // whenever an S2 duplicate flag is used, no key is in S3 and the
    // window is exactly the recent keys (no late valid bit, rule T-9)
    // ======================================================================
    assign offer_tag  = scan_go_copies[3] ? scan_tag_q  : prev_tag_q;
    assign offer_line = scan_go_copies[3] ? scan_line_q : direct_line_q;
    // the keys' line +/- 1 (6-bit wrap, as the cards' ahead +/- 1): the
    // cards compare their stored ahead line with these instead of adding
    // 1 to ahead first; the offer's come ready-made from the card (flops)
    // CB-9: the direct key's +/- 1 select moved behind the S2 flops
    assign offer_line_plus_one = scan_go_copies[3] ? scan_line_plus_one_q
                     : (direct_from_event_q ? direct_plus_one_event_q
                                            : direct_plus_one_kept_q);
    assign offer_line_minus_one = scan_go_copies[3] ? scan_line_minus_one_q
                     : (direct_from_event_q ? direct_minus_one_event_q
                                            : direct_minus_one_kept_q);

    genvar key_idx; // window key
    generate
        for (key_idx = 0; key_idx < NUM_RECENT_KEYS; key_idx = key_idx + 1) begin : g_recent_match
            assign recent_tag_match[key_idx] = (recent_tag_q[key_idx*PAGE_TAG_WIDTH +: PAGE_TAG_WIDTH] == event_tag_q);
            // the event's line +/- 1 among the keys (same for every card)
            assign recent_is_event_plus_one[key_idx] = recent_vld_q[key_idx] & recent_tag_match[key_idx]
                & (recent_line_q[key_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH] == event_line_plus_one_q);
            assign recent_is_event_minus_one[key_idx] = recent_vld_q[key_idx] & recent_tag_match[key_idx]
                & (recent_line_q[key_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH] == event_line_minus_one_q);
        end // for key_idx
    endgenerate
    assign event_line_plus_one_duplicate = |recent_is_event_plus_one;
    assign event_line_minus_one_duplicate = |recent_is_event_minus_one;

    // ======================================================================
    // S2: the cards
    // ======================================================================
    genvar event_copy_idx; // event operand copy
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
                       pick_line_plus_one_sum[LINE_IN_PAGE_WIDTH-1:0], // 6 bits: + 1, wraps
                       pick_line - LINE_ONE,
                       pick_target_up, pick_target_down}),
                .copy_q   (event_copy_word[event_copy_idx*EVENT_COPY_WIDTH +: EVENT_COPY_WIDTH])
            );
        end // for event_copy_idx
    endgenerate

    genvar stream_card_idx; // stream card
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
        end // for stream_card_idx
    endgenerate

    // ---- S2: allocation of a card for a missing page ----
    assign any_card_hit = |card_hit;
    assign allocate_card   = event_vld_q & ~any_card_hit & event_miss_q;

    // Same choice as the rank compare (free first, then lowest confidence,
    // then lowest index), built flat from the cards' class flops: per class
    // the lowest card by a kept-hierarchy log-depth find-first (4 OR levels
    // + 1, in parallel for the 5 classes), "a lower class has a card" from
    // the find-first's any bit (prefix of 5), combine 2 = about 8 levels
    // with no ripple chain (rule T-9). Assumes conf <= CONFIDENCE_MAX (A4).
    always @* begin : class_card_mask_proc
        integer card_idx;  // card
        integer class_idx; // victim class
        // the cards keep their class as a one-hot flop (victim_class_out)
        for (class_idx = 0; class_idx < NUM_VICTIM_CLASSES; class_idx = class_idx + 1) begin
            for (card_idx = 0; card_idx < NUM_CARDS; card_idx = card_idx + 1) begin
                class_card_mask[class_idx*NUM_CARDS + card_idx] =
                    card_victim_class[card_idx*NUM_VICTIM_CLASSES + class_idx];
            end // for card_idx
        end // for class_idx
    end // always class_card_mask_proc

    genvar victim_class_idx; // generate index: victim class
    generate
        for (victim_class_idx = 0; victim_class_idx < NUM_VICTIM_CLASSES; victim_class_idx = victim_class_idx + 1) begin : g_victim_class
            l1d_pf3_ffs #(.WIDTH (NUM_CARDS)) u_class_first_card (
                .in_bits  (class_card_mask[victim_class_idx*NUM_CARDS +: NUM_CARDS]),
                .lowest_onehot  (class_first_card[victim_class_idx*NUM_CARDS +: NUM_CARDS]),
                .second_lowest_onehot (),
                .any_set (class_has_card[victim_class_idx]),
                .two_or_more_set ()
            );
        end // for victim_class_idx
    endgenerate

    always @* begin : victim_card_proc
        integer class_idx; // victim class
        lower_class_has_card[0] = 1'b0;
        for (class_idx = 1; class_idx < NUM_VICTIM_CLASSES; class_idx = class_idx + 1) begin
            lower_class_has_card[class_idx] = lower_class_has_card[class_idx-1]
                | class_has_card[class_idx-1];
        end // for class_idx
        victim_card_onehot = {NUM_CARDS{1'b0}};
        for (class_idx = 0; class_idx < NUM_VICTIM_CLASSES; class_idx = class_idx + 1) begin
            victim_card_onehot = victim_card_onehot | (class_first_card[class_idx*NUM_CARDS +: NUM_CARDS]
                               & {NUM_CARDS{~lower_class_has_card[class_idx]}});
        end // for class_idx
    end // always victim_card_proc

    // ---- S2 (CB-9): direct_from_event = OR of card_hit & card_direct_from_event as its own
    //      kept block, so it does not share the cards' event_path_hit AND (which
    //      also drives the ahead / lead selects) ----
    l1d_pf3_keep_or #(.TERMS (NUM_CARDS)) u_direct_event_or (
        .keep_terms   (card_hit),
        .drop_terms (~card_direct_from_event),
        .any_kept  (direct_from_event)
    );

    // ---- S2: offers. A new offer only when the place is free (no offer
    //      in S3 and none held by the rank) ----
    assign offer_slot_free = ~offer_valid_copies[BANKS+2] & ~offer_held;
    assign scan_take = offer_slot_free & pf_enable;
    // direct offer allowed: offer_slot_go_copies & ~scan_sel_vld_q (inside the cards)

    always @* begin : offer_select_proc
        integer card_idx; // stream card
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
            // scan: the card picked one cycle before (scan_sel_onehot_q, a flop)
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
            // direct: the event's card (hit vector, one-hot and early)
            direct_step_up    = direct_step_up | (card_hit[card_idx] & card_direct_step_up[card_idx]);
            direct_kept_line    = direct_kept_line | ({LINE_IN_PAGE_WIDTH{card_hit[card_idx]}}
                      & card_direct_kept_line[card_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH]);
            direct_kept_plus_one = direct_kept_plus_one | ({LINE_IN_PAGE_WIDTH{card_hit[card_idx]}}
                      & card_kept_line_plus_one[card_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH]);
            direct_kept_minus_one = direct_kept_minus_one | ({LINE_IN_PAGE_WIDTH{card_hit[card_idx]}}
                      & card_kept_line_minus_one[card_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH]);
            direct_store = direct_store | (card_hit[card_idx] & card_direct_store[card_idx]);
        end // for card_idx
        // the direct line: from the event line (+/- 1 by the step) or the
        // hit card's kept ahead; the late direct_from_event picks last (one bit OR of
        // 16 instead of a 6-bit select in every card)
        direct_plus_one_event = direct_step_up ? event_line_plus_two_q : event_line_q;
        direct_minus_one_event = direct_step_up ? event_line_q    : event_line_minus_two_q;
        // only the 6-bit line waits for direct_from_event here (fan-out 6 + 1)
        direct_line = direct_from_event ? (direct_step_up ? event_line_plus_one_q : event_line_minus_one_q) : direct_kept_line;
    end // always offer_select_proc

    // ---- scan pick for the next cycle (round robin, from flops) ----
    always @* begin : scan_pick_proc
        integer card_idx; // stream card
        scan_after_mask = card_pend & round_robin_mask_q;
        scan_search_base = (|scan_after_mask) ? scan_after_mask : card_pend;
        scan_pick_onehot  = {NUM_CARDS{1'b0}};
        scan_pick_seen = 1'b0;
        for (card_idx = 0; card_idx < NUM_CARDS; card_idx = card_idx + 1) begin
            if (scan_search_base[card_idx] && !scan_pick_seen) begin
                scan_pick_onehot[card_idx] = 1'b1;
                scan_pick_seen          = 1'b1;
            end
        end // for card_idx
        scan_mask_next = {NUM_CARDS{1'b0}};
        scan_pick_seen  = 1'b0;
        for (card_idx = 0; card_idx < NUM_CARDS; card_idx = card_idx + 1) begin
            scan_mask_next[card_idx] = scan_pick_seen;
            scan_pick_seen            = scan_pick_seen | scan_pick_onehot[card_idx];
        end // for card_idx
    end // always scan_pick_proc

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
            end // pick
            // scan first (a direct offer needs the scan idle, scan_idle);
            // a duplicate is not offered
            // the flags are registered raw; S3 drops a duplicate
            // (the scan-taken flag sgo_q is the kept copies u_scan_go_reg)
            scan_duplicate_q <= scan_duplicate;
            direct_vld_q <= card_direct_vld;
            direct_duplicate_q <= card_direct_duplicate;
            prev_card_mask_q  <= card_hit | card_allocate;
        end // rst
        // offer data, loaded every cycle (used only with a flag)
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
    end // always s2_reg_proc

    // ======================================================================
    // S3: the offer and the recent keys
    // ======================================================================
    // the copies of sgo_q: same reset and data, kept hierarchy so
    // the tool does not merge them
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
    genvar offer_copy_idx; // offer flag copy
    generate
        for (offer_copy_idx = 0; offer_copy_idx < NUM_OFFER_COPIES; offer_copy_idx = offer_copy_idx + 1) begin : g_offer_copy
            l1d_pf3_or_rows #(.ROW_WIDTH (1), .ROWS (NUM_CARDS + 1)) u_offer_valid_or (
                .rows   ((offer_copy_idx <= BANKS) ? offer_flags : offer_flags_copy),
                .rows_or (offer_valid_copies[offer_copy_idx])
            );
        end // for offer_copy_idx
    endgenerate
    assign candidate_valid    = offer_valid_copies[0];
    assign candidate_valid_data = offer_valid_copies[BANKS+1:1];
    assign candidate_line   = {{PAD_WIDTH{1'b0}}, (scan_go_copies[2] ? scan_page_q : prev_page_q),
                          offer_line};
    assign candidate_unique = scan_go_copies[2] ? scan_store_q : direct_store_q;
    // both possible lines (flops) and the select copy, for the rank's
    // compares: candidate_line == (candidate_pick_scan ? scan : direct) always
    assign candidate_line_scan   = {{PAD_WIDTH{1'b0}}, scan_page_q, scan_line_q};
    assign candidate_line_direct = {{PAD_WIDTH{1'b0}}, prev_page_q, direct_line_q};
    assign candidate_pick_scan   = scan_go_copies[4];

    always @* begin : bank_proc
        integer bank_idx; // cache bank
        for (bank_idx = 0; bank_idx < BANKS; bank_idx = bank_idx + 1) begin
            candidate_bank[bank_idx] = (offer_line[BANK_WIDTH-1:0] == bank_idx[BANK_WIDTH-1:0]);
        end // for bank_idx
    end // always candidate_bank_proc

    always @(posedge clk) begin : recent_key_proc
        if (rst || !pf_enable) begin
            recent_vld_q <= {NUM_RECENT_KEYS{1'b0}};
        end
        else if (offer_valid_copies[BANKS+3]) begin
            recent_vld_q <= {recent_vld_q[NUM_RECENT_KEYS-2:0], 1'b1};
        end // rst / offer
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
    end // always recent_key_proc


endmodule

`default_nettype wire
`endif // L1D_PF3_STREAM_V
