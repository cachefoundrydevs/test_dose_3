// ==========================================================================
// l1d_pf3_stride_entry.v - one entry of the stride table (RPT), with its
//                          own update and allocation logic
// ==========================================================================
// IN SIMPLE WORDS : one "note card" of the stride prefetcher. It belongs to
//   one load / store instruction (PC tag) and keeps: the last page offset
//   seen (lo), the stride between the last two accesses, the trust state
//   (Chen and Baer: Initial, Transient, Steady, No-prediction), the
//   ready-made prefetch target for the next access that keeps the stride
//   (tgt = lo + 3 x stride = next access + DIST x stride, DIST = 2) and the
//   ready-made expected next offset (exp = lo + stride). Every card checks
//   the training event itself and, if the event is its own, stores its new
//   contents in the same cycle (S2). A card chosen as the victim of a
//   missing event only notes "allocate" (alloc_q, a flop kept in 5 copies) and is written
//   in the next cycle from the parent's copy of that event (p_*). In that
//   cycle the next event must see the new contents: a hit on such a card
//   depends only on the two events, so the parent works the result out
//   once per event copy (l1d_pf3_stride_anew, a_*), while the card works
//   out its own result from its flops; alloc_q picks one of the two in the
//   last 2:1 before each flop. So the late allocation decision drives one
//   flop, and its copies drive only last-level selects (rule T-9).
//
// STAGE / CYCLE   : S2 of the prefetch system (cycle 2 after the training
//   record reaches the unit pins). Every input comes from a flop: the
//   card's own flops or one copy of the S1 event register of the parent.
//   Outputs hit / fire_* / target_line are combinational (S2) and are
//   registered by the parent (per set, then read by the rank stage S3).
// INSTANTIATED BY : l1d_pf3_stride, generate g_entry, TABLE_SETS x TABLE_WAYS
//   = 64 copies.
//
// PARAMETERS:
//   name        default unit    meaning
//   PC_TAG_WIDTH       12      bits    folded PC tag
//   PAGE_OFFSET_WIDTH      12      bits    page offset (4 KB page)
//   OFFSET_WIDTH    6       bits    byte offset in a line (64-byte line)
//   PAGE_HASH_WIDTH        10      bits    page hash (same-page check, filter key)
//   FILTER_DEPTH  4       entries duplicate filter depth
//   LANES          4       lanes   training lanes compared in S1
//
// PORTS (default widths; "event" = the training record now in S2):
//   clk, rst          in  1     clock, synchronous reset (high)
//   clear             in  1     invalidate (satp write)
//   event_set_on         in  1     an event is in S2 and has this card's set
//   s1_lane_pc_tag, s1_lane_is_store     in  4x12,4 S1: every lane's PC tag and store bit
//                               (compared with the card's key, registered)
//   event_lane_onehot           in  4     the S2 event's lane, one-hot (flop)
//   lane_prev_prev_key_match         in  4     S1 lane l had E-2's key (flop; the event's
//                               lane is used when the card was written
//                               last cycle)
//   s1_lane_page_hash             in  4x10  S1: every lane's page hash (compared with
//                               the card's page hash, registered)
//   lane_event_page_match, lane_prev_page_match in  4, 4  S1 lane l had the page hash of the event
//                               now in S2 / of the event before (flops;
//                               the event's lane is used when the card's
//                               page hash was written last cycle)
//   event_pc_tag, event_is_store     in  12, 1 the event's PC tag and store bit (L1D_DEBUG
//                               check of own_hit only)
//   event_offset, event_triple_offset     in  12,14 page offset of the event and 3 x it
//   s1_event_offset, s1_event_triple_offset in 12,14 (2g5-2) the same one cycle earlier (S1), 0 off this set;
//                               loaded into the card's own copy for the adders
//   s1_event_lane_onehot, s1_lane_prev_prev_key_match in 4, 4 (2g5-2) S1 values of event_lane_onehot / lane_prev_prev_key_match
//   event_page_hash             in  10    page hash of the event
//   filter_page_match           in  4     filter slot k: valid and same page hash
//                               as the event (slot 0 newest)
//   filter_target_line          in  4x6   line-in-page of filter slot k
//   prev_page_match           in  1     the event before has the same page hash
//   prev_target_line          in  6     line-in-page of the event before's
//                               candidate (parent flop)
//   prev_pc_tag, prev_is_store       in  12, 1 the event before (written now if alloc_q)
//   prev_offset, prev_triple_offset, prev_page_hash in  12,14,10
//   fresh_key_match, fresh_correct  in  1, 1  shared: E has E-1's tag and store bit;
//                               that hit is correct (l1d_pf3_stride_anew)
//   fresh_stride, fresh_expected   in  13,13 shared: new contents of a card E-1
//   fresh_triple_stride, fresh_target, fresh_stride_nonzero in  15,15,1  allocated, if E hits it
//   allocate_en          in  1     the event missed in this set and this card
//                               is the set's victim: note it (alloc_q),
//                               write the card in the next cycle
//   hit               out 1     the event is this card's (combinational)
//   replace_class        out 3     replacement class: 0 free, 1 No-pred,
//                               2 Initial, 3 Transient, 4 Steady (flops)
//   fire_if_prev_idle          out 1     fires, and the target is not filter slot 3
//                               (used when the event before sent nothing)
//   fire_if_prev_sent          out 1     fires, and the target is not the event
//                               before's candidate (used when it was sent)
//   target_line           out 6     line-in-page of the stored target (flops)
//
// ONE-AT-A-TIME RULE (same as the 9-stage RTL and the README):
//   same page (sp)  = page hash equal to the card's
//   correct         = sp and (lo_new == lo + stride) = sp and lo_new == exp
//   keep            = correct or state Steady (stride kept)
//   new stride      = keep ? stride : (sp ? lo_new - lo : 0)
//   new state       = Chen and Baer table (README section 2)
//   issue           = correct, state not No-pred, stride not 0
//   target          = lo_new + 2 x stride = (stored) tgt, sent when it is
//                     inside the page, not the event's own line and not
//                     in the duplicate filter
//   allocation      = Initial, stride 0, tgt = exp = lo_new
//
// WORKED EXAMPLE (stride 128, Steady, lo = 0x100):
//   stored: stride 128, exp 0x180, s3 = 384, tgt = 0x100 + 384 = 0x280.
//   event lo = 0x180 == exp -> correct, fire with target 0x280 (line 0xA).
//   New contents: lo 0x180, exp 0x200, tgt = 0x180 + 384 = 0x300.
//
// LOGIC LEVELS (T-9, estimate): hit 4 (XNOR + 15-input AND), sp / exp
//   compare 4, keep 6; the six adders 6 in parallel; next value select:
//   sp choice 1 (ready before keep), hit and keep 2:1 (2), alloc_q 2:1
//   last (1): about 10 into the card's flops, all from flops (no view
//   select first). allocate_en -> alloc_q only (1 flop). Critical path:
//   event_offset -> adder -> hit / same-page 2:1 -> Steady 2:1 -> alloc 2:1 ->
//   card flop (the keep compare only drives the trust state and fire).
//
// ASSUMPTIONS (V-9.2): A1 allocate_en and hit are never 1 together (the parent
//   allocates only in a set no card of which hit); a hit on a card with
//   alloc_q set takes the shared a_* contents. alloc_q means any
//   copy allocate_copies[k] (all equal). A card with alloc_q never fires (stride
//   0, not armed), so fire reads the card's flops only. A2 PAGE_OFFSET_WIDTH > OFFSET_WIDTH + 2
//   (the bank bits lie inside the line-in-page).
// ==========================================================================
`ifndef L1D_PF3_STRIDE_ENTRY_V
`define L1D_PF3_STRIDE_ENTRY_V
`default_nettype none

module l1d_pf3_stride_entry #(
    // ---- parameters first, each with its default (V-7.10) ----
    parameter PC_TAG_WIDTH      = 12, // default 12 bits: folded PC tag
    parameter PAGE_OFFSET_WIDTH     = 12, // default 12 bits: page offset
    parameter OFFSET_WIDTH   = 6,  // default 6 bits: byte in line
    parameter PAGE_HASH_WIDTH       = 10, // default 10 bits: page hash
    parameter FILTER_DEPTH = 4,  // default 4 entries: duplicate filter
    parameter LANES         = 4   // default 4 lanes: training lanes in S1
) (
    // ---- clock and reset ----
    input  wire                                 clk,        // clock
    input  wire                                 rst,        // sync reset, high
    input  wire                                 clear,      // invalidate all
    // ---- the event in S2 (one copy of the parent's S1 register) ----
    input  wire                                 event_set_on,  // event, this set
    // ---- S1 (one cycle earlier): the lanes' keys, compared here with
    //      the card's key and registered (the S2 hit is then flops) ----
    input  wire [LANES*PC_TAG_WIDTH-1:0]                  s1_lane_pc_tag,     // 4 x 12: lane PC tags
    input  wire [LANES-1:0]                        s1_lane_is_store,      // 4: lane store bits
    // 2g5-2: the S1 event for this card's own copy of its offsets (see hit_event_proc)
    input  wire [LANES-1:0]                        s1_event_lane_onehot,  // 4: S1 lane of the event, 0 if not this set
    input  wire [LANES-1:0]                        s1_lane_prev_prev_key_match, // 4: S1 lane l had E-2's key (0 if not this set)
    input  wire [PAGE_OFFSET_WIDTH-1:0]                    s1_event_offset,       // PAGE_OFFSET_WIDTH = 12 bits: S1 event offset (0 if not this set)
    input  wire [PAGE_OFFSET_WIDTH+1:0]                    s1_event_triple_offset, // 14 bits: 3 x it (0 if not this set)
    input  wire [LANES-1:0]                        event_lane_onehot,    // 4: lane of the S2
                                                            //   event (flop)
    input  wire [LANES-1:0]                        lane_prev_prev_key_match,  // 4: lane l had the
                                                            //   key of E-2 (flop)
    input  wire [LANES*PAGE_HASH_WIDTH-1:0]                   s1_lane_page_hash,      // 4 x 10: lane page
                                                            //   hashes (S1)
    input  wire [LANES-1:0]                        lane_event_page_match,   // 4: lane l had the
                                                            //   S2 event's page
                                                            //   hash (flop)
    input  wire [LANES-1:0]                        lane_prev_page_match,    // 4: lane l had E-1's
                                                            //   page hash (flop)
    // event_pc_tag / event_is_store: read only by the L1D_DEBUG check of own_hit
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [PC_TAG_WIDTH-1:0]                     event_pc_tag,     // PC_TAG_WIDTH = 12 bits
    input  wire                                 event_is_store,      // store event
    /* verilator lint_on UNUSEDSIGNAL */
    input  wire [PAGE_OFFSET_WIDTH-1:0]                    event_offset,      // PAGE_OFFSET_WIDTH = 12 bits
    input  wire [PAGE_OFFSET_WIDTH+1:0]                    event_triple_offset,     // 14 bits, 3 x lo
    input  wire [PAGE_HASH_WIDTH-1:0]                      event_page_hash,      // PAGE_HASH_WIDTH = 10 bits
    // ---- duplicate filter and the event before (parent flops) ----
    input  wire [FILTER_DEPTH-1:0]                filter_page_match,    // 4: valid, same page
    input  wire [FILTER_DEPTH*(PAGE_OFFSET_WIDTH-OFFSET_WIDTH)-1:0] filter_target_line, // 4 x 6 bits
    input  wire                                 prev_page_match,    // same page as E-1
    input  wire [PAGE_OFFSET_WIDTH-OFFSET_WIDTH-1:0]           prev_target_line,   // 6 bits, E-1 cand.
    input  wire [PC_TAG_WIDTH-1:0]                     prev_pc_tag,      // 12 bits: E-1 tag
    input  wire                                 prev_is_store,       // E-1 store bit
    input  wire [PAGE_OFFSET_WIDTH-1:0]                    prev_offset,       // 12 bits: E-1 offset
    input  wire [PAGE_OFFSET_WIDTH+1:0]                    prev_triple_offset,      // 14 bits: 3 x prev_offset
    input  wire [PAGE_HASH_WIDTH-1:0]                      prev_page_hash,       // 10 bits: E-1 page
    // ---- new contents if E hits the card E-1 allocated (parent, shared) ----
    input  wire                                 fresh_key_match,      // E tag == E-1 tag
    input  wire                                 fresh_correct,  // correct such hit
    input  wire [PAGE_OFFSET_WIDTH:0]                      fresh_stride,   // 13 bits
    input  wire [PAGE_OFFSET_WIDTH:0]                      fresh_expected,      // 13 bits
    input  wire [PAGE_OFFSET_WIDTH+2:0]                    fresh_triple_stride,       // 15 bits
    input  wire [PAGE_OFFSET_WIDTH+2:0]                    fresh_target,      // 15 bits
    input  wire                                 fresh_stride_nonzero,       // stride != 0
    // ---- allocation (parent: set missed and this card is the victim) ----
    input  wire                                 allocate_en,   // write event now
    // ---- results ----
    output wire                                 hit,        // event is ours
    output reg  [2:0]                           replace_class, // replacement class
    output wire                                 fire_if_prev_idle,   // fire, not slot 3
    output wire                                 fire_if_prev_sent,   // fire, not E-1 key
    output wire [PAGE_OFFSET_WIDTH-OFFSET_WIDTH-1:0]           target_line     // 6 bits, target
);

    // ---- derived sizes ----
    localparam STRIDE_WIDTH = PAGE_OFFSET_WIDTH + 1;              // 13 bits: signed stride
    localparam TARGET_WIDTH    = PAGE_OFFSET_WIDTH + 3;              // 15 bits: target + overflow
    localparam TRIPLE_OFFSET_WIDTH    = PAGE_OFFSET_WIDTH + 2;              // 14 bits: 3 x lo
    localparam LINE_IN_PAGE_WIDTH    = PAGE_OFFSET_WIDTH - OFFSET_WIDTH;       // 6 bits: line in page
    // own_hit copies (rule T-6), one per register group: 0 stride / nz,
    // 1 exp, 2 s3, 3 tgt, 4 lo / lo3 / ph / state, 5 hit / fire / checks
    localparam OWN_HIT_COPIES     = 6;                       // 6 copies
    localparam SELECT_GROUPS    = OWN_HIT_COPIES - 2;                // 4 groups with one-hot
                                                   //   selects (0 .. 3)
    localparam ALLOCATE_COPIES     = 5;                       // 5 copies of alloc_q

    // ---- trust states (Chen and Baer) ----
    localparam [1:0] TRUST_INITIAL   = 2'd0;              // Initial
    localparam [1:0] TRUST_TRANSIENT  = 2'd1;              // Transient
    localparam [1:0] TRUST_STEADY = 2'd2;              // Steady
    localparam [1:0] TRUST_NO_PREDICTION = 2'd3;              // No prediction

    // ---- card contents (flops) ----
    reg                  valid_q;   // card in use
    reg  [LANES-1:0]        lane_key_match_q; // 4: S1 lane l had this card's key
    reg                  key_written_q;   // the card's key was written at the
                                    //   end of the last cycle
    reg  [LANES-1:0]        lane_key_match;   // 4: S1 compare, next lane_key_match_q
    wire [LANES-1:0]        key_match_terms;  // LANES = 4: key-match terms, one per
                                    //   lane (the event's lane only)
    reg  [LANES-1:0]        lane_page_match_q; // 4: S1 lane l had this card's
                                    //   page hash
    reg  [LANES-1:0]        lane_page_match; // 4: S1 compare, next lane_page_match_q
    reg                  page_hash_from_event_q;   // page_hash_q was written with event_page_hash at the
                                    //   end of the last cycle
    reg                  page_hash_from_prev_q;    // page_hash_q was written with prev_page_hash then
    wire [LANES-1:0]        page_match_terms;   // LANES = 4: same-page terms, one per
                                    //   lane (the event's lane only)
    wire [OWN_HIT_COPIES-1:0]      key_match_copies;    // 6: the S2 event has this card's key
    wire [OWN_HIT_COPIES-1:0]      own_hit_copies;    // 6: copies of own_hit
    reg                  is_store_q;      // store instruction
    reg  [PC_TAG_WIDTH-1:0]     pc_tag_q;     // PC_TAG_WIDTH = 12 bits: PC tag
    reg  [1:0]           trust_state_q;   // trust state
    reg  [STRIDE_WIDTH-1:0]  stride_q;  // STRIDE_WIDTH = 13 bits: stride
    reg                  stride_nonzero_q;      // stride_q != 0, kept as a flag (T-8)
    reg  [STRIDE_WIDTH-1:0]  expected_q;     // 13 bits: lo + stride (expected next)
    reg  [TARGET_WIDTH-1:0]     triple_stride_q;      // TARGET_WIDTH = 15 bits: 3 x stride
    reg  [TARGET_WIDTH-1:0]     target_q;     // 15 bits: lo + 3 x stride
    reg  [PAGE_OFFSET_WIDTH-1:0]    offset_q;      // PAGE_OFFSET_WIDTH = 12 bits: last offset
    reg  [TRIPLE_OFFSET_WIDTH-1:0]     triple_offset_q;     // TRIPLE_OFFSET_WIDTH = 14 bits: 3 x lo
    reg  [PAGE_HASH_WIDTH-1:0]      page_hash_q;      // PAGE_HASH_WIDTH = 10 bits: page hash
    // allocated by the event before (write now): ALLOCATE_COPIES copies of the flop,
    // each driving one group of view selects (rule T-6)
    wire [ALLOCATE_COPIES-1:0]      allocate_copies;  // ALLOCATE_COPIES = 5 copies
    wire                 allocate_clear; // reset or clear
    // ---- view: the card as written (alloc_q selects the new contents);
    //      only for the outputs (class, target), the rule reads the flops ----
    wire                 view_valid;   // card in use
    wire [1:0]           view_state;   // trust state
    wire [LINE_IN_PAGE_WIDTH-1:0]     view_target_line; // 6 bits: line-in-page of the target
    // ---- the card E-1 allocated: hit and contents (late select) ----
    wire                 fresh_hit;     // E hits the card E-1 allocated
    reg  [1:0]           fresh_state;   // its new state
    reg  [STRIDE_WIDTH-1:0]  allocated_stride; // 13 bits: its next stride
    reg  [STRIDE_WIDTH-1:0]  allocated_expected;    // 13 bits
    reg  [TARGET_WIDTH-1:0]     allocated_triple_stride;     // 15 bits
    reg  [TARGET_WIDTH-1:0]     allocated_target;    // 15 bits
    reg                  allocated_stride_nonzero;     // flag
    wire                 own_hit;   // E hits the stored card (no alloc_q)

    // ---- compares (S2) ----
    wire                 same_page; // page hash equal
    wire                 expected_match;    // event offset is the expected one
    wire                 correct;   // same page and stride kept
    wire                 steady;    // state Steady: the stride is kept
                                    //   (the rule's keep = correct or
                                    //   Steady; see "keep select" below)
    wire                 armed;     // may issue: not No-pred, stride not 0
    wire                 in_page;   // stored target inside the page
    wire                 own_line;  // target is the event's own line
    reg                  filter_hit_main; // target in filter slots 0..2
    wire                 filter_hit_last; // target equals filter slot 3
    wire                 prev_target_match;  // target equals E-1's candidate
    wire                 fire;      // this card issues a prefetch

    // ---- operands of the adders ----
    wire [STRIDE_WIDTH-1:0]  offset_padded;    // 13 bits: {0, lo}
    reg  [PAGE_OFFSET_WIDTH-1:0]    hit_event_offset_q;        // 2g5-2: = event_offset whenever own_hit, 12 bits
    reg  [PAGE_OFFSET_WIDTH+1:0]    hit_event_triple_offset_q; // 2g5-2: = event_triple_offset whenever own_hit, 14 bits
    wire                 may_hit_next;     // 2g5-2: S1: the event's lane may hold this card's key (superset of own_hit)
    wire [STRIDE_WIDTH-1:0]  event_offset_padded; // 13 bits: {0, event_offset}
    wire [STRIDE_WIDTH-1:0]  event_offset_double;// 13 bits: 2 x event_offset
    wire [TARGET_WIDTH-1:0]     event_offset_long;   // 15 bits: event_offset
    wire [TARGET_WIDTH-1:0]     event_quad_offset_long;  // 15 bits: 4 x event_offset
    wire [TARGET_WIDTH-1:0]     event_triple_offset_long;  // 15 bits: 3 x event_offset
    wire [TARGET_WIDTH-1:0]     triple_offset_long;     // 15 bits: 3 x lo

    // ---- the three candidate contents: K (keep), N (new stride), Z ----
    wire [STRIDE_WIDTH-1:0]  expected_if_kept;  // 13 bits: event_offset + stride
    wire [TARGET_WIDTH-1:0]     target_if_kept;  // 15 bits: event_offset + 3 x stride
    wire [STRIDE_WIDTH-1:0]  offset_delta;     // 13 bits: event_offset - lo (new stride)
    wire [STRIDE_WIDTH-1:0]  expected_if_new;   // 13 bits: 2 x event_offset - lo
    wire [TARGET_WIDTH-1:0]     triple_stride_if_new;    // 15 bits: 3 x event_offset - 3 x lo
    wire [TARGET_WIDTH-1:0]     target_if_new;   // 15 bits: 4 x event_offset - 3 x lo
    wire                 stride_nonzero_if_new;    // delta != 0

    reg  [1:0]           trust_state_next;           // trust state after a hit
    // one-hot write sources of stride / exp / s3 / tgt / nz (the adders
    // then pass one AND-OR level only, rule T-9)
    // per register group (own_hit_copies copy), SELECT_GROUPS = 4 groups; sel_restart is
    // read only by the groups that restart (1 exp, 3 tgt)
    wire [SELECT_GROUPS-1:0]     sel_kept_stride;  // own hit, Steady: kept stride
    wire [SELECT_GROUPS-1:0]     sel_new_stride;   // own hit, same page: new stride
    /* verilator lint_off UNUSEDSIGNAL */
    wire [SELECT_GROUPS-1:0]     sel_restart;  // own hit, other page: restart
    /* verilator lint_on UNUSEDSIGNAL */
    wire [SELECT_GROUPS-1:0]     sel_hold;  // no own hit, no allocation: hold
    wire                 sel_allocated; // the card E-1 allocated

    // ======================================================================
    // compares: every operand is a flop (card or event copy)
    // ======================================================================
    // ---- view (allocation of the event before: Initial, stride 0,
    //      exp = tgt = its offset) ----
    assign allocate_clear = rst | clear;
    genvar allocate_copy_idx; // generate index: alloc_q copy
    generate
        for (allocate_copy_idx = 0; allocate_copy_idx < ALLOCATE_COPIES; allocate_copy_idx = allocate_copy_idx + 1) begin : g_allocate_copy
            l1d_pf3_rep #(.WIDTH (1), .HAS_RESET (1), .HAS_LOAD_EN (0)) u_allocate_copy_reg (
                .clk (clk), .rst (allocate_clear), .load_en (1'b1),
                .stage_value   (allocate_en), .copy_q (allocate_copies[allocate_copy_idx])
            );
        end // for allocate_copy_idx
    endgenerate
    // copy 0: valid, hit; 1: offsets, page; 2: 3 x stride, target; 3:
    // expected, stride; 4: state, flag, store bit, tag. The copies drive
    // only the last 2:1 of each register (alloc_q: the card E-1 allocated,
    // its contents come from l1d_pf3_stride_anew; else the card's own rule
    // on its flops)
    assign view_valid  = valid_q | allocate_copies[0];
    assign view_target_line = allocate_copies[2] ? prev_offset[PAGE_OFFSET_WIDTH-1:OFFSET_WIDTH]
                                   : target_q[PAGE_OFFSET_WIDTH-1:OFFSET_WIDTH];
    assign view_state  = allocate_copies[4] ? TRUST_INITIAL : trust_state_q;

    assign fresh_hit     = event_set_on & fresh_key_match;
    // own hit from flops: the key compares were made in S1 against each
    // lane (lane_key_match_q); the card's key changes only when an allocation
    // is written (allocate_copies[4], with p_*), so if that happened at the end
    // of the last cycle (key_written_q) the card now holds E-2's key and the
    // parent's per-lane E-2 compare (lane_prev_prev_key_match) is used instead; the 2:1
    // between them reads flops only, so it is off the late path
    // key match = |(event_lane_onehot & (key_written_q ? lane_prev_prev_key_match : lane_key_match_q)), an OR
    // of LANES terms; OWN_HIT_COPIES kept-hierarchy OR copies so each register
    // group has its own own_hit (the ~200 card flops would otherwise hang
    // on one net through a buffer tree, rule T-6)
    assign key_match_terms  = event_lane_onehot & (key_written_q ? lane_prev_prev_key_match : lane_key_match_q);
    genvar own_copy_idx; // generate index: own_hit copy
    generate
        for (own_copy_idx = 0; own_copy_idx < OWN_HIT_COPIES; own_copy_idx = own_copy_idx + 1) begin : g_own_hit_copy
            l1d_pf3_or_rows #(.ROW_WIDTH (1), .ROWS (LANES)) u_key_match_or (
                .rows   (key_match_terms),
                .rows_or (key_match_copies[own_copy_idx])
            );
            assign own_hit_copies[own_copy_idx] = event_set_on & valid_q & key_match_copies[own_copy_idx];
        end // for own_copy_idx
    endgenerate
    assign own_hit   = own_hit_copies[OWN_HIT_COPIES-1];
    assign hit       = allocate_copies[0] ? fresh_hit : own_hit;   // A1: no mask needed
    // same page from flops: the page hash compares were made in S1
    // against each lane (lane_page_match_q); if page_hash_q was written at the end of
    // the last cycle (page_hash_from_event_q: with the S2 event's hash, page_hash_from_prev_q: with the
    // event before's), the parent's per-lane compares with those hashes
    // are used instead; the 3:1 reads flops only, off the late path
    assign page_match_terms   = event_lane_onehot & (page_hash_from_event_q ? lane_event_page_match
                                          : (page_hash_from_prev_q ? lane_prev_page_match : lane_page_match_q));
    assign same_page = |page_match_terms;                        // = (page_hash_q == event_page_hash)
    assign offset_padded    = {1'b0, offset_q};
    assign event_offset_padded = {1'b0, hit_event_offset_q};      // 2g5-2: own-hit copy (read only under own_hit)
    assign expected_match    = (expected_q == event_offset_padded);            // lo + stride == event_offset
    assign correct   = same_page & expected_match;
    assign steady    = (trust_state_q == TRUST_STEADY);
    assign armed     = (trust_state_q != TRUST_NO_PREDICTION) & stride_nonzero_q;
    assign target_line   = view_target_line;                       // bits [11:6]
    // fire reads the stored target: a card E-1 allocated is not armed
    // (stride 0), so it never fires (fire needs ~alloc_q)
    assign in_page   = (target_q[TARGET_WIDTH-1:PAGE_OFFSET_WIDTH] == {(TARGET_WIDTH-PAGE_OFFSET_WIDTH){1'b0}});
    assign own_line  = (target_q[PAGE_OFFSET_WIDTH-1:OFFSET_WIDTH] == hit_event_offset_q[PAGE_OFFSET_WIDTH-1:OFFSET_WIDTH]);   // 2g5-2: fire needs own_hit

    // filter: the target must not be one of the last keys sent; slots 0..2
    // are always inside the window of this event, slot 3 only when the
    // event before sent nothing, the event before's key only when it sent
    always @* begin : filter_proc
        integer slot_idx; // filter slot, 0 = newest
        filter_hit_main = 1'b0;
        for (slot_idx = 0; slot_idx < FILTER_DEPTH - 1; slot_idx = slot_idx + 1) begin
            // slot valid, same page hash and same line-in-page -> duplicate
            if (filter_page_match[slot_idx]
                && (filter_target_line[slot_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH] == target_q[PAGE_OFFSET_WIDTH-1:OFFSET_WIDTH])) begin
                filter_hit_main = 1'b1;
            end
        end // for slot_idx
    end // always filter_proc
    assign filter_hit_last = filter_page_match[FILTER_DEPTH-1]
                       & (filter_target_line[(FILTER_DEPTH-1)*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH] == target_q[PAGE_OFFSET_WIDTH-1:OFFSET_WIDTH]);
    assign prev_target_match  = prev_page_match & (prev_target_line == target_q[PAGE_OFFSET_WIDTH-1:OFFSET_WIDTH]);

    // fire: the event is ours, keeps the stride, the card may issue and the
    // stored target is a new line inside the page
    assign fire     = ~allocate_copies[0] & own_hit & correct & armed & in_page
                      & ~own_line & ~filter_hit_main;
    assign fire_if_prev_idle = fire & ~filter_hit_last;
    assign fire_if_prev_sent = fire & ~prev_target_match;

    // ======================================================================
    // adders (parallel with the compares, all operands are flops)
    // ======================================================================
    // 2g5-2: every adder and compare below is read only under own_hit (kept / new / restart selects, fire, trust), so
    // they take the card's own copy of the event offsets
    assign event_offset_double = {hit_event_offset_q, 1'b0};
    assign event_offset_long    = {{(TARGET_WIDTH-PAGE_OFFSET_WIDTH){1'b0}}, hit_event_offset_q};
    assign event_quad_offset_long   = {1'b0, hit_event_offset_q, 2'b00};
    assign event_triple_offset_long   = {1'b0, hit_event_triple_offset_q};
    assign triple_offset_long      = {1'b0, triple_offset_q};
    assign stride_nonzero_if_new     = (hit_event_offset_q != offset_q);                // delta != 0

    l1d_pf3_ks_add #(.WIDTH(STRIDE_WIDTH), .SUBTRACT(0)) u_expected_if_kept_add (
        .operand_a (event_offset_padded), .operand_b (stride_q), .sum (expected_if_kept)   // event_offset + stride
    );
    l1d_pf3_ks_add #(.WIDTH(TARGET_WIDTH), .SUBTRACT(0)) u_target_if_kept_add (
        .operand_a (event_offset_long), .operand_b (triple_stride_q), .sum (target_if_kept)         // event_offset + 3 stride
    );
    l1d_pf3_ks_add #(.WIDTH(STRIDE_WIDTH), .SUBTRACT(1)) u_offset_delta_add (
        .operand_a (event_offset_padded), .operand_b (offset_padded), .sum (offset_delta)        // event_offset - lo
    );
    l1d_pf3_ks_add #(.WIDTH(STRIDE_WIDTH), .SUBTRACT(1)) u_expected_if_new_add (
        .operand_a (event_offset_double), .operand_b (offset_padded), .sum (expected_if_new)     // 2 event_offset - lo
    );
    l1d_pf3_ks_add #(.WIDTH(TARGET_WIDTH), .SUBTRACT(1)) u_triple_stride_if_new_add (
        .operand_a (event_triple_offset_long), .operand_b (triple_offset_long), .sum (triple_stride_if_new)         // 3 event_offset - 3 lo
    );
    l1d_pf3_ks_add #(.WIDTH(TARGET_WIDTH), .SUBTRACT(1)) u_target_if_new_add (
        .operand_a (event_quad_offset_long), .operand_b (triple_offset_long), .sum (target_if_new)        // 4 event_offset - 3 lo
    );

    // ======================================================================
    // next values (hit, allocation or hold) for both keep outcomes
    // ======================================================================
    always @* begin : next_proc
        // trust state after a hit (Chen and Baer table)
        case (trust_state_q)
            TRUST_INITIAL:   trust_state_next = correct ? TRUST_STEADY : TRUST_TRANSIENT;
            TRUST_TRANSIENT:  trust_state_next = correct ? TRUST_STEADY : TRUST_NO_PREDICTION;
            TRUST_STEADY: trust_state_next = correct ? TRUST_STEADY : TRUST_INITIAL;
            default:  trust_state_next = correct ? TRUST_TRANSIENT  : TRUST_NO_PREDICTION;
        endcase
        // the card E-1 allocated (Initial, stride 0, exp = tgt = prev_offset):
        // the shared new contents if E hits it, else E-1's values
        fresh_state = fresh_correct ? TRUST_STEADY : TRUST_TRANSIENT;
        if (fresh_hit) begin
            allocated_stride = fresh_stride;
            allocated_expected    = fresh_expected;
            allocated_triple_stride     = fresh_triple_stride;
            allocated_target    = fresh_target;
            allocated_stride_nonzero     = fresh_stride_nonzero;
        end
        else begin
            allocated_stride = {STRIDE_WIDTH{1'b0}};
            allocated_expected    = {1'b0, prev_offset};
            allocated_triple_stride     = {TARGET_WIDTH{1'b0}};
            allocated_target    = {{(TARGET_WIDTH-PAGE_OFFSET_WIDTH){1'b0}}, prev_offset};
            allocated_stride_nonzero     = 1'b0;
        end // fresh_hit
    end // always next_proc

    // the write sources, one-hot (allocate_copies copies as before: 2 for the
    // target group, 3 for stride / exp, 4 for the flag; all copies equal)
    // (one set per own_hit copy / register group)
    assign sel_allocated = allocate_copies[3];
    assign sel_hold  = {SELECT_GROUPS{~allocate_copies[3]}} & ~own_hit_copies[SELECT_GROUPS-1:0];
    assign sel_kept_stride  = {SELECT_GROUPS{~allocate_copies[3] & steady}} & own_hit_copies[SELECT_GROUPS-1:0];
    assign sel_new_stride   = {SELECT_GROUPS{~allocate_copies[3] & ~steady & same_page}}
                       & own_hit_copies[SELECT_GROUPS-1:0];
    assign sel_restart  = {SELECT_GROUPS{~allocate_copies[3] & ~steady & ~same_page}}
                       & own_hit_copies[SELECT_GROUPS-1:0];

    // ======================================================================
    // card registers
    // ======================================================================
    always @(posedge clk) begin : card_control_proc
        if (rst || clear) begin
            valid_q <= 1'b0;                 // every card free
            trust_state_q <= TRUST_INITIAL;
        end
        else begin
            valid_q <= view_valid;              // allocation of E-1 lands
            if (allocate_copies[4]) begin           // trust update
                trust_state_q <= fresh_hit ? fresh_state : TRUST_INITIAL;
            end
            else if (own_hit_copies[4]) begin
                trust_state_q <= trust_state_next;
            end
        end // rst / run
    end // always card_control_proc

    always @(posedge clk) begin : card_data_proc
        // stride, exp, 3 x stride, target, flag. Keep select: the rule
        // keeps the stride when correct or Steady. When correct, the new
        // stride values equal the kept ones (event_offset = lo + stride, so
        // delta = stride, 2 event_offset - lo = event_offset + stride, 3 delta = s3,
        // 4 event_offset - 3 lo = event_offset + s3, delta != 0 = nz), because the card
        // always holds exp = lo + stride, s3 = 3 stride, tgt = lo + s3 and
        // nz = (stride != 0) (checked under L1D_DEBUG). So "Steady" alone
        // picks kept or new: a flop select instead of the 13-bit compare
        // (rule T-9).
        // allocated card: al_*; own hit and Steady: kept stride (event_offset +
        // stride, event_offset + s3); own hit, same page: new stride; own hit,
        // other page: restart at event_offset; else hold. Written as one AND-OR of
        // the five one-hot sources
        stride_q <= ({STRIDE_WIDTH{sel_kept_stride[0] | sel_hold[0]}} & stride_q)
                  | ({STRIDE_WIDTH{sel_new_stride[0]}}   & offset_delta)
                  | ({STRIDE_WIDTH{sel_allocated}}    & allocated_stride);
        expected_q    <= ({STRIDE_WIDTH{sel_kept_stride[1]}}  & expected_if_kept)
                  | ({STRIDE_WIDTH{sel_new_stride[1]}}   & expected_if_new)
                  | ({STRIDE_WIDTH{sel_restart[1]}}  & event_offset_padded)
                  | ({STRIDE_WIDTH{sel_hold[1]}}  & expected_q)
                  | ({STRIDE_WIDTH{sel_allocated}}    & allocated_expected);
        triple_stride_q     <= ({TARGET_WIDTH{sel_kept_stride[2] | sel_hold[2]}} & triple_stride_q)
                  | ({TARGET_WIDTH{sel_new_stride[2]}}   & triple_stride_if_new)
                  | ({TARGET_WIDTH{sel_allocated}}    & allocated_triple_stride);
        target_q    <= ({TARGET_WIDTH{sel_kept_stride[3]}}  & target_if_kept)
                  | ({TARGET_WIDTH{sel_new_stride[3]}}   & target_if_new)
                  | ({TARGET_WIDTH{sel_restart[3]}}  & event_offset_long)
                  | ({TARGET_WIDTH{sel_hold[3]}}  & target_q)
                  | ({TARGET_WIDTH{sel_allocated}}    & allocated_target);
        stride_nonzero_q     <= ((sel_kept_stride[0] | sel_hold[0]) & stride_nonzero_q)
                  | (sel_new_stride[0] & stride_nonzero_if_new)
                  | (sel_allocated & allocated_stride_nonzero);
        // offsets and page hash follow every event of the card; alloc_q
        // writes the event before (or this event if it hits that card)
        if (allocate_copies[1]) begin
            offset_q  <= fresh_hit ? event_offset  : prev_offset;
            triple_offset_q <= fresh_hit ? event_triple_offset : prev_triple_offset;
            page_hash_q  <= fresh_hit ? event_page_hash  : prev_page_hash;
        end
        else if (own_hit_copies[4]) begin
            offset_q  <= event_offset;
            triple_offset_q <= event_triple_offset;
            page_hash_q  <= event_page_hash;
        end
        if (allocate_copies[4]) begin
            is_store_q  <= prev_is_store;
            pc_tag_q <= prev_pc_tag;
        end
        lane_key_match_q <= lane_key_match;   // no reset: event_set_on and valid_q guard it
    end // always card_data_proc

    // S1: each lane's page hash against the card's (unless written,
    // page_hash_from_event_q / page_hash_from_prev_q, these are the flops S2 compares with)
    always @* begin : s1_page_match_proc
        integer lane_idx; // walks the lanes
        for (lane_idx = 0; lane_idx < LANES; lane_idx = lane_idx + 1) begin
            lane_page_match[lane_idx] = (s1_lane_page_hash[lane_idx*PAGE_HASH_WIDTH +: PAGE_HASH_WIDTH] == page_hash_q);
        end // for lane_idx
    end // always s1_page_match_proc

    // which value page_hash_q was written with (same conditions as the write)
    always @(posedge clk) begin : page_hash_written_proc
        if (rst) begin
            page_hash_from_event_q <= 1'b0;
            page_hash_from_prev_q  <= 1'b0;
        end
        else begin
            page_hash_from_event_q <= allocate_copies[1] ? fresh_hit : own_hit_copies[4];
            page_hash_from_prev_q  <= allocate_copies[1] & ~fresh_hit;
        end // rst
        lane_page_match_q <= lane_page_match; // no reset: event_lane_onehot and own_hit_copies guard it
    end // always page_hash_written_proc

    // S1: each lane's key against the card's key (the key flops of the
    // last cycle are the ones S2 compares with, unless written, key_written_q)
    always @* begin : s1_key_match_proc
        integer lane_idx; // walks the lanes
        for (lane_idx = 0; lane_idx < LANES; lane_idx = lane_idx + 1) begin
            lane_key_match[lane_idx] = (s1_lane_pc_tag[lane_idx*PC_TAG_WIDTH +: PC_TAG_WIDTH] == pc_tag_q)
                                & (s1_lane_is_store[lane_idx] == is_store_q);
        end // for lane_idx
    end // always s1_key_match_proc

    // TIMING OPT (2g5-2, 2026-12-03): the card's own copy of the event offsets (no function change).
    // test_dose_3 iteration 1 (ASAP7, 400 ps): g_event_copy[14].u_event_reg.copy_q[25] (event_offset[1] of one set) ->
    // fan-out 10 + BUF + INV x1 driving 30 (slew 211 ps) -> half adder at 306 ps -> 13-bit adder -> expected_q[12]:
    // -119.8 ps. One event bit fed the adders and compares of all 4 cards of the set. Now each card loads the S1 event
    // offsets into its own flops, masked with may_hit_next, so each card's copy has a different D (no tool merges them)
    // and drives only this card's adders.
    // Exact: every read of event_offset / event_triple_offset by an adder or compare is under own_hit (the kept / new /
    // restart selects and the trust update need own_hit_copies, fire needs own_hit). own_hit = event_set_on & valid_q &
    // |(event_lane_onehot & (key_written_q ? lane_prev_prev_key_match : lane_key_match_q)), and these flops load, one
    // cycle earlier, s1_event_lane_onehot, s1_lane_prev_prev_key_match and lane_key_match (all 0 off this set). So
    // own_hit = 1 implies may_hit_next was 1 at the edge, and then hit_event_offset_q = the S1 offset = event_offset.
    // The offset_q / triple_offset_q writes (also after an allocation, fresh hit) keep the shared event_offset.
    // Worked example: event on lane 2 for this set, lane 2 key matches: may_hit_next = 1, the copy loads the offset;
    //   another set's event: s1_event_lane_onehot = 0 -> the copy loads 0 (own_hit is 0 next cycle anyway).
    assign may_hit_next = |(s1_event_lane_onehot & (lane_key_match | s1_lane_prev_prev_key_match));
    always @(posedge clk) begin : hit_event_proc
        hit_event_offset_q        <= s1_event_offset        & {PAGE_OFFSET_WIDTH{may_hit_next}};     // 12 bits
        hit_event_triple_offset_q <= s1_event_triple_offset & {(PAGE_OFFSET_WIDTH+2){may_hit_next}}; // 14 bits
    end // always hit_event_proc

    always @(posedge clk) begin : key_written_proc
        if (rst) begin
            key_written_q <= 1'b0;
        end
        else begin
            key_written_q <= allocate_copies[4];
        end // rst
    end // always key_written_proc

    // ---- replacement class (lowest is replaced first) ----
    always @* begin : class_proc
        if (!view_valid) begin
            replace_class = 3'd0;               // free card
        end
        else begin
            case (view_state)
                TRUST_NO_PREDICTION: replace_class = 3'd1;
                TRUST_INITIAL:   replace_class = 3'd2;
                TRUST_TRANSIENT:  replace_class = 3'd3;
                default:  replace_class = 3'd4; // Steady
            endcase
        end // valid_q
    end // always victim_class_proc


endmodule

`default_nettype wire
`endif // L1D_PF3_STRIDE_ENTRY_V
