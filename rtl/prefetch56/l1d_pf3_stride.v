// ==========================================================================
// l1d_pf3_stride.v - stride prefetcher, 3-cycle version (training record
//                    at the unit pins -> request in the unit's output
//                    register three clock edges later)
// ==========================================================================
// IN SIMPLE WORDS : a PC-indexed Reference Prediction Table (RPT, 16 sets
//   x 4 ways) with the Chen and Baer trust states, byte strides and the
//   4 KB page limit, exactly as the 9-stage l1d_pf_stride. Every table
//   entry (l1d_pf3_stride_entry) checks the event and updates itself in the
//   same cycle, keeps its next prefetch target and its expected next offset
//   ready-made, and a missing event is written into its set's victim entry
//   in the same cycle. The output then only needs: find the entry (S2) and
//   pick the stored target (one-hot by the hit, early) and the fire flags
//   per set (registered); S3 only ORs 16 flags.
//
// STAGES (one clock each; the S1 and S2 outputs are flops):
//   S1  lowest-bank record pick, PC tag fold, page hash fold, set decode,
//       3 x lo                                 -> EVENT_COPIES copies of e1
//   S2  64 entries: tag check, stride check, fire flags, update or
//       allocation (inside l1d_pf3_stride_entry); a hit on an entry the
//       event before allocated uses that entry's new contents worked out
//       once per event copy (l1d_pf3_stride_anew, u_stride_anew); victim per set
//       from the entries' classes; per set, the hit entry's target (4:1)
//                                  -> set_fire_if_prev_idle_q / set_fire_if_prev_sent_q / group_target_line_q
//                                     per set, e2_*
//   S3  candidate_valid = OR of the set flags (the filter choice by prev_sent_q),
//       built NUM_CANDIDATE_VALID_COPIES = 15 times (rank control, rank data x 5, filter registers,
//       one per filter-key copy) so no copy drives a long buffer tree,
//       target = OR of the 4 group flops group_target_line_q (l1d_pf3_or_rows, also one copy
//       per event copy for the next event's duplicate check),
//       filter update; the candidate is ranked by l1d_pf3_rank in the same
//       cycle and lands in the unit's output register at the end of S3.
//
// INSTANTIATED BY : l1d_prefetch_unit, instance u_stride, 1 copy.
//
// PARAMETERS:
//   name        default unit    meaning
//   BANKS          4       banks   cache banks = training lanes
//   PC_WIDTH        64      bits    instruction PC width
//   ADDR_WIDTH      64      bits    cache byte address width
//   PHYSICAL_ADDR_WIDTH        56      bits    physical address bits the table uses
//   LINE_BYTES  64      bytes   cache line
//   PAGE_BYTES  4096    bytes   prefetches never leave this page
//   TABLE_SETS    16      sets    table sets (PC bits above PC_LSB)
//   TABLE_WAYS    4       ways    table ways (>= 2)
//   PC_TAG_WIDTH       12      bits    folded PC tag
//   PC_LSB      1       bit     lowest PC bit used for the set
//   PF_DISTANCE        2       strides prefetch distance (fixed 2: tgt = lo + 3s)
//   FILTER_DEPTH  4       entries duplicate filter (>= 2)
//   PAGE_HASH_WIDTH        10      bits    page hash (same page check, filter key)
//   EVENT_COPIES   16      copies  copies of the S1 event register (fanout
//                               split, T-6); divides TABLE_SETS
//   FILTER_COPIES   8       copies  copies of the filter / E-1 target OR
//                               (fanout split); divides TABLE_SETS
//   PICK_COPIES 8       copies  copies of the S1 lane pick OR, each
//                               feeding EVENT_COPIES / PICK_COPIES event
//                               registers (fanout split); divides EVENT_COPIES
//   FOLD_COPIES 4       copies  copies of the S1 PC tag fold the cards
//                               compare with (fanout split); divides
//                               TABLE_SETS
//
// PORTS (default widths; b = bank lane 0..3, bus slice [b*W +: W]):
//   clk, rst            in  1      clock, synchronous reset (high)
//   pf_enable           in  1      1 = training and requests on
//   clear               in  1      invalidate the table (satp write)
//   train_valid         in  4      training record per bank lane
//   train_no_train      in  4      the record must not train
//   train_is_store      in  4      store record (unique prefetch)
//   train_pc            in  4x64   instruction PC
//   train_addr          in  4x64   byte address (bits [PHYSICAL_ADDR_WIDTH-1:0] used)
//   candidate_valid          out 1      S3: the candidate passed the filter
//                                  (copy for the rank's control logic)
//   candidate_valid_copies       out 5      S3: the same, BANKS+1 more copies for the
//                                  rank's data: bit b = bank b's line
//                                  select, bit BANKS = the hold loads
//   candidate_line_addr           out 58     S3: its cache line address (flops)
//   candidate_bank_onehot           out 4      S3: its bank, one-hot
//   candidate_unique         out 1      S3: store stream, ask unique (flop)
//
// WORKED EXAMPLE (loop load at PC X, addresses 0x1000, 0x1080, 0x1100):
//   0x1000: S2 finds no entry -> the set's victim is written (stride 0,
//   Initial). 0x1080: stride 0x80 learned (Transient), tgt = 0x80 + 3 x
//   0x80 = 0x200, exp = 0x100. 0x1100 at the pins in cycle t: S2 (t+1)
//   finds 0x100 == exp -> fire; S3 (t+2) sends line 0x1200 (tgt 0x200 of
//   the same page), pf_req_valid of bank 0 is 1 in cycle t+3.
//
// LOGIC LEVELS (T-9, estimates until place and route measures them):
//   S1 pick 2 + tag fold 3 + mux 2 = 7, 3 x lo adder 6 + mux 2 = 8, then
//   the copies (fanout EVENT_COPIES);
//   S2 inside the entry about 8 (see l1d_pf3_stride_entry); victim from
//   flops 5, set miss 2 after the hits -> allocation write select;
//   candidate target: hit 4 + 64-input AND-OR 4 = 8; set flags fire 6 +
//   OR4 1 = 7;
//   S3 OR of 16 set flags 3 + filter choice 1 = 4 before the rank logic.
//
// ASSUMPTIONS (V-9.2): A1 one record per cycle is taken (the lowest bank
//   lane with a trainable record), as in the 9-stage version. A2 sizes
//   are powers of two, EVENT_COPIES and FILTER_COPIES (filter / target copies) divide
//   TABLE_SETS. A3 PHYSICAL_ADDR_WIDTH <= ADDR_WIDTH,
//   PHYSICAL_ADDR_WIDTH > page bits. A4 PF_DISTANCE = 2 (the entry's stored 3 x stride).
// DIFFERENCES FROM THE 9-STAGE RTL (no function removed):
//   D1 replacement is exactly one-at-a-time (the 9-stage RTL masked the
//      ways written in the 3 cycles before, its D-8).
//   D2 the duplicate filter checks the same FILTER_DEPTH last sent keys
//      ({page hash, line in page}); the newest one is checked in S3.
// ==========================================================================
`ifndef L1D_PF3_STRIDE_V
`define L1D_PF3_STRIDE_V
`default_nettype none

module l1d_pf3_stride #(
    // ---- parameters first, each with its default (V-7.10) ----
    parameter BANKS         = 4,    // default 4 banks / training lanes
    parameter PC_WIDTH       = 64,   // default 64 bits: PC
    parameter ADDR_WIDTH     = 64,   // default 64 bits: byte address
    parameter PHYSICAL_ADDR_WIDTH       = 56,   // default 56 bits: physical address
    parameter LINE_BYTES = 64,   // default 64 bytes: line
    parameter PAGE_BYTES = 4096, // default 4096 bytes: page
    parameter TABLE_SETS   = 16,   // default 16 sets
    parameter TABLE_WAYS   = 4,    // default 4 ways
    parameter PC_TAG_WIDTH      = 12,   // default 12 bits: PC tag
    parameter PC_LSB     = 1,    // default 1: lowest PC bit of the set
    parameter PF_DISTANCE       = 2,    // default 2 strides ahead (fixed, A4)
    parameter FILTER_DEPTH = 4,    // default 4 entries: filter
    parameter PAGE_HASH_WIDTH       = 10,   // default 10 bits: page hash
    parameter EVENT_COPIES  = 16,   // default 16 copies of the event register
    parameter FILTER_COPIES  = 8,    // default 8 copies of the filter / E-1 target
    parameter PICK_COPIES = 8,   // default 8 copies of the S1 lane pick OR
    parameter FOLD_COPIES = 4    // default 4 copies of the S1 PC tag fold
) (
    // ---- clock, reset, control ----
    input  wire                      clk,             // clock
    input  wire                      rst,             // sync reset, high
    input  wire                      pf_enable,       // 1 = on
    input  wire                      clear,           // invalidate table
    // ---- training records (one lane per bank, unit pins) ----
    input  wire [BANKS-1:0]             train_valid,     // 4
    input  wire [BANKS-1:0]             train_no_train,  // 4
    input  wire [BANKS-1:0]             train_is_store,  // 4
    input  wire [BANKS*PC_WIDTH-1:0]        train_pc,        // 4 x 64
    input  wire [BANKS*ADDR_WIDTH-1:0]      train_addr,      // 4 x 64
    // ---- candidate (S3) ----
    output wire                      candidate_valid,      // passed the filter
    output wire [BANKS:0]               candidate_valid_copies,   // BANKS+1 = 5: same, data
                                                      //   copies (one per
                                                      //   bank + one)
    output wire [ADDR_WIDTH-$clog2(LINE_BYTES)-1:0] candidate_line_addr, // 58 bits
    output reg  [BANKS-1:0]             candidate_bank_onehot,       // 4, one-hot
    output wire                      candidate_unique      // store stream
);

    // ---- derived sizes ----
    localparam NUM_SETS       = TABLE_SETS;                  // 16 sets
    localparam NUM_WAYS       = TABLE_WAYS;                  // 4 ways
    localparam TABLE_ENTRIES  = NUM_SETS * NUM_WAYS;                   // 64 entries
    localparam SET_IDX_WIDTH    = $clog2(NUM_SETS);                // 4 bits
    localparam OFFSET_WIDTH = $clog2(LINE_BYTES);        // 6 bits
    localparam PAGE_OFFSET_WIDTH   = $clog2(PAGE_BYTES);        // 12 bits
    localparam LINE_IN_PAGE_WIDTH    = PAGE_OFFSET_WIDTH - OFFSET_WIDTH;         // 6 bits: line in page
    localparam PAGE_NUMBER_WIDTH    = PHYSICAL_ADDR_WIDTH - PAGE_OFFSET_WIDTH;             // 44 bits: page number
    localparam ADDR_PAD_WIDTH    = ADDR_WIDTH - PHYSICAL_ADDR_WIDTH;             // 8 bits of zero
    localparam TRIPLE_OFFSET_WIDTH    = PAGE_OFFSET_WIDTH + 2;                // 14 bits: 3 x lo
    localparam TAG_FOLD_LSB = PC_LSB + SET_IDX_WIDTH;            // 5: first tag bit
    localparam TAG_FOLD_WIDTH   = PC_WIDTH - TAG_FOLD_LSB;           // 59 PC bits folded
    localparam BANK_WIDTH   = $clog2(BANKS);                // 2 bits
    localparam SETS_PER_EVENT_COPY      = NUM_SETS / EVENT_COPIES;            // 1 set per copy
    localparam NUM_FILTER_COPIES     = FILTER_COPIES;                 // 8 copies of the
                                                     //   filter / E-1 target
    localparam EVENTS_PER_PICK_COPY      = EVENT_COPIES / PICK_COPIES;   // 2 event registers
    localparam NUM_CANDIDATE_VALID_COPIES     = NUM_FILTER_COPIES + BANKS + 3;             // 15 copies of the
                                                     //   candidate valid
                                                     //   per lane pick copy
    localparam SETS_PER_FILTER_COPY      = NUM_SETS / NUM_FILTER_COPIES;                 // 2 sets per such copy
    localparam SETS_PER_GROUP      = 4;                         // 4 sets per target
                                                     //   group register
    localparam NUM_GROUPS       = NUM_SETS / SETS_PER_GROUP;                  // 4 target groups
    localparam SETS_PER_FOLD_COPY      = NUM_SETS / FOLD_COPIES;          // 4 sets per tag fold
                                                     //   copy
    // one copy of the event: {set valid bits, tag, st, lo, lo3, ph}
    localparam EVENT_WIDTH     = PC_TAG_WIDTH + 1 + PAGE_OFFSET_WIDTH + TRIPLE_OFFSET_WIDTH + PAGE_HASH_WIDTH; // 49 bits
    localparam FILTER_LINE_WIDTH     = FILTER_DEPTH * LINE_IN_PAGE_WIDTH;        // 24 bits: filter lips

    // ---- S1: per lane values and the picked record ----
    reg  [BANKS-1:0]        lane_pick_onehot;      // one-hot: lowest trainable lane
    reg                  lower_lane_seen;      // a lower lane was trainable
    reg  [BANKS*PC_TAG_WIDTH-1:0]  lane_pc_tag;       // 4 x 12: folded PC tags
    reg  [BANKS*PAGE_HASH_WIDTH-1:0]   lane_page_hash;        // 4 x 10: page hashes
    wire [BANKS*TRIPLE_OFFSET_WIDTH-1:0]  lane_triple_offset;       // 4 x 14: 3 x page offset
    reg                  pick_any;       // a record is picked
    reg  [SET_IDX_WIDTH-1:0]     pick_set_idx;       // 4 bits: set index
    reg                  pick_is_store;        // store record
    reg  [PAGE_HASH_WIDTH-1:0]      pick_page_hash;        // 10 bits: page hash
    reg  [PAGE_NUMBER_WIDTH-1:0]     pick_page_number;       // 44 bits: page number
    reg  [NUM_SETS-1:0]        pick_set_onehot;    // 16: set one-hot, valid gated
    wire                 pick_take;      // the record enters S2
    reg  [BANKS*EVENT_WIDTH-1:0]   lane_event_word;     // 4 x 49: each lane's event word,
                                         //   masked by its lane_pick_onehot bit
    wire [PICK_COPIES*EVENT_WIDTH-1:0] pick_event_word_copies; // 8 x 49: copies of the picked
                                         //   event word (OR of lane_event_word)
    wire [FOLD_COPIES*BANKS*PC_TAG_WIDTH-1:0] s1_pc_tag_copies; // 4 x 4 x 12: copies of the
                                         //   lane PC tags for the cards' S1
                                         //   key compares (SETS_PER_FOLD_COPY sets each)
    wire [FOLD_COPIES*BANKS*PAGE_HASH_WIDTH-1:0] s1_page_hash_copies; // 4 x 4 x 10: copies of the
                                         //   lane page hashes for the cards'
                                         //   S1 same-page compares
    reg  [BANKS-1:0]        lane_event_page_match;     // S1: lane l has the page hash of
                                         //   the event now in S2 (s2_event_page_hash_q)
    reg  [BANKS-1:0]        lane_prev_page_match;      // S1: lane l has the page hash of
                                         //   the event before it (s3_event_page_hash_q)

    // ---- S1 -> S2 registers ----
    reg                  s2_event_vld_q;         // event in S2 (central)
    reg  [PAGE_HASH_WIDTH-1:0]      s2_event_page_hash_q;          // 10 bits (central copy)
    reg                  s2_event_is_store_q;          // store event (central copy)
    reg  [PAGE_NUMBER_WIDTH-1:0]     s2_event_page_number_q;         // 44 bits: page number
    reg  [PC_TAG_WIDTH-1:0]     s2_event_pc_tag_q;          // PC_TAG_WIDTH = 12 bits: PC tag of the S2
                                         //   event (central copy, 2g5-1)
    wire [EVENT_COPIES*SETS_PER_EVENT_COPY-1:0] copy_set_onehot;  // 16 x 1: set on bits, per copy
    wire [EVENT_COPIES*EVENT_WIDTH-1:0] copy_event_word;  // 16 x 49: event word, per copy
    wire [EVENT_COPIES*EVENT_WIDTH-1:0] copy_prev_event_word; // 16 x 49: the event before (alloc)
    wire [EVENT_COPIES*BANKS-1:0]  copy_event_lane_onehot;    // 16 x 4: the S2 event's lane
    wire [EVENT_COPIES*EVENT_WIDTH-1:0] copy_event_word_next;  // 2g5-2: 16 x 49: D of copy_event_word (S1 event, 0 for other sets)
    wire [EVENT_COPIES*BANKS-1:0]  copy_lane_onehot_next;     // 2g5-2: 16 x 4: D of copy_event_lane_onehot
    wire [EVENT_COPIES*BANKS-1:0]  copy_lane_prev_prev_next;  // 2g5-2: 16 x 4: D of copy_lane_prev_prev_key_match
    wire [EVENT_COPIES*BANKS-1:0]  copy_lane_prev_prev_key_match;  // 16 x 4: lane l had E-2's key
    wire [EVENT_COPIES*BANKS-1:0]  copy_lane_event_page_match;   // 16 x 4: lane l had E-1's page
                                         //   hash (the S2 event of then)
    wire [EVENT_COPIES*BANKS-1:0]  copy_lane_prev_page_match;    // 16 x 4: lane l had E-2's page
                                         //   hash
    reg  [BANKS-1:0]            lane_prev_prev_key_match; // S1: lane l has the key of the
                                          //   event now in P (E-2 of the
                                          //   S1 event); the S2 card picks
                                          //   the event's lane
    // new contents of a card E-1 allocated if E hits it (l1d_pf3_stride_anew)
    wire [EVENT_COPIES-1:0]            copy_fresh_key_match;     // 16: E tag == E-1 tag
    wire [EVENT_COPIES-1:0]            copy_fresh_correct; // 16: correct such hit
    wire [EVENT_COPIES*(PAGE_OFFSET_WIDTH+1)-1:0] copy_fresh_stride;  // 16 x 13
    wire [EVENT_COPIES*(PAGE_OFFSET_WIDTH+1)-1:0] copy_fresh_expected;     // 16 x 13
    wire [EVENT_COPIES*(PAGE_OFFSET_WIDTH+3)-1:0] copy_fresh_triple_stride;      // 16 x 15
    wire [EVENT_COPIES*(PAGE_OFFSET_WIDTH+3)-1:0] copy_fresh_target;     // 16 x 15
    wire [EVENT_COPIES-1:0]            copy_fresh_stride_nonzero;      // 16: stride != 0

    // ---- S2 -> S3 registers ----
    reg                  s3_event_vld_q;         // event in S3
    reg                  s3_event_is_store_q;          // store event: unique
    reg  [PAGE_HASH_WIDTH-1:0]      s3_event_page_hash_q;          // 10 bits: filter key
    reg  [PAGE_NUMBER_WIDTH-1:0]     s3_event_page_number_q;         // 44 bits: candidate page
    reg  [PC_TAG_WIDTH-1:0]     s3_event_pc_tag_q;          // PC_TAG_WIDTH = 12 bits: PC tag of the event
                                         //   before the S2 event (central copy, 2g5-1)
    reg  [NUM_SETS-1:0]        set_fire_if_prev_idle_q;     // 16: a way of the set fired,
                                         //     target not filter slot 3
    reg  [NUM_SETS-1:0]        set_fire_if_prev_sent_q;     // 16: fired, not E-1's key
    wire [NUM_CANDIDATE_VALID_COPIES-1:0]      candidate_valid_all_copies;        // 15: copies of the candidate valid
    wire [LINE_IN_PAGE_WIDTH-1:0]     candidate_target_line;     // 6 bits: hit entry's target (S3,
                                         // OR of the per-set flops)
    // the hit's target and bank are registered per group of SETS_PER_GROUP sets
    // (the OR of the group's sets is made in S2, before the flop), so S3
    // ORs NUM_GROUPS = 4 group flops instead of 16 set flops (2 levels less on
    // every S3 path through the stride target, rule T-9)
    wire [NUM_SETS*LINE_IN_PAGE_WIDTH-1:0]  set_target_line_flat;     // 16 x 6: per set, its hit's
                                         //   target (S2, 0 when no hit)
    wire [NUM_SETS*BANKS-1:0]     set_target_bank_onehot_flat;    // 16 x 4: per set, its hit's
                                         //   bank, one-hot (S2)
    reg  [NUM_GROUPS*LINE_IN_PAGE_WIDTH-1:0]  group_target_line_q;      // 4 x 6: per group, the OR of its
                                         //   sets' targets
    // the same OR in two more kept copies (rule T-6): the line to the rank
    // and the bank decode, apart from the filter / key copies
    wire [LINE_IN_PAGE_WIDTH-1:0]     out_target_line;        // 6 bits: copy for candidate_line_addr
    reg  [NUM_GROUPS*BANKS-1:0]     group_target_bank_onehot_q;  // 4 x 4: per group, the hit
                                         //   way's target bank, one-hot
                                         //   (0 when no way hits)
    wire [BANKS-1:0]        target_bank_onehot;        // 4: OR of the sets = candidate_bank_onehot
    wire [NUM_FILTER_COPIES*LINE_IN_PAGE_WIDTH-1:0]      copy_prev_target_line; // 8 x 6: copies of candidate_target_line

    // ---- entry wires (S2) ----
    wire [TABLE_ENTRIES-1:0]       entry_hit;    // 64: event is the entry's
    wire [TABLE_ENTRIES*3-1:0]     entry_class;  // 64 x 3: replacement class
    wire [TABLE_ENTRIES-1:0]       entry_fire_if_prev_idle; // 64
    wire [TABLE_ENTRIES-1:0]       entry_fire_if_prev_sent; // 64
    wire [TABLE_ENTRIES*LINE_IN_PAGE_WIDTH-1:0] entry_target_line;  // 64 x 6
    wire [TABLE_ENTRIES-1:0]       entry_allocate;  // 64: allocation write

    // ---- filter (S3 writes, S2 reads) ----
    reg  [FILTER_DEPTH-1:0]       filter_vld_q;  // 4: slot holds a key
    reg  [FILTER_DEPTH*PAGE_HASH_WIDTH-1:0]  filter_page_hash_q;   // 4 x 10: page hash
    wire [FILTER_LINE_WIDTH-1:0]             filter_target_line_next; // 24: shifted lips
    wire [NUM_FILTER_COPIES*FILTER_LINE_WIDTH-1:0]        copy_filter_target_line;   // 8 x 24: copies
    reg                         prev_sent_q;    // E-1 sent a candidate

    // ======================================================================
    // S1: fold the PC tag and the page hash of every lane
    // ======================================================================
    always @* begin : lane_fold_proc
        integer lane_idx; // training lane
        integer bit_idx;  // bit being folded
        lane_pc_tag = {(BANKS*PC_TAG_WIDTH){1'b0}};
        lane_page_hash  = {(BANKS*PAGE_HASH_WIDTH){1'b0}};
        for (lane_idx = 0; lane_idx < BANKS; lane_idx = lane_idx + 1) begin
            // PC bits above the set bits, XOR-folded into PC_TAG_WIDTH bits
            for (bit_idx = 0; bit_idx < TAG_FOLD_WIDTH; bit_idx = bit_idx + 1) begin
                lane_pc_tag[lane_idx*PC_TAG_WIDTH + (bit_idx % PC_TAG_WIDTH)] =
                    lane_pc_tag[lane_idx*PC_TAG_WIDTH + (bit_idx % PC_TAG_WIDTH)]
                    ^ train_pc[lane_idx*PC_WIDTH + TAG_FOLD_LSB + bit_idx];
            end // for bit_idx
            // page number XOR-folded into PAGE_HASH_WIDTH bits
            for (bit_idx = 0; bit_idx < PAGE_NUMBER_WIDTH; bit_idx = bit_idx + 1) begin
                lane_page_hash[lane_idx*PAGE_HASH_WIDTH + (bit_idx % PAGE_HASH_WIDTH)] =
                    lane_page_hash[lane_idx*PAGE_HASH_WIDTH + (bit_idx % PAGE_HASH_WIDTH)]
                    ^ train_addr[lane_idx*ADDR_WIDTH + PAGE_OFFSET_WIDTH + bit_idx];
            end // for bit_idx
        end // for lane_idx
    end // always lane_fold_proc

    // 3 x lo per lane (lo + 2 lo), before the pick so the adder runs in
    // parallel with the pick logic
    genvar train_lane_idx; // training lane
    generate
        for (train_lane_idx = 0; train_lane_idx < BANKS; train_lane_idx = train_lane_idx + 1) begin : g_triple_offset
            wire [TRIPLE_OFFSET_WIDTH-1:0] offset_once; // 14 bits: lo
            wire [TRIPLE_OFFSET_WIDTH-1:0] offset_twice; // 14 bits: 2 x lo
            assign offset_once = {2'b00, train_addr[train_lane_idx*ADDR_WIDTH +: PAGE_OFFSET_WIDTH]};
            assign offset_twice = {1'b0, train_addr[train_lane_idx*ADDR_WIDTH +: PAGE_OFFSET_WIDTH], 1'b0};
            l1d_pf3_ks_add #(.WIDTH(TRIPLE_OFFSET_WIDTH), .SUBTRACT(0)) u_triple_offset_add (
                .operand_a   (offset_once),
                .operand_b   (offset_twice),
                .sum (lane_triple_offset[train_lane_idx*TRIPLE_OFFSET_WIDTH +: TRIPLE_OFFSET_WIDTH])
            );
        end // for train_lane_idx
    endgenerate

    // ---- S1: lowest trainable lane, then one-hot AND-OR of its values ----
    always @* begin : lane_pick_proc
        integer lane_idx; // training lane
        integer set_idx;  // table set
        lower_lane_seen = 1'b0;
        for (lane_idx = 0; lane_idx < BANKS; lane_idx = lane_idx + 1) begin
            lane_pick_onehot[lane_idx] = train_valid[lane_idx]
                                  & ~train_no_train[lane_idx] & ~lower_lane_seen;
            lower_lane_seen = lower_lane_seen
                        | (train_valid[lane_idx] & ~train_no_train[lane_idx]);
        end // for lane_idx
        pick_any = 1'b0;
        pick_set_idx = {SET_IDX_WIDTH{1'b0}};
        pick_is_store  = 1'b0;
        pick_page_hash  = {PAGE_HASH_WIDTH{1'b0}};
        pick_page_number = {PAGE_NUMBER_WIDTH{1'b0}};
        for (lane_idx = 0; lane_idx < BANKS; lane_idx = lane_idx + 1) begin
            pick_any = pick_any | lane_pick_onehot[lane_idx];
            pick_set_idx = pick_set_idx | ({SET_IDX_WIDTH{lane_pick_onehot[lane_idx]}}
                       & train_pc[lane_idx*PC_WIDTH + PC_LSB +: SET_IDX_WIDTH]);
            pick_is_store  = pick_is_store | (lane_pick_onehot[lane_idx] & train_is_store[lane_idx]);
            pick_page_hash  = pick_page_hash | ({PAGE_HASH_WIDTH{lane_pick_onehot[lane_idx]}}
                       & lane_page_hash[lane_idx*PAGE_HASH_WIDTH +: PAGE_HASH_WIDTH]);
            pick_page_number = pick_page_number | ({PAGE_NUMBER_WIDTH{lane_pick_onehot[lane_idx]}}
                       & train_addr[lane_idx*ADDR_WIDTH + PAGE_OFFSET_WIDTH +: PAGE_NUMBER_WIDTH]);
        end // for lane_idx
        // each lane's event word, masked by its pick bit; the OR of the
        // rows is done by PICK_COPIES kept copies of l1d_pf3_or_rows
        for (lane_idx = 0; lane_idx < BANKS; lane_idx = lane_idx + 1) begin
            lane_event_word[lane_idx*EVENT_WIDTH +: EVENT_WIDTH] = {EVENT_WIDTH{lane_pick_onehot[lane_idx]}} & {
                lane_pc_tag[lane_idx*PC_TAG_WIDTH +: PC_TAG_WIDTH],
                train_is_store[lane_idx],
                train_addr[lane_idx*ADDR_WIDTH +: PAGE_OFFSET_WIDTH],
                lane_triple_offset[lane_idx*TRIPLE_OFFSET_WIDTH +: TRIPLE_OFFSET_WIDTH],
                lane_page_hash[lane_idx*PAGE_HASH_WIDTH +: PAGE_HASH_WIDTH]};
        end // for lane_idx
        // set one-hot, already gated with "the record enters S2"
        for (set_idx = 0; set_idx < NUM_SETS; set_idx = set_idx + 1) begin
            pick_set_onehot[set_idx] = pick_take & (pick_set_idx == set_idx[SET_IDX_WIDTH-1:0]);
        end // for set_idx
    end // always lane_pick_proc

    assign pick_take  = pick_any & pf_enable & ~clear;

    // S1: does lane l have the key of the event now in P (the event two
    // before it)? An entry written with that key at the end of this cycle
    // uses this instead of its own S1 compare. Per lane, not gated by the
    // pick: the S2 card ANDs it with the event's one-hot lane in the OR it
    // already has, so the late pick bits do not join the compare here
    always @* begin : prev_prev_key_proc
        integer lane_idx; // training lane
        for (lane_idx = 0; lane_idx < BANKS; lane_idx = lane_idx + 1) begin
            lane_prev_prev_key_match[lane_idx] =
                (lane_pc_tag[lane_idx*PC_TAG_WIDTH +: PC_TAG_WIDTH] == s3_event_pc_tag_q)
                & (train_is_store[lane_idx] == s3_event_is_store_q);
        end // for lane_idx
    end // always prev_prev_key_proc

    // S1: does lane l have the page hash of the event now in S2 / of the
    // event before it? A card whose page hash is written with one of
    // those at the end of this cycle uses this instead of its own S1
    // compare (s2_event_page_hash_q / s3_event_page_hash_q hold the same values as copy_event_word / copy_prev_event_word)
    always @* begin : page_hash_compare_proc
        integer lane_idx; // training lane
        for (lane_idx = 0; lane_idx < BANKS; lane_idx = lane_idx + 1) begin
            lane_event_page_match[lane_idx] = (lane_page_hash[lane_idx*PAGE_HASH_WIDTH +: PAGE_HASH_WIDTH] == s2_event_page_hash_q);
            lane_prev_page_match[lane_idx]  = (lane_page_hash[lane_idx*PAGE_HASH_WIDTH +: PAGE_HASH_WIDTH] == s3_event_page_hash_q);
        end // for lane_idx
    end // always page_hash_compare_proc

    // S1: FOLD_COPIES copies of every lane's PC tag fold for the cards'
    // key compares (each copy feeds the SETS_PER_FOLD_COPY sets x NUM_WAYS cards of its group,
    // instead of one fold driving all 64 cards, T-6)
    genvar fold_copy_idx;  // tag fold copy
    genvar fold_lane_idx; // training lane of that copy
    generate
        for (fold_copy_idx = 0; fold_copy_idx < FOLD_COPIES; fold_copy_idx = fold_copy_idx + 1) begin : g_fold_copy
            for (fold_lane_idx = 0; fold_lane_idx < BANKS; fold_lane_idx = fold_lane_idx + 1) begin : g_fold_lane
                l1d_pf3_fold #(.IN_WIDTH(TAG_FOLD_WIDTH), .OUT_WIDTH(PC_TAG_WIDTH)) u_pc_tag_fold (
                    .in_bits  (train_pc[fold_lane_idx*PC_WIDTH + TAG_FOLD_LSB +: TAG_FOLD_WIDTH]),
                    .folded_bits (s1_pc_tag_copies[(fold_copy_idx*BANKS + fold_lane_idx)*PC_TAG_WIDTH +: PC_TAG_WIDTH])
                );
                l1d_pf3_fold #(.IN_WIDTH(PAGE_NUMBER_WIDTH), .OUT_WIDTH(PAGE_HASH_WIDTH)) u_page_hash_fold (
                    .in_bits  (train_addr[fold_lane_idx*ADDR_WIDTH + PAGE_OFFSET_WIDTH +: PAGE_NUMBER_WIDTH]),
                    .folded_bits (s1_page_hash_copies[(fold_copy_idx*BANKS + fold_lane_idx)*PAGE_HASH_WIDTH +: PAGE_HASH_WIDTH])
                );
            end // for fold_lane_idx
        end // for fold_copy_idx
    endgenerate
    // PICK_COPIES copies of the picked event word (fanout split, T-6): each
    // copy is the OR of the four masked lane words and drives EVENTS_PER_PICK_COPY event
    // registers, instead of one OR driving all EVENT_COPIES of them
    genvar pick_copy_idx; // lane pick copy
    generate
        for (pick_copy_idx = 0; pick_copy_idx < PICK_COPIES; pick_copy_idx = pick_copy_idx + 1) begin : g_pick_copy
            l1d_pf3_or_rows #(.ROW_WIDTH (EVENT_WIDTH), .ROWS (BANKS)) u_pick_or_rows (
                .rows   (lane_event_word),
                .rows_or (pick_event_word_copies[pick_copy_idx*EVENT_WIDTH +: EVENT_WIDTH])
            );
        end // for pick_copy_idx
    endgenerate

    // ---- S1 -> S2: central register (filter key, page, valid) ----
    always @(posedge clk) begin : s1_reg_proc
        if (rst) begin
            s2_event_vld_q <= 1'b0;
        end
        else begin
            s2_event_vld_q <= pick_take;
        end // rst
        s2_event_page_hash_q  <= pick_page_hash;
        s2_event_is_store_q  <= pick_is_store;
        s2_event_page_number_q <= pick_page_number;
        // 2g5-1: the PC tag of the picked event (its top field; the copies
        // below load it only for their own set, so the E-2 key compare of
        // prev_prev_key_proc reads this central pair instead)
        s2_event_pc_tag_q <= pick_event_word_copies[EVENT_WIDTH-1 -: PC_TAG_WIDTH];
    end // always s1_reg_proc

    // ---- S1 -> S2: EVENT_COPIES copies of the event, each for TABLE_ENTRIES / EVENT_COPIES = 4 entries ----
    genvar event_copy_idx; // event register copy
    generate
        for (event_copy_idx = 0; event_copy_idx < EVENT_COPIES; event_copy_idx = event_copy_idx + 1) begin : g_event_copy
            // 2g5-1 (timing, no function change): each copy loads the event
            // only when the event is for one of its own sets, else it loads
            // zero. A card reads the event word, the lane compares and the
            // E-1 word only when its set has the event (own hit, fresh hit)
            // or when its set allocated with the event before (that event
            // was then loaded into this copy, so the E-1 word is exact).
            // So every card sees the same values as before whenever it uses
            // them. Why: the copies now hold different values, so synthesis
            // keeps them apart (no keep attribute, SYNTH_RULES S-1) and each
            // event bit drives the 4 cards of one set, not all 64 cards
            // (the merged copy drove 401 loads, -1579 ps at 200 ps).
            wire copy_set_picked; // 1 = the S1 event is for a set of this copy
            assign copy_set_picked = |pick_set_onehot[event_copy_idx*SETS_PER_EVENT_COPY +: SETS_PER_EVENT_COPY];
            // 2g5-2: the D values, also read by the cards (their own offset copies, l1d_pf3_stride_entry hit_event_proc)
            assign copy_event_word_next[event_copy_idx*EVENT_WIDTH +: EVENT_WIDTH] =                 // EVENT_WIDTH = 49 bits
                   pick_event_word_copies[(event_copy_idx/EVENTS_PER_PICK_COPY)*EVENT_WIDTH +: EVENT_WIDTH] & {EVENT_WIDTH{copy_set_picked}};
            assign copy_lane_onehot_next[event_copy_idx*BANKS +: BANKS]    = lane_pick_onehot         & {BANKS{copy_set_picked}};   // 4 bits
            assign copy_lane_prev_prev_next[event_copy_idx*BANKS +: BANKS] = lane_prev_prev_key_match & {BANKS{copy_set_picked}};   // 4 bits
            // the set-on bits of this copy's SETS_PER_EVENT_COPY sets (reset: no event)
            l1d_pf3_rep #(.WIDTH(SETS_PER_EVENT_COPY), .HAS_RESET(1), .HAS_LOAD_EN(0)) u_set_onehot_reg (
                .clk (clk),
                .rst (rst),
                .load_en  (1'b1),
                .stage_value   (pick_set_onehot[event_copy_idx*SETS_PER_EVENT_COPY +: SETS_PER_EVENT_COPY]),
                .copy_q   (copy_set_onehot[event_copy_idx*SETS_PER_EVENT_COPY +: SETS_PER_EVENT_COPY])
            );
            // the event word
            l1d_pf3_rep #(.WIDTH(EVENT_WIDTH), .HAS_RESET(0), .HAS_LOAD_EN(0)) u_event_reg (
                .clk (clk),
                .rst (1'b0),
                .load_en  (1'b1),
                .stage_value   (copy_event_word_next[event_copy_idx*EVENT_WIDTH +: EVENT_WIDTH]),   // EVENT_WIDTH = 49 bits, 0 for other sets
                .copy_q   (copy_event_word[event_copy_idx*EVENT_WIDTH +: EVENT_WIDTH])
            );
            // the event's lane (one-hot) and "it has E-2's key": the
            // entries' S2 hit uses them with their S1 lane compares
            l1d_pf3_rep #(.WIDTH(4*BANKS), .HAS_RESET(0), .HAS_LOAD_EN(0)) u_lane_compare_reg (
                .clk (clk),
                .rst (1'b0),
                .load_en  (1'b1),
                .stage_value   ({lane_pick_onehot, lane_prev_prev_key_match, lane_event_page_match, lane_prev_page_match}
                                & {(4*BANKS){copy_set_picked}}),     // 4*BANKS = 16 bits, 0 for other sets
                .copy_q   ({copy_event_lane_onehot[event_copy_idx*BANKS +: BANKS], copy_lane_prev_prev_key_match[event_copy_idx*BANKS +: BANKS],
                       copy_lane_event_page_match[event_copy_idx*BANKS +: BANKS], copy_lane_prev_page_match[event_copy_idx*BANKS +: BANKS]})
            );
            // the event before: written into its allocated entry now
            l1d_pf3_rep #(.WIDTH(EVENT_WIDTH), .HAS_RESET(0), .HAS_LOAD_EN(0)) u_prev_event_reg (
                .clk (clk),
                .rst (1'b0),
                .load_en  (1'b1),
                .stage_value   (copy_event_word[event_copy_idx*EVENT_WIDTH +: EVENT_WIDTH]),
                .copy_q   (copy_prev_event_word[event_copy_idx*EVENT_WIDTH +: EVENT_WIDTH])
            );
            // what a card E-1 allocated becomes if E hits it (shared by the
            // copy's 4 cards; the card picks it with a late 2:1)
            l1d_pf3_stride_anew #(
                .PC_TAG_WIDTH  (PC_TAG_WIDTH),
                .PAGE_OFFSET_WIDTH (PAGE_OFFSET_WIDTH),
                .PAGE_HASH_WIDTH   (PAGE_HASH_WIDTH)
            ) u_stride_anew (
                .event_pc_tag    (copy_event_word[event_copy_idx*EVENT_WIDTH + EVENT_WIDTH-1 -: PC_TAG_WIDTH]),
                .event_is_store     (copy_event_word[event_copy_idx*EVENT_WIDTH + EVENT_WIDTH-1-PC_TAG_WIDTH]),
                .event_offset     (copy_event_word[event_copy_idx*EVENT_WIDTH + TRIPLE_OFFSET_WIDTH+PAGE_HASH_WIDTH +: PAGE_OFFSET_WIDTH]),
                .event_triple_offset    (copy_event_word[event_copy_idx*EVENT_WIDTH + PAGE_HASH_WIDTH +: TRIPLE_OFFSET_WIDTH]),
                .event_page_hash     (copy_event_word[event_copy_idx*EVENT_WIDTH +: PAGE_HASH_WIDTH]),
                .prev_pc_tag     (copy_prev_event_word[event_copy_idx*EVENT_WIDTH + EVENT_WIDTH-1 -: PC_TAG_WIDTH]),
                .prev_is_store      (copy_prev_event_word[event_copy_idx*EVENT_WIDTH + EVENT_WIDTH-1-PC_TAG_WIDTH]),
                .prev_offset      (copy_prev_event_word[event_copy_idx*EVENT_WIDTH + TRIPLE_OFFSET_WIDTH+PAGE_HASH_WIDTH +: PAGE_OFFSET_WIDTH]),
                .prev_triple_offset     (copy_prev_event_word[event_copy_idx*EVENT_WIDTH + PAGE_HASH_WIDTH +: TRIPLE_OFFSET_WIDTH]),
                .prev_page_hash      (copy_prev_event_word[event_copy_idx*EVENT_WIDTH +: PAGE_HASH_WIDTH]),
                .fresh_key_match     (copy_fresh_key_match[event_copy_idx]),
                .fresh_correct (copy_fresh_correct[event_copy_idx]),
                .fresh_stride  (copy_fresh_stride[event_copy_idx*(PAGE_OFFSET_WIDTH+1) +: PAGE_OFFSET_WIDTH+1]),
                .fresh_expected     (copy_fresh_expected[event_copy_idx*(PAGE_OFFSET_WIDTH+1) +: PAGE_OFFSET_WIDTH+1]),
                .fresh_triple_stride      (copy_fresh_triple_stride[event_copy_idx*(PAGE_OFFSET_WIDTH+3) +: PAGE_OFFSET_WIDTH+3]),
                .fresh_target     (copy_fresh_target[event_copy_idx*(PAGE_OFFSET_WIDTH+3) +: PAGE_OFFSET_WIDTH+3]),
                .fresh_stride_nonzero      (copy_fresh_stride_nonzero[event_copy_idx])
            );
        end // for event_copy_idx
    endgenerate

    // ---- the event before's target and the filter keys: NUM_FILTER_COPIES copies
    //      (fewer than the event copies: their sources are spread over the
    //      sets, so each extra copy costs wire, rule T-6) ----
    genvar filter_copy_idx; // target / filter copy
    generate
        for (filter_copy_idx = 0; filter_copy_idx < NUM_FILTER_COPIES; filter_copy_idx = filter_copy_idx + 1) begin : g_filter_copy
            // the candidate target of the event before (dup check)
            // (OR of the per-set target flops, NUM_FILTER_COPIES copies, each for SETS_PER_FILTER_COPY sets)
            l1d_pf3_or_rows #(.ROW_WIDTH(LINE_IN_PAGE_WIDTH), .ROWS(NUM_GROUPS)) u_prev_target_line_or (
                .rows   (group_target_line_q),
                .rows_or (copy_prev_target_line[filter_copy_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH])
            );
            // the filter's line-in-page keys (shift on candidate_valid)
            l1d_pf3_rep #(.WIDTH(FILTER_LINE_WIDTH), .HAS_RESET(0), .HAS_LOAD_EN(1)) u_filter_target_line_reg (
                .clk (clk),
                .rst (1'b0),
                .load_en  (candidate_valid_all_copies[BANKS + 3 + filter_copy_idx]),
                .stage_value   (filter_target_line_next),
                .copy_q   (copy_filter_target_line[filter_copy_idx*FILTER_LINE_WIDTH +: FILTER_LINE_WIDTH])
            );
        end // for filter_copy_idx
    endgenerate

    // ======================================================================
    // S2: the 64 entries, the victim of each set, the hit's target
    // ======================================================================
    genvar table_set_idx; // table set
    generate
        for (table_set_idx = 0; table_set_idx < NUM_SETS; table_set_idx = table_set_idx + 1) begin : g_set
            // which copy of the event this set reads
            // copy index = (table_set_idx / SETS_PER_EVENT_COPY), written inline below (no
            // localparam in a generate loop: plain Verilog-2005 for Genus)
            wire                 event_set_on;                  // event in this set
            wire [PC_TAG_WIDTH-1:0]     event_pc_tag;                  // 12 bits
            wire                 event_is_store;                   // store event
            wire [PAGE_OFFSET_WIDTH-1:0]    event_offset;                   // 12 bits
            wire [TRIPLE_OFFSET_WIDTH-1:0]     event_triple_offset;                  // 14 bits
            wire [PAGE_HASH_WIDTH-1:0]      event_page_hash;                   // 10 bits
            wire [PAGE_OFFSET_WIDTH-1:0]    s1_event_offset;                // 2g5-2: S1 event offset (0 off this copy), 12 bits
            wire [TRIPLE_OFFSET_WIDTH-1:0]     s1_event_triple_offset;      // 2g5-2: 3 x it, 14 bits
            wire [PC_TAG_WIDTH-1:0]     prev_pc_tag;                   // 12: event before
            wire                 prev_is_store;                    // its store bit
            wire [PAGE_OFFSET_WIDTH-1:0]    prev_offset;                    // 12 bits
            wire [TRIPLE_OFFSET_WIDTH-1:0]     prev_triple_offset;                   // 14 bits
            wire [PAGE_HASH_WIDTH-1:0]      prev_page_hash;                    // 10 bits
            wire [FILTER_DEPTH-1:0] filter_page_match;                // 4: slot, same page
            wire                 prev_page_match;                 // E-1 same page
            wire                 set_miss;                // no way hit
            reg  [NUM_WAYS*3-1:0]      way_class;               // 4 x 3
            reg  [NUM_WAYS-1:0]        victim_way_onehot;              // one-hot
            reg                  way_beaten;              // a better victim
            genvar table_way_idx;                                 // table way
            genvar filter_slot_idx;                                // filter slot

            assign event_set_on = copy_set_onehot[(table_set_idx / SETS_PER_EVENT_COPY)*SETS_PER_EVENT_COPY + (table_set_idx % SETS_PER_EVENT_COPY)];
            assign {event_pc_tag, event_is_store, event_offset, event_triple_offset, event_page_hash} =
                   copy_event_word[(table_set_idx / SETS_PER_EVENT_COPY)*EVENT_WIDTH +: EVENT_WIDTH];
            // 2g5-2: the S1 (D) values of the offset fields, for the cards' own copies
            assign s1_event_offset        = copy_event_word_next[(table_set_idx / SETS_PER_EVENT_COPY)*EVENT_WIDTH + TRIPLE_OFFSET_WIDTH + PAGE_HASH_WIDTH +: PAGE_OFFSET_WIDTH];
            assign s1_event_triple_offset = copy_event_word_next[(table_set_idx / SETS_PER_EVENT_COPY)*EVENT_WIDTH + PAGE_HASH_WIDTH +: TRIPLE_OFFSET_WIDTH];
            assign {prev_pc_tag, prev_is_store, prev_offset, prev_triple_offset, prev_page_hash} =
                   copy_prev_event_word[(table_set_idx / SETS_PER_EVENT_COPY)*EVENT_WIDTH +: EVENT_WIDTH];
            // filter slot k: valid and same page hash as the event
            for (filter_slot_idx = 0; filter_slot_idx < FILTER_DEPTH; filter_slot_idx = filter_slot_idx + 1) begin : g_filter_page_match
                assign filter_page_match[filter_slot_idx] = filter_vld_q[filter_slot_idx]
                                         & (filter_page_hash_q[filter_slot_idx*PAGE_HASH_WIDTH +: PAGE_HASH_WIDTH] == event_page_hash);
            end // for filter_slot_idx
            // the event before has the same page hash (its key is the one
            // sent in S3 now)
            assign prev_page_match = s3_event_vld_q & (s3_event_page_hash_q == event_page_hash);

            for (table_way_idx = 0; table_way_idx < NUM_WAYS; table_way_idx = table_way_idx + 1) begin : g_way
                // entry index = (table_set_idx * NUM_WAYS + table_way_idx), written inline below
                // (no localparam in a generate loop: plain Verilog-2005)
                assign entry_allocate[(table_set_idx * NUM_WAYS + table_way_idx)] = event_set_on & set_miss & victim_way_onehot[table_way_idx];
                l1d_pf3_stride_entry #(
                    .PC_TAG_WIDTH      (PC_TAG_WIDTH),
                    .PAGE_OFFSET_WIDTH     (PAGE_OFFSET_WIDTH),
                    .OFFSET_WIDTH   (OFFSET_WIDTH),
                    .PAGE_HASH_WIDTH       (PAGE_HASH_WIDTH),
                    .FILTER_DEPTH (FILTER_DEPTH),
                    .LANES         (BANKS)
                ) u_entry (
                    .clk        (clk),
                    .rst        (rst),
                    .clear      (clear),
                    .event_set_on  (event_set_on),
                    .s1_lane_pc_tag     (s1_pc_tag_copies[(table_set_idx/SETS_PER_FOLD_COPY)*BANKS*PC_TAG_WIDTH +: BANKS*PC_TAG_WIDTH]),
                    .s1_lane_is_store      (train_is_store),
                    .s1_event_lane_onehot  (copy_lane_onehot_next[(table_set_idx / SETS_PER_EVENT_COPY)*BANKS +: BANKS]),     // 2g5-2
                    .s1_lane_prev_prev_key_match (copy_lane_prev_prev_next[(table_set_idx / SETS_PER_EVENT_COPY)*BANKS +: BANKS]), // 2g5-2
                    .s1_event_offset       (s1_event_offset),                                                              // 2g5-2
                    .s1_event_triple_offset (s1_event_triple_offset),                                                      // 2g5-2
                    .event_lane_onehot    (copy_event_lane_onehot[(table_set_idx / SETS_PER_EVENT_COPY)*BANKS +: BANKS]),
                    .lane_prev_prev_key_match  (copy_lane_prev_prev_key_match[(table_set_idx / SETS_PER_EVENT_COPY)*BANKS +: BANKS]),
                    .s1_lane_page_hash      (s1_page_hash_copies[(table_set_idx/SETS_PER_FOLD_COPY)*BANKS*PAGE_HASH_WIDTH +: BANKS*PAGE_HASH_WIDTH]),
                    .lane_event_page_match   (copy_lane_event_page_match[(table_set_idx / SETS_PER_EVENT_COPY)*BANKS +: BANKS]),
                    .lane_prev_page_match    (copy_lane_prev_page_match[(table_set_idx / SETS_PER_EVENT_COPY)*BANKS +: BANKS]),
                    .event_pc_tag     (event_pc_tag),
                    .event_is_store      (event_is_store),
                    .event_offset      (event_offset),
                    .event_triple_offset     (event_triple_offset),
                    .event_page_hash      (event_page_hash),
                    .filter_page_match    (filter_page_match),
                    .filter_target_line   (copy_filter_target_line[(table_set_idx/SETS_PER_FILTER_COPY)*FILTER_LINE_WIDTH +: FILTER_LINE_WIDTH]),
                    .prev_page_match    (prev_page_match),
                    .prev_target_line   (copy_prev_target_line[(table_set_idx/SETS_PER_FILTER_COPY)*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH]),
                    .prev_pc_tag      (prev_pc_tag),
                    .prev_is_store       (prev_is_store),
                    .prev_offset       (prev_offset),
                    .prev_triple_offset      (prev_triple_offset),
                    .prev_page_hash       (prev_page_hash),
                    .fresh_key_match      (copy_fresh_key_match[(table_set_idx / SETS_PER_EVENT_COPY)]),
                    .fresh_correct  (copy_fresh_correct[(table_set_idx / SETS_PER_EVENT_COPY)]),
                    .fresh_stride   (copy_fresh_stride[(table_set_idx / SETS_PER_EVENT_COPY)*(PAGE_OFFSET_WIDTH+1) +: PAGE_OFFSET_WIDTH+1]),
                    .fresh_expected      (copy_fresh_expected[(table_set_idx / SETS_PER_EVENT_COPY)*(PAGE_OFFSET_WIDTH+1) +: PAGE_OFFSET_WIDTH+1]),
                    .fresh_triple_stride       (copy_fresh_triple_stride[(table_set_idx / SETS_PER_EVENT_COPY)*(PAGE_OFFSET_WIDTH+3) +: PAGE_OFFSET_WIDTH+3]),
                    .fresh_target      (copy_fresh_target[(table_set_idx / SETS_PER_EVENT_COPY)*(PAGE_OFFSET_WIDTH+3) +: PAGE_OFFSET_WIDTH+3]),
                    .fresh_stride_nonzero       (copy_fresh_stride_nonzero[(table_set_idx / SETS_PER_EVENT_COPY)]),
                    .allocate_en   (entry_allocate[(table_set_idx * NUM_WAYS + table_way_idx)]),
                    .hit        (entry_hit[(table_set_idx * NUM_WAYS + table_way_idx)]),
                    .replace_class (entry_class[(table_set_idx * NUM_WAYS + table_way_idx)*3 +: 3]),
                    .fire_if_prev_idle   (entry_fire_if_prev_idle[(table_set_idx * NUM_WAYS + table_way_idx)]),
                    .fire_if_prev_sent   (entry_fire_if_prev_sent[(table_set_idx * NUM_WAYS + table_way_idx)]),
                    .target_line    (entry_target_line[(table_set_idx * NUM_WAYS + table_way_idx)*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH])
                );
            end // for table_way_idx

            assign set_miss = ~(|entry_hit[table_set_idx*NUM_WAYS +: NUM_WAYS]);

            // victim: the way with the lowest class, ties -> lowest way
            // (classes are the entries' flops: up to date, one at a time)
            always @* begin : victim_proc
                integer way_idx;   // candidate way
                integer other_way_idx; // way compared with
                way_class = entry_class[table_set_idx*NUM_WAYS*3 +: NUM_WAYS*3];
                for (way_idx = 0; way_idx < NUM_WAYS; way_idx = way_idx + 1) begin
                    way_beaten = 1'b0;
                    for (other_way_idx = 0; other_way_idx < NUM_WAYS; other_way_idx = other_way_idx + 1) begin
                        if (other_way_idx != way_idx) begin
                            if ((way_class[other_way_idx*3 +: 3] < way_class[way_idx*3 +: 3])
                                || ((way_class[other_way_idx*3 +: 3] == way_class[way_idx*3 +: 3])
                                    && (other_way_idx < way_idx))) begin
                                way_beaten = 1'b1;
                            end
                        end
                    end // for other_way_idx
                    victim_way_onehot[way_idx] = ~way_beaten;
                end // for way_idx
            end // always victim_card_proc

            // per set fire flags (only the event's set can fire)
            always @(posedge clk) begin : set_fire_proc
                if (rst || clear) begin
                    set_fire_if_prev_idle_q[table_set_idx] <= 1'b0;
                    set_fire_if_prev_sent_q[table_set_idx] <= 1'b0;
                end
                else begin
                    set_fire_if_prev_idle_q[table_set_idx] <= |entry_fire_if_prev_idle[table_set_idx*NUM_WAYS +: NUM_WAYS];
                    set_fire_if_prev_sent_q[table_set_idx] <= |entry_fire_if_prev_sent[table_set_idx*NUM_WAYS +: NUM_WAYS];
                end // rst
            end // always set_fire_proc

            // per set target of its hit entry (0 when no hit): a flat
            // one-hot AND-OR (at most one way hits, checked under
            // L1D_DEBUG), not a priority chain of 2:1 selects (rule T-9)
            reg [LINE_IN_PAGE_WIDTH-1:0] set_target_line_next; // 6 bits: the hit way's target
            always @* begin : set_target_line_proc
                integer way_idx; // walks the ways
                set_target_line_next = {LINE_IN_PAGE_WIDTH{1'b0}};
                for (way_idx = 0; way_idx < NUM_WAYS; way_idx = way_idx + 1) begin
                    set_target_line_next = set_target_line_next
                        | ({LINE_IN_PAGE_WIDTH{entry_hit[table_set_idx*NUM_WAYS + way_idx]}}
                           & entry_target_line[(table_set_idx*NUM_WAYS + way_idx)*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH]);
                end // for way_idx
            end // always set_target_line_proc
            // the same pick for the bank, decoded before the flop: each
            // way's stored target bank (flops) is decoded early, the hit
            // picks it, so S3 needs no decode after its 16-input OR
            reg [BANKS-1:0] set_target_bank_onehot_next; // 4: the hit way's bank, one-hot
            always @* begin : set_target_bank_proc
                integer way_idx;  // walks the ways
                integer bank_idx; // walks the banks
                set_target_bank_onehot_next = {BANKS{1'b0}};
                for (way_idx = 0; way_idx < NUM_WAYS; way_idx = way_idx + 1) begin
                    for (bank_idx = 0; bank_idx < BANKS; bank_idx = bank_idx + 1) begin
                        set_target_bank_onehot_next[bank_idx] = set_target_bank_onehot_next[bank_idx]
                            | (entry_hit[table_set_idx*NUM_WAYS + way_idx]
                               & (entry_target_line[(table_set_idx*NUM_WAYS + way_idx)*LINE_IN_PAGE_WIDTH +: BANK_WIDTH]
                                  == bank_idx[BANK_WIDTH-1:0]));
                    end // for bank_idx
                end // for way_idx
            end // always set_target_bank_proc
            assign set_target_line_flat[table_set_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH] = set_target_line_next;
            assign set_target_bank_onehot_flat[table_set_idx*BANKS +: BANKS]     = set_target_bank_onehot_next;
        end // for table_set_idx
    endgenerate

    // per group of SETS_PER_GROUP sets: the OR of its sets' target and bank (only
    // the event's set can hit, so at most one set of a group is non-zero)
    reg  [NUM_GROUPS*LINE_IN_PAGE_WIDTH-1:0] group_target_line_next;  // 4 x 6: OR of each group's sets
    reg  [NUM_GROUPS*BANKS-1:0]    group_target_bank_onehot_next; // 4 x 4: same for the bank
    always @* begin : group_next_proc
        integer group_idx; // walks the groups
        integer group_set_idx; // walks the sets of a group
        group_target_line_next  = {(NUM_GROUPS*LINE_IN_PAGE_WIDTH){1'b0}};
        group_target_bank_onehot_next = {(NUM_GROUPS*BANKS){1'b0}};
        for (group_idx = 0; group_idx < NUM_GROUPS; group_idx = group_idx + 1) begin
            for (group_set_idx = 0; group_set_idx < SETS_PER_GROUP; group_set_idx = group_set_idx + 1) begin
                group_target_line_next[group_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH] =
                    group_target_line_next[group_idx*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH]
                    | set_target_line_flat[(group_idx*SETS_PER_GROUP + group_set_idx)*LINE_IN_PAGE_WIDTH +: LINE_IN_PAGE_WIDTH];
                group_target_bank_onehot_next[group_idx*BANKS +: BANKS] =
                    group_target_bank_onehot_next[group_idx*BANKS +: BANKS]
                    | set_target_bank_onehot_flat[(group_idx*SETS_PER_GROUP + group_set_idx)*BANKS +: BANKS];
            end // for group_set_idx
        end // for group_idx
    end // always group_next_proc
    always @(posedge clk) begin : group_target_reg_proc
        group_target_line_q     <= group_target_line_next;
        group_target_bank_onehot_q <= group_target_bank_onehot_next;
    end // always group_target_reg_proc

    // the hit entry's stored target: per set, picked by the set's hit
    // vector (one-hot), ORed per group and registered; only the event's
    // set can hit, so in S3 the OR of the NUM_GROUPS group flops is the target
    // (used only when a set flag fires)
    l1d_pf3_or_rows #(.ROW_WIDTH(LINE_IN_PAGE_WIDTH), .ROWS(NUM_GROUPS)) u_candidate_line_or (
        .rows   (group_target_line_q),
        .rows_or (candidate_target_line)
    );
    l1d_pf3_or_rows #(.ROW_WIDTH(LINE_IN_PAGE_WIDTH), .ROWS(NUM_GROUPS)) u_out_target_line_or (
        .rows   (group_target_line_q),
        .rows_or (out_target_line)
    );
    // the candidate bank: OR of the per-set one-hot banks (kept copy,
    // T-6); 0000 when no set hit, only read with candidate_valid (the rank's
    // no-new-stride cases use its held bank)
    l1d_pf3_or_rows #(.ROW_WIDTH(BANKS), .ROWS(NUM_GROUPS)) u_target_bank_or (
        .rows   (group_target_bank_onehot_q),
        .rows_or (target_bank_onehot)
    );

    // ---- S2 -> S3 registers ----
    always @(posedge clk) begin : s2_reg_proc
        if (rst) begin
            s3_event_vld_q <= 1'b0;
        end
        else begin
            s3_event_vld_q <= s2_event_vld_q & ~clear;
        end // rst
        s3_event_is_store_q      <= s2_event_is_store_q;
        s3_event_page_hash_q      <= s2_event_page_hash_q;
        s3_event_page_number_q     <= s2_event_page_number_q;
        s3_event_pc_tag_q          <= s2_event_pc_tag_q;   // 2g5-1: E-2 key (with s3_event_is_store_q)
    end // always s2_reg_proc

    // ======================================================================
    // S3: candidate out, filter update
    // ======================================================================
    // the event before sent a key -> filter slot 3 is out of the window and
    // the event before's key is in it (the entry flagged both cases)
    // the candidate valid is late (an OR of 16 set flags) and drives many
    // loads, so it is built NUM_CANDIDATE_VALID_COPIES times, each from its own OR of the flags
    // (kept hierarchy, rule T-6): 0 = rank control, 1 .. BANKS+1 = rank
    // data (one per bank line select + one for the hold loads), BANKS+2 =
    // the filter registers here, BANKS+3 .. = one per filter-key copy
    genvar valid_copy_idx; // candidate valid copy
    generate
        for (valid_copy_idx = 0; valid_copy_idx < NUM_CANDIDATE_VALID_COPIES; valid_copy_idx = valid_copy_idx + 1) begin : g_candidate_valid_copy
            wire any_fire_if_prev_sent; // a set fired, E-1's key not hit
            wire any_fire_if_prev_idle; // a set fired, filter slot 3 not hit
            l1d_pf3_or_rows #(.ROW_WIDTH (1), .ROWS (NUM_SETS)) u_fire_if_prev_sent_or (
                .rows (set_fire_if_prev_sent_q), .rows_or (any_fire_if_prev_sent)
            );
            l1d_pf3_or_rows #(.ROW_WIDTH (1), .ROWS (NUM_SETS)) u_fire_if_prev_idle_or (
                .rows (set_fire_if_prev_idle_q), .rows_or (any_fire_if_prev_idle)
            );
            assign candidate_valid_all_copies[valid_copy_idx] = (prev_sent_q ? any_fire_if_prev_sent : any_fire_if_prev_idle)
                                       & pf_enable & ~clear;
        end // for valid_copy_idx
    endgenerate
    assign candidate_valid    = candidate_valid_all_copies[0];
    assign candidate_valid_copies = candidate_valid_all_copies[BANKS+1:1];
    assign candidate_line_addr   = {{ADDR_PAD_WIDTH{1'b0}}, s3_event_page_number_q, out_target_line};
    assign candidate_unique = s3_event_is_store_q;

    always @* begin : bank_proc
        integer bank_idx; // cache bank
        for (bank_idx = 0; bank_idx < BANKS; bank_idx = bank_idx + 1) begin
            candidate_bank_onehot[bank_idx] = target_bank_onehot[bank_idx];
        end // for bank_idx
    end // always candidate_bank_proc

    // filter: newest key into slot 0 when the candidate is sent
    assign filter_target_line_next = {copy_filter_target_line[FILTER_LINE_WIDTH-LINE_IN_PAGE_WIDTH-1:0], candidate_target_line};

    always @(posedge clk) begin : filter_proc
        if (rst || clear) begin
            filter_vld_q   <= {FILTER_DEPTH{1'b0}};
            prev_sent_q <= 1'b0;
        end
        else begin
            prev_sent_q <= candidate_valid_all_copies[BANKS+2];
            if (candidate_valid_all_copies[BANKS+2]) begin
                filter_vld_q <= {filter_vld_q[FILTER_DEPTH-2:0], 1'b1};
            end
        end // rst
        if (candidate_valid_all_copies[BANKS+2]) begin
            filter_page_hash_q <= {filter_page_hash_q[(FILTER_DEPTH-1)*PAGE_HASH_WIDTH-1:0], s3_event_page_hash_q};
        end
    end // always filter_proc


endmodule

`default_nettype wire
`endif // L1D_PF3_STRIDE_V
