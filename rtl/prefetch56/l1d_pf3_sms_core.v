// ==========================================================================
// l1d_pf3_sms_core.v - SMS prefetcher, front end and learning core
//                      (3-cycle version: training record at the unit pins
//                      -> first request in the unit's output register
//                      three clock edges later)
// ==========================================================================
// IN SIMPLE WORDS : the same SMS (Spatial Memory Streaming) learning as
//   l1d_pf_sms_front + l1d_pf_sms_core: the first access to a 2 KB region
//   (the trigger, by PC X at line L) is noted in the FILTER table (FT); a
//   second different line moves the note to the ACCUMULATION table (AT),
//   where every access ticks a box of a 32-box footprint; when a used
//   line leaves the cache (eviction event) the footprint is filed in the
//   PATTERN HISTORY table (PHT) under (X, L); the next trigger of X at L
//   in a new region looks the footprint up and hands it to the expander.
//   What changed is the structure:
//   - the front picks a record and folds its hashes in the same cycle
//     (S1); the FIFOs are only used when the core is busy (bypass);
//   - FT, AT and PHT are compared as CAMs in S2; S2 only registers the
//     decisions and the hit / victim vectors. The FT / AT write happens
//     one cycle later (stage P, all from flops); the next event, now in
//     S2, sees that pending write through a one-level bypass (an entry
//     being set compares with the previous event's key), so it decides
//     exactly as if the table had been written at the end of S2;
//   - each PHT entry keeps its first line, the line after it (second)
//     and the rest of its footprint ready-made (computed once, in the
//     PHT write stages); the lookup registers one hit bit and the read
//     data per way (read by the set, in parallel with the compares), so
//     the footprint comes out of flops in S3 (load_*).
//   - the S1 registers that feed many compares are kept in copies
//     (l1d_pf3_rep, rule T-6).
//
// STAGES (one clock each):
//   S1  record pick (rotating lanes), PC / region / PHT hashes, event
//       select (train or eviction, alternating), FIFO bypass -> e1_*
//   S2  FT / AT / PHT compare (with the bypass of the pending write),
//       decide -> decision flops, hit / victim vectors, PHT way hits and
//       way data (flops)
//   S3  load_* to the expander: way select of the flops (combinational)
//   P   (= the next event's S2) FT / AT write from the flops; read of the
//       PHT write data (AT entry ended or replaced) -> w_*
//   W1  PHT write, part 1: same-tag match per entry, first and second
//       line and rest of the footprint (from w_* flops) -> x_*
//   W2  PHT write, part 2: way pick (same tag, free, ring) and write
//   P / W1 / W2 are a background write, not on the 3-cycle request path;
//   a trigger in the cycle of a PHT write sees the table before that
//   write (as a later event in the old design, see README D-list).
//
// INSTANTIATED BY : l1d_prefetch_unit, instance u_sms_core, 1 copy.
//
// PARAMETERS:
//   name              default unit     meaning
//   BANKS                4       lanes    training lanes = banks
//   PC_WIDTH              64      bits     instruction PC
//   ADDR_WIDTH            64      bits     cache byte address
//   PHYSICAL_ADDR_WIDTH              56      bits     physical address bits used
//   LINE_BYTES        64      bytes    cache line
//   LINE_ADDR_WIDTH            58      bits     cache line address (eviction port)
//   REGION_BYTES      2048    bytes    region (<= 4 KB)
//   FILTER_TABLE_ENTRIES        16      entries  filter table
//   ACCUMULATION_TABLE_ENTRIES        32      entries  accumulation table
//   HISTORY_SETS          32      sets     pattern history sets
//   HISTORY_WAYS          4       ways     pattern history ways
//   REGION_TAG_WIDTH      16      bits     region tag (XOR fold)
//   PC_HASH_WIDTH         12      bits     PC hash
//   HISTORY_TAG_WIDTH         8       bits     PHT tag
//   KEY_COPIES        8       copies   S1 copies of the PHT key (T-6)
//   TAG_COPIES        4       copies   S1 copies of region tag + line
//   TRAIN_FIFO_DEPTH  4       records  training FIFO (power of two)
//   EVICT_FIFO_DEPTH    4       records  eviction FIFO (power of two)
//
// PORTS (default widths; b = lane):
//   clk, rst, pf_enable  in  1        clock, reset, on / off
//   train_valid          in  4        training record per lane
//   train_no_train       in  4        do not train
//   train_pc             in  4x64     PC
//   train_addr           in  4x64     byte address
//   evict_valid          in  4        a line left bank b
//   evict_line_addr      in  4x58     its line address
//   load_valid           out 1        S3: a trigger found a footprint
//   load_region          out 45       S3: its region number (flops)
//   load_trigger_line            out 5        S3: trigger line in the region
//   load_first_line           out 5        S3: first line to fetch
//   load_first_bank_onehot      out 4        S3: its bank, one-hot
//   load_second_line          out 5        S3: the line after the first
//   load_rest_mask            out 32       S3: the other lines to fetch
//   (S3 outputs: a 4-way select of flops, 2 levels)
//
// WORKED EXAMPLE (README section 10, PC hash X, lines {0, 3, 6}):
//   X line 0 region R1 -> trigger, FT; line 3 -> AT {0, 3}; line 6 -> AT
//   {0, 3, 6}; evict line 3 -> PHT[(X, 0)]: rest {3, 6}, first 3. Later X
//   line 0 region R2 at the pins in cycle t: S2 (t+1) hits the PHT (way
//   flops), S3 (t+2) load_first_line = 3 -> the expander's offer; rank sends
//   line R2:3 at the end of t+2, pf_req_valid is 1 in cycle t+3; line 6
//   (load_second_line) follows from the expander's slot.
//
// LOGIC LEVELS (T-9, estimates): S1 hash folds 5 + lane select 2 +
//   FIFO head 1 + take_evict 2:1 1 = 9 (the lane pick is valid AND-OR with
//   the registered before-masks of the rotation, 3, in parallel; the
//   training and the eviction side are built apart and take_evict, from
//   the record valids, picks last through kept 2:1 selects, one take_evict
//   copy per select group); S2 CAM 4 + per-case bypass 1 + any 3, then the
//   previous decision flops pick the case 2 + decide 2 = 12 to one
//   decision flop (the _none / _keep flops: CAM 4 + bypass 1 + one OR of
//   the hit vectors 4 + event_is_evict_q 2:1 1 = 10; the late decision flops pass
//   only the last 4); PHT compare 4 + set AND-OR 4 = 8 to a way-hit
//   flop; way data: set AND-OR 5; S3 way select 2; P write 2, read 5
//   (the promoted line's one-hot: each FT line is decoded from its
//   flops, then picked by filter_hit_q, so the decode is off the late path;
//   the trigger line is read for both entries, end and victim, and
//   decided_end_q picks after the masks);
//   W1 tag compare 4 or first / second line prefix 6 + select 2 + encode
//   2; W2 way pick 4 (l1d_pf3_sms_way_pick, 3 kept copies per set, each
//   driving one group of the data flops, rule T-6) + write 1.
//
// ASSUMPTIONS (V-9.2): A1 sizes powers of two, FT/AT >= 2. A2 one event
//   per cycle; the PHT is a hint: a lookup in the cycle of a PHT write
//   sees the old pattern. A3 a promote needs a different second line
//   (open SM-14). A4 FT / AT replacement without a free slot uses a ring
//   pointer (open SM-15). A5 a valid PHT tag is in at most one way of its
//   set (a write of a tag that is present goes to that way; checked under
//   L1D_DEBUG).
// DIFFERENCES FROM l1d_pf_sms (no function removed):
//   (the PHT write is one cycle later than in the first 3-cycle version:
//   a hint, A2)
//   D1 a PHT entry also keeps its trigger line; a lookup needs it to be
//      equal (the 9-stage version accepted an aliased entry of another
//      line and masked it with the event's line: fewer false patterns).
//   D2 the training / eviction FIFOs are bypassed when empty.
// ==========================================================================
`ifndef L1D_PF3_SMS_CORE_V
`define L1D_PF3_SMS_CORE_V
`default_nettype none

module l1d_pf3_sms_core #(
    // ---- parameters first, each with its default (V-7.10) ----
    parameter BANKS               = 4,    // default 4 lanes
    parameter PC_WIDTH             = 64,   // default 64 bits: PC
    parameter ADDR_WIDTH           = 64,   // default 64 bits: cache address
    parameter PHYSICAL_ADDR_WIDTH             = 56,   // default 56 bits: physical address
    parameter LINE_BYTES       = 64,   // default 64 bytes: line
    parameter LINE_ADDR_WIDTH           = 58,   // default 58 bits: cache line addr
    parameter REGION_BYTES     = 2048, // default 2048 bytes: region
    parameter FILTER_TABLE_ENTRIES       = 16,   // default 16: filter table
    parameter ACCUMULATION_TABLE_ENTRIES       = 32,   // default 32: accumulation table
    parameter HISTORY_SETS         = 32,   // default 32: PHT sets
    parameter HISTORY_WAYS         = 4,    // default 4: PHT ways
    parameter REGION_TAG_WIDTH     = 16,   // default 16 bits: region tag
    parameter PC_HASH_WIDTH        = 12,   // default 12 bits: PC hash
    parameter HISTORY_TAG_WIDTH        = 8,    // default 8 bits: PHT tag
    parameter TRAIN_FIFO_DEPTH = 4,    // default 4: training FIFO
    parameter EVICT_FIFO_DEPTH   = 4,    // default 4: eviction FIFO
    parameter KEY_COPIES       = 8,    // default 8: PHT key copies
    parameter TAG_COPIES       = 4     // default 4: region tag copies
) (
    // ---- clock and reset ----
    input  wire                      clk,             // clock
    input  wire                      rst,             // sync reset, high
    input  wire                      pf_enable,       // 1 = on
    // ---- training records and eviction events ----
    input  wire [BANKS-1:0]             train_valid,     // 4
    input  wire [BANKS-1:0]             train_no_train,  // 4
    input  wire [BANKS*PC_WIDTH-1:0]        train_pc,        // 4 x 64
    input  wire [BANKS*ADDR_WIDTH-1:0]      train_addr,      // 4 x 64
    input  wire [BANKS-1:0]             evict_valid,     // 4
    input  wire [BANKS*LINE_ADDR_WIDTH-1:0]      evict_line_addr, // 4 x 58
    // ---- to the expander (S3, from flops) ----
    output wire                      load_valid,      // footprint found
    output wire [PHYSICAL_ADDR_WIDTH-$clog2(LINE_BYTES)-$clog2(REGION_BYTES/LINE_BYTES)-1:0]
                                     load_region,     // 45 bits
    output wire [$clog2(REGION_BYTES/LINE_BYTES)-1:0] load_trigger_line,  // 5 bits
    output wire [$clog2(REGION_BYTES/LINE_BYTES)-1:0] load_first_line, // 5 bits
    output wire [BANKS-1:0]             load_first_bank_onehot, // 4: one-hot
    output wire [$clog2(REGION_BYTES/LINE_BYTES)-1:0] load_second_line, // 5 bits
    output wire [(REGION_BYTES/LINE_BYTES)-1:0] load_rest_mask // 32 bits
);

    // ---- local constants (value at the default) ----
    localparam OFFSET_WIDTH     = $clog2(LINE_BYTES);               // 6 bits
    localparam PHYSICAL_LINE_WIDTH      = PHYSICAL_ADDR_WIDTH - OFFSET_WIDTH;                  // 50 bits
    localparam LINE_IN_REGION_WIDTH        = $clog2(REGION_BYTES / LINE_BYTES);// 5 bits
    localparam REGION_NUMBER_WIDTH = PHYSICAL_LINE_WIDTH - LINE_IN_REGION_WIDTH;                  // 45 bits
    localparam FOOTPRINT_WIDTH    = (1 << LINE_IN_REGION_WIDTH);                     // 32 bits
    localparam HISTORY_KEY_WIDTH        = PC_HASH_WIDTH + LINE_IN_REGION_WIDTH;                // 17 bits
    localparam HISTORY_SET_WIDTH        = $clog2(HISTORY_SETS);                 // 5 bits
    localparam WAY_WIDTH        = $clog2(HISTORY_WAYS);                 // 2 bits
    localparam FILTER_IDX_WIDTH     = $clog2(FILTER_TABLE_ENTRIES);               // 4 bits
    localparam ACCUMULATION_IDX_WIDTH     = $clog2(ACCUMULATION_TABLE_ENTRIES);               // 5 bits
    localparam HISTORY_ENTRIES    = HISTORY_SETS * HISTORY_WAYS;              // 128
    localparam PORT_IDX_WIDTH       = $clog2(BANKS);                       // 2 bits
    localparam BANK_WIDTH       = $clog2(BANKS);                       // 2 bits
    // a training record in the FIFO: {region, line, tag, set, ptag}
    localparam TRAIN_RECORD_WIDTH = REGION_NUMBER_WIDTH + LINE_IN_REGION_WIDTH + REGION_TAG_WIDTH + HISTORY_SET_WIDTH
                        + HISTORY_TAG_WIDTH;                            // 79 bits
    // an eviction event in the FIFO: {region, line, tag}
    localparam EVICT_RECORD_WIDTH = REGION_NUMBER_WIDTH + LINE_IN_REGION_WIDTH + REGION_TAG_WIDTH;    // 66 bits
    localparam ENTRIES_PER_KEY_COPY      = HISTORY_ENTRIES / KEY_COPIES;           // 16 entries
    localparam KEY_COPY_WIDTH       = HISTORY_TAG_WIDTH + LINE_IN_REGION_WIDTH + HISTORY_SET_WIDTH;        // 18 bits
    localparam TAG_COPY_WIDTH       = REGION_TAG_WIDTH + LINE_IN_REGION_WIDTH;             // 21 bits
    localparam FILTER_PER_TAG_COPY       = FILTER_TABLE_ENTRIES / TAG_COPIES;          // 4 entries
    localparam ACCUMULATION_PER_TAG_COPY       = ACCUMULATION_TABLE_ENTRIES / TAG_COPIES;          // 8 entries
    localparam LINE_ONEHOT_COPIES   = TAG_COPIES;                       // 4 copies
    localparam EVENT_SIDE_WIDTH        = REGION_NUMBER_WIDTH + LINE_IN_REGION_WIDTH + REGION_TAG_WIDTH
                              + FOOTPRINT_WIDTH;                      // 98 bits
    localparam WAY_PICK_COPIES    = 3;      // way pick copies per PHT set: tag
                                      //   and small fields / pattern low
                                      //   half / pattern high half
    localparam FOOTPRINT_HALF     = FOOTPRINT_WIDTH / 2;                    // 16 bits
    localparam TAKE_EVICT_COPIES         = 4;      // copies of take_evict: 3 select groups
                                      //   (region / line + tag / one-hot)
                                      //   and 1 for the FIFO controls

    // ---- S1: lanes ----
    reg  [BANKS*REGION_TAG_WIDTH-1:0] lane_region_tag;   // 4 x 16: region tag
    reg  [BANKS*HISTORY_SET_WIDTH-1:0]      lane_history_set;      // 4 x 5: PHT set
    reg  [BANKS*HISTORY_TAG_WIDTH-1:0]  lane_history_tag;     // 4 x 8: PHT tag
    reg  [BANKS*REGION_TAG_WIDTH-1:0] evict_region_tag;    // 4 x 16: eviction region tag
    reg  [HISTORY_KEY_WIDTH-1:0]         lane_history_key;      // scratch: {PC hash, line}
    reg  [PC_HASH_WIDTH-1:0]     lane_pc_hash;       // scratch
    reg  [REGION_NUMBER_WIDTH-1:0]  region_to_fold;    // scratch
    wire [BANKS-1:0]            train_ok;         // 4: lane may train
    wire [BANKS-1:0]            evict_ok;         // 4: bank has an eviction
    reg  [BANKS-1:0]            train_pick_onehot;       // 4: picked lane, one-hot
    reg  [BANKS-1:0]            evict_pick_onehot;       // 4: picked eviction, one-hot
    // per lane, the lanes before it in the rotated order (flops, made one
    // cycle ahead from the next rotation): the pick is then one AND-OR
    reg  [BANKS*BANKS-1:0]         train_before_mask_q;   // 4 x 4: lane i at [i*BANKS +: BANKS]
    reg  [BANKS*BANKS-1:0]         evict_before_mask_q;   // 4 x 4
    reg  [BANKS*BANKS-1:0]         train_before_mask_next;  // 4 x 4: next value
    reg  [BANKS*BANKS-1:0]         evict_before_mask_next;  // 4 x 4: next value
    reg  [BANKS*BANKS-1:0]         reset_before_mask;    // 4 x 4: masks at reset (lane 0
                                            //   first; constant)
    reg  [BANKS-1:0]            train_rotation_next;  // 4: next rotation, one-hot
    reg  [BANKS-1:0]            evict_rotation_next;    // 4: next rotation, one-hot
    reg  [PORT_IDX_WIDTH-1:0]        lane_position;      // scratch: lane's place in order
    reg  [PORT_IDX_WIDTH-1:0]        other_position;     // scratch: other lane's place
    reg  [TRAIN_RECORD_WIDTH-1:0]        train_record;       // the picked training record
    reg  [EVICT_RECORD_WIDTH-1:0]        evict_record;       // the picked eviction event
    wire                     train_fresh;      // a training record now
    wire                     evict_fresh;      // an eviction event now
    reg  [BANKS-1:0]            train_rotation_onehot_q;  // 4: first lane tried, one-hot
    reg  [BANKS-1:0]            evict_rotation_onehot_q;    // 4: first bank tried, one-hot
    reg  [BANKS*FOOTPRINT_WIDTH-1:0]  lane_line_onehot;      // 4 x 32: training line, one-hot
    reg  [BANKS*FOOTPRINT_WIDTH-1:0]  evict_line_onehot;       // 4 x 32: eviction line, one-hot

    // ---- S1: FIFOs and event select ----
    wire                     train_fifo_vld;        // training FIFO has a record
    wire [TRAIN_RECORD_WIDTH-1:0]        train_fifo_head;       // its head
    wire                     evict_fifo_vld;        // eviction FIFO has a record
    wire [EVICT_RECORD_WIDTH-1:0]        evict_fifo_head;       // its head
    wire                     train_waiting;      // a training record waits
    wire                     evict_waiting;      // an eviction event waits
    wire                     take_evict;      // the core takes an eviction
    wire                     take_train;       // the core takes a record
    wire                     train_fifo_push;       // fresh record into the FIFO
    wire                     evict_fifo_push;       // fresh event into the FIFO
    wire                     train_fifo_pop;        // FIFO head taken
    wire                     evict_fifo_pop;        // FIFO head taken
    wire [FOOTPRINT_WIDTH-1:0]     train_fifo_line_onehot;        // 32: FIFO head line, one-hot
    wire [FOOTPRINT_WIDTH-1:0]     evict_fifo_line_onehot;        // 32: FIFO head line, one-hot
    reg  [EVENT_SIDE_WIDTH-1:0]         train_side;       // 98: {region, line, rtag,
                                            //   line one-hot} if a record
                                            //   is taken
    reg  [EVENT_SIDE_WIDTH-1:0]         evict_side;       // 98: the same if an eviction
                                            //   is taken
    wire [EVENT_SIDE_WIDTH-1:0]         taken_side;       // 98: the taken one
    wire [TAKE_EVICT_COPIES-1:0]          train_fresh_copies;   // 4: copies of |train_ok
    wire [TAKE_EVICT_COPIES-1:0]          evict_fresh_copies;   // 4: copies of |evict_ok
    wire [TAKE_EVICT_COPIES-1:0]          take_evict_copies;   // 4: copies of take_evict (one
                                            //   per select group)
    reg  [HISTORY_SET_WIDTH-1:0]         history_set_pick;      // 5
    reg  [HISTORY_TAG_WIDTH-1:0]     history_tag_pick;     // 8
    reg                      prefer_evict_q;  // alternate when both wait

    // ---- S1 -> S2 registers ----
    reg                      event_vld_q;        // event valid
    reg                      event_is_evict_q;        // is an eviction
    reg  [REGION_NUMBER_WIDTH-1:0]  event_region_q;     // 45 bits
    reg  [LINE_IN_REGION_WIDTH-1:0]         event_line_q;       // 5 bits
    reg  [REGION_TAG_WIDTH-1:0]  event_region_tag_q;       // 16 bits
    reg  [HISTORY_SET_WIDTH-1:0]         event_history_set_q;        // 5 bits
    reg  [HISTORY_TAG_WIDTH-1:0]     event_history_tag_q;       // 8 bits
    wire [REGION_NUMBER_WIDTH-1:0]  taken_region;     // 45: next S1 value
    wire [LINE_IN_REGION_WIDTH-1:0]         taken_line;       // 5
    wire [REGION_TAG_WIDTH-1:0]  taken_region_tag;       // 16
    wire [HISTORY_SET_WIDTH-1:0]         taken_history_set;        // 5
    wire [HISTORY_TAG_WIDTH-1:0]     taken_history_tag;       // 8
    wire [FOOTPRINT_WIDTH-1:0]     taken_line_onehot;    // 32: next line, one-hot
    // copies (T-6): PHT key {ptag, line, set}, {region tag, line}, line
    wire [KEY_COPIES*KEY_COPY_WIDTH-1:0]    key_copy_word; // 8 x 18
    wire [TAG_COPIES*TAG_COPY_WIDTH-1:0]    tag_copy_word; // 4 x 21
    wire [LINE_ONEHOT_COPIES*FOOTPRINT_WIDTH-1:0] line_onehot_copies;   // 4 x 32

    // ---- tables ----
    reg  [FILTER_TABLE_ENTRIES-1:0]               filter_vld;   // 16
    reg  [FILTER_TABLE_ENTRIES*REGION_TAG_WIDTH-1:0]  filter_region_tag;   // 16 x 16
    reg  [FILTER_TABLE_ENTRIES*LINE_IN_REGION_WIDTH-1:0]         filter_trigger_line;  // 16 x 5: trigger line
    reg  [FILTER_TABLE_ENTRIES*HISTORY_SET_WIDTH-1:0]         filter_history_set;  // 16 x 5: PHT set
    reg  [FILTER_TABLE_ENTRIES*HISTORY_TAG_WIDTH-1:0]     filter_history_tag;  // 16 x 8: PHT tag
    reg  [FILTER_IDX_WIDTH-1:0]                 filter_ring_ptr;  // 4: replace pointer
    reg  [ACCUMULATION_TABLE_ENTRIES-1:0]               accumulation_vld;   // 32
    reg  [ACCUMULATION_TABLE_ENTRIES*REGION_TAG_WIDTH-1:0]  accumulation_region_tag;   // 32 x 16
    reg  [ACCUMULATION_TABLE_ENTRIES*LINE_IN_REGION_WIDTH-1:0]         accumulation_trigger_line;  // 32 x 5
    reg  [ACCUMULATION_TABLE_ENTRIES*HISTORY_SET_WIDTH-1:0]         accumulation_history_set;  // 32 x 5
    reg  [ACCUMULATION_TABLE_ENTRIES*HISTORY_TAG_WIDTH-1:0]     accumulation_history_tag;  // 32 x 8
    reg  [ACCUMULATION_TABLE_ENTRIES*FOOTPRINT_WIDTH-1:0]     accumulation_footprint;   // 32 x 32: footprint
    reg  [ACCUMULATION_IDX_WIDTH-1:0]                 accumulation_ring_ptr;  // 5: replace pointer
    reg  [HISTORY_ENTRIES-1:0]                history_vld;  // 128
    reg  [HISTORY_ENTRIES*HISTORY_TAG_WIDTH-1:0]      history_tag;  // 128 x 8
    reg  [HISTORY_ENTRIES*LINE_IN_REGION_WIDTH-1:0]          history_trigger_line; // 128 x 5: trigger line
    reg  [HISTORY_ENTRIES*FOOTPRINT_WIDTH-1:0]      history_rest_mask; // 128 x 32: other lines
    reg  [HISTORY_ENTRIES*LINE_IN_REGION_WIDTH-1:0]          history_first_line;// 128 x 5: first line
    reg  [HISTORY_ENTRIES*LINE_IN_REGION_WIDTH-1:0]          history_second_line;// 128 x 5: line after it
    reg  [HISTORY_ENTRIES*BANKS-1:0]             history_first_bank;// 128 x 4: its bank
    reg  [HISTORY_ENTRIES-1:0]                history_has_lines;   // 128: lines to fetch
    reg  [HISTORY_SETS*WAY_WIDTH-1:0]           history_ring_way;  // 32 x 2: ring way

    // ---- P: the write decided by the event before (flops) ----
    reg                      decided_trigger_q;       // trigger (FT set, PHT lookup)
    // the S3 offer valid from its own two flops (decided_trigger_q carries the FT /
    // AT decision fanout; the offer goes on to the rank, rule T-6)
    reg                      decided_trigger_load_q;    // trigger: copy for load_valid
    reg                      way_any_hit_q;     // a PHT way of the set matched
    reg                      decided_promote_q;       // promote FT -> AT
    reg                      decided_discard_q;       // FT note dropped
    reg                      decided_end_q;        // generation ended
    reg                      decided_tick_q;       // AT box ticked
    reg                      decided_filter_clear_q;       // FT entry cleared (promote
                                            //   or discard)
    reg                      decided_filter_none_q;    // no FT write
    reg                      decided_accumulation_keep_q;    // no AT set / clear
    reg                      decided_accumulation_none_q;    // no AT write at all
    reg  [FILTER_TABLE_ENTRIES-1:0]    filter_hit_q;      // 16: FT hit of that event
    reg  [FILTER_TABLE_ENTRIES-1:0]    filter_victim_q;      // 16: FT victim
    reg  [ACCUMULATION_TABLE_ENTRIES-1:0]    accumulation_hit_q;      // 32: AT hit
    reg  [ACCUMULATION_TABLE_ENTRIES-1:0]    accumulation_victim_q;      // 32: AT victim
    reg  [REGION_TAG_WIDTH-1:0]  prev_region_tag_q;        // 16: its region tag
    reg  [LINE_IN_REGION_WIDTH-1:0]         prev_line_q;        // 5: its line
    reg  [HISTORY_SET_WIDTH-1:0]         prev_history_set_q;         // 5: its PHT set
    reg  [HISTORY_TAG_WIDTH-1:0]     prev_history_tag_q;        // 8: its PHT tag
    reg  [FOOTPRINT_WIDTH-1:0]     prev_line_onehot_q;     // 32: its line, one-hot
    wire [FILTER_TABLE_ENTRIES-1:0]    filter_set_now;      // 16: FT entry set now
    wire [FILTER_TABLE_ENTRIES-1:0]    filter_clear_now;      // 16: FT entry cleared now
    wire [ACCUMULATION_TABLE_ENTRIES-1:0]    accumulation_set_now;      // 32: AT entry set now
    wire [ACCUMULATION_TABLE_ENTRIES-1:0]    accumulation_clear_now;      // 32: AT entry cleared now
    wire [ACCUMULATION_TABLE_ENTRIES-1:0]    accumulation_tick_now;     // 32: AT box ticked now
    reg  [LINE_IN_REGION_WIDTH-1:0]         promote_line;       // 5: FT read for the promote
    reg  [HISTORY_SET_WIDTH-1:0]         promote_history_set;       // 5
    reg  [HISTORY_TAG_WIDTH-1:0]     promote_history_tag;       // 8
    reg  [FOOTPRINT_WIDTH-1:0]     promote_line_onehot;    // 32: promoted line, one-hot
                                            //   (each FT line decoded from
                                            //   its flops, then picked)
    reg  [ACCUMULATION_TABLE_ENTRIES-1:0]    write_source_sel;      // 32: AT entry read for the PHT
    reg                      write_source_vld;      // that entry holds a pattern
    reg  [LINE_IN_REGION_WIDTH-1:0]         write_source_line;     // 5
    reg  [HISTORY_SET_WIDTH-1:0]         write_source_set;     // 5
    reg  [HISTORY_TAG_WIDTH-1:0]     write_source_tag;     // 8
    reg  [FOOTPRINT_WIDTH-1:0]     write_source_footprint;      // 32
    reg  [FOOTPRINT_WIDTH-1:0]     write_source_line_onehot;  // 32: its trigger line, one-hot
    reg  [FOOTPRINT_WIDTH-1:0]     write_source_above;     // 32: lines above the trigger
    reg  [LINE_IN_REGION_WIDTH-1:0]         read_bit_number;  // scratch: P mask bit
    reg  [LINE_IN_REGION_WIDTH-1:0]         end_entry_line;    // 5: line of the AT hit (end)
    reg  [LINE_IN_REGION_WIDTH-1:0]         victim_entry_line;    // 5: line of the AT victim

    // ---- S2 ----
    wire                     same_region_tag;     // region tag == E-1's
    wire                     same_line;     // line == E-1's
    wire                     same_promote_line;   // line == the promoted line
    wire [FILTER_TABLE_ENTRIES-1:0]    filter_vld_after;      // 16: FT valid after P
    wire [ACCUMULATION_TABLE_ENTRIES-1:0]    accumulation_vld_after;      // 32: AT valid after P
    // the CAM is built for every kind of pending write (from flops), and
    // the decision flops of the event before pick the result last (T-9):
    //   FT: _t = after a trigger (set), _c = after a clear, _o = no write
    //   AT: _p = after a promote (set), _e = after an end (clear),
    //       _k = after a tick, _o = no write
    reg  [FILTER_TABLE_ENTRIES-1:0]    filter_hit_raw;        // 16: table hit, no bypass
    reg  [FILTER_TABLE_ENTRIES-1:0]    filter_same_line_raw;    // 16: table line == line
    reg  [FILTER_TABLE_ENTRIES-1:0]    filter_hit_if_trigger;      // 16: hit after a trigger
    reg  [FILTER_TABLE_ENTRIES-1:0]    filter_same_line_if_trigger;      // 16: line == after a trigger
    reg  [FILTER_TABLE_ENTRIES-1:0]    filter_hit_if_clear;      // 16: hit after a clear
    reg  [ACCUMULATION_TABLE_ENTRIES-1:0]    accumulation_hit_raw;        // 32: table hit, no bypass
    reg  [ACCUMULATION_TABLE_ENTRIES-1:0]    accumulation_has_line_raw;    // 32: table pattern has line
    reg  [ACCUMULATION_TABLE_ENTRIES-1:0]    accumulation_hit_if_promote;      // 32: hit after a promote
    reg  [ACCUMULATION_TABLE_ENTRIES-1:0]    accumulation_has_if_promote;      // 32: has line after a promote
    reg  [ACCUMULATION_TABLE_ENTRIES-1:0]    accumulation_hit_if_end;      // 32: hit after an end
    reg  [ACCUMULATION_TABLE_ENTRIES-1:0]    accumulation_has_if_tick;      // 32: has line after a tick
    wire [FILTER_TABLE_ENTRIES-1:0]    filter_hit;        // 16: the FT hit (picked)
    wire [ACCUMULATION_TABLE_ENTRIES-1:0]    accumulation_hit;        // 32: the AT hit (picked)
    wire                     any_filter_hit;        // region in the FT
    wire                     any_accumulation_hit;        // region in the AT
    wire                     filter_same_line;  // FT hit entry has this line
    wire                     accumulation_has_line;     // AT hit entry has this line
    reg  [FILTER_TABLE_ENTRIES-1:0]    filter_victim;        // 16: FT victim
    reg  [ACCUMULATION_TABLE_ENTRIES-1:0]    accumulation_victim;        // 32: AT victim
    wire [FILTER_TABLE_ENTRIES-1:0]    filter_free_onehot;   // 16: first free FT slot
    wire [ACCUMULATION_TABLE_ENTRIES-1:0]    accumulation_free_onehot;   // 32: first free AT slot
    wire                     filter_free_seen;  // a free FT slot exists
    wire                     accumulation_free_seen;  // a free AT slot exists
    // the free-slot search for every kind of pending write
    wire [FILTER_TABLE_ENTRIES-1:0]    filter_free_if_trigger;     // 16: first free, trigger
    wire [FILTER_TABLE_ENTRIES-1:0]    filter_free_if_clear;     // 16: first free, clear
    wire [FILTER_TABLE_ENTRIES-1:0]    filter_free_if_none;     // 16: first free, no write
    wire                     filter_seen_if_trigger;     // a free FT slot, trigger
    wire                     filter_seen_if_clear;     // a free FT slot, clear
    wire                     filter_seen_if_none;     // a free FT slot, no write
    wire [ACCUMULATION_TABLE_ENTRIES-1:0]    accumulation_free_if_promote;     // 32: first free, promote
    wire [ACCUMULATION_TABLE_ENTRIES-1:0]    accumulation_free_if_end;     // 32: first free, end
    wire [ACCUMULATION_TABLE_ENTRIES-1:0]    accumulation_free_if_none;     // 32: first free, no set/clear
    wire                     accumulation_seen_if_promote;     // a free AT slot, promote
    wire                     accumulation_seen_if_end;     // a free AT slot, end
    wire                     accumulation_seen_if_none;     // a free AT slot, no set/clear
    wire                     do_promote;    // FT -> AT
    wire                     do_trigger;    // new region
    wire                     do_end_generation;    // file the footprint
    wire                     do_filter_discard; // drop the FT note
    wire [FILTER_TABLE_ENTRIES-1:0]    filter_same_line_mask;     // 16: FT hit on the same line
    wire                     accumulation_or_same_line;    // AT hit or FT same-line hit
    wire                     end_none;      // eviction: no footprint end
    wire                     decided_filter_none_next;   // next decided_filter_none_q
    wire                     decided_accumulation_keep_next;   // next decided_accumulation_keep_q
    wire                     decided_accumulation_none_next;   // next decided_accumulation_none_q
    wire                     decided_tick_next;      // next decided_tick_q
    reg  [HISTORY_SETS-1:0]      event_set_onehot;      // 32: the event's set
    reg  [HISTORY_ENTRIES-1:0]     history_match;     // 128: entry matches the key
    reg  [HISTORY_WAYS-1:0]      way_hit;       // 4: per way, the set matches
    reg  [HISTORY_WAYS*LINE_IN_REGION_WIDTH-1:0] way_first_line;    // 4 x 5: per way read
    reg  [HISTORY_WAYS*LINE_IN_REGION_WIDTH-1:0] way_second_line;   // 4 x 5
    reg  [HISTORY_WAYS*BANKS-1:0]   way_first_bank;     // 4 x 4
    reg  [HISTORY_WAYS*FOOTPRINT_WIDTH-1:0] way_rest_mask; // 4 x 32

    // ---- S2 -> S3 registers (lookup) ----
    reg  [HISTORY_WAYS-1:0]      way_hit_q;     // 4
    reg  [HISTORY_WAYS*LINE_IN_REGION_WIDTH-1:0] way_first_line_q;  // 4 x 5
    reg  [HISTORY_WAYS*LINE_IN_REGION_WIDTH-1:0] way_second_line_q; // 4 x 5
    reg  [HISTORY_WAYS*BANKS-1:0]   way_first_bank_q;   // 4 x 4
    reg  [HISTORY_WAYS*FOOTPRINT_WIDTH-1:0] way_rest_mask_q; // 4 x 32
    reg  [REGION_NUMBER_WIDTH-1:0]  trigger_region_q;     // 45
    reg  [LINE_IN_REGION_WIDTH-1:0]         trigger_line_q;       // 5
    reg  [LINE_IN_REGION_WIDTH-1:0]         s3_first_line;      // 5: S3 way select
    reg  [LINE_IN_REGION_WIDTH-1:0]         s3_second_line;     // 5
    reg  [BANKS-1:0]            s3_first_bank;      // 4
    reg  [FOOTPRINT_WIDTH-1:0]     s3_rest_mask;       // 32

    // ---- W1: PHT write, first stage (way match, first line) ----
    reg                      write_vld_q;         // a write is waiting (W1)
    reg  [HISTORY_SET_WIDTH-1:0]         write_set_q;         // 5
    reg  [HISTORY_TAG_WIDTH-1:0]     write_tag_q;        // 8
    reg  [LINE_IN_REGION_WIDTH-1:0]         write_line_q;        // 5: trigger line
    reg  [FOOTPRINT_WIDTH-1:0]     write_footprint_q;         // 32: footprint
    reg  [HISTORY_SETS-1:0]      write_set_onehot;       // 32: W1 set, one-hot
    reg  [HISTORY_ENTRIES-1:0]     write_tag_match;      // 128: entry holds the same tag
    reg  [FOOTPRINT_WIDTH-1:0]     write_line_onehot_q;     // 32: trigger line, one-hot (P)
    reg  [FOOTPRINT_WIDTH-1:0]     write_above_q;        // 32: lines above it (P flops)
    reg  [FOOTPRINT_WIDTH-1:0]     write_lines;         // 32: footprint without trigger
    reg  [FOOTPRINT_WIDTH-1:0]     write_lines_above;       // 32: footprint above trigger
    wire [FOOTPRINT_WIDTH-1:0]     write_lowest_above;   // 32: lowest bit of write_lines_above
    wire [FOOTPRINT_WIDTH-1:0]     write_second_above;  // 32: second lowest of write_lines_above
    wire [FOOTPRINT_WIDTH-1:0]     write_lines_below;       // 32: footprint below trigger
    wire [FOOTPRINT_WIDTH-1:0]     write_lowest_below;   // 32: lowest bit of write_lines_below
    wire [FOOTPRINT_WIDTH-1:0]     write_second_below;  // 32: second lowest of write_lines_below
    reg  [FOOTPRINT_WIDTH-1:0]     write_second_onehot;   // 32: second line, one-hot
    reg  [FOOTPRINT_WIDTH-1:0]     write_first_onehot;    // 32: the first line, one-hot
    wire                     write_any_above;      // write_lines_above has a line
    wire                     write_two_above;       // write_lines_above has two lines
    wire                     write_any_below;      // write_lines_below has a line
    reg  [LINE_IN_REGION_WIDTH-1:0]         first_bit_number; // scratch: W2 encode bit
    reg  [BANK_WIDTH-1:0]        first_bank_idx;   // scratch: W2 bank of a line
    reg  [LINE_IN_REGION_WIDTH-1:0]         second_bit_number; // scratch: W2 second encode bit
    // ---- W2: PHT write, second stage (way pick, second line, write) ----
    reg                      commit_vld_q;         // a write in W2
    reg  [HISTORY_SETS-1:0]      commit_set_go_q;      // 32: set written now (W1
                                            //   valid AND set, registered)
    reg  [HISTORY_TAG_WIDTH-1:0]     commit_tag_q;        // 8
    reg  [LINE_IN_REGION_WIDTH-1:0]         commit_line_q;        // 5
    reg  [FOOTPRINT_WIDTH-1:0]     commit_rest_mask_q;        // 32: footprint without trigger
                                            //     and first line
    reg  [FOOTPRINT_WIDTH-1:0]     commit_first_onehot_q;    // 32: first line, one-hot (W1)
    reg  [FOOTPRINT_WIDTH-1:0]     commit_second_onehot_q;   // 32: second line, one-hot (W1)
    reg  [LINE_IN_REGION_WIDTH-1:0]         commit_first_line;       // 5: encoded in W2
    reg  [BANKS-1:0]            commit_first_bank;       // 4: its bank (W2)
    reg                      commit_has_lines_q;          // a line besides the trigger
    reg  [HISTORY_ENTRIES-1:0]     commit_tag_match_q;      // 128: same tag (from W1)
    wire [WAY_PICK_COPIES*HISTORY_ENTRIES-1:0] commit_write_copies; // 3 x 128: entry written
                                            //   now, one copy per flop group
    wire [HISTORY_ENTRIES-1:0]     commit_write;       // 128: copy 0 (valid, tag,
                                            //   lines, bank, forwarding)
    wire [HISTORY_SETS-1:0]      commit_ring_advance;         // 32: ring pointer moves
    reg  [LINE_IN_REGION_WIDTH-1:0]         commit_second_line;      // 5: second line (W2)

    // ======================================================================
    // S1: hashes per lane (XOR folds, as l1d_pf_sms_front / _core)
    // ======================================================================
    always @* begin : hash_proc
        integer lane_idx; // walks the lanes
        integer bit_idx; // walks the fold bits
        lane_region_tag = {(BANKS*REGION_TAG_WIDTH){1'b0}};
        lane_history_set  = {(BANKS*HISTORY_SET_WIDTH){1'b0}};
        lane_history_tag = {(BANKS*HISTORY_TAG_WIDTH){1'b0}};
        evict_region_tag  = {(BANKS*REGION_TAG_WIDTH){1'b0}};
        for (lane_idx = 0; lane_idx < BANKS; lane_idx = lane_idx + 1) begin
            // PC hash: PC folded to PC_HASH_WIDTH
            lane_pc_hash = {PC_HASH_WIDTH{1'b0}};
            for (bit_idx = 0; bit_idx < PC_WIDTH; bit_idx = bit_idx + 1) begin
                lane_pc_hash[bit_idx % PC_HASH_WIDTH] = lane_pc_hash[bit_idx % PC_HASH_WIDTH]
                    ^ train_pc[lane_idx*PC_WIDTH + bit_idx];
            end // for bit_idx
            // region tag: region number folded to REGION_TAG_WIDTH
            region_to_fold = train_addr[lane_idx*ADDR_WIDTH + OFFSET_WIDTH + LINE_IN_REGION_WIDTH +: REGION_NUMBER_WIDTH];
            for (bit_idx = 0; bit_idx < REGION_NUMBER_WIDTH; bit_idx = bit_idx + 1) begin
                lane_region_tag[lane_idx*REGION_TAG_WIDTH + (bit_idx % REGION_TAG_WIDTH)] =
                    lane_region_tag[lane_idx*REGION_TAG_WIDTH + (bit_idx % REGION_TAG_WIDTH)]
                    ^ region_to_fold[bit_idx];
            end // for bit_idx
            // PHT set and tag: the key {PC hash, line} folded
            lane_history_key = {lane_pc_hash, train_addr[lane_idx*ADDR_WIDTH + OFFSET_WIDTH +: LINE_IN_REGION_WIDTH]};
            for (bit_idx = 0; bit_idx < HISTORY_KEY_WIDTH; bit_idx = bit_idx + 1) begin
                lane_history_set[lane_idx*HISTORY_SET_WIDTH + (bit_idx % HISTORY_SET_WIDTH)] =
                    lane_history_set[lane_idx*HISTORY_SET_WIDTH + (bit_idx % HISTORY_SET_WIDTH)]
                    ^ lane_history_key[bit_idx];
                // shifted by 3 so the tag is not a copy of the set bits
                lane_history_tag[lane_idx*HISTORY_TAG_WIDTH + ((bit_idx + 3) % HISTORY_TAG_WIDTH)] =
                    lane_history_tag[lane_idx*HISTORY_TAG_WIDTH + ((bit_idx + 3) % HISTORY_TAG_WIDTH)]
                    ^ lane_history_key[bit_idx];
            end // for bit_idx
            // eviction region tag
            region_to_fold = evict_line_addr[lane_idx*LINE_ADDR_WIDTH + LINE_IN_REGION_WIDTH +: REGION_NUMBER_WIDTH];
            for (bit_idx = 0; bit_idx < REGION_NUMBER_WIDTH; bit_idx = bit_idx + 1) begin
                evict_region_tag[lane_idx*REGION_TAG_WIDTH + (bit_idx % REGION_TAG_WIDTH)] =
                    evict_region_tag[lane_idx*REGION_TAG_WIDTH + (bit_idx % REGION_TAG_WIDTH)]
                    ^ region_to_fold[bit_idx];
            end // for bit_idx
        end // for lane_idx
    end // always hash_proc

    // ======================================================================
    // S1: pick one record and one event (first valid from a rotating lane)
    // ======================================================================
    // the pick and the picked data do not wait for pf_enable (a fanout-
    // heavy unit pin); pf_enable gates only "a fresh record" (push, take,
    // event_vld_q), so with it off nothing picked is kept (rule T-6)
    assign train_ok    = train_valid & ~train_no_train;
    assign evict_ok    = evict_valid;
    assign train_fresh = (|train_ok) & pf_enable;
    assign evict_fresh = (|evict_ok) & pf_enable;

    always @* begin : lane_pick_proc
        integer lane_idx;  // the lane decided
        // lane i is picked when it is valid and no lane before it in the
        // rotated order is (before-masks are flops: one AND-OR, T-9)
        for (lane_idx = 0; lane_idx < BANKS; lane_idx = lane_idx + 1) begin
            train_pick_onehot[lane_idx] = train_ok[lane_idx]
                & ~(|(train_ok & train_before_mask_q[lane_idx*BANKS +: BANKS]));
            evict_pick_onehot[lane_idx] = evict_ok[lane_idx]
                & ~(|(evict_ok & evict_before_mask_q[lane_idx*BANKS +: BANKS]));
        end // for lane_idx
        // the picked records (FIFO data) and the lines as one-hots (decoded
        // before the select, off the select path)
        train_record = {TRAIN_RECORD_WIDTH{1'b0}};
        evict_record = {EVICT_RECORD_WIDTH{1'b0}};
        for (lane_idx = 0; lane_idx < BANKS; lane_idx = lane_idx + 1) begin
            lane_line_onehot[lane_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH] =
                {{(FOOTPRINT_WIDTH-1){1'b0}}, 1'b1}
                << train_addr[lane_idx*ADDR_WIDTH + OFFSET_WIDTH +: LINE_IN_REGION_WIDTH];
            evict_line_onehot[lane_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH] =
                {{(FOOTPRINT_WIDTH-1){1'b0}}, 1'b1}
                << evict_line_addr[lane_idx*LINE_ADDR_WIDTH +: LINE_IN_REGION_WIDTH];
            train_record = train_record | ({TRAIN_RECORD_WIDTH{train_pick_onehot[lane_idx]}} & {
                train_addr[lane_idx*ADDR_WIDTH + OFFSET_WIDTH + LINE_IN_REGION_WIDTH +: REGION_NUMBER_WIDTH],
                train_addr[lane_idx*ADDR_WIDTH + OFFSET_WIDTH +: LINE_IN_REGION_WIDTH],
                lane_region_tag[lane_idx*REGION_TAG_WIDTH +: REGION_TAG_WIDTH],
                lane_history_set[lane_idx*HISTORY_SET_WIDTH +: HISTORY_SET_WIDTH],
                lane_history_tag[lane_idx*HISTORY_TAG_WIDTH +: HISTORY_TAG_WIDTH]});
            evict_record = evict_record | ({EVICT_RECORD_WIDTH{evict_pick_onehot[lane_idx]}} & {
                evict_line_addr[lane_idx*LINE_ADDR_WIDTH + LINE_IN_REGION_WIDTH +: REGION_NUMBER_WIDTH],
                evict_line_addr[lane_idx*LINE_ADDR_WIDTH +: LINE_IN_REGION_WIDTH],
                evict_region_tag[lane_idx*REGION_TAG_WIDTH +: REGION_TAG_WIDTH]});
        end // for lane_idx
    end // always lane_pick_proc

    // next rotation (first lane tried) and, from it, each lane's
    // before-mask: lane k is before lane i when (k - first) mod BANKS is
    // smaller than (i - first) mod BANKS
    always @* begin : before_mask_next_proc
        integer lane_idx;  // the lane whose mask is made
        integer other_lane_idx; // a lane that may be before it
        integer start_lane_idx; // first lane of the next rotation
        train_rotation_next = {train_rotation_onehot_q[BANKS-2:0], train_rotation_onehot_q[BANKS-1]};
        evict_rotation_next   = {evict_rotation_onehot_q[BANKS-2:0], evict_rotation_onehot_q[BANKS-1]};
        train_before_mask_next = {(BANKS*BANKS){1'b0}};
        evict_before_mask_next = {(BANKS*BANKS){1'b0}};
        reset_before_mask   = {(BANKS*BANKS){1'b0}};
        for (lane_idx = 0; lane_idx < BANKS; lane_idx = lane_idx + 1) begin
            for (other_lane_idx = 0; other_lane_idx < BANKS; other_lane_idx = other_lane_idx + 1) begin
                for (start_lane_idx = 0; start_lane_idx < BANKS; start_lane_idx = start_lane_idx + 1) begin
                    lane_position  = lane_idx[PORT_IDX_WIDTH-1:0] - start_lane_idx[PORT_IDX_WIDTH-1:0];
                    other_position = other_lane_idx[PORT_IDX_WIDTH-1:0] - start_lane_idx[PORT_IDX_WIDTH-1:0];
                    if (other_position < lane_position) begin
                        train_before_mask_next[lane_idx*BANKS + other_lane_idx] =
                            train_before_mask_next[lane_idx*BANKS + other_lane_idx]
                            | train_rotation_next[start_lane_idx];
                        evict_before_mask_next[lane_idx*BANKS + other_lane_idx] =
                            evict_before_mask_next[lane_idx*BANKS + other_lane_idx]
                            | evict_rotation_next[start_lane_idx];
                        // the masks of the reset rotation (lane 0 first)
                        if (start_lane_idx == 0) begin
                            reset_before_mask[lane_idx*BANKS + other_lane_idx] = 1'b1;
                        end
                    end
                end // for start_lane_idx
            end // for other_lane_idx
        end // for lane_idx
    end // always before_mask_next_proc

    always @(posedge clk) begin : rotation_proc
        if (rst) begin
            train_rotation_onehot_q <= {{(BANKS-1){1'b0}}, 1'b1};
            evict_rotation_onehot_q   <= {{(BANKS-1){1'b0}}, 1'b1};
            train_before_mask_q  <= reset_before_mask;
            evict_before_mask_q  <= reset_before_mask;
        end
        else begin
            train_rotation_onehot_q <= train_rotation_next;
            evict_rotation_onehot_q   <= evict_rotation_next;
            train_before_mask_q  <= train_before_mask_next;
            evict_before_mask_q  <= evict_before_mask_next;
        end // else (rst)
    end // always rotation_proc

    // ---- event select: FIFO head first (older), fresh record bypasses
    //      an empty FIFO; eviction and training alternate when both wait
    assign train_waiting = train_fifo_vld | train_fresh;
    assign evict_waiting = evict_fifo_vld | evict_fresh;
    assign take_evict = take_evict_copies[TAKE_EVICT_COPIES-1];  // FIFO controls copy
    assign take_train  = train_waiting & ~take_evict;
    assign train_fifo_pop   = take_train & train_fifo_vld;
    assign evict_fifo_pop   = take_evict & evict_fifo_vld;
    assign train_fifo_push  = train_fresh & ~(take_train & ~train_fifo_vld);
    assign evict_fifo_push  = evict_fresh & ~(take_evict & ~evict_fifo_vld);

    // the FIFO writes the record into its free slot every cycle (early,
    // from the record pins); only the push (late) decides whether it stays
    l1d_pf3_fifo #(
        .WIDTH (TRAIN_RECORD_WIDTH),
        .DEPTH (TRAIN_FIFO_DEPTH)
    ) u_train_fifo (
        .clk        (clk),
        .rst        (rst),
        .stage_data (train_record),
        .push_valid (train_fifo_push),
        .pop_en     (train_fifo_pop),
        .head_valid (train_fifo_vld),
        .head_data  (train_fifo_head)
    );

    l1d_pf3_fifo #(
        .WIDTH (EVICT_RECORD_WIDTH),
        .DEPTH (EVICT_FIFO_DEPTH)
    ) u_evict_fifo (
        .clk        (clk),
        .rst        (rst),
        .stage_data (evict_record),
        .push_valid (evict_fifo_push),
        .pop_en     (evict_fifo_pop),
        .head_valid (evict_fifo_vld),
        .head_data  (evict_fifo_head)
    );

    // ---- S1 registers: the training side (FIFO head, else the picked
    //      lane) and the eviction side (the same), then take_evict picks;
    //      the line one-hot is selected like the other fields ----
    assign train_fifo_line_onehot = {{(FOOTPRINT_WIDTH-1){1'b0}}, 1'b1}
                    << train_fifo_head[REGION_TAG_WIDTH+HISTORY_SET_WIDTH+HISTORY_TAG_WIDTH +: LINE_IN_REGION_WIDTH];
    assign evict_fifo_line_onehot = {{(FOOTPRINT_WIDTH-1){1'b0}}, 1'b1}
                    << evict_fifo_head[REGION_TAG_WIDTH +: LINE_IN_REGION_WIDTH];
    // the two sides are built from flops and the lane picks only; the
    // late take_evict (from the record valids) picks last, through kept
    // 2:1 selects, each group with its own take_evict copy (rule T-9, T-6)
    always @* begin : s1_select_proc
        integer lane_idx; // walks the lanes
        train_side = {EVENT_SIDE_WIDTH{1'b0}};
        evict_side = {EVENT_SIDE_WIDTH{1'b0}};
        for (lane_idx = 0; lane_idx < BANKS; lane_idx = lane_idx + 1) begin
            train_side = train_side | ({EVENT_SIDE_WIDTH{train_pick_onehot[lane_idx]}} & {
                train_addr[lane_idx*ADDR_WIDTH + OFFSET_WIDTH + LINE_IN_REGION_WIDTH +: REGION_NUMBER_WIDTH],
                train_addr[lane_idx*ADDR_WIDTH + OFFSET_WIDTH +: LINE_IN_REGION_WIDTH],
                lane_region_tag[lane_idx*REGION_TAG_WIDTH +: REGION_TAG_WIDTH],
                lane_line_onehot[lane_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH]});
            evict_side = evict_side | ({EVENT_SIDE_WIDTH{evict_pick_onehot[lane_idx]}} & {
                evict_line_addr[lane_idx*LINE_ADDR_WIDTH + LINE_IN_REGION_WIDTH +: REGION_NUMBER_WIDTH],
                evict_line_addr[lane_idx*LINE_ADDR_WIDTH +: LINE_IN_REGION_WIDTH],
                evict_region_tag[lane_idx*REGION_TAG_WIDTH +: REGION_TAG_WIDTH],
                evict_line_onehot[lane_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH]});
        end // for lane_idx
        // the FIFO head (older) goes first; its valid is a flop
        if (train_fifo_vld) begin
            train_side = {train_fifo_head[TRAIN_RECORD_WIDTH-1 -: REGION_NUMBER_WIDTH],
                       train_fifo_head[REGION_TAG_WIDTH+HISTORY_SET_WIDTH+HISTORY_TAG_WIDTH +: LINE_IN_REGION_WIDTH],
                       train_fifo_head[HISTORY_SET_WIDTH+HISTORY_TAG_WIDTH +: REGION_TAG_WIDTH],
                       train_fifo_line_onehot};
        end
        if (evict_fifo_vld) begin
            evict_side = {evict_fifo_head[EVICT_RECORD_WIDTH-1 -: REGION_NUMBER_WIDTH],
                       evict_fifo_head[REGION_TAG_WIDTH +: LINE_IN_REGION_WIDTH],
                       evict_fifo_head[REGION_TAG_WIDTH-1:0],
                       evict_fifo_line_onehot};
        end
        // set and PHT tag: only a training event uses them
        history_set_pick  = {HISTORY_SET_WIDTH{train_fifo_vld}} & train_fifo_head[HISTORY_TAG_WIDTH +: HISTORY_SET_WIDTH];
        history_tag_pick = {HISTORY_TAG_WIDTH{train_fifo_vld}} & train_fifo_head[HISTORY_TAG_WIDTH-1:0];
        for (lane_idx = 0; lane_idx < BANKS; lane_idx = lane_idx + 1) begin
            history_set_pick = history_set_pick | ({HISTORY_SET_WIDTH{~train_fifo_vld & train_pick_onehot[lane_idx]}}
                       & lane_history_set[lane_idx*HISTORY_SET_WIDTH +: HISTORY_SET_WIDTH]);
            history_tag_pick = history_tag_pick | ({HISTORY_TAG_WIDTH{~train_fifo_vld & train_pick_onehot[lane_idx]}}
                       & lane_history_tag[lane_idx*HISTORY_TAG_WIDTH +: HISTORY_TAG_WIDTH]);
        end // for lane_idx
    end // always s1_select_proc

    // take_evict copies: each from its own kept OR of the record valids
    genvar take_copy_idx; // generate index: take_evict copy
    generate
        for (take_copy_idx = 0; take_copy_idx < TAKE_EVICT_COPIES; take_copy_idx = take_copy_idx + 1) begin : g_take_evict_copy
            l1d_pf3_or_rows #(.ROW_WIDTH (1), .ROWS (BANKS)) u_train_fresh_or (
                .rows (train_ok), .rows_or (train_fresh_copies[take_copy_idx])
            );
            l1d_pf3_or_rows #(.ROW_WIDTH (1), .ROWS (BANKS)) u_evict_fresh_or (
                .rows (evict_ok), .rows_or (evict_fresh_copies[take_copy_idx])
            );
            assign take_evict_copies[take_copy_idx] = (evict_fifo_vld | (evict_fresh_copies[take_copy_idx] & pf_enable))
                & (~(train_fifo_vld | (train_fresh_copies[take_copy_idx] & pf_enable)) | prefer_evict_q);
        end // for take_copy_idx
    endgenerate

    l1d_pf3_mux2 #(.WIDTH (REGION_NUMBER_WIDTH)) u_region_mux (
        .sel (take_evict_copies[0]),
        .value_if_sel (evict_side[EVENT_SIDE_WIDTH-1 -: REGION_NUMBER_WIDTH]),
        .value_if_not_sel (train_side[EVENT_SIDE_WIDTH-1 -: REGION_NUMBER_WIDTH]),
        .selected_value (taken_side[EVENT_SIDE_WIDTH-1 -: REGION_NUMBER_WIDTH])
    );
    l1d_pf3_mux2 #(.WIDTH (LINE_IN_REGION_WIDTH + REGION_TAG_WIDTH)) u_line_tag_mux (
        .sel (take_evict_copies[1]),
        .value_if_sel (evict_side[FOOTPRINT_WIDTH +: LINE_IN_REGION_WIDTH + REGION_TAG_WIDTH]),
        .value_if_not_sel (train_side[FOOTPRINT_WIDTH +: LINE_IN_REGION_WIDTH + REGION_TAG_WIDTH]),
        .selected_value (taken_side[FOOTPRINT_WIDTH +: LINE_IN_REGION_WIDTH + REGION_TAG_WIDTH])
    );
    l1d_pf3_mux2 #(.WIDTH (FOOTPRINT_WIDTH)) u_line_onehot_mux (
        .sel (take_evict_copies[2]),
        .value_if_sel (evict_side[FOOTPRINT_WIDTH-1:0]),
        .value_if_not_sel (train_side[FOOTPRINT_WIDTH-1:0]),
        .selected_value (taken_side[FOOTPRINT_WIDTH-1:0])
    );

    assign taken_region  = taken_side[EVENT_SIDE_WIDTH-1 -: REGION_NUMBER_WIDTH];
    assign taken_line    = taken_side[FOOTPRINT_WIDTH + REGION_TAG_WIDTH +: LINE_IN_REGION_WIDTH];
    assign taken_region_tag    = taken_side[FOOTPRINT_WIDTH +: REGION_TAG_WIDTH];
    assign taken_history_set     = history_set_pick;
    assign taken_history_tag    = history_tag_pick;
    assign taken_line_onehot = taken_side[FOOTPRINT_WIDTH-1:0];

    always @(posedge clk) begin : s1_reg_proc
        if (rst) begin
            prefer_evict_q <= 1'b0;
            event_vld_q       <= 1'b0;
        end
        else begin
            if (train_waiting && evict_waiting) begin
                prefer_evict_q <= ~prefer_evict_q;
            end
            event_vld_q <= (take_train | take_evict) & pf_enable;
        end // else (rst)
        // data flops need no reset: event_vld_q guards them (S-6); set and PHT
        // tag are only used by a training event
        event_is_evict_q    <= take_evict;
        event_region_q <= taken_region;
        event_line_q   <= taken_line;
        event_region_tag_q   <= taken_region_tag;
        event_history_set_q    <= taken_history_set;
        event_history_tag_q   <= taken_history_tag;
    end // always s1_reg_proc

    genvar register_copy_idx; // generate index: register copy
    generate
        for (register_copy_idx = 0; register_copy_idx < KEY_COPIES; register_copy_idx = register_copy_idx + 1) begin : g_key_copy
            l1d_pf3_rep #(.WIDTH (KEY_COPY_WIDTH)) u_key_copy_reg (
                .clk (clk), .rst (rst), .load_en (1'b1),
                .stage_value   ({taken_history_tag, taken_line, taken_history_set}),
                .copy_q   (key_copy_word[register_copy_idx*KEY_COPY_WIDTH +: KEY_COPY_WIDTH])
            );
        end // for register_copy_idx
        for (register_copy_idx = 0; register_copy_idx < TAG_COPIES; register_copy_idx = register_copy_idx + 1) begin : g_tag_copy
            l1d_pf3_rep #(.WIDTH (TAG_COPY_WIDTH)) u_tag_copy_reg (
                .clk (clk), .rst (rst), .load_en (1'b1),
                .stage_value   ({taken_region_tag, taken_line}),
                .copy_q   (tag_copy_word[register_copy_idx*TAG_COPY_WIDTH +: TAG_COPY_WIDTH])
            );
            l1d_pf3_rep #(.WIDTH (FOOTPRINT_WIDTH)) u_line_onehot_reg (
                .clk (clk), .rst (rst), .load_en (1'b1),
                .stage_value   (taken_line_onehot),
                .copy_q   (line_onehot_copies[register_copy_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH])
            );
        end // for register_copy_idx
    endgenerate

    // ======================================================================
    // P: the write the event before decided (from flops; applied at the
    // end of this cycle, seen by the event now in S2 through the bypass)
    // ======================================================================
    assign filter_set_now  = filter_victim_q & {FILTER_TABLE_ENTRIES{decided_trigger_q}};
    assign filter_clear_now  = filter_hit_q & {FILTER_TABLE_ENTRIES{decided_promote_q | decided_discard_q}};
    assign accumulation_set_now  = accumulation_victim_q & {ACCUMULATION_TABLE_ENTRIES{decided_promote_q}};
    assign accumulation_clear_now  = accumulation_hit_q & {ACCUMULATION_TABLE_ENTRIES{decided_end_q}};
    assign accumulation_tick_now = accumulation_hit_q & {ACCUMULATION_TABLE_ENTRIES{decided_tick_q}};

    // FT read of the promoted region (its FT entry is unchanged until the
    // end of this cycle) and the AT read for the PHT write: the entry that
    // ended, or the AT victim that the promote replaces (its old data)
    always @* begin : table_read_proc
        integer entry_idx; // walks table entries
        promote_line = {LINE_IN_REGION_WIDTH{1'b0}};
        promote_line_onehot = {FOOTPRINT_WIDTH{1'b0}};
        promote_history_set = {HISTORY_SET_WIDTH{1'b0}};
        promote_history_tag = {HISTORY_TAG_WIDTH{1'b0}};
        for (entry_idx = 0; entry_idx < FILTER_TABLE_ENTRIES; entry_idx = entry_idx + 1) begin
            promote_line = promote_line | ({LINE_IN_REGION_WIDTH{filter_hit_q[entry_idx]}}
                      & filter_trigger_line[entry_idx*LINE_IN_REGION_WIDTH +: LINE_IN_REGION_WIDTH]);
            // the decode sits on the table flops, off the filter_hit_q path
            promote_line_onehot = promote_line_onehot | ({FOOTPRINT_WIDTH{filter_hit_q[entry_idx]}}
                      & ({{(FOOTPRINT_WIDTH-1){1'b0}}, 1'b1}
                         << filter_trigger_line[entry_idx*LINE_IN_REGION_WIDTH +: LINE_IN_REGION_WIDTH]));
            promote_history_set = promote_history_set | ({HISTORY_SET_WIDTH{filter_hit_q[entry_idx]}}
                      & filter_history_set[entry_idx*HISTORY_SET_WIDTH +: HISTORY_SET_WIDTH]);
            promote_history_tag = promote_history_tag | ({HISTORY_TAG_WIDTH{filter_hit_q[entry_idx]}}
                      & filter_history_tag[entry_idx*HISTORY_TAG_WIDTH +: HISTORY_TAG_WIDTH]);
        end // for entry_idx
        write_source_sel  = decided_end_q ? accumulation_hit_q : accumulation_victim_q;
        write_source_vld  = 1'b0;
        write_source_line = {LINE_IN_REGION_WIDTH{1'b0}};
        write_source_set = {HISTORY_SET_WIDTH{1'b0}};
        write_source_tag = {HISTORY_TAG_WIDTH{1'b0}};
        write_source_footprint  = {FOOTPRINT_WIDTH{1'b0}};
        end_entry_line = {LINE_IN_REGION_WIDTH{1'b0}};
        victim_entry_line = {LINE_IN_REGION_WIDTH{1'b0}};
        for (entry_idx = 0; entry_idx < ACCUMULATION_TABLE_ENTRIES; entry_idx = entry_idx + 1) begin
            write_source_vld  = write_source_vld | (write_source_sel[entry_idx] & accumulation_vld[entry_idx]);
            // the trigger line of both possible entries (flops only), so
            // the masks below do not wait for the decided_end_q select
            end_entry_line = end_entry_line | ({LINE_IN_REGION_WIDTH{accumulation_hit_q[entry_idx]}}
                         & accumulation_trigger_line[entry_idx*LINE_IN_REGION_WIDTH +: LINE_IN_REGION_WIDTH]);
            victim_entry_line = victim_entry_line | ({LINE_IN_REGION_WIDTH{accumulation_victim_q[entry_idx]}}
                         & accumulation_trigger_line[entry_idx*LINE_IN_REGION_WIDTH +: LINE_IN_REGION_WIDTH]);
            write_source_set = write_source_set | ({HISTORY_SET_WIDTH{write_source_sel[entry_idx]}}
                        & accumulation_history_set[entry_idx*HISTORY_SET_WIDTH +: HISTORY_SET_WIDTH]);
            write_source_tag = write_source_tag | ({HISTORY_TAG_WIDTH{write_source_sel[entry_idx]}}
                        & accumulation_history_tag[entry_idx*HISTORY_TAG_WIDTH +: HISTORY_TAG_WIDTH]);
            write_source_footprint  = write_source_footprint | ({FOOTPRINT_WIDTH{write_source_sel[entry_idx]}}
                        & accumulation_footprint[entry_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH]);
        end // for entry_idx
        write_source_line = decided_end_q ? end_entry_line : victim_entry_line;
        // trigger line one-hot and the lines above it, for W1 (registered
        // here so W1 starts from the masks, rule T-9); made for both
        // entries, decided_end_q picks last
        for (entry_idx = 0; entry_idx < FOOTPRINT_WIDTH; entry_idx = entry_idx + 1) begin
            read_bit_number          = entry_idx[LINE_IN_REGION_WIDTH-1:0];
            write_source_line_onehot[entry_idx] = decided_end_q ? (read_bit_number == end_entry_line)
                                           : (read_bit_number == victim_entry_line);
            write_source_above[entry_idx]    = decided_end_q ? (read_bit_number > end_entry_line)
                                           : (read_bit_number > victim_entry_line);
        end // for entry_idx
    end // always table_read_proc

    // ======================================================================
    // S2: compare FT, AT and PHT. The table is the state before the
    // previous event's write (P); the bypass makes the hits as if that
    // write had been done: an entry being set compares with the previous
    // event's key, an entry being cleared does not hit.
    // ======================================================================
    assign same_region_tag   = (prev_region_tag_q == event_region_tag_q);
    assign same_line   = (prev_line_q == event_line_q);
    assign same_promote_line = (promote_line == event_line_q);
    assign filter_vld_after    = (filter_vld & ~filter_clear_now) | filter_set_now;
    assign accumulation_vld_after    = (accumulation_vld & ~accumulation_clear_now) | accumulation_set_now;

    always @* begin : s2_cam_proc
        integer entry_idx; // walks table entries
        integer copy_idx; // the register copy an entry uses
        for (entry_idx = 0; entry_idx < FILTER_TABLE_ENTRIES; entry_idx = entry_idx + 1) begin
            copy_idx = entry_idx / FILTER_PER_TAG_COPY;
            filter_hit_raw[entry_idx] = filter_vld[entry_idx]
                & (filter_region_tag[entry_idx*REGION_TAG_WIDTH +: REGION_TAG_WIDTH]
                   == tag_copy_word[copy_idx*TAG_COPY_WIDTH + LINE_IN_REGION_WIDTH +: REGION_TAG_WIDTH]);
            filter_same_line_raw[entry_idx] = (filter_trigger_line[entry_idx*LINE_IN_REGION_WIDTH +: LINE_IN_REGION_WIDTH]
                   == tag_copy_word[copy_idx*TAG_COPY_WIDTH +: LINE_IN_REGION_WIDTH]);
            // a trigger sets its victim: it holds the previous event's key
            filter_hit_if_trigger[entry_idx] = filter_victim_q[entry_idx] ? same_region_tag
                                                  : filter_hit_raw[entry_idx];
            filter_same_line_if_trigger[entry_idx] = filter_victim_q[entry_idx] ? same_line
                                                  : filter_same_line_raw[entry_idx];
            // a promote / discard clears the previous event's hit
            filter_hit_if_clear[entry_idx] = filter_hit_raw[entry_idx] & ~filter_hit_q[entry_idx];
        end // for entry_idx
        for (entry_idx = 0; entry_idx < ACCUMULATION_TABLE_ENTRIES; entry_idx = entry_idx + 1) begin
            copy_idx = entry_idx / ACCUMULATION_PER_TAG_COPY;
            accumulation_hit_raw[entry_idx] = accumulation_vld[entry_idx]
                & (accumulation_region_tag[entry_idx*REGION_TAG_WIDTH +: REGION_TAG_WIDTH]
                   == tag_copy_word[copy_idx*TAG_COPY_WIDTH + LINE_IN_REGION_WIDTH +: REGION_TAG_WIDTH]);
            accumulation_has_line_raw[entry_idx] = |(accumulation_footprint[entry_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH]
                                    & line_onehot_copies[copy_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH]);
            // a promote sets its victim: footprint {promoted line,
            // previous line}, key of the previous event
            accumulation_hit_if_promote[entry_idx] = accumulation_victim_q[entry_idx] ? same_region_tag
                                                  : accumulation_hit_raw[entry_idx];
            accumulation_has_if_promote[entry_idx] = accumulation_victim_q[entry_idx] ? (same_promote_line | same_line)
                                                  : accumulation_has_line_raw[entry_idx];
            // an end clears the previous event's hit
            accumulation_hit_if_end[entry_idx] = accumulation_hit_raw[entry_idx] & ~accumulation_hit_q[entry_idx];
            // a tick adds the previous event's line to its hit
            accumulation_has_if_tick[entry_idx] = accumulation_has_line_raw[entry_idx]
                                | (accumulation_hit_q[entry_idx] & same_line);
        end // for entry_idx
        // PHT: the event's set, same tag, same trigger line (D1)
        for (entry_idx = 0; entry_idx < HISTORY_SETS; entry_idx = entry_idx + 1) begin
            copy_idx = (entry_idx * HISTORY_WAYS) / ENTRIES_PER_KEY_COPY;
            event_set_onehot[entry_idx] = (key_copy_word[copy_idx*KEY_COPY_WIDTH +: HISTORY_SET_WIDTH]
                                 == entry_idx[HISTORY_SET_WIDTH-1:0]);
        end // for entry_idx
        for (entry_idx = 0; entry_idx < HISTORY_ENTRIES; entry_idx = entry_idx + 1) begin
            copy_idx = entry_idx / ENTRIES_PER_KEY_COPY;
            history_match[entry_idx] = history_vld[entry_idx] & history_has_lines[entry_idx]
                & (history_tag[entry_idx*HISTORY_TAG_WIDTH +: HISTORY_TAG_WIDTH]
                   == key_copy_word[copy_idx*KEY_COPY_WIDTH + LINE_IN_REGION_WIDTH + HISTORY_SET_WIDTH +: HISTORY_TAG_WIDTH])
                & (history_trigger_line[entry_idx*LINE_IN_REGION_WIDTH +: LINE_IN_REGION_WIDTH]
                   == key_copy_word[copy_idx*KEY_COPY_WIDTH + HISTORY_SET_WIDTH +: LINE_IN_REGION_WIDTH]);
        end // for entry_idx
    end // always s2_cam_proc

    // the decisions of the event before are one-hot (with the _none
    // flops), so each result is an AND-OR of the per-case results: the
    // decision flops come in at the last two levels
    assign filter_hit = (filter_hit_if_trigger & {FILTER_TABLE_ENTRIES{decided_trigger_q}})
                  | (filter_hit_if_clear & {FILTER_TABLE_ENTRIES{decided_filter_clear_q}})
                  | (filter_hit_raw   & {FILTER_TABLE_ENTRIES{decided_filter_none_q}});
    assign accumulation_hit = (accumulation_hit_if_promote & {ACCUMULATION_TABLE_ENTRIES{decided_promote_q}})
                  | (accumulation_hit_if_end & {ACCUMULATION_TABLE_ENTRIES{decided_end_q}})
                  | (accumulation_hit_raw   & {ACCUMULATION_TABLE_ENTRIES{decided_accumulation_keep_q}});
    assign any_filter_hit = (decided_trigger_q & (|filter_hit_if_trigger)) | (decided_filter_clear_q & (|filter_hit_if_clear))
                  | (decided_filter_none_q & (|filter_hit_raw));
    assign any_accumulation_hit = (decided_promote_q & (|accumulation_hit_if_promote)) | (decided_end_q & (|accumulation_hit_if_end))
                  | (decided_accumulation_keep_q & (|accumulation_hit_raw));
    assign filter_same_line = (decided_trigger_q & (|(filter_hit_if_trigger & filter_same_line_if_trigger)))
                        | (decided_filter_clear_q & (|(filter_hit_if_clear & filter_same_line_raw)))
                        | (decided_filter_none_q & (|(filter_hit_raw & filter_same_line_raw)));
    assign accumulation_has_line = (decided_promote_q & (|(accumulation_hit_if_promote & accumulation_has_if_promote)))
                     | (decided_end_q & (|(accumulation_hit_if_end & accumulation_has_line_raw)))
                     | (decided_tick_q & (|(accumulation_hit_raw & accumulation_has_if_tick)))
                     | (decided_accumulation_none_q & (|(accumulation_hit_raw & accumulation_has_line_raw)));

    // PHT per way: hit of the event's set, and the set's data (read by the
    // set alone, in parallel with the compares)
    always @* begin : s2_way_proc
        integer set_idx; // walks the PHT sets
        integer way_idx; // walks the ways
        integer entry_idx; // table entry
        way_hit    = {HISTORY_WAYS{1'b0}};
        way_first_line  = {(HISTORY_WAYS*LINE_IN_REGION_WIDTH){1'b0}};
        way_second_line = {(HISTORY_WAYS*LINE_IN_REGION_WIDTH){1'b0}};
        way_first_bank  = {(HISTORY_WAYS*BANKS){1'b0}};
        way_rest_mask   = {(HISTORY_WAYS*FOOTPRINT_WIDTH){1'b0}};
        for (set_idx = 0; set_idx < HISTORY_SETS; set_idx = set_idx + 1) begin
            for (way_idx = 0; way_idx < HISTORY_WAYS; way_idx = way_idx + 1) begin
                entry_idx = set_idx * HISTORY_WAYS + way_idx;
                way_hit[way_idx] = way_hit[way_idx]
                    | (event_set_onehot[set_idx] & history_match[entry_idx]);
                way_first_line[way_idx*LINE_IN_REGION_WIDTH +: LINE_IN_REGION_WIDTH] =
                    way_first_line[way_idx*LINE_IN_REGION_WIDTH +: LINE_IN_REGION_WIDTH]
                    | ({LINE_IN_REGION_WIDTH{event_set_onehot[set_idx]}}
                       & history_first_line[entry_idx*LINE_IN_REGION_WIDTH +: LINE_IN_REGION_WIDTH]);
                way_second_line[way_idx*LINE_IN_REGION_WIDTH +: LINE_IN_REGION_WIDTH] =
                    way_second_line[way_idx*LINE_IN_REGION_WIDTH +: LINE_IN_REGION_WIDTH]
                    | ({LINE_IN_REGION_WIDTH{event_set_onehot[set_idx]}}
                       & history_second_line[entry_idx*LINE_IN_REGION_WIDTH +: LINE_IN_REGION_WIDTH]);
                way_first_bank[way_idx*BANKS +: BANKS] = way_first_bank[way_idx*BANKS +: BANKS]
                    | ({BANKS{event_set_onehot[set_idx]}} & history_first_bank[entry_idx*BANKS +: BANKS]);
                way_rest_mask[way_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH] =
                    way_rest_mask[way_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH]
                    | ({FOOTPRINT_WIDTH{event_set_onehot[set_idx]}}
                       & history_rest_mask[entry_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH]);
            end // for way_idx
        end // for set_idx
    end // always s2_way_proc

    // victims (from the valid bits after P): the first free slot (log-depth
    // find-first-set), else the ring pointer's slot. The search runs for
    // each kind of pending write (valid bits from flops) and the decision
    // flops pick the result
    l1d_pf3_ffs #(.WIDTH (FILTER_TABLE_ENTRIES)) u_filter_free_if_trigger (
        .in_bits (~(filter_vld | filter_victim_q)), .lowest_onehot (filter_free_if_trigger), .second_lowest_onehot (),
        .any_set (filter_seen_if_trigger), .two_or_more_set ()
    );
    l1d_pf3_ffs #(.WIDTH (FILTER_TABLE_ENTRIES)) u_filter_free_if_clear (
        .in_bits (~(filter_vld & ~filter_hit_q)), .lowest_onehot (filter_free_if_clear), .second_lowest_onehot (),
        .any_set (filter_seen_if_clear), .two_or_more_set ()
    );
    l1d_pf3_ffs #(.WIDTH (FILTER_TABLE_ENTRIES)) u_filter_free_if_none (
        .in_bits (~filter_vld), .lowest_onehot (filter_free_if_none), .second_lowest_onehot (),
        .any_set (filter_seen_if_none), .two_or_more_set ()
    );
    l1d_pf3_ffs #(.WIDTH (ACCUMULATION_TABLE_ENTRIES)) u_accumulation_free_if_promote (
        .in_bits (~(accumulation_vld | accumulation_victim_q)), .lowest_onehot (accumulation_free_if_promote), .second_lowest_onehot (),
        .any_set (accumulation_seen_if_promote), .two_or_more_set ()
    );
    l1d_pf3_ffs #(.WIDTH (ACCUMULATION_TABLE_ENTRIES)) u_accumulation_free_if_end (
        .in_bits (~(accumulation_vld & ~accumulation_hit_q)), .lowest_onehot (accumulation_free_if_end), .second_lowest_onehot (),
        .any_set (accumulation_seen_if_end), .two_or_more_set ()
    );
    l1d_pf3_ffs #(.WIDTH (ACCUMULATION_TABLE_ENTRIES)) u_accumulation_free_if_none (
        .in_bits (~accumulation_vld), .lowest_onehot (accumulation_free_if_none), .second_lowest_onehot (),
        .any_set (accumulation_seen_if_none), .two_or_more_set ()
    );
    assign filter_free_onehot  = (filter_free_if_trigger & {FILTER_TABLE_ENTRIES{decided_trigger_q}})
                        | (filter_free_if_clear & {FILTER_TABLE_ENTRIES{decided_filter_clear_q}})
                        | (filter_free_if_none & {FILTER_TABLE_ENTRIES{decided_filter_none_q}});
    assign filter_free_seen = (decided_trigger_q & filter_seen_if_trigger) | (decided_filter_clear_q & filter_seen_if_clear)
                        | (decided_filter_none_q & filter_seen_if_none);
    assign accumulation_free_onehot  = (accumulation_free_if_promote & {ACCUMULATION_TABLE_ENTRIES{decided_promote_q}})
                        | (accumulation_free_if_end & {ACCUMULATION_TABLE_ENTRIES{decided_end_q}})
                        | (accumulation_free_if_none & {ACCUMULATION_TABLE_ENTRIES{decided_accumulation_keep_q}});
    assign accumulation_free_seen = (decided_promote_q & accumulation_seen_if_promote) | (decided_end_q & accumulation_seen_if_end)
                        | (decided_accumulation_keep_q & accumulation_seen_if_none);

    always @* begin : s2_victim_proc
        filter_victim = filter_free_onehot;
        accumulation_victim = accumulation_free_onehot;
        if (!filter_free_seen) begin
            filter_victim[filter_ring_ptr] = 1'b1;
        end
        if (!accumulation_free_seen) begin
            accumulation_victim[accumulation_ring_ptr] = 1'b1;
        end
    end // always s2_victim_proc

    assign do_promote    = event_vld_q & ~event_is_evict_q & ~any_accumulation_hit & any_filter_hit & ~filter_same_line;
    assign do_trigger    = event_vld_q & ~event_is_evict_q & ~any_accumulation_hit & ~any_filter_hit;
    assign do_end_generation    = event_vld_q & event_is_evict_q & any_accumulation_hit & accumulation_has_line;
    assign do_filter_discard = event_vld_q & event_is_evict_q & ~any_accumulation_hit & any_filter_hit;

    // the _none / _keep decision flops written straight from the hit
    // vectors (same values as ~(do_*), fewer levels, T-9): filter_same_line
    // already means an FT hit, so for a training event "no FT write" is
    // "AT hit OR same line", one OR over the per-entry hits; event_is_evict_q and
    // event_vld_q are flops and pick last
    assign filter_same_line_mask   = (filter_hit_if_trigger & filter_same_line_if_trigger   & {FILTER_TABLE_ENTRIES{decided_trigger_q}})
                       | (filter_hit_if_clear & filter_same_line_raw & {FILTER_TABLE_ENTRIES{decided_filter_clear_q}})
                       | (filter_hit_raw   & filter_same_line_raw & {FILTER_TABLE_ENTRIES{decided_filter_none_q}});
    assign accumulation_or_same_line  = |{accumulation_hit, filter_same_line_mask};
    assign end_none    = ~any_accumulation_hit | ~accumulation_has_line;
    assign decided_filter_none_next = ~event_vld_q | (event_is_evict_q ? (any_accumulation_hit | ~any_filter_hit) : accumulation_or_same_line);
    assign decided_accumulation_keep_next = ~event_vld_q | (event_is_evict_q ? end_none : (~any_filter_hit | accumulation_or_same_line));
    assign decided_accumulation_none_next = ~event_vld_q
                       | (event_is_evict_q ? end_none : (~any_accumulation_hit & (~any_filter_hit | filter_same_line)));
    assign decided_tick_next    = event_vld_q & ~event_is_evict_q & any_accumulation_hit;

    // ======================================================================
    // S3: the footprint of a trigger (way select of flops)
    // ======================================================================
    always @* begin : s3_way_select_proc
        integer way_idx; // walks the ways
        s3_first_line  = {LINE_IN_REGION_WIDTH{1'b0}};
        s3_second_line = {LINE_IN_REGION_WIDTH{1'b0}};
        s3_first_bank  = {BANKS{1'b0}};
        s3_rest_mask   = {FOOTPRINT_WIDTH{1'b0}};
        for (way_idx = 0; way_idx < HISTORY_WAYS; way_idx = way_idx + 1) begin
            s3_first_line  = s3_first_line | ({LINE_IN_REGION_WIDTH{way_hit_q[way_idx]}}
                        & way_first_line_q[way_idx*LINE_IN_REGION_WIDTH +: LINE_IN_REGION_WIDTH]);
            s3_second_line = s3_second_line | ({LINE_IN_REGION_WIDTH{way_hit_q[way_idx]}}
                        & way_second_line_q[way_idx*LINE_IN_REGION_WIDTH +: LINE_IN_REGION_WIDTH]);
            s3_first_bank  = s3_first_bank | ({BANKS{way_hit_q[way_idx]}}
                        & way_first_bank_q[way_idx*BANKS +: BANKS]);
            s3_rest_mask   = s3_rest_mask | ({FOOTPRINT_WIDTH{way_hit_q[way_idx]}}
                        & way_rest_mask_q[way_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH]);
        end // for way_idx
    end // always s3_way_select_proc

    // the hit entry has at least one line besides the trigger (history_has_lines)
    assign load_valid      = decided_trigger_load_q & way_any_hit_q;
    assign load_region     = trigger_region_q;
    assign load_trigger_line       = trigger_line_q;
    assign load_first_line      = s3_first_line;
    assign load_first_bank_onehot = s3_first_bank;
    assign load_second_line     = s3_second_line;
    assign load_rest_mask       = s3_rest_mask;

    // ======================================================================
    // clocked: S2 decisions and vectors, P table write, PHT write request
    // ======================================================================
    always @(posedge clk) begin : table_proc
        integer entry_idx; // walks table entries
        if (rst) begin
            filter_vld  <= {FILTER_TABLE_ENTRIES{1'b0}};
            accumulation_vld  <= {ACCUMULATION_TABLE_ENTRIES{1'b0}};
            filter_ring_ptr <= {FILTER_IDX_WIDTH{1'b0}};
            accumulation_ring_ptr <= {ACCUMULATION_IDX_WIDTH{1'b0}};
            decided_trigger_q <= 1'b0;
            decided_trigger_load_q <= 1'b0;
            decided_promote_q <= 1'b0;
            decided_discard_q <= 1'b0;
            decided_end_q  <= 1'b0;
            decided_tick_q <= 1'b0;
            decided_filter_clear_q    <= 1'b0;
            decided_filter_none_q <= 1'b1;
            decided_accumulation_keep_q <= 1'b1;
            decided_accumulation_none_q <= 1'b1;
            write_vld_q   <= 1'b0;
        end
        else begin
            // S2: the ring pointers move on each training event while the
            // table is full (as l1d_pf_sms_core)
            if (event_vld_q && !event_is_evict_q && !filter_free_seen) begin
                filter_ring_ptr <= filter_ring_ptr + 1'b1;
            end
            if (event_vld_q && !event_is_evict_q && !accumulation_free_seen) begin
                accumulation_ring_ptr <= accumulation_ring_ptr + 1'b1;
            end
            decided_trigger_q <= do_trigger;
            decided_trigger_load_q <= do_trigger;
            decided_promote_q <= do_promote;
            decided_discard_q <= do_filter_discard;
            decided_end_q  <= do_end_generation;
            decided_tick_q <= decided_tick_next;
            decided_filter_clear_q    <= do_promote | do_filter_discard;
            decided_filter_none_q <= decided_filter_none_next;
            decided_accumulation_keep_q <= decided_accumulation_keep_next;
            decided_accumulation_none_q <= decided_accumulation_none_next;
            // P: valid bits
            filter_vld <= filter_vld_after;
            accumulation_vld <= accumulation_vld_after;
            // P: PHT write request (the AT entry that ended, or the
            // pattern the promote replaces)
            write_vld_q  <= decided_end_q | (decided_promote_q & write_source_vld);
        end // else (run)
        // S2: vectors and key of this event (decisions guard them)
        filter_hit_q  <= filter_hit;
        filter_victim_q  <= filter_victim;
        accumulation_hit_q  <= accumulation_hit;
        accumulation_victim_q  <= accumulation_victim;
        prev_region_tag_q    <= event_region_tag_q;
        prev_line_q    <= event_line_q;
        prev_history_set_q     <= event_history_set_q;
        prev_history_tag_q    <= event_history_tag_q;
        prev_line_onehot_q <= line_onehot_copies[FOOTPRINT_WIDTH-1:0];
        // S2: PHT lookup flops
        way_hit_q    <= way_hit;
        way_any_hit_q    <= |way_hit;
        way_first_line_q  <= way_first_line;
        way_second_line_q <= way_second_line;
        way_first_bank_q  <= way_first_bank;
        way_rest_mask_q   <= way_rest_mask;
        trigger_region_q    <= event_region_q;
        trigger_line_q      <= event_line_q;
        // P: data fields (valid bits guard them, S-6)
        for (entry_idx = 0; entry_idx < FILTER_TABLE_ENTRIES; entry_idx = entry_idx + 1) begin
            if (filter_set_now[entry_idx]) begin
                filter_region_tag[entry_idx*REGION_TAG_WIDTH +: REGION_TAG_WIDTH] <= prev_region_tag_q;
                filter_trigger_line[entry_idx*LINE_IN_REGION_WIDTH +: LINE_IN_REGION_WIDTH]              <= prev_line_q;
                filter_history_set[entry_idx*HISTORY_SET_WIDTH +: HISTORY_SET_WIDTH]              <= prev_history_set_q;
                filter_history_tag[entry_idx*HISTORY_TAG_WIDTH +: HISTORY_TAG_WIDTH]      <= prev_history_tag_q;
            end
        end // for entry_idx
        for (entry_idx = 0; entry_idx < ACCUMULATION_TABLE_ENTRIES; entry_idx = entry_idx + 1) begin
            if (accumulation_set_now[entry_idx]) begin
                accumulation_region_tag[entry_idx*REGION_TAG_WIDTH +: REGION_TAG_WIDTH] <= prev_region_tag_q;
                accumulation_trigger_line[entry_idx*LINE_IN_REGION_WIDTH +: LINE_IN_REGION_WIDTH]              <= promote_line;
                accumulation_history_set[entry_idx*HISTORY_SET_WIDTH +: HISTORY_SET_WIDTH]              <= promote_history_set;
                accumulation_history_tag[entry_idx*HISTORY_TAG_WIDTH +: HISTORY_TAG_WIDTH]      <= promote_history_tag;
                accumulation_footprint[entry_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH]       <= promote_line_onehot | prev_line_onehot_q;
            end
            else if (accumulation_tick_now[entry_idx]) begin
                accumulation_footprint[entry_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH] <=
                    accumulation_footprint[entry_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH] | prev_line_onehot_q;
            end
        end // for entry_idx
        write_set_q  <= write_source_set;
        write_tag_q <= write_source_tag;
        write_line_q    <= write_source_line;
        write_line_onehot_q <= write_source_line_onehot;
        write_above_q    <= write_source_above;
        write_footprint_q     <= write_source_footprint;
    end // always table_proc

    // ======================================================================
    // W1 (from the w_* flops): same-tag match of every PHT entry, the first
    // line (nearest after the trigger, else wrapping round) and the rest.
    // The write in W2 this cycle (x_*) lands before this one: its way is
    // compared with commit_tag_q instead of the table (forwarding).
    // ======================================================================
    always @* begin : write_match_proc
        integer entry_idx; // walks the PHT entries
        for (entry_idx = 0; entry_idx < HISTORY_SETS; entry_idx = entry_idx + 1) begin
            write_set_onehot[entry_idx] = (write_set_q == entry_idx[HISTORY_SET_WIDTH-1:0]);
        end // for entry_idx
        for (entry_idx = 0; entry_idx < HISTORY_ENTRIES; entry_idx = entry_idx + 1) begin
            if (commit_vld_q && commit_write[entry_idx]) begin
                write_tag_match[entry_idx] = (commit_tag_q == write_tag_q);
            end
            else begin
                write_tag_match[entry_idx] = history_vld[entry_idx]
                    & (history_tag[entry_idx*HISTORY_TAG_WIDTH +: HISTORY_TAG_WIDTH] == write_tag_q);
            end // else (from the table)
        end // for entry_idx
    end // always write_match_proc

    always @* begin : write_mask_proc
        write_lines   = write_footprint_q & ~write_line_onehot_q;
        write_lines_above = write_lines & write_above_q;
    end // always write_mask_proc

    // first and second line (order: above the trigger, then from line 0):
    // lowest and second lowest of the lines above and of those below, in
    // parallel, then a select
    assign write_lines_below = write_lines & ~write_above_q;
    l1d_pf3_ffs #(.WIDTH (FOOTPRINT_WIDTH)) u_write_above_first (
        .in_bits (write_lines_above), .lowest_onehot (write_lowest_above), .second_lowest_onehot (write_second_above),
        .any_set (write_any_above), .two_or_more_set (write_two_above)
    );
    l1d_pf3_ffs #(.WIDTH (FOOTPRINT_WIDTH)) u_write_below_first (
        .in_bits (write_lines_below), .lowest_onehot (write_lowest_below), .second_lowest_onehot (write_second_below),
        .any_set (write_any_below), .two_or_more_set ()
    );

    always @* begin : write_first_proc
        write_first_onehot  = write_any_above ? write_lowest_above : write_lowest_below;
        write_second_onehot = write_two_above  ? write_second_above
                    : (write_any_above ? write_lowest_below : write_second_below);
    end // always write_first_proc

    always @(posedge clk) begin : write_reg_proc
        if (rst) begin
            commit_vld_q    <= 1'b0;
            commit_set_go_q <= {HISTORY_SETS{1'b0}};
        end
        else begin
            commit_vld_q    <= write_vld_q;
            commit_set_go_q <= write_set_onehot & {HISTORY_SETS{write_vld_q}};
        end // else (rst)
        commit_tag_q   <= write_tag_q;
        commit_line_q   <= write_line_q;
        commit_rest_mask_q   <= write_lines & ~write_first_onehot;
        commit_first_onehot_q  <= write_first_onehot;
        commit_second_onehot_q <= write_second_onehot;
        commit_has_lines_q     <= write_any_above | write_any_below;
        commit_tag_match_q <= write_tag_match;
    end // always write_reg_proc

    // ---- W2: one-hot -> number (bit b of the number is the OR of the
    //      lines whose number has bit b set), the first line's bank;
    //      parallel with the way pick, only the write data ----
    always @* begin : commit_encode_proc
        integer bit_idx; // walks the pattern bits
        commit_first_line  = {LINE_IN_REGION_WIDTH{1'b0}};
        commit_second_line = {LINE_IN_REGION_WIDTH{1'b0}};
        for (bit_idx = 0; bit_idx < FOOTPRINT_WIDTH; bit_idx = bit_idx + 1) begin
            first_bit_number = bit_idx[LINE_IN_REGION_WIDTH-1:0];
            commit_first_line  = commit_first_line | ({LINE_IN_REGION_WIDTH{commit_first_onehot_q[bit_idx]}} & first_bit_number);
            second_bit_number = bit_idx[LINE_IN_REGION_WIDTH-1:0];
            commit_second_line = commit_second_line | ({LINE_IN_REGION_WIDTH{commit_second_onehot_q[bit_idx]}} & second_bit_number);
        end // for bit_idx
        commit_first_bank = {BANKS{1'b0}};
        for (bit_idx = 0; bit_idx < FOOTPRINT_WIDTH; bit_idx = bit_idx + 1) begin
            first_bank_idx = bit_idx[BANK_WIDTH-1:0];
            commit_first_bank[first_bank_idx] = commit_first_bank[first_bank_idx] | commit_first_onehot_q[bit_idx];
        end // for bit_idx
    end // always commit_encode_proc

    // ======================================================================
    // W2: per set, the way to write (same tag, else a free way, else the
    // ring way); only the W2 set is written
    // ======================================================================
    // The way that is not a tag match (first free way, else the ring way)
    // depends on flops only and is ready early; the same-tag ways (at most
    // one per set: a written tag always goes to its own way, A5, checked
    // under L1D_DEBUG) pick last: match OR 1 + 2:1 1 + set AND 1, instead
    // of a chain of "seen" gates over 2 x HISTORY_WAYS ways (rule T-9)
    genvar history_set_idx;  // generate index: PHT set
    genvar way_pick_copy_idx;  // generate index: way pick copy
    generate
        for (history_set_idx = 0; history_set_idx < HISTORY_SETS; history_set_idx = history_set_idx + 1) begin : g_way_set
            for (way_pick_copy_idx = 0; way_pick_copy_idx < WAY_PICK_COPIES; way_pick_copy_idx = way_pick_copy_idx + 1) begin : g_way_pick_copy
                if (way_pick_copy_idx == 0) begin : g_main
                    l1d_pf3_sms_way_pick #(.WAYS (HISTORY_WAYS)) u_way_pick (
                        .set_write    (commit_set_go_q[history_set_idx]),
                        .tag_match (commit_tag_match_q[history_set_idx*HISTORY_WAYS +: HISTORY_WAYS]),
                        .way_valid (history_vld[history_set_idx*HISTORY_WAYS +: HISTORY_WAYS]),
                        .ring_way_idx  (history_ring_way[history_set_idx*WAY_WIDTH +: WAY_WIDTH]),
                        .way_write (commit_write_copies[history_set_idx*HISTORY_WAYS +: HISTORY_WAYS]),
                        .ring_advance  (commit_ring_advance[history_set_idx])
                    );
                end
                else begin : g_extra
                    l1d_pf3_sms_way_pick #(.WAYS (HISTORY_WAYS)) u_way_pick (
                        .set_write    (commit_set_go_q[history_set_idx]),
                        .tag_match (commit_tag_match_q[history_set_idx*HISTORY_WAYS +: HISTORY_WAYS]),
                        .way_valid (history_vld[history_set_idx*HISTORY_WAYS +: HISTORY_WAYS]),
                        .ring_way_idx  (history_ring_way[history_set_idx*WAY_WIDTH +: WAY_WIDTH]),
                        .way_write (commit_write_copies[way_pick_copy_idx*HISTORY_ENTRIES
                                               + history_set_idx*HISTORY_WAYS +: HISTORY_WAYS]),
                        .ring_advance  ()
                    );
                end // else (extra copy)
            end // for way_pick_copy_idx
        end // for history_set_idx
    endgenerate
    assign commit_write = commit_write_copies[HISTORY_ENTRIES-1:0];


    always @(posedge clk) begin : history_proc
        integer entry_idx; // walks the PHT entries
        integer set_idx; // walks the PHT sets
        if (rst) begin
            history_vld <= {HISTORY_ENTRIES{1'b0}};
            history_ring_way <= {(HISTORY_SETS*WAY_WIDTH){1'b0}};
        end
        else begin
            for (entry_idx = 0; entry_idx < HISTORY_ENTRIES; entry_idx = entry_idx + 1) begin
                if (commit_write[entry_idx]) begin
                    history_vld[entry_idx] <= 1'b1;
                end
            end // for entry_idx
            for (set_idx = 0; set_idx < HISTORY_SETS; set_idx = set_idx + 1) begin
                if (commit_ring_advance[set_idx]) begin
                    history_ring_way[set_idx*WAY_WIDTH +: WAY_WIDTH] <=
                        history_ring_way[set_idx*WAY_WIDTH +: WAY_WIDTH] + 1'b1;
                end
            end // for set_idx
        end // else (run)
        for (entry_idx = 0; entry_idx < HISTORY_ENTRIES; entry_idx = entry_idx + 1) begin
            if (commit_write[entry_idx]) begin
                history_tag[entry_idx*HISTORY_TAG_WIDTH +: HISTORY_TAG_WIDTH]  <= commit_tag_q;
                history_trigger_line[entry_idx*LINE_IN_REGION_WIDTH +: LINE_IN_REGION_WIDTH]         <= commit_line_q;
                history_first_line[entry_idx*LINE_IN_REGION_WIDTH +: LINE_IN_REGION_WIDTH]        <= commit_first_line;
                history_second_line[entry_idx*LINE_IN_REGION_WIDTH +: LINE_IN_REGION_WIDTH]       <= commit_second_line;
                history_first_bank[entry_idx*BANKS +: BANKS]              <= commit_first_bank;
                history_has_lines[entry_idx]                          <= commit_has_lines_q;
            end
        end // for entry_idx
        // the pattern, in two halves, each from its own way pick copy
        for (entry_idx = 0; entry_idx < HISTORY_ENTRIES; entry_idx = entry_idx + 1) begin
            if (commit_write_copies[HISTORY_ENTRIES + entry_idx]) begin
                history_rest_mask[entry_idx*FOOTPRINT_WIDTH +: FOOTPRINT_HALF] <= commit_rest_mask_q[FOOTPRINT_HALF-1:0];
            end
            if (commit_write_copies[2*HISTORY_ENTRIES + entry_idx]) begin
                history_rest_mask[entry_idx*FOOTPRINT_WIDTH + FOOTPRINT_HALF +: FOOTPRINT_WIDTH - FOOTPRINT_HALF]
                    <= commit_rest_mask_q[FOOTPRINT_WIDTH-1:FOOTPRINT_HALF];
            end
        end // for entry_idx
    end // always history_proc


endmodule

`default_nettype wire
`endif // L1D_PF3_SMS_CORE_V
