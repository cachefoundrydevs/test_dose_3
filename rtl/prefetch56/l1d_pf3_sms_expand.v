// ==========================================================================
// l1d_pf3_sms_expand.v - SMS expander, 3-cycle version: footprint -> one
//                        line request per cycle
// ==========================================================================
// IN SIMPLE WORDS : when the core finds a learned footprint for a new
//   region it hands over the region, the first line to fetch (nearest
//   after the trigger) and the other lines. The first line becomes the
//   candidate at once (direct) when the expander is idle; the other lines
//   wait in a slot (up to EXPAND_SLOTS footprints) and come out one by
//   one, nearest after the trigger first, then wrapping round the region
//   (the same order as l1d_pf_sms_expand). If the expander is busy the
//   first line waits in the slot too ("first pending") and still comes
//   out first. Bank credits are checked by l1d_pf3_rank.
//
// STAGES (one clock each):
//   S2  scan: the slot picked one cycle before gives its next line (kept
//       ready in the slot as a one-hot, so this is a 4:1 select) -> scan
//       offer flops; direct allowed? -> flop
//   S3  offer (cand_*, from flops): the scan offer, else the direct first
//       line of the core's footprint (load_*, from the core's flops);
//       slot load (the rest of the footprint)
//   X0  scan pick (round robin over the slots), one cycle ahead, flops;
//       each slot finds its next line again in the background (from its
//       own flops) when it gives one.
//
// INSTANTIATED BY : l1d_prefetch_unit, instance u_sms_expand, 1 copy.
//
// PARAMETERS:
//   name          default unit   meaning
//   BANKS            4       banks  cache banks (bank = line bits [1:0])
//   LINE_ADDR_WIDTH        58      bits   cache line address
//   REGION_NUMBER_WIDTH  45      bits   region number
//   LINE_IN_REGION_WIDTH         5       bits   line in region
//   EXPAND_SLOTS  4       slots  footprints in progress (>= 2)
//
// PORTS (default widths):
//   clk, rst, pf_enable   in  1     clock, reset, on / off (off empties)
//   load_valid            in  1     S3: a footprint for a trigger
//   load_region           in  45    its region
//   load_trigger_line             in  5     trigger line
//   load_first_line            in  5     first line to fetch
//   load_first_bank_onehot       in  4     its bank, one-hot
//   load_second_line           in  5     the line after the first
//   load_rest_mask             in  32    the other lines
//   held                  in  1     rank still holds the SMS offer
//   candidate_valid/_line/_bank out 1/58/4  S3 offer (2:1 select of flops)
//   candidate_valid_data         out 1     the same valid from its own offer flop
//                                   copy, for the rank's wide data selects
//                                   (fanout split, T-6)
//   candidate_line_scan        out 58    the scan offer's line (flops)
//   candidate_line_direct      out 58    the direct offer's line (the load)
//   candidate_pick_scan        out 1     1 = candidate_line is candidate_line_scan (own
//                                   offer flop copy): the rank compares
//                                   both lines and picks last
//
// WORKED EXAMPLE (region R, trigger 0, footprint {3, 6}, idle):
//   S3: load_first_line 3 -> offer R:3 (direct), the slot gets lines {6} with
//   next line 6 (load_second_line); the scan picks the slot and offers R:6
//   when the place is free; nothing is left, the slot is freed.
//
// LOGIC LEVELS (T-9, estimate): S3 offer: load_valid 2 (core) + AND 1 +
//   select 1; slot load: slot_vld set 4, data written by a free slot
//   every cycle (select = the slot_vld flop, 1); slot pending / next
//   line built for both direct_go values, direct_go picks last (1); scan: 4:1 select 2 +
//   encode 2 ->
//   flop; slot next line: second-in-order straight from the flops,
//   32-bit first / second set 6 + 3:1 select 2 = 8 (no mask level);
//   X0 pick 4.
//
// ASSUMPTIONS (V-9.2): A1 EXPAND_SLOTS >= 2. A3 a slot holds the lines
//   still to send; its next line is the first of them in the order
//   (nearest above the trigger, then from line 0, the same as
//   l1d_pf_sms_expand; checked under L1D_DEBUG). A2 a footprint that finds no
//   free slot keeps only its direct first line (the slot part is dropped:
//   a hint, as A4 of l1d_pf_sms_expand).
// ==========================================================================
`ifndef L1D_PF3_SMS_EXPAND_V
`define L1D_PF3_SMS_EXPAND_V
`default_nettype none

module l1d_pf3_sms_expand #(
    // ---- parameters first, each with its default (V-7.10) ----
    parameter BANKS           = 4,  // default 4 banks
    parameter LINE_ADDR_WIDTH       = 58, // default 58 bits: cache line address
    parameter REGION_NUMBER_WIDTH = 45, // default 45 bits: region number
    parameter LINE_IN_REGION_WIDTH        = 5,  // default 5 bits: line in region
    parameter EXPAND_SLOTS = 4   // default 4 slots
) (
    // ---- clock and reset ----
    input  wire                      clk,             // clock
    input  wire                      rst,             // sync reset, high
    input  wire                      pf_enable,       // 1 = on
    // ---- footprint from the core (S3, from the core's flops) ----
    input  wire                      load_valid,      // footprint
    input  wire [REGION_NUMBER_WIDTH-1:0]   load_region,     // 45 bits
    input  wire [LINE_IN_REGION_WIDTH-1:0]          load_trigger_line,       // 5 bits
    input  wire [LINE_IN_REGION_WIDTH-1:0]          load_first_line,      // 5 bits
    input  wire [BANKS-1:0]             load_first_bank_onehot, // 4: one-hot
    input  wire [LINE_IN_REGION_WIDTH-1:0]          load_second_line,     // 5 bits
    input  wire [(1<<LINE_IN_REGION_WIDTH)-1:0]     load_rest_mask,       // 32 bits
    // ---- rank ----
    input  wire                      offer_held,            // offer still held
    // ---- offer (S3) ----
    output wire                      candidate_valid,      // offer
    output wire [LINE_ADDR_WIDTH-1:0]         candidate_line,       // 58 bits
    output reg  [BANKS-1:0]             candidate_bank,       // 4: one-hot
    output wire                      candidate_valid_data,   // offer, data copy
    output wire [LINE_ADDR_WIDTH-1:0]         candidate_line_scan,  // 58 bits
    output wire [LINE_ADDR_WIDTH-1:0]         candidate_line_direct,// 58 bits
    output wire                      candidate_pick_scan   // 1 = scan line
);

    // ---- local constants (value at the default) ----
    localparam FOOTPRINT_WIDTH = (1 << LINE_IN_REGION_WIDTH);              // 32 bits
    localparam NUM_SLOTS        = EXPAND_SLOTS;              // 4 slots
    localparam PAD_WIDTH     = LINE_ADDR_WIDTH - REGION_NUMBER_WIDTH - LINE_IN_REGION_WIDTH; // 8 bits
    localparam BANK_WIDTH    = $clog2(BANKS);                // 2 bits
    // copies of the scan offer flop (fanout split, T-6): 0 = candidate_valid
    // (rank control, offer_slot_free), 1 = candidate_line select, 2 = candidate_bank
    // select, 3 = candidate_valid_data (rank line / hold selects), 4 =
    // candidate_pick_scan (the rank's compare selects)
    localparam NUM_SCAN_OFFER_COPIES      = 5;                         // 5 copies

    // ---- slots ----
    reg  [NUM_SLOTS-1:0]              slot_vld;     // 4: in use
    reg  [NUM_SLOTS*REGION_NUMBER_WIDTH-1:0] slot_region;  // 4 x 45
    reg  [NUM_SLOTS*FOOTPRINT_WIDTH-1:0]    slot_pend;    // 4 x 32: lines still to send
    reg  [NUM_SLOTS*FOOTPRINT_WIDTH-1:0]    slot_above_trigger;    // 4 x 32: lines > trigger
    reg  [NUM_SLOTS*FOOTPRINT_WIDTH-1:0]    slot_next_onehot;    // 4 x 32: next line, one-hot

    // ---- slot next line, found again in the background ----
    wire [NUM_SLOTS*FOOTPRINT_WIDTH-1:0]    after_next_pend;   // 4 x 32: pend without next
    wire [NUM_SLOTS*FOOTPRINT_WIDTH-1:0]    after_next_onehot;   // 4 x 32: next after that
    wire [NUM_SLOTS-1:0]              after_next_empty;  // 4: nothing left after next

    // ---- load (S3) ----
    reg  [NUM_SLOTS-1:0]              free_slot_onehot;     // 4: slot to load
    reg                        free_slot_seen;    // a free slot exists
    reg  [FOOTPRINT_WIDTH-1:0]       load_above_trigger;    // 32: lines above the trigger
    reg  [LINE_IN_REGION_WIDTH-1:0]           bit_number;   // scratch: load bit number
    reg  [LINE_IN_REGION_WIDTH-1:0]           scan_bit_number; // scratch: scan bit number
    wire [FOOTPRINT_WIDTH-1:0]       first_line_onehot;     // 32: first line, one-hot
    wire [FOOTPRINT_WIDTH-1:0]       second_line_onehot;    // 32: second line, one-hot
    reg                        direct_ok_q;  // S2 -> S3: direct allowed
    wire                       direct_go;    // the first line goes direct
    wire                       load_slot;    // a slot is loaded

    // ---- scan ----
    reg  [NUM_SLOTS-1:0]              round_robin_mask_q;    // 4: slots after the last
    reg  [NUM_SLOTS-1:0]              scan_sel_q;        // 4: picked slot
    reg                        scan_sel_vld_q;    // a slot is picked
    reg  [NUM_SLOTS-1:0]              scan_after_mask;    // 4
    reg  [NUM_SLOTS-1:0]              scan_search_base;    // 4
    reg  [NUM_SLOTS-1:0]              scan_pick_onehot;     // 4
    reg  [NUM_SLOTS-1:0]              scan_mask_next;   // 4
    reg                        scan_pick_seen;    // scratch
    reg                        scan_slot_vld;       // picked slot in use
    reg  [REGION_NUMBER_WIDTH-1:0]    scan_region;    // 45
    reg  [FOOTPRINT_WIDTH-1:0]       scan_next_onehot;      // 32: its next line, one-hot
    reg  [LINE_IN_REGION_WIDTH-1:0]           scan_line;    // 5: the line it asks
    wire                       offer_slot_free;    // the offer place is free
    wire                       scan_take;    // the scan makes an offer
    wire                       scan_ok;      // the scan makes an offer if
                                             //   no direct offer is in S3
    // each slot's next pending / next line for both values of the late
    // direct_go (_dg: a direct offer in S3, _nd: none), picked last
    reg  [NUM_SLOTS*FOOTPRINT_WIDTH-1:0]    pend_if_direct;      // 4 x 32
    reg  [NUM_SLOTS*FOOTPRINT_WIDTH-1:0]    pend_if_no_direct;      // 4 x 32
    reg  [NUM_SLOTS*FOOTPRINT_WIDTH-1:0]    next_if_direct;      // 4 x 32
    reg  [NUM_SLOTS*FOOTPRINT_WIDTH-1:0]    next_if_no_direct;      // 4 x 32
    wire [NUM_SLOTS*FOOTPRINT_WIDTH-1:0]    pend_picked;    // 4 x 32: picked by direct_go
    wire [NUM_SLOTS*FOOTPRINT_WIDTH-1:0]    next_picked;    // 4 x 32: picked by direct_go
    reg                        scan_offer_q;     // S2 -> S3: scan offer
                                             //   (scan_ok, checks)
    wire [NUM_SCAN_OFFER_COPIES-1:0]            scan_offer_copies;    // 5: copies of scan_offer_q
    reg  [REGION_NUMBER_WIDTH-1:0]    scan_region_q;   // 45
    reg  [LINE_IN_REGION_WIDTH-1:0]           scan_line_q;     // 5

    // ======================================================================
    // X0 (background): per slot, the next line after the current one
    // (nearest above the trigger, else the lowest), from the slot's flops
    // ======================================================================
    genvar search_slot_idx; // generate index: slot
    generate
        for (search_slot_idx = 0; search_slot_idx < NUM_SLOTS; search_slot_idx = search_slot_idx + 1) begin : g_slot_next_search
            // order of the lines: above the trigger (ascending), then the
            // rest (ascending). slot_next_onehot is the first pending line in that
            // order (A3), so the line after it is the second one: found
            // straight from the pending / above flops (lowest and second
            // lowest of each half in parallel), not after removing the
            // next line first (rule T-9)
            wire [FOOTPRINT_WIDTH-1:0] pend_above_trigger; // 32: pending, above trigger
            wire [FOOTPRINT_WIDTH-1:0] pend_below_trigger; // 32: pending, the others
            // lowest_above is read only by the L1D_DEBUG check (A3)
            /* verilator lint_off UNUSEDSIGNAL */
            wire [FOOTPRINT_WIDTH-1:0] lowest_above;  // 32: lowest above
            /* verilator lint_on UNUSEDSIGNAL */
            wire [FOOTPRINT_WIDTH-1:0] second_lowest_above; // 32: second lowest above
            wire [FOOTPRINT_WIDTH-1:0] lowest_below;  // 32: lowest of the others
            wire [FOOTPRINT_WIDTH-1:0] second_lowest_below; // 32: second lowest of them
            wire                 any_above;  // a pending line above
            wire                 two_above;  // two or more above
            wire                 any_below;  // a pending line below
            wire                 two_below;  // two or more below
            assign pend_above_trigger = slot_pend[search_slot_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH]
                                & slot_above_trigger[search_slot_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH];
            assign pend_below_trigger = slot_pend[search_slot_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH]
                                & ~slot_above_trigger[search_slot_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH];
            l1d_pf3_ffs #(.WIDTH (FOOTPRINT_WIDTH)) u_above_first_set (
                .in_bits (pend_above_trigger), .lowest_onehot (lowest_above), .second_lowest_onehot (second_lowest_above),
                .any_set (any_above), .two_or_more_set (two_above)
            );
            l1d_pf3_ffs #(.WIDTH (FOOTPRINT_WIDTH)) u_below_first_set (
                .in_bits (pend_below_trigger), .lowest_onehot (lowest_below), .second_lowest_onehot (second_lowest_below),
                .any_set (any_below), .two_or_more_set (two_below)
            );
            assign after_next_pend[search_slot_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH] =
                slot_pend[search_slot_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH]
                & ~slot_next_onehot[search_slot_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH];
            assign after_next_onehot[search_slot_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH] =
                two_above ? second_lowest_above : (any_above ? lowest_below : second_lowest_below);
            // no line is left after this one: at most one pending
            assign after_next_empty[search_slot_idx] = ~(two_above | two_below
                                           | (any_above & any_below));
        end // for search_slot_idx
    endgenerate

    // ======================================================================
    // load (S3): first free slot; the first line goes direct when allowed
    // ======================================================================
    assign direct_go = load_valid & direct_ok_q;
    assign first_line_onehot  = {{(FOOTPRINT_WIDTH-1){1'b0}}, 1'b1} << load_first_line;
    assign second_line_onehot = {{(FOOTPRINT_WIDTH-1){1'b0}}, 1'b1} << load_second_line;

    always @* begin : free_slot_proc
        integer slot_idx; // walks the slots
        integer bit_idx;  // walks the pattern bits
        free_slot_onehot  = {NUM_SLOTS{1'b0}};
        free_slot_seen = 1'b0;
        for (slot_idx = 0; slot_idx < NUM_SLOTS; slot_idx = slot_idx + 1) begin
            if (!slot_vld[slot_idx] && !free_slot_seen) begin
                free_slot_onehot[slot_idx] = 1'b1;
                free_slot_seen          = 1'b1;
            end
        end // for slot_idx
        for (bit_idx = 0; bit_idx < FOOTPRINT_WIDTH; bit_idx = bit_idx + 1) begin
            bit_number         = bit_idx[LINE_IN_REGION_WIDTH-1:0];
            load_above_trigger[bit_idx] = (bit_number > load_trigger_line);
        end // for bit_idx
    end // always free_slot_proc
    // a slot is needed for the rest, or for everything when not direct
    // (per slot it is used with free_slot_onehot, which already means a free slot
    // exists, so free_slot_seen is not on the write-enable path)
    assign load_slot = load_valid & pf_enable
                       & ((|load_rest_mask) | ~direct_ok_q);

    // ======================================================================
    // X0: round-robin pick of a slot that has lines left (one cycle ahead)
    // ======================================================================
    always @* begin : scan_pick_proc
        integer slot_idx; // walks the slots
        scan_after_mask = slot_vld & round_robin_mask_q;
        scan_search_base = (|scan_after_mask) ? scan_after_mask : slot_vld;
        scan_pick_onehot  = {NUM_SLOTS{1'b0}};
        scan_pick_seen = 1'b0;
        for (slot_idx = 0; slot_idx < NUM_SLOTS; slot_idx = slot_idx + 1) begin
            if (scan_search_base[slot_idx] && !scan_pick_seen) begin
                scan_pick_onehot[slot_idx] = 1'b1;
                scan_pick_seen          = 1'b1;
            end
        end // for slot_idx
        scan_mask_next = {NUM_SLOTS{1'b0}};
        scan_pick_seen  = 1'b0;
        for (slot_idx = 0; slot_idx < NUM_SLOTS; slot_idx = slot_idx + 1) begin
            scan_mask_next[slot_idx] = scan_pick_seen;
            scan_pick_seen            = scan_pick_seen | scan_pick_onehot[slot_idx];
        end // for slot_idx
    end // always scan_pick_proc

    // ======================================================================
    // S2 scan: the picked slot's next line (4:1 select of flops)
    // ======================================================================
    always @* begin : scan_read_proc
        integer slot_idx; // walks the slots
        integer bit_idx;  // walks the pattern bits
        scan_slot_vld    = 1'b0;
        scan_region = {REGION_NUMBER_WIDTH{1'b0}};
        scan_next_onehot   = {FOOTPRINT_WIDTH{1'b0}};
        for (slot_idx = 0; slot_idx < NUM_SLOTS; slot_idx = slot_idx + 1) begin
            scan_slot_vld    = scan_slot_vld | (slot_vld[slot_idx] & scan_sel_q[slot_idx]);
            scan_region = scan_region | ({REGION_NUMBER_WIDTH{scan_sel_q[slot_idx]}}
                        & slot_region[slot_idx*REGION_NUMBER_WIDTH +: REGION_NUMBER_WIDTH]);
            scan_next_onehot   = scan_next_onehot | ({FOOTPRINT_WIDTH{scan_sel_q[slot_idx]}}
                        & slot_next_onehot[slot_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH]);
        end // for slot_idx
        // one-hot -> number
        scan_line = {LINE_IN_REGION_WIDTH{1'b0}};
        for (bit_idx = 0; bit_idx < FOOTPRINT_WIDTH; bit_idx = bit_idx + 1) begin
            scan_bit_number = bit_idx[LINE_IN_REGION_WIDTH-1:0];
            scan_line  = scan_line | ({LINE_IN_REGION_WIDTH{scan_next_onehot[bit_idx]}} & scan_bit_number);
        end // for bit_idx
    end // always scan_read_proc

    // a new offer only when the place is free (no offer in S3, none held)
    assign offer_slot_free = ~candidate_valid & ~offer_held;
    // the S3 direct offer (direct_go, late: core load_valid) is the last
    // input of scan_take; scan_ok is from flops
    assign scan_ok   = scan_sel_vld_q & scan_slot_vld & ~scan_offer_q & ~offer_held & pf_enable;
    assign scan_take = scan_ok & ~direct_go;

    // ======================================================================
    // S3: the offer
    // ======================================================================
    assign candidate_valid    = scan_offer_copies[0] | direct_go;
    assign candidate_valid_data = scan_offer_copies[3] | direct_go;
    assign candidate_line  = scan_offer_copies[1] ? {{PAD_WIDTH{1'b0}}, scan_region_q, scan_line_q}
                                 : {{PAD_WIDTH{1'b0}}, load_region, load_first_line};
    // both possible lines and the select copy, for the rank's compares:
    // candidate_line == (candidate_pick_scan ? scan : direct) always
    assign candidate_line_scan   = {{PAD_WIDTH{1'b0}}, scan_region_q, scan_line_q};
    assign candidate_line_direct = {{PAD_WIDTH{1'b0}}, load_region, load_first_line};
    assign candidate_pick_scan   = scan_offer_copies[4];

    always @* begin : candidate_bank_proc
        integer bank_idx; // walks the banks
        for (bank_idx = 0; bank_idx < BANKS; bank_idx = bank_idx + 1) begin
            candidate_bank[bank_idx] = scan_offer_copies[2]
                ? (scan_line_q[BANK_WIDTH-1:0] == bank_idx[BANK_WIDTH-1:0])
                : load_first_bank_onehot[bank_idx];
        end // for bank_idx
    end // always candidate_bank_proc

    // the next pending / next line of each slot, for both direct_go cases:
    //   free slot: takes the load (direct: the rest, second next; else
    //   first line pending, first next); busy slot picked by the scan:
    //   the line goes (only when no direct offer); else unchanged
    always @* begin : slot_next_proc
        integer slot_idx; // walks the slots
        for (slot_idx = 0; slot_idx < NUM_SLOTS; slot_idx = slot_idx + 1) begin
            if (!slot_vld[slot_idx]) begin
                pend_if_direct[slot_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH] = load_rest_mask;
                next_if_direct[slot_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH] = second_line_onehot;
                pend_if_no_direct[slot_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH] = load_rest_mask | first_line_onehot;
                next_if_no_direct[slot_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH] = first_line_onehot;
            end
            else begin
                pend_if_direct[slot_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH] =
                    slot_pend[slot_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH];
                next_if_direct[slot_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH] =
                    slot_next_onehot[slot_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH];
                if (scan_ok && scan_sel_q[slot_idx]) begin
                    pend_if_no_direct[slot_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH] =
                        after_next_pend[slot_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH];
                    next_if_no_direct[slot_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH] =
                        after_next_onehot[slot_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH];
                end
                else begin
                    pend_if_no_direct[slot_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH] =
                        slot_pend[slot_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH];
                    next_if_no_direct[slot_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH] =
                        slot_next_onehot[slot_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH];
                end // else (not scanned)
            end // else (busy slot)
        end // for slot_idx
    end // always slot_next_proc

    // the direct_go select, one kept-hierarchy 2:1 per slot and field, so
    // the tool keeps it the last gate (direct_go is the late core bit)
    genvar mux_slot_idx; // slot
    generate
        for (mux_slot_idx = 0; mux_slot_idx < NUM_SLOTS; mux_slot_idx = mux_slot_idx + 1) begin : g_direct_go_mux
            l1d_pf3_mux2 #(.WIDTH (FOOTPRINT_WIDTH)) u_pend_mux (
                .sel (direct_go),
                .value_if_sel (pend_if_direct[mux_slot_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH]),
                .value_if_not_sel (pend_if_no_direct[mux_slot_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH]),
                .selected_value (pend_picked[mux_slot_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH])
            );
            l1d_pf3_mux2 #(.WIDTH (FOOTPRINT_WIDTH)) u_next_mux (
                .sel (direct_go),
                .value_if_sel (next_if_direct[mux_slot_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH]),
                .value_if_not_sel (next_if_no_direct[mux_slot_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH]),
                .selected_value (next_picked[mux_slot_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH])
            );
        end // for mux_slot_idx
    endgenerate

    // ======================================================================
    // clocked state: slots, scan pick, offer flops
    // ======================================================================
    // the offer flop copies: same reset and data as scan_offer_q, kept
    // hierarchy so synthesis does not merge them
    l1d_pf3_rep #(.WIDTH(NUM_SCAN_OFFER_COPIES), .HAS_RESET(1), .HAS_LOAD_EN(0)) u_scan_offer_reg (
        .clk (clk),
        .rst (rst | ~pf_enable),
        .load_en  (1'b1),
        .stage_value   ({NUM_SCAN_OFFER_COPIES{scan_take}}),
        .copy_q   (scan_offer_copies)
    );

    always @(posedge clk) begin : slot_state_proc
        integer slot_idx; // walks the slots
        if (rst || !pf_enable) begin
            slot_vld    <= {NUM_SLOTS{1'b0}};
            scan_sel_vld_q   <= 1'b0;
            scan_sel_q       <= {NUM_SLOTS{1'b0}};
            round_robin_mask_q   <= {NUM_SLOTS{1'b1}};
            scan_offer_q    <= 1'b0;
            direct_ok_q <= 1'b0;
        end
        else begin
            // S3: load a footprint into the free slot
            for (slot_idx = 0; slot_idx < NUM_SLOTS; slot_idx = slot_idx + 1) begin
                if (load_slot && free_slot_onehot[slot_idx]) begin
                    slot_vld[slot_idx] <= 1'b1;
                end
            end // for slot_idx
            // S2: the scan takes one line of its slot; the slot is freed
            // when no line is left after it
            for (slot_idx = 0; slot_idx < NUM_SLOTS; slot_idx = slot_idx + 1) begin
                if (scan_take && scan_sel_q[slot_idx] && after_next_empty[slot_idx]) begin
                    slot_vld[slot_idx] <= 1'b0;
                end
            end // for slot_idx
            // the pick holds while the offer place is busy
            if (!scan_sel_vld_q || scan_take) begin
                scan_sel_vld_q <= |slot_vld;
                scan_sel_q     <= scan_pick_onehot;
                if (|slot_vld) begin
                    round_robin_mask_q <= scan_mask_next;
                end
            end // if (pick)
            scan_offer_q    <= scan_take;
            // a direct offer in S3 needs the place free now and no scan
            // offer (the scan only runs with a picked slot)
            direct_ok_q <= offer_slot_free & ~scan_sel_vld_q;
        end // else (run)
        scan_region_q <= scan_region;
        scan_line_q   <= scan_line;
        // slot data (slot_vld guards it). A free slot takes the load values
        // every cycle (early write, rule T-6): only slot_vld needs the late
        // "load this slot" decision; a free slot is never scanned (scan_take
        // needs the picked slot valid), so the select is the slot_vld flop
        for (slot_idx = 0; slot_idx < NUM_SLOTS; slot_idx = slot_idx + 1) begin
            if (!slot_vld[slot_idx]) begin
                slot_region[slot_idx*REGION_NUMBER_WIDTH +: REGION_NUMBER_WIDTH] <= load_region;
                slot_above_trigger[slot_idx*FOOTPRINT_WIDTH +: FOOTPRINT_WIDTH]         <= load_above_trigger;
            end
        end // for slot_idx
        // pending / next line: both direct_go cases are ready, direct_go
        // picks last (rule T-9, kept-hierarchy selects below)
        slot_pend <= pend_picked;
        slot_next_onehot <= next_picked;
    end // always slot_state_proc


endmodule

`default_nettype wire
`endif // L1D_PF3_SMS_EXPAND_V
