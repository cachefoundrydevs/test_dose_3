// ============================================================================
// l1d_victim_cache.v  -  the victim cache of one bank
// ============================================================================
// IN SIMPLE WORDS
//   When the cache needs room for a new line it throws one old line out (the "victim"). Instead of losing it, the
//   victim goes into this small fully-associative buffer of VC_SLOTS (8) slots. If the CPU asks for that line soon
//   again (a conflict miss), it is found here and swapped back - much faster than a trip to memory. Slots can hold
//   clean or dirty lines (a design rule). The victim cache knows nothing about ways: Stage 1 picks the victim way,
//   this unit only says which SLOT will take it.
//
// THE SLOT STATES  
//   FREE     empty
//   VALID    holds an evicted line (dty = dirty). A hit on it starts a SWAP back into the cache.
//   MOVING   the line was copied into an MSHR entry for a swap back; the slot is RESERVED for the victim of that install.
//            Requests that need it wait (seat state WANY) until the MSHR entry is freed.
//   WBPEND   a DIRTY line being written to memory. It can still be found: loads are answered from it. It is freed only by
//            the AXI B response; store-class requests wait for it (seat state WVC).
//
//     insert (victim)            hit + swap                swap installed         dirty + (no free slot or drain)
//   FREE ----------------> VALID ----------> MOVING ----------------> FREE         VALID ----------------> WBPEND
//                                              (release_valid if the install had no victim)        --B response--> FREE
//
// THE OPERATIONS (all requested by the bank pipeline)
//   lookup      Stage 2: is the missing line here? (combinational: a CAM + priority encoder)
//   alloc query Stage 1: which slot will take a victim? A FREE slot, else the OLDEST clean VALID slot (its line is simply
//               dropped: memory already has it). victim_slot_available = 0 when neither exists -> the refill token is held.
//   insert      Stage 2: put a victim (or a flush / clean line) into the chosen slot
//   swap start  Stage 2: a hit on a VALID slot starts a swap -> MOVING
//   release     Stage 2: a swap installed into an empty way, so the MOVING slot gets no victim -> FREE
//   drain       flush / clean: drop clean lines, write back dirty ones
//
// v2 (MESI and snoops)
//   Every slot keeps a "shared" bit (the line was S), so a swap back installs S. A snoop that finds a VALID slot acts on
//   it in Stage 2: invalidate -> the slot becomes FREE (a dirty line's data goes out in the answer); read -> the slot stays
//   VALID, now shared and clean. The snooped slot is kept out of the writeback and victim choices in that cycle, like a
//   slot starting a swap. A snoop never touches a MOVING or WBPEND slot: it waits for the install or the B response.
//
// WRITEBACK ENGINE
//   When no slot is FREE (or while draining) the first VALID dirty slot becomes WBPEND and its line is sent on the
//   bank's write channel (AXI AW + W burst). Slots inserted directly as WBPEND (flush / clean) are sent the same way. One
//   line is handed over at a time; several may wait for their B responses. A B response frees the slot and pulses
//   slot_freed_pulses, which wakes the requests waiting for it. Write-back order is fixed priority (lowest slot first).
//
// PORTS (new name, old name, meaning)
//   lookup_line_addr                     (was lk_line)                  line address looked up
//   lookup_hit                           (was lk_hit)                   the line is in a slot
//   lookup_slot                          (was lk_slot)                  number of that slot
//   lookup_slot_state                    (was lk_state)                 state of that slot (VC_SLOT_FREE / VC_SLOT_VALID / VC_SLOT_MOVING / VC_SLOT_WB_PEND)
//   lookup_line_data                     (was lk_data)                  line data of that slot
//   lookup_dirty                         (was lk_dirty)                 that line is dirty
//   lookup_shared                        (was lk_shared)                that line was shared
//   victim_slot_available                (was al_ok)                    a slot can take the next victim
//   victim_slot_index                    (was al_slot)                  number of that slot
//   insert_valid                         (was ins_valid)                put a line into a slot
//   insert_slot                          (was ins_slot)                 slot to use
//   insert_line_addr                     (was ins_line)                 line address
//   insert_line_data                     (was ins_data)                 line data
//   insert_dirty                         (was ins_dirty)                the line is dirty
//   insert_shared                        (was ins_shared)               the line was shared
//   insert_as_writeback_pending          (was ins_wbpend)               flush/clean: write the line back at once
//   swap_start_valid                     (was swap_start)               a hit starts a swap back into the cache
//   swap_start_slot                      (was swap_slot)                slot of that swap
//   release_valid                        (was rel_valid)                a swap installed into an empty way: free the reserved slot
//   release_slot                         (was rel_slot)                 slot to free
//   snoop_hit_valid                      (was snp_valid)                a snoop hit a VALID slot
//   snoop_hit_slot                       (was snp_slot)                 that slot
//   snoop_invalidate                     (was snp_inv)                  1 = invalidate (slot becomes free), 0 = read (slot becomes shared and clean)
//   drain_enable                         (was drain)                    flush/clean: drop clean lines, write back dirty ones
//   writeback_req_valid                  (was wr_valid)                 a line is offered on the bank's write channel
//   writeback_req_ready                  (was wr_ready)                 the write channel takes it
//   writeback_req_line_addr              (was wr_line)                  line address to write
//   writeback_req_slot_id                (was wr_sub)                   slot number, sent as the AXI id
//   writeback_req_data                   (was wr_data)                  line data to write
//   writeback_done_valid                 (was b_valid)                  the AXI write response for a slot arrived
//   writeback_done_slot_id               (was b_sub)                    slot number from the AXI id
//   all_slots_free                       (was empty)                    every slot is free
//   slot_freed_pulses                    (was freed)                    one bit per slot: it became free
//   writeback_pending_mask               (new, cache_v7 R2)             one bit per slot: WBPEND (write-back not yet acknowledged)
//   slot_line_addr_flat                  (new, cache_v7 R2)             line address of every slot (for the snoop hold)
//   R2 (L1 <-> L2 document, write-back first): a "clean" walk keeps the line in the arrays (M -> E) AND puts a copy in a
//   WBPEND slot, so a snoop would hit the arrays and answer before the write-back ack. l1d_snoop_buf therefore holds a
//   snoop while a WBPEND slot holds its line (these two outputs), until the ack frees the slot.
//
// VERILOG WORDS USED IN THIS FILE
//   reg [2:0] st [0:SLOTS-1]   arrays with one entry per slot: st = state, la = line address, dty = dirty, shr = shared,
//                          iss = writeback already handed over, dmem = the 512-bit line (no reset; st says what is valid)
//   output reg slot_freed_pulses   a register: a one-cycle pulse per freed slot
// ============================================================================

`default_nettype none
`include "l1d_defines.vh"

module l1d_victim_cache #(`L1D_PARAMS) (
    clk, rst,
    lookup_line_addr_next, lookup_line_addr, lookup_hit, lookup_slot, lookup_slot_state, lookup_line_data, lookup_dirty, lookup_shared,
    victim_slot_available, victim_slot_index,
    insert_valid, insert_slot, insert_line_addr, insert_line_data, insert_dirty, insert_shared, insert_as_writeback_pending,
    swap_start_valid, swap_start_slot,
    release_valid, release_slot,
    snoop_hit_valid, snoop_hit_slot, snoop_invalidate,
    drain_enable,
    writeback_req_valid, writeback_req_ready, writeback_req_line_addr, writeback_req_slot_id, writeback_req_data,
    writeback_done_valid, writeback_done_slot_id,
    all_slots_free, slot_freed_pulses,
    writeback_pending_mask, slot_line_addr_flat
);
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"

    // SLOTS = number of slots
    localparam SLOTS = VC_SLOTS;
    // number of allocation groups of the age matrix, the same as its default (not used here: MULTI_ALLOCATE = 0)
    localparam AGE_GROUPS = 4;     // AGE_GROUPS = 4 groups

    input  wire                   clk;                    // clock: all registers change on its rising edge
    input  wire                   rst;                    // synchronous reset, active high (control state goes to its idle value)
    // lookup (Stage 2)
    input  wire [LINE_ADDR_WIDTH-1:0] lookup_line_addr_next;  // TIMING OPT (V-5): the line address looked up in the NEXT cycle (bank: s1_line_addr,
                                                          // which becomes s2_line_addr at every clock edge); the match is computed one cycle ahead
    input  wire [LINE_ADDR_WIDTH-1:0] lookup_line_addr;       // line address looked up (= lookup_line_addr_next of the previous cycle; checked in simulation)
    output wire                   lookup_hit;             // the line is in a slot
    output wire [VC_ID_WIDTH-1:0]     lookup_slot;            // number of that slot
    output wire [2:0]             lookup_slot_state;      // state of that slot (VC_SLOT_FREE / VC_SLOT_VALID / VC_SLOT_MOVING / VC_SLOT_WB_PEND)
    output wire [LINE_WIDTH-1:0]      lookup_line_data;       // line data of that slot
    output wire                   lookup_dirty;           // that line is dirty
    output wire                   lookup_shared;          // that line was shared
    // slot for the next victim (Stage 1)
    output wire                   victim_slot_available;  // a slot can take the next victim
    output wire [VC_ID_WIDTH-1:0]     victim_slot_index;      // number of that slot
    // insert (Stage 2)
    input  wire                   insert_valid;           // put a line into a slot
    input  wire [VC_ID_WIDTH-1:0]     insert_slot;            // slot to use
    input  wire [LINE_ADDR_WIDTH-1:0] insert_line_addr;       // line address
    input  wire [LINE_WIDTH-1:0]      insert_line_data;       // line data
    input  wire                   insert_dirty;           // the line is dirty
    input  wire                   insert_shared;          // the line was shared
    input  wire                   insert_as_writeback_pending;  // flush/clean: write the line back at once
    // swap start (Stage 2)
    input  wire                   swap_start_valid;       // a hit starts a swap back into the cache
    input  wire [VC_ID_WIDTH-1:0]     swap_start_slot;        // slot of that swap
    // swap installed without a victim (Stage 2)
    input  wire                   release_valid;          // a swap installed into an empty way: free the reserved slot
    input  wire [VC_ID_WIDTH-1:0]     release_slot;           // slot to free
    // snoop on a VALID slot (Stage 2)
    input  wire                   snoop_hit_valid;        // a snoop hit a VALID slot
    input  wire [VC_ID_WIDTH-1:0]     snoop_hit_slot;         // that slot
    input  wire                   snoop_invalidate;       // 1 = invalidate (slot becomes free), 0 = read (slot becomes shared and clean)
    // flush / clean drain
    input  wire                   drain_enable;           // flush/clean: drop clean lines, write back dirty ones
    // write channel (to the bank's AXI write arbiter)
    output wire                   writeback_req_valid;    // a line is offered on the bank's write channel
    input  wire                   writeback_req_ready;    // the write channel takes it
    output wire [LINE_ADDR_WIDTH-1:0] writeback_req_line_addr;  // line address to write
    output wire [VC_ID_WIDTH-1:0]     writeback_req_slot_id;  // slot number, sent as the AXI id
    output wire [LINE_WIDTH-1:0]      writeback_req_data;     // line data to write
    // write response for one of this bank's slots
    input  wire                   writeback_done_valid;   // the AXI write response for a slot arrived
    input  wire [VC_ID_WIDTH-1:0]     writeback_done_slot_id; // slot number from the AXI id
    // status
    output wire                   all_slots_free;         // every slot is free
    output reg  [SLOTS-1:0]           slot_freed_pulses;      // one bit per slot: it became free
    // write-back-first rule (R2, cache_v7 L1 <-> L2 document): the snoop buffer holds a snoop while a WBPEND slot
    // holds its line (the write-back is not yet acknowledged). Both outputs come straight from the slot flops.
    output wire [SLOTS-1:0]           writeback_pending_mask; // SLOTS = 8 bits: slot is WBPEND (write-back sent or waiting, no ack yet)
    output wire [SLOTS*LINE_ADDR_WIDTH-1:0] slot_line_addr_flat;  // 8 x 58 bits: line address of every slot (slot s at s*58)

    // ---- the memory of the victim cache: one record per slot ----
    // TIMING OPT (VC-I): the state is stored in 2 bits. Every value ever written is one of VC_SLOT_FREE / VC_SLOT_VALID / VC_SLOT_MOVING / VC_SLOT_WB_PEND
    // (0 .. 3), so the top bit of the old 3-bit register is 0 in every cycle; reads zero-extend it (lookup_slot_state shows the same
    // 3-bit value) and every state decode loses one input.
    reg [1:0]             slot_state   [0:SLOTS-1];                   // slot state (VC_SLOT_FREE / VC_SLOT_VALID / VC_SLOT_MOVING / VC_SLOT_WB_PEND), 2 bits
    reg [LINE_ADDR_WIDTH-1:0] slot_line_addr   [0:SLOTS-1];                   // line address stored in the slot
    reg                   slot_dirty  [0:SLOTS-1];                   // the line is dirty (memory is stale)
    reg                   slot_shared  [0:SLOTS-1];   // line was shared (S): a swap back installs S
    reg                   slot_wb_sent  [0:SLOTS-1];   // WBPEND line already handed to the write channel
    reg [LINE_WIDTH-1:0]      slot_line_data [0:SLOTS-1];                   // the line data (512 bits)

    // per-slot summaries: slot_in_use = not FREE; free_candidate / clean_candidate / dirty_candidate / wb_pend_candidate = candidates for a victim, a drop or a
    // writeback; excl = the slot is being swapped or snooped in this very cycle, so it is not a candidate
    wire [SLOTS-1:0]             slot_in_use, free_candidate, clean_candidate, dirty_candidate, wb_pend_candidate;
    reg  [SLOTS-1:0]             slot_in_use_q;       // in-use flops (VC-G), SLOTS = 8 bits
    wire [SLOTS-1:0]             slot_excluded;        // slot starting a swap or snooped this cycle: not a candidate
    // TIMING OPT (CB-4b, OPTIONAL): parts of victim_slot_available without the late exclusion bits
    wire [SLOTS-1:0]             slot_takes_victim;   // FREE, or VALID and clean (no exclusion), SLOTS = 8 bits
    wire [SLOTS-1:0]             swap_slot_onehot;    // 1 at swap_start_slot, SLOTS = 8 bits
    wire [SLOTS-1:0]             snoop_slot_onehot;   // 1 at snoop_hit_slot, SLOTS = 8 bits
    wire                     available_if_none;   // a slot takes a victim when nothing is excluded
    wire                     available_if_swap;   // ... when only the swap slot is excluded
    wire                     available_if_snoop;  // ... when only the snooped slot is excluded
    wire                     available_if_both;   // ... when both are excluded

    // one set of summary gates per slot (g_slot[0] .. g_slot[SLOTS-1])
    genvar slot_idx;
    generate
        for (slot_idx = 0; slot_idx < SLOTS; slot_idx = slot_idx + 1) begin : g_slot
            assign slot_excluded[slot_idx]     = (swap_start_valid && (swap_start_slot == slot_idx)) || (snoop_hit_valid && (snoop_hit_slot == slot_idx));
            assign slot_in_use[slot_idx]   = slot_in_use_q[slot_idx];                 // TIMING OPT (VC-V2): slot_in_use_q == (st != FREE) in every cycle (VC-G)
            assign free_candidate[slot_idx]  = !slot_in_use_q[slot_idx] && !slot_excluded[slot_idx];   // TIMING OPT (VC-V): slot_in_use_q == (st != FREE) in every cycle (VC-G)
            assign clean_candidate[slot_idx] = ({1'b0, slot_state[slot_idx]} == VC_SLOT_VALID) && !slot_dirty[slot_idx] && !slot_excluded[slot_idx];   // 2-bit state (VC-I) zero-extended to the 3-bit VC_SLOT_* code
            assign dirty_candidate[slot_idx] = ({1'b0, slot_state[slot_idx]} == VC_SLOT_VALID) &&  slot_dirty[slot_idx] && !slot_excluded[slot_idx];
            assign wb_pend_candidate[slot_idx]  = ({1'b0, slot_state[slot_idx]} == VC_SLOT_WB_PEND) && !slot_wb_sent[slot_idx];
            assign slot_takes_victim[slot_idx] = !slot_in_use_q[slot_idx] || (({1'b0, slot_state[slot_idx]} == VC_SLOT_VALID) && !slot_dirty[slot_idx]);   // CB-4b
            assign swap_slot_onehot[slot_idx]  = (swap_start_slot == slot_idx);                              // CB-4b
            assign snoop_slot_onehot[slot_idx] = (snoop_hit_slot == slot_idx);                               // CB-4b
            // R2 (cache_v7): WBPEND flag and line address of each slot for the snoop buffer's hold (flops only)
            assign writeback_pending_mask[slot_idx] = ({1'b0, slot_state[slot_idx]} == VC_SLOT_WB_PEND);
            assign slot_line_addr_flat[slot_idx*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH] = slot_line_addr[slot_idx];   // 58 bits
        end
    endgenerate

    // ---------------- lookup ----------------
    // ---- lookup: CAM over the slots in use, then the slot number (lookup_slot) and its state / data / flags ----
    // TIMING OPT (V-5): the CAM result is computed one cycle AHEAD and registered: lookup_slot_match = the slots that will be in use
    // and hold lookup_line_addr_next after this clock edge. In the next cycle that is exactly the old CAM result (slot_in_use & la == lookup_line_addr),
    // because the bank looks up next cycle the line it gives as lookup_line_addr_next now (s2_line_addr <= s1_line_addr, no stall). Right after reset
    // every slot is free, so the match is 0 either way. The 58-bit compares now end in a flop instead of starting the lookup outputs.
    // TIMING OPT (VC-F): only the ADDRESS part of the look-ahead is registered (lookup_line_match_q: the slot will hold lookup_line_addr_next after
    // this edge); the "in use" part is taken AFTER the flop from the slot state itself, because "slot_state_next != FREE now" is exactly "st != FREE"
    // in the next cycle. So lookup_slot_match is the same value as before in every cycle (no assumption), and the late write-back pick (wb_start_onehot)
    // no longer reaches the look-ahead flops; the lookup outputs get one more gate (the in-use decode).
    // TIMING OPT (VC-G): the in-use bits come from their own flops slot_in_use_q (loaded with slot_state_next != FREE, so slot_in_use_q == (st != FREE) in every cycle),
    // so the lookup path starts with one AND of two flops instead of the 3-bit state decode.
    reg  [SLOTS-1:0] lookup_line_match_q;                               // SLOTS = 8 bits
    wire [SLOTS-1:0] lookup_slot_match = lookup_line_match_q & slot_in_use_q;          // SLOTS = 8 bits (the name is kept: the test counts multi-slot matches with it)
    wire [SLOTS-1:0] lookup_match = lookup_slot_match;                   // SLOTS = 8 bits
    // TIMING OPT (V-1): the lowest matching slot as ONE-HOT bits (prefix chain) and the slot's state, data, dirty and shared bits
    // by AND-OR with it, not the encoded number as a mux select (512-bit data). lookup_pick_onehot = lookup_first_onehot, or slot 0 when no other slot is picked,
    // which is what the old binary mux showed when nothing matched (number 0), so every output is equal in every cycle.
    reg  [SLOTS-1:0] lookup_first_onehot;                                // lowest matching slot, one-hot (zero when no match), SLOTS = 8 bits
    reg  [VC_ID_WIDTH-1:0] lookup_first_idx;                            // its number (OR-encode), VC_ID_WIDTH = 3 bits
    integer      lookup_slot_idx;
    always @* begin
        lookup_first_idx  = {VC_ID_WIDTH{1'b0}};
        // TIMING OPT (VC-P): each first-match bit is one AND with "no lower slot matches" (a balanced OR), not a ripple through the slots
        for (lookup_slot_idx = 0; lookup_slot_idx < SLOTS; lookup_slot_idx = lookup_slot_idx + 1) begin
            lookup_first_onehot[lookup_slot_idx] = lookup_match[lookup_slot_idx] & ~|(lookup_match & ((1 << lookup_slot_idx) - 1));
            if (lookup_first_onehot[lookup_slot_idx]) lookup_first_idx = lookup_first_idx | lookup_slot_idx[VC_ID_WIDTH-1:0];
        end
    end
    assign lookup_hit  = |lookup_match;
    assign lookup_slot = lookup_first_idx;
    // TIMING OPT (VC-K): bit 0 of the pick is "slot 0 matches, or no other slot matches" (= ~|lookup_first_onehot[SLOTS-1:1]: when slot 0 matches no
    // higher slot is first; otherwise a higher slot is first exactly when one matches), so it no longer waits for the prefix chain.
    wire [SLOTS-1:0] lookup_pick_onehot = {lookup_first_onehot[SLOTS-1:1], lookup_match[0] | ~|lookup_match[SLOTS-1:1]};   // SLOTS = 8 bits
    reg  [2:0]        lookup_state_pick;                              // 3 bits
    reg               lookup_dirty_pick, lookup_shared_pick;
    always @* begin
        lookup_state_pick = 3'd0;  lookup_dirty_pick = 1'b0;  lookup_shared_pick = 1'b0;
        for (lookup_slot_idx = 0; lookup_slot_idx < SLOTS; lookup_slot_idx = lookup_slot_idx + 1) begin
            lookup_state_pick   = lookup_state_pick   | ({3{lookup_pick_onehot[lookup_slot_idx]}}      & {1'b0, slot_state[lookup_slot_idx]});   // 2-bit state zero-extended to 3 bits
            lookup_dirty_pick  = lookup_dirty_pick  | (lookup_pick_onehot[lookup_slot_idx] & slot_dirty[lookup_slot_idx]);
            lookup_shared_pick  = lookup_shared_pick  | (lookup_pick_onehot[lookup_slot_idx] & slot_shared[lookup_slot_idx]);
        end
    end
    assign lookup_slot_state = lookup_state_pick;
    assign lookup_dirty      = lookup_dirty_pick;
    assign lookup_shared     = lookup_shared_pick;

    // ---------------- slot for the next victim ----------------
    // ---- slot for the next victim: a free slot first; otherwise the oldest clean one (age matrix, insertion order) ----
    // TIMING OPT (V-4): the lowest free / pending / dirty slot as ONE-HOT bits (prefix chains); the numbers that are outputs
    // or debug signals are OR-encodes of them (the same number l1d_pri_enc gives: the lowest set bit). The functions read only their
    // arguments, so calling them from continuous assignments is safe in simulation.
    function [SLOTS-1:0] find_lowest_onehot;                           // lowest set bit of v, one-hot (zero when v = 0)
        input [SLOTS-1:0] pick_slot;
        integer bit_idx;
        reg lower_bit_seen;
        begin
            lower_bit_seen = 1'b0;
            for (bit_idx = 0; bit_idx < SLOTS; bit_idx = bit_idx + 1) begin
                find_lowest_onehot[bit_idx] = pick_slot[bit_idx] & ~lower_bit_seen;
                lower_bit_seen         = lower_bit_seen | pick_slot[bit_idx];
            end
        end
    endfunction
    function [VC_ID_WIDTH-1:0] encode_onehot;                        // number of the set bit of a one-hot (0 when zero)
        input [SLOTS-1:0] pick_slot;
        integer bit_idx;
        begin
            encode_onehot = {VC_ID_WIDTH{1'b0}};
            for (bit_idx = 0; bit_idx < SLOTS; bit_idx = bit_idx + 1)
                if (pick_slot[bit_idx]) encode_onehot = encode_onehot | bit_idx[VC_ID_WIDTH-1:0];
        end
    endfunction
    wire [SLOTS-1:0]       free_onehot  = find_lowest_onehot(free_candidate);     // SLOTS = 8 bits
    wire [VC_ID_WIDTH-1:0] free_slot = encode_onehot(free_onehot);
    wire               any_free  = |free_candidate;
    wire [VC_ID_WIDTH-1:0] oldest_clean_slot;
    wire               any_clean;
    // oldest clean slot = least recently inserted (LRU drop)
    l1d_age_matrix #(.ENTRIES(SLOTS), .IDX_WIDTH(VC_ID_WIDTH), .MULTI_GROUPS(AGE_GROUPS)) u_clean_slot_age_matrix (   // MULTI_GROUPS = AGE_GROUPS = 4 groups (sets the width of allocate_group_onehot)
        .clk             (clk),
        .rst             (rst),
        .allocate_valid  (insert_valid),
        .allocate_index  (insert_slot),
        .allocate_onehot ({SLOTS{1'b0}}),                      // not used (ONEHOT_ALLOCATE = 0: the slot comes as allocate_index): tied to 0, SLOTS = 8 bits
        .allocate_group_onehot ({(AGE_GROUPS*SLOTS){1'b0}}),   // not used (MULTI_ALLOCATE = 0): tied to 0, AGE_GROUPS*SLOTS = 32 bits at SLOTS = 8
        .candidate_mask  (clean_candidate),
        .older_than_flat (),
        .oldest_onehot   (),
        .oldest_index    (oldest_clean_slot),
        .any_candidate   (any_clean)
    );
    // TIMING OPT (VC-T): "a clean candidate exists" is |clean_candidate, not the age matrix's any_candidate (= |oldest_onehot, after the whole
    // older-than compare). Equal in every cycle: a slot becomes VALID only by an insert, which allocates it in the age matrix in the same
    // cycle and makes it younger than every other slot, so "older" is a total order on all slots inserted since reset; among the clean
    // VALID slots an oldest one therefore always exists when there is any.
    // TIMING OPT (CB-4b, 2026-11-26, OPTIONAL): the late exclusion bits select LAST. swap_start_valid
    // (vc_swap_start) and snoop_hit_valid (vc_snp_hit) are S2 decisions (after mshr_hit / vc_hit / s2_kind); before,
    // they went excl -> free_candidate / clean_candidate -> two 8-bit ORs -> OR (about 5 levels) to this pin, then to S1
    // refill_held -> MSHR entry -> mshr_freed -> tracker (the CB-2 Vivado chain, 22 levels).
    // Exact Shannon split: free_candidate | clean_candidate = slot_takes_victim & ~excl (slot_in_use_q == (st != FREE)), and
    // excl = (swap_start_valid ? swap_slot_onehot : 0) | (snoop_hit_valid ? snoop_slot_onehot : 0), so
    //   any_free || |clean_candidate = |(slot_takes_victim & ~excl) = the outcome picked below, in every cycle.
    // Worked example: slot 2 is the only FREE slot, no clean slot, a swap starts on slot 2:
    //   available_if_none = 1, available_if_swap = 0, swap_start_valid = 1 -> 0 (old: free_candidate[2] = 0 -> 0).
    assign available_if_none  = |slot_takes_victim;
    assign available_if_swap  = |(slot_takes_victim & ~swap_slot_onehot);
    assign available_if_snoop = |(slot_takes_victim & ~snoop_slot_onehot);
    assign available_if_both  = |(slot_takes_victim & ~swap_slot_onehot & ~snoop_slot_onehot);
    assign victim_slot_available = swap_start_valid ? (snoop_hit_valid ? available_if_both  : available_if_swap)
                                                    : (snoop_hit_valid ? available_if_snoop : available_if_none);
    assign victim_slot_index = any_free ? free_slot : oldest_clean_slot;

    // ---------------- writeback selection ----------------
    // ---- writeback selection: a WBPEND line not sent yet has priority over a dirty VALID line ----
    wire [SLOTS-1:0] wb_pend_onehot  = find_lowest_onehot(wb_pend_candidate);           // SLOTS = 8 bits
    wire [SLOTS-1:0] dirty_onehot = find_lowest_onehot(dirty_candidate);          // SLOTS = 8 bits
    wire         any_wb_pend  = |wb_pend_candidate;
    wire         any_dirty = |dirty_candidate;

    reg                wb_active;                            // a line is being offered on the write channel
    reg [VC_ID_WIDTH-1:0]  wb_slot;                           // the slot of that line
    reg [SLOTS-1:0]        wb_slot_onehot;                             // TIMING OPT (V-2): the same slot as one-hot bits, SLOTS = 8 bits
    // start a new writeback: a WBPEND line not sent yet, or (under pressure /
    // while draining) the first VALID dirty line
    // start a new writeback when none is active and: a WBPEND line is waiting, or (no free slot left, or draining) a dirty VALID line exists
    wire wb_pressure  = !any_free || drain_enable;
    wire wb_start  = !wb_active && (any_wb_pend || (wb_pressure && any_dirty));
    wire [SLOTS-1:0]       wb_pick_onehot = any_wb_pend ? wb_pend_onehot : dirty_onehot;   // SLOTS = 8 bits
    wire [VC_ID_WIDTH-1:0] wb_pick_slot    = encode_onehot(wb_pick_onehot);
    // TIMING OPT (V-7): "a write-back starts on slot v in this cycle" (= wb_start && wb_pick_onehot[v]) written per slot as one
    // sum of products, without the one-hot mux and the AND with wb_start: the lowest pending slot, or (no pending slot, under pressure)
    // the lowest dirty VALID slot. Equal to the old term in every cycle (any_wb_pend = 1: wb_start = !wb_active and the pick is the pending one;
    // any_wb_pend = 0: wb_start = !wb_active && pressure && any_dirty, and a dirty pick implies any_dirty).
    // TIMING OPT (VC-H): the same wb_start_onehot, written as balanced logic: "a lower slot is pending / dirty" is one OR over the masked bits of
    // each slot (a tree, not a ripple chain through the slots), and the global part of the dirty branch (idle, no pending slot, under
    // pressure) is one signal wb_dirty_allowed. Same value in every cycle.
    reg  [SLOTS-1:0]       wb_start_onehot;                            // SLOTS = 8 bits
    wire               wb_dirty_allowed = !wb_active && !any_wb_pend && wb_pressure;
    integer            pick_slot;
    always @* begin
        for (pick_slot = 0; pick_slot < SLOTS; pick_slot = pick_slot + 1)
            wb_start_onehot[pick_slot] = (!wb_active && wb_pend_candidate[pick_slot] && ~|(wb_pend_candidate & ((1 << pick_slot) - 1))) ||
                        (wb_dirty_allowed && dirty_candidate[pick_slot] && ~|(dirty_candidate & ((1 << pick_slot) - 1)));
    end
    // TIMING OPT (V-2): the write-back line and data by AND-OR with wb_slot_onehot (a register next to wb_slot that always holds the same slot)
    reg  [LINE_ADDR_WIDTH-1:0] wb_line_addr;                         // LINE_ADDR_WIDTH = 58 bits
    reg  [LINE_WIDTH-1:0]      wb_data;                       // LINE_WIDTH = 512 bits
    integer wb_slot_idx;
    always @* begin
        wb_line_addr = {LINE_ADDR_WIDTH{1'b0}};  wb_data = {LINE_WIDTH{1'b0}};
        for (wb_slot_idx = 0; wb_slot_idx < SLOTS; wb_slot_idx = wb_slot_idx + 1) begin
            wb_line_addr   = wb_line_addr   | ({LINE_ADDR_WIDTH{wb_slot_onehot[wb_slot_idx]}} & slot_line_addr[wb_slot_idx]);
            wb_data = wb_data | ({LINE_WIDTH{wb_slot_onehot[wb_slot_idx]}}      & slot_line_data[wb_slot_idx]);
        end
    end

    assign writeback_req_valid = wb_active;
    assign writeback_req_line_addr  = wb_line_addr;
    assign writeback_req_slot_id   = wb_slot;
    assign writeback_req_data  = wb_data;

    // ---------------- state update ----------------
    // ---- the state update (clocked). Later statements override earlier ones for the same slot, e.g. an insert beats the drain. ----
    // ---- the slot state and line address after this clock edge (the same statements and order as the clocked block below), for V-5 ----
    // TIMING OPT (V-7): slot_state_next is now also the D input of st (one assignment per slot in the clocked block below instead of seven
    // prioritised writes), and it is built so that the late write-back start (wb_start_onehot: all slot states -> any pending / dirty / free ->
    // lowest slot) meets only the last AND-OR. The old order of the statements was: B response, drain, write-back start, swap, snoop
    // invalidate, release, insert, the later one winning. The last four come from the inputs only, so they are combined first (state_override / ovr);
    // the write-back start wins over the first two (state_base) and loses to the last four. Same next state in every case.
    // TIMING OPT (VC-D): the look-ahead match uses (slot_state_next != FREE) = wbe | (state_before_wb != FREE) (the write-back start only makes a slot
    // WBPEND, never FREE), written so that the late wb_start_onehot meets only the last AND-OR: lookup_line_match_next = (m & state_before_wb != FREE) | (m & !ovr & wb_start_onehot).
    // TIMING OPT (VC-E): iss ("the write was handed to the write channel") written once per slot from slot_wb_sent_next. The old writes were:
    // hand-over sets it, a write-back start clears it (the two never in the same cycle: a start needs !wb_active), an insert clears it (wins).
    // So slot_wb_sent_next = (insert ? 0 : hand-over | iss) & !wb_start_onehot, with the late wb_start_onehot in the last AND. Same values in every cycle.
    reg  [2:0]             slot_state_next [0:SLOTS-1];                  // 3 bits per slot
    reg  [SLOTS-1:0]           lookup_line_match_next;                       // SLOTS = 8 bits
    reg  [SLOTS-1:0]           slot_wb_sent_next;                         // SLOTS = 8 bits
    reg  [2:0]             state_base, state_override, state_before_wb;         // 3 bits each
    reg                    override_hit, wb_start_here, hit_swap, hit_snp_inv, hit_release, hit_insert, line_match_next, hit_wb_handover;
    wire                   insert_line_matches = (insert_line_addr == lookup_line_addr_next);
    integer next_slot_idx;
    always @* begin
        for (next_slot_idx = 0; next_slot_idx < SLOTS; next_slot_idx = next_slot_idx + 1) begin
            // hold, B response, drain: flops and inputs
            state_base = {1'b0, slot_state[next_slot_idx]};                      // 2-bit state zero-extended to the 3-bit state_base
            if (writeback_done_valid && (writeback_done_slot_id == next_slot_idx[VC_ID_WIDTH-1:0]))     state_base = VC_SLOT_FREE;   // next_slot_idx = 0 .. SLOTS-1 = 0 .. 7 fits VC_ID_WIDTH = 3 bits
            if (drain_enable && ({1'b0, slot_state[next_slot_idx]} == VC_SLOT_VALID) && !slot_dirty[next_slot_idx])           state_base = VC_SLOT_FREE;
            // swap, snoop invalidate, release, insert: inputs only (the last one that hits this slot wins)
            hit_swap = swap_start_valid && (swap_start_slot == next_slot_idx[VC_ID_WIDTH-1:0]);
            hit_snp_inv = snoop_hit_valid && snoop_invalidate && (snoop_hit_slot == next_slot_idx[VC_ID_WIDTH-1:0]);
            hit_release = release_valid && (release_slot == next_slot_idx[VC_ID_WIDTH-1:0]);
            hit_insert = insert_valid && (insert_slot == next_slot_idx[VC_ID_WIDTH-1:0]);
            override_hit    = hit_swap || hit_snp_inv || hit_release || hit_insert;
            state_override = hit_insert ? (insert_as_writeback_pending ? VC_SLOT_WB_PEND : VC_SLOT_VALID) : ((hit_release || hit_snp_inv) ? VC_SLOT_FREE : VC_SLOT_MOVING);
            state_before_wb   = override_hit ? state_override : state_base;
            // the late write-back start, in the last AND-OR
            wb_start_here      = wb_start_onehot[next_slot_idx] && !override_hit;
            slot_state_next[next_slot_idx] = ({3{wb_start_here}} & VC_SLOT_WB_PEND) | ({3{!wb_start_here}} & state_before_wb);
            // VC-F: the look-ahead address match only (the slot's line after this edge equals lookup_line_addr_next)
            line_match_next        = hit_insert ? insert_line_matches : (slot_line_addr[next_slot_idx] == lookup_line_addr_next);
            lookup_line_match_next[next_slot_idx] = line_match_next;
            // VC-E: iss after this edge, the late wb_start_onehot in the last AND
            hit_wb_handover    = wb_active && writeback_req_ready && (wb_slot == next_slot_idx[VC_ID_WIDTH-1:0]);
            slot_wb_sent_next[next_slot_idx] = (hit_insert ? 1'b0 : (hit_wb_handover || slot_wb_sent[next_slot_idx])) && !wb_start_onehot[next_slot_idx];
        end
    end

    reg [SLOTS-1:0] slot_in_use_next;                                    // in use after this edge, SLOTS = 8 bits
    integer use_slot_idx;
    always @* for (use_slot_idx = 0; use_slot_idx < SLOTS; use_slot_idx = use_slot_idx + 1) slot_in_use_next[use_slot_idx] = (slot_state_next[use_slot_idx] != VC_SLOT_FREE);
    // TIMING OPT (VC-S): the lookup select is a binary PRIORITY-MUX TREE instead of "first match -> AND-OR": each node takes its lower half when
    // that half has a match or neither half has one, else its upper half. By induction a node gives the lowest matching slot of its subtree,
    // or its lowest slot when nothing in it matches; so the root gives the lowest matching slot, or slot 0 when nothing matches, which is
    // exactly the old pick in every cycle. Each node select is one gate from the match flops, so the wide buffer trees start early and run
    // in parallel with the mux levels.
    // TIMING OPT (VC-SLOTS): the 512-bit data select is the widest fan-out of the module (each pick bit drives every data bit through a buffer
    // tree). It is split into LOOKUP_COPIES parts; each part has its own (* keep *) copies of the look-ahead and in-use flops (loaded with the same
    // values as lookup_line_match_q / slot_in_use_q, so equal in every cycle) and its own pick, and drives only LINE_WIDTH / LOOKUP_COPIES data bits.
    localparam LOOKUP_COPIES = 4;                                // number of copies
    localparam LOOKUP_PART_WIDTH  = LINE_WIDTH / LOOKUP_COPIES;                  // LOOKUP_PART_WIDTH = 128 bits per part
    // TIMING OPT (2g5-4, 2026-12-03): the copies hold the match AND in-use in one flop per slot, each copy with its own
    // "no match -> pick slot c" term, so every copy has a different D and stays a separate flop (no keep attribute,
    // SYNTH_RULES S-1; before, the 4 copies had equal D inputs and synthesis merged them: test_dose_3 iteration 1, l1d_top,
    // slot_in_use_copy -> NOR -> 4 BUFx2 levels -> data tree -> response merge, -85 to -93 ps).
    // Same value whenever lookup_line_data is used: with a matching slot the extra term is 0 and the tree gives the lowest
    // matching slot as before; with no match it gives slot c instead of slot 0, and lookup_line_data is then not read
    // (every reader in l1d_bank_s2 needs vc_hit = lookup_hit: rsp_from_vc, snp_from_vc, the swap allocation; the MSHR line
    // buffer loads it while free, and a fetch overwrites it with the beats before it is read).
    // Worked example: slots 2 and 5 match: every copy picks slot 2; no slot matches: copy 0 picks slot 0, copy 1 slot 1, ...
    reg [SLOTS-1:0] lookup_copy_match_q [0:LOOKUP_COPIES-1];            // match && in use (+ no-match term), SLOTS = 8 bits per copy
    wire [SLOTS-1:0] lookup_match_next = lookup_line_match_next & slot_in_use_next;   // D of lookup_slot_match, SLOTS = 8 bits
    wire             lookup_none_next  = ~|lookup_match_next;                         // no slot will match
    genvar copy_idx;
    generate
        for (copy_idx = 0; copy_idx < LOOKUP_COPIES; copy_idx = copy_idx + 1) begin : g_lookup_copy
            wire [SLOTS-1:0] copy_match = lookup_copy_match_q[copy_idx];                                       // SLOTS = 8 bits
            // VC-S: a priority-mux tree per copy (LOOKUP_PART_WIDTH = 128 data bits)
            wire [LOOKUP_PART_WIDTH-1:0] tree_value [0:2*SLOTS-2];                // node values, LOOKUP_PART_WIDTH = 128 bits
            wire             tree_any_match [0:2*SLOTS-2];                // node has a match
            genvar leaf_idx, level_idx, node_idx;
            for (leaf_idx = 0; leaf_idx < SLOTS; leaf_idx = leaf_idx + 1) begin : g_leaf
                assign tree_value[leaf_idx] = slot_line_data[leaf_idx][copy_idx*LOOKUP_PART_WIDTH +: LOOKUP_PART_WIDTH];
                assign tree_any_match[leaf_idx] = copy_match[leaf_idx];
            end
            // cache_for_synth 2026-12-01 (Genus VLOGPT-9, SYNTH_RULES S-2): the node numbers were two localparams inside g_node,
            //   LOWER_CHILD = 2*SLOTS - ((2*SLOTS) >> (tl - 1)) + 2*ti      the lower child (node index; the upper child is LOWER_CHILD + 1)
            //   TREE_NODE = 2*SLOTS - ((2*SLOTS) >> tl) + ti              this node
            // A parameter inside a generate block is not plain Verilog-2005, so both expressions are written out at every use
            // below (same genvar / parameter arithmetic, so the same constant indices; the array index on the left of an assign
            // must stay a constant, which is why they are not wires). Example, SLOTS = 8: level tl = 1 node ti = 0 has LOWER_CHILD = 0, TREE_NODE = 8.
            for (level_idx = 1; level_idx <= VC_ID_WIDTH; level_idx = level_idx + 1) begin : g_level
                for (node_idx = 0; node_idx < (SLOTS >> level_idx); node_idx = node_idx + 1) begin : g_node
                    // LOWER_CHILD = 2*SLOTS - ((2*SLOTS) >> (tl - 1)) + 2*ti, LOWER_CHILD + 1 = upper child, TREE_NODE = 2*SLOTS - ((2*SLOTS) >> tl) + ti
                    wire select_lower = tree_any_match[2*SLOTS - ((2*SLOTS) >> (level_idx - 1)) + 2*node_idx] | ~tree_any_match[2*SLOTS - ((2*SLOTS) >> (level_idx - 1)) + 2*node_idx + 1];   // take the lower child
                    assign tree_value[2*SLOTS - ((2*SLOTS) >> level_idx) + node_idx] = select_lower ? tree_value[2*SLOTS - ((2*SLOTS) >> (level_idx - 1)) + 2*node_idx]           // tree_value[TREE_NODE] = tree_value[LOWER_CHILD] or
                                                               : tree_value[2*SLOTS - ((2*SLOTS) >> (level_idx - 1)) + 2*node_idx + 1];      //          tree_value[LOWER_CHILD + 1]
                    assign tree_any_match[2*SLOTS - ((2*SLOTS) >> level_idx) + node_idx] = tree_any_match[2*SLOTS - ((2*SLOTS) >> (level_idx - 1)) + 2*node_idx]                  // tree_any_match[TREE_NODE] = tree_any_match[LOWER_CHILD] |
                                                        | tree_any_match[2*SLOTS - ((2*SLOTS) >> (level_idx - 1)) + 2*node_idx + 1];             //          tree_any_match[LOWER_CHILD + 1]
                end
            end
            assign lookup_line_data[copy_idx*LOOKUP_PART_WIDTH +: LOOKUP_PART_WIDTH] = tree_value[2*SLOTS-2];
            always @(posedge clk) begin
                if (rst) begin
                    lookup_copy_match_q[copy_idx] <= {SLOTS{1'b0}};
                end else begin
                    // 2g5-4: bit (copy_idx % SLOTS) also set when nothing matches (the copy's own don't-care pick)
                    lookup_copy_match_q[copy_idx] <= lookup_match_next |
                                                     ({SLOTS{lookup_none_next}} & ({{(SLOTS-1){1'b0}}, 1'b1} << (copy_idx % SLOTS)));
                end
            end
        end
    endgenerate

    integer flop_slot_idx;
    always @(posedge clk) begin
        if (rst) begin
            lookup_line_match_q <= {SLOTS{1'b0}};
            slot_in_use_q     <= {SLOTS{1'b0}};
            for (flop_slot_idx = 0; flop_slot_idx < SLOTS; flop_slot_idx = flop_slot_idx + 1) begin
                slot_state[flop_slot_idx]  <= VC_SLOT_FREE[1:0];                   // reset to FREE: low 2 bits of the 3-bit code (2-bit state, VC-I)
                slot_dirty[flop_slot_idx] <= 1'b0;
                slot_shared[flop_slot_idx] <= 1'b0;
                slot_wb_sent[flop_slot_idx] <= 1'b0;
            end
            wb_active  <= 1'b0;
            wb_slot <= {VC_ID_WIDTH{1'b0}};
            wb_slot_onehot   <= {{(SLOTS-1){1'b0}}, 1'b1};
            slot_freed_pulses   <= {SLOTS{1'b0}};
        end else begin
            slot_freed_pulses <= {SLOTS{1'b0}};
            lookup_line_match_q <= lookup_line_match_next;                          // VC-F: address part only
            // TIMING OPT (V-7): the slot states from slot_state_next (B response, drain, write-back start, swap, snoop invalidate, release, insert)
            for (flop_slot_idx = 0; flop_slot_idx < SLOTS; flop_slot_idx = flop_slot_idx + 1) begin
                slot_state[flop_slot_idx]  <= slot_state_next[flop_slot_idx][1:0];   // bit 2 of slot_state_next is always 0: every source is a code 0 .. 3 (VC-I)
                slot_in_use_q[flop_slot_idx] <= slot_in_use_next[flop_slot_idx];                      // VC-G: equal to (st != FREE) after the edge
                slot_wb_sent[flop_slot_idx] <= slot_wb_sent_next[flop_slot_idx];                        // VC-E: hand-over sets it, a start or an insert clears it
            end
            // write response: the line is in memory, the slot is free (state: slot_state_next)
            if (writeback_done_valid)
                slot_freed_pulses[writeback_done_slot_id] <= 1'b1;
            // writeback engine (state WBPEND and iss: slot_state_next / slot_wb_sent_next)
            if (wb_active && writeback_req_ready)
                wb_active <= 1'b0;
            else if (wb_start)
                wb_active <= 1'b1;
            // TIMING OPT (VC-A): the slot of the next write-back loads in every cycle without an active write-back (it is read only
            // while wb_active: hand-over, and the write-back pins, which l1d_bank.v uses only with writeback_req_valid). At a start it takes the
            // same slot as before; the write-back address / slot / data pins differ from the old code only while writeback_req_valid is 0.
            if (!wb_active) begin
                wb_slot <= wb_pick_slot;
                wb_slot_onehot   <= wb_pick_onehot;
            end
            // snoop read on a VALID slot: shared and clean (an invalidating snoop frees the slot: slot_state_next)
            if (snoop_hit_valid && !snoop_invalidate) begin
                slot_shared[snoop_hit_slot] <= 1'b1;
                slot_dirty[snoop_hit_slot] <= 1'b0;
            end
            // insert a victim (its state: slot_state_next, where the insert beats the drain and the others for the same slot)
            if (insert_valid) begin
                slot_line_addr[insert_slot]   <= insert_line_addr;
                slot_dirty[insert_slot]  <= insert_dirty;
                slot_shared[insert_slot]  <= insert_shared;
                slot_line_data[insert_slot] <= insert_line_data;     // (iss cleared: slot_wb_sent_next)
            end
        end
    end

    // empty: every slot FREE
    // all_slots_free: every slot is FREE (used by flush / clean to know when the victim cache is empty)
    assign all_slots_free = ~|slot_in_use;

// ---- simulation-only trace: inserts, swaps, writebacks, B responses, protocol checks and STUCK reports ----

endmodule

`default_nettype wire
