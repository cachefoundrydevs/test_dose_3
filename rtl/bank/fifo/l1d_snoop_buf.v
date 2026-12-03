// ============================================================================
// l1d_snoop_buf.v  -  snoop buffer: waiting room of the snoops of one bank (new in v2)
// ============================================================================
// IN SIMPLE WORDS
//   A SNOOP is a question from another core (or the L2): "do you have line X? give it to me / throw it
//   away". (new_snoop_invalidate = 1: the other core WRITES the line, so drop yours; 0: the other core
//   READS it, so keep a shared copy.) The snoop controller (l1d_snoop_ctrl) sends the snoop to the bank that
//   owns the address, and it lands here, in one of SNP_BUF_DEPTH (2) entries.
//   Every cycle this block offers Priority Select ONE snoop (the oldest one that may go); a snoop has the
//   TOP priority in Stage 0 (design rule R-8: snoops never wait behind CPU work).
//
// ORDER (important, found by a test)
//   - Snoops to the SAME line are served in arrival order.
//   - A snoop that cannot be served yet (it waits for an install or a writeback) does NOT hold back snoops to
//     OTHER lines: the oldest entry that may go is offered. (History: a strict FIFO deadlocked in the tiny v2
//     configuration, when a snoop held by the now retired AMO lock blocked the snoop on another line.)
//   - Only ONE snoop of the bank is in the pipeline at a time (no entry is offered while one is INFL), so one
//     free place in the snoop-answer FIFO is enough credit (see l1d_bank).
//
// THE LIFE OF A SNOOP ENTRY   (codes SH_* in l1d_encodings.vh)
//
//   READY --(offer_granted: Priority Select took it)--> INFL
//   INFL  --(answered in Stage 2: s2_action_code = SNP_ACTION_DONE)------------> entry freed
//   INFL  --(its line is being installed by an MSHR entry: SNP_ACTION_WAIT_MSHR)---> WMSHR
//   INFL  --(its line is in a victim slot being written back: SNP_ACTION_WAIT_VC)--> WVC
//   WMSHR / WVC --(that MSHR entry / victim slot was freed)--> READY       (the snoop is retried)
//   A wake-up in the same cycle as the decision to wait is not lost: the entry goes straight back to READY
//   (same function pick_wait_state as in l1d_lsu_req_buf).
//
// WHEN IS A SNOOP HELD BACK?   (candidate_mask[] below)
//   - amo_read_in_pipeline = 1: the bank holds all snoops (l1d_bank_s0: an AMO read in the pipeline, or a refill
//     line handover)
//   - an OLDER snoop to the same line is still in the buffer
//   - (cache_v7, R2 "write-back first") a WBPEND victim-cache slot held the entry's line in the last cycle
//     (entry_wb_hold_q): the L2 has not yet acknowledged the write-back of that line, so the snoop may not be answered.
//     Why it is needed: a "clean" walk turns M into E and leaves the line in the arrays while its copy is written back
//     from a WBPEND slot; without the hold the snoop would hit the arrays and answer before the ack. The hold ends when
//     the ack frees the slot (bounded, the L2 always acks a write-back), then the snoop runs normally.
//     The flag is one cycle late, and a cleaned line reaches WBPEND only in the clean's S2: l1d_bank_s0 therefore holds
//     all snoops of the bank (amo_read_in_pipeline) while a clean is in issue / R / S1 / S2 / S2 + 1.
//     No deadlock: the write-back path (victim cache -> write channel -> L2 -> ack) never waits for this buffer.
//   (The AMO-lock hold on amo_lock_line is retired: the lock never sets since cache_v2_bank_pipe; see l1d_reservation_unit.)
//   Every wait is bounded (design rule S-1): an install takes a few cycles, a writeback ends with its AXI B
//   response.
//
// PORTS (new name, old name, meaning)
//   new_snoop_valid                      (was in_valid)                 a new snoop arrives from the snoop controller
//   new_snoop_line_addr                  (was in_line)                  line address of the new snoop
//   new_snoop_invalidate                 (was in_inv)                   1 = invalidate (another core writes), 0 = read
//   new_snoop_ready                      (was in_ready)                 a free entry exists
//   amo_lock_snoop_hold                  (was amo_lock_snoop_hold)                 unread, reserved (retired AMO lock; always 0 in l1d_bank)
//   amo_lock_line                        (was amo_lock_line)                unread, reserved (retired AMO lock)
//   amo_read_in_pipeline                 (was amo_read_busy)                hold all snoops (bank: AMO read in the pipeline or refill handover)
//   amo_lock_set_valid                   (new, Tier 2)                  unread, reserved (retired AMO lock; bank: s2_amo_read_completed, tied to 0)
//   amo_lock_set_line                    (new, Tier 2)                  unread, reserved (retired AMO lock; bank: s2_line_addr)
//   offer_valid                          (was sel_valid)                a snoop is offered to Priority Select
//   offer_entry_id                       (was sel_id)                   entry number of the offered snoop
//   offer_line_addr                      (was sel_line)                 line address of the offered snoop
//   offer_invalidate                     (was sel_inv)                  1 = invalidate, 0 = read
//   offer_granted                        (was grant)                    Priority Select granted the offered snoop
//   s2_action_valid                      (was s2_action_valid)                Stage 2 decided the snoop must wait or is finished
//   s2_action_entry_id                   (was act_sid)                  entry number of that snoop
//   s2_action_code                       (was s2_action_code)                 SNP_ACTION_DONE / SNP_ACTION_WAIT_MSHR / SNP_ACTION_WAIT_VC
//   s2_action_wait_id                    (was s2_action_wait_id)                   MSHR entry or victim-cache slot waited for
//   mshr_entry_freed                     (was mshr_freed)               one bit per MSHR entry: became free (wake-up)
//   victim_slot_freed                    (was vc_freed)                 one bit per victim-cache slot: became free (wake-up)
//   writeback_pending_mask               (new, cache_v7 R2)             one bit per victim-cache slot: WBPEND, no ack yet
//   writeback_pending_lines              (new, cache_v7 R2)             line address of every victim-cache slot
//   buffer_empty                         (was empty)                    no entry is in use
//
// VERILOG WORDS USED IN THIS FILE
//   reg [1:0] hs [0:ENTRIES-1]   an array of N registers of 2 bits: entry_state_q[i] is the state of entry i
//   !(|infl)               NOT (any bit of infl is 1) = "no entry is in the pipeline"
//   function pick_wait_state    a formula: given the Stage 2 wait code it returns the entry state to enter
// ============================================================================

`default_nettype none
`include "l1d_defines.vh"

module l1d_snoop_buf #(`L1D_PARAMS) (
    clk, rst,
    new_snoop_valid, new_snoop_line_addr, new_snoop_invalidate, new_snoop_ready,
    amo_lock_snoop_hold, amo_lock_line, amo_read_in_pipeline, amo_lock_set_valid, amo_lock_set_line,
    offer_valid, offer_entry_id, offer_line_addr, offer_invalidate, offer_granted,
    s2_action_valid, s2_action_entry_id, s2_action_code, s2_action_wait_id,
    mshr_entry_freed, victim_slot_freed,
    writeback_pending_mask, writeback_pending_lines,
    buffer_empty
);
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"

    // ENTRIES = number of entries; at least 2 even if SNP_BUF_DEPTH is set to 1
    localparam ENTRIES = (SNP_BUF_DEPTH < 2) ? 2 : SNP_BUF_DEPTH;
    // number of allocation groups of the age matrix, the same as its default (not used here: MULTI_ALLOCATE = 0)
    localparam AGE_GROUPS = 4;     // AGE_GROUPS = 4 groups

    input  wire                    clk;                   // clock: all registers change on its rising edge
    input  wire                    rst;                   // synchronous reset, active high (control state goes to its idle value)
    // new snoop from l1d_snoop_ctrl
    input  wire                    new_snoop_valid;       // a new snoop arrives from the snoop controller
    input  wire [LINE_ADDR_WIDTH-1:0]  new_snoop_line_addr;   // line address of the new snoop
    input  wire                    new_snoop_invalidate;  // 1 = invalidate (another core writes), 0 = read
    output wire                    new_snoop_ready;       // a free entry exists
    // AMO lock of this bank: RETIRED (step 4, 2026-12-03, option B). The four amo_lock_* inputs stay in the port list and are
    // unread; in l1d_bank they are constant 0 (l1d_reservation_unit outputs, and s2_amo_read_completed tied to 0 in l1d_bank_s2).
    input  wire                    amo_lock_snoop_hold;   // unread, reserved (was: the AMO lock holds snoops to amo_lock_line)
    input  wire [LINE_ADDR_WIDTH-1:0]  amo_lock_line;         // unread, reserved (was: line the AMO lock is on), LINE_ADDR_WIDTH = 58 bits
    input  wire                    amo_read_in_pipeline;  // hold all snoops (bank: an AMO read in Stage R / 1 / 2, or a refill line handover)
    input  wire                    amo_lock_set_valid;    // unread, reserved (was: the AMO lock is set at the next clock edge)
    input  wire [LINE_ADDR_WIDTH-1:0]  amo_lock_set_line;     // unread, reserved (was: the line it is set on), LINE_ADDR_WIDTH = 58 bits
    // entry offered to Priority Select
    output wire                    offer_valid;           // a snoop is offered to Priority Select
    output wire [SNP_BUF_IDX_WIDTH-1:0]     offer_entry_id;        // entry number of the offered snoop
    output wire [LINE_ADDR_WIDTH-1:0]  offer_line_addr;       // line address of the offered snoop
    output wire                    offer_invalidate;      // 1 = invalidate, 0 = read
    input  wire                    offer_granted;         // Priority Select granted the offered snoop
    // Stage 2 outcome of the snoop in the pipeline
    input  wire                    s2_action_valid;       // Stage 2 decided the snoop must wait or is finished
    input  wire [SNP_BUF_IDX_WIDTH-1:0]     s2_action_entry_id;    // entry number of that snoop
    input  wire [1:0]              s2_action_code;        // SNP_ACTION_DONE / SNP_ACTION_WAIT_MSHR / SNP_ACTION_WAIT_VC
    input  wire [WAIT_ID_WIDTH-1:0]        s2_action_wait_id;     // MSHR entry or victim-cache slot waited for
    // wake-ups
    input  wire [MSHR_ENTRIES-1:0] mshr_entry_freed;      // one bit per MSHR entry: became free (wake-up)
    input  wire [VC_SLOTS-1:0]     victim_slot_freed;     // one bit per victim-cache slot: became free (wake-up)
    // write-back first (R2, cache_v7): the victim-cache slots whose write-back is not yet acknowledged, and all slot lines
    input  wire [VC_SLOTS-1:0]     writeback_pending_mask;   // VC_SLOTS = 8 bits: slot is WBPEND (flops of l1d_victim_cache)
    input  wire [VC_SLOTS*LINE_ADDR_WIDTH-1:0] writeback_pending_lines;  // 8 x 58 bits: line address of every slot
    output wire                    buffer_empty;          // no entry is in use

    // ---- the memory of the buffer: one record per entry ----
    reg                   entry_valid_q  [0:ENTRIES-1];                    // entry is in use
    reg [1:0]             entry_state_q  [0:ENTRIES-1];                    // entry state (SNP_HEAD_READY / SNP_HEAD_IN_FLIGHT / SNP_HEAD_WAIT_MSHR / SNP_HEAD_WAIT_VC)
    reg [LINE_ADDR_WIDTH-1:0] entry_line_addr_q  [0:ENTRIES-1];                    // line address of the snoop
    reg                   entry_invalidate_q  [0:ENTRIES-1];                    // 1 = invalidate, 0 = read
    reg [WAIT_ID_WIDTH-1:0]       entry_wait_id_q [0:ENTRIES-1];                    // MSHR entry or victim slot the entry waits for
    // TIMING OPT (Tier 2): the 58-bit line compare of the candidate logic is kept in registers, so that it leaves the path to the offer:
    //   same_line_q[c][o]  = (entry_line_addr_q[c] == entry_line_addr_q[o])           same line, a symmetric matrix; written when an entry is allocated (compare of the new line with the others)
    // It is an exact copy of the compare at every clock cycle (reset: all entry lines are 0, so all are 1).
    // (The second register of Tier 2, on_lock_line_q "entry is on the AMO-locked line", was removed in step 4 with the retired lock.)
    reg [ENTRIES-1:0]           same_line_q  [0:ENTRIES-1];                    // same-line matrix, N x N bits
    // R2 (cache_v7, write-back first): entry_wb_hold_q[e] = a WBPEND victim-cache slot held the line of entry e in the
    // LAST cycle (the 58-bit compares end in this flop, rule T-2; one cycle late, covered by the clean-window hold of
    // l1d_bank_s0, see "WHEN IS A SNOOP HELD BACK?"). Reset 0: no slot is WBPEND after reset.
    reg [ENTRIES-1:0]           entry_wb_hold_q;                               // ENTRIES = 2 bits

    // ---------------- allocation: first free entry ----------------
    // a new snoop takes the lowest-numbered free entry
    wire [ENTRIES-1:0]        entry_used;
    // TIMING OPT (Tier 1, S-3): the lowest-numbered free entry as ONE-HOT bits straight from the in-use flags (prefix chain), not as a number
    // from l1d_pri_enc that every entry and the age matrix then decode again. Same entry as before. free_entry_idx (the number) is kept for the
    // simulation trace only.
    wire [ENTRIES-1:0]        free_entry_onehot;                           // lowest free entry, one-hot (zero when all are in use), ENTRIES = 2..8 bits
    reg  [ENTRIES-1:0]        free_entry_scan;
    reg                 free_seen;
    integer             free_scan_idx;
    always @* begin
        free_seen = 1'b0;
        for (free_scan_idx = 0; free_scan_idx < ENTRIES; free_scan_idx = free_scan_idx + 1) begin
            free_entry_scan[free_scan_idx] = ~entry_used[free_scan_idx] & ~free_seen;
            free_seen    = free_seen | ~entry_used[free_scan_idx];
        end
    end
    assign free_entry_onehot = free_entry_scan;
    wire                any_free = ~&entry_used;                // some entry is free
    reg  [SNP_BUF_IDX_WIDTH-1:0] free_entry_idx;                          // number of the free entry (trace only)
    integer             free_encode_idx;
    always @* begin
        free_entry_idx = {SNP_BUF_IDX_WIDTH{1'b0}};
        for (free_encode_idx = 0; free_encode_idx < ENTRIES; free_encode_idx = free_encode_idx + 1)
            if (free_entry_onehot[free_encode_idx]) free_entry_idx = free_entry_idx | free_encode_idx[SNP_BUF_IDX_WIDTH-1:0];
    end
    assign new_snoop_ready = any_free;
    wire allocate_now   = new_snoop_valid && any_free;

    // ---------------- which entries may go ----------------
    // age matrix output (who arrived before whom), entries in the pipeline (infl), and the candidates that may go (cand)
    wire [ENTRIES*ENTRIES-1:0] older_than_flat;
    wire [ENTRIES-1:0]   entry_in_flight;
    reg  [ENTRIES-1:0]   candidate_mask;
    integer candidate_idx;
    integer other_idx;

    genvar entry_idx;
    generate
        for (entry_idx = 0; entry_idx < ENTRIES; entry_idx = entry_idx + 1) begin : g_entry
            assign entry_used[entry_idx] = entry_valid_q[entry_idx];
            assign entry_in_flight[entry_idx] = entry_valid_q[entry_idx] && (entry_state_q[entry_idx] == SNP_HEAD_IN_FLIGHT);
        end
    endgenerate

    // ---- which entries may be offered: READY, the bank does not hold all snoops (amo_read_in_pipeline),
    //      and no older snoop to the same line ----
    // Step 4 (retired AMO lock): the factor !(amo_lock_snoop_hold && on_lock_line_q[c]) is removed. amo_lock_snoop_hold is
    // constant 0 in l1d_bank, so the factor was !(0 && x) = 1 and the mask has the same value in every cycle.
    always @* begin
        for (candidate_idx = 0; candidate_idx < ENTRIES; candidate_idx = candidate_idx + 1) begin
            // R2 (cache_v7): !entry_wb_hold_q = no unacknowledged write-back of this line (one more flop input of the AND)
            candidate_mask[candidate_idx] = entry_valid_q[candidate_idx] && (entry_state_q[candidate_idx] == SNP_HEAD_READY) && !amo_read_in_pipeline &&
                                            !entry_wb_hold_q[candidate_idx];
            for (other_idx = 0; other_idx < ENTRIES; other_idx = other_idx + 1)
                if (other_idx != candidate_idx && entry_valid_q[other_idx] && older_than_flat[other_idx*ENTRIES + candidate_idx] && same_line_q[other_idx][candidate_idx])    // Tier 2: same_line_q[o][c] = (entry_line_addr_q[o] == entry_line_addr_q[c])
                    candidate_mask[candidate_idx] = 1'b0;                  // an older snoop to the same line goes first
        end
    end

    // the oldest candidate is the one offered (age matrix)
    wire any_candidate;
    wire [ENTRIES-1:0] oldest_candidate_onehot;                               // the oldest candidate, one-hot (zero when none), ENTRIES = 2..8 bits
    l1d_age_matrix #(.ENTRIES(ENTRIES), .IDX_WIDTH(SNP_BUF_IDX_WIDTH), .ONEHOT_ALLOCATE(1), .ONEHOT_ENCODE(1), .MULTI_GROUPS(AGE_GROUPS)) u_snoop_age_matrix (   // Tier 1: one-hot allocate, OR-encoded index; MULTI_GROUPS = AGE_GROUPS = 4 groups (sets the width of allocate_group_onehot)
        .clk             (clk),
        .rst             (rst),
        .allocate_valid  (allocate_now),
        .allocate_index  ({SNP_BUF_IDX_WIDTH{1'b0}}),
        .allocate_onehot (free_entry_onehot),
        .allocate_group_onehot ({(AGE_GROUPS*ENTRIES){1'b0}}),   // not used (MULTI_ALLOCATE = 0): tied to 0, AGE_GROUPS*ENTRIES = 8 bits at the default ENTRIES = 2 (32 bits at ENTRIES = 8)
        .candidate_mask  (candidate_mask),
        .older_than_flat (older_than_flat),
        .oldest_onehot   (oldest_candidate_onehot),
        .oldest_index    (offer_entry_id),
        .any_candidate   (any_candidate)
    );

    // ---- outputs: offer the oldest candidate, but only while no snoop of this bank is in the pipeline ----
    assign offer_valid = any_candidate && !(|entry_in_flight);
    // TIMING OPT (Tier 1, S-2): the line address and the invalidate bit by AND-OR with the one-hot oldest candidate, not by the binary number.
    // The old code showed entry 0 when nothing is offered (the number is 0 then); entry 0 is also selected when no other entry is, so the
    // ports are identical in every cycle.
    wire [ENTRIES-1:0] offer_onehot = {oldest_candidate_onehot[ENTRIES-1:1], ~|oldest_candidate_onehot[ENTRIES-1:1]};   // one-hot select of the offered entry, ENTRIES = 2..8 bits
    reg  [LINE_ADDR_WIDTH-1:0] offer_line_sel;
    reg                    offer_invalidate_sel;
    integer                offer_idx;
    always @* begin
        offer_line_sel = {LINE_ADDR_WIDTH{1'b0}};
        offer_invalidate_sel  = 1'b0;
        for (offer_idx = 0; offer_idx < ENTRIES; offer_idx = offer_idx + 1) begin
            offer_line_sel = offer_line_sel | ({LINE_ADDR_WIDTH{offer_onehot[offer_idx]}} & entry_line_addr_q[offer_idx]);
            offer_invalidate_sel  = offer_invalidate_sel  | (offer_onehot[offer_idx] & entry_invalidate_q[offer_idx]);
        end
    end
    assign offer_line_addr  = offer_line_sel;
    assign offer_invalidate = offer_invalidate_sel;
    assign buffer_empty     = ~|entry_used;

    // state an entry enters for a wait code, or READY if the event it would
    // wait for happens in this very cycle
    // pick_wait_state(code, id): the entry state for a Stage 2 wait code, or READY if the awaited MSHR entry / victim slot was
    // freed in THIS very cycle (otherwise the wake-up would be missed).
    function [1:0] pick_wait_state;
        input [1:0]       wait_code;
        input [WAIT_ID_WIDTH-1:0] wait_id;
        begin
            case (wait_code)
                SNP_ACTION_WAIT_MSHR: pick_wait_state = mshr_entry_freed[wait_id[MSHR_ID_WIDTH-1:0]] ? SNP_HEAD_READY : SNP_HEAD_WAIT_MSHR;
                SNP_ACTION_WAIT_VC:   pick_wait_state = victim_slot_freed[wait_id[VC_ID_WIDTH-1:0]]     ? SNP_HEAD_READY : SNP_HEAD_WAIT_VC;
                default:    pick_wait_state = SNP_HEAD_READY;
            endcase
        end
    endfunction

    // ---- TIMING OPT (Tier 2): the compares that fill same_line_q. They sit at the END of a path (flop or input -> compare -> flop), not
    //      in front of the offer. new_line_matches_entry[o] = the new snoop is on the line of entry o.
    //      (The three lock-line compares that filled on_lock_line_q were removed in step 4 with the retired AMO lock.) ----
    wire [ENTRIES-1:0] new_line_matches_entry;                       // new snoop line == line of entry o, ENTRIES = 2 bits
    generate
        for (entry_idx = 0; entry_idx < ENTRIES; entry_idx = entry_idx + 1) begin : g_line_compare
            assign new_line_matches_entry[entry_idx] = (new_snoop_line_addr == entry_line_addr_q[entry_idx]);
        end
    endgenerate

    // ---- R2 (cache_v7, write-back first): does a WBPEND victim-cache slot hold the line of an entry? ----
    // Two compare sets, selected LAST by the allocation (so the late allocate_now meets only a 2:1 mux before the flop):
    //   new_line_wb_pending       = some WBPEND slot holds the line of the snoop arriving now
    //   entry_line_wb_pending[e]  = some WBPEND slot holds the line stored in entry e
    // entry_wb_hold_q[e] takes the first when entry e is allocated now, else the second. All compares end in the flop (T-2).
    reg                 new_line_wb_pending;                         // the arriving snoop's line is in a WBPEND slot
    reg  [ENTRIES-1:0]  entry_line_wb_pending;                       // entry e's line is in a WBPEND slot, ENTRIES = 2 bits
    integer             wb_slot_idx;                                 // loop: victim-cache slot walked by the compare
    integer             wb_entry_idx;                                // loop: snoop buffer entry walked by the compare
    always @* begin : wb_pending_match_proc
        new_line_wb_pending   = 1'b0;
        entry_line_wb_pending = {ENTRIES{1'b0}};
        for (wb_slot_idx = 0; wb_slot_idx < VC_SLOTS; wb_slot_idx = wb_slot_idx + 1) begin
            // slot wb_slot_idx is WBPEND and holds the arriving line (58-bit compare)
            new_line_wb_pending = new_line_wb_pending ||
                (writeback_pending_mask[wb_slot_idx] &&
                 (writeback_pending_lines[wb_slot_idx*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH] == new_snoop_line_addr));
            for (wb_entry_idx = 0; wb_entry_idx < ENTRIES; wb_entry_idx = wb_entry_idx + 1)
                // slot wb_slot_idx is WBPEND and holds the line of entry wb_entry_idx (58-bit compare)
                entry_line_wb_pending[wb_entry_idx] = entry_line_wb_pending[wb_entry_idx] ||
                    (writeback_pending_mask[wb_slot_idx] &&
                     (writeback_pending_lines[wb_slot_idx*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH] == entry_line_addr_q[wb_entry_idx]));
        end
    end // always wb_pending_match_proc

    integer hold_entry_idx;                                          // loop: entry whose hold flag is loaded
    always @(posedge clk) begin : wb_hold_proc
        if (rst) begin
            entry_wb_hold_q <= {ENTRIES{1'b0}};                      // no slot is WBPEND after reset
        end else begin
            for (hold_entry_idx = 0; hold_entry_idx < ENTRIES; hold_entry_idx = hold_entry_idx + 1)
                // allocated now: the new line's match; else the stored line's match (a free entry's flag is never read)
                entry_wb_hold_q[hold_entry_idx] <= (allocate_now && free_entry_onehot[hold_entry_idx]) ? new_line_wb_pending
                                                                                                       : entry_line_wb_pending[hold_entry_idx];
        end
    end // always wb_hold_proc

    // ---- the entry state machine (clocked) ----
    integer state_entry_idx;
    integer pair_entry_idx;
    always @(posedge clk) begin
        if (rst) begin
            for (state_entry_idx = 0; state_entry_idx < ENTRIES; state_entry_idx = state_entry_idx + 1) begin
                entry_valid_q[state_entry_idx]  <= 1'b0;
                entry_state_q[state_entry_idx]  <= SNP_HEAD_READY;
                entry_line_addr_q[state_entry_idx]  <= {LINE_ADDR_WIDTH{1'b0}};
                entry_invalidate_q[state_entry_idx]  <= 1'b0;
                entry_wait_id_q[state_entry_idx] <= {WAIT_ID_WIDTH{1'b0}};
                same_line_q[state_entry_idx]  <= {ENTRIES{1'b1}};                  // Tier 2: after reset all lines are 0, so every pair is on the same line
            end
        end else begin
            // wake-ups (the explicit events below override them)
            for (state_entry_idx = 0; state_entry_idx < ENTRIES; state_entry_idx = state_entry_idx + 1) begin
                case (entry_state_q[state_entry_idx])
                    SNP_HEAD_WAIT_MSHR: if (mshr_entry_freed[entry_wait_id_q[state_entry_idx][MSHR_ID_WIDTH-1:0]]) entry_state_q[state_entry_idx] <= SNP_HEAD_READY;
                    SNP_HEAD_WAIT_VC:   if (victim_slot_freed[entry_wait_id_q[state_entry_idx][VC_ID_WIDTH-1:0]])     entry_state_q[state_entry_idx] <= SNP_HEAD_READY;
                    default: ;
                endcase
                // TIMING OPT (Tier 1, S-2 / S-3): the events per entry with one-hot selects (free_entry_onehot, oldest_candidate_onehot) and no decoded numbers for the
                // allocation and the grant; same order of the statements as before, so the same event wins when two hit one entry.
                if (allocate_now && free_entry_onehot[state_entry_idx]) begin
                    entry_valid_q[state_entry_idx] <= 1'b1;
                    entry_state_q[state_entry_idx] <= SNP_HEAD_READY;
                    entry_line_addr_q[state_entry_idx] <= new_snoop_line_addr;
                    entry_invalidate_q[state_entry_idx] <= new_snoop_invalidate;
                end
                // Tier 2: same-line matrix. When entry s or entry pair_entry_idx is allocated, the pair (s, pair_entry_idx) is compared (with the old line of the other one).
                for (pair_entry_idx = 0; pair_entry_idx < ENTRIES; pair_entry_idx = pair_entry_idx + 1) begin
                    if (pair_entry_idx != state_entry_idx) begin
                        if (allocate_now && free_entry_onehot[state_entry_idx])       same_line_q[state_entry_idx][pair_entry_idx] <= new_line_matches_entry[pair_entry_idx];
                        else if (allocate_now && free_entry_onehot[pair_entry_idx]) same_line_q[state_entry_idx][pair_entry_idx] <= new_line_matches_entry[state_entry_idx];
                    end
                end
                if (offer_granted && oldest_candidate_onehot[state_entry_idx])        // (offer_granted comes only with offer_valid)
                    entry_state_q[state_entry_idx] <= SNP_HEAD_IN_FLIGHT;
                if (s2_action_valid && (s2_action_entry_id == state_entry_idx[SNP_BUF_IDX_WIDTH-1:0])) begin   // state_entry_idx = 0 .. ENTRIES-1 = 0 .. 1 fits SNP_BUF_IDX_WIDTH = 1 bit
                    if (s2_action_code == SNP_ACTION_DONE) begin
                        entry_valid_q[state_entry_idx] <= 1'b0;
                        entry_state_q[state_entry_idx] <= SNP_HEAD_READY;
                    end else begin
                        entry_state_q[state_entry_idx]  <= pick_wait_state(s2_action_code, s2_action_wait_id);
                        entry_wait_id_q[state_entry_idx] <= s2_action_wait_id;
                    end
                end
            end
        end
    end

// ---- simulation-only trace (compiled only when L1D_DEBUG is defined): arrivals, state changes, STUCK report ----

endmodule

`default_nettype wire
