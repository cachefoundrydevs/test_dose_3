// ============================================================================
// l1d_age_matrix.v  -  who arrived first?  (remembers the allocation order of N entries)
// ============================================================================
// IN SIMPLE WORDS
//   N places (seats, slots) get filled and freed over time. This block remembers, for every
//   pair of places (i, j), whether i was allocated BEFORE j. From that it can name the OLDEST
//   one among any chosen group (the candidates) in the same cycle.
//
//   older_than[i][j] = 1   means   entry i was allocated before entry j     (i is older than j)
//
//   When entry k is allocated (allocate_valid = 1, allocate_index = k):
//       row k    is cleared  -> k is older than nobody (k is now the youngest)
//       column k is set      -> everybody else is older than k
//   A freed entry needs no action: when it is allocated again it is simply the youngest again.
//
//   Worked example, ENTRIES = 4. Entries 2, 0 and 3 are allocated in this order:
//        alloc 2:  column 2 set for rows 0,1,3     ("0,1,3 are older than 2" - only entries in use matter)
//        alloc 0:  row 0 cleared, column 0 set for rows 1,2,3     -> older_than[2][0] = 1: 2 is older than 0
//        alloc 3:  row 3 cleared, column 3 set for rows 0,1,2     -> 0 and 2 are both older than 3
//        Oldest of {0,2,3} = 2 (nobody in that group is older than 2).   Oldest of {0,3} = 0.
//   (Only the entries that are in use matter; the `candidate_mask` selects them.)
//
// WHERE IT IS USED (3 users in cache_v2)
//   - l1d_lsu_req_buf  oldest READY request that the inflight tracker does not block
//   - l1d_snoop_buf    oldest snoop that may go
//   - l1d_victim_cache which clean slot to drop first. NOTE: this "LRU" is really insertion order,
//                      because the age is written only when a line is inserted, not when it is hit.
//   The matrix itself (older_than_flat) is also read by l1d_inflight_tracker.
//
// PORTS (new name, old name, meaning)
//   allocate_valid                       (was alloc)                    1 = entry allocate_index is allocated (becomes the youngest) this cycle
//   allocate_index                       (was alloc_idx)                number of the entry being allocated
//   candidate_mask                       (was mask)                     entries that take part in the "who is oldest" choice
//   older_than_flat                      (was older_than_flat)               bit [i*ENTRIES+j] = 1 means entry i is older than entry j
//   oldest_onehot                        (was oldest)                   one-hot oldest candidate (zero when no candidate)
//   oldest_index                         (was oldest_idx)               number of the oldest candidate
//   any_candidate                        (was any)                      1 when at least one candidate exists
//
// HOW IT WORKS
//   - `older` is the N x N flip-flop matrix, updated at the clock edge on allocation.
//   - oldest_onehot[a] is combinational: candidate a is the oldest if NO other candidate b is older than a.
//   - l1d_pri_enc turns that one-hot into a number (oldest_index) and gives any_candidate.
//   The candidate_mask must contain only entries that are filled; this is not checked.
//
// VERILOG WORDS USED IN THIS FILE
//   reg [ENTRIES-1:0] older [0:ENTRIES-1]   an array of N rows, each row N bits: older_than[i][j] is bit j of row i
//   older_than_flat[g*ENTRIES +: ENTRIES]   "the N bits starting at bit g*ENTRIES": row g copied into one wide bus
//   genvar + generate for       repeats a line of hardware for g = 0 .. ENTRIES-1 when the design is built
// ============================================================================

`default_nettype none

// TIMING OPT (cache_v2_name_changed_timing_opt, OPT_LOG.md Tier 1, M-1 / L-3 / S-3): two optional features, both OFF by default so that the
// other user (l1d_victim_cache) is unchanged:
//   ONEHOT_ALLOCATE = 1  the entry being allocated is given as a ONE-HOT vector allocate_onehot (the caller picks the free entry as one-hot
//                     bits), not as a number: no decode of a number in the matrix update. allocate_index is then unused.
//   ONEHOT_ENCODE   = 1  oldest_index is an OR-encode of oldest_onehot instead of the priority chain of l1d_pri_enc. Exact because oldest_onehot is
//                     one-hot or zero: the matrix is a strict order among the allocated entries and the candidates are allocated entries.
//                     A simulation check prints an ERROR if oldest_onehot is ever not one-hot (then keep ONEHOT_ENCODE = 0).
// cache_v6 (MULTI_ALLOCATE = 1, user of l1d_req_tracker): SEVERAL entries may be allocated in ONE cycle, in a known order. The caller
// gives MULTI_GROUPS one-hot vectors allocate_group_onehot (group g at bits [g*ENTRIES +: ENTRIES], group 0 the OLDEST of the new ones, a
// group may be all zero). Update: an entry of group g gets row = OR of the groups after g (it is older than the later arrivals of
// this cycle); every entry that is not allocated now gets the OR of all groups added to its row (it is older than all of them).
// With MULTI_ALLOCATE = 0 the module is unchanged (allocate_valid / allocate_index / allocate_onehot).
module l1d_age_matrix #(
    parameter ENTRIES     = 8,
    parameter IDX_WIDTH = (ENTRIES > 1) ? $clog2(ENTRIES) : 1,
    parameter ONEHOT_ALLOCATE = 0,
    parameter ONEHOT_ENCODE   = 0,
    parameter MULTI_ALLOCATE  = 0,                           // default 0: one allocation per cycle; 1 = up to MULTI_GROUPS ordered allocations per cycle
    parameter MULTI_GROUPS = 4                            // default 4: allocation groups (ranks) per cycle with MULTI_ALLOCATE = 1
) (
    input  wire             clk,                          // clock: all registers change on its rising edge
    input  wire             rst,                          // synchronous reset, active high (control state goes to its idle value)
    input  wire             allocate_valid,               // 1 = entry allocate_index is allocated (becomes the youngest) this cycle
    input  wire [IDX_WIDTH-1:0] allocate_index,               // number of the entry being allocated
    input  wire [ENTRIES-1:0]     allocate_onehot,              // the same entry as one-hot bits (used only with ONEHOT_ALLOCATE = 1)
    input  wire [MULTI_GROUPS*ENTRIES-1:0] allocate_group_onehot, // MULTI_ALLOCATE = 1: the entries allocated this cycle, one one-hot per rank, 4*8 = 32 bits
    input  wire [ENTRIES-1:0]     candidate_mask,           // candidates for "oldest"
    output wire [ENTRIES*ENTRIES-1:0]   older_than_flat,              // bit [i*ENTRIES+j] = 1 means entry i is older than entry j
    output reg  [ENTRIES-1:0]     oldest_onehot,                // one-hot oldest candidate (zero when no candidate)
    output wire [IDX_WIDTH-1:0] oldest_index,                 // number of the oldest candidate
    output wire             any_candidate                 // 1 when at least one candidate exists
);

    // the matrix: older_than[i][j] = 1 means entry i was allocated before entry j
    reg [ENTRIES-1:0] older_than [0:ENTRIES-1];              // older_than[i][j]
    integer entry_idx;

    // ---- MULTI_ALLOCATE: all entries allocated this cycle, per group the OR of the LATER groups, and the next row of every entry:
    //      a new entry's row = the later arrivals of this cycle; an old entry's row = its row plus every new one (combinational) ----
    reg [ENTRIES-1:0] allocated_now_mask;                  // every entry allocated this cycle, ENTRIES = 8 bits
    reg [ENTRIES-1:0] later_groups_mask [0:MULTI_GROUPS-1];   // per group: the entries of the groups after it, 4 x 8 bits
    reg [ENTRIES-1:0] older_row_next [0:ENTRIES-1];     // the row every entry gets at the edge, 8 x 8 bits
    integer     group_idx;                        // loop variable: allocation group (rank)
    integer     later_group_idx;                  // loop variable: a later group
    integer     row_idx;                    // loop variable: entry whose next row is built
    always @* begin
        allocated_now_mask = {ENTRIES{1'b0}};
        for (group_idx = 0; group_idx < MULTI_GROUPS; group_idx = group_idx + 1) begin
            allocated_now_mask = allocated_now_mask | allocate_group_onehot[group_idx*ENTRIES +: ENTRIES];
            later_groups_mask[group_idx] = {ENTRIES{1'b0}};
            for (later_group_idx = group_idx + 1; later_group_idx < MULTI_GROUPS; later_group_idx = later_group_idx + 1)
                later_groups_mask[group_idx] = later_groups_mask[group_idx] | allocate_group_onehot[later_group_idx*ENTRIES +: ENTRIES];
        end
        for (row_idx = 0; row_idx < ENTRIES; row_idx = row_idx + 1) begin
            older_row_next[row_idx] = older_than[row_idx] | allocated_now_mask;
            for (group_idx = 0; group_idx < MULTI_GROUPS; group_idx = group_idx + 1)
                if (allocate_group_onehot[group_idx*ENTRIES + row_idx]) older_row_next[row_idx] = later_groups_mask[group_idx];
        end
    end

    // ---- update on allocation (clocked) ----
    always @(posedge clk) begin
        if (rst) begin
            for (entry_idx = 0; entry_idx < ENTRIES; entry_idx = entry_idx + 1)
                older_than[entry_idx] <= {ENTRIES{1'b0}};
        end else if (MULTI_ALLOCATE != 0) begin
            for (entry_idx = 0; entry_idx < ENTRIES; entry_idx = entry_idx + 1)
                older_than[entry_idx] <= older_row_next[entry_idx];
        end else if (allocate_valid) begin
            for (entry_idx = 0; entry_idx < ENTRIES; entry_idx = entry_idx + 1) begin
                if (ONEHOT_ALLOCATE != 0) begin
                    if (allocate_onehot[entry_idx]) older_than[entry_idx] <= {ENTRIES{1'b0}};        // row k: younger than all
                    else                    older_than[entry_idx] <= older_than[entry_idx] | allocate_onehot;   // column k: all older than k
                end else begin
                    if (entry_idx[IDX_WIDTH-1:0] == allocate_index) older_than[entry_idx] <= {ENTRIES{1'b0}};       // row k: younger than all; entry_idx = 0 .. ENTRIES-1 = 0 .. 7 fits IDX_WIDTH = 3 bits
                    else                older_than[entry_idx][allocate_index] <= 1'b1; // column k: all older than k
                end
            end
        end
    end

    // ---- copy the matrix into the one-bit-per-pair output bus (row g at [g*ENTRIES +: ENTRIES]) ----
    genvar flat_row_idx;
    generate
        for (flat_row_idx = 0; flat_row_idx < ENTRIES; flat_row_idx = flat_row_idx + 1) begin : g_flat_row
            assign older_than_flat[flat_row_idx*ENTRIES +: ENTRIES] = older_than[flat_row_idx];
        end
    endgenerate

    // ---- choose the oldest candidate (combinational) ----
    // candidate a is oldest if no other candidate b is older than a
    integer candidate_idx;
    integer rival_idx;
    always @* begin
        for (candidate_idx = 0; candidate_idx < ENTRIES; candidate_idx = candidate_idx + 1) begin
            oldest_onehot[candidate_idx] = candidate_mask[candidate_idx];
            for (rival_idx = 0; rival_idx < ENTRIES; rival_idx = rival_idx + 1)
                if (rival_idx != candidate_idx && candidate_mask[rival_idx] && older_than[rival_idx][candidate_idx])
                    oldest_onehot[candidate_idx] = 1'b0;
        end
    end

    // number of the oldest candidate, and "is there any candidate"
    generate
        if (ONEHOT_ENCODE != 0) begin : g_onehot_encode
            // OR-encode: bit k of the number = OR of the one-hot bits whose number has bit k set (no priority chain)
            reg [IDX_WIDTH-1:0] oldest_index_or;
            integer encode_idx;
            always @* begin
                oldest_index_or = {IDX_WIDTH{1'b0}};
                for (encode_idx = 0; encode_idx < ENTRIES; encode_idx = encode_idx + 1)
                    if (oldest_onehot[encode_idx]) oldest_index_or = oldest_index_or | encode_idx[IDX_WIDTH-1:0];
            end
            assign oldest_index  = oldest_index_or;
            assign any_candidate = |oldest_onehot;
        end else begin : g_priority_encode
            l1d_pri_enc #(.REQUESTERS(ENTRIES), .IDX_WIDTH(IDX_WIDTH)) u_oldest_priority_encoder (
                .request_bits     (oldest_onehot),
                .lowest_set_index (oldest_index),
                .any_set          (any_candidate)
            );
        end
    endgenerate

    // Simulation check for ONEHOT_ENCODE (the oldest candidate must be one-hot or zero): not in this cache_for_synth copy
    // (the simulation-only code and its translate_off / translate_on pragma comments were removed for synthesis, 2026-12-01).

endmodule

`default_nettype wire
