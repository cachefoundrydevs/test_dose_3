// ============================================================================
// l1d_mshr.v  -  the cacheable MSHR of one bank (MSHR_ENTRIES entries + shared logic)
// ============================================================================
// IN SIMPLE WORDS
//   When a request misses in the cache, one MSHR entry takes charge of bringing the line in (from memory, or back from
//   the victim cache) while the pipeline carries on with other requests. This file contains the MSHR_ENTRIES (8) copies
//   of l1d_mshr_entry (generate loop) plus everything they SHARE:
//
//     LOOKUP      "is this line already being brought in?"  TIMING OPT (CB-4): each entry compares its line
//                 ONE CYCLE AHEAD with the line now in Stage 1 (lookup_line_addr_next) and keeps the answer
//                 in the flop lookup_line_match_q; in Stage 2 the match is lookup_line_match_q AND busy (no 58-bit compare);
//                 l1d_pri_enc gives the entry number (lookup_hit, lookup_entry_id).
//     ALLOCATION  the first free entry takes a new miss (can_allocate, allocate_entry_id).
//     THREE ROUND-ROBIN ARBITERS (l1d_arb_rr), because many entries may want ONE shared resource at the same time:
//                   u_read_addr_arbiter  entries with an AXI read address to send  -> the bank's read channel
//                   u_rsp_arbiter  entries with a response (load data / store ack) -> Stage 3 of the pipeline
//                   u_token_arbiter  entries asking for a refill slot (token)   -> Priority Select
//     R BEATS     AXI read beats are steered to the entry named by the AXI id (the sub id = entry number).
//     INSTALL DATA Stage 1 and Stage 2 read an entry's install state / slot / line by entry number
//                 (s1_install_*, s2_install_*).
//   The non-cacheable accesses are NOT here; they are in l1d_mshr_nc.
//
// v2 ADDITIONS
//   unique reads (axi_read_req_unique = ARUSER[0]), the RUSER shared bit (axi_read_beat_shared), the L2 dirty bit
//   (axi_read_beat_dirty: a refill granted UD installs M), the install state of an
//   entry (s1_install_state) and lookup_entry_has_data for snoops (the matching entry already holds the line).
//
// A MISS FROM START TO FINISH (cacheable fetch)
//   Stage 2: lookup miss -> allocate an entry (the primary request's seat becomes OWNED)
//   entry:   E_AR (arbiter sends the read address) -> ENTRY_COLLECT_BEATS (beats arrive) -> ENTRY_MERGE_STORE -> ENTRY_RESPOND (answers the CPU through
//            Stage 3) -> ENTRY_WAIT_TOKEN (arbiter asks Priority Select) -> ENTRY_INSTALL (S1 picks a victim way, S2 writes line + tag)
//            -> ENTRY_IDLE and entry_freed_pulses[entry] = 1, which wakes the seats that were waiting for it.
//
// PORTS (new name, old name, meaning)
//   lookup_line_addr_next                (new in CB-4)                  line looked up in the NEXT cycle (bank: s1_line_addr)
//   lookup_line_addr                     (was lk_line)                  line address looked up (is it already coming?); CB-4: check only
//   lookup_hit                           (was lk_hit)                   an entry already works on that line
//   lookup_entry_id                      (was lk_id)                    that entry's number
//   lookup_entry_has_data                (was lk_has_data)              that entry already holds the line
//   allocate_valid                       (was alloc)                    allocate an entry this cycle
//   allocate_line_addr                   (was a_line)                   line address of the miss
//   allocate_is_swap                     (was a_swap)                   1 = swap from the victim cache
//   allocate_swap_line_data              (was a_swap_data)              line data from the victim-cache slot
//   allocate_swap_dirty                  (was a_swap_dirty)             that line was dirty
//   allocate_swap_shared                 (was a_swap_shared)            that line was shared
//   allocate_swap_vc_slot                (was a_swap_slot)              victim-cache slot it comes from
//   allocate_unique_read                 (was a_unique)                 the fetch needs the line unique
//   allocate_seat                        (was a_seat)                   LSU seat of the primary request
//   allocate_is_write                    (was a_rd_wr)                  primary request is a store
//   allocate_access_size                 (was a_size)                   primary request size
//   allocate_master_id                   (was a_mid)                    primary request master id
//   allocate_rob_index                   (was a_idx)                    primary request ROB index
//   allocate_port                        (new in A2)                    request port (0..LSU_PORTS-1) of the primary request; goes back in the response
//   allocate_byte_offset                 (was a_off)                    primary request byte offset
//   allocate_store_data                  (was port_a_wr_data)                  primary request store data
//   can_allocate                         (was can_alloc)                a free entry exists
//   allocate_entry_id                    (was alloc_id)                 number of the free entry that would be used
//   axi_read_req_valid                   (was rd_valid)                 an entry offers its AXI read address
//   axi_read_req_ready                   (was rd_ready)                 the bank's read channel takes it
//   axi_read_req_line_addr               (was rd_line)                  line address to read
//   axi_read_req_sub_id                  (was rd_sub)                   MSHR entry number, sent as the AXI id
//   axi_read_req_unique                  (was rd_unique)                unique read (ARUSER)
//   axi_read_beat_valid                  (was r_valid)                  an AXI read beat for one of the cacheable entries
//   axi_read_beat_sub_id                 (was r_sub)                    entry number from the AXI id
//   axi_read_beat_data                   (was r_data)                   beat data
//   axi_read_beat_last                   (was r_last)                   last beat of the burst
//   axi_read_beat_error                  (was r_err)                    error response
//   axi_read_beat_shared                 (was r_shared)                 RUSER: another cache keeps a copy
//   axi_read_beat_dirty                  (new, L1<->L2 doc)             the L2 hands the line over dirty (PD = 1): install M
//   response_valid                       (was resp_valid)               an entry has a response for Stage 3
//   response_packet                      (was resp_pkt)                 the response packet
//   response_seat                        (was resp_seat)                LSU seat of the response
//   response_taken                       (was resp_ack)                 Stage 3 took the response
//   refill_token_valid                   (was refill_token_valid)                an entry offers a refill token
//   refill_token_entry_id                (was refill_token_mshr_id)                   entry number of the token
//   refill_token_line_addr               (was refill_token_line_addr)                 line address of the token
//   refill_token_granted                 (was tok_gnt)                  Priority Select granted the token
//   s1_install_entry_id                  (was q1_id)                    entry being installed (read by Stage 1)
//   s1_install_state                     (was install_state)                 MESI state to install
//   s1_install_is_swap                   (was install_is_swap)                  the install is a swap (the victim goes to the reserved slot)
//   s1_install_vc_slot                   (was install_vc_slot)                  victim-cache slot of the swap
//   s2_install_entry_id                  (was q2_id)                    entry being installed (read by Stage 2; CB-3: check only)
//   s2_install_entry_onehot              (new in CB-3)                  GRANULES one-hot copies of that entry (flops of l1d_bank_s1)
//   s2_install_line_data                 (was s2_install_line_data)                  line data to write into the data array
//   s1_token_held_valid                  (was held_valid)               Stage 1 held the token
//   s1_token_held_entry_id               (was held_id)                  entry of that token
//   s2_install_done_valid                (was inst_valid)               Stage 2 installed a line
//   s2_install_done_entry_id             (was inst_id)                  entry that was installed
//   any_entry_busy                       (was busy_any)                 at least one entry is in use
//   entry_freed_pulses                   (was freed)                    one bit per entry: it became free
//
// VERILOG WORDS USED IN THIS FILE
//   entry_line_addr[read_addr_gnt_idx*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH]   the line address of entry read_addr_gnt_idx, picked out of the wide bus of all entries
//   genvar g / generate for                   builds one l1d_mshr_entry per number g (instance names g_entry[g].u_mshr_entry)
//   wire [ENTRIES*RSP_WIDTH-1:0] entry_rsp_packet                 the response packets of all entries laid end to end
// ============================================================================

`define L1D_CHECK_M7
`default_nettype none
`include "l1d_defines.vh"

module l1d_mshr #(`L1D_PARAMS) (
    clk, rst,
    lookup_line_addr_next, lookup_line_addr, lookup_hit, lookup_entry_id, lookup_entry_has_data,
    allocate_valid, allocate_line_addr, allocate_is_swap, allocate_swap_line_data, allocate_swap_dirty, allocate_swap_shared, allocate_swap_vc_slot,
    allocate_unique_read, allocate_seat, allocate_is_write, allocate_no_response, allocate_is_prefetch, allocate_access_size, allocate_master_id, allocate_rob_index, allocate_port, allocate_byte_offset, allocate_store_data, can_allocate, allocate_entry_id, prefetch_can_allocate,
    axi_read_req_valid, axi_read_req_ready, axi_read_req_line_addr, axi_read_req_sub_id, axi_read_req_unique,
    axi_read_beat_valid, axi_read_beat_sub_id, axi_read_beat_data, axi_read_beat_last, axi_read_beat_error, axi_read_beat_shared, axi_read_beat_dirty,
    response_valid, response_packet, response_seat, response_taken,
    refill_token_valid, refill_token_entry_id, refill_token_line_addr, refill_token_granted,
    s1_install_entry_id, s1_install_state, s1_install_is_swap, s1_install_vc_slot, s1_install_is_prefetch,
    s2_install_entry_id, s2_install_entry_onehot, s2_install_line_data,
    s1_token_held_valid, s1_token_held_entry_id, s2_install_done_valid, s2_install_done_entry_id,
    any_entry_busy, entry_freed_pulses
);
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"

    // ENTRIES = number of entries
    localparam ENTRIES = MSHR_ENTRIES;

    input  wire                        clk;               // clock: all registers change on its rising edge
    input  wire                        rst;               // synchronous reset, active high (control state goes to its idle value)
    // lookup (Stage 2)
    input  wire [LINE_ADDR_WIDTH-1:0]      lookup_line_addr_next;  // CB-4: line looked up in the NEXT cycle, LINE_ADDR_WIDTH = 58 bits
                                                               // (bank: s1_line_addr, which becomes s2_line_addr at every edge, no stall)
    input  wire [LINE_ADDR_WIDTH-1:0]      lookup_line_addr;  // line looked up now (bank: s2_line_addr); CB-4: read only by the check
    output wire                        lookup_hit;        // an entry already works on that line
    output wire [MSHR_ID_WIDTH-1:0]        lookup_entry_id;   // that entry's number
    output wire                        lookup_entry_has_data;  // that entry already holds the line
    // allocation (Stage 2)
    input  wire                        allocate_valid;    // allocate an entry this cycle
    input  wire [LINE_ADDR_WIDTH-1:0]      allocate_line_addr;  // line address of the miss
    input  wire                        allocate_is_swap;  // 1 = swap from the victim cache
    input  wire [LINE_WIDTH-1:0]           allocate_swap_line_data;  // line data from the victim-cache slot
    input  wire                        allocate_swap_dirty;  // that line was dirty
    input  wire                        allocate_swap_shared;  // that line was shared
    input  wire [VC_ID_WIDTH-1:0]          allocate_swap_vc_slot;  // victim-cache slot it comes from
    input  wire                        allocate_unique_read;  // the fetch needs the line unique
    input  wire [SEAT_IDX_WIDTH-1:0]           allocate_seat;     // LSU seat of the primary request
    input  wire                        allocate_is_write; // primary request is a store
    input  wire                        allocate_no_response;  // cache_v2_bank_pipe: fetch only, do not answer (an AMO miss: it retries after the install)
    input  wire                        allocate_is_prefetch;  // cache_v6: the allocation is a prefetch (no answer; at most PF_MSHR_MAX such entries)
    input  wire [ACCESS_SIZE_WIDTH-1:0]    allocate_access_size;  // primary request size
    input  wire [MASTER_ID_WIDTH-1:0]   allocate_master_id;  // primary request master id
    input  wire [ROB_IDX_WIDTH-1:0]         allocate_rob_index;  // primary request ROB index
    input  wire [PORT_IDX_WIDTH-1:0]           allocate_port;  // request port of the primary request, PORT_IDX_WIDTH = 2 bits (4 ports); carried to the response so it goes back to the right port
    input  wire [OFFSET_WIDTH-1:0]         allocate_byte_offset;  // primary request byte offset
    input  wire [WRITE_DATA_WIDTH-1:0] allocate_store_data;  // primary request store data
    output wire                        can_allocate;      // a free entry exists
    output wire [MSHR_ID_WIDTH-1:0]        allocate_entry_id; // number of the free entry that would be used
    output wire                        prefetch_can_allocate;  // cache_v6: fewer than PF_MSHR_MAX prefetch entries are busy (flop)
    // AXI read address (to the bank's read channel)
    output wire                        axi_read_req_valid;  // an entry offers its AXI read address
    input  wire                        axi_read_req_ready;  // the bank's read channel takes it
    output wire [LINE_ADDR_WIDTH-1:0]      axi_read_req_line_addr;  // line address to read
    output wire [MSHR_ID_WIDTH-1:0]        axi_read_req_sub_id;  // MSHR entry number, sent as the AXI id
    output wire                        axi_read_req_unique;  // unique read (ARUSER)
    // AXI read data (already known to be for this bank's cacheable entries)
    input  wire                        axi_read_beat_valid;  // an AXI read beat for one of the cacheable entries
    input  wire [MSHR_ID_WIDTH-1:0]        axi_read_beat_sub_id;  // entry number from the AXI id
    input  wire [AXI_DATA_WIDTH-1:0]       axi_read_beat_data;  // beat data
    input  wire                        axi_read_beat_last;  // last beat of the burst
    input  wire                        axi_read_beat_error;  // error response
    input  wire                        axi_read_beat_shared;  // RUSER: another cache keeps a copy
    input  wire                        axi_read_beat_dirty;   // the L2 hands the line over dirty (PD = 1, state UD): the entry installs M, 1 bit
    // MSHR response (2) to Stage 3
    output wire                        response_valid;    // an entry has a response for Stage 3
    output wire [RSP_WIDTH-1:0]           response_packet;   // the response packet
    output wire [SEAT_IDX_WIDTH-1:0]           response_seat;     // LSU seat of the response
    input  wire                        response_taken;    // Stage 3 took the response
    // refill token to Priority Select
    output wire                        refill_token_valid;  // an entry offers a refill token
    output wire [MSHR_ID_WIDTH-1:0]        refill_token_entry_id;  // entry number of the token
    output wire [LINE_ADDR_WIDTH-1:0]      refill_token_line_addr;  // line address of the token
    input  wire                        refill_token_granted;  // Priority Select granted the token
    // entry data for Stage 1 (install state) and Stage 2 (line)
    input  wire [MSHR_ID_WIDTH-1:0]        s1_install_entry_id;  // entry being installed (read by Stage 1)
    output wire [1:0]                  s1_install_state;  // MESI state to install
    output wire                        s1_install_is_swap;  // the install is a swap (the victim goes to the reserved slot)
    output wire [VC_ID_WIDTH-1:0]          s1_install_vc_slot;  // victim-cache slot of the swap
    output wire                        s1_install_is_prefetch;  // cache_v6: the entry being installed is a prefetch (its line gets the pf_bit)
    input  wire [MSHR_ID_WIDTH-1:0]        s2_install_entry_id;  // entry being installed (read by Stage 2; CB-3: check only)
    input  wire [GRANULES*ENTRIES-1:0]       s2_install_entry_onehot;  // CB-3: 8 one-hot copies of it (u_s1 flops), copy g at [g*8 +: 8], 64 bits
    output wire [LINE_WIDTH-1:0]           s2_install_line_data;  // line data to write into the data array
    // install results
    input  wire                        s1_token_held_valid;  // Stage 1 held the token
    input  wire [MSHR_ID_WIDTH-1:0]        s1_token_held_entry_id;  // entry of that token
    input  wire                        s2_install_done_valid;  // Stage 2 installed a line
    input  wire [MSHR_ID_WIDTH-1:0]        s2_install_done_entry_id;  // entry that was installed
    // status
    output wire                        any_entry_busy;    // at least one entry is in use
    output wire [ENTRIES-1:0]                entry_freed_pulses;  // one bit per entry: it became free

    // ---- signals from the entries, one slot per entry (entry_busy[g] belongs to entry g; wide ones are laid end to end) ----
    //   entry_busy entry in use   entry_read_addr_req wants to send an AXI read address   entry_rsp_req has a response   entry_token_req asks for a refill slot
    //   entry_is_swap entry is a swap   entry_unique_read its read is unique   entry_has_data the line is in its buffer   entry_install_state its install state
    //   entry_line_addr its line address   entry_rsp_packet/entry_rsp_seat its response packet and seat   entry_line_data its line buffer   entry_swap_vc_slot its swap slot
    wire [ENTRIES-1:0]               entry_busy, entry_read_addr_req, entry_rsp_req, entry_token_req, entry_is_swap, entry_unique_read, entry_has_data;
    wire [ENTRIES-1:0]               entry_is_prefetch;                      // cache_v6: per entry: it fetches a prefetch, ENTRIES = 8 bits
    wire [ENTRIES-1:0]               entry_busy_prefetch;                    // 2g5-3: per entry: busy and a prefetch (own flop), 8 bits
    wire [2*ENTRIES-1:0]             entry_install_state;
    wire [ENTRIES*LINE_ADDR_WIDTH-1:0]   entry_line_addr;
    wire [ENTRIES*RSP_WIDTH-1:0]        entry_rsp_packet;
    wire [ENTRIES*SEAT_IDX_WIDTH-1:0]        entry_rsp_seat;
    wire [ENTRIES*LINE_WIDTH-1:0]        entry_line_data;
    wire [ENTRIES*VC_ID_WIDTH-1:0]       entry_swap_vc_slot;

    // ---------------- lookup ----------------
    // ---- lookup: look-ahead match flops of the busy entries, then the number of the matching entry ----
    // TIMING OPT (CB-4, 2026-11-26): L6, the MSHR match computed in S1 (the victim-cache V-5 / VC-F idea).
    // Before: a CAM (l1d_cam u_cam) compared lookup_line_addr (s2_line_addr) with the 58-bit line of every busy
    // entry IN Stage 2, in front of mshr_hit -> S2 decision. CB-3 ASAP7 run (cell-to-RTL mapping inferred,
    // the report has no net names): s2_line_addr -> BUF -> XOR2 -> OR5 -> OR4 -> OR3 = 195.8 ps on the worst
    // paths to the tracker trust_state_q (-342.2 ps) and to the response mergers (-339.9 ps).
    // Now every entry compares its line with lookup_line_addr_next (s1_line_addr) one cycle EARLY into the flop
    // lookup_line_match_q[e]; Stage 2 reads lookup_match = lookup_line_match_q & entry_busy (two flops and one AND).
    // D input of lookup_line_match_q[e] (written in the g_entry loop below), selected by the FLOP entry_busy[e]:
    //   busy now : (entry_line_addr[e]          == lookup_line_addr_next)   the line of a busy entry never changes
    //   free now : (allocate_line_addr == lookup_line_addr_next)   the line it takes if allocated now
    // The late S2 decision allocate_valid (mshr_allocate) is NOT on this D input; it still reaches busy_q only.
    // WHY IT IS EXACT (lookup_match = the old CAM result in every cycle; checked below, "ERROR CB-4"):
    //   1. line_addr_q of an entry is written only in ENTRY_IDLE with its own allocate pulse (allocate_valid &&
    //      free_entry_onehot[e], and free_entry_onehot[e] => entry free), and busy_q == (state != ENTRY_IDLE) in every cycle
    //      (l1d_mshr_entry.v O-7b / P9). So a busy entry keeps its line, and a free entry takes
    //      allocate_line_addr exactly when it is allocated.
    //   2. The bank gives lookup_line_addr = s2_line_addr and lookup_line_addr_next = s1_line_addr, and s2_line_addr <=
    //      s1_line_addr at every edge out of reset, with no enable (l1d_bank_s1.v s1_to_s2_proc), so
    //      lookup_line_addr(t+1) = lookup_line_addr_next(t).
    //   3. Old match(t+1)[e] = busy(t+1)[e] & (line_addr_q(t+1)[e] == lookup_line_addr(t+1)). By cases at t:
    //        busy(t) = 1             line_addr_q(t+1) = line_addr_q(t): equal to the busy branch. If the entry is
    //                                freed at t (install done, read error), busy(t+1) = 0: both sides 0.
    //        busy(t) = 0, allocated  line_addr_q(t+1) = allocate_line_addr(t): equal to the free branch (FORWARD).
    //        busy(t) = 0, not alloc  busy(t+1) = 0: both sides 0 (lookup_line_match_q[e] is a don't-care then).
    //   4. Reset: every busy_q is 0 after a reset edge, so the first cycle after reset gives 0 on both
    //      sides (s2_line_addr is not loaded during reset; the AND with entry_busy hides that).
    // WORKED CYCLE TABLE (FORWARD case; MSHR_ENTRIES = 8, entries 0..2 busy, entry 3 the lowest free one):
    //   cycle  S2 op (s2_line_addr)                 S1 op (s1_line_addr)  entry 3        lookup_line_match_q[3] after the edge
    //   t      A: line L, MSHR and VC miss,    B: line L        free           free branch: L == L -> 1
    //             allocates entry 3 (mshr_allocate)
    //   t+1    B: line L                       C: line K        busy, line L   busy branch: L == K -> 0
    //          lookup_match[3] = 1 & 1 -> mshr_hit = 1, mshr_hit_entry_id = 3 -> B waits (ACTION_WAIT_MSHR, s2_action_wait_id 3) as with
    //          the old CAM. A look-ahead without the free branch would give 0, and B would allocate a
    //          second entry for L (a double fetch).
    //   Freed in the same cycle: at t entry 5 (line M) installs (s2_refill_install, s2_mshr_id = 5, freed pulse) and
    //   B (line M) is in S1 -> lookup_line_match_q[5] = 1, but entry_busy[5] = 0 at t+1 -> lookup_match[5] = 0, as the CAM.
    //   Token held in S1 at t (refill_token_held_by_s1): entry 5 stays busy with line M -> busy branch.
    //   A swap allocation (mshr_allocate_swap) takes s2_line_addr like a fetch: the same free branch.
    reg  [ENTRIES-1:0] lookup_line_match_q;                               // CB-4: look-ahead line match per entry, ENTRIES = 8 bits
    wire [ENTRIES-1:0] lookup_match;                                // busy entry whose line == lookup line, ENTRIES = 8 bits
    assign lookup_match = lookup_line_match_q & entry_busy;                 // CB-4: = old CAM (busy && line == lookup line)
    l1d_pri_enc #(.REQUESTERS(ENTRIES), .IDX_WIDTH(MSHR_ID_WIDTH)) u_lookup_pri_enc (
        .request_bits (lookup_match), .lowest_set_index (lookup_entry_id), .any_set (lookup_hit)
    );

    // ---------------- allocation ----------------
    // ---- allocation: the lowest-numbered entry that is not busy (can_allocate = there is one) ----
    l1d_pri_enc #(.REQUESTERS(ENTRIES), .IDX_WIDTH(MSHR_ID_WIDTH)) u_free_pri_enc (
        .request_bits (~entry_busy), .lowest_set_index (allocate_entry_id), .any_set (can_allocate)
    );
    // TIMING OPT (O-4): the same choice as one-hot bits, straight from entry_busy. Each entry takes allocate_valid with its own bit and
    // no longer compares allocate_entry_id with its number (encode, then decode again). allocate_entry_id / can_allocate stay as outputs.
    reg [ENTRIES-1:0] free_entry_onehot;                                   // lowest free entry, one-hot (zero when every entry is busy), ENTRIES = 8 bits
    reg         busy_below;                               // every lower entry is busy
    integer     free_entry_idx;
    always @* begin
        busy_below = 1'b1;
        for (free_entry_idx = 0; free_entry_idx < ENTRIES; free_entry_idx = free_entry_idx + 1) begin
            free_entry_onehot[free_entry_idx]  = ~entry_busy[free_entry_idx] & busy_below;
            busy_below = busy_below & entry_busy[free_entry_idx];
        end
    end

    // ---------------- arbiters ----------------
    // ---- arbiters: *_g = one-hot grant over the entries, *_i = number of the granted entry ----
    wire [ENTRIES-1:0]         read_addr_gnt_onehot, rsp_gnt_onehot, token_gnt_onehot;
    wire [MSHR_ID_WIDTH-1:0] read_addr_gnt_idx, rsp_gnt_idx, token_gnt_idx;

    // AXI read address: the winner's line is sent; the turn moves on when the bank's read channel accepts it (axi_read_req_ready)
    l1d_arb_rr #(.REQUESTERS(ENTRIES), .IDX_WIDTH(MSHR_ID_WIDTH)) u_read_addr_arbiter (
        .clk(clk), .rst(rst), .request_bits(entry_read_addr_req), .grant_taken(axi_read_req_ready), .grant_onehot(read_addr_gnt_onehot), .grant_index(read_addr_gnt_idx), .any_request(axi_read_req_valid)
    );
    // response to Stage 3: the winner's packet is taken when Stage 3 has room (response_taken)
    l1d_arb_rr #(.REQUESTERS(ENTRIES), .IDX_WIDTH(MSHR_ID_WIDTH)) u_rsp_arbiter (
        .clk(clk), .rst(rst), .request_bits(entry_rsp_req), .grant_taken(response_taken), .grant_onehot(rsp_gnt_onehot), .grant_index(rsp_gnt_idx), .any_request(response_valid)
    );
    // refill token: the winner is offered to Priority Select; the turn moves on when it is granted (refill_token_granted)
    l1d_arb_rr #(.REQUESTERS(ENTRIES), .IDX_WIDTH(MSHR_ID_WIDTH)) u_token_arbiter (
        .clk(clk), .rst(rst), .request_bits(entry_token_req), .grant_taken(refill_token_granted), .grant_onehot(token_gnt_onehot), .grant_index(token_gnt_idx), .any_request(refill_token_valid)
    );
    // TIMING OPT (ENTRIES-1): a CONTROL copy of each arbiter. It gets the same requests (from a third flop copy in every entry,
    // *_request_ctrl) and the same grant_taken, so its mask and its grant are the same as the arbiter above in every cycle. Its grant drives
    // only the entries' handshakes (accepted / taken / granted); the grants above drive only the output muxes and outputs. The 58- to 72-bit
    // output load then leaves the path grant -> entry next state. The control arbiters' own outputs (index, any) are not used.
    wire [ENTRIES-1:0] entry_read_addr_req_control, entry_rsp_req_control, entry_token_req_control;               // the entries' requests, third flop copy, ENTRIES = 8 bits each
    wire [ENTRIES-1:0] read_addr_control_gnt_onehot, rsp_control_gnt_onehot, token_control_gnt_onehot;                     // the control grants, one-hot, ENTRIES = 8 bits each
    l1d_arb_rr #(.REQUESTERS(ENTRIES), .IDX_WIDTH(MSHR_ID_WIDTH)) u_read_addr_arbiter_control (
        .clk(clk), .rst(rst), .request_bits(entry_read_addr_req_control), .grant_taken(axi_read_req_ready), .grant_onehot(read_addr_control_gnt_onehot), .grant_index(), .any_request()
    );
    l1d_arb_rr #(.REQUESTERS(ENTRIES), .IDX_WIDTH(MSHR_ID_WIDTH)) u_rsp_arbiter_control (
        .clk(clk), .rst(rst), .request_bits(entry_rsp_req_control), .grant_taken(response_taken), .grant_onehot(rsp_control_gnt_onehot), .grant_index(), .any_request()
    );
    l1d_arb_rr #(.REQUESTERS(ENTRIES), .IDX_WIDTH(MSHR_ID_WIDTH)) u_token_arbiter_control (
        .clk(clk), .rst(rst), .request_bits(entry_token_req_control), .grant_taken(refill_token_granted), .grant_onehot(token_control_gnt_onehot), .grant_index(), .any_request()
    );

    // TIMING OPT (M-7): compute both arbitration-round payload outcomes for
    // AXI, response and token in parallel, and let the round select act last.
    // Each kept mask copy has the original reset/update rule; prefix of the
    // original grant equals the original arbiter next mask in every cycle.
    reg [ENTRIES-1:0] read_addr_round_mask;                // ENTRIES = 8 bits
    wire [ENTRIES-1:0] read_addr_round_mask_next, read_addr_masked_req, read_addr_masked_gnt, read_addr_unmasked_gnt;
    wire [ENTRIES-1:0] read_addr_masked_sel, read_addr_unmasked_sel;                   // ENTRIES = 8 bits each
    wire read_addr_use_masked = |read_addr_masked_req;
    genvar read_addr_entry_idx;
    generate
        for (read_addr_entry_idx = 0; read_addr_entry_idx < ENTRIES; read_addr_entry_idx = read_addr_entry_idx + 1) begin : g_read_addr_round
            if (read_addr_entry_idx == 0) begin : g_first_entry
                assign read_addr_round_mask_next[read_addr_entry_idx] = 1'b0;
                assign read_addr_masked_gnt[read_addr_entry_idx] = read_addr_masked_req[read_addr_entry_idx];
                assign read_addr_unmasked_gnt[read_addr_entry_idx] = entry_read_addr_req[read_addr_entry_idx];
            end else begin : g_later_entry
                assign read_addr_round_mask_next[read_addr_entry_idx] = |read_addr_gnt_onehot[read_addr_entry_idx-1:0];
                assign read_addr_masked_gnt[read_addr_entry_idx] = read_addr_masked_req[read_addr_entry_idx] & ~|read_addr_masked_req[read_addr_entry_idx-1:0];
                assign read_addr_unmasked_gnt[read_addr_entry_idx] = entry_read_addr_req[read_addr_entry_idx] & ~|entry_read_addr_req[read_addr_entry_idx-1:0];
            end
        end
    endgenerate
    always @(posedge clk) begin
        if (rst) read_addr_round_mask <= {ENTRIES{1'b0}};
        else if (axi_read_req_ready && axi_read_req_valid) read_addr_round_mask <= read_addr_round_mask_next;
    end
    assign read_addr_masked_req = entry_read_addr_req & read_addr_round_mask;
    assign read_addr_masked_sel = {read_addr_masked_gnt[ENTRIES-1:1], ~|read_addr_masked_gnt[ENTRIES-1:1]};
    assign read_addr_unmasked_sel = {read_addr_unmasked_gnt[ENTRIES-1:1], ~|read_addr_unmasked_gnt[ENTRIES-1:1]};
    reg [ENTRIES-1:0] rsp_round_mask;                // ENTRIES = 8 bits
    wire [ENTRIES-1:0] rsp_round_mask_next, rsp_masked_req, rsp_masked_gnt, rsp_unmasked_gnt;
    wire [ENTRIES-1:0] rsp_masked_sel, rsp_unmasked_sel;                   // ENTRIES = 8 bits each
    wire rsp_use_masked = |rsp_masked_req;
    genvar rsp_entry_idx;
    generate
        for (rsp_entry_idx = 0; rsp_entry_idx < ENTRIES; rsp_entry_idx = rsp_entry_idx + 1) begin : g_rsp_round
            if (rsp_entry_idx == 0) begin : g_first_entry
                assign rsp_round_mask_next[rsp_entry_idx] = 1'b0;
                assign rsp_masked_gnt[rsp_entry_idx] = rsp_masked_req[rsp_entry_idx];
                assign rsp_unmasked_gnt[rsp_entry_idx] = entry_rsp_req[rsp_entry_idx];
            end else begin : g_later_entry
                assign rsp_round_mask_next[rsp_entry_idx] = |rsp_gnt_onehot[rsp_entry_idx-1:0];
                assign rsp_masked_gnt[rsp_entry_idx] = rsp_masked_req[rsp_entry_idx] & ~|rsp_masked_req[rsp_entry_idx-1:0];
                assign rsp_unmasked_gnt[rsp_entry_idx] = entry_rsp_req[rsp_entry_idx] & ~|entry_rsp_req[rsp_entry_idx-1:0];
            end
        end
    endgenerate
    always @(posedge clk) begin
        if (rst) rsp_round_mask <= {ENTRIES{1'b0}};
        else if (response_taken && response_valid) rsp_round_mask <= rsp_round_mask_next;
    end
    assign rsp_masked_req = entry_rsp_req & rsp_round_mask;
    assign rsp_masked_sel = {rsp_masked_gnt[ENTRIES-1:1], ~|rsp_masked_gnt[ENTRIES-1:1]};
    assign rsp_unmasked_sel = {rsp_unmasked_gnt[ENTRIES-1:1], ~|rsp_unmasked_gnt[ENTRIES-1:1]};
    reg [ENTRIES-1:0] token_round_mask;                // ENTRIES = 8 bits
    wire [ENTRIES-1:0] token_round_mask_next, token_masked_req, token_masked_gnt, token_unmasked_gnt;
    wire [ENTRIES-1:0] token_masked_sel, token_unmasked_sel;                   // ENTRIES = 8 bits each
    wire token_use_masked = |token_masked_req;
    genvar token_entry_idx;
    generate
        for (token_entry_idx = 0; token_entry_idx < ENTRIES; token_entry_idx = token_entry_idx + 1) begin : g_token_round
            if (token_entry_idx == 0) begin : g_first_entry
                assign token_round_mask_next[token_entry_idx] = 1'b0;
                assign token_masked_gnt[token_entry_idx] = token_masked_req[token_entry_idx];
                assign token_unmasked_gnt[token_entry_idx] = entry_token_req[token_entry_idx];
            end else begin : g_later_entry
                assign token_round_mask_next[token_entry_idx] = |token_gnt_onehot[token_entry_idx-1:0];
                assign token_masked_gnt[token_entry_idx] = token_masked_req[token_entry_idx] & ~|token_masked_req[token_entry_idx-1:0];
                assign token_unmasked_gnt[token_entry_idx] = entry_token_req[token_entry_idx] & ~|entry_token_req[token_entry_idx-1:0];
            end
        end
    endgenerate
    always @(posedge clk) begin
        if (rst) token_round_mask <= {ENTRIES{1'b0}};
        else if (refill_token_granted && refill_token_valid) token_round_mask <= token_round_mask_next;
    end
    assign token_masked_req = entry_token_req & token_round_mask;
    assign token_masked_sel = {token_masked_gnt[ENTRIES-1:1], ~|token_masked_gnt[ENTRIES-1:1]};
    assign token_unmasked_sel = {token_unmasked_gnt[ENTRIES-1:1], ~|token_unmasked_gnt[ENTRIES-1:1]};

    // TIMING OPT (O-3): the winners' data are picked out of the entry buses with the
    // arbiters' ONE-HOT grants (AND-OR) and not with the grant NUMBERS (a binary shift amount like read_addr_gnt_idx*LINE_ADDR_WIDTH fans out to every bit).
    // The old code read entry 0 when nobody is granted (the number is 0 then), so entry 0 is also selected when no other entry is
    // granted; the output pins are therefore identical in every cycle.
    // The one-hot selects used are the M-7 copies *_masked_sel / *_unmasked_sel above, built the same way ({gnt[7:1], ~|gnt[7:1]});
    // the unread selects of the arbiter grants (read_addr_gnt_sel, rsp_gnt_sel, token_gnt_sel) were deleted in cache_v7 (dead logic, lint).
    wire [LINE_ADDR_WIDTH-1:0] read_line_addr, token_line_addr;             // LINE_ADDR_WIDTH = 58 bits
    wire read_addr_unique;
    wire [RSP_WIDTH-1:0] rsp_packet_pick;                           // RSP_WIDTH = 72 bits
    wire [SEAT_IDX_WIDTH-1:0] rsp_seat_pick;                          // SEAT_IDX_WIDTH = 3 bits
    reg [LINE_ADDR_WIDTH-1:0] read_addr_line_masked, read_addr_line_unmasked, token_line_masked, token_line_unmasked;   // 58 bits each
    reg read_addr_unique_masked, read_addr_unique_unmasked;
    reg [RSP_WIDTH-1:0] rsp_packet_masked, rsp_packet_unmasked;                      // 72 bits each
    reg [SEAT_IDX_WIDTH-1:0] rsp_seat_masked, rsp_seat_unmasked;                      // 3 bits each
    integer pick_entry_idx;
    always @* begin
        read_addr_line_masked = {LINE_ADDR_WIDTH{1'b0}}; read_addr_line_unmasked = {LINE_ADDR_WIDTH{1'b0}};
        token_line_masked = {LINE_ADDR_WIDTH{1'b0}}; token_line_unmasked = {LINE_ADDR_WIDTH{1'b0}};
        rsp_packet_masked = {RSP_WIDTH{1'b0}}; rsp_packet_unmasked = {RSP_WIDTH{1'b0}};
        rsp_seat_masked = {SEAT_IDX_WIDTH{1'b0}}; rsp_seat_unmasked = {SEAT_IDX_WIDTH{1'b0}};
        read_addr_unique_masked = 1'b0; read_addr_unique_unmasked = 1'b0;
        for (pick_entry_idx = 0; pick_entry_idx < ENTRIES; pick_entry_idx = pick_entry_idx + 1) begin
            read_addr_line_masked = read_addr_line_masked | ({LINE_ADDR_WIDTH{read_addr_masked_sel[pick_entry_idx]}} & entry_line_addr[pick_entry_idx*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH]);
            read_addr_line_unmasked = read_addr_line_unmasked | ({LINE_ADDR_WIDTH{read_addr_unmasked_sel[pick_entry_idx]}} & entry_line_addr[pick_entry_idx*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH]);
            token_line_masked = token_line_masked | ({LINE_ADDR_WIDTH{token_masked_sel[pick_entry_idx]}} & entry_line_addr[pick_entry_idx*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH]);
            token_line_unmasked = token_line_unmasked | ({LINE_ADDR_WIDTH{token_unmasked_sel[pick_entry_idx]}} & entry_line_addr[pick_entry_idx*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH]);
            rsp_packet_masked = rsp_packet_masked | ({RSP_WIDTH{rsp_masked_sel[pick_entry_idx]}} & entry_rsp_packet[pick_entry_idx*RSP_WIDTH +: RSP_WIDTH]);
            rsp_packet_unmasked = rsp_packet_unmasked | ({RSP_WIDTH{rsp_unmasked_sel[pick_entry_idx]}} & entry_rsp_packet[pick_entry_idx*RSP_WIDTH +: RSP_WIDTH]);
            rsp_seat_masked = rsp_seat_masked | ({SEAT_IDX_WIDTH{rsp_masked_sel[pick_entry_idx]}} & entry_rsp_seat[pick_entry_idx*SEAT_IDX_WIDTH +: SEAT_IDX_WIDTH]);
            rsp_seat_unmasked = rsp_seat_unmasked | ({SEAT_IDX_WIDTH{rsp_unmasked_sel[pick_entry_idx]}} & entry_rsp_seat[pick_entry_idx*SEAT_IDX_WIDTH +: SEAT_IDX_WIDTH]);
            read_addr_unique_masked = read_addr_unique_masked | (read_addr_masked_sel[pick_entry_idx] & entry_unique_read[pick_entry_idx]);
            read_addr_unique_unmasked = read_addr_unique_unmasked | (read_addr_unmasked_sel[pick_entry_idx] & entry_unique_read[pick_entry_idx]);
        end
    end
    assign read_line_addr = read_addr_use_masked ? read_addr_line_masked : read_addr_line_unmasked;
    assign read_addr_unique = read_addr_use_masked ? read_addr_unique_masked : read_addr_unique_unmasked;
    assign token_line_addr = token_use_masked ? token_line_masked : token_line_unmasked;
    assign rsp_packet_pick = rsp_use_masked ? rsp_packet_masked : rsp_packet_unmasked;
    assign rsp_seat_pick = rsp_use_masked ? rsp_seat_masked : rsp_seat_unmasked;
    assign axi_read_req_line_addr   = read_line_addr;
    assign axi_read_req_sub_id    = read_addr_gnt_idx;
    assign axi_read_req_unique = read_addr_unique;
    assign response_packet  = rsp_packet_pick;
    assign response_seat = rsp_seat_pick;
    assign refill_token_entry_id    = token_gnt_idx;
    assign refill_token_line_addr  = token_line_addr;

    // TIMING OPT (O-4): has_data of the matching entry without the encoder and the index mux. lookup_first_onehot = the lowest matching entry,
    // one-hot (the encoder u_lookup_pri_enc picks the same one for lookup_entry_id). With no match the old value was entry_has_data[0]; the bank reads
    // lookup_entry_has_data only when lookup_hit = 1, so that case is not observable.
    reg [ENTRIES-1:0] lookup_first_onehot;                                 // lowest matching entry, one-hot, ENTRIES = 8 bits
    reg         lower_match_seen;                                  // a lower entry already matched
    integer     lookup_entry_idx;
    always @* begin
        lower_match_seen = 1'b0;
        for (lookup_entry_idx = 0; lookup_entry_idx < ENTRIES; lookup_entry_idx = lookup_entry_idx + 1) begin
            lookup_first_onehot[lookup_entry_idx] = lookup_match[lookup_entry_idx] & ~lower_match_seen;
            lower_match_seen     = lower_match_seen | lookup_match[lookup_entry_idx];
        end
    end
    assign lookup_entry_has_data = |(lookup_first_onehot & entry_has_data);

    // install data read by entry number: Stage 1 reads the state / swap flag / slot, Stage 2 reads the line to write
    assign s1_install_state  = entry_install_state[2*s1_install_entry_id +: 2];
    assign s1_install_is_swap   = entry_is_swap[s1_install_entry_id];
    assign s1_install_vc_slot   = entry_swap_vc_slot[s1_install_entry_id*VC_ID_WIDTH +: VC_ID_WIDTH];
    // TIMING OPT (2g5-3, 2026-12-03): the install line is picked in STAGE 1 by s1_install_entry_id and registered (512 flops), so
    // S2 reads it from flops. test_dose_3 iteration 2 (l1d_bank, 400 ps): s2_mshr_id_onehot_copy -> 5 BUFx2 levels (the 8 granule
    // copies of CB-3 have equal D inputs; with no keep attribute, SYNTH_RULES S-1, synthesis merges them) -> AND-OR -> l1d_ecc_enc
    // in l1d_bank_s2 -> data macro b_wdata: -90.9 ps.
    // Same value whenever the line is used: s2_install_line_data is read only by the refill write in S2 (l1d_bank_s2, the
    // ~live leg of s2_store_or_refill_line; no other S2 write takes it). A refill of entry e passes S1 with s1_install_entry_id = e
    // and S2 with s2_install_entry_id = e one cycle later, and e is in ENTRY_INSTALL from its token grant (stage G) on (back
    // to ENTRY_WAIT_TOKEN when the token is held); line_buffer_q (l1d_mshr_entry) loads only while the entry is free, collecting
    // beats or merging a store, never in those states, so the line read in S1 is the line the old S2 pick read.
    // The old pick (CB-3, by the one-hot copies s2_install_entry_onehot) is no longer read: that input is kept on the port list.
    // Worked example: refill of entry 5 in S1: s1_install_entry_id = 5 -> s2_install_line_q <= entry_line_data[5*512 +: 512];
    //   next cycle the refill is in S2 and writes it.
    reg     [LINE_WIDTH-1:0] install_line_pick;                     // the line of entry s1_install_entry_id, LINE_WIDTH = 512 bits
    reg     [LINE_WIDTH-1:0] s2_install_line_q;                     // 2g5-3: registered pick, read in S2, 512 bits
    integer              install_entry_idx;                     // loop variable: entry
    always @* begin : install_line_pick_proc
        install_line_pick = {LINE_WIDTH{1'b0}};
        for (install_entry_idx = 0; install_entry_idx < ENTRIES; install_entry_idx = install_entry_idx + 1)
            install_line_pick = install_line_pick |
                ({LINE_WIDTH{s1_install_entry_id == install_entry_idx}} & entry_line_data[install_entry_idx*LINE_WIDTH +: LINE_WIDTH]);   // entry 0 .. 7 fits MSHR_ID_WIDTH = 3 bits
    end // always install_line_pick_proc
    always @(posedge clk) begin : install_line_reg_proc
        s2_install_line_q <= install_line_pick;                  // no reset: read only by a refill in S2
    end // always install_line_reg_proc
    /* verilator lint_off UNUSEDSIGNAL */
    wire [GRANULES*ENTRIES-1:0] install_entry_onehot_unused;     // 2g5-3: the CB-3 copies, no longer read, 64 bits
    /* verilator lint_on UNUSEDSIGNAL */
    assign install_entry_onehot_unused = s2_install_entry_onehot;
    assign s2_install_line_data = s2_install_line_q;

    assign any_entry_busy  = |entry_busy;
    // ---- cache_v6: prefetch entries. The room flag is a flop (rule T-8), conservative by the allocation of this cycle. ----
    assign s1_install_is_prefetch = entry_is_prefetch[s1_install_entry_id];
    reg  [MSHR_ID_WIDTH:0] pf_busy_cnt;                            // busy prefetch entries, 0..8, 4 bits
    reg                pf_room_q;                              // flop: a prefetch may take an entry
    integer            pf_entry_idx;                                 // loop variable: entry
    always @* begin
        pf_busy_cnt = {(MSHR_ID_WIDTH+1){1'b0}};
        for (pf_entry_idx = 0; pf_entry_idx < ENTRIES; pf_entry_idx = pf_entry_idx + 1)
            pf_busy_cnt = pf_busy_cnt + {{MSHR_ID_WIDTH{1'b0}}, entry_busy_prefetch[pf_entry_idx]};   // 2g5-3: = busy & is_prefetch, own flop
    end
    // TIMING OPT (CB-3, 2026-11-26), part a: no adder behind the late allocate bit.
    // Before: pf_room_q <= (pf_busy_cnt + (allocate_valid & allocate_is_prefetch)) < PF_MSHR_MAX.
    // allocate_valid (mshr_allocate, the S2 decision after the 58-bit MSHR CAM) arrives at about 302 to 321 ps
    // and entered the carry-in of a full-adder chain (FAx1 / HAxp5, about 209 ps more, CB-2 report).
    // Now both outcomes are compares of the count (a popcount of entry flops, early) with constants and
    // the late bit only selects (one mux level, Shannon split on allocate_valid; allocate_is_prefetch
    // is the flop bit s2_pf):
    //   count + 1 < MAX  <=>  count < MAX - 1   (MAX >= 1; for MAX = 0 both sides are false)
    //   count + 0 < MAX  <=>  count < MAX
    // The old compare was 32-bit unsigned (PF_MSHR_MAX is an integer parameter, the sum is sized to 32
    // bits), count <= ENTRIES = 8, so count + 1 never wrapped; the new compares are 32-bit unsigned too.
    // No release term: the old expression has none (an entry freed in this cycle is still counted by
    // both forms, so the result is the same; adding one would change pf_room_q).
    // Worked example (PF_MSHR_MAX = 2): count = 1 -> if_alloc = (1 < 1) = 0, if_none = (1 < 2) = 1:
    //   a prefetch allocation now -> 0 (old 1 + 1 < 2 = 0); a demand allocation or none -> 1 (old 1 < 2).
    //   count = 0 -> 1 either way (old 1 < 2, 0 < 2); count = 2..8 -> 0 either way (old 0).
    localparam PF_ROOM_IF_NONE_LIMIT  = PF_MSHR_MAX;                                   // default 2: room if count < 2
    localparam PF_ROOM_IF_ALLOCATE_LIMIT = (PF_MSHR_MAX == 0) ? 0 : (PF_MSHR_MAX - 1);   // default 1: room if count + 1 < 2
    wire pf_room_if_allocate;     // count + 1 < PF_MSHR_MAX: room next cycle after a prefetch allocation now
    wire pf_room_if_none;      // count < PF_MSHR_MAX: room next cycle without a prefetch allocation now
    assign pf_room_if_allocate = (pf_busy_cnt < PF_ROOM_IF_ALLOCATE_LIMIT);   // 4-bit count vs integer: 32-bit unsigned, as before
    assign pf_room_if_none  = (pf_busy_cnt < PF_ROOM_IF_NONE_LIMIT);    // 32-bit unsigned compare, as before
    always @(posedge clk) begin : pf_room_proc
        if (rst) pf_room_q <= (PF_MSHR_MAX != 0);
        else     pf_room_q <= allocate_valid ? (allocate_is_prefetch ? pf_room_if_allocate : pf_room_if_none)
                                             : pf_room_if_none;        // CB-3 a: the late bit selects last
    end // always pf_room_proc
    assign prefetch_can_allocate = pf_room_q;

    // ---- the entries. Each gets only its own share of the shared strobes: its allocate pulse, its AXI read beats (sub id == g),
    //      and the grants of the three arbiters. ----
    genvar entry_idx;
    generate
        for (entry_idx = 0; entry_idx < ENTRIES; entry_idx = entry_idx + 1) begin : g_entry
            l1d_mshr_entry #(`L1D_PARAMS_PASS) u_mshr_entry (
                .clk                     (clk),
                .rst                     (rst),
                .allocate_valid          (allocate_valid && free_entry_onehot[entry_idx]),
                .allocate_line_addr      (allocate_line_addr),
                .allocate_is_swap        (allocate_is_swap),
                .allocate_swap_line_data (allocate_swap_line_data),
                .allocate_swap_dirty     (allocate_swap_dirty),
                .allocate_swap_shared    (allocate_swap_shared),
                .allocate_swap_vc_slot   (allocate_swap_vc_slot),
                .allocate_unique_read    (allocate_unique_read),
                .allocate_seat           (allocate_seat),
                .allocate_is_write       (allocate_is_write),
                .allocate_no_response    (allocate_no_response),
                .allocate_is_prefetch    (allocate_is_prefetch),            // cache_v6
                .allocate_access_size    (allocate_access_size),
                .allocate_master_id      (allocate_master_id),
                .allocate_rob_index      (allocate_rob_index),
                .allocate_port           (allocate_port),             // the same port number to every entry; only the allocated entry keeps it
                .allocate_byte_offset    (allocate_byte_offset),
                .allocate_store_data     (allocate_store_data),
                .axi_read_addr_accepted  (axi_read_req_ready && read_addr_control_gnt_onehot[entry_idx]),     // ENTRIES-1: control grant
                .axi_read_beat_valid     (axi_read_beat_valid && (axi_read_beat_sub_id == entry_idx)),
                .axi_read_beat_data      (axi_read_beat_data),
                .axi_read_beat_last      (axi_read_beat_last),
                .axi_read_beat_error     (axi_read_beat_error),
                .axi_read_beat_shared    (axi_read_beat_shared),
                .axi_read_beat_dirty     (axi_read_beat_dirty),     // to every entry like the shared bit; only the entry whose axi_read_beat_valid is 1 samples it
                .response_taken          (response_taken && rsp_control_gnt_onehot[entry_idx]),         // ENTRIES-1: control grant
                .refill_token_granted    (refill_token_granted && token_control_gnt_onehot[entry_idx]),   // ENTRIES-1: control grant
                .refill_token_held_by_s1 (s1_token_held_valid && (s1_token_held_entry_id == entry_idx)),
                .install_done_by_s2      (s2_install_done_valid && (s2_install_done_entry_id == entry_idx)),
                .entry_busy              (entry_busy[entry_idx]),
                .entry_line_addr         (entry_line_addr[entry_idx*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH]),
                .axi_read_addr_request   (entry_read_addr_req[entry_idx]),
                .axi_read_is_unique      (entry_unique_read[entry_idx]),
                .response_request        (entry_rsp_req[entry_idx]),
                .response_packet         (entry_rsp_packet[entry_idx*RSP_WIDTH +: RSP_WIDTH]),
                .response_seat           (entry_rsp_seat[entry_idx*SEAT_IDX_WIDTH +: SEAT_IDX_WIDTH]),
                .refill_token_request    (entry_token_req[entry_idx]),
                .axi_read_addr_request_control (entry_read_addr_req_control[entry_idx]),        // ENTRIES-1
                .response_request_control      (entry_rsp_req_control[entry_idx]),      // ENTRIES-1
                .refill_token_request_control  (entry_token_req_control[entry_idx]),       // ENTRIES-1
                .line_buffer_data        (entry_line_data[entry_idx*LINE_WIDTH +: LINE_WIDTH]),
                .install_state           (entry_install_state[2*entry_idx +: 2]),
                .line_buffer_has_data    (entry_has_data[entry_idx]),
                .entry_is_swap           (entry_is_swap[entry_idx]),
                .entry_swap_vc_slot      (entry_swap_vc_slot[entry_idx*VC_ID_WIDTH +: VC_ID_WIDTH]),
                .entry_freed_pulse       (entry_freed_pulses[entry_idx]),
                .entry_is_prefetch       (entry_is_prefetch[entry_idx]),
                .entry_busy_prefetch     (entry_busy_prefetch[entry_idx])                 // 2g5-3
            );
            // TIMING OPT (CB-4): the look-ahead match flop of entry g (proof and cycle table at "lookup").
            // The select entry_busy[g] is a flop; each compare reads the S1 line (58 bits, 4 levels).
            // Worked example: entry 3 free, A (line L) in S2 allocates it, B (line L) in S1 -> D = 1.
            always @(posedge clk) begin
                if (rst) begin
                    lookup_line_match_q[entry_idx] <= 1'b0;                                   // reset: no match (rule S-6)
                end else if (entry_busy[entry_idx]) begin                               // busy: its line stays
                    lookup_line_match_q[entry_idx] <= (entry_line_addr[entry_idx*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH] == lookup_line_addr_next);
                end else begin                                              // free: the line if allocated now
                    lookup_line_match_q[entry_idx] <= (allocate_line_addr == lookup_line_addr_next);
                end // else (entry_busy[g])
            end
        end
    endgenerate

// ---- simulation-only checks (the entries print their own states): allocation while full, double fetch of a line, R beat for a free entry ----

endmodule

`default_nettype wire
