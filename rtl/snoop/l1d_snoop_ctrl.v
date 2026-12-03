// ============================================================================
// l1d_snoop_ctrl.v  -  snoop control unit (new in v2; ONE for the whole cache)
// ============================================================================
// IN SIMPLE WORDS
//   SNOOP = the L2 asks this cache about a line: "invalidate it" or "downgrade it (keep it clean and shared)".
//   This block is the reception desk for those questions:
//
//     snoop request in  ->  look at the bank bits of the address  ->  hand it to that bank's snoop buffer
//                       ->  note its SID (snoop id) in that bank's SID table
//     the banks answer  ->  one small FIFO per bank (+ the SID of the answered snoop in a SID FIFO beside it)
//                       ->  round robin over the non-empty FIFOs  ->  ONE output register  ->  snoop_response_* pins
//
// L1 <-> L2 DOCUMENT (cache_v7, rtl_wo_wrapper_L2)
//   Snoop request  (L2 -> L1): address | SID 3 bits | action (l1d_top maps action 00 -> invalidate = 1, else 0).
//   Snoop response (L1 -> L2): data 512 | dirty 1 | SID 3 bits. No address, no present bit.
//   (R1) exactly one answer per snoop, carrying the SID of the snoop, also when the line is gone (dirty = 0).
//
// REQUEST SIDE
//   A snoop is taken in a cycle with snoop_request_valid = 1 AND snoop_request_ready = 1. snoop_request_ready is the
//   addressed bank's "snoop buffer not full", so a full bank holds the port (head-of-line blocking, accepted in v2).
//
// WHY A SID TABLE AND NOT A PLAIN SID FIFO PER BANK
//   The answers of ONE bank do NOT always leave in snoop order: l1d_snoop_buf offers the oldest READY entry, and an
//   entry that waits (WAIT_MSHR for an install, WAIT_VC for a write-back ack, l1d_bank_s2 snoop decision) is not READY,
//   so a later snoop to ANOTHER line can be answered first (l1d_snoop_buf header "ORDER", candidate_mask).
//   What IS kept: snoops of one bank to the SAME line are answered in arrival order (an older same-line entry masks a
//   younger one), and every finished snoop pushes exactly one answer (l1d_bank_s2: every SNP_ACTION_DONE branch sets
//   snp_rsp_push). The answer packet still carries its line address. So the SID is found by the line address:
//     accept snoop into bank b : write {line, SID} into a free entry of bank b's SID table; remember which open
//                                entries of bank b are on the same line (they are all older)
//     bank b pushes an answer  : the entry on the answer's line with no older same-line entry left is the answered
//                                snoop; its SID goes into bank b's SID FIFO (beside the answer FIFO, same push, same
//                                pop, same depth: the two FIFOs move in lockstep) and the entry is freed
//   The table has as many entries as the bank's snoop buffer (SID_TABLE_ENTRIES = max(2, SNP_BUF_DEPTH) = 2): a
//   snoop is accepted only with bank_snoop_ready (a free buffer entry), an entry is freed in the same cycle as its
//   buffer entry (the S2 DONE cycle is the push cycle), so a table entry is always free when the buffer has one.
//
// RESPONSE SIDE (one answer per snoop)
//   snoop_response_dirty = 1: snoop_response_data is the dirty line (the cache has given up the dirty copy).
//   A bank pushes into its FIFO only when its Stage 0 reserved a place (the snoop credit, bank_snoop_response_fifo_free), so
//   a FIFO never overflows. The output register holds its answer until snoop_response_ready = 1.
//   The bank packet still holds the line address and the present bit (bank side unchanged); the address is used only
//   to find the SID, the present bit is not used.
//
// HAS_SNOOP = 0 ties the request port off (snoop_request_ready = 0, nothing reaches the banks, no answer ever comes).
//
// TIMING (GR-1, ESTIMATES, not measured; T-9)
//   Pop path (unchanged in depth): FIFO empty flops -> round robin -> one-hot grant -> AND-OR of the fronts -> output
//     register. The 3 SID bits join the same AND-OR (SID FIFO front: one-hot read-pointer AND-OR, 2 levels from flops,
//     ready long before the grant) and load next to the data: no added level; the grant gets 3 more loads per bank
//     next to 572 (about +0.5 %, under 1 ps [E]). SID FIFO read -> output register: about 4 levels, 60 - 80 ps [E].
//   Push path (new): bank S2 line-address flop (packet field) -> 58-bit equality per table entry (XOR + AND tree,
//     about 4 - 6 levels) -> AND valid / no older same-line (1) -> 3-bit SID AND-OR over 2 entries (2) -> SID FIFO
//     word write (1): about 8 - 10 levels, 150 - 200 ps with flop overhead, plus the wire from the bank [E]. The late
//     bank push valid only drives enables (SID FIFO push, table valid clear: 1 AND after it).
//   Accept path (new): snoop_request_addr pins -> 58-bit equality with the table lines -> older_same_line flops,
//     about 6 - 7 levels [E], ends in flops.
//
// FOUND BY READING (for the user to decide): SNP_RSP_FIFO_DEPTH = 1 is broken (the FIFO depth is forced to 2 but the free-count width
// comes from the parameter); snoop_response_ready drives about 580 enables. TIMING OPT (session 45): SC-1 POP_LAST on the answer FIFOs,
// SC-2 one-hot answer select; same pins in every cycle.
//
// PARAMETERS
//   `L1D_PARAMS      all cache parameters (l1d_defines.vh); used: NUM_BANKS (4), ADDR_WIDTH (64), LINE_BYTES (64),
//                    SNP_BUF_DEPTH (2), SNP_RSP_FIFO_DEPTH, HAS_SNOOP (1) and the widths of l1d_fields.vh
//   SNP_SID_WIDTH    default 3: bits of the snoop id (SID) of the L1 <-> L2 document
//
// PORTS (name, direction, width at the defaults, meaning)
//   clk, rst                        in   1      clock; synchronous reset, active high
//   snoop_request_valid             in   1      a snoop request from the L2
//   snoop_request_sid               in   3      its snoop id (SID), copied into the answer
//   snoop_request_addr              in   64     any address inside the line
//   snoop_request_invalidate        in   1      1 = invalidate, 0 = downgrade (keep the line clean and shared)
//   snoop_request_ready             out  1      the addressed bank can take it (combinational)
//   bank_snoop_valid                out  4      one bit per bank: the snoop is for this bank
//   bank_snoop_line_addr            out  58     line address of the snoop
//   bank_snoop_invalidate           out  1      1 = invalidate, 0 = downgrade
//   bank_snoop_ready                in   4      one bit per bank: its snoop buffer has room
//   bank_snoop_response_valid       in   4      one bit per bank: it pushes a snoop answer
//   bank_snoop_response_packet      in   4x572  the banks' answer packets side by side (present, dirty, line address, data)
//   bank_snoop_response_fifo_free   out  4x2    free places in each bank's answer FIFO (credit)
//   snoop_response_valid            out  1      the output register holds a snoop answer (registered)
//   snoop_response_ready            in   1      the L2 takes the answer
//   snoop_response_sid              out  3      SID of the answered snoop (registered)
//   snoop_response_dirty            out  1      snoop_response_data is a dirty line (registered)
//   snoop_response_data             out  512    the line (registered)
//
// WORKED EXAMPLE (bank 0, 2-entry buffer)
//   c1: snoop SID 5 on line X accepted -> table entry 0 = {X, 5}, no older same-line entry.
//   c2: snoop SID 2 on line Y accepted -> table entry 1 = {Y, 2}.
//   c5: the X snoop waits for a write-back ack (WAIT_VC); c7: the Y snoop is answered first: packet line Y matches
//       entry 1 -> SID 2 is pushed into the SID FIFO next to the answer; entry 1 freed. (A plain FIFO would give 5.)
//   c20: the ack frees the victim slot, the X snoop runs and answers dirty = 0: entry 0 -> SID 5.
//
// ASSUMPTIONS (V-9.2; no watch-dog in this file: the folder carries no L1D_DEBUG code and no print tasks)
//   - every snoop accepted into a bank gets exactly one answer from that bank (l1d_bank_s2 snoop decision);
//   - same-line snoops of one bank are answered in arrival order (l1d_snoop_buf candidate_mask);
//   - the bank packet's line-address field is the snooped line (l1d_bank_s2: s2_line_addr);
//   - bank_snoop_ready[b] is the snoop buffer's new_snoop_ready (a free entry), and the buffer has
//     max(2, SNP_BUF_DEPTH) entries.
// ============================================================================

`default_nettype none
`include "l1d_defines.vh"

module l1d_snoop_ctrl #(
    `L1D_PARAMS,                                  // shared cache parameters (defaults in l1d_defines.vh)
    parameter SNP_SID_WIDTH = 3                   // default 3: bits of the snoop id (SID) of the L1 <-> L2 document
) (
    clk, rst,
    snoop_request_valid, snoop_request_sid, snoop_request_addr, snoop_request_invalidate, snoop_request_ready,
    bank_snoop_valid, bank_snoop_line_addr, bank_snoop_invalidate, bank_snoop_ready,
    bank_snoop_response_valid, bank_snoop_response_packet, bank_snoop_response_fifo_free,
    snoop_response_valid, snoop_response_ready, snoop_response_sid, snoop_response_dirty, snoop_response_data
);
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"

    // ---- local constants (value at the default) ----
    localparam BANKS = NUM_BANKS;                                              // 4 banks
    localparam ANSWER_FIFO_DEPTH = (SNP_RSP_FIFO_DEPTH < 2) ? 2 : SNP_RSP_FIFO_DEPTH;   // answer FIFO places per bank (at least 2)
    localparam SID_TABLE_ENTRIES = (SNP_BUF_DEPTH < 2) ? 2 : SNP_BUF_DEPTH;  // 2: SID table entries per bank = snoop buffer entries
    localparam SID_TABLE_TOTAL   = BANKS * SID_TABLE_ENTRIES;                  // 8: table entries of all banks (flat index b*2 + e)

    input  wire                     clk;                  // clock: all registers change on its rising edge
    input  wire                     rst;                  // synchronous reset, active high (control state goes to its idle value)
    // ---- snoop request port (from the L2, through l1d_top) ----
    input  wire                     snoop_request_valid;  // 1 = a snoop request this cycle
    input  wire [SNP_SID_WIDTH-1:0] snoop_request_sid;    // SNP_SID_WIDTH = 3 bits: snoop id, copied into the answer
    input  wire [ADDR_WIDTH-1:0]    snoop_request_addr;   // ADDR_WIDTH = 64 bits: any address inside the line
    input  wire                     snoop_request_invalidate;  // 1 = invalidate, 0 = downgrade (keep clean and shared)
    output wire                     snoop_request_ready;  // 1 = the addressed bank can take it (combinational)
    // ---- to the banks' snoop buffers ----
    output wire [BANKS-1:0]         bank_snoop_valid;     // BANKS = 4 bits: one bit per bank, the snoop is for this bank
    output wire [LINE_ADDR_WIDTH-1:0] bank_snoop_line_addr; // LINE_ADDR_WIDTH = 58 bits: line address of the snoop
    output wire                     bank_snoop_invalidate;  // 1 = invalidate, 0 = downgrade
    input  wire [BANKS-1:0]         bank_snoop_ready;     // BANKS = 4 bits: one bit per bank, its snoop buffer has room
    // ---- from the banks ----
    input  wire [BANKS-1:0]         bank_snoop_response_valid;  // BANKS = 4 bits: one bit per bank, it pushes an answer
    input  wire [BANKS*SNP_RSP_WIDTH-1:0] bank_snoop_response_packet;  // 4 x 572 bits: the banks' answer packets
    output wire [BANKS*SNP_RSP_FREE_CNT_WIDTH-1:0] bank_snoop_response_fifo_free;  // 4 x 2 bits: free places per answer FIFO
    // ---- snoop response port (to the L2, through l1d_top) ----
    output reg                      snoop_response_valid; // 1 = the output register holds an answer (registered)
    input  wire                     snoop_response_ready; // 1 = the L2 takes the answer
    output reg  [SNP_SID_WIDTH-1:0] snoop_response_sid;   // SNP_SID_WIDTH = 3 bits: SID of the answered snoop (registered)
    output wire                     snoop_response_dirty; // 1 = snoop_response_data is a dirty line (registered)
    output wire [LINE_WIDTH-1:0]    snoop_response_data;  // LINE_WIDTH = 512 bits: the line (registered)

    // ======================================================================
    // Declarations
    // ======================================================================
    // ---- request routing ----
    wire [BANK_WIDTH-1:0] request_bank_idx;           // BANK_WIDTH = 2 bits: bank field of the snoop address
    wire                  snoop_enabled;              // constant: HAS_SNOOP != 0
    wire [BANKS-1:0]      bank_snoop_valid_int;       // internal copy of bank_snoop_valid (V-3.12), 4 bits
    wire [BANKS-1:0]      snoop_accept_bank;          // 4 bits: the snoop is accepted into bank b this cycle

    // ---- SID table: one record per (bank, entry), flat index f = b*SID_TABLE_ENTRIES + e; flat vectors (no arrays
    //      inside always @*). Line and SID have no reset: they are read only while table_valid_q[f] = 1 (S-6). ----
    reg  [SID_TABLE_TOTAL-1:0]                   table_valid_q;   // 8 bits: entry holds an open (unanswered) snoop
    reg  [SID_TABLE_TOTAL*LINE_ADDR_WIDTH-1:0]   table_line_q;    // 8 x 58 bits: line address of that snoop
    reg  [SID_TABLE_TOTAL*SNP_SID_WIDTH-1:0]     table_sid_q;     // 8 x 3 bits: its SID
    reg  [SID_TABLE_TOTAL*SID_TABLE_ENTRIES-1:0] table_older_q;   // 8 x 2 bits: open OLDER entries of the same bank on the same line
    // ---- SID table: combinational helpers ----
    reg  [SID_TABLE_TOTAL-1:0]    table_free_onehot;          // 8 bits: per bank, the lowest free entry (one-hot within the bank)
    reg  [SID_TABLE_TOTAL-1:0]    table_new_line_match;       // 8 bits: open entry is on the line of the new snoop
    reg  [SID_TABLE_TOTAL-1:0]    table_answer_match;         // 8 bits: entry is the snoop answered by its bank's packet
    reg  [SID_TABLE_TOTAL-1:0]    table_retire;               // 8 bits: entry is answered this cycle (freed at the edge)
    reg  [BANKS*SNP_SID_WIDTH-1:0] answer_sid;                // 4 x 3 bits: SID of each bank's answer this cycle
    reg                           free_seen;                  // scan helper: a lower free entry of this bank was found
    reg  [LINE_ADDR_WIDTH-1:0]    answer_line_addr;           // 58 bits: scan helper, line of the bank's answer packet
    integer                       scan_bank_idx;              // loop: bank walked by the table scan
    integer                       scan_entry_idx;             // loop: entry walked by the table scan
    integer                       scan_flat_idx;              // loop: flat index of that entry
    integer                       update_bank_idx;            // loop: bank walked by the clocked table update
    integer                       update_entry_idx;           // loop: entry of that bank

    // ---- answer FIFOs, SID FIFOs and the round robin ----
    wire [BANKS-1:0]               answer_fifo_empty;         // 4 bits: answer FIFO b is empty
    wire [BANKS*SNP_RSP_WIDTH-1:0] answer_fifo_front;         // 4 x 572 bits: oldest answer of each FIFO
    wire [BANKS-1:0]               answer_fifo_pop;           // 4 bits: take the oldest answer of FIFO b
    wire [BANKS*SNP_SID_WIDTH-1:0] sid_fifo_front;            // 4 x 3 bits: SID of the oldest answer of each FIFO
    wire                           output_load;               // the output register can take a new answer now
    wire [BANKS-1:0]               answer_gnt_onehot;         // 4 bits: round-robin grant, one-hot
    wire [BANK_WIDTH-1:0]          answer_gnt_idx;            // 2 bits: the same grant as a number (unused here)
    wire                           answer_waiting;            // some answer FIFO is not empty

    // ---- the output register ----
    reg  [SNP_RSP_WIDTH-1:0] granted_answer_packet;          // 572 bits: the answer of the granted FIFO (AND-OR)
    reg  [SNP_SID_WIDTH-1:0] granted_answer_sid;             // 3 bits: its SID (same AND-OR)
    integer                  answer_bank_idx;                 // loop: bank walked by the AND-OR
    reg                      answer_dirty_q;                  // output register: dirty bit
    reg  [LINE_WIDTH-1:0]    answer_data_q;                   // output register: line data, 512 bits

    // ======================================================================
    // Request routing
    // ======================================================================
    assign request_bank_idx = snoop_request_addr[BANK_LSB +: BANK_WIDTH];   // bank number = bank field of the address
    assign snoop_enabled    = (HAS_SNOOP != 0);                             // HAS_SNOOP = 0: port tied off

    // only the addressed bank sees snoop_valid; the line address and the kind go to all banks unchanged
    genvar bank_idx;
    generate
        for (bank_idx = 0; bank_idx < BANKS; bank_idx = bank_idx + 1) begin : g_bank_route
            assign bank_snoop_valid_int[bank_idx] = snoop_enabled && snoop_request_valid && (request_bank_idx == bank_idx);
            // accepted into bank b: the same condition the snoop buffer uses to allocate (valid and a free entry)
            assign snoop_accept_bank[bank_idx]    = bank_snoop_valid_int[bank_idx] && bank_snoop_ready[bank_idx];
        end
    endgenerate
    assign bank_snoop_valid      = bank_snoop_valid_int;
    assign bank_snoop_line_addr  = snoop_request_addr[OFFSET_WIDTH +: LINE_ADDR_WIDTH];
    assign bank_snoop_invalidate = snoop_request_invalidate;
    // ready = the addressed bank's snoop buffer has a free entry (and snoops are enabled); HAS_SNOOP = 0 gives 0
    assign snoop_request_ready   = snoop_enabled && bank_snoop_ready[request_bank_idx];

    // ======================================================================
    // SID table: combinational part (all banks in one block, flat index)
    // ======================================================================
    // Per bank: the lowest free entry (for an accepted snoop), the open entries on the new snoop's line (they become
    // its "older same-line" set), and the entry answered by this cycle's packet: on the packet's line AND no older
    // same-line entry still open (same-line snoops are answered in arrival order). Its SID is the bank's answer SID.
    always @* begin : table_scan_proc
        table_free_onehot    = {SID_TABLE_TOTAL{1'b0}};
        table_new_line_match = {SID_TABLE_TOTAL{1'b0}};
        table_answer_match   = {SID_TABLE_TOTAL{1'b0}};
        table_retire         = {SID_TABLE_TOTAL{1'b0}};
        answer_sid           = {(BANKS*SNP_SID_WIDTH){1'b0}};
        free_seen            = 1'b0;
        answer_line_addr     = {LINE_ADDR_WIDTH{1'b0}};
        for (scan_bank_idx = 0; scan_bank_idx < BANKS; scan_bank_idx = scan_bank_idx + 1) begin
            free_seen        = 1'b0;                                        // new bank: no free entry seen yet
            // line of this bank's answer packet (a flop of the bank's S2: s2_line_addr)
            answer_line_addr = bank_snoop_response_packet[scan_bank_idx*SNP_RSP_WIDTH + SNP_RSP_LINE_ADDR_LSB +: LINE_ADDR_WIDTH];
            for (scan_entry_idx = 0; scan_entry_idx < SID_TABLE_ENTRIES; scan_entry_idx = scan_entry_idx + 1) begin
                scan_flat_idx = scan_bank_idx*SID_TABLE_ENTRIES + scan_entry_idx;
                // lowest free entry of the bank (prefix chain, one-hot)
                table_free_onehot[scan_flat_idx] = !table_valid_q[scan_flat_idx] && !free_seen;
                free_seen = free_seen || !table_valid_q[scan_flat_idx];
                // open entry on the new snoop's line (58-bit compare; ends in table_older_q flops)
                table_new_line_match[scan_flat_idx] = table_valid_q[scan_flat_idx] &&
                    (table_line_q[scan_flat_idx*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH] == bank_snoop_line_addr);
                // the answered entry: open, on the packet's line, no older same-line entry left
                table_answer_match[scan_flat_idx] = table_valid_q[scan_flat_idx] &&
                    (table_line_q[scan_flat_idx*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH] == answer_line_addr) &&
                    !(|table_older_q[scan_flat_idx*SID_TABLE_ENTRIES +: SID_TABLE_ENTRIES]);
                // freed at the edge when the bank really pushes the answer (the late push only enables)
                table_retire[scan_flat_idx] = bank_snoop_response_valid[scan_bank_idx] && table_answer_match[scan_flat_idx];
                // SID of the answer: AND-OR over the bank's entries (at most one matches)
                answer_sid[scan_bank_idx*SNP_SID_WIDTH +: SNP_SID_WIDTH] =
                    answer_sid[scan_bank_idx*SNP_SID_WIDTH +: SNP_SID_WIDTH] |
                    ({SNP_SID_WIDTH{table_answer_match[scan_flat_idx]}} & table_sid_q[scan_flat_idx*SNP_SID_WIDTH +: SNP_SID_WIDTH]);
            end
        end
    end // always table_scan_proc

    // ======================================================================
    // SID table: clocked part
    // ======================================================================
    // Accept into bank b: the lowest free entry takes {line, SID}; its older set = the bank's open entries on the same
    // line that are not freed in this very cycle. Answer of bank b: the matching entry is freed and its bit is cleared
    // from every older set (so a reused entry is never mistaken for an older one).
    always @(posedge clk) begin : table_update_proc
        if (rst) begin
            table_valid_q <= {SID_TABLE_TOTAL{1'b0}};                                   // every entry free
            table_older_q <= {(SID_TABLE_TOTAL*SID_TABLE_ENTRIES){1'b0}};               // no older sets
        end else begin
            for (update_bank_idx = 0; update_bank_idx < BANKS; update_bank_idx = update_bank_idx + 1) begin
                for (update_entry_idx = 0; update_entry_idx < SID_TABLE_ENTRIES; update_entry_idx = update_entry_idx + 1) begin
                    // entry f = update_bank_idx*SID_TABLE_ENTRIES + update_entry_idx (written out at each use)
                    if (snoop_accept_bank[update_bank_idx] &&
                        table_free_onehot[update_bank_idx*SID_TABLE_ENTRIES + update_entry_idx]) begin
                        // a new snoop takes this free entry (a free entry is never retired in the same cycle)
                        table_valid_q[update_bank_idx*SID_TABLE_ENTRIES + update_entry_idx] <= 1'b1;
                        table_line_q[(update_bank_idx*SID_TABLE_ENTRIES + update_entry_idx)*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH]
                            <= bank_snoop_line_addr;
                        table_sid_q[(update_bank_idx*SID_TABLE_ENTRIES + update_entry_idx)*SNP_SID_WIDTH +: SNP_SID_WIDTH]
                            <= snoop_request_sid;
                        // older set: open same-line entries of this bank that do not leave in this cycle
                        table_older_q[(update_bank_idx*SID_TABLE_ENTRIES + update_entry_idx)*SID_TABLE_ENTRIES +: SID_TABLE_ENTRIES]
                            <= table_new_line_match[update_bank_idx*SID_TABLE_ENTRIES +: SID_TABLE_ENTRIES] &
                               ~table_retire[update_bank_idx*SID_TABLE_ENTRIES +: SID_TABLE_ENTRIES];
                    end else begin
                        // the answered entry leaves
                        if (table_retire[update_bank_idx*SID_TABLE_ENTRIES + update_entry_idx])
                            table_valid_q[update_bank_idx*SID_TABLE_ENTRIES + update_entry_idx] <= 1'b0;
                        // every entry forgets the entries of its bank that leave in this cycle
                        table_older_q[(update_bank_idx*SID_TABLE_ENTRIES + update_entry_idx)*SID_TABLE_ENTRIES +: SID_TABLE_ENTRIES]
                            <= table_older_q[(update_bank_idx*SID_TABLE_ENTRIES + update_entry_idx)*SID_TABLE_ENTRIES +: SID_TABLE_ENTRIES] &
                               ~table_retire[update_bank_idx*SID_TABLE_ENTRIES +: SID_TABLE_ENTRIES];
                    end
                end
            end
        end
    end // always table_update_proc

    // ======================================================================
    // Response merge: answer FIFO + SID FIFO per bank, round robin, one output register
    // ======================================================================
    assign output_load = !snoop_response_valid || snoop_response_ready;   // register empty or being read

    // round robin over the non-empty FIFOs; the turn moves on when the output register really loads
    l1d_arb_rr #(.REQUESTERS(BANKS), .IDX_WIDTH(BANK_WIDTH)) u_answer_arb_rr (
        .clk          (clk),
        .rst          (rst),
        .request_bits (~answer_fifo_empty),
        .grant_taken  (output_load),
        .grant_onehot (answer_gnt_onehot),
        .grant_index  (answer_gnt_idx),
        .any_request  (answer_waiting)
    );

    // one answer FIFO per bank: pushed by the bank, popped when the arbiter chose it and the output register loads;
    // its free count goes back to the bank as its credit. The SID FIFO beside it has the same depth, push and pop,
    // so its fill level equals the answer FIFO's in every cycle and its front is the SID of the answer's front.
    generate
        for (bank_idx = 0; bank_idx < BANKS; bank_idx = bank_idx + 1) begin : g_answer_fifo
            // TIMING OPT (SC-1, session 45): POP_LAST = 1 as in l1d_resp_merge (RM-1): the pop comes late (FIFO not empty -> arbiter grant ->
            // load && grant -> pop), so the level update keeps the pop out of its arithmetic. Same FIFO behaviour in every cycle.
            wire [SNP_RSP_FREE_CNT_WIDTH-1:0] answer_fifo_free_slots_next_unused;   // u_answer_fifo free_slots_next, not read (the bank credit is free_slots, a flop), SNP_RSP_FREE_CNT_WIDTH = 2 bits
            wire [SNP_RSP_FREE_CNT_WIDTH-1:0] sid_fifo_free_slots_unused;           // u_sid_fifo free_slots, not read (equal to the answer FIFO's), 2 bits
            wire [SNP_RSP_FREE_CNT_WIDTH-1:0] sid_fifo_free_slots_next_unused;      // u_sid_fifo free_slots_next, not read, 2 bits
            l1d_fifo #(.WIDTH(SNP_RSP_WIDTH), .DEPTH(ANSWER_FIFO_DEPTH), .CNT_WIDTH(SNP_RSP_FREE_CNT_WIDTH), .POP_LAST(1)) u_answer_fifo (
                .clk        (clk),
                .rst        (rst),
                .push       (bank_snoop_response_valid[bank_idx]),
                .data_write (bank_snoop_response_valid[bank_idx]),
                .push_data  (bank_snoop_response_packet[bank_idx*SNP_RSP_WIDTH +: SNP_RSP_WIDTH]),
                .pop        (answer_fifo_pop[bank_idx]),
                .front_data (answer_fifo_front[bank_idx*SNP_RSP_WIDTH +: SNP_RSP_WIDTH]),
                .empty      (answer_fifo_empty[bank_idx]),
                .full       (),
                .used_slots (),
                .free_slots (bank_snoop_response_fifo_free[bank_idx*SNP_RSP_FREE_CNT_WIDTH +: SNP_RSP_FREE_CNT_WIDTH]),
                .free_slots_next (answer_fifo_free_slots_next_unused)
            );
            // SID FIFO: lockstep copy of the answer FIFO's push / pop, data = SID found in the table at the push
            l1d_fifo #(.WIDTH(SNP_SID_WIDTH), .DEPTH(ANSWER_FIFO_DEPTH), .CNT_WIDTH(SNP_RSP_FREE_CNT_WIDTH), .POP_LAST(1)) u_sid_fifo (
                .clk        (clk),
                .rst        (rst),
                .push       (bank_snoop_response_valid[bank_idx]),
                .data_write (bank_snoop_response_valid[bank_idx]),
                .push_data  (answer_sid[bank_idx*SNP_SID_WIDTH +: SNP_SID_WIDTH]),
                .pop        (answer_fifo_pop[bank_idx]),
                .front_data (sid_fifo_front[bank_idx*SNP_SID_WIDTH +: SNP_SID_WIDTH]),
                .empty      (),
                .full       (),
                .used_slots (),
                .free_slots (sid_fifo_free_slots_unused),
                .free_slots_next (sid_fifo_free_slots_next_unused)
            );
            assign answer_fifo_pop[bank_idx] = output_load && answer_gnt_onehot[bank_idx];
        end
    endgenerate

    // ---- the output register (valid bit + dirty + data + SID): loads the chosen FIFO's oldest answer; holds it until read ----
    // TIMING OPT (SC-2, session 45): the chosen FIFO's answer by AND-OR with the ONE-HOT grant answer_gnt_onehot instead of the binary index.
    // The register loads only with answer_waiting, and then answer_gnt_onehot is one-hot at answer_gnt_idx, so the loaded value is the same
    // in every cycle. The SID is one more 3-bit field of the same AND-OR (no added level).
    always @* begin : answer_select_proc
        granted_answer_packet = {SNP_RSP_WIDTH{1'b0}};
        granted_answer_sid    = {SNP_SID_WIDTH{1'b0}};
        for (answer_bank_idx = 0; answer_bank_idx < BANKS; answer_bank_idx = answer_bank_idx + 1) begin
            granted_answer_packet = granted_answer_packet |
                ({SNP_RSP_WIDTH{answer_gnt_onehot[answer_bank_idx]}} & answer_fifo_front[answer_bank_idx*SNP_RSP_WIDTH +: SNP_RSP_WIDTH]);
            granted_answer_sid    = granted_answer_sid |
                ({SNP_SID_WIDTH{answer_gnt_onehot[answer_bank_idx]}} & sid_fifo_front[answer_bank_idx*SNP_SID_WIDTH +: SNP_SID_WIDTH]);
        end
    end // always answer_select_proc

    // output register: only the fields the L2 document uses (dirty, data, SID); address and present are not sent
    always @(posedge clk) begin : answer_register_proc
        if (rst) begin
            snoop_response_valid <= 1'b0;
            answer_dirty_q       <= 1'b0;
            answer_data_q        <= {LINE_WIDTH{1'b0}};
            snoop_response_sid   <= {SNP_SID_WIDTH{1'b0}};
        end else if (output_load) begin
            snoop_response_valid <= answer_waiting;                       // a new answer, or empty
            if (answer_waiting) begin
                answer_dirty_q     <= granted_answer_packet[SNP_RSP_DIRTY_BIT];
                answer_data_q      <= granted_answer_packet[SNP_RSP_DATA_LSB +: LINE_WIDTH];
                snoop_response_sid <= granted_answer_sid;
            end
        end
    end // always answer_register_proc

    assign snoop_response_dirty = answer_dirty_q;
    assign snoop_response_data  = answer_data_q;

endmodule

`default_nettype wire
