// ============================================================================
// l1d_snoop_ctrl.v  -  snoop control of ONE cache bank (one copy per L2 bank snoop port, cache_v7_freeze)
// ============================================================================
// FOUR L2 BANK PORTS (cache_v7_freeze, PLAN_4BANK_L2.md, user decision D4 of 2026-12-04):
//   The L2 is four banks, each with its own snoop request and snoop answer port. Snoop port b goes straight to cache
//   bank b, so this module now serves ONE bank; l1d_top builds NUM_BANKS = 4 copies in a generate loop (instance
//   g_snoop_control[b].u_snoop_control, parameter BANK_ID = b). Removed with the change:
//     - the address decode of the bank field (request_bank_idx) and the "addressed bank's ready" mux: port b's ready
//       is bank b's "snoop buffer has room";
//     - the round robin over the four answer FIFOs (l1d_arb_rr u_answer_arb_rr) and the AND-OR of the four FIFO
//       fronts: the bank's answer FIFO feeds this copy's own output register directly.
//   Kept per bank exactly as before: the SID table (answers of one bank can leave out of order), the SID FIFO beside
//   the answer FIFO (lockstep), the answer FIFO credit to the bank, the output register (valid / SID / dirty / data).
//   L2 REQUIREMENT (new, D4): a snoop on port b has line address bits [7:6] (the bank field, BANK_LSB = 6) equal to b.
//   It is not checked here (no debug code in this folder); a snoop that broke it would be looked up in bank b, which
//   cannot hold that line, and be answered "not present" (dirty = 0) although bank (addr[7:6]) may hold it.
//
// IN SIMPLE WORDS
//   SNOOP = L2 bank b asks this cache about a line: "invalidate it" or "downgrade it (keep it clean and shared)".
//   This block is bank b's reception desk for those questions:
//
//     snoop request in  ->  hand it to bank b's snoop buffer  ->  note its SID (snoop id) in the SID table
//     bank b answers    ->  answer FIFO (+ the SID of the answered snoop in a SID FIFO beside it)
//                       ->  output register  ->  snoop_response_* pins of port b
//
// L1 <-> L2 DOCUMENT (cache_v7, the same on each of the four ports)
//   Snoop request  (L2 -> L1): address | SID 3 bits | action (l1d_top maps action 00 -> invalidate = 1, else 0).
//   Snoop response (L1 -> L2): data 512 | dirty 1 | SID 3 bits. No address, no present bit.
//   (R1) exactly one answer per snoop, carrying the SID of the snoop, also when the line is gone (dirty = 0).
//   SIDs are per port: two ports may have the same SID open at the same time (each answer leaves on its own port).
//
// REQUEST SIDE
//   A snoop is taken in a cycle with snoop_request_valid = 1 AND snoop_request_ready = 1. snoop_request_ready is the
//   bank's "snoop buffer not full" (combinational from the bank's flops). A full bank b now holds only port b (was:
//   the one shared port, head-of-line blocking across banks).
//
// WHY A SID TABLE AND NOT A PLAIN SID FIFO
//   The answers of ONE bank do NOT always leave in snoop order: l1d_snoop_buf offers the oldest READY entry, and an
//   entry that waits (WAIT_MSHR for an install, WAIT_VC for a write-back ack, l1d_bank_s2 snoop decision) is not READY,
//   so a later snoop to ANOTHER line can be answered first (l1d_snoop_buf header "ORDER", candidate_mask).
//   What IS kept: snoops to the SAME line are answered in arrival order (an older same-line entry masks a younger
//   one), and every finished snoop pushes exactly one answer (l1d_bank_s2: every SNP_ACTION_DONE branch sets
//   snp_rsp_push). The answer packet still carries its line address. So the SID is found by the line address:
//     accept snoop  : write {line, SID} into a free entry of the SID table; remember which open entries are on the
//                     same line (they are all older)
//     bank answers  : the entry on the answer's line with no older same-line entry left is the answered snoop; its
//                     SID goes into the SID FIFO (beside the answer FIFO, same push, same pop, same depth: the two
//                     FIFOs move in lockstep) and the entry is freed
//   The table has as many entries as the bank's snoop buffer (SID_TABLE_ENTRIES = max(2, SNP_BUF_DEPTH) = 2): a
//   snoop is accepted only with bank_snoop_ready (a free buffer entry), an entry is freed in the same cycle as its
//   buffer entry (the S2 DONE cycle is the push cycle), so a table entry is always free when the buffer has one.
//
// RESPONSE SIDE (one answer per snoop)
//   snoop_response_dirty = 1: snoop_response_data is the dirty line (the cache has given up the dirty copy).
//   The bank pushes into its FIFO only when its Stage 0 reserved a place (the snoop credit, bank_snoop_response_fifo_free),
//   so the FIFO never overflows. The output register holds its answer until snoop_response_ready = 1.
//   The bank packet still holds the line address and the present bit (bank side unchanged); the address is used only
//   to find the SID, the present bit is not used.
//
// RESERVATION (LR / SC), AMO AND WRITE-BACK INTERPLAY (unchanged, all inside the bank)
//   This block only delivers the snoop to the bank's snoop buffer. Everything else happens inside l1d_bank b, from
//   its own signals: the S1 snoop clears the bank's reservation (l1d_reservation_unit s1_clear_valid), an AMO read in
//   the pipeline or a refill hand-over (bank_refill_handover_busy from bank b's own L2 port copy) holds the bank's
//   snoops (l1d_snoop_buf amo_read_in_pipeline), and a snoop on a victim slot being written back waits for the
//   write-back ack (R2, WAIT_VC). A line (and a reservation on it) lives only in bank (line[7:6]), the only bank that
//   ever saw a snoop on it before; with the L2 rule above it is still the only bank that sees it.
//
// HAS_SNOOP = 0 ties the request port off (snoop_request_ready = 0, nothing reaches the bank, no answer ever comes).
//
// TIMING (GR-1, ESTIMATES ~17-21 ps per level, not measured)
//   Pop path: FIFO empty flop -> output_load (1) -> pop / register enable (1): about 2-3 levels plus the enable fan-out
//     (was: empty flops -> round robin (3-4) -> one-hot grant -> AND-OR of 4 fronts (2) -> register: about 7-8).
//     Data: FIFO front (one-hot read-pointer AND-OR, 2 levels) -> output register, no select in between.
//   Push path (unchanged): bank S2 line-address flop -> 58-bit equality per table entry (4-6 levels) -> AND valid /
//     no older same-line (1) -> 3-bit SID AND-OR over 2 entries (2) -> SID FIFO word write (1): about 8-10 levels.
//   Accept path: snoop_request_addr pins -> 58-bit equality with the table lines -> older_same_line flops (6-7 levels,
//     unchanged); snoop_request_ready = bank_snoop_ready & HAS_SNOOP: one level fewer (no 4:1 bank mux).
//
// FOUND BY READING (for the user to decide): SNP_RSP_FIFO_DEPTH = 1 is broken (the FIFO depth is forced to 2 but the
// free-count width comes from the parameter); snoop_response_ready drives about 516 enables.
//
// PARAMETERS
//   `L1D_PARAMS      all cache parameters (l1d_defines.vh); used: ADDR_WIDTH (64), LINE_BYTES (64), SNP_BUF_DEPTH (2),
//                    SNP_RSP_FIFO_DEPTH, HAS_SNOOP (1) and the widths of l1d_fields.vh
//   SNP_SID_WIDTH    default 3: bits of the snoop id (SID) of the L1 <-> L2 document
//   BANK_ID          default 0: the cache bank / L2 bank snoop port served by this copy (names the copy only)
//
// PORTS (name, direction, width at the defaults, meaning)
//   clk, rst                        in   1      clock; synchronous reset, active high
//   snoop_request_valid             in   1      a snoop request from L2 bank BANK_ID
//   snoop_request_sid               in   3      its snoop id (SID), copied into the answer
//   snoop_request_addr              in   64     any address inside the line (bits [7:6] = BANK_ID, L2 rule)
//   snoop_request_invalidate        in   1      1 = invalidate, 0 = downgrade (keep the line clean and shared)
//   snoop_request_ready             out  1      the bank can take it (combinational)
//   bank_snoop_valid                out  1      the snoop for the bank
//   bank_snoop_line_addr            out  58     line address of the snoop
//   bank_snoop_invalidate           out  1      1 = invalidate, 0 = downgrade
//   bank_snoop_ready                in   1      the bank's snoop buffer has room
//   bank_snoop_response_valid       in   1      the bank pushes a snoop answer
//   bank_snoop_response_packet      in   572    the bank's answer packet (present, dirty, line address, data)
//   bank_snoop_response_fifo_free   out  2      free places in the answer FIFO (credit)
//   snoop_response_valid            out  1      the output register holds a snoop answer (registered)
//   snoop_response_ready            in   1      L2 bank BANK_ID takes the answer
//   snoop_response_sid              out  3      SID of the answered snoop (registered)
//   snoop_response_dirty            out  1      snoop_response_data is a dirty line (registered)
//   snoop_response_data             out  512    the line (registered)
//
// WORKED EXAMPLE (bank 0 / port 0, 2-entry buffer)
//   c1: snoop SID 5 on line X accepted -> table entry 0 = {X, 5}, no older same-line entry.
//   c2: snoop SID 2 on line Y accepted -> table entry 1 = {Y, 2}.
//   c5: the X snoop waits for a write-back ack (WAIT_VC); c7: the Y snoop is answered first: packet line Y matches
//       entry 1 -> SID 2 is pushed into the SID FIFO next to the answer; entry 1 freed. (A plain FIFO would give 5.)
//   c8: the output register of port 0 shows {data, dirty, SID 2}, whatever ports 1..3 are doing.
//   c20: the ack frees the victim slot, the X snoop runs and answers dirty = 0: entry 0 -> SID 5.
//
// ASSUMPTIONS (V-9.2; no watch-dog in this file: the folder carries no L1D_DEBUG code and no print tasks)
//   - every snoop accepted into the bank gets exactly one answer from it (l1d_bank_s2 snoop decision);
//   - same-line snoops are answered in arrival order (l1d_snoop_buf candidate_mask);
//   - the bank packet's line-address field is the snooped line (l1d_bank_s2: s2_line_addr);
//   - bank_snoop_ready is the snoop buffer's new_snoop_ready (a free entry), and the buffer has max(2, SNP_BUF_DEPTH)
//     entries;
//   - L2 rule: a snoop on port BANK_ID has address bits [7:6] = BANK_ID (header).
// ============================================================================

`default_nettype none
`include "l1d_defines.vh"

module l1d_snoop_ctrl #(
    `L1D_PARAMS,                                  // shared cache parameters (defaults in l1d_defines.vh)
    parameter SNP_SID_WIDTH = 3,                  // default 3: bits of the snoop id (SID) of the L1 <-> L2 document
    parameter BANK_ID       = 0                   // default 0: cache bank / L2 bank snoop port of this copy (names it only)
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
    localparam ANSWER_FIFO_DEPTH = (SNP_RSP_FIFO_DEPTH < 2) ? 2 : SNP_RSP_FIFO_DEPTH;   // answer FIFO places (at least 2)
    localparam SID_TABLE_ENTRIES = (SNP_BUF_DEPTH < 2) ? 2 : SNP_BUF_DEPTH;  // 2: SID table entries = snoop buffer entries

    input  wire                     clk;                  // clock: all registers change on its rising edge
    input  wire                     rst;                  // synchronous reset, active high (control state goes to its idle value)
    // ---- snoop request port b (from L2 bank b, through l1d_top) ----
    input  wire                     snoop_request_valid;  // 1 = a snoop request this cycle
    input  wire [SNP_SID_WIDTH-1:0] snoop_request_sid;    // SNP_SID_WIDTH = 3 bits: snoop id, copied into the answer
    input  wire [ADDR_WIDTH-1:0]    snoop_request_addr;   // ADDR_WIDTH = 64 bits: any address inside the line
    input  wire                     snoop_request_invalidate;  // 1 = invalidate, 0 = downgrade (keep clean and shared)
    output wire                     snoop_request_ready;  // 1 = the bank can take it (combinational)
    // ---- to the bank's snoop buffer ----
    output wire                     bank_snoop_valid;     // 1 = a snoop for the bank
    output wire [LINE_ADDR_WIDTH-1:0] bank_snoop_line_addr; // LINE_ADDR_WIDTH = 58 bits: line address of the snoop
    output wire                     bank_snoop_invalidate;  // 1 = invalidate, 0 = downgrade
    input  wire                     bank_snoop_ready;     // 1 = the bank's snoop buffer has room
    // ---- from the bank ----
    input  wire                     bank_snoop_response_valid;  // 1 = the bank pushes an answer
    input  wire [SNP_RSP_WIDTH-1:0] bank_snoop_response_packet; // SNP_RSP_WIDTH = 572 bits: the bank's answer packet
    output wire [SNP_RSP_FREE_CNT_WIDTH-1:0] bank_snoop_response_fifo_free;  // SNP_RSP_FREE_CNT_WIDTH = 2 bits: free places
    // ---- snoop response port b (to L2 bank b, through l1d_top) ----
    output reg                      snoop_response_valid; // 1 = the output register holds an answer (registered)
    input  wire                     snoop_response_ready; // 1 = the L2 bank takes the answer
    output reg  [SNP_SID_WIDTH-1:0] snoop_response_sid;   // SNP_SID_WIDTH = 3 bits: SID of the answered snoop (registered)
    output wire                     snoop_response_dirty; // 1 = snoop_response_data is a dirty line (registered)
    output wire [LINE_WIDTH-1:0]    snoop_response_data;  // LINE_WIDTH = 512 bits: the line (registered)

    // ======================================================================
    // Declarations
    // ======================================================================
    // ---- request ----
    wire                  snoop_enabled;              // constant: HAS_SNOOP != 0
    wire                  bank_snoop_valid_int;       // internal copy of bank_snoop_valid (V-3.12)
    wire                  snoop_accept;               // the snoop is accepted into the bank this cycle

    // ---- SID table: one record per entry e; flat vectors (no arrays inside always @*). Line and SID have no reset:
    //      they are read only while table_valid_q[e] = 1 (S-6). ----
    reg  [SID_TABLE_ENTRIES-1:0]                   table_valid_q;   // 2 bits: entry holds an open (unanswered) snoop
    reg  [SID_TABLE_ENTRIES*LINE_ADDR_WIDTH-1:0]   table_line_q;    // 2 x 58 bits: line address of that snoop
    reg  [SID_TABLE_ENTRIES*SNP_SID_WIDTH-1:0]     table_sid_q;     // 2 x 3 bits: its SID
    reg  [SID_TABLE_ENTRIES*SID_TABLE_ENTRIES-1:0] table_older_q;   // 2 x 2 bits: open OLDER entries on the same line
    // ---- SID table: combinational helpers ----
    reg  [SID_TABLE_ENTRIES-1:0]  table_free_onehot;          // 2 bits: the lowest free entry (one-hot)
    reg  [SID_TABLE_ENTRIES-1:0]  table_new_line_match;       // 2 bits: open entry is on the line of the new snoop
    reg  [SID_TABLE_ENTRIES-1:0]  table_answer_match;         // 2 bits: entry is the snoop answered by the bank's packet
    reg  [SID_TABLE_ENTRIES-1:0]  table_retire;               // 2 bits: entry is answered this cycle (freed at the edge)
    reg  [SNP_SID_WIDTH-1:0]      answer_sid;                 // 3 bits: SID of the bank's answer this cycle
    reg                           free_seen;                  // scan helper: a lower free entry was found
    wire [LINE_ADDR_WIDTH-1:0]    answer_line_addr;           // 58 bits: line of the bank's answer packet
    integer                       scan_entry_idx;             // loop: entry walked by the table scan
    integer                       update_entry_idx;           // loop: entry walked by the clocked table update

    // ---- answer FIFO, SID FIFO ----
    wire                           answer_fifo_empty;         // the answer FIFO is empty
    wire [SNP_RSP_WIDTH-1:0]       answer_fifo_front;         // 572 bits: oldest answer
    wire                           answer_fifo_pop;           // take the oldest answer into the output register
    wire [SNP_SID_WIDTH-1:0]       sid_fifo_front;            // 3 bits: SID of the oldest answer
    wire                           output_load;               // the output register can take a new answer now
    wire                           answer_waiting;            // the answer FIFO is not empty
    wire [SNP_RSP_FREE_CNT_WIDTH-1:0] answer_fifo_free_slots_next_unused;   // u_answer_fifo free_slots_next, not read, 2 bits
    wire [SNP_RSP_FREE_CNT_WIDTH-1:0] sid_fifo_free_slots_unused;           // u_sid_fifo free_slots, not read (= answer FIFO's), 2 bits
    wire [SNP_RSP_FREE_CNT_WIDTH-1:0] sid_fifo_free_slots_next_unused;      // u_sid_fifo free_slots_next, not read, 2 bits

    // ---- the output register ----
    reg                      answer_dirty_q;                  // output register: dirty bit
    reg  [LINE_WIDTH-1:0]    answer_data_q;                   // output register: line data, 512 bits

    // ======================================================================
    // Request: straight to the bank (port b = bank b, no address decode)
    // ======================================================================
    assign snoop_enabled         = (HAS_SNOOP != 0);                                  // HAS_SNOOP = 0: port tied off
    assign bank_snoop_valid_int  = snoop_enabled && snoop_request_valid;              // the snoop is for this bank
    // accepted: the same condition the snoop buffer uses to allocate (valid and a free entry)
    assign snoop_accept          = bank_snoop_valid_int && bank_snoop_ready;
    assign bank_snoop_valid      = bank_snoop_valid_int;
    assign bank_snoop_line_addr  = snoop_request_addr[OFFSET_WIDTH +: LINE_ADDR_WIDTH];
    assign bank_snoop_invalidate = snoop_request_invalidate;
    // ready = the bank's snoop buffer has a free entry (and snoops are enabled); HAS_SNOOP = 0 gives 0
    assign snoop_request_ready   = snoop_enabled && bank_snoop_ready;

    // ======================================================================
    // SID table: combinational part
    // ======================================================================
    // The lowest free entry (for an accepted snoop), the open entries on the new snoop's line (they become its "older
    // same-line" set), and the entry answered by this cycle's packet: on the packet's line AND no older same-line
    // entry still open (same-line snoops are answered in arrival order). Its SID is the answer SID.
    // line of the bank's answer packet (a flop of the bank's S2: s2_line_addr)
    assign answer_line_addr = bank_snoop_response_packet[SNP_RSP_LINE_ADDR_LSB +: LINE_ADDR_WIDTH];
    always @* begin : table_scan_proc
        table_free_onehot    = {SID_TABLE_ENTRIES{1'b0}};
        table_new_line_match = {SID_TABLE_ENTRIES{1'b0}};
        table_answer_match   = {SID_TABLE_ENTRIES{1'b0}};
        table_retire         = {SID_TABLE_ENTRIES{1'b0}};
        answer_sid           = {SNP_SID_WIDTH{1'b0}};
        free_seen            = 1'b0;
        for (scan_entry_idx = 0; scan_entry_idx < SID_TABLE_ENTRIES; scan_entry_idx = scan_entry_idx + 1) begin
            // lowest free entry (prefix chain, one-hot)
            table_free_onehot[scan_entry_idx] = !table_valid_q[scan_entry_idx] && !free_seen;
            free_seen = free_seen || !table_valid_q[scan_entry_idx];
            // open entry on the new snoop's line (58-bit compare; ends in table_older_q flops)
            table_new_line_match[scan_entry_idx] = table_valid_q[scan_entry_idx] &&
                (table_line_q[scan_entry_idx*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH] == bank_snoop_line_addr);
            // the answered entry: open, on the packet's line, no older same-line entry left
            table_answer_match[scan_entry_idx] = table_valid_q[scan_entry_idx] &&
                (table_line_q[scan_entry_idx*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH] == answer_line_addr) &&
                !(|table_older_q[scan_entry_idx*SID_TABLE_ENTRIES +: SID_TABLE_ENTRIES]);
            // freed at the edge when the bank really pushes the answer (the late push only enables)
            table_retire[scan_entry_idx] = bank_snoop_response_valid && table_answer_match[scan_entry_idx];
            // SID of the answer: AND-OR over the entries (at most one matches)
            answer_sid = answer_sid |
                ({SNP_SID_WIDTH{table_answer_match[scan_entry_idx]}} & table_sid_q[scan_entry_idx*SNP_SID_WIDTH +: SNP_SID_WIDTH]);
        end
    end // always table_scan_proc

    // ======================================================================
    // SID table: clocked part
    // ======================================================================
    // Accept: the lowest free entry takes {line, SID}; its older set = the open entries on the same line that are not
    // freed in this very cycle. Answer: the matching entry is freed and its bit is cleared from every older set (so a
    // reused entry is never mistaken for an older one).
    always @(posedge clk) begin : table_update_proc
        if (rst) begin
            table_valid_q <= {SID_TABLE_ENTRIES{1'b0}};                                 // every entry free
            table_older_q <= {(SID_TABLE_ENTRIES*SID_TABLE_ENTRIES){1'b0}};             // no older sets
        end else begin
            for (update_entry_idx = 0; update_entry_idx < SID_TABLE_ENTRIES; update_entry_idx = update_entry_idx + 1) begin
                if (snoop_accept && table_free_onehot[update_entry_idx]) begin
                    // a new snoop takes this free entry (a free entry is never retired in the same cycle)
                    table_valid_q[update_entry_idx] <= 1'b1;
                    table_line_q[update_entry_idx*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH] <= bank_snoop_line_addr;
                    table_sid_q[update_entry_idx*SNP_SID_WIDTH +: SNP_SID_WIDTH]      <= snoop_request_sid;
                    // older set: open same-line entries that do not leave in this cycle
                    table_older_q[update_entry_idx*SID_TABLE_ENTRIES +: SID_TABLE_ENTRIES]
                        <= table_new_line_match & ~table_retire;
                end else begin
                    // the answered entry leaves
                    if (table_retire[update_entry_idx]) begin
                        table_valid_q[update_entry_idx] <= 1'b0;
                    end
                    // every entry forgets the entries that leave in this cycle
                    table_older_q[update_entry_idx*SID_TABLE_ENTRIES +: SID_TABLE_ENTRIES]
                        <= table_older_q[update_entry_idx*SID_TABLE_ENTRIES +: SID_TABLE_ENTRIES] & ~table_retire;
                end
            end
        end
    end // always table_update_proc

    // ======================================================================
    // Answer FIFO + SID FIFO, one output register (no merge: port b carries only bank b's answers)
    // ======================================================================
    assign output_load     = !snoop_response_valid || snoop_response_ready;   // register empty or being read
    assign answer_waiting  = !answer_fifo_empty;                               // an answer waits in the FIFO
    assign answer_fifo_pop = output_load && answer_waiting;                    // was: output_load && round-robin grant

    // answer FIFO: pushed by the bank, popped when the output register loads; its free count goes back to the bank as
    // its credit. TIMING OPT (SC-1, session 45): POP_LAST = 1 (the pop is the last select of the level update).
    l1d_fifo #(.WIDTH(SNP_RSP_WIDTH), .DEPTH(ANSWER_FIFO_DEPTH), .CNT_WIDTH(SNP_RSP_FREE_CNT_WIDTH), .POP_LAST(1)) u_answer_fifo (
        .clk             (clk),
        .rst             (rst),
        .push            (bank_snoop_response_valid),
        .data_write      (bank_snoop_response_valid),
        .push_data       (bank_snoop_response_packet),
        .pop             (answer_fifo_pop),
        .front_data      (answer_fifo_front),
        .empty           (answer_fifo_empty),
        .full            (),
        .used_slots      (),
        .free_slots      (bank_snoop_response_fifo_free),
        .free_slots_next (answer_fifo_free_slots_next_unused)
    );
    // SID FIFO: lockstep copy of the answer FIFO's push / pop, data = SID found in the table at the push
    l1d_fifo #(.WIDTH(SNP_SID_WIDTH), .DEPTH(ANSWER_FIFO_DEPTH), .CNT_WIDTH(SNP_RSP_FREE_CNT_WIDTH), .POP_LAST(1)) u_sid_fifo (
        .clk             (clk),
        .rst             (rst),
        .push            (bank_snoop_response_valid),
        .data_write      (bank_snoop_response_valid),
        .push_data       (answer_sid),
        .pop             (answer_fifo_pop),
        .front_data      (sid_fifo_front),
        .empty           (),
        .full            (),
        .used_slots      (),
        .free_slots      (sid_fifo_free_slots_unused),
        .free_slots_next (sid_fifo_free_slots_next_unused)
    );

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
                answer_dirty_q     <= answer_fifo_front[SNP_RSP_DIRTY_BIT];
                answer_data_q      <= answer_fifo_front[SNP_RSP_DATA_LSB +: LINE_WIDTH];
                snoop_response_sid <= sid_fifo_front;
            end
        end
    end // always answer_register_proc

    assign snoop_response_dirty = answer_dirty_q;
    assign snoop_response_data  = answer_data_q;

endmodule

`default_nettype wire
