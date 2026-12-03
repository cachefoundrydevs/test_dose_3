// ============================================================================
// l1d_bank_s0.v  -  bank stage G (S0) of cache_v6: tracker, booking, address lane, decision lane, G -> R registers
// ============================================================================
// IN SIMPLE WORDS  (cache_v6, PLAN_v6.md section 4; replaces l1d_bank_fifo_s0 of the lean S0)
//   This is the front door of one bank. Three short lanes work side by side in every cycle c:
//     ADDRESS LANE   sram_read_set = the set of the operation BOOKED for this cycle (a flop), or else the set of the lowest port that
//                    sends a request to this bank now. It goes to the tag and data SRAMs through one 2:1 select (rule T-3).
//     DECISION LANE  "does the booked operation issue, or does the arriving request issue fresh?" from flops and pins
//                    (about 6 levels, l1d_req_tracker). The result is r_valid, the tracker state and the grants to the sources.
//     DATA LANE      the r_* registers load the booked operation's fields (AND-OR of the tracker entries by a one-hot flop) or
//                    the arriving request's packet; r_valid says whether they mean anything.
//   The BOOKING for cycle c was done in cycle c-1 (l1d_book_select): snoop > refill token > flush/clean token > oldest READY
//   tracker entry > an arrival of c-1 that could not issue fresh > prefetch, all from flops.
//   The REQUEST TRACKER (l1d_req_tracker) gives every CPU request of this bank an entry at arrival (up to 4 in one cycle), with
//   its same-set dependencies as bits (rule T-2); a fresh request issues on trust and stage R checks its bits.
//
//      arrivals (pins) --+--> l1d_req_tracker --> fresh_issue, arrival candidate --+
//                        |                        oldest READY entry -------------+--> l1d_book_select --> book_*_q (flops)
//      snoop buffer, refill token, flush/clean token, prefetch register ----------+
//      book_*_q | lowest arrival ---> sram_read_set (SRAM address), r_* registers;   r_valid <= booked issue | fresh_issue
//      CB-5: the booked LINE is no late flop any more: candidate flops (snoop / refill / flush-clean / prefetch line, loaded
//      every cycle) and the booked entry's packet_q, picked next cycle by the one-hot book_kind_onehot (wire book_line_addr)
//
// STAGE / CYCLE
//   Cycle c0 of a hit (stage G). The address lane and the decision lane are combinational in c0; the booking flops are
//   written at the end of c0-1; the r_* registers at the end of c0. Outputs to the sources: the grant of a booked snoop,
//   refill token, flush/clean token or prefetch is "its booking issues now" (flops, plus a cancel compare if the source's
//   offer changed since the booking: then nothing issues this cycle and the source is booked again).
//
// INSTANTIATED BY
//   l1d_bank, instance u_s0 (one per bank; l1d_top builds NUM_BANKS = 4 banks with BANK_ID = 0..3).
//
// PARAMETERS
//   `L1D_PARAMS   all cache parameters (l1d_defines.vh); used here: LSU_PORTS (4), TRACKER_ENTRIES (8), REFILL_SKIP_CYCLES (2),
//                 REFILL_SNP_LOSS_MAX (8), PC_WIDTH (64) and the widths of l1d_fields.vh
//   BANK_ID       default 0: number of this bank (its bank bits in a line address)
//
// PORTS (name, direction, width at the defaults, meaning)       N = 0..3: the request port
//   clk, rst                           in   1      clock; synchronous reset, active high
//   arrival_request_N / _packet_N / _pc_N  in 1/148/64  port N's pins request is for this bank (ring empty) and its fields
//   drain_request / _packet / _pc      in   1/148/64  the ring head of this bank (a skidded request) and its fields
//   arrival_allocated_N, drain_allocated  out 1    the request got a tracker entry (the front pushes the others into the skids)
//   tracker_free_cnt               out  4      flop: free tracker entries (the front's room rule)
//   lsu_response_fifo_free_N           in   3      free places of port N's response FIFO for this bank (the credit of answers)
//   lsu_response_fifo_free_next_N      in   3      ... after this cycle (the credit of the next cycle's issue)
//   snoop_request_valid/_line_addr/_invalidate  in 1/58/1  a snoop from l1d_snoop_ctrl;  snoop_request_ready out 1
//   snoop_response_fifo_free           in   2      free places of this bank's snoop answer FIFO
//   prefetch_request_valid/_line_addr/_unique  in 1/58/1  a prefetch hint; prefetch_request_ready out 1 (0 while the hint is booked)
//   refill_handover_busy               in   1      the L2 port is handing a line to this bank: start no snoop
//   s1_valid/_kind/_req                in   1/2/148  the operation in S1
//   s2_valid/_kind/_req/_hit/_sid/_line/_seat/_kill  in  the operation in S2 (its entry, and whether it was cancelled in R)
//   s2_answered                        in   1      the CPU request in S2 answers now (s2_rsp_valid)
//   s2_action_valid/_code/_id                in   1/3/3  Stage 2 result of the CPU request in S2
//   snp_action_valid/_code/_id            in   1/2/3  Stage 2 result of the snoop in S2
//   s2_train_sent, s2_seat_trained, s2_seat_pc   in/out  training record bookkeeping of the entry in S2
//   s3_amo_valid                           in   1      an AMO writes its line in S3 this cycle
//   amo_lock_valid, amo_lock_snoop_hold, amo_lock_line, s2_amo_read_completed  in  the AMO lock (never set in this version)
//   refill_token_valid/_id/_line                in   1/3/58 the MSHR refill token
//   maintenance_token_valid/_set/_way/_op             in   1/6/2/1 the flush/clean token
//   mshr_rsp_valid, nc_rsp_valid         in   1/1    an MSHR / NC answer waits to be pushed (CB-2a: part of the push bound own_push_bound)
//   mshr_freed, vc_freed, nc_freed     in   8/8/1  wake-up pulses
//   vc_writeback_pending_mask, vc_slot_line_addr_flat  in 8/464  (cache_v7 R2) WBPEND victim slots and all slot lines:
//                                       the snoop buffer holds a snoop whose line has an unacknowledged write-back
//   (cache_v7 R2) the snoop hold amo_hold_snoops also covers the clean window: a CLEAN token in issue / R / S1 / S2 / S2+1
//   sram_read_en                            out  1      the SRAMs read set sram_read_set this cycle (booked, or some arrival: read enable)
//   sram_read_set                              out  6      the set they read
//   refill_token_gnt, maintenance_token_gnt              out  1/1    the refill token / flush-clean token issues now
//   r_valid ... r_snp_id, r_seat, r_fresh_issue  out  regs   the Stage R registers (r_seat = tracker entry, r_fresh_issue = fresh issue)
//   tracker_empty                      out  1      no tracker entry in use (bank idle check)
//   miss_rsp_push_ok                            out  1      an MSHR / NC answer may be pushed now (credit, used in l1d_bank_s3)
//   own_response_push_port             in   4      this bank pushes an answer for port p this cycle (exact, late: made of the S2 decision); since CB-2a only the simulation check reads it
//   vector_slot_available, vector_write_slot in  1/1    a vector data place is free, and the lowest free one
//   vector_write_valid                    out  1      a vector store is allocated now: keep its line in place vector_write_slot
//
// WORKED EXAMPLE (idle bank, a load arrives on port 0 in c0)
//   c0-1: nothing to book: book_valid = 0, fresh_allowed = 1.
//   c0:   arrival_request_0 = 1 -> lowest port 0 -> sram_read_set = its set (address lane, 6 levels); the tracker allocates entry k;
//         fresh_issue = 1 (fresh_allowed, credit_q_0) -> r_valid <= 1, r_fresh_issue <= 1, r_seat <= k, entry k INFL.
//   c1:   stage R: deps of entry k = 0, no write to its set at the edge -> not killed. S1: hit. S2: answer; entry k freed.
//
// ESTIMATED LOGIC LEVELS (PLAN_v6 4.6; not measured): address lane 6 from the pins / 2 from the book flops; decision lane 6;
//   data lane 4 from the entry flops; credits into flops 5; booking into flops 9 to 10.
//   CB-2a (2026-11-26): the push bound own_push_bound is about 4 levels from flops (S2 registers, MSHR / NC answer flops, merger free count);
//   the S2 decision (s2_rsp_valid) and miss_rsp_push_ok are no longer in the credit cone (estimate, not measured).
// ============================================================================
`ifndef L1D_BANK_S0_V
`define L1D_BANK_S0_V
`default_nettype none
`include "l1d_defines.vh"

module l1d_bank_s0 #(
    `L1D_PARAMS,                                       // all cache parameters (l1d_defines.vh)
    parameter BANK_ID = 0                              // default 0: number of this bank (its bank bits in a line address)
) (
    clk, rst,
    arrival_request_0, arrival_request_1, arrival_request_2, arrival_request_3,
    arrival_packet_0, arrival_packet_1, arrival_packet_2, arrival_packet_3,
    arrival_pc_0, arrival_pc_1, arrival_pc_2, arrival_pc_3,
    drain_request, drain_packet, drain_pc,
    arrival_allocated_0, arrival_allocated_1, arrival_allocated_2, arrival_allocated_3, drain_allocated,
    tracker_free_cnt,
    lsu_response_fifo_free_0, lsu_response_fifo_free_1, lsu_response_fifo_free_2, lsu_response_fifo_free_3,
    lsu_response_fifo_free_next_0, lsu_response_fifo_free_next_1, lsu_response_fifo_free_next_2, lsu_response_fifo_free_next_3,
    snoop_request_valid, snoop_request_line_addr, snoop_request_invalidate, snoop_request_ready, snoop_response_fifo_free,
    prefetch_request_valid, prefetch_request_line_addr, prefetch_request_unique, prefetch_request_ready,
    refill_handover_busy,
    s1_valid, s1_kind, s1_req,
    s2_valid, s2_kind, s2_req, s2_hit, s2_snp_id, s2_line_addr, s2_seat, s2_kill, s2_answered,
    s2_action_valid, s2_action_code, s2_action_wait_id, snp_action_valid, snp_action_code, snp_action_wait_id,
    s2_train_sent, s2_seat_trained, s2_seat_pc,
    s3_amo_valid,
    amo_lock_valid, amo_lock_snoop_hold, amo_lock_line, s2_amo_read_completed,
    refill_token_valid, refill_token_mshr_id, refill_token_line_addr, maintenance_token_valid, maintenance_token_set, maintenance_token_way, maintenance_token_is_flush,
    mshr_rsp_valid, nc_rsp_valid,
    mshr_freed, vc_freed, nc_freed,
    vc_writeback_pending_mask, vc_slot_line_addr_flat,
    sram_read_en, sram_read_set, refill_token_gnt, maintenance_token_gnt,
    r_valid, r_kind, r_seat, r_req, r_fresh_issue, r_mshr_id, r_line_addr, r_maintenance_way, r_maintenance_is_flush, r_snp_inv, r_snp_id, r_seat_dependencies,
    tracker_empty, miss_rsp_push_ok, own_response_push_port,
    vector_slot_available, vector_write_slot, vector_write_valid
);
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"

    // ---- local constants (value at the defaults) ----
    localparam [BANK_WIDTH-1:0]   BANK_FIELD = BANK_ID;                  // this bank's number in a line address, BANK_WIDTH = 2 bits
    localparam [OFFSET_WIDTH-1:0] ZERO_OFFSET   = {OFFSET_WIDTH{1'b0}};         // zero line offset (debug messages print byte addresses), 6 bits
    localparam REQ_SET_LSB  = REQ_ADDR_LSB + OFFSET_WIDTH + LINE_ADDR_SET_LSB;   // lowest bit of the set number in a request packet
    localparam REQ_LINE_ADDR_LSB = REQ_ADDR_LSB + OFFSET_WIDTH;                // lowest bit of the line address in a request packet
    localparam SEATS          = TRACKER_ENTRIES;                        // tracker entries, 8
    localparam [RSP_FREE_CNT_WIDTH:0]  CREDIT_ONE   = 1;                     // CB-1: free > 0, the first threshold of port_miss_push_ok, 4 bits
    localparam [RSP_FREE_CNT_WIDTH:0]  CREDIT_TWO   = 2;                     // the "+1 for the issue, +1 for a push" of the credit rule, 4 bits
    localparam [RSP_FREE_CNT_WIDTH:0]  CREDIT_THREE = 3;                     // ... with an assumed issue of the same port, 4 bits
    localparam [RSP_FREE_CNT_WIDTH:0]  CREDIT_FOUR  = 4;                     // crossbank step 1: two + (R of the port or an own push now) + an issue, 4 bits
    localparam [RSP_FREE_CNT_WIDTH:0]  CREDIT_FIVE  = 5;                     // crossbank step 1: two + R + own push + issue (full stream needs RSP_FIFO_DEPTH >= 5), 4 bits

    // ======================================================================
    // Ports (declared after the includes so that the derived widths of l1d_fields.vh can be used)
    // ======================================================================
    input  wire                        clk;                      // clock: all registers change on its rising edge
    input  wire                        rst;                      // synchronous reset, active high
    // ---- arrivals (from l1d_port_front through l1d_bank) ----
    input  wire                        arrival_request_0;        // port 0's pins request is for this bank (ring empty)
    input  wire                        arrival_request_1;        // port 1
    input  wire                        arrival_request_2;        // port 2
    input  wire                        arrival_request_3;        // port 3
    input  wire [REQ_WIDTH-1:0]            arrival_packet_0;         // port 0 packet, REQ_WIDTH = 148 bits
    input  wire [REQ_WIDTH-1:0]            arrival_packet_1;         // port 1 packet, 148 bits
    input  wire [REQ_WIDTH-1:0]            arrival_packet_2;         // port 2 packet, 148 bits
    input  wire [REQ_WIDTH-1:0]            arrival_packet_3;         // port 3 packet, 148 bits
    input  wire [PC_WIDTH-1:0]             arrival_pc_0;             // port 0 PC, PC_WIDTH = 64 bits
    input  wire [PC_WIDTH-1:0]             arrival_pc_1;             // port 1 PC, 64 bits
    input  wire [PC_WIDTH-1:0]             arrival_pc_2;             // port 2 PC, 64 bits
    input  wire [PC_WIDTH-1:0]             arrival_pc_3;             // port 3 PC, 64 bits
    input  wire                        drain_request;            // the ring head of this bank asks for an entry (ring not empty)
    input  wire [REQ_WIDTH-1:0]            drain_packet;             // its packet, 148 bits
    input  wire [PC_WIDTH-1:0]             drain_pc;                 // its PC, 64 bits
    output wire                        arrival_allocated_0;      // port 0's arrival got an entry
    output wire                        arrival_allocated_1;      // port 1
    output wire                        arrival_allocated_2;      // port 2
    output wire                        arrival_allocated_3;      // port 3
    output wire                        drain_allocated;          // the drained request got an entry
    output wire [TRACKER_FREE_CNT_WIDTH-1:0]        tracker_free_cnt;     // flop: free tracker entries, 4 bits
    // ---- response credits ----
    input  wire [RSP_FREE_CNT_WIDTH-1:0]           lsu_response_fifo_free_0; // free places of port 0's response FIFO for this bank, RSP_FREE_CNT_WIDTH = 3 bits
    input  wire [RSP_FREE_CNT_WIDTH-1:0]           lsu_response_fifo_free_1; // ... port 1
    input  wire [RSP_FREE_CNT_WIDTH-1:0]           lsu_response_fifo_free_2; // ... port 2
    input  wire [RSP_FREE_CNT_WIDTH-1:0]           lsu_response_fifo_free_3; // ... port 3
    input  wire [RSP_FREE_CNT_WIDTH-1:0]           lsu_response_fifo_free_next_0;  // free places of port 0's FIFO after this cycle, 3 bits
    input  wire [RSP_FREE_CNT_WIDTH-1:0]           lsu_response_fifo_free_next_1;  // ... port 1
    input  wire [RSP_FREE_CNT_WIDTH-1:0]           lsu_response_fifo_free_next_2;  // ... port 2
    input  wire [RSP_FREE_CNT_WIDTH-1:0]           lsu_response_fifo_free_next_3;  // ... port 3
    // ---- snoops (l1d_snoop_ctrl) ----
    input  wire                        snoop_request_valid;      // a snoop for this bank
    input  wire [LINE_ADDR_WIDTH-1:0]      snoop_request_line_addr;  // its line address, LINE_ADDR_WIDTH = 58 bits
    input  wire                        snoop_request_invalidate; // 1 = invalidate, 0 = read
    output wire                        snoop_request_ready;      // the snoop buffer has a free entry
    input  wire [SNP_RSP_FREE_CNT_WIDTH-1:0]       snoop_response_fifo_free; // free places of the snoop answer FIFO, SNP_RSP_FREE_CNT_WIDTH = 2 bits
    // ---- prefetch hints (l1d_prefetch_unit through l1d_top) ----
    input  wire                        prefetch_request_valid;   // a prefetch hint for this bank
    input  wire [LINE_ADDR_WIDTH-1:0]      prefetch_request_line_addr;  // its line address, 58 bits
    input  wire                        prefetch_request_unique;  // it wants the line unique (store-line prefetch)
    output wire                        prefetch_request_ready;   // a new hint may replace the waiting one (0 while it is booked)
    input  wire                        refill_handover_busy;     // the L2 port hands a line to this bank: start no snoop
    // ---- the operations in the later stages ----
    input  wire                        s1_valid;                 // stage S1 holds an operation
    input  wire [1:0]                  s1_kind;                  // its kind (KIND_LSU, KIND_REFILL, KIND_MAINTENANCE, KIND_SNOOP)
    input  wire [REQ_WIDTH-1:0]            s1_req;                   // its request packet, 148 bits
    input  wire                        s2_valid;                 // stage S2 holds an operation
    input  wire [1:0]                  s2_kind;                  // its kind
    input  wire [REQ_WIDTH-1:0]            s2_req;                   // its request packet, 148 bits
    input  wire                        s2_hit;                   // the CPU request in S2 was a served hit in S1
    input  wire [SNP_BUF_IDX_WIDTH-1:0]         s2_snp_id;                   // snoop buffer entry of the snoop in S2, SNP_BUF_IDX_WIDTH = 1 bit
    input  wire [LINE_ADDR_WIDTH-1:0]      s2_line_addr;                  // line address of the operation in S2, 58 bits
    input  wire [SEAT_IDX_WIDTH-1:0]           s2_seat;                  // tracker entry of the CPU request in S2, SEAT_IDX_WIDTH = 3 bits
    input  wire                        s2_kill;                  // it was cancelled in R (ghost)
    input  wire                        s2_answered;              // it answers now (s2_rsp_valid of l1d_bank_s2)
    // ---- Stage 2 results (l1d_bank_s2) ----
    input  wire                        s2_action_valid;                // Stage 2 has a result for the CPU request in S2
    input  wire [2:0]                  s2_action_code;                 // ACT_* (l1d_encodings.vh)
    input  wire [WAIT_ID_WIDTH-1:0]            s2_action_wait_id;                   // MSHR entry or victim slot it waits for, WAIT_ID_WIDTH = 3 bits
    input  wire                        snp_action_valid;            // Stage 2 has a result for the snoop in S2
    input  wire [1:0]                  snp_action_code;             // SNP_ACTION_DONE / SNP_ACTION_WAIT_MSHR / SNP_ACTION_WAIT_VC
    input  wire [WAIT_ID_WIDTH-1:0]            snp_action_wait_id;               // MSHR entry or victim slot the snoop waits for, 3 bits
    input  wire                        s2_train_sent;            // S2 sends the training record of the entry in S2 now
    output wire                        s2_seat_trained;          // that entry already sent its record
    output wire [PC_WIDTH-1:0]             s2_seat_pc;               // that entry's PC, 64 bits
    input  wire                        s3_amo_valid;                 // an AMO hit writes its line in S3 this cycle
    // ---- AMO lock (l1d_reservation_unit; never set in this version) ----
    input  wire                        amo_lock_valid;               // reserved, always 0: AMO lock retired (was: a line of this bank is AMO-locked)
    input  wire                        amo_lock_snoop_hold;                 // reserved, always 0: AMO lock retired (was: a snoop to the locked line must wait)
    input  wire [LINE_ADDR_WIDTH-1:0]      amo_lock_line;                // reserved, always 0: AMO lock retired (was: the locked line), 58 bits
    input  wire                        s2_amo_read_completed;                  // always 0 (tied in l1d_bank_s2): AMO lock retired (was: the lock is set at the next edge)
    // ---- tokens of the miss units ----
    input  wire                        refill_token_valid;                // the MSHR offers a refill token
    input  wire [MSHR_ID_WIDTH-1:0]        refill_token_mshr_id;                   // its MSHR entry, MSHR_ID_WIDTH = 3 bits
    input  wire [LINE_ADDR_WIDTH-1:0]      refill_token_line_addr;                 // its line address, 58 bits
    input  wire                        maintenance_token_valid;                 // l1d_maint offers a flush/clean token
    input  wire [INDEX_WIDTH-1:0]          maintenance_token_set;                   // its set, INDEX_WIDTH = 6 bits
    input  wire [WAY_WIDTH-1:0]            maintenance_token_way;                   // its way, WAY_WIDTH = 2 bits
    input  wire                        maintenance_token_is_flush;                    // 0 = clean, 1 = flush
    input  wire                        mshr_rsp_valid;             // an MSHR answer waits to be pushed
    input  wire                        nc_rsp_valid;             // a non-cacheable answer waits to be pushed
    input  wire [MSHR_ENTRIES-1:0]     mshr_freed;               // one pulse per MSHR entry that became free, 8 bits
    input  wire [VC_SLOTS-1:0]         vc_freed;                 // one pulse per victim-cache slot that became free, 8 bits
    // R2 (cache_v7, write-back first): victim-cache slot flops for the snoop buffer's hold
    input  wire [VC_SLOTS-1:0]         vc_writeback_pending_mask;   // VC_SLOTS = 8 bits: slot is WBPEND (no write-back ack yet)
    input  wire [VC_SLOTS*LINE_ADDR_WIDTH-1:0] vc_slot_line_addr_flat;  // 8 x 58 bits: line address of every slot
    input  wire                        nc_freed;                 // a non-cacheable queue place became free
    // ---- the grant (combinational, this cycle) ----
    output wire                        sram_read_en;                  // the SRAMs read set sram_read_set (booked, or some arrival)
    output wire [INDEX_WIDTH-1:0]          sram_read_set;                    // the set they read, 6 bits
    output wire                        refill_token_gnt;               // the refill token issues now (to the MSHR)
    output wire                        maintenance_token_gnt;                // the flush/clean token issues now (to l1d_maint)
    // ---- Stage R registers (G -> R) ----
    output reg                         r_valid;                  // Stage R holds an operation
    output reg  [1:0]                  r_kind;                   // its kind (KIND_LSU, KIND_REFILL, KIND_MAINTENANCE, KIND_SNOOP)
    output reg  [SEAT_IDX_WIDTH-1:0]           r_seat;                   // its tracker entry (CPU request), 3 bits
    output reg  [REQ_WIDTH-1:0]            r_req;                    // its request packet, 148 bits
    output reg                         r_fresh_issue;                   // it issued fresh (stage R checks its dependencies)
    output reg  [MSHR_ID_WIDTH-1:0]        r_mshr_id;                    // MSHR entry of a refill token, 3 bits
    output reg  [LINE_ADDR_WIDTH-1:0]      r_line_addr;                   // its line address, 58 bits
    output reg  [WAY_WIDTH-1:0]            r_maintenance_way;                   // way of a flush/clean token, 2 bits
    output reg                         r_maintenance_is_flush;                    // operation of a flush/clean token
    output reg                         r_snp_inv;                   // snoop: 1 = invalidate
    output reg  [SNP_BUF_IDX_WIDTH-1:0]         r_snp_id;                    // snoop buffer entry, 1 bit
    output wire [TRACKER_ENTRIES-1:0]      r_seat_dependencies;                   // dependency bits of the entry in R (tracker flops, for the R check), 8 bits
    // ---- status ----
    output wire                        tracker_empty;            // no tracker entry in use
    output wire                        miss_rsp_push_ok;                  // an MSHR / NC answer may be pushed now
    // CROSSBANK STEP 1 (2026-11-25, see docs/CROSSBANK_CHANGES_v6.md): this bank pushes an answer for port p into its response FIFO THIS cycle.
    // Comes from l1d_bank (decode of lsu_response_valid and the port field of lsu_response_packet, flops of S2 / MSHR / NC in this bank only).
    // With it the credit reads only free_slots (a flop) and never free_slots_next (a function of all four banks' pushes and the LSU read pin).
    // TIMING OPT (CB-2a, 2026-11-26): the credits no longer read this exact value (it carries s2_rsp_valid, the S2 decision, and miss_rsp_push_ok);
    // they use own_push_bound (flops only, credit block below). It stays as the reference of the always-on check own_response_push_port <= own_push_bound.
    input  wire [LSU_PORTS-1:0]        own_response_push_port;   // bit p = 1: an answer for port p is pushed this cycle (exact, late), LSU_PORTS = 4 bits
    // ---- vector store data places (l1d_vec_store_buf) ----
    input  wire                        vector_slot_available;       // a vector data place is free
    input  wire [VECTOR_SLOT_IDX_WIDTH-1:0]       vector_write_slot;           // the lowest free place, VECTOR_SLOT_IDX_WIDTH = 1 bit
    output wire                        vector_write_valid;          // a vector store is allocated now: keep its line in that place

    // ======================================================================
    // What is in the pipeline (flops of this and the later stages)
    // ======================================================================
    reg                r_cpu_q;                                  // flop: a tracked CPU request (not a prefetch) is in R
    wire               s1_lsu;                                   // a CPU request (or prefetch) is in S1
    wire               s2_lsu;                                   // ... in S2
    wire               s2_cpu;                                   // a tracked CPU request (not a prefetch) is in S2
    wire [PORT_IDX_WIDTH-1:0]  r_port;                                   // port of the op in R, PORT_IDX_WIDTH = 2 bits
    wire [PORT_IDX_WIDTH-1:0]  s1_port;                                  // port of the op in S1, 2 bits
    wire [PORT_IDX_WIDTH-1:0]  s2_port;                                  // CB-2a: port of the op in S2 (S1 -> S2 flops), PORT_IDX_WIDTH = 2 bits
    wire               r_is_write;                                     // the op in R writes
    wire               s1_is_write;                                    // the op in S1 writes
    wire               s1_pf;                                    // the op in S1 is a prefetch
    assign s1_lsu  = s1_valid && (s1_kind == KIND_LSU);
    assign s2_lsu  = s2_valid && (s2_kind == KIND_LSU);
    assign s2_cpu  = s2_lsu && !s2_req[REQ_PF_BIT];
    assign s1_pf   = s1_req[REQ_PF_BIT];
    assign r_port  = r_req[REQ_PORT_LSB +: PORT_IDX_WIDTH];
    assign s1_port = s1_req[REQ_PORT_LSB +: PORT_IDX_WIDTH];
    assign s2_port = s2_req[REQ_PORT_LSB +: PORT_IDX_WIDTH];
    assign r_is_write    = r_req[REQ_IS_WRITE_BIT];
    assign s1_is_write   = s1_req[REQ_IS_WRITE_BIT];

    // ======================================================================
    // Arrivals: the lowest requesting port (address lane, 2 levels from the pins) and its fields
    // ======================================================================
    wire [LSU_PORTS-1:0] arrival_request;                        // per port, 4 bits
    wire [LSU_PORTS-1:0] lowest_req_onehot;                             // the lowest requesting port, one-hot, 4 bits
    wire                 any_pins_arrival;                       // some port requests
    assign arrival_request = {arrival_request_3, arrival_request_2, arrival_request_1, arrival_request_0};
    assign lowest_req_onehot[0]   = arrival_request[0];
    assign lowest_req_onehot[1]   = arrival_request[1] & ~arrival_request[0];
    assign lowest_req_onehot[2]   = arrival_request[2] & ~arrival_request[1] & ~arrival_request[0];
    assign lowest_req_onehot[3]   = arrival_request[3] & ~arrival_request[2] & ~arrival_request[1] & ~arrival_request[0];
    assign any_pins_arrival = |arrival_request;
    reg  [REQ_WIDTH-1:0]   fresh_packet;                             // the lowest requesting port's packet, 148 bits
    wire [LSU_PORTS*REQ_WIDTH-1:0] arrival_packet_flat;              // the 4 pins packets side by side, LSU_PORTS*REQ_WIDTH = 592 bits
    assign arrival_packet_flat = {arrival_packet_3, arrival_packet_2, arrival_packet_1, arrival_packet_0};
    integer packet_port_idx;                                             // loop variable: port
    always @* begin : fresh_packet_proc
        fresh_packet = {REQ_WIDTH{1'b0}};
        for (packet_port_idx = 0; packet_port_idx < LSU_PORTS; packet_port_idx = packet_port_idx + 1)
            fresh_packet = fresh_packet | ({REQ_WIDTH{lowest_req_onehot[packet_port_idx]}} & arrival_packet_flat[packet_port_idx*REQ_WIDTH +: REQ_WIDTH]);
        // a fresh VECTOR STORE carries the number of the data place its line is written into this cycle (fix 2026-11-10,
        // session 59): the tracker puts it into the entry's packet, but the fresh issue takes the pins packet, so without
        // this the store read and released place 0 whatever place it had (lines lost, "release of free place" errors).
        // Only the VECTOR_SLOT_IDX_WIDTH data bits change, from the buffer's flops (vector_write_slot); not on the decision path.
        if (fresh_packet[REQ_WHOLE_LINE_BIT] && fresh_packet[REQ_IS_WRITE_BIT])
            fresh_packet[REQ_DATA_LSB +: VECTOR_SLOT_IDX_WIDTH] = vector_write_slot;
    end // always fresh_packet_proc
    wire [INDEX_WIDTH-1:0]     fresh_set;                            // its set, 6 bits (the address lane reads only these bits of the AND-OR)
    wire [LINE_ADDR_WIDTH-1:0] fresh_line_addr;                           // its line address, 58 bits
    wire                   fresh_is_write;                       // it writes
    wire                   fresh_is_amo;                         // it is a one-request AMO
    assign fresh_set      = fresh_packet[REQ_SET_LSB +: INDEX_WIDTH];
    assign fresh_line_addr     = fresh_packet[REQ_LINE_ADDR_LSB +: LINE_ADDR_WIDTH];
    assign fresh_is_write = fresh_packet[REQ_IS_WRITE_BIT];
    assign fresh_is_amo   = fresh_packet[REQ_AMO_BIT] & fresh_packet[REQ_READ_MODIFY_WRITE_BIT];

    // ======================================================================
    // The request tracker
    // ======================================================================
    wire                   fresh_allowed;                      // flop (l1d_book_select): an arrival may issue fresh this cycle
    reg  [LSU_PORTS-1:0]   credit_q;                             // flop per port: a response credit for an issue this cycle, 4 bits
    wire                   fresh_issue;                          // the lowest arrival issues now
    wire [LSU_PORTS-1:0]   fresh_port_onehot;                    // its port, 4 bits
    wire [SEATS-1:0]          fresh_entry_onehot;                   // its tracker entry, 8 bits
    wire                   tracker_any_pins_unused;                     // (unused copy of any_pins_arrival)
    wire                   oldest_ready_valid;                   // a READY entry without dependencies exists
    wire [SEATS-1:0]          oldest_ready_onehot;                  // the oldest of them, 8 bits
    wire [INDEX_WIDTH-1:0]     oldest_ready_set;                     // its set, 6 bits
    wire [LINE_ADDR_WIDTH-1:0] oldest_ready_line;                    // its line address, 58 bits
    wire [PORT_IDX_WIDTH-1:0]      oldest_ready_port;                    // its port, 2 bits
    wire                   oldest_ready_credit_ok;               // iter 8: its port has a booking credit next cycle (from the tracker)
    wire                   oldest_ready_is_write;                // it writes
    wire                   oldest_ready_is_whole_line;              // whole-line VPU access
    wire                   oldest_ready_is_amo;                  // one-request AMO
    wire                   arrival_book_valid;                   // an arrival of this cycle may be booked
    wire [SEATS-1:0]          arrival_book_entry_onehot;            // its entry, 8 bits
    wire [INDEX_WIDTH-1:0]     arrival_book_set;                     // its set, 6 bits
    wire [LINE_ADDR_WIDTH-1:0] arrival_book_line;                    // its line address, 58 bits
    wire [PORT_IDX_WIDTH-1:0]      arrival_book_port;                    // its port, 2 bits
    wire                   arrival_book_is_write;                // it writes
    wire                   arrival_book_is_whole_line;              // whole-line VPU access
    wire                   arrival_book_is_amo;                  // one-request AMO
    wire                   arrival_book_credit_ok;               // tm_opt iter 3: its port has a booking credit next cycle (from the tracker)
    // Vivado iter 5: the arrival fields already gated by the pick (zero unless the arrival is booked now)
    wire                   book_arrival_allowed;                 // CPU work may book an arrival this cycle (from l1d_book_select)
    wire                   arrival_book_go;                      // the arrival is booked now (from the tracker pick)
    wire [SEATS-1:0]          arrival_booked_entry_onehot;          // its entry, 8 bits
    wire [LINE_ADDR_WIDTH-1:0] arrival_booked_line;                  // its line address, 58 bits
    wire [PORT_IDX_WIDTH-1:0]      arrival_booked_port;                  // its port, 2 bits
    wire                   arrival_booked_is_write;              // it writes
    wire                   arrival_booked_is_amo;                // one-request AMO
    // tm_opt iter 3: declaration moved up (it is now also a tracker input); computed in the credit block below
    reg  [LSU_PORTS-1:0] credit_book_next;                       // credit for the booking (exact, two outcomes selected late), 4 bits
    wire [SEATS-1:0]          book_entry_onehot;                    // the entry booked this cycle (late), 8 bits
    wire [SEATS-1:0]          book_ready_onehot;                    // Vivado iter 1: its oldest-READY leg only (early), 8 bits
    wire [SEATS-1:0]          issue_entry_onehot;                   // the booked entry that issues now (flops), 8 bits
    wire [SEATS*REQ_WIDTH-1:0]    entry_packet_flat;                    // every entry's packet, 8*148 bits
    wire [SEATS*PC_WIDTH-1:0]     entry_pc_flat;                        // every entry's PC (unused here: the tracker gives s2_seat_pc), 8*64 bits
    wire [SEATS-1:0]          entry_valid;                        // entries in use, 8 bits

    l1d_req_tracker #(`L1D_PARAMS_PASS, .BANK_ID(BANK_ID)) u_tracker (
        .clk                       (clk),
        .rst                       (rst),
        .arrival_request_0         (arrival_request_0),
        .arrival_request_1         (arrival_request_1),
        .arrival_request_2         (arrival_request_2),
        .arrival_request_3         (arrival_request_3),
        .arrival_packet_0          (arrival_packet_0),
        .arrival_packet_1          (arrival_packet_1),
        .arrival_packet_2          (arrival_packet_2),
        .arrival_packet_3          (arrival_packet_3),
        .arrival_pc_0              (arrival_pc_0),
        .arrival_pc_1              (arrival_pc_1),
        .arrival_pc_2              (arrival_pc_2),
        .arrival_pc_3              (arrival_pc_3),
        .drain_request             (drain_request),
        .drain_packet              (drain_packet),
        .drain_pc                  (drain_pc),
        .vector_slot_available        (vector_slot_available),
        .vector_write_slot            (vector_write_slot),
        .vector_write_valid           (vector_write_valid),
        .fresh_allowed           (fresh_allowed),
        .credit_q_0                (credit_q[0]),
        .credit_q_1                (credit_q[1]),
        .credit_q_2                (credit_q[2]),
        .credit_q_3                (credit_q[3]),
        .credit_book_next          (credit_book_next),
        .fresh_issue               (fresh_issue),
        .fresh_port_onehot         (fresh_port_onehot),
        .fresh_entry_onehot        (fresh_entry_onehot),
        .any_pins_arrival          (tracker_any_pins_unused),
        .arrival_allocated_0       (arrival_allocated_0),
        .arrival_allocated_1       (arrival_allocated_1),
        .arrival_allocated_2       (arrival_allocated_2),
        .arrival_allocated_3       (arrival_allocated_3),
        .drain_allocated           (drain_allocated),
        .oldest_ready_valid        (oldest_ready_valid),
        .oldest_ready_onehot       (oldest_ready_onehot),
        .oldest_ready_set          (oldest_ready_set),
        .oldest_ready_line         (oldest_ready_line),
        .oldest_ready_port         (oldest_ready_port),
        .oldest_ready_credit_ok    (oldest_ready_credit_ok),
        .oldest_ready_is_write     (oldest_ready_is_write),
        .oldest_ready_is_whole_line   (oldest_ready_is_whole_line),
        .oldest_ready_is_amo       (oldest_ready_is_amo),
        .arrival_book_valid        (arrival_book_valid),
        .arrival_book_entry_onehot (arrival_book_entry_onehot),
        .arrival_book_set          (arrival_book_set),
        .arrival_book_line         (arrival_book_line),
        .arrival_book_port         (arrival_book_port),
        .arrival_book_is_write     (arrival_book_is_write),
        .arrival_book_is_whole_line   (arrival_book_is_whole_line),
        .arrival_book_is_amo       (arrival_book_is_amo),
        .arrival_book_credit_ok    (arrival_book_credit_ok),
        .arrival_book_allowed      (book_arrival_allowed),
        .arrival_book_go           (arrival_book_go),
        .arrival_booked_entry_onehot (arrival_booked_entry_onehot),
        .arrival_booked_line       (arrival_booked_line),
        .arrival_booked_port       (arrival_booked_port),
        .arrival_booked_is_write   (arrival_booked_is_write),
        .arrival_booked_is_amo     (arrival_booked_is_amo),
        .book_entry_onehot         (book_entry_onehot),
        .book_ready_onehot         (book_ready_onehot),  // oldest-READY booking leg: moves a booked in-use entry from READY to BOOKED, SEATS = 8 bits
        .issue_entry_onehot        (issue_entry_onehot),
        .entry_packet_flat         (entry_packet_flat),
        .entry_pc_flat             (entry_pc_flat),
        .s2_cpu_valid              (s2_cpu),
        .s2_seat                   (s2_seat),
        .s2_kill                   (s2_kill),
        .s2_answered               (s2_answered),
        .s2_action_valid                 (s2_action_valid),
        .s2_action_code                  (s2_action_code),
        .s2_action_wait_id                    (s2_action_wait_id),
        .s2_train_sent             (s2_train_sent),
        .s2_seat_trained           (s2_seat_trained),
        .s2_seat_pc                (s2_seat_pc),
        .mshr_freed                (mshr_freed),
        .vc_freed                  (vc_freed),
        .nc_freed                  (nc_freed),
        .free_count_q              (tracker_free_cnt),
        .entry_valid             (entry_valid),
        .tracker_empty             (tracker_empty),
        .r_seat                    (r_seat),
        .r_seat_dependency               (r_seat_dependencies)
    );

    // ======================================================================
    // Response credits (PLAN_v6 4.3). Per port p and this bank's FIFO in port p's merger:
    //   exact credit for an issue in cycle c, computed in c-1 into credit_q[p]:  free_next(p) >= promised(p) + 2
    //     promised(p) = (the op issued in c-1 is of port p) + (the op in R in c-1 is of port p) [it is in S1 in c]
    //     (+1 for the issue itself, +1 for an answer that may be pushed in c)
    //   credit for the BOOKING in c-1 of an entry of port p (issue in c): the same rule, built as two outcomes from flops
    //     (no issue of port p in c-1: free_next(p) >= r_is_p + 2; an issue: >= r_is_p + 3), the late issue bit of c-1
    //     selects (one 2:1 level at the end of the booking path). The earlier form always assumed the issue (+3) and
    //     deadlocked with a 2-deep response FIFO (fixed 2026-11-10, session 59).
    //   miss_rsp_push_ok (MSHR / NC answer pushed now): free(p) > R_p + S1_p for every port, as before (from flops, used in S3).
    // Example: a back-to-back stream on port 0, free stays 4 (push and pop in every cycle), R = S1 = 1: 4 >= 1 + 1 + 2.
    // CROSSBANK STEP 1 (2026-11-25): the rule is now free_now >= 2 + r_is + issue + own_push (free_now = the merger FIFO's flop, own_push =
    //   this bank's answer for the port this cycle). Same stream with RSP_FIFO_DEPTH = 5: free stays 5 (answer bypassed), 5 >= 1 + 1 + 1 + 2.
    //   With depth 4 the stream would be throttled (4 < 5), hence the depth 5 in l1d_defines.vh.
    // TIMING OPT (CB-2a, 2026-11-26): own_response_push_port (exact, made of the S2 decision s2_rsp_valid and of miss_rsp_push_ok) is replaced by
    //   own_push_bound, an UPPER BOUND from flops: a live CPU op of port p in S2, or an MSHR / NC answer waiting while every FIFO has
    //   a place. bound >= push, so free_now - bound <= free_next: never more permissive than the exact rule (the RM-3 drop never hits).
    //   Same stream, depth 5: 5 >= 2 + 1 + 1 + 1 (bound = push for a hit). With an empty FIFO the credit is always 1 at depth 5.
    // ======================================================================
    wire [LSU_PORTS*RSP_FREE_CNT_WIDTH-1:0] free_now_flat;                   // free places now, 4*3 bits
    wire [LSU_PORTS*RSP_FREE_CNT_WIDTH-1:0] free_next_flat;                  // free places after this cycle, 4*3 bits (UNUSED since crossbank step 1, kept for the port map)
    assign free_now_flat  = {lsu_response_fifo_free_3, lsu_response_fifo_free_2, lsu_response_fifo_free_1, lsu_response_fifo_free_0};
    assign free_next_flat = {lsu_response_fifo_free_next_3, lsu_response_fifo_free_next_2, lsu_response_fifo_free_next_1, lsu_response_fifo_free_next_0};
    wire                 book_entry_issue;                       // the booked tracker entry issues now (flops)
    reg  [PORT_IDX_WIDTH-1:0]    book_port_q;                            // flop: port of the booked entry, 2 bits
    reg                  book_is_write_q;                        // flop: the booked entry writes
    reg                  book_is_amo_q;                          // flop: the booked entry is a one-request AMO
    reg  [LSU_PORTS-1:0] r_is_port;                              // the tracked op in R is of port p, 4 bits
    reg  [LSU_PORTS-1:0] s1_is_port;                             // the tracked op in S1 is of port p, 4 bits
    reg  [LSU_PORTS-1:0] issue_is_port;                          // the op issued now is of port p (late), 4 bits
    reg  [LSU_PORTS-1:0] credit_next;                            // exact credit for the next cycle, 4 bits
    reg  [LSU_PORTS-1:0] credit_book_if_none;                    // booking credit if no op of port p issues now, 4 bits
    reg  [LSU_PORTS-1:0] credit_book_if_issue;                   // booking credit if an op of port p issues now, 4 bits
    reg  [LSU_PORTS-1:0] port_miss_push_ok;                           // an MSHR / NC answer may be pushed for port p, 4 bits
    reg  [RSP_FREE_CNT_WIDTH:0]      free_now_wide;                           // scratch (crossbank step 1, replaces promised_next): free places now of port p, 4 bits
    reg                  free_at_least_one;                          // scratch: free_now >= 1 (CB-1)
    reg                  free_at_least_two;                          // scratch: free_now >= 2
    reg                  free_at_least_three;                        // scratch: free_now >= 3
    reg                  free_at_least_four;                         // scratch: free_now >= 4
    reg                  free_at_least_five;                         // scratch: free_now >= 5
    reg  [LSU_PORTS-1:0] own_push_bound;                         // CB-2a: this bank MAY push an answer for port p now (flops only), 4 bits
    reg  [LSU_PORTS-1:0] rsp_fifo_has_room;                     // CB-2a: free_now(p) >= 1 per port (merger flops), 4 bits
    reg                  miss_push_possible;                     // CB-2a: an MSHR / NC answer waits and every FIFO has a place
    integer room_port_idx;                                           // loop variable: port (CB-2a room flags)
    // TIMING OPT (CB-2a): room of all ports first (the bound of each port needs the AND over all). miss_rsp_push_ok (the gate of an MSHR / NC
    // push in l1d_bank_s3) implies a place in EVERY FIFO, so this is an upper bound of "a miss answer is pushed now" without the
    // late S1 decodes of miss_rsp_push_ok and without !s2_rsp_push. Example: mshr_rsp_valid = 1, free = {5,5,0,5} -> 0 (no miss push possible).
    always @* begin : rsp_room_proc
        for (room_port_idx = 0; room_port_idx < LSU_PORTS; room_port_idx = room_port_idx + 1)
            rsp_fifo_has_room[room_port_idx] = (free_now_flat[room_port_idx*RSP_FREE_CNT_WIDTH +: RSP_FREE_CNT_WIDTH] != {RSP_FREE_CNT_WIDTH{1'b0}});   // RSP_FREE_CNT_WIDTH = 3 bits
        miss_push_possible = (mshr_rsp_valid || nc_rsp_valid) && (&rsp_fifo_has_room);
    end // always rsp_room_proc
    integer credit_port_idx;                                             // loop variable: port
    always @* begin : credit_next_proc
        for (credit_port_idx = 0; credit_port_idx < LSU_PORTS; credit_port_idx = credit_port_idx + 1) begin
            r_is_port[credit_port_idx]     = r_cpu_q && (r_port == credit_port_idx[PORT_IDX_WIDTH-1:0]);   // credit_port_idx = 0 .. LSU_PORTS-1 = 0 .. 3 fits PORT_IDX_WIDTH = 2 bits
            s1_is_port[credit_port_idx]    = s1_lsu && !s1_pf && (s1_port == credit_port_idx[PORT_IDX_WIDTH-1:0]);   // PORT_IDX_WIDTH = 2 bits
            issue_is_port[credit_port_idx] = (book_entry_issue && (book_port_q == credit_port_idx[PORT_IDX_WIDTH-1:0])) || (fresh_issue && fresh_port_onehot[credit_port_idx]);   // PORT_IDX_WIDTH = 2 bits
            // TIMING OPT (CB-2a): own push bound. s2_rsp_valid is only set for a live CPU request (l1d_bank_s2 decision tree) whose answer
            // carries s2_req's port; a miss push needs miss_push_possible. Example: S2 holds a load MISS of port 2, no answer waits:
            // bound = 0100 (exact push 0000): one credit less only when the FIFO holds an answer (free <= 4).
            own_push_bound[credit_port_idx] = (s2_cpu && !s2_kill && (s2_port == credit_port_idx[PORT_IDX_WIDTH-1:0])) || miss_push_possible;   // PORT_IDX_WIDTH = 2 bits
            // CROSSBANK STEP 1: the credit reads free_now (a flop of the merger FIFO), never free_next (cross-bank, LSU read pin).
            // free_next >= free_now - own_push always holds (only this bank pushes into its FIFO; a pop or bypass only adds places),
            // so the rule "free_next >= promised + 2" becomes "free_now >= promised + 2 + own_push": safe, never above the exact value.
            // promised_next (an adder) is gone: the same value is selected from four compares of free_now with constants.
            free_now_wide           = {1'b0, free_now_flat[credit_port_idx*RSP_FREE_CNT_WIDTH +: RSP_FREE_CNT_WIDTH]};   // free places now, 4 bits
            free_at_least_two          = (free_now_wide >= CREDIT_TWO);
            free_at_least_three        = (free_now_wide >= CREDIT_THREE);
            free_at_least_four         = (free_now_wide >= CREDIT_FOUR);
            free_at_least_five         = (free_now_wide >= CREDIT_FIVE);
            // credit = booking credit rule (see below): free_now >= 2 + r_is + own_push_bound + issue (CB-2a)
            credit_next[credit_port_idx]   = issue_is_port[credit_port_idx]
                                   ? (own_push_bound[credit_port_idx] ? (r_is_port[credit_port_idx] ? free_at_least_five  : free_at_least_four)
                                                                      : (r_is_port[credit_port_idx] ? free_at_least_four  : free_at_least_three))
                                   : (own_push_bound[credit_port_idx] ? (r_is_port[credit_port_idx] ? free_at_least_four  : free_at_least_three)
                                                                      : (r_is_port[credit_port_idx] ? free_at_least_three : free_at_least_two));
            // booking credit (fix 2026-11-10, session 59): BOTH outcomes from flops, the late issue bit selects at the
            // end (one 2:1 level). The old form assumed an issue of the same port (free_next >= r_is + 3): with a 2-deep
            // response FIFO (tests with RSP_FIFO_DEPTH = 2) it could never be met and a waiting entry was never booked
            // again (deadlock seen in tb_l1d_coh -d TINY). The value now equals sms_credit_cnt_next (the exact rule).
            // Vivado/ASAP7 iter 6 (C1): no adder on r_is_port. x >= r_is + c is the same as r_is ? (x > c) : (x >= c); the
            // late r_is_port (R-stage port decode) only selects between two compares of the early free count with constants.
            // CROSSBANK STEP 1: free_now and the own push of this cycle replace free_next; the own push is the outer select (late),
            // r_is_port the inner one: threshold = 2 (+1 own push bound, CB-2a: early) (+1 r_is_port) (+1 issue in the second form);
            // the only late select left is issue_is_port (last 2:1).
            credit_book_if_none[credit_port_idx]  = own_push_bound[credit_port_idx] ? (r_is_port[credit_port_idx] ? free_at_least_four  : free_at_least_three)
                                                                            : (r_is_port[credit_port_idx] ? free_at_least_three : free_at_least_two);
            credit_book_if_issue[credit_port_idx] = own_push_bound[credit_port_idx] ? (r_is_port[credit_port_idx] ? free_at_least_five  : free_at_least_four)
                                                                            : (r_is_port[credit_port_idx] ? free_at_least_four  : free_at_least_three);
            credit_book_next[credit_port_idx] = issue_is_port[credit_port_idx] ? credit_book_if_issue[credit_port_idx] : credit_book_if_none[credit_port_idx];
            // TIMING OPT (CB-1, 2026-11-26): free > r_is + s1_is without the adder. r_is + s1_is is 0, 1 or 2, so the answer is one of three
            // compares of the early free count (a merger flop) with constants; the late S1 port decode (s1_valid ... == port) is the LAST select,
            // the R decode the one before. free > 0 is the same as free >= 1 (free_at_least_one), free > 1 = free_at_least_two, free > 2 = free_at_least_three.
            // Example: free = 2, R is of port p, S1 is not: free > 1 is true -> port_miss_push_ok[p] = 1.
            free_at_least_one          = (free_now_wide >= CREDIT_ONE);
            port_miss_push_ok[credit_port_idx]  = s1_is_port[credit_port_idx] ? (r_is_port[credit_port_idx] ? free_at_least_three : free_at_least_two)
                                                         : (r_is_port[credit_port_idx] ? free_at_least_two   : free_at_least_one);
        end
    end // always credit_next_proc
    assign miss_rsp_push_ok = &port_miss_push_ok;
    always @(posedge clk) begin : credit_proc
        if (rst) credit_q <= {LSU_PORTS{1'b1}};                  // empty FIFOs, empty pipeline
        else     credit_q <= credit_next;
    end // always credit_proc
    // the credit of the booking candidates' ports (AND-OR of the booking credits by the port number)
    wire entry_credit_ok;                                        // the oldest READY entry's port has a credit next cycle
    wire arrival_credit_ok;                                      // the arrival candidate's port has a credit next cycle
    // iter 8 (E1, under assumption A1 of the proof flow): the tracker looks up the credit of every entry's port from its flops and
    // picks it by the age one-hot, so the 8:1 port select and the 4:1 credit select leave the path. Equal to
    // credit_book_next[oldest_ready_port] whenever an entry is ready and the age pick is one-hot (l1d_book_select reads it only
    // together with entry_ready_valid).
    assign entry_credit_ok   = oldest_ready_credit_ok;
    // tm_opt iter 3: the tracker looks up the credit of every source port early and ORs it by the pick, so the 4:1 select
    // by the late arrival_book_port leaves the path. Was credit_book_next[arrival_book_port]: equal whenever
    // arrival_book_valid = 1, and l1d_book_select reads arrival_credit_ok only together with arrival_ready_valid.
    assign arrival_credit_ok = arrival_book_credit_ok;

    // ======================================================================
    // Snoop buffer (unchanged l1d_snoop_buf: 2 entries, served oldest first per line) and the snoop credit
    // ======================================================================
    wire                   snp_offer_valid;                         // a snoop is offered
    wire                   snp_offer_inv;                           // ... it invalidates
    wire [SNP_BUF_IDX_WIDTH-1:0]    snp_offer_id;                            // its buffer entry, 1 bit
    wire [LINE_ADDR_WIDTH-1:0] snp_offer_line_addr;                          // its line address, 58 bits
    wire                   snp_offer_gnt;                            // the booked snoop issues now (the buffer marks it in flight)
    wire                   snp_rsp_credit;                           // a free place in the snoop answer FIFO
    wire                   r_amo_read;                           // an AMO read half is in R (never in this version)
    wire                   s1_amo_read;                          // ... in S1
    wire                   s2_amo_read;                          // ... in S2
    wire                   amo_read_busy;                            // an AMO read is in the pipeline
    assign snp_rsp_credit  = (snoop_response_fifo_free != {SNP_RSP_FREE_CNT_WIDTH{1'b0}});
    assign r_amo_read  = r_cpu_q && r_req[REQ_AMO_BIT]  && r_req[REQ_READ_MODIFY_WRITE_BIT]  && !r_req[REQ_IS_WRITE_BIT];
    assign s1_amo_read = s1_lsu  && s1_req[REQ_AMO_BIT] && s1_req[REQ_READ_MODIFY_WRITE_BIT] && !s1_req[REQ_IS_WRITE_BIT];
    assign s2_amo_read = s2_lsu  && s2_req[REQ_AMO_BIT] && s2_req[REQ_READ_MODIFY_WRITE_BIT] && !s2_req[REQ_IS_WRITE_BIT];
    assign amo_read_busy   = r_amo_read || s1_amo_read || s2_amo_read;
    // ---- R2 (cache_v7, write-back first): the clean window ----
    // A clean walk on an M line turns it into E in its S1 and puts a copy into a WBPEND victim slot in its S2; the slot is
    // WBPEND from S2 + 1, and the snoop buffer's per-entry flag (entry_wb_hold_q) sees it one cycle later (S2 + 2). A snoop
    // booked in the cycles from the clean's issue to S2 + 1 would reach S1 after the clean's S1 without that flag, hit the
    // now clean line and answer before the write-back ack. So all snoops of the bank are held in those 5 cycles:
    //   clean booked in c  ->  issue c+1 (clean_issue_now), R c+2, S1 c+3, S2 c+4, S2+1 c+5 (clean_window_q[0..3]).
    // A flush is not held: it invalidates the line in S1, the snoop then misses the arrays and finds the WBPEND slot in
    // S2 (SNP_ACTION_WAIT_VC). The window is from flops only (a superset: also a clean of a clean line, or a token that
    // did not issue), bounded to 5 cycles per clean booking.
    // (the clean_issue_now / clean_window_q logic sits after the booking flops it reads: "R2 clean window" below)
    localparam CLEAN_WINDOW_STAGES = 4;                          // R, S1, S2, S2 + 1 (the issue cycle is clean_issue_now)
    wire                           clean_issue_now;              // a booked CLEAN token is in its issue cycle
    reg  [CLEAN_WINDOW_STAGES-1:0] clean_window_q;               // bit k = that clean is k + 1 cycles past its issue, 4 bits
    wire                           clean_in_pipeline;            // a clean is in issue / R / S1 / S2 / S2 + 1
    wire amo_hold_snoops;                                        // hold snoops: an AMO read in the pipeline, a line handover, or the clean window
    assign amo_hold_snoops = amo_read_busy || refill_handover_busy || clean_in_pipeline;
    l1d_snoop_buf #(`L1D_PARAMS_PASS) u_snp (
        .clk                  (clk),
        .rst                  (rst),
        .new_snoop_valid      (snoop_request_valid),
        .new_snoop_line_addr  (snoop_request_line_addr),
        .new_snoop_invalidate (snoop_request_invalidate),
        .new_snoop_ready      (snoop_request_ready),
        .amo_lock_snoop_hold  (amo_lock_snoop_hold),
        .amo_lock_line        (amo_lock_line),
        .amo_read_in_pipeline (amo_hold_snoops),
        .amo_lock_set_valid   (s2_amo_read_completed),
        .amo_lock_set_line    (s2_line_addr),
        .offer_valid          (snp_offer_valid),
        .offer_entry_id       (snp_offer_id),
        .offer_line_addr      (snp_offer_line_addr),
        .offer_invalidate     (snp_offer_inv),
        .offer_granted        (snp_offer_gnt),
        .s2_action_valid      (snp_action_valid),
        .s2_action_entry_id   (s2_snp_id),
        .s2_action_code       (snp_action_code),
        .s2_action_wait_id    (snp_action_wait_id),
        .mshr_entry_freed     (mshr_freed),
        .victim_slot_freed    (vc_freed),
        .writeback_pending_mask  (vc_writeback_pending_mask),      // R2: WBPEND slots (victim-cache flops)
        .writeback_pending_lines (vc_slot_line_addr_flat),         // R2: their line addresses
        .buffer_empty         ()
    );

    // ======================================================================
    // Prefetch register: one hint per bank, the newest replaces the waiting one, except while the hint is booked (frozen)
    // ======================================================================
    reg                    pf_valid_q;                           // a hint waits
    reg  [LINE_ADDR_WIDTH-1:0] pf_line_q;                            // its line address, 58 bits
    reg                    pf_unique_q;                          // it wants the line unique
    reg                    pf_booked_q;                          // it is booked: do not replace it
    wire                   pf_issue;                             // the booked hint issues now
    wire                   pf_take_new;                          // a new hint replaces the waiting one
    assign pf_take_new            = prefetch_request_valid && !pf_booked_q && (HAS_PF != 0);
    assign prefetch_request_ready = !pf_booked_q;
    wire [REQ_WIDTH-1:0]       pf_packet;                            // the hint as a request packet (a tagged load of line pf_line_q), 148 bits
    assign pf_packet = {pf_unique_q, 1'b1, 1'b0, {PORT_IDX_WIDTH{1'b0}}, {AMO_OPERATION_WIDTH{1'b0}}, 1'b0, 1'b0, 1'b0, 1'b1,
                        {ACCESS_SIZE_WIDTH{1'b0}}, {MASTER_ID_WIDTH{1'b0}}, {ROB_IDX_WIDTH{1'b0}}, {pf_line_q, ZERO_OFFSET}, {WRITE_DATA_WIDTH{1'b0}}};

    // ======================================================================
    // The booking (l1d_book_select) and the fields it captures
    // ======================================================================
    wire book_valid;                                           // flop: something is booked for this cycle
    wire [BOOK_KIND_WIDTH-1:0] book_kind_onehot;                          // flop: what, one-hot, 5 bits
    wire book_now_snoop, book_now_refill, book_now_maintenance;        // this cycle's booking decision (combinational)
    wire book_now_entry, book_now_prefetch;
    // Vivado iter 3: the max_fanout copy of iter 2 is removed (it put one more LUT in series, iter 2 routed report)
    wire book_now_arrival;                                       // this cycle books the arrival (late)
    wire book_now_prefetch_no_arrival;                           // Vivado iter 2: prefetch booked unless an arrival is (early); CB-5: simulation check only
    // the two late gates about the next cycle
    wire amo_issued_now;                                         // an AMO enters R next cycle
    wire store_in_flight_next;                                   // a store-class op in R / S1 / S2 next cycle, or an AMO in S3
    wire s2_amo_served;                                          // the AMO hit in S2 writes in S3 next cycle
    assign amo_issued_now       = (book_entry_issue && book_is_amo_q) || (fresh_issue && fresh_is_amo);
    assign s2_amo_served        = s2_cpu && s2_hit && !s2_kill && s2_req[REQ_AMO_BIT] && s2_req[REQ_READ_MODIFY_WRITE_BIT];
    wire s2_holds_amo;                                           // an AMO op is in S2 (flops only, hit or not): it may write in S3 next cycle
    assign s2_holds_amo         = s2_cpu && s2_req[REQ_AMO_BIT] && s2_req[REQ_READ_MODIFY_WRITE_BIT];
    assign store_in_flight_next = (book_entry_issue && book_is_write_q) || (fresh_issue && fresh_is_write) ||
                                  (r_cpu_q && r_is_write) || (s1_lsu && !s1_pf && s1_is_write) || s2_amo_served;
    l1d_book_select #(.REFILL_SKIP_CYCLES(REFILL_SKIP_CYCLES + 1), .REFILL_SNP_LOSS_MAX(REFILL_SNP_LOSS_MAX), .BOOK_KIND_WIDTH(BOOK_KIND_WIDTH)) u_book (
        .clk                  (clk),
        .rst                  (rst),
        .snoop_offer_valid    (snp_offer_valid),
        .snoop_credit_ok      (snp_rsp_credit),
        .refill_token_valid   (refill_token_valid),
        .maintenance_token_valid    (maintenance_token_valid),
        .entry_ready_valid    (oldest_ready_valid),
        .entry_credit_ok      (entry_credit_ok),
        .arrival_ready_valid  (arrival_book_valid),
        .arrival_credit_ok    (arrival_credit_ok),
        .prefetch_valid       (pf_valid_q && !pf_booked_q),   // BUGS.md B-1: not offered again while booked, so a hint issues once
        .amo_issued_now       (amo_issued_now),
        .store_in_flight_next (store_in_flight_next),
        .amo_write_next       (s2_holds_amo),
        .book_valid_q         (book_valid),
        .book_kind_onehot_q          (book_kind_onehot),
        .fresh_allowed_q      (fresh_allowed),
        .book_now_snoop       (book_now_snoop),
        .book_now_refill      (book_now_refill),
        .book_now_maintenance       (book_now_maintenance),
        .book_now_entry       (book_now_entry),
        .book_now_arrival     (book_now_arrival),
        .book_now_prefetch    (book_now_prefetch),
        .book_now_prefetch_no_arrival (book_now_prefetch_no_arrival),
        .book_arrival_allowed         (book_arrival_allowed)
    );
    assign book_ready_onehot = {SEATS{book_now_entry}} & oldest_ready_onehot;   // early leg, for the in-use entry states
    // Vivado iter 5: the arrival leg comes already gated by the tracker pick (was {SEATS{book_now_arrival}} & arrival_book_entry_onehot)
    assign book_entry_onehot = book_ready_onehot | arrival_booked_entry_onehot;
    // the fields of the booked operation, captured at the booking edge (the address lane reads book_set_q, a flop)
    // TIMING OPT (CB-5, 2026-11-26, plan L3): booking candidate registers. Was: book_line_q <= arrival_booked_line |
    //   (book_line_no_arrival & ~{58{arrival_book_go}}) and book_set_q <= its set bits. arrival_book_go (the OR of the late
    //   tracker pick) cut 64 AND gates through a 3-level buffer tree, and arrival_booked_source fed 58 more AND-OR terms
    //   (ASAP7 CB-3 l1d_top in2reg: OR5 -> BUFx2 -> BUFx3 -> BUFx3 -> NOR2 -> OR4 -> OA21 -> book_line_q, 100 ps after the OR5).
    //   Now the wide line never waits for the booking decision:
    //   (1) the snoop, refill, flush/clean and prefetch lines load their own candidate flop every cycle (no select, no enable);
    //   (2) an ENTRY-kind booking (the oldest READY entry, or an arrival booked in its arrival cycle) needs no candidate: the
    //       booked entry's packet_q holds the line in the next cycle (a free entry loads load_packet every cycle, a valid one
    //       keeps packet_q; the vector-store place number only rewrites the data field), read through booked_entry_packet;
    //   (3) book_line_addr = AND-OR of these by book_kind_onehot (flop, one-hot or zero), in the G -> R part below;
    //   (4) the 6-bit address lane keeps its flop book_set_q (rule T-3: sram_read_set stays one 2:1 by a flop); its D takes the exact
    //       book_now_prefetch (= book_now_prefetch_no_arrival & !arrival_book_go, l1d_book_select T7 form) instead of the cut.
    //   Only narrow flops still take the late decision (book_valid, book_kind_onehot, book_entry_onehot_q / _sel_q, book_set_q,
    //   port, write, AMO): arrival_booked_source drives 18 gates instead of 76, arrival_book_go none (simulation check only).
    // Example: cycle c-1 the port 1 load of line 0x1234 (set 13) arrives and is booked into entry 5; packet_q[5] loads it.
    //   Cycle c: book_kind_onehot = ENTRY, book_entry_sel_q = 0010_0000 -> book_line_addr = packet_q[5] line = 0x1234, book_set_q = 13,
    //   sram_read_set = 13, r_line_addr <= 0x1234: the values of the old book_line_q / book_set_q. A prefetch booked in c-1 while a new hint
    //   replaces pf_line_q on the same edge: book_line_addr = prefetch_line_candidate_q = the booked (old) hint, as before; r_req still
    //   takes the NEW hint (pf_packet reads pf_line_q) and the new hint is lost: pre-existing, see BUGS.md.
    wire [LINE_ADDR_WIDTH-1:0] maintenance_token_line_addr;                              // line address of the flush/clean token: {zeros, set, bank}, 58 bits
    assign maintenance_token_line_addr = {{TAG_WIDTH{1'b0}}, maintenance_token_set, BANK_FIELD};
    reg  [LINE_ADDR_WIDTH-1:0] snoop_line_candidate_q;                    // CB-5 flop: snp_offer_line_addr of the last cycle, LINE_ADDR_WIDTH = 58 bits
    reg  [LINE_ADDR_WIDTH-1:0] refill_line_candidate_q;                   // CB-5 flop: refill_token_line_addr of the last cycle, LINE_ADDR_WIDTH = 58 bits
    reg  [INDEX_WIDTH-1:0]     maintenance_set_candidate_q;                     // CB-5 flop: maintenance_token_set of the last cycle (rest of maintenance_token_line_addr is constant), INDEX_WIDTH = 6 bits
    reg  [LINE_ADDR_WIDTH-1:0] prefetch_line_candidate_q;                 // CB-5 flop: pf_line_q of the last cycle, LINE_ADDR_WIDTH = 58 bits
    wire [LINE_ADDR_WIDTH-1:0] maintenance_line_candidate;                      // CB-5: {zeros, maintenance_set_candidate_q, bank}, LINE_ADDR_WIDTH = 58 bits
    wire [LINE_ADDR_WIDTH-1:0] book_line_addr;                            // CB-5: line address of the booked op (was the flop book_line_q), LINE_ADDR_WIDTH = 58 bits
    reg  [INDEX_WIDTH-1:0]     book_set_q;                           // flop: its set (its own flops: the address lane), 6 bits
    wire [INDEX_WIDTH-1:0]     book_set_next;                        // CB-5: the set being booked (was book_line_next[LINE_ADDR_SET_LSB +: INDEX_WIDTH]), INDEX_WIDTH = 6 bits
    reg  [SEATS-1:0]          book_entry_onehot_q;                  // flop: the booked tracker entry, one-hot, 8 bits
    reg  [SEATS-1:0]          book_entry_sel_q [0:3];               // flops: 4 copies of it for the 148-bit packet AND-OR (rule T-6), 4 x 8 bits
    reg  [SNP_BUF_IDX_WIDTH-1:0]    book_snp_id_q;                           // flop: booked snoop entry, 1 bit
    reg                    book_snp_inv_q;                          // flop: booked snoop invalidates
    reg  [MSHR_ID_WIDTH-1:0]   book_mshr_id_q;                           // flop: booked refill token's MSHR entry, 3 bits
    reg  [WAY_WIDTH-1:0]       book_maintenance_way_q;                          // flop: booked flush/clean token's way, 2 bits
    reg                    book_maintenance_is_flush_q;                           // flop: booked flush/clean token's operation
    reg  [PORT_IDX_WIDTH-1:0]      book_port_next;                       // the port being booked, 2 bits
    reg                    book_is_write_next;                   // the booked op writes
    reg                    book_is_amo_next;                     // the booked op is an AMO
    // Vivado iter 3: the fields when NO arrival is booked (early terms only), as separate wires; the late book_now_arrival
    // selects between them and the arrival fields (no keep attribute, user decision 2026-11-17). CB-5: the 58-bit line
    // version moved to the simulation check (book_line_no_arrival there).
    wire [PORT_IDX_WIDTH-1:0]      book_port_no_arrival;   // port, 2 bits
    wire                   book_is_write_no_arrival; // writes
    wire                   book_is_amo_no_arrival;   // one-request AMO
    // CB-5: the set, same value as the old book_line_next[LINE_ADDR_SET_LSB +: INDEX_WIDTH]: at most one term is set (one-hot decision;
    //   arrival_booked_line is zero unless the arrival is booked), and book_now_prefetch is 0 whenever the arrival is booked
    assign book_set_next = arrival_booked_line[LINE_ADDR_SET_LSB +: INDEX_WIDTH] |                                 // INDEX_WIDTH = 6 bits
                           ({INDEX_WIDTH{book_now_snoop}}    & snp_offer_line_addr[LINE_ADDR_SET_LSB +: INDEX_WIDTH]) |       // INDEX_WIDTH = 6 bits
                           ({INDEX_WIDTH{book_now_refill}}   & refill_token_line_addr[LINE_ADDR_SET_LSB +: INDEX_WIDTH]) |          // INDEX_WIDTH = 6 bits
                           ({INDEX_WIDTH{book_now_maintenance}}    & maintenance_token_line_addr[LINE_ADDR_SET_LSB +: INDEX_WIDTH]) |           // INDEX_WIDTH = 6 bits
                           ({INDEX_WIDTH{book_now_prefetch}} & pf_line_q[LINE_ADDR_SET_LSB +: INDEX_WIDTH]) |         // INDEX_WIDTH = 6 bits
                           ({INDEX_WIDTH{book_now_entry}}    & oldest_ready_line[LINE_ADDR_SET_LSB +: INDEX_WIDTH]);  // INDEX_WIDTH = 6 bits
    assign book_port_no_arrival     = {PORT_IDX_WIDTH{book_now_entry}} & oldest_ready_port;
    assign book_is_write_no_arrival = book_now_entry & oldest_ready_is_write;
    assign book_is_amo_no_arrival   = book_now_entry & oldest_ready_is_amo;
    always @* begin : book_fields_next_proc
        // a select by the one-hot decision (at most one book_now_* is set: l1d_book_select makes them exclude each other
        // for every input). tm_opt iter 1: one AND-OR instead of the last-wins if-chain (one mux level per source); the
        // late arrival leg (tracker arrival_book_* and book_now_arrival) enters only the last OR.
        // Vivado iter 2: carry-select on book_now_arrival. When the arrival is booked nothing else is (one-hot), so the field
        // is the arrival's; when it is not, the prefetch leg uses the early book_now_prefetch_no_arrival. The late
        // book_now_arrival is the select of the last mux (was: it also gated book_now_prefetch, two LUTs more, iter 1 report).
        // Vivado iter 3: the late select only (the other leg is the book_*_no_arrival above)
        // Vivado iter 5: the arrival fields are zero unless booked (tracker pick select), so the late select becomes an OR.
        // When the arrival is booked, snoop / refill / maint / entry are all off (cpu_go, not entry), so only the prefetch term
        // of book_line_no_arrival can be set: it is cut by arrival_book_go. Port, write and AMO have no prefetch term.
        // CB-5: the line left this block (candidate flops, book_line_addr). Port, write and AMO stay late flops on purpose: they
        // feed credit_book_next, amo_issued_now and store_in_flight_next of the next booking (the Vivado worst chain)
        book_port_next     = arrival_booked_port     | book_port_no_arrival;
        book_is_write_next = arrival_booked_is_write | book_is_write_no_arrival;
        book_is_amo_next   = arrival_booked_is_amo   | book_is_amo_no_arrival;
    end // always book_fields_next_proc
    // CB-5: the candidates load every cycle, also in reset (data flops, no late enable, rule SS-6); book_kind_onehot = 0 in and
    //   after reset masks them in book_line_addr
    always @(posedge clk) begin : book_candidate_proc
        snoop_line_candidate_q    <= snp_offer_line_addr;
        refill_line_candidate_q   <= refill_token_line_addr;
        maintenance_set_candidate_q     <= maintenance_token_set;
        prefetch_line_candidate_q <= pf_line_q;
    end // always book_candidate_proc
    integer copy_idx;                                              // loop variable: copy of the entry select
    always @(posedge clk) begin : book_fields_proc
        if (rst) begin
            book_entry_onehot_q <= {SEATS{1'b0}};
            for (copy_idx = 0; copy_idx < 4; copy_idx = copy_idx + 1) book_entry_sel_q[copy_idx] <= {SEATS{1'b0}};
            pf_booked_q <= 1'b0;
        end else begin
            book_set_q          <= book_set_next;                // CB-5: the line has no flop here any more (book_line_addr)
            book_port_q         <= book_port_next;
            book_is_write_q     <= book_is_write_next;
            book_is_amo_q       <= book_is_amo_next;
            book_entry_onehot_q <= book_entry_onehot;
            for (copy_idx = 0; copy_idx < 4; copy_idx = copy_idx + 1) book_entry_sel_q[copy_idx] <= book_entry_onehot;
            book_snp_id_q          <= snp_offer_id;
            book_snp_inv_q         <= snp_offer_inv;
            book_mshr_id_q          <= refill_token_mshr_id;
            book_maintenance_way_q         <= maintenance_token_way;
            book_maintenance_is_flush_q          <= maintenance_token_is_flush;
            pf_booked_q         <= book_now_prefetch;
        end
    end // always book_fields_proc

    // ---- R2 clean window (cache_v7; see "the clean window" at the snoop buffer): from the booking flops only ----
    // book_valid / book_kind_onehot are the booking flops, book_maintenance_is_flush_q the booked token's operation
    assign clean_issue_now   = book_valid && book_kind_onehot[BOOK_MAINTENANCE_BIT] && !book_maintenance_is_flush_q;
    assign clean_in_pipeline = clean_issue_now || (|clean_window_q);      // OR of 5 flop terms
    always @(posedge clk) begin : clean_window_proc
        if (rst)
            clean_window_q <= {CLEAN_WINDOW_STAGES{1'b0}};                                  // no clean in flight
        else
            clean_window_q <= {clean_window_q[CLEAN_WINDOW_STAGES-2:0], clean_issue_now};   // shift by one stage
    end // always clean_window_proc

    // ======================================================================
    // Cycle c: does the booked operation issue? (a source whose offer changed since the booking cancels: a bubble, rebooked)
    // ======================================================================
    wire snoop_issue;                                            // the booked snoop issues (the buffer still offers that entry)
    wire refill_issue;                                           // the booked refill token issues (the MSHR still offers that entry)
    wire maintenance_issue;                                            // the booked flush/clean token issues
    wire book_issue;                                             // some booked operation issues
    assign snoop_issue      = book_valid && book_kind_onehot[BOOK_SNOOP_BIT]  && snp_offer_valid && (snp_offer_id == book_snp_id_q);
    assign refill_issue     = book_valid && book_kind_onehot[BOOK_REFILL_BIT] && refill_token_valid && (refill_token_mshr_id == book_mshr_id_q);
    assign maintenance_issue      = book_valid && book_kind_onehot[BOOK_MAINTENANCE_BIT]  && maintenance_token_valid;
    assign book_entry_issue = book_valid && book_kind_onehot[BOOK_ENTRY_BIT];
    assign pf_issue         = book_valid && book_kind_onehot[BOOK_PF_BIT];
    assign book_issue       = snoop_issue || refill_issue || maintenance_issue || book_entry_issue || pf_issue;
    assign snp_offer_gnt          = snoop_issue;
    assign refill_token_gnt         = refill_issue;
    assign maintenance_token_gnt          = maintenance_issue;
    assign issue_entry_onehot = {SEATS{book_entry_issue}} & book_entry_onehot_q;

    // ---- the prefetch register ----
    always @(posedge clk) begin : pf_proc
        if (rst) begin
            pf_valid_q <= 1'b0;
        end else begin
            if (pf_take_new)      pf_valid_q <= 1'b1;
            else if (pf_issue)    pf_valid_q <= 1'b0;
            if (pf_take_new) begin
                pf_line_q   <= prefetch_request_line_addr;
                pf_unique_q <= prefetch_request_unique;
            end
        end
    end // always pf_proc

    // ======================================================================
    // ADDRESS LANE: the set the SRAMs read this cycle (one 2:1 by a flop, rule T-3), and the read enable
    // ======================================================================
    assign sram_read_set   = book_valid ? book_set_q : fresh_set;
    assign sram_read_en = book_valid || any_pins_arrival;           // a read that is not used costs power only (invariant A-1)

    // ======================================================================
    // G -> R registers (the Stage R registers read by l1d_bank_r)
    // ======================================================================
    // the booked entry's packet: AND-OR of the 8 entries by the one-hot flop (4 copies of the select, one per 37-bit group)
    reg  [REQ_WIDTH-1:0] booked_entry_packet;                        // 148 bits
    integer packet_entry_idx;                                            // loop variable: entry
    integer packet_group_idx;                                            // loop variable: bit group of the packet
    localparam PACKET_GROUP_WIDTH = (REQ_WIDTH + 3) / 4;                        // bits per select copy, 37
    always @* begin : booked_entry_packet_proc
        booked_entry_packet = {REQ_WIDTH{1'b0}};
        for (packet_entry_idx = 0; packet_entry_idx < SEATS; packet_entry_idx = packet_entry_idx + 1)
            for (packet_group_idx = 0; packet_group_idx < 4; packet_group_idx = packet_group_idx + 1)
                if (packet_group_idx * PACKET_GROUP_WIDTH < REQ_WIDTH)
                    booked_entry_packet[packet_group_idx*PACKET_GROUP_WIDTH +: PACKET_GROUP_WIDTH] = booked_entry_packet[packet_group_idx*PACKET_GROUP_WIDTH +: PACKET_GROUP_WIDTH] |
                        ({PACKET_GROUP_WIDTH{book_entry_sel_q[packet_group_idx][packet_entry_idx]}} & entry_packet_flat[packet_entry_idx*REQ_WIDTH + packet_group_idx*PACKET_GROUP_WIDTH +: PACKET_GROUP_WIDTH]);
    end // always booked_entry_packet_proc
    // CB-5: the booked line from flops only. book_kind_onehot is one-hot when book_valid = 1 and zero otherwise, so book_line_addr
    //   is 0 when nothing is booked, as the old book_line_q. It feeds only r_line_addr (flop to flop, no SRAM pin): 8-to-1 AND-OR
    //   (book_entry_sel_q) then this 5-to-1 AND-OR then the 2:1 of r_line_addr.
    assign maintenance_line_candidate = {{TAG_WIDTH{1'b0}}, maintenance_set_candidate_q, BANK_FIELD};   // TAG_WIDTH = 50 bits zeros, 6-bit set, 2-bit bank = 58 bits
    assign book_line_addr = ({LINE_ADDR_WIDTH{book_kind_onehot[BOOK_ENTRY_BIT]}}  & booked_entry_packet[REQ_LINE_ADDR_LSB +: LINE_ADDR_WIDTH]) |   // LINE_ADDR_WIDTH = 58 bits
                       ({LINE_ADDR_WIDTH{book_kind_onehot[BOOK_SNOOP_BIT]}}  & snoop_line_candidate_q) |                                // LINE_ADDR_WIDTH = 58 bits
                       ({LINE_ADDR_WIDTH{book_kind_onehot[BOOK_REFILL_BIT]}} & refill_line_candidate_q) |                               // LINE_ADDR_WIDTH = 58 bits
                       ({LINE_ADDR_WIDTH{book_kind_onehot[BOOK_MAINTENANCE_BIT]}}  & maintenance_line_candidate) |                                  // LINE_ADDR_WIDTH = 58 bits
                       ({LINE_ADDR_WIDTH{book_kind_onehot[BOOK_PF_BIT]}}     & prefetch_line_candidate_q);                              // LINE_ADDR_WIDTH = 58 bits
    wire [REQ_WIDTH-1:0] booked_packet;                              // the packet of the booked op (entry or prefetch), 148 bits
    assign booked_packet = book_kind_onehot[BOOK_PF_BIT] ? pf_packet : booked_entry_packet;
    wire [1:0] booked_kind;                                      // K_* of the booked op
    assign booked_kind = book_kind_onehot[BOOK_SNOOP_BIT]  ? KIND_SNOOP :
                         book_kind_onehot[BOOK_REFILL_BIT] ? KIND_REFILL :
                         book_kind_onehot[BOOK_MAINTENANCE_BIT]  ? KIND_MAINTENANCE : KIND_LSU;
    // entry numbers from the one-hot vectors (OR-encode: the vectors are one-hot or zero)
    reg  [SEAT_IDX_WIDTH-1:0] booked_seat;                               // the booked entry's number, 3 bits
    reg  [SEAT_IDX_WIDTH-1:0] fresh_seat;                                // the fresh entry's number, 3 bits
    integer seat_entry_idx;                                              // loop variable: entry
    always @* begin : seat_encode_proc
        booked_seat = {SEAT_IDX_WIDTH{1'b0}};
        fresh_seat  = {SEAT_IDX_WIDTH{1'b0}};
        for (seat_entry_idx = 0; seat_entry_idx < SEATS; seat_entry_idx = seat_entry_idx + 1) begin
            if (book_entry_onehot_q[seat_entry_idx]) booked_seat = booked_seat | seat_entry_idx[SEAT_IDX_WIDTH-1:0];
            if (fresh_entry_onehot[seat_entry_idx])  fresh_seat  = fresh_seat  | seat_entry_idx[SEAT_IDX_WIDTH-1:0];
        end
    end // always seat_encode_proc
    always @(posedge clk) begin : stage_r_load_proc
        if (rst) begin
            r_valid <= 1'b0;
            r_cpu_q <= 1'b0;
            r_fresh_issue  <= 1'b0;
        end else begin
            r_valid <= book_issue || fresh_issue;
            r_cpu_q <= book_entry_issue || fresh_issue;
            r_fresh_issue  <= fresh_issue;
            // the wide fields load every cycle from the booked op or the arrival (no late enable, rule SS-6); r_valid qualifies them
            r_kind  <= book_valid ? booked_kind : KIND_LSU;
            r_req   <= book_valid ? booked_packet : fresh_packet;
            r_line_addr  <= book_valid ? book_line_addr : fresh_line_addr;    // CB-5: book_line_addr (candidate flops), same value
            r_seat  <= book_valid ? booked_seat : fresh_seat;
            r_mshr_id   <= book_mshr_id_q;
            r_maintenance_way  <= book_maintenance_way_q;
            r_maintenance_is_flush   <= book_maintenance_is_flush_q;
            r_snp_inv  <= book_snp_inv_q;
            r_snp_id   <= book_snp_id_q;
        end
    end // always stage_r_load_proc

    // ======================================================================
    // SIMULATION CHECKS (always on): the address lane invariant and the bookkeeping of the booking
    // ======================================================================

endmodule

`default_nettype wire
`endif // L1D_BANK_S0_V
