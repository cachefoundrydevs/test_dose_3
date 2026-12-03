// ============================================================================
// l1d_req_tracker.v  -  the request tracker of ONE bank: 8 entries that hold every CPU request from arrival to completion
// ============================================================================
// IN SIMPLE WORDS  (cache_v6, PLAN_v6.md section 3)
//   Picture 8 chairs in front of one shop counter (the bank). Every customer (a CPU request from any of the 4 ports) gets a
//   chair the moment he arrives, even when four arrive in the same cycle (one per port): they all sit down at once, lower port
//   first, and the FIRST of them is served at once (his SRAM read starts in that same cycle: the 4-cycle hit). The others are
//   served one per cycle, oldest first. A customer keeps his chair until he is done (answer sent, or handed to an MSHR / NC
//   entry that will answer him), so the counter always knows who is in the shop. If all 8 chairs are taken, the newcomers
//   wait outside in their port's skid (l1d_port_front) and come in, in arrival order, when a chair is free.
//
//   ORDER RULE (the old in-flight tracker, rule R4 of the lean S0, now as bits): when a customer sits down, one look at the
//   older customers decides whom he must wait for: those on the SAME SET when he or they WRITE (store, SC, AMO, vector store).
//   That look is a 6-bit set compare per older entry, done ONCE at arrival (rule T-2); the result is kept as dependency bits
//   that are cleared when the older entry leaves. The pick of who goes next (the booking, l1d_book_select) reads flops only.
//
//   A fresh customer (served in his arrival cycle) is served ON TRUST, before his dependency bits are known: stage R reads
//   them (l1d_bank_r) and cancels him if any is set; he runs on as a ghost and his entry goes back to READY at S2 (rule F-0).
//
//      arrival_request_N / drain_request --> rank, free pick --> entry write (packet, pc, set, write, deps)
//      fresh_allowed, port_credit ---------> fresh_issue (the lowest arrival goes now)        --> l1d_bank_s0
//      entries (flops) ---------------------> oldest READY entry with deps = 0 (age matrix)   --> l1d_book_select
//      stage S2 results ---------------------> entry freed / WAIT (masks) / READY again
//
// STAGE / CYCLE
//   Stage G (S0). Arrivals are written at the end of their arrival cycle. fresh_issue is combinational in the arrival cycle
//   (pins -> rank -> AND with flops, about 6 levels). The booking outputs are combinational from flops (used by
//   l1d_book_select in cycle c-1 for cycle c).
//
// INSTANTIATED BY
//   l1d_bank_s0, instance u_tracker (one per bank).
//
// PARAMETERS (all from l1d_defines.vh through `L1D_PARAMS; used here)
//   TRACKER_ENTRIES     default 8: entries per bank
//   TRACKER_ALLOCATE_MAX   default 4: arrivals allocated in one cycle (4 = one per port; 2 = shorter free-pick chain, PLAN_v6 O-2)
//   PC_WIDTH            default 64: instruction PC kept per entry (prefetch training only)
//   REQ_WIDTH (148), SETS (64), LSU_PORTS (must be 4), MSHR_ENTRIES (8), VC_SLOTS (8)
//   BANK_ID         default 0: number of this bank (messages only)
//
// PORTS (name, direction, width at the defaults, meaning)       N = 0..3: the request port
//   clk, rst                     in   1       clock; synchronous reset, active high (every entry free)
//   arrival_request_N            in   1       port N's pins request is for this bank and may be allocated (its ring is empty)
//   arrival_packet_N             in   148     its request packet
//   arrival_pc_N                 in   64      its instruction PC
//   drain_request                in   1       the ring head of this bank (a skidded request) asks for an entry (ring not empty)
//   drain_packet, drain_pc       in   148/64  its packet and PC
//   vector_slot_available           in   1       a vector data place is free (a vector store needs one to be allocated)
//   vector_write_slot               in   1       the free place; written into the packet's data field
//   vector_write_valid              out  1       a vector store is allocated now: keep its line in place vector_write_slot
//   fresh_allowed              in   1       flop: nothing is booked for this cycle and the door is open (l1d_book_select)
//   credit_q_N                   in   1       flop: port N has a response credit for this cycle (l1d_bank_s0)
//   credit_book_next             in   4       booking credit of each port for the next cycle (l1d_bank_s0; tm_opt bank iter 3)
//   fresh_issue                  out  1       the lowest allocated pins arrival enters the pipeline now (combinational)
//   fresh_port_onehot            out  4       which port it is (one-hot; zero when none)
//   fresh_entry_onehot           out  8       the entry it takes (one-hot)
//   any_pins_arrival             out  1       some pins arrival this cycle (SRAM read enable of the address lane)
//   arrival_allocated_N          out  1       port N's arrival got an entry (the front pushes the others into the skids)
//   drain_allocated              out  1       the drained request got an entry (the front pops its skid)
//   oldest_ready_valid           out  1       a READY entry with no dependency exists
//   oldest_ready_onehot          out  8       the oldest of them (one-hot)
//   oldest_ready_set/_line/_port/_is_write/_is_line_op/_is_amo   out   its fields for the booking
//   arrival_book_valid           out  1       an arrival of this cycle (not the fresh one) has no dependency: it may be booked
//   arrival_book_entry_onehot    out  8       its entry
//   arrival_book_set/_line/_port/_is_write/_is_line_op/_is_amo   out   its fields
//   arrival_book_credit_ok       out  1       its port has a booking credit next cycle (tm_opt bank iter 3)
//   arrival_book_allowed         in   1       Vivado iter 5: CPU work may book an arrival this cycle (door open, nothing else wins)
//   arrival_book_go              out  1       Vivado iter 5: the arrival is booked now (= book_now_arrival, from the pick)
//   arrival_booked_entry_onehot/_line/_port/_is_write/_is_amo   out   Vivado iter 5: the arrival_book_* fields, ZERO unless booked
//   book_entry_onehot            in   8       the booking takes this entry for the next cycle (READY -> BOOKED)
//   issue_entry_onehot           in   8       the booked entry issues now (BOOKED -> INFL, flops of l1d_bank_s0)
//   entry_packet_flat            out  8*148   every entry's packet (the booked one is picked by l1d_bank_s0)
//   entry_pc_flat                out  8*64    every entry's PC
//   s2_cpu_valid                 in   1       stage S2 holds a tracked CPU request (not a prefetch)
//   s2_seat                      in   3       its entry
//   s2_kill                      in   1       it was cancelled in R (ghost): back to READY
//   s2_answered                  in   1       it answers now (s2_rsp_valid): the entry is freed
//   s2_action_valid/_code/_id          in   1/3/3   its S2 result (ACT_*): OWNED frees, WECC -> READY, W* -> WAIT with a mask
//   s2_train_sent                in   1       S2 sent its training record: remember it
//   s2_seat_trained              out  1       that entry already sent its record
//   s2_seat_pc                   out  64      that entry's PC (for the training record)
//   mshr_freed, vc_freed, nc_freed  in 8/8/1  wake-up pulses
//   free_count_q                 out  4       flop: free entries (0..8), read by the port front for its skid decision
//   entry_valid                out  8       flop: entries in use
//   tracker_empty                out  1       no entry in use (bank idle check)
//
// WORKED EXAMPLE (ports 0 and 2 send to this bank in cycle c0, bank free, entries 0 and 5 in use)
//   c0: eligible = {P0, P2}; rank(P0) = 0, rank(P2) = 1; free entries 1,2,3,4,6,7 -> P0 takes entry 1 (rank 0 = first free),
//       P2 takes entry 2. fresh_issue = 1 for P0 (fresh_allowed, credit): entry 1 is written INFL, entry 2 READY. If P2's
//       set equals P0's and one of them writes, entry 2 gets deps[1] = 1. Else arrival_book_valid = 1 for entry 2 and the
//       booking takes it for c1 (answer at c5: the "4 and 5" case).
//   c3: P0's request hits in S2 and answers: entry 1 freed, deps[*][1] cleared.
//
// ASSUMPTIONS (checked in simulation)
//   A1 arrival_request_N and drain_request never come in the same cycle (the front sends pins arrivals only while the ring is
//      empty); A2 at most one S2 event per cycle; A3 LSU_PORTS = 4.
// ============================================================================
`ifndef L1D_REQ_TRACKER_V
`define L1D_REQ_TRACKER_V
`default_nettype none
`include "l1d_defines.vh"

module l1d_req_tracker #(
    `L1D_PARAMS,                                       // all cache parameters (l1d_defines.vh)
    parameter BANK_ID = 0                              // default 0: number of this bank (messages only)
) (
    clk, rst, arrival_request_0, arrival_request_1, arrival_request_2, arrival_request_3,
    arrival_packet_0, arrival_packet_1, arrival_packet_2, arrival_packet_3, arrival_pc_0, arrival_pc_1,
    arrival_pc_2, arrival_pc_3, drain_request, drain_packet, drain_pc, vector_slot_available,
    vector_write_slot, vector_write_valid, fresh_allowed, credit_q_0, credit_q_1, credit_q_2,
    credit_q_3, credit_book_next, fresh_issue, fresh_port_onehot, fresh_entry_onehot, any_pins_arrival, arrival_allocated_0,
    arrival_allocated_1, arrival_allocated_2, arrival_allocated_3, drain_allocated, oldest_ready_valid, oldest_ready_onehot,
    oldest_ready_set, oldest_ready_line, oldest_ready_port, oldest_ready_credit_ok, oldest_ready_is_write, oldest_ready_is_whole_line, oldest_ready_is_amo,
    arrival_book_valid, arrival_book_entry_onehot, arrival_book_set, arrival_book_line, arrival_book_port, arrival_book_is_write,
    arrival_book_is_whole_line, arrival_book_is_amo, arrival_book_credit_ok, arrival_book_allowed, arrival_book_go, arrival_booked_entry_onehot, arrival_booked_line,
    arrival_booked_port, arrival_booked_is_write, arrival_booked_is_amo, book_entry_onehot, book_ready_onehot, issue_entry_onehot, entry_packet_flat, entry_pc_flat,
    s2_cpu_valid, s2_seat, s2_kill, s2_answered, s2_action_valid, s2_action_code,
    s2_action_wait_id, s2_train_sent, s2_seat_trained, s2_seat_pc, mshr_freed, vc_freed,
    nc_freed, free_count_q, entry_valid, tracker_empty,
    r_seat, r_seat_dependency
);
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"

    // ======================================================================
    // Ports (declared after the includes so that the derived widths of l1d_fields.vh can be used)
    // ======================================================================
    // ---- clock and reset ----
    input  wire clk;                      // clock: all registers change on its rising edge
    input  wire rst;                      // synchronous reset, active high
    // ---- arrivals from the port front (pins requests for this bank while its ring is empty) ----
    input  wire arrival_request_0;        // port 0 (load / LR) pins request for this bank
    input  wire arrival_request_1;        // port 1 (load / LR)
    input  wire arrival_request_2;        // port 2 (store / SC / AMO)
    input  wire arrival_request_3;        // port 3 (VPU)
    input  wire [REQ_WIDTH-1:0]  arrival_packet_0;         // port 0 packet, REQ_WIDTH = 148 bits
    input  wire [REQ_WIDTH-1:0]  arrival_packet_1;         // port 1 packet, 148 bits
    input  wire [REQ_WIDTH-1:0]  arrival_packet_2;         // port 2 packet, 148 bits
    input  wire [REQ_WIDTH-1:0]  arrival_packet_3;         // port 3 packet, 148 bits
    input  wire [PC_WIDTH-1:0]             arrival_pc_0;             // port 0 instruction PC, PC_WIDTH = 64 bits
    input  wire [PC_WIDTH-1:0]             arrival_pc_1;             // port 1 PC, 64 bits
    input  wire [PC_WIDTH-1:0]             arrival_pc_2;             // port 2 PC, 64 bits
    input  wire [PC_WIDTH-1:0]             arrival_pc_3;             // port 3 PC, 64 bits (0: the VPU has no PC pin)
    // ---- the drained skid head (ring not empty): one per cycle ----
    input  wire drain_request;            // the ring head asks for an entry
    input  wire [REQ_WIDTH-1:0]  drain_packet;             // its packet, 148 bits
    input  wire [PC_WIDTH-1:0]             drain_pc;                 // its PC, 64 bits
    // ---- vector store data place (l1d_vec_store_buf) ----
    input  wire vector_slot_available;       // a vector data place is free
    input  wire [VECTOR_SLOT_IDX_WIDTH-1:0] vector_write_slot;       // the lowest free place, VECTOR_SLOT_IDX_WIDTH = 1 bit
    output wire vector_write_valid;          // a vector store is allocated now: its line goes into that place
    // ---- the fresh issue (the lowest pins arrival goes now) ----
    input  wire fresh_allowed;          // flop: nothing booked for this cycle, door open
    input  wire credit_q_0;               // flop: port 0 has a response credit this cycle
    input  wire credit_q_1;               // flop: port 1 credit
    input  wire credit_q_2;               // flop: port 2 credit
    input  wire credit_q_3;               // flop: port 3 credit
    // tm_opt bank iter 3 (new port, user approved): the booking credit of every port for the next cycle, from l1d_bank_s0
    input  wire [LSU_PORTS-1:0] credit_book_next;      // bit p: port p has a response credit next cycle, LSU_PORTS = 4 bits
    output wire fresh_issue;              // the lowest allocated pins arrival enters the pipeline now
    output wire [3:0]                  fresh_port_onehot;        // its port, one-hot (bit N = port N)
    output wire [TRACKER_ENTRIES-1:0]      fresh_entry_onehot;       // its entry, one-hot, 8 bits
    output wire any_pins_arrival;         // some pins arrival this cycle (address lane read enable)
    output wire arrival_allocated_0;      // port 0's arrival got an entry
    output wire arrival_allocated_1;      // port 1's arrival got an entry
    output wire arrival_allocated_2;      // port 2's arrival got an entry
    output wire arrival_allocated_3;      // port 3's arrival got an entry
    output wire drain_allocated;          // the drained request got an entry
    // ---- booking candidates (combinational from flops; read by l1d_book_select in cycle c-1) ----
    output wire oldest_ready_valid;       // a READY entry without dependencies exists
    output wire [TRACKER_ENTRIES-1:0]      oldest_ready_onehot;      // the oldest of them, 8 bits
    output wire [INDEX_WIDTH-1:0] oldest_ready_set;        // its set, INDEX_WIDTH = 6 bits
    output wire [LINE_ADDR_WIDTH-1:0] oldest_ready_line;   // its line address, LINE_ADDR_WIDTH = 58 bits
    output wire [PORT_IDX_WIDTH-1:0] oldest_ready_port;        // its port, PORT_IDX_WIDTH = 2 bits
    output wire oldest_ready_credit_ok;   // iter 8: its port has a booking credit next cycle (read only with oldest_ready_valid)
    output wire oldest_ready_is_write;    // it writes (store class)
    output wire oldest_ready_is_whole_line;  // it is a whole-line VPU access
    output wire oldest_ready_is_amo;      // it is a one-request AMO
    output wire arrival_book_valid;       // an arrival of this cycle without dependencies (not the fresh one)
    output wire [TRACKER_ENTRIES-1:0]      arrival_book_entry_onehot;  // its entry, 8 bits
    output wire [INDEX_WIDTH-1:0] arrival_book_set;        // its set, 6 bits
    output wire [LINE_ADDR_WIDTH-1:0] arrival_book_line;   // its line address, 58 bits
    output wire [PORT_IDX_WIDTH-1:0] arrival_book_port;        // its port, 2 bits
    output wire arrival_book_is_write;    // it writes
    output wire arrival_book_is_whole_line;  // whole-line VPU access
    output wire arrival_book_is_amo;      // one-request AMO
    // tm_opt bank iter 3 (new port, user approved): credit_book_next[arrival_book_port], looked up per source early
    output wire arrival_book_credit_ok;   // the arrival candidate's port has a credit next cycle (read only with arrival_book_valid)
    // Vivado iter 5 (new ports): the pick selects the booked fields itself, so the late book_now_arrival select (fanout 108)
    // leaves the booking path. The input feeds ONLY the five new outputs below (every old output is unchanged).
    input  wire arrival_book_allowed;     // CPU work may book an arrival this cycle (cpu_go and not the oldest READY entry), from l1d_book_select
    output wire arrival_book_go;          // the arrival is booked now: allowed, a candidate picked, its port has a credit
    output wire [TRACKER_ENTRIES-1:0]      arrival_booked_entry_onehot;  // its entry, 0 unless booked, 8 bits
    output wire [LINE_ADDR_WIDTH-1:0]      arrival_booked_line;          // its line address, 0 unless booked, 58 bits
    output wire [PORT_IDX_WIDTH-1:0]           arrival_booked_port;          // its port, 0 unless booked, 2 bits
    output wire                        arrival_booked_is_write;      // it writes, 0 unless booked
    output wire                        arrival_booked_is_amo;        // one-request AMO, 0 unless booked
    input  wire [TRACKER_ENTRIES-1:0]      book_entry_onehot;        // the booking takes this entry for the next cycle (late in c-1)
    // Vivado iter 1 (new port): book_now_entry & oldest_ready_onehot, the early leg of book_entry_onehot. An in-use entry
    // (valid_q = 1) can only be booked by this leg: the arrival leg books a FREE entry (free_pick). So the in-use state
    // update reads this early input and the late arrival chain (set compare -> deps -> pick) reaches only free entries.
    input  wire [TRACKER_ENTRIES-1:0]      book_ready_onehot;        // oldest-READY leg of the booking, 8 bits
    input  wire [TRACKER_ENTRIES-1:0]      issue_entry_onehot;       // the booked entry issues now (flops of l1d_bank_s0)
    output wire [TRACKER_ENTRIES*REQ_WIDTH-1:0] entry_packet_flat;  // every entry's packet, 8*148 bits
    output wire [TRACKER_ENTRIES*PC_WIDTH-1:0] entry_pc_flat;            // every entry's PC, 8*64 bits
    // ---- stage S2 results ----
    input  wire s2_cpu_valid;             // S2 holds a tracked CPU request (not a prefetch, not a token)
    input  wire [SEAT_IDX_WIDTH-1:0] s2_seat;                  // its entry, SEAT_IDX_WIDTH = 3 bits
    input  wire s2_kill;                  // it was cancelled in R: back to READY
    input  wire s2_answered;              // it answers now (s2_rsp_valid)
    input  wire s2_action_valid;                // it has an S2 action code
    input  wire [2:0]                  s2_action_code;                 // ACT_* (l1d_encodings.vh)
    input  wire [WAIT_ID_WIDTH-1:0]  s2_action_wait_id;                   // MSHR entry or victim slot it waits for, WAIT_ID_WIDTH = 3 bits
    input  wire s2_train_sent;            // S2 sent the training record of this entry
    output wire s2_seat_trained;          // this entry's record was already sent
    output wire [PC_WIDTH-1:0]             s2_seat_pc;               // this entry's PC, 64 bits
    input  wire [MSHR_ENTRIES-1:0]     mshr_freed;               // wake-ups: one pulse per MSHR entry freed, 8 bits
    input  wire [VC_SLOTS-1:0]         vc_freed;                 // wake-ups: one pulse per victim slot freed, 8 bits
    input  wire nc_freed;                 // wake-up: an NC place freed
    // ---- the R check (l1d_bank_r): the dependency bits of the entry in R ----
    input  wire [SEAT_IDX_WIDTH-1:0] r_seat;                   // the entry of the CPU request in R, SEAT_IDX_WIDTH = 3 bits
    output wire [TRACKER_ENTRIES-1:0] r_seat_dependency;         // its dependency bits (flops), 8 bits
    // ---- status ----
    output reg  [TRACKER_FREE_CNT_WIDTH-1:0] free_count_q;          // flop: free entries 0..8, TRACKER_FREE_CNT_WIDTH = 4 bits
    output wire [TRACKER_ENTRIES-1:0]      entry_valid;            // flop per entry: in use, 8 bits
    output wire tracker_empty;             // no entry in use

    // ---- local constants (value at the defaults) ----
    localparam ENTRIES          = TRACKER_ENTRIES;                        // entries, 8
    localparam SOURCES          = LSU_PORTS + 1;                      // arrival sources: 4 ports + the drained skid head = 5
    localparam RANK_WIDTH      = 3;                                  // rank of an arrival among this cycle's arrivals, 0..4, 3 bits
    localparam ALLOCATE_MAX          = (TRACKER_ALLOCATE_MAX < SOURCES) ? TRACKER_ALLOCATE_MAX : SOURCES;   // most allocations per cycle, 4
    localparam REQ_SET_LSB  = REQ_ADDR_LSB + OFFSET_WIDTH + LINE_ADDR_SET_LSB;        // lowest bit of the set number in a packet
    localparam REQ_LINE_ADDR_LSB = REQ_ADDR_LSB + OFFSET_WIDTH;                     // lowest bit of the line address in a packet
    localparam [TRACKER_FREE_CNT_WIDTH-1:0] ENTRIES_COUNT = ENTRIES;                        // ENTRIES at the counter width, 4 bits
    localparam [REQ_WIDTH-1:0] VECTOR_SLOT_MASK = {{(REQ_WIDTH-VECTOR_SLOT_IDX_WIDTH){1'b0}}, {VECTOR_SLOT_IDX_WIDTH{1'b1}}} << REQ_DATA_LSB;   // vector place bits, 148 bits

    // ======================================================================
    // THE ENTRIES (flops)
    // ======================================================================
    reg  [ENTRIES-1:0]           valid_q;                             // entry in use, 8 bits
    // tm_opt iter 16 (new register, user approved): a copy of valid_q that feeds only the free count
    // (prefix_at_least_flat) and free_rank of the next-pick logic: valid_q drives about 30 loads (50 ps of buffers)
    reg  [ENTRIES-1:0]           valid_copy_q;                         // copy of valid_q, 8 bits
    reg  [TRACKER_STATE_WIDTH-1:0]  state_q [0:ENTRIES-1];                    // one-hot state per entry, 8 x 4 bits (TRK_*_B)
    reg  [REQ_WIDTH-1:0]        packet_q [0:ENTRIES-1];                   // request packets, 8 x 148 bits
    reg  [PC_WIDTH-1:0]         pc_q [0:ENTRIES-1];                       // instruction PCs, 8 x 64 bits
    reg  [INDEX_WIDTH-1:0]      set_q [0:ENTRIES-1];                      // set numbers (own flops for the compares), 8 x 6 bits
    reg  [ENTRIES-1:0]           write_q;                             // store class per entry, 8 bits
    reg  [ENTRIES-1:0]           dependency_q [0:ENTRIES-1];                     // dependency_q[e][k] = 1: e waits for older entry k, 8 x 8 bits
    reg  [MSHR_ENTRIES-1:0] wait_mshr_q [0:ENTRIES-1];                // WAIT masks: MSHR entries waited for, 8 x 8 bits
    reg  [VC_SLOTS-1:0]     wait_vc_q [0:ENTRIES-1];                  // WAIT masks: victim slots waited for, 8 x 8 bits
    reg  [ENTRIES-1:0]           wait_nc_q;                           // WAIT: an NC place, 8 bits
    reg  [ENTRIES-1:0]           trained_q;                           // training record sent, 8 bits

    // ======================================================================
    // ARRIVAL SOURCES: 4 ports (pins) and the drained skid head, side by side
    // ======================================================================
    wire [SOURCES-1:0]       source_valid;                               // a request of source s this cycle, 5 bits
    wire [SOURCES*REQ_WIDTH-1:0] source_packet;                              // their packets, 5 x 148 bits
    wire [SOURCES*PC_WIDTH-1:0]  source_pc;                                  // their PCs, 5 x 64 bits
    wire [SOURCES-1:0]       source_write;                               // source writes (store class), 5 bits
    wire [SOURCES-1:0]       source_whole_line;                             // source is a whole-line VPU access, 5 bits
    wire [SOURCES-1:0]       source_line_store;                          // source is a vector store (needs a data place), 5 bits
    wire [SOURCES-1:0]       source_place_ok;                            // not a vector store, or a place is free, 5 bits
    wire [SOURCES-1:0]       eligible;                                // may take an entry this cycle (room permitting), 5 bits
    wire [SOURCES*INDEX_WIDTH-1:0] source_set;                               // their sets, 5 x 6 bits
    wire [SOURCES-1:0]       source_credit_ok;                           // tm_opt bank iter 3: the source's port has a booking credit, 5 bits

    assign source_valid  = {drain_request, arrival_request_3, arrival_request_2, arrival_request_1, arrival_request_0};
    assign source_packet = {drain_packet, arrival_packet_3, arrival_packet_2, arrival_packet_1, arrival_packet_0};
    assign source_pc     = {drain_pc, arrival_pc_3, arrival_pc_2, arrival_pc_1, arrival_pc_0};
    genvar source_idx;                                              // loop variable: arrival source
    generate
        for (source_idx = 0; source_idx < SOURCES; source_idx = source_idx + 1) begin : g_source
            assign source_write[source_idx]      = source_packet[source_idx*REQ_WIDTH + REQ_IS_WRITE_BIT];
            assign source_whole_line[source_idx]    = source_packet[source_idx*REQ_WIDTH + REQ_WHOLE_LINE_BIT];
            assign source_line_store[source_idx] = source_whole_line[source_idx] & source_write[source_idx];
            assign source_place_ok[source_idx]   = !source_line_store[source_idx] | vector_slot_available;
            assign eligible[source_idx]       = source_valid[source_idx] & source_place_ok[source_idx];
            assign source_set[source_idx*INDEX_WIDTH +: INDEX_WIDTH] = source_packet[source_idx*REQ_WIDTH + REQ_SET_LSB +: INDEX_WIDTH];
            // tm_opt bank iter 3: the credit of the port in this source's packet (PORT_IDX_WIDTH = 2 bits), in parallel
            // with the dependency compares, so the 4:1 credit select leaves the booking path
            assign source_credit_ok[source_idx]  = credit_book_next[source_packet[source_idx*REQ_WIDTH + REQ_PORT_LSB +: PORT_IDX_WIDTH]];
        end
    endgenerate
    assign any_pins_arrival = |source_valid[LSU_PORTS-1:0];

    // ---- rank of every source = number of eligible lower sources (0..4); 2 levels from the pins for the 4 ports ----
    reg  [RANK_WIDTH-1:0] source_rank [0:SOURCES-1];                             // 5 x 3 bits
    integer rank_source_idx;                                            // loop variable: source whose rank is built
    integer rank_lower_idx;                                          // loop variable: a lower source
    always @* begin
        for (rank_source_idx = 0; rank_source_idx < SOURCES; rank_source_idx = rank_source_idx + 1) begin
            source_rank[rank_source_idx] = {RANK_WIDTH{1'b0}};
            // tm_opt iter 5: rank counts in the saturating Johnson code of free_below (iter 4), RANK_WIDTH = 3 bits:
            //   0 = 000, 1 = 001, 2 = 011, 3 = 111, 4 = 110   (rank <= SOURCES-1 = 4)
            // the +1 is AND / OR only, so synthesis builds no FA / HA cells on the pins -> rank -> alloc path (208 ps in
            // iter 4); every reader of rank compares with these codes
            for (rank_lower_idx = 0; rank_lower_idx < rank_source_idx; rank_lower_idx = rank_lower_idx + 1)
                source_rank[rank_source_idx] = eligible[rank_lower_idx] ?
                                 {source_rank[rank_source_idx][1] | source_rank[rank_source_idx][2],
                                  source_rank[rank_source_idx][0], ~source_rank[rank_source_idx][2]} :
                                 source_rank[rank_source_idx];
        end
    end

    // ---- allocation: an eligible source gets an entry when its rank is below the free count and below TRACKER_ALLOCATE_MAX ----
    wire [SOURCES-1:0] source_allocate;                                         // source takes an entry this cycle, 5 bits
    // tm_opt iter 12 (new signal, user approved): free_room[k] = (free_count_q > k), all k at once
    // from the flop: ones below free_count_q (a count of 9 or more gives all ones, as > does)
    wire [ENTRIES:0]   free_room;                                     // thermometer of the free count, ENTRIES+1 = 9 bits
    // tm_opt iter 13 (new register, user approved): the thermometer is held in flops next to
    // free_count_q (free_room_proc), so the 88 ps shift is no longer on the path from the flop
    reg  [ENTRIES:0]   free_room_q;                                   // = ~(ones << free_count_q), 9 bits
    // tm_opt iter 15 (B4, new register, user approved): a second copy of the thermometer for
    // rank_allocate only, so the room bits feeding the 5 rank_in_room checks and the ones feeding
    // rank_allocate are separate nets (the copy had fan-out 9 to 10 and 86 ps of buffers, iter 14)
    reg  [ENTRIES:0]   free_room_copy_q;                               // copy of free_room_q, 9 bits
    assign free_room = free_room_q;
    genvar allocate_source_idx;                                               // loop variable: source
    generate
        for (allocate_source_idx = 0; allocate_source_idx < SOURCES; allocate_source_idx = allocate_source_idx + 1) begin : g_allocate
            wire rank_in_room;                                   // rank < free entries
            wire rank_in_max;                                    // rank < TRACKER_ALLOCATE_MAX
            // tm_opt iter 5: rank is a Johnson code (codes of 0..4: 000 001 011 111 110, RANK_WIDTH = 3 bits). rank < free
            // count: the late rank code selects one of the early compares free_count_q > k of the flop (no comparator)
            // tm_opt iter 12: free_count_q > k is bit k of the thermometer free_room (a shift, not a
            // compare), so Yosys cannot merge it with the free_count_q - k values of free_count_next
            // into one shared ALU (that put HA cells on this path in iterations 7 and 9)
            assign rank_in_room = ((source_rank[allocate_source_idx] == 3'b000) && free_room[0]) ||
                                  ((source_rank[allocate_source_idx] == 3'b001) && free_room[1]) ||
                                  ((source_rank[allocate_source_idx] == 3'b011) && free_room[2]) ||
                                  ((source_rank[allocate_source_idx] == 3'b111) && free_room[3]) ||
                                  ((source_rank[allocate_source_idx] == 3'b110) && free_room[4]);
            // rank < ALLOCATE_MAX: the rank code is one of the codes of 0 .. ALLOCATE_MAX-1 (the k < ALLOCATE_MAX terms are constants)
            assign rank_in_max  = ((source_rank[allocate_source_idx] == 3'b000) && (0 < ALLOCATE_MAX)) ||
                                  ((source_rank[allocate_source_idx] == 3'b001) && (1 < ALLOCATE_MAX)) ||
                                  ((source_rank[allocate_source_idx] == 3'b011) && (2 < ALLOCATE_MAX)) ||
                                  ((source_rank[allocate_source_idx] == 3'b111) && (3 < ALLOCATE_MAX)) ||
                                  ((source_rank[allocate_source_idx] == 3'b110) && (4 < ALLOCATE_MAX));
            assign source_allocate[allocate_source_idx] = eligible[allocate_source_idx] & rank_in_room & rank_in_max;
        end
    endgenerate
    assign arrival_allocated_0 = source_allocate[0];
    assign arrival_allocated_1 = source_allocate[1];
    assign arrival_allocated_2 = source_allocate[2];
    assign arrival_allocated_3 = source_allocate[3];
    assign drain_allocated     = source_allocate[LSU_PORTS];
    assign vector_write_valid     = |(source_allocate & source_line_store);

    // ======================================================================
    // FREE PICK: free_pick[k] = one-hot of the k-th free entry (k = 0 .. ALLOCATE_MAX-1), from the valid flops only
    // ======================================================================
    wire [ALLOCATE_MAX*ENTRIES-1:0] free_pick;                                  // 4 x 8 bits
    // tm_opt iter 11 (new register, user approved): free_pick held in flops, built one cycle
    // ahead from the next free set (free_pick_proc below), so every path that starts with the
    // pick starts at a flop (valid_q -> free_below -> free_pick was 150 to 190 ps)
    reg  [ALLOCATE_MAX*ENTRIES-1:0] free_pick_q;                                // registered free pick, 4 x 8 bits
    generate
        if (ALLOCATE_MAX <= 2) begin : g_pick_chain
            // two find-first chains (about 3 + 3 levels): the first free entry, then the first free entry after it
            wire [ENTRIES-1:0] free_now;                              // free entries, 8 bits
            wire [ENTRIES-1:0] first_free;                            // one-hot, 8 bits
            wire [ENTRIES-1:0] rest_free;                             // free entries without the first, 8 bits
            wire [ENTRIES-1:0] second_free;                           // one-hot, 8 bits
            assign free_now = ~valid_q;
            genvar chain_entry_idx;                                       // loop variable: entry
            for (chain_entry_idx = 0; chain_entry_idx < ENTRIES; chain_entry_idx = chain_entry_idx + 1) begin : g_chain
                if (chain_entry_idx == 0) begin : g_first
                    assign first_free[chain_entry_idx]  = free_now[chain_entry_idx];
                    assign second_free[chain_entry_idx] = 1'b0;
                end else begin : g_rest
                    assign first_free[chain_entry_idx]  = free_now[chain_entry_idx] & ~|free_now[chain_entry_idx-1:0];
                    assign second_free[chain_entry_idx] = rest_free[chain_entry_idx] & ~|rest_free[chain_entry_idx-1:0];
                end
            end
            assign rest_free = free_now & ~first_free;
            assign free_pick[0 +: ENTRIES] = first_free;
            if (ALLOCATE_MAX == 2) begin : g_two
                assign free_pick[ENTRIES +: ENTRIES] = second_free;
            end
        end else begin : g_pick_count
            // entry e is the k-th free entry when it is free and exactly k free entries lie below it (popcount of up to 7 flop
            // bits, about 5 to 6 levels; PLAN_v6 path D', O-2)
            // tm_opt iter 4: free_below holds the count in a saturating Johnson code, RANK_WIDTH = 3 bits:
            //   0 = 000, 1 = 001, 2 = 011, 3 = 111, 4 = 110, 5 or more = 100   (only 0 .. ALLOCATE_MAX-1 <= 4 are read)
            // so the +1 is pure AND / OR (bit 0 <- ~bit 2, bit 1 <- bit 0, bit 2 <- bit 1 | bit 2), no XOR: synthesis
            // (extract_fa) cannot rebuild the FA / HA chain that was 456 ps of the worst flop-to-flop path
            reg [RANK_WIDTH-1:0] free_below [0:ENTRIES-1];                // free entries below e (Johnson code), 8 x 3 bits
            integer below_entry_idx;                                    // loop variable: entry
            integer below_lower_idx;                                    // loop variable: a lower entry
            always @* begin
                for (below_entry_idx = 0; below_entry_idx < ENTRIES; below_entry_idx = below_entry_idx + 1) begin
                    free_below[below_entry_idx] = {RANK_WIDTH{1'b0}};
                    for (below_lower_idx = 0; below_lower_idx < below_entry_idx; below_lower_idx = below_lower_idx + 1)
                        free_below[below_entry_idx] = ~valid_q[below_lower_idx] ?
                                               {free_below[below_entry_idx][1] | free_below[below_entry_idx][2],
                                                free_below[below_entry_idx][0], ~free_below[below_entry_idx][2]} :
                                               free_below[below_entry_idx];
                end
            end
            genvar pick_rank_idx, pick_entry_idx;                                   // loop variables: rank k, entry e
            for (pick_rank_idx = 0; pick_rank_idx < ALLOCATE_MAX; pick_rank_idx = pick_rank_idx + 1) begin : g_pick_rank
                for (pick_entry_idx = 0; pick_entry_idx < ENTRIES; pick_entry_idx = pick_entry_idx + 1) begin : g_pick_entry
                    // the Johnson code of k (RANK_WIDTH = 3 bits): k ones from bit 0 up for k <= 3, then zeros from bit 0 up
                    // tm_opt iter 11: the pick comes from its flop (same value: free_pick_proc loads
                    // the pick of the next free set); free_below is no longer read here
                    assign free_pick[pick_rank_idx*ENTRIES + pick_entry_idx] = free_pick_q[pick_rank_idx*ENTRIES + pick_entry_idx];
                end
            end
        end
    endgenerate

    // ---- tm_opt iter 6 (new signals, user approved): the rank of every ALLOCATED source as a one-hot ----
    // From the pins and free_count_q only (no valid_q), so it is ready long before free_pick.
    // The allocated sources hold the ranks 0 .. n-1, one source per rank (eligible ranks count up
    // by one in source order), so rank_allocate is a thermometer: rank k is taken this cycle.
    // allocate_en, age_group_onehot and load_dependency use it to read free_pick directly by rank, without the
    // late source_entry select (source_entry -> allocate_en was 150 ps of the worst flop-to-flop path).
    reg  [ALLOCATE_MAX-1:0] rank_onehot [0:SOURCES-1];                          // rank_onehot[s][k]: s allocated with rank k, 5 x 4 bits
    reg  [ALLOCATE_MAX-1:0] rank_allocate;                                    // rank k taken by an allocated source, 4 bits
    integer onehot_source_idx;                                              // loop variable: source
    integer onehot_rank_idx;                                             // loop variable: rank
    always @* begin
        rank_allocate = {ALLOCATE_MAX{1'b0}};
        for (onehot_source_idx = 0; onehot_source_idx < SOURCES; onehot_source_idx = onehot_source_idx + 1)
            for (onehot_rank_idx = 0; onehot_rank_idx < ALLOCATE_MAX; onehot_rank_idx = onehot_rank_idx + 1) begin
                // the Johnson code of onehot_rank_idx (RANK_WIDTH = 3 bits), as in source_entry
                // tm_opt iter 15 (F1): rank_onehot from the PINS only (eligible and rank, no room
                // check): source s is the eligible arrival of rank k. The room bit of the flop is
                // applied once, last, in rank_allocate (rank k is taken when an eligible arrival has
                // rank k and free_count_q > k; rank k < ALLOCATE_MAX by the loop bound): same rank_allocate as
                // before. rank_older_dependency / rank_pair / load_dependency need no room bit at all, as dependency_q
                // only loads them when the entry is allocated (allocate_en, which has the room bit).
                rank_onehot[onehot_source_idx][onehot_rank_idx] = eligible[onehot_source_idx] &&
                    (source_rank[onehot_source_idx] == ((onehot_rank_idx < RANK_WIDTH) ? ((1 << onehot_rank_idx) - 1) :
                                      (((1 << RANK_WIDTH) - 1) & ~((1 << (onehot_rank_idx - RANK_WIDTH)) - 1))));
                rank_allocate[onehot_rank_idx] = rank_allocate[onehot_rank_idx] | (rank_onehot[onehot_source_idx][onehot_rank_idx] & free_room_copy_q[onehot_rank_idx]);
            end
    end

    // ---- the entry of every source (one-hot): the free entry of its rank; and the data select of every entry ----
    reg  [ENTRIES-1:0] source_entry [0:SOURCES-1];                            // entry of source s if allocated, one-hot, 5 x 8 bits
    reg  [SOURCES-1:0] data_sel [0:ENTRIES-1];                             // data_sel[e][s]: entry e loads source s (eligible, rank match), 8 x 5 bits
    reg  [ENTRIES-1:0] allocate_en;                                      // entry e is allocated this cycle, 8 bits
    reg  [ALLOCATE_MAX*ENTRIES-1:0] age_group_onehot;                                 // allocated entries by rank, for the age matrix, 4 x 8 bits
    integer select_source_idx;                                              // loop variable: source
    integer select_rank_idx;                                             // loop variable: rank
    integer select_entry_idx;                                            // loop variable: entry
    always @* begin
        for (select_source_idx = 0; select_source_idx < SOURCES; select_source_idx = select_source_idx + 1) begin
            source_entry[select_source_idx] = {ENTRIES{1'b0}};
            // tm_opt iter 5: rank is a Johnson code: compare with the code of select_rank_idx (RANK_WIDTH = 3 bits; k ones from bit 0
            // up for k <= 3, then zeros from bit 0 up), as free_pick does for free_below
            for (select_rank_idx = 0; select_rank_idx < ALLOCATE_MAX; select_rank_idx = select_rank_idx + 1)
                if (source_rank[select_source_idx] == ((select_rank_idx < RANK_WIDTH) ? ((1 << select_rank_idx) - 1) :
                                     (((1 << RANK_WIDTH) - 1) & ~((1 << (select_rank_idx - RANK_WIDTH)) - 1))))
                    source_entry[select_source_idx] = source_entry[select_source_idx] | free_pick[select_rank_idx*ENTRIES +: ENTRIES];
        end
        for (select_entry_idx = 0; select_entry_idx < ENTRIES; select_entry_idx = select_entry_idx + 1) begin
            allocate_en[select_entry_idx] = 1'b0;
            for (select_source_idx = 0; select_source_idx < SOURCES; select_source_idx = select_source_idx + 1) begin
                data_sel[select_entry_idx][select_source_idx] = eligible[select_source_idx] & source_entry[select_source_idx][select_entry_idx];
                // tm_opt iter 6: entry e is allocated when it is the k-th free entry and rank k is taken
                // (same value as OR over s of source_allocate[s] & source_entry[s][e]). select_source_idx walks the ranks here,
                // 0 .. ALLOCATE_MAX-1 (ALLOCATE_MAX <= SOURCES); the index is held at 0 above ALLOCATE_MAX-1, where the term is 0 anyway.
                allocate_en[select_entry_idx] = allocate_en[select_entry_idx] |
                    ((select_source_idx < ALLOCATE_MAX) &&
                     rank_allocate[(select_source_idx < ALLOCATE_MAX) ? select_source_idx : 0] &&
                     free_pick[((select_source_idx < ALLOCATE_MAX) ? select_source_idx : 0)*ENTRIES + select_entry_idx]);
            end
        end
        for (select_rank_idx = 0; select_rank_idx < ALLOCATE_MAX; select_rank_idx = select_rank_idx + 1) begin
            age_group_onehot[select_rank_idx*ENTRIES +: ENTRIES] = {ENTRIES{1'b0}};
            // tm_opt iter 6: the entry of the rank-k arrival is free_pick[k] when rank k is taken (same
            // value as the OR over the source of rank k of its source_entry); one pass of select_source_idx adds it
            for (select_source_idx = 0; select_source_idx < SOURCES; select_source_idx = select_source_idx + 1)
                if ((select_source_idx == select_rank_idx) && rank_allocate[select_rank_idx])
                    age_group_onehot[select_rank_idx*ENTRIES +: ENTRIES] = age_group_onehot[select_rank_idx*ENTRIES +: ENTRIES] | free_pick[select_rank_idx*ENTRIES +: ENTRIES];
        end
    end

    // ---- the data every free entry loads (every cycle, no late enable: rule SS-6): the AND-OR of the sources selected for it ----
    reg  [REQ_WIDTH-1:0] load_packet [0:ENTRIES-1];                       // 8 x 148 bits
    reg  [PC_WIDTH-1:0]  load_pc [0:ENTRIES-1];                           // 8 x 64 bits
    reg  [ENTRIES-1:0]    load_line_store;                            // the loaded request is a vector store: put the place number in, 8 bits
    integer load_entry_idx;                                            // loop variable: entry
    integer load_source_idx;                                              // loop variable: source
    always @* begin
        for (load_entry_idx = 0; load_entry_idx < ENTRIES; load_entry_idx = load_entry_idx + 1) begin
            load_packet[load_entry_idx]     = {REQ_WIDTH{1'b0}};
            load_pc[load_entry_idx]         = {PC_WIDTH{1'b0}};
            load_line_store[load_entry_idx] = 1'b0;
            for (load_source_idx = 0; load_source_idx < SOURCES; load_source_idx = load_source_idx + 1) begin
                load_packet[load_entry_idx] = load_packet[load_entry_idx] | ({REQ_WIDTH{data_sel[load_entry_idx][load_source_idx]}} & source_packet[load_source_idx*REQ_WIDTH +: REQ_WIDTH]);
                load_pc[load_entry_idx]     = load_pc[load_entry_idx]     | ({PC_WIDTH{data_sel[load_entry_idx][load_source_idx]}}  & source_pc[load_source_idx*PC_WIDTH +: PC_WIDTH]);
                load_line_store[load_entry_idx] = load_line_store[load_entry_idx] | (data_sel[load_entry_idx][load_source_idx] & source_line_store[load_source_idx]);
            end
            // a vector store keeps its data place number in the data field (set at the bank door, as cache_v5 C-20)
            if (load_line_store[load_entry_idx])
                load_packet[load_entry_idx] = (load_packet[load_entry_idx] & ~VECTOR_SLOT_MASK) |
                                        ({{(REQ_WIDTH-VECTOR_SLOT_IDX_WIDTH){1'b0}}, vector_write_slot} << REQ_DATA_LSB);
        end
    end

    // ======================================================================
    // FRESH ISSUE: the lowest allocated pins arrival (rank 0) goes now when nothing is booked and its port has a credit
    // ======================================================================
    // The address lane of l1d_bank_s0 reads the set of the lowest REQUESTING port (the cheapest choice: 2 levels from the pins).
    // The fresh issue must use the same request, so it is the lowest requesting port AND that port is allocated (eligible, rank 0,
    // room). A lower port that requests but is not eligible (a vector store without a data place) blocks the fresh issue of this
    // cycle; the higher ports are still allocated and booked for the next cycle.
    wire [3:0] port_credit;                                         // per port credit flops, 4 bits
    reg  [LSU_PORTS-1:0] lowest_req;                             // the lowest requesting pins port, one-hot, 4 bits
    reg  [LSU_PORTS-1:0] lowest_port;                            // ... and it is allocated: the fresh candidate, one-hot, 4 bits
    reg                  lowest_credit;                          // its port has a credit
    reg                  lower_req_seen;                         // a lower port requests
    integer lowest_port_idx;                                             // loop variable: port
    assign port_credit = {credit_q_3, credit_q_2, credit_q_1, credit_q_0};
    always @* begin
        lowest_credit  = 1'b0;
        lower_req_seen = 1'b0;
        for (lowest_port_idx = 0; lowest_port_idx < LSU_PORTS; lowest_port_idx = lowest_port_idx + 1) begin
            // tm_opt iter 12: parallel first-one (no ripple through lower_req_seen): no lower port requests
            lowest_req[lowest_port_idx]  = source_valid[lowest_port_idx] & ~|(source_valid[LSU_PORTS-1:0] & ~({LSU_PORTS{1'b1}} << lowest_port_idx));
            lower_req_seen       = lower_req_seen | source_valid[lowest_port_idx];
            lowest_port[lowest_port_idx] = lowest_req[lowest_port_idx] & source_allocate[lowest_port_idx];
            lowest_credit        = lowest_credit | (lowest_port[lowest_port_idx] & port_credit[lowest_port_idx]);
        end
    end
    assign fresh_issue        = fresh_allowed & (|lowest_port) & lowest_credit;
    assign fresh_port_onehot  = lowest_port;
    assign fresh_entry_onehot = free_pick[0 +: ENTRIES];              // the rank-0 arrival takes the first free entry

    // ======================================================================
    // DEPENDENCIES AT ALLOCATION (rule T-2): older valid entries of the same set when one of the two writes, and the lower
    // arrivals of this cycle (they are older) under the same rule. 6-bit compares, about 6 levels, into flops.
    // ======================================================================
    wire [ENTRIES-1:0] freed_now;                                     // entries freed this cycle (declared below), 8 bits
    reg  [ENTRIES-1:0] new_dependency [0:SOURCES-1];                             // deps a source's entry gets, 5 x 8 bits
    reg           same_set_pair;                                 // scratch: two sources are on one set
    integer dependency_source_idx;                                              // loop variable: source
    integer dependency_entry_idx;                                            // loop variable: entry
    integer dependency_lower_idx;                                            // loop variable: a lower source
    // tm_opt iter 6 (new signals, user approved): the two parts of new_dependency kept apart for load_dependency
    // TIMING OPT (CB-2b, 2026-11-26): older_dependency WITHOUT ~freed_now (pins and flops only). Was: S2 decision -> freed_now -> older_dependency
    //   -> == 0 -> candidate_no_fresh -> arrival_pick -> arrival_booked_* -> book_line_q in one cycle (l1d_bank_s0; since CB-5 there is
    //   no book_line_q: the path ends in book_set_q and the narrow booking flops). The exact mask is applied LAST in
    //   load_dependency (dependency_q bit-identical) and new_dependency (same value). candidate_no_fresh reads the unmasked value: conservative.
    // Example: entry 3 (store, set 5) answers in S2 now; port 1 sends a load of set 5 beside a fresh port 0: older_dependency = 0000_1000 ->
    //   not booked now; dependency_q = 0 -> READY -> booked c+1, issued c+2 (was c+1; dependent case only).
    reg  [ENTRIES-1:0] older_dependency [0:SOURCES-1];                             // deps on older valid entries, S2 free NOT applied (CB-2b), 5 x 8 bits
    reg  [SOURCES-1:0] lower_pair [0:SOURCES-1];                           // lower_pair[s][l]: s waits for lower arrival l, 5 x 5 bits
    always @* begin
        for (dependency_source_idx = 0; dependency_source_idx < SOURCES; dependency_source_idx = dependency_source_idx + 1) begin
            for (dependency_entry_idx = 0; dependency_entry_idx < ENTRIES; dependency_entry_idx = dependency_entry_idx + 1)
                // iter 7: same value (distributive law): the pin bit source_write picks between two flop-only terms, so the OR with
                // write_q is no longer a separate level in front of the set compare
                older_dependency[dependency_source_idx][dependency_entry_idx] = (source_write[dependency_source_idx] ? valid_q[dependency_entry_idx]
                                                                : (valid_q[dependency_entry_idx] & write_q[dependency_entry_idx])) &
                                             // CB-2b: no ~freed_now here (applied last in load_dependency and new_dependency)
                                             (set_q[dependency_entry_idx] == source_set[dependency_source_idx*INDEX_WIDTH +: INDEX_WIDTH]);
            new_dependency[dependency_source_idx]   = older_dependency[dependency_source_idx] & ~freed_now;   // CB-2b: S2 free applied last (debug / testbench view, value unchanged)
            lower_pair[dependency_source_idx] = {SOURCES{1'b0}};
            for (dependency_lower_idx = 0; dependency_lower_idx < dependency_source_idx; dependency_lower_idx = dependency_lower_idx + 1) begin
                same_set_pair = source_allocate[dependency_lower_idx] &&
                                (source_set[dependency_lower_idx*INDEX_WIDTH +: INDEX_WIDTH] == source_set[dependency_source_idx*INDEX_WIDTH +: INDEX_WIDTH]) &&
                                (source_write[dependency_lower_idx] || source_write[dependency_source_idx]);
                // tm_opt iter 15 (F1): lower_pair from the pins (eligible lower source, not alloc): it
                // is only read for an allocated source s, and then every eligible lower source is
                // allocated too (lower rank, same room), so the value read is the same
                lower_pair[dependency_source_idx][dependency_lower_idx] = eligible[dependency_lower_idx] &&
                    (source_set[dependency_lower_idx*INDEX_WIDTH +: INDEX_WIDTH] == source_set[dependency_source_idx*INDEX_WIDTH +: INDEX_WIDTH]) &&
                    (source_write[dependency_lower_idx] || source_write[dependency_source_idx]);
                if (same_set_pair)
                    new_dependency[dependency_source_idx] = new_dependency[dependency_source_idx] | source_entry[dependency_lower_idx];
            end
        end
    end

    // ---- tm_opt iter 6 (new signals, user approved): the deps every entry loads, by rank ----
    // The rank-k arrival takes the entry free_pick[k]. Its deps are its old-entry deps plus the
    // entries free_pick[j] of the lower arrivals (rank j) it waits for. The per-rank parts come
    // from the pins only; the late free_pick enters in the last two AND-OR levels. Same value as
    // the last-wins select of new_dependency by alloc & source_entry that tracker_proc used before.
    reg  [ENTRIES-1:0] rank_older_dependency [0:ALLOCATE_MAX-1];                        // old-entry deps of the rank-k arrival, 4 x 8 bits
    reg  [ALLOCATE_MAX-1:0] rank_pair [0:ALLOCATE_MAX-1];                            // rank_pair[k][j]: rank-k arrival waits for rank j, 4 x 4 bits
    reg  [ENTRIES-1:0] load_dependency [0:ENTRIES-1];                            // deps entry e loads when allocated, 8 x 8 bits
    reg  [ENTRIES-1:0] load_dependency_older [0:ENTRIES-1];                      // CB-2b: old-entry part of load_dependency, before the S2 free mask, 8 x 8 bits
    reg  [ENTRIES-1:0] load_dependency_lower [0:ENTRIES-1];                      // CB-2b: lower-arrival part (free entries, never masked), 8 x 8 bits
    integer rank_dependency_idx;                                             // loop variable: rank of the arrival
    integer rank_dependency_source_idx;                                              // loop variable: source
    integer rank_dependency_lower_idx;                                            // loop variable: a lower source
    integer load_dependency_entry_idx;                                            // loop variable: entry
    integer load_dependency_rank_idx;                                             // loop variable: rank of the arrival
    integer load_dependency_lower_idx;                                            // loop variable: rank of a lower arrival
    always @* begin
        for (rank_dependency_idx = 0; rank_dependency_idx < ALLOCATE_MAX; rank_dependency_idx = rank_dependency_idx + 1) begin
            rank_older_dependency[rank_dependency_idx] = {ENTRIES{1'b0}};
            rank_pair[rank_dependency_idx]     = {ALLOCATE_MAX{1'b0}};
            for (rank_dependency_source_idx = 0; rank_dependency_source_idx < SOURCES; rank_dependency_source_idx = rank_dependency_source_idx + 1) begin
                if (rank_onehot[rank_dependency_source_idx][rank_dependency_idx])
                    rank_older_dependency[rank_dependency_idx] = rank_older_dependency[rank_dependency_idx] | older_dependency[rank_dependency_source_idx];
                // a waited-for lower arrival is allocated: rank_onehot gives its rank.
                // tm_opt iter 13: the loop runs on every pass (the rank test is in the
                // if), so rank_dependency_lower_idx is always assigned: no latch (Yosys warning, iter 6)
                for (rank_dependency_lower_idx = 0; rank_dependency_lower_idx < SOURCES; rank_dependency_lower_idx = rank_dependency_lower_idx + 1)
                    if (rank_onehot[rank_dependency_source_idx][rank_dependency_idx] && lower_pair[rank_dependency_source_idx][rank_dependency_lower_idx])
                        rank_pair[rank_dependency_idx] = rank_pair[rank_dependency_idx] | rank_onehot[rank_dependency_lower_idx];
            end
        end
        for (load_dependency_entry_idx = 0; load_dependency_entry_idx < ENTRIES; load_dependency_entry_idx = load_dependency_entry_idx + 1) begin
            load_dependency_older[load_dependency_entry_idx] = {ENTRIES{1'b0}};
            load_dependency_lower[load_dependency_entry_idx] = {ENTRIES{1'b0}};
            for (load_dependency_rank_idx = 0; load_dependency_rank_idx < ALLOCATE_MAX; load_dependency_rank_idx = load_dependency_rank_idx + 1) begin
                if (free_pick[load_dependency_rank_idx*ENTRIES + load_dependency_entry_idx])
                    load_dependency_older[load_dependency_entry_idx] = load_dependency_older[load_dependency_entry_idx] | rank_older_dependency[load_dependency_rank_idx];
                for (load_dependency_lower_idx = 0; load_dependency_lower_idx < ALLOCATE_MAX; load_dependency_lower_idx = load_dependency_lower_idx + 1)
                    if (free_pick[load_dependency_rank_idx*ENTRIES + load_dependency_entry_idx] && rank_pair[load_dependency_rank_idx][load_dependency_lower_idx])
                        load_dependency_lower[load_dependency_entry_idx] = load_dependency_lower[load_dependency_entry_idx] | free_pick[load_dependency_lower_idx*ENTRIES +: ENTRIES];
            end
            // CB-2b: the S2 free LAST, on the old-entry part only: OR_k (x_k & ~f) = (OR_k x_k) & ~f, so exactly the old load_dependency
            load_dependency[load_dependency_entry_idx] = (load_dependency_older[load_dependency_entry_idx] & ~freed_now) | load_dependency_lower[load_dependency_entry_idx];
        end
    end

    // ---- arrival booking candidate: the lowest allocated source without dependencies that is not the fresh one ----
    reg  [SOURCES-1:0] arrival_candidate;                                  // sources that may be booked, 5 bits
    reg  [SOURCES-1:0] arrival_pick;                                  // the lowest of them, one-hot, 5 bits
    reg           arrival_seen;                                  // a lower candidate was found
    integer arrival_source_idx;                                              // loop variable: source
    // tm_opt iter 15 (B1, B2; new signals, user approved):
    // B2 (CB-2b: older_dependency is unmasked, so older_dependency == 0 implies the masked test: conservative): new_dependency == 0 is the same as "no old dependency (older_dependency == 0) and no waited-for lower
    //   arrival that gets an entry". A waited-for lower arrival l (lower_pair) of an allocated s
    //   is allocated, and its entry is free_pick[rank of l]; that is nonzero exactly when the
    //   flop row free_pick[k] has a bit (event_picked, early). So the late 8-bit new_dependency compare and
    //   the source_entry select leave the booking path. Exact in every state (no invariant).
    // B1: carry-select on fresh_issue (late: alloc, credits): the candidates and the pick are
    //   built for fresh_issue = 0 and = 1 side by side, and fresh_issue selects at the end.
    reg  [ALLOCATE_MAX-1:0] pick_any;                                      // free_pick[k] has an entry, 4 bits
    reg  [SOURCES-1:0] pair_block;                                    // s waits for a lower arrival with an entry, 5 bits
    reg  [SOURCES-1:0] candidate_no_fresh;                                  // arrival_candidate when fresh_issue = 0, 5 bits
    reg  [SOURCES-1:0] candidate_fresh;                                    // arrival_candidate when fresh_issue = 1, 5 bits
    reg  [SOURCES-1:0] pick_no_fresh;                                  // arrival_pick when fresh_issue = 0, 5 bits
    reg  [SOURCES-1:0] pick_fresh;                                    // arrival_pick when fresh_issue = 1, 5 bits
    integer pick_any_rank_idx;                                             // loop variable: rank
    integer pair_lower_idx;                                            // loop variable: a lower source
    always @* begin
        for (pick_any_rank_idx = 0; pick_any_rank_idx < ALLOCATE_MAX; pick_any_rank_idx = pick_any_rank_idx + 1)
            pick_any[pick_any_rank_idx] = |free_pick[pick_any_rank_idx*ENTRIES +: ENTRIES];
        arrival_seen = 1'b0;
        for (arrival_source_idx = 0; arrival_source_idx < SOURCES; arrival_source_idx = arrival_source_idx + 1) begin
            pair_block[arrival_source_idx] = 1'b0;
            for (pair_lower_idx = 0; pair_lower_idx < SOURCES; pair_lower_idx = pair_lower_idx + 1)
                if (lower_pair[arrival_source_idx][pair_lower_idx])
                    pair_block[arrival_source_idx] = pair_block[arrival_source_idx] | (|(rank_onehot[pair_lower_idx] & pick_any));
            candidate_no_fresh[arrival_source_idx] = source_allocate[arrival_source_idx] && (older_dependency[arrival_source_idx] == {ENTRIES{1'b0}}) && !pair_block[arrival_source_idx];
            candidate_fresh[arrival_source_idx]   = candidate_no_fresh[arrival_source_idx] &&
                                   !((source_rank[arrival_source_idx] == {RANK_WIDTH{1'b0}}) && (arrival_source_idx < LSU_PORTS));
        end
        for (arrival_source_idx = 0; arrival_source_idx < SOURCES; arrival_source_idx = arrival_source_idx + 1) begin
            // parallel first-one (iter 12) for each case, then the late select
            pick_no_fresh[arrival_source_idx] = candidate_no_fresh[arrival_source_idx] && !(|(candidate_no_fresh & ~({SOURCES{1'b1}} << arrival_source_idx)));
            pick_fresh[arrival_source_idx]   = candidate_fresh[arrival_source_idx]   && !(|(candidate_fresh   & ~({SOURCES{1'b1}} << arrival_source_idx)));
            arrival_candidate[arrival_source_idx] = fresh_issue ? candidate_fresh[arrival_source_idx] : candidate_no_fresh[arrival_source_idx];
            arrival_pick[arrival_source_idx] = fresh_issue ? pick_fresh[arrival_source_idx] : pick_no_fresh[arrival_source_idx];
            arrival_seen         = arrival_seen || arrival_candidate[arrival_source_idx];
        end
    end
    reg  [ENTRIES-1:0]          book_entry;                             // its entry, 8 bits
    reg  [REQ_WIDTH-1:0]       book_packet;                            // its packet, 148 bits
    // tm_opt iter 15 (B1): the entry and packet of both picks, fresh_issue selects last
    reg  [ENTRIES-1:0]          book_entry_no_fresh;                     // entry when fresh_issue = 0, 8 bits
    reg  [ENTRIES-1:0]          book_entry_fresh;                       // entry when fresh_issue = 1, 8 bits
    reg  [REQ_WIDTH-1:0]       book_packet_no_fresh;                    // packet when fresh_issue = 0, 148 bits
    reg  [REQ_WIDTH-1:0]       book_packet_fresh;                      // packet when fresh_issue = 1, 148 bits
    integer book_select_source_idx;                                              // loop variable: source
    always @* begin
        book_entry_no_fresh  = {ENTRIES{1'b0}};
        book_entry_fresh    = {ENTRIES{1'b0}};
        book_packet_no_fresh = {REQ_WIDTH{1'b0}};
        book_packet_fresh   = {REQ_WIDTH{1'b0}};
        for (book_select_source_idx = 0; book_select_source_idx < SOURCES; book_select_source_idx = book_select_source_idx + 1) begin
            book_entry_no_fresh  = book_entry_no_fresh  | ({ENTRIES{pick_no_fresh[book_select_source_idx]}}    & source_entry[book_select_source_idx]);
            book_entry_fresh    = book_entry_fresh    | ({ENTRIES{pick_fresh[book_select_source_idx]}}      & source_entry[book_select_source_idx]);
            book_packet_no_fresh = book_packet_no_fresh | ({REQ_WIDTH{pick_no_fresh[book_select_source_idx]}} & source_packet[book_select_source_idx*REQ_WIDTH +: REQ_WIDTH]);
            book_packet_fresh   = book_packet_fresh   | ({REQ_WIDTH{pick_fresh[book_select_source_idx]}}   & source_packet[book_select_source_idx*REQ_WIDTH +: REQ_WIDTH]);
        end
        book_entry  = fresh_issue ? book_entry_fresh  : book_entry_no_fresh;
        book_packet = fresh_issue ? book_packet_fresh : book_packet_no_fresh;
    end
    // Vivado iter 1: |arrival_pick == |arrival_candidate (the pick is the lowest candidate), so the valid skips the first-one levels
    assign arrival_book_valid        = arrival_seen;
    assign arrival_book_entry_onehot = book_entry;
    assign arrival_book_set          = book_packet[REQ_SET_LSB +: INDEX_WIDTH];
    assign arrival_book_line         = book_packet[REQ_LINE_ADDR_LSB +: LINE_ADDR_WIDTH];
    assign arrival_book_port         = book_packet[REQ_PORT_LSB +: PORT_IDX_WIDTH];
    assign arrival_book_is_write     = book_packet[REQ_IS_WRITE_BIT];
    assign arrival_book_is_whole_line   = book_packet[REQ_WHOLE_LINE_BIT];
    assign arrival_book_is_amo       = book_packet[REQ_AMO_BIT] & book_packet[REQ_READ_MODIFY_WRITE_BIT];
    // tm_opt bank iter 3: equals credit_book_next[arrival_book_port] whenever arrival_book_valid = 1 (the pick is
    // one-hot and the port is that source's packet port); 0 when no source is picked (then l1d_book_select ignores it)
    assign arrival_book_credit_ok    = |(arrival_pick & source_credit_ok);

    // ---- Vivado iter 5: the booked arrival's fields, selected by the pick itself (zero unless booked) ----
    // arrival_pick is one-hot or zero, so book_now_arrival & field[pick] == OR_s (arrival_booked_source[s] & field[s]) with
    // arrival_booked_source[s] = arrival_pick[s] & credit[s] & allowed. The select of 5 AND terms replaces the credit OR,
    // the book_now_arrival gate and its select net (fanout 108) between the pick and the booking flops: two LUT levels less.
    wire [SOURCES-1:0] arrival_booked_source;                         // the picked source when it is booked now, one-hot or zero, 5 bits
    reg  [ENTRIES-1:0]    booked_entry_or;                            // AND-OR of the booked source's entry, 8 bits
    reg  [LINE_ADDR_WIDTH-1:0] booked_line_or;                       // ... its line address, 58 bits
    reg  [PORT_IDX_WIDTH-1:0] booked_port_or;                            // ... its port, 2 bits
    reg              booked_is_write_or;                         // ... its write bit
    reg              booked_is_amo_or;                           // ... its AMO bit (AMO and sequence bit)
    integer booked_source_idx;                                              // loop variable: source
    assign arrival_booked_source = arrival_pick & source_credit_ok & {SOURCES{arrival_book_allowed}};
    always @* begin
        booked_entry_or    = {ENTRIES{1'b0}};
        booked_line_or     = {LINE_ADDR_WIDTH{1'b0}};
        booked_port_or     = {PORT_IDX_WIDTH{1'b0}};
        booked_is_write_or = 1'b0;
        booked_is_amo_or   = 1'b0;
        for (booked_source_idx = 0; booked_source_idx < SOURCES; booked_source_idx = booked_source_idx + 1) begin
            booked_entry_or    = booked_entry_or    | ({ENTRIES{arrival_booked_source[booked_source_idx]}}        & source_entry[booked_source_idx]);
            booked_line_or     = booked_line_or     | ({LINE_ADDR_WIDTH{arrival_booked_source[booked_source_idx]}} & source_packet[booked_source_idx*REQ_WIDTH + REQ_LINE_ADDR_LSB +: LINE_ADDR_WIDTH]);
            booked_port_or     = booked_port_or     | ({PORT_IDX_WIDTH{arrival_booked_source[booked_source_idx]}}     & source_packet[booked_source_idx*REQ_WIDTH + REQ_PORT_LSB +: PORT_IDX_WIDTH]);
            booked_is_write_or = booked_is_write_or | (arrival_booked_source[booked_source_idx] & source_packet[booked_source_idx*REQ_WIDTH + REQ_IS_WRITE_BIT]);
            booked_is_amo_or   = booked_is_amo_or   | (arrival_booked_source[booked_source_idx] & source_packet[booked_source_idx*REQ_WIDTH + REQ_AMO_BIT] &
                                                       source_packet[booked_source_idx*REQ_WIDTH + REQ_READ_MODIFY_WRITE_BIT]);
        end
    end
    assign arrival_book_go              = |arrival_booked_source;
    assign arrival_booked_entry_onehot  = booked_entry_or;
    assign arrival_booked_line          = booked_line_or;
    assign arrival_booked_port          = booked_port_or;
    assign arrival_booked_is_write      = booked_is_write_or;
    assign arrival_booked_is_amo        = booked_is_amo_or;

    // ======================================================================
    // OLDEST READY ENTRY (for the booking): valid, READY, no dependency left; the age matrix picks the oldest
    // ======================================================================
    reg  [ENTRIES-1:0] ready_candidate;                                    // candidates, 8 bits
    integer ready_entry_idx;                                            // loop variable: entry
    always @* begin
        for (ready_entry_idx = 0; ready_entry_idx < ENTRIES; ready_entry_idx = ready_entry_idx + 1)
            ready_candidate[ready_entry_idx] = valid_q[ready_entry_idx] & state_q[ready_entry_idx][TRACKER_READY_BIT] & (dependency_q[ready_entry_idx] == {ENTRIES{1'b0}});
    end
    wire [ENTRIES*ENTRIES-1:0] older_than_flat;                            // unused here (the deps carry the order), 64 bits
    wire [SEAT_IDX_WIDTH-1:0] oldest_index_unused;                       // unused (one-hot is used), 3 bits
    l1d_age_matrix #(.ENTRIES(ENTRIES), .IDX_WIDTH(SEAT_IDX_WIDTH), .ONEHOT_ALLOCATE(1), .ONEHOT_ENCODE(1), .MULTI_ALLOCATE(1), .MULTI_GROUPS(ALLOCATE_MAX)) u_ready_age_matrix (
        .clk                   (clk),
        .rst                   (rst),
        .allocate_valid        (1'b0),
        .allocate_index        ({SEAT_IDX_WIDTH{1'b0}}),
        .allocate_onehot       ({ENTRIES{1'b0}}),
        .allocate_group_onehot (age_group_onehot),
        .candidate_mask        (ready_candidate),
        .older_than_flat       (older_than_flat),
        .oldest_onehot         (oldest_ready_onehot),
        .oldest_index          (oldest_index_unused),
        .any_candidate         (oldest_ready_valid)
    );
    reg  [REQ_WIDTH-1:0] oldest_ready_packet;                                  // the oldest ready entry's packet, 148 bits
    integer oldest_entry_idx;                                            // loop variable: entry
    always @* begin
        oldest_ready_packet = {REQ_WIDTH{1'b0}};
        for (oldest_entry_idx = 0; oldest_entry_idx < ENTRIES; oldest_entry_idx = oldest_entry_idx + 1)
            oldest_ready_packet = oldest_ready_packet | ({REQ_WIDTH{oldest_ready_onehot[oldest_entry_idx]}} & packet_q[oldest_entry_idx]);
    end
    assign oldest_ready_set        = oldest_ready_packet[REQ_SET_LSB +: INDEX_WIDTH];
    assign oldest_ready_line       = oldest_ready_packet[REQ_LINE_ADDR_LSB +: LINE_ADDR_WIDTH];
    assign oldest_ready_port       = oldest_ready_packet[REQ_PORT_LSB +: PORT_IDX_WIDTH];
    // iter 8 (E1): the credit of the oldest READY entry's port. Each entry's port credit is looked up from its flops (early);
    // the age one-hot picks it (one AND-OR level) instead of the 8:1 port select followed by the 4:1 credit select. Equal to
    // credit_book_next[oldest_ready_port] when an entry is ready and the age pick is one-hot (assumption A1 of the proof flow);
    // 0 when none is ready (l1d_book_select ignores it then).
    reg     oldest_credit_or;                                    // AND-OR of the per-entry credit by the age one-hot
    integer credit_entry_idx;                                            // loop variable: entry
    always @* begin
        oldest_credit_or = 1'b0;
        for (credit_entry_idx = 0; credit_entry_idx < ENTRIES; credit_entry_idx = credit_entry_idx + 1)
            oldest_credit_or = oldest_credit_or | (oldest_ready_onehot[credit_entry_idx] &
                               credit_book_next[packet_q[credit_entry_idx][REQ_PORT_LSB +: PORT_IDX_WIDTH]]);
    end
    assign oldest_ready_credit_ok  = oldest_credit_or;
    assign oldest_ready_is_write   = oldest_ready_packet[REQ_IS_WRITE_BIT];
    assign oldest_ready_is_whole_line = oldest_ready_packet[REQ_WHOLE_LINE_BIT];
    assign oldest_ready_is_amo     = oldest_ready_packet[REQ_AMO_BIT] & oldest_ready_packet[REQ_READ_MODIFY_WRITE_BIT];

    // ---- every entry's packet and PC, flat (l1d_bank_s0 picks the booked one with book_entry_onehot_q) ----
    genvar flat_entry_idx;                                               // loop variable: entry
    generate
        for (flat_entry_idx = 0; flat_entry_idx < ENTRIES; flat_entry_idx = flat_entry_idx + 1) begin : g_flat
            assign entry_packet_flat[flat_entry_idx*REQ_WIDTH +: REQ_WIDTH] = packet_q[flat_entry_idx];
            assign entry_pc_flat[flat_entry_idx*PC_WIDTH +: PC_WIDTH]       = pc_q[flat_entry_idx];
        end
    endgenerate

    // ======================================================================
    // STAGE S2 RESULTS: the entry of the CPU request in S2 is freed, sent back to READY, or put to WAIT
    // ======================================================================
    reg  [ENTRIES-1:0] s2_entry_onehot;                               // the entry in S2, one-hot (zero when none), 8 bits
    integer s2_decode_idx;                                              // loop variable: entry
    always @* begin
        for (s2_decode_idx = 0; s2_decode_idx < ENTRIES; s2_decode_idx = s2_decode_idx + 1)
            s2_entry_onehot[s2_decode_idx] = s2_cpu_valid && (s2_seat == s2_decode_idx[SEAT_IDX_WIDTH-1:0]);   // s2_decode_idx = 0 .. ENTRIES-1 = 0 .. 7 fits SEAT_IDX_WIDTH = 3 bits
    end
    wire s2_free_entry;                                          // the request is done: answered or handed to a miss unit
    wire s2_to_ready;                                            // ghost, or ECC scrub: READY again
    wire s2_to_wait;                                             // wait for a miss-unit event
    assign s2_free_entry = !s2_kill && (s2_answered || (s2_action_valid && (s2_action_code == ACTION_OWNED)));
    assign s2_to_ready   = s2_kill || (s2_action_valid && (s2_action_code == ACTION_WAIT_ECC_SCRUB));
    assign s2_to_wait    = !s2_kill && s2_action_valid && ((s2_action_code == ACTION_WAIT_MSHR) || (s2_action_code == ACTION_WAIT_ANY_MSHR) ||
                                                     (s2_action_code == ACTION_WAIT_VC)   || (s2_action_code == ACTION_WAIT_NC));
    assign freed_now = s2_entry_onehot & {ENTRIES{s2_free_entry}};
    // the wait masks of the request in S2 (same form as the lean S0 replay queue); a wake-up in this very cycle is not lost
    wire [MSHR_ENTRIES-1:0] wait_mshr_mask;                      // 8 bits
    wire [VC_SLOTS-1:0]     wait_vc_mask;                        // 8 bits
    wire                    wait_nc_bit;
    wire                    wake_up_now;                      // the event happens in this cycle: READY, not WAIT
    assign wait_mshr_mask = (s2_action_code == ACTION_WAIT_MSHR) ? ({{(MSHR_ENTRIES-1){1'b0}}, 1'b1} << s2_action_wait_id[MSHR_ID_WIDTH-1:0]) :
                            (s2_action_code == ACTION_WAIT_ANY_MSHR)  ? {MSHR_ENTRIES{1'b1}} : {MSHR_ENTRIES{1'b0}};
    assign wait_vc_mask   = (s2_action_code == ACTION_WAIT_VC) ? ({{(VC_SLOTS-1){1'b0}}, 1'b1} << s2_action_wait_id[VC_ID_WIDTH-1:0]) : {VC_SLOTS{1'b0}};
    assign wait_nc_bit    = (s2_action_code == ACTION_WAIT_NC);
    assign wake_up_now = (|(wait_mshr_mask & mshr_freed)) || (|(wait_vc_mask & vc_freed)) || (wait_nc_bit && nc_freed);

    assign s2_seat_trained = trained_q[s2_seat];
    assign s2_seat_pc      = pc_q[s2_seat];
    assign r_seat_dependency     = dependency_q[r_seat];

    // ======================================================================
    // THE CLOCKED PART: entries, states, dependencies, free count
    // ======================================================================
    reg  [RANK_WIDTH-1:0]    allocate_cnt;                              // entries allocated this cycle, 0..4, 3 bits
    integer allocate_cnt_source_idx;                                              // loop variable: source
    always @* begin
        allocate_cnt = {RANK_WIDTH{1'b0}};
        // tm_opt iter 3: the allocated sources are the first eligible ones, with ranks 0, 1, .. n-1 in source order, so
        // the count n is the rank of the last allocated source + 1 (RANK_WIDTH = 3 bits, +1 as bit logic): a mux chain, no
        // popcount adder
        for (allocate_cnt_source_idx = 0; allocate_cnt_source_idx < SOURCES; allocate_cnt_source_idx = allocate_cnt_source_idx + 1)
            // tm_opt iter 5: rank is a Johnson code; its binary rank + 1 (000 -> 1, 001 -> 2, 011 -> 3, 111 -> 4,
            // 110 -> 5) in three AND / OR bits
            allocate_cnt = source_allocate[allocate_cnt_source_idx] ? {source_rank[allocate_cnt_source_idx][2], ~source_rank[allocate_cnt_source_idx][2] & source_rank[allocate_cnt_source_idx][0],
                                         ~source_rank[allocate_cnt_source_idx][0] | (source_rank[allocate_cnt_source_idx][1] & ~source_rank[allocate_cnt_source_idx][2])} : allocate_cnt;
    end
    // tm_opt iter 12 (new signals, user approved): the next free count as one parallel select.
    // n (entries allocated now) comes as one-hot from the thermometer rank_allocate, not from the
    // 5-deep allocate_cnt chain; the S2 free bit is s2_cpu_valid & s2_free_entry & (s2_seat < ENTRIES),
    // which equals |freed_now without the OR tree after the decode. The values free count + 1 - n
    // and free count - n come from the flop alone (early); the late bits only select.
    reg  [TRACKER_FREE_CNT_WIDTH-1:0] free_count_pick;                        // the next free count, 4 bits
    reg                  s2_frees;                               // S2 frees an entry (= |freed_now)
    integer pick_allocate_cnt_idx;                                            // loop variable: n
    // tm_opt iter 13 (new signals, user approved): the next thermometer of the free count, built
    // like free_count_pick: both candidate counts (modulo 16, as the flop keeps them) and their
    // thermometers come from the flop alone (early); s2_frees and n only select, last
    reg  [TRACKER_FREE_CNT_WIDTH-1:0] count_plus;                             // free_count_q + 1 - n, 4 bits
    reg  [TRACKER_FREE_CNT_WIDTH-1:0] count_minus;                            // free_count_q - n, 4 bits
    // Superlint ASG_AR_OVFL fix (also the Verilator WIDTH fix W25): n and the +1 as sized values, so no 32-bit integer enters
    // the count arithmetic and the modulo-16 wrap the flop keeps is written out (fc = 15: 15 + 1 = 16 -> low 4 bits 0, as before)
    reg  [TRACKER_FREE_CNT_WIDTH-1:0] pick_allocate_cnt_value;                // n of this loop pass, 0 .. ALLOCATE_MAX (4), TRACKER_FREE_CNT_WIDTH = 4 bits
    reg  [TRACKER_FREE_CNT_WIDTH:0]   free_count_plus_one;                    // free_count_q + 1 without wrap, 0 .. 16, TRACKER_FREE_CNT_WIDTH+1 = 5 bits
    reg  [ENTRIES:0]          free_room_next;                         // thermometer of free_count_next, 9 bits
    // tm_opt iter 14 (new signals, user approved): the next thermometer WITHOUT adders. Bit i of
    // thermometer(fc - n) is (i + n < fc), i.e. bit i + n of thermometer(fc): a shift by the
    // constant n is wiring. In iter 13 the 4-bit +1-n / -n adders (HA / XOR carry chain, 191 ps)
    // sat in front of the shift. Only the wrap cases (modulo 16, as the flop counts) need a fix,
    // from early bits of room_now. Exact for the bits 0 .. ALLOCATE_MAX that rank_in_room reads, in every
    // state (the upper bits are never read).
    reg  [ENTRIES:0]          room_now;                               // thermometer of free_count_q, 9 bits
    reg  [ENTRIES:0]          room_plus;                              // thermometer of free_count_q + 1 - n, 9 bits
    reg  [ENTRIES:0]          room_minus;                             // thermometer of free_count_q - n, 9 bits
    always @* begin
        s2_frees        = s2_cpu_valid && s2_free_entry && ({1'b0, s2_seat} < ENTRIES);   // s2_seat zero-extended to SEAT_IDX_WIDTH+1 = 4 bits, the bits of ENTRIES = 8
        free_count_pick = {TRACKER_FREE_CNT_WIDTH{1'b0}};
        free_room_next  = {(ENTRIES+1){1'b0}};
        room_now        = ~({(ENTRIES+1){1'b1}} << free_count_q);   // decode of the flop, early
        free_count_plus_one = {1'b0, free_count_q} + {{TRACKER_FREE_CNT_WIDTH{1'b0}}, 1'b1};   // TRACKER_FREE_CNT_WIDTH+1 = 5 bits, at most 16: no carry out
        for (pick_allocate_cnt_idx = 0; pick_allocate_cnt_idx <= ALLOCATE_MAX; pick_allocate_cnt_idx = pick_allocate_cnt_idx + 1) begin
            pick_allocate_cnt_value = pick_allocate_cnt_idx[TRACKER_FREE_CNT_WIDTH-1:0];                 // n <= ALLOCATE_MAX = 4 < 16: exact, TRACKER_FREE_CNT_WIDTH = 4 bits
            count_plus  = free_count_plus_one[TRACKER_FREE_CNT_WIDTH-1:0] - pick_allocate_cnt_value;   // (fc + 1 - n) mod 16, TRACKER_FREE_CNT_WIDTH = 4 bits
            count_minus = free_count_q - pick_allocate_cnt_value;                                    // (fc - n) mod 16, same value, TRACKER_FREE_CNT_WIDTH = 4 bits
            // fc - n: below 0 (fc < n) wraps to 16 - .. >= 12: all ones; else shift right by n
            if ((pick_allocate_cnt_idx > 0) && !room_now[(pick_allocate_cnt_idx > 0) ? pick_allocate_cnt_idx - 1 : 0])
                room_minus = {(ENTRIES+1){1'b1}};
            else
                room_minus = room_now >> pick_allocate_cnt_idx;
            // fc + 1 - n: n = 0 is (room << 1) | 1, except fc = 15 + 1 wraps to 0; n >= 2 with
            // fc + 1 < n wraps to >= 13: all ones; else shift right by n - 1
            if (pick_allocate_cnt_idx == 0)
                room_plus = (free_count_q == {TRACKER_FREE_CNT_WIDTH{1'b1}}) ? {(ENTRIES+1){1'b0}} :
                            ((room_now << 1) | {{ENTRIES{1'b0}}, 1'b1});
            else if ((pick_allocate_cnt_idx > 1) && !room_now[(pick_allocate_cnt_idx > 1) ? pick_allocate_cnt_idx - 2 : 0])
                room_plus = {(ENTRIES+1){1'b1}};
            else
                room_plus = room_now >> ((pick_allocate_cnt_idx > 0) ? pick_allocate_cnt_idx - 1 : 0);
            if (((pick_allocate_cnt_idx == 0)  || rank_allocate[(pick_allocate_cnt_idx > 0) ? pick_allocate_cnt_idx - 1 : 0]) &&
                ((pick_allocate_cnt_idx == ALLOCATE_MAX) || !rank_allocate[(pick_allocate_cnt_idx < ALLOCATE_MAX) ? pick_allocate_cnt_idx : 0])) begin
                free_count_pick = free_count_pick | (s2_frees ? count_plus : count_minus);
                free_room_next  = free_room_next | (s2_frees ? room_plus : room_minus);
            end
        end
    end
    // the registered thermometer; at reset free_count_q = ENTRIES, so bits 0 .. ENTRIES-1 are set
    always @(posedge clk) begin : free_room_proc
        if (rst) begin
            free_room_q     <= ~({(ENTRIES+1){1'b1}} << ENTRIES_COUNT);
            free_room_copy_q <= ~({(ENTRIES+1){1'b1}} << ENTRIES_COUNT);
        end else begin
            free_room_q     <= free_room_next;
            free_room_copy_q <= free_room_next;
        end
    end
    wire [TRACKER_FREE_CNT_WIDTH-1:0] free_count_next;                        // 4 bits
    // tm_opt iter 3: the late allocate_cnt (0..7, RANK_WIDTH = 3 bits) only selects one of the 8 values free count + freed - k,
    // which are built early from the flop and the S2 pins (same modulo-16 values as the subtract it replaces)
    // tm_opt iter 12: the parallel select above (same values for every n = 0 .. ALLOCATE_MAX that can occur;
    // allocate_cnt stays for the debug text only)
    assign free_count_next = free_count_pick;

    // ======================================================================
    // tm_opt iter 11 (new signals and register, user approved): THE FREE PICK OF THE NEXT CYCLE
    // ======================================================================
    // Next free set = (free entries without the n allocated now) + the entry S2 frees (at most one).
    // The n allocated entries are the n lowest free ones (iter 6: rank k takes free_pick[k]), so
    // the k-th entry of the next set is, with c = free entries left below the freed entry f:
    //   f itself                 when f exists and c == k
    //   the (k-1+n)-th free now  when f exists and c <  k
    //   the (k+n)-th free now    otherwise
    // "k-th free now" for k = 0 .. 2*ALLOCATE_MAX-1 comes from free_below_at_least, a thermometer count of the free
    // entries below each entry (AND / OR only, no adder cells): free_below_at_least[e][j] = at least j.
    // c = max(free entries below f - n, 0), as the n allocated ones are the n LOWEST free entries,
    // so c >= m (m >= 1) is free_below_at_least of f at m + n.
    // Example (ENTRIES = 8): free = {1, 3, 4, 6}, n = 2 (entries 1, 3 allocated), S2 frees entry 2:
    //   cnt below 2 = 1 (entry 1), c = max(1 - 2, 0) = 0, so pick 0 = entry 2, pick 1 = 4th free
    //   (k-1+n = 2: entry 4), pick 2 = entry 6, pick 3 = none: next free set {2, 4, 6}. Right.
    localparam AT_LEAST_WIDTH = 2 * ALLOCATE_MAX + 1;                                // thermometer width, 0 .. 2*ALLOCATE_MAX, 9 bits
    reg  [AT_LEAST_WIDTH-1:0]  free_below_at_least [0:ENTRIES-1];                           // free entries below e, at least j, 8 x 9 bits
    reg  [2*ALLOCATE_MAX*ENTRIES-1:0] free_rank;                                // one-hot k-th free entry now, k < 2*ALLOCATE_MAX, 8 x 8 bits
    // TIMING OPT (CB-2c, 2026-11-26): carry-select on s2_free_entry. WHICH entry S2 would free is known from flops; only WHETHER is
    //   late. Both picks are built early, s2_free_entry selects last (was about 8 levels after the S2 decision). Exact (Shannon expansion).
    // Example: free = {1,3,4,6}, n = 2, S2 entry 2: if_freed = {2,4,6,-}, if_kept = {4,6,-,-}; S2 answers -> {2,4,6,-}.
    reg  [ENTRIES-1:0]    s2_freeable_onehot;                         // CB-2c: the valid entry in S2 (freed IF S2 decides so), 8 bits
    reg  [AT_LEAST_WIDTH-1:0]  s2_freeable_at_least;                             // CB-2c: its free_below_at_least (0 when none), flops only, 9 bits
    reg              s2_freeable_any;                            // CB-2c: such an entry exists
    reg  [ALLOCATE_MAX*ENTRIES-1:0] free_pick_if_freed;                         // CB-2c: free_pick_next if S2 frees it, 4 x 8 bits
    reg  [ALLOCATE_MAX*ENTRIES-1:0] free_pick_if_kept;                          // CB-2c: free_pick_next if not, 4 x 8 bits
    reg  [ALLOCATE_MAX:0]      allocate_cnt_onehot;                             // n allocated this cycle as one-hot, 0 .. ALLOCATE_MAX, 5 bits
    reg  [ALLOCATE_MAX*ENTRIES-1:0] free_pick_next;                             // the pick of the next free set, 4 x 8 bits
    integer at_least_entry_idx;                                            // loop variable: entry
    integer free_rank_idx;                                             // loop variable: rank k of the free entry
    integer next_pick_rank_idx;                                             // loop variable: rank k of the next pick
    integer next_allocate_cnt_idx;                                            // loop variable: n, entries allocated now

    // ---- tm_opt iter 14 (new signals, user approved): the free counts as a PARALLEL prefix ----
    // Kogge-Stone prefix count: step s adds, to every entry, the count of the entry 2^(s-1) below,
    // so after PREFIX_STEPS = log2(ENTRIES) steps entry e holds the count of entries 0 .. e (inclusive).
    // A step is one thermometer merge, c[j] = OR over i of a[i] & b[j-i] (2 gate levels), so the
    // count takes 3 merges for ENTRIES = 8 instead of the 7-step ripple over the lower entries (166 ps in iter 12).
    // Bits above AT_LEAST_WIDTH-1 are dropped: "at least j" saturates, which keeps every bit below exact.
    // Yosys COMB-LOOP fix (2026-12-02, REPORTS_ANALYSIS_v7.md fix 2): the steps were one array, written and read in the
    // same always block (x[b] = x[b] | ...), which after flattening is one net feeding itself. Now every step and entry is
    // its own slice of a flat wire, driven by one continuous assign from the slices of the step before: same 3-merge,
    // 2-gate-level network, same values, no loop at bit level.
    localparam PREFIX_STEPS = $clog2(ENTRIES);                               // prefix steps, 3
    // one thermometer merge (the sum of two counts as "at least j" vectors): merged[j] = OR over i <= j of
    // operand_a[i] & operand_b[j-i]; a function automatic (no static arguments shared between the callers)
    function automatic [AT_LEAST_WIDTH-1:0] thermometer_merge;                // merged count, AT_LEAST_WIDTH = 9 bits
        input [AT_LEAST_WIDTH-1:0] operand_a;                               // count of the entry itself (step before), AT_LEAST_WIDTH = 9 bits
        input [AT_LEAST_WIDTH-1:0] operand_b;                               // count of the entry 2^(step-1) below (step before), AT_LEAST_WIDTH = 9 bits
        integer bit_idx;                                                    // loop variable: thermometer bit j of the sum
        integer part_idx;                                                   // loop variable: bit i taken from operand_a
        begin
            thermometer_merge = {AT_LEAST_WIDTH{1'b0}};
            for (bit_idx = 0; bit_idx < AT_LEAST_WIDTH; bit_idx = bit_idx + 1)
                for (part_idx = 0; part_idx <= bit_idx; part_idx = part_idx + 1)
                    thermometer_merge[bit_idx] = thermometer_merge[bit_idx] |
                        (operand_a[part_idx] & operand_b[bit_idx-part_idx]);
        end
    endfunction
    // thermometer per step and entry: slice (step*ENTRIES + entry)*AT_LEAST_WIDTH
    wire [(PREFIX_STEPS+1)*ENTRIES*AT_LEAST_WIDTH-1:0] prefix_at_least_flat;   // (PREFIX_STEPS+1)*ENTRIES*AT_LEAST_WIDTH = 4 x 8 x 9 = 288 bits
    genvar prefix_step;                                                     // loop variable: step 1 .. PREFIX_STEPS = 1 .. 3
    genvar prefix_entry;                                                    // loop variable: entry
    generate
        // step 0: each entry alone (bit 0 = at least 0 = 1, bit 1 = the entry is free)
        for (prefix_entry = 0; prefix_entry < ENTRIES; prefix_entry = prefix_entry + 1) begin : g_prefix_step0
            assign prefix_at_least_flat[prefix_entry*AT_LEAST_WIDTH +: AT_LEAST_WIDTH] =
                {{(AT_LEAST_WIDTH-2){1'b0}}, !valid_copy_q[prefix_entry], 1'b1};     // AT_LEAST_WIDTH = 9 bits
        end
        // steps 1 .. PREFIX_STEPS: merge with the entry 2^(step-1) below, where there is one
        for (prefix_step = 1; prefix_step <= PREFIX_STEPS; prefix_step = prefix_step + 1) begin : g_prefix_step
            for (prefix_entry = 0; prefix_entry < ENTRIES; prefix_entry = prefix_entry + 1) begin : g_entry
                // below the first 2^(step-1) entries there is nothing to add: the other operand is the count 0
                // (only bit 0 set, the same as the old (j == i) term); the index of the unused arm is held at 0 there
                assign prefix_at_least_flat[(prefix_step*ENTRIES + prefix_entry)*AT_LEAST_WIDTH +: AT_LEAST_WIDTH] =
                    thermometer_merge(
                        prefix_at_least_flat[((prefix_step-1)*ENTRIES + prefix_entry)*AT_LEAST_WIDTH +: AT_LEAST_WIDTH],
                        (prefix_entry >= (1 << (prefix_step-1)))
                            ? prefix_at_least_flat[((prefix_step-1)*ENTRIES +
                                  ((prefix_entry >= (1 << (prefix_step-1))) ? prefix_entry - (1 << (prefix_step-1)) : 0))*AT_LEAST_WIDTH +: AT_LEAST_WIDTH]
                            : {{(AT_LEAST_WIDTH-1){1'b0}}, 1'b1});                 // AT_LEAST_WIDTH = 9 bits
            end
        end
    endgenerate

    always @* begin
        // thermometer counts and the k-th free entry now (from the valid flops only)
        for (at_least_entry_idx = 0; at_least_entry_idx < ENTRIES; at_least_entry_idx = at_least_entry_idx + 1) begin
            // tm_opt iter 14: free entries below e = the inclusive prefix of entry e-1 (parallel, above)
            free_below_at_least[at_least_entry_idx] = (at_least_entry_idx == 0) ? {{(AT_LEAST_WIDTH-1){1'b0}}, 1'b1} :
                                prefix_at_least_flat[(PREFIX_STEPS*ENTRIES + ((at_least_entry_idx > 0) ? at_least_entry_idx - 1 : 0))*AT_LEAST_WIDTH +: AT_LEAST_WIDTH];   // AT_LEAST_WIDTH = 9 bits
            for (free_rank_idx = 0; free_rank_idx < 2 * ALLOCATE_MAX; free_rank_idx = free_rank_idx + 1)
                free_rank[free_rank_idx*ENTRIES + at_least_entry_idx] = !valid_copy_q[at_least_entry_idx] && free_below_at_least[at_least_entry_idx][free_rank_idx] &&
                                                   !free_below_at_least[at_least_entry_idx][free_rank_idx+1];
        end
        // the entry S2 frees IF it decides so (CB-2c: from flops only, s2_entry_onehot is the seat decode): its thermometer count.
        // Only a VALID entry is really freed (tracker_proc clears valid_q only when it is set), so it is masked with valid_q:
        // an S2 free of an already free entry changes nothing, as in tracker_proc
        s2_freeable_onehot = s2_entry_onehot & valid_q;
        s2_freeable_any    = |s2_freeable_onehot;
        s2_freeable_at_least     = {AT_LEAST_WIDTH{1'b0}};
        for (at_least_entry_idx = 0; at_least_entry_idx < ENTRIES; at_least_entry_idx = at_least_entry_idx + 1)
            if (s2_freeable_onehot[at_least_entry_idx])
                s2_freeable_at_least = s2_freeable_at_least | free_below_at_least[at_least_entry_idx];
        // n as one-hot from the thermometer rank_allocate (rank k taken <=> n > k)
        for (next_allocate_cnt_idx = 0; next_allocate_cnt_idx <= ALLOCATE_MAX; next_allocate_cnt_idx = next_allocate_cnt_idx + 1)
            allocate_cnt_onehot[next_allocate_cnt_idx] = ((next_allocate_cnt_idx == 0) || rank_allocate[(next_allocate_cnt_idx > 0) ? next_allocate_cnt_idx - 1 : 0]) &&
                                       ((next_allocate_cnt_idx == ALLOCATE_MAX) || !rank_allocate[(next_allocate_cnt_idx < ALLOCATE_MAX) ? next_allocate_cnt_idx : 0]);
        // the pick of the next free set, one AND-OR over n, built twice (CB-2c): if S2 frees its entry, and if it does not;
        // s2_free_entry (the late S2 decision) picks between the two last
        free_pick_if_freed = {ALLOCATE_MAX*ENTRIES{1'b0}};
        free_pick_if_kept  = {ALLOCATE_MAX*ENTRIES{1'b0}};
        for (next_pick_rank_idx = 0; next_pick_rank_idx < ALLOCATE_MAX; next_pick_rank_idx = next_pick_rank_idx + 1)
            for (next_allocate_cnt_idx = 0; next_allocate_cnt_idx <= ALLOCATE_MAX; next_allocate_cnt_idx = next_allocate_cnt_idx + 1)
                if (allocate_cnt_onehot[next_allocate_cnt_idx]) begin
                    // S2 frees its entry: the three cases of the iter 11 comment
                    if (s2_freeable_any && ((next_pick_rank_idx == 0) || s2_freeable_at_least[next_pick_rank_idx+next_allocate_cnt_idx]) && !s2_freeable_at_least[next_pick_rank_idx+next_allocate_cnt_idx+1])
                        // c == k: the freed entry
                        free_pick_if_freed[next_pick_rank_idx*ENTRIES +: ENTRIES] = free_pick_if_freed[next_pick_rank_idx*ENTRIES +: ENTRIES] | s2_freeable_onehot;
                    else if (s2_freeable_any && (next_pick_rank_idx > 0) && !s2_freeable_at_least[next_pick_rank_idx+next_allocate_cnt_idx])
                        // c < k: the freed entry lies below, the pick moves down one rank
                        // (the index is held at next_allocate_cnt_idx for k = 0, where this branch is never taken)
                        free_pick_if_freed[next_pick_rank_idx*ENTRIES +: ENTRIES] = free_pick_if_freed[next_pick_rank_idx*ENTRIES +: ENTRIES] |
                            free_rank[(((next_pick_rank_idx > 0) ? next_pick_rank_idx - 1 : 0) + next_allocate_cnt_idx)*ENTRIES +: ENTRIES];
                    else if (next_pick_rank_idx + next_allocate_cnt_idx < 2 * ALLOCATE_MAX)
                        free_pick_if_freed[next_pick_rank_idx*ENTRIES +: ENTRIES] = free_pick_if_freed[next_pick_rank_idx*ENTRIES +: ENTRIES] |
                            free_rank[(next_pick_rank_idx+next_allocate_cnt_idx)*ENTRIES +: ENTRIES];
                    // S2 keeps it (nothing freed): only the third case
                    if (next_pick_rank_idx + next_allocate_cnt_idx < 2 * ALLOCATE_MAX)
                        free_pick_if_kept[next_pick_rank_idx*ENTRIES +: ENTRIES] = free_pick_if_kept[next_pick_rank_idx*ENTRIES +: ENTRIES] |
                            free_rank[(next_pick_rank_idx+next_allocate_cnt_idx)*ENTRIES +: ENTRIES];
                end
        free_pick_next = s2_free_entry ? free_pick_if_freed : free_pick_if_kept;   // the late S2 decision, last 2:1
    end
    // the registered pick; at reset no entry is valid, so pick k is entry k
    integer reset_pick_rank_idx;                                             // loop variable: rank k
    always @(posedge clk) begin : free_pick_proc
        if (rst) begin
            for (reset_pick_rank_idx = 0; reset_pick_rank_idx < ALLOCATE_MAX; reset_pick_rank_idx = reset_pick_rank_idx + 1)
                free_pick_q[reset_pick_rank_idx*ENTRIES +: ENTRIES] <= {{(ENTRIES-1){1'b0}}, 1'b1} << reset_pick_rank_idx;
        end else begin
            free_pick_q <= free_pick_next;
        end
    end

    integer update_entry_idx;                                                 // loop variable: entry
    always @(posedge clk) begin : tracker_proc
        if (rst) begin
            valid_q      <= {ENTRIES{1'b0}};
            valid_copy_q  <= {ENTRIES{1'b0}};                          // tm_opt iter 16: the copy, same value
            write_q      <= {ENTRIES{1'b0}};
            wait_nc_q    <= {ENTRIES{1'b0}};
            trained_q    <= {ENTRIES{1'b0}};
            free_count_q <= ENTRIES_COUNT;
            for (update_entry_idx = 0; update_entry_idx < ENTRIES; update_entry_idx = update_entry_idx + 1) begin
                state_q[update_entry_idx]     <= {TRACKER_STATE_WIDTH{1'b0}};
                dependency_q[update_entry_idx]      <= {ENTRIES{1'b0}};
                wait_mshr_q[update_entry_idx] <= {MSHR_ENTRIES{1'b0}};
                wait_vc_q[update_entry_idx]   <= {VC_SLOTS{1'b0}};
            end
        end else begin
            free_count_q <= free_count_next;
            // tm_opt iter 16 retry: the copy follows valid_q every cycle (the alloc / free writes below override it), so it
            // equals valid_q one cycle after any state; this makes the equivalence induction close
            valid_copy_q  <= valid_q;
            for (update_entry_idx = 0; update_entry_idx < ENTRIES; update_entry_idx = update_entry_idx + 1) begin
                // wide data of a FREE entry loads every cycle (no late enable); valid / state / deps use the late enables
                if (!valid_q[update_entry_idx]) begin
                    packet_q[update_entry_idx] <= load_packet[update_entry_idx];
                    pc_q[update_entry_idx]     <= load_pc[update_entry_idx];
                    set_q[update_entry_idx]    <= load_packet[update_entry_idx][REQ_SET_LSB +: INDEX_WIDTH];
                    write_q[update_entry_idx]  <= load_packet[update_entry_idx][REQ_IS_WRITE_BIT];
                end
                if (allocate_en[update_entry_idx]) begin
                    valid_q[update_entry_idx]     <= 1'b1;
                    valid_copy_q[update_entry_idx] <= 1'b1;
                    trained_q[update_entry_idx]   <= 1'b0;
                    wait_nc_q[update_entry_idx]   <= 1'b0;
                    wait_mshr_q[update_entry_idx] <= {MSHR_ENTRIES{1'b0}};
                    wait_vc_q[update_entry_idx]   <= {VC_SLOTS{1'b0}};
                    state_q[update_entry_idx]     <= {TRACKER_STATE_WIDTH{1'b0}};
                    if (fresh_issue && fresh_entry_onehot[update_entry_idx])
                        state_q[update_entry_idx][TRACKER_IN_FLIGHT_BIT]   <= 1'b1;      // served on trust: the R check follows
                    else if (book_entry_onehot[update_entry_idx])
                        state_q[update_entry_idx][TRACKER_BOOKED_BIT] <= 1'b1;      // an arrival booked in its arrival cycle (issues next cycle)
                    else
                        state_q[update_entry_idx][TRACKER_READY_BIT]  <= 1'b1;
                    // the deps of this source (the source whose entry this is)
                    // tm_opt iter 6: one AND-OR by rank (load_dependency), not the 5-deep select
                    dependency_q[update_entry_idx] <= load_dependency[update_entry_idx];
                end else if (valid_q[update_entry_idx]) begin
                    dependency_q[update_entry_idx] <= dependency_q[update_entry_idx] & ~freed_now;     // an older entry left: the dependency on it ends
                    if (s2_entry_onehot[update_entry_idx]) begin
                        if (s2_free_entry) begin
                            valid_q[update_entry_idx] <= 1'b0;
                            valid_copy_q[update_entry_idx] <= 1'b0;
                            state_q[update_entry_idx] <= {TRACKER_STATE_WIDTH{1'b0}};
                        end else if (s2_to_ready) begin
                            state_q[update_entry_idx] <= {TRACKER_STATE_WIDTH{1'b0}};
                            state_q[update_entry_idx][TRACKER_READY_BIT] <= 1'b1;
                        end else if (s2_to_wait) begin
                            state_q[update_entry_idx] <= {TRACKER_STATE_WIDTH{1'b0}};
                            if (wake_up_now) state_q[update_entry_idx][TRACKER_READY_BIT] <= 1'b1;
                            else                state_q[update_entry_idx][TRACKER_WAIT_BIT]  <= 1'b1;
                            wait_mshr_q[update_entry_idx] <= wait_mshr_mask;
                            wait_vc_q[update_entry_idx]   <= wait_vc_mask;
                            wait_nc_q[update_entry_idx]   <= wait_nc_bit;
                        end
                        if (s2_train_sent) trained_q[update_entry_idx] <= 1'b1;
                    end else begin
                        // wake-up of a waiting entry
                        if (state_q[update_entry_idx][TRACKER_WAIT_BIT] &&
                            ((|(wait_mshr_q[update_entry_idx] & mshr_freed)) || (|(wait_vc_q[update_entry_idx] & vc_freed)) || (wait_nc_q[update_entry_idx] && nc_freed))) begin
                            state_q[update_entry_idx] <= {TRACKER_STATE_WIDTH{1'b0}};
                            state_q[update_entry_idx][TRACKER_READY_BIT] <= 1'b1;
                        end
                        // booked (late in c-1): READY -> BOOKED; issued (c): BOOKED -> INFL
                        if (book_ready_onehot[update_entry_idx] && state_q[update_entry_idx][TRACKER_READY_BIT]) begin  // Vivado iter 1: early leg (in-use entry)
                            state_q[update_entry_idx] <= {TRACKER_STATE_WIDTH{1'b0}};
                            state_q[update_entry_idx][TRACKER_BOOKED_BIT] <= 1'b1;
                        end
                        if (issue_entry_onehot[update_entry_idx]) begin
                            state_q[update_entry_idx] <= {TRACKER_STATE_WIDTH{1'b0}};
                            state_q[update_entry_idx][TRACKER_IN_FLIGHT_BIT] <= 1'b1;
                        end
                    end
                end
            end
        end
    end // always tracker_proc

    assign entry_valid = valid_q;
    assign tracker_empty = ~|valid_q;

    // ======================================================================
    // SIMULATION CHECKS (always on): the assumptions of the header and the invariants of the allocation
    // ======================================================================

endmodule

`default_nettype wire
`endif // L1D_REQ_TRACKER_V
