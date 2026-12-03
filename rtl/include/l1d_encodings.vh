// ============================================================================
// l1d_encodings.vh  -  named constants shared by all cache_v2 modules
// ============================================================================
// IN SIMPLE WORDS
//   Hardware only sees numbers. This file gives the numbers names, so the code can
//   say  STATE_MODIFIED  instead of  2'd3  and  SEAT_WAIT_MSHR  instead of  3'd3. Every family of
//   constants below is one "code book": request direction, access size, line state
//   (MESI), seat state, victim-cache slot state, what Stage 2 decides, and so on.
//
// HOW TO USE IT
//   `include it INSIDE a module body (like l1d_fields.vh). It only declares
//   localparams, so it creates no hardware, and it has no include guard on purpose.
//
// QUESTIONS FROM EARLIER SESSIONS ANSWERED BELOW
//   - what are WMSHR / WANY / WVC / WNC?          (seat states, then "what Stage 2 decides")
//   - what are VALID / MOVING / WBPEND?           (victim cache slot states)
//   - what is a "token"?                          (refill / flush-clean token, kind of operation)
// ============================================================================
// Request direction and access size: the same codes as the CPU pins cpu_request_is_write and cpu_request_size.
localparam OPERATION_READ  = 1'b0;
localparam OPERATION_WRITE = 1'b1;

// Access size (mem_size_cpu)
localparam [1:0] ACCESS_SIZE_8  = 2'd0;
localparam [1:0] ACCESS_SIZE_16 = 2'd1;
localparam [1:0] ACCESS_SIZE_32 = 2'd2;
localparam [1:0] ACCESS_SIZE_64 = 2'd3;

// Master id (master_id_from_cpu)
localparam [1:0] MASTER_ID_LSU = 2'd0;
localparam [1:0] MASTER_ID_MMU = 2'd1;

// Line state, full MESI (v2). CHI names: M = UD, E = UC, S = SC, I.
//   S is always clean: a snoop read takes the data of an M line and leaves S.
// The four MESI states of a cache line. Every line is in exactly one of them:
//   I  Invalid    the way holds no line
//   S  Shared     a clean copy; other caches may also have it (it cannot be written without an upgrade)
//   E  Exclusive  a clean copy that only this cache has (a store turns it into M with no bus traffic)
//   M  Modified   a dirty copy that only this cache has (memory is stale; it must be written back)
localparam [1:0] STATE_INVALID = 2'd0;
localparam [1:0] STATE_SHARED = 2'd1;
localparam [1:0] STATE_EXCLUSIVE = 2'd2;
localparam [1:0] STATE_MODIFIED = 2'd3;

// Events for the state logic (l1d_mesi_next)
// Events: what happened to a line. l1d_mesi_next turns (event, current state) into the next state.
localparam [3:0] EVENT_NONE      = 4'd0;
localparam [3:0] EVENT_LOAD_HIT  = 4'd1;   // load hit: state unchanged
localparam [3:0] EVENT_WRITE_HIT = 4'd2;   // store, SC, AMO write hit: E -> M; S -> I + unique fetch
localparam [3:0] EVENT_UNIQUE_HIT  = 4'd3;   // LR or AMO read hit: E/M unchanged; S -> I + unique fetch
localparam [3:0] EVENT_INSTALL   = 4'd4;   // refill / swap installs a line in the given state
localparam [3:0] EVENT_SNP_READ  = 4'd5;   // another core reads: M/E/S -> S (M hands its data over)
localparam [3:0] EVENT_SNP_INV   = 4'd6;   // another core writes: -> I (M hands its data over)
localparam [3:0] EVENT_CLEAN     = 4'd7;   // clean walk: M -> E (written back), E and S unchanged
localparam [3:0] EVENT_FLUSH     = 4'd8;   // flush walk: -> I

// SC result in the response data word (AMO study option A)
localparam SC_RESULT_SUCCESS   = 1'b0;
localparam SC_RESULT_FAIL = 1'b1;

// Inflight Tracker entry type
// Entry types of the original (Rev K) inflight tracker. Not used by the cache_v2 logic: the LSU buffer
// seats are the tracker entries.
localparam [2:0] TRACKER_TYPE_LOAD   = 3'd0;
localparam [2:0] TRACKER_TYPE_STORE  = 3'd1;
localparam [2:0] TRACKER_TYPE_REFILL = 3'd2;   // refill or victim-cache swap token
localparam [2:0] TRACKER_TYPE_MAINTENANCE  = 3'd3;   // flush / clean walk token

// Victim cache slot state
// Victim cache slot states (question from an earlier session):
//   FREE      empty slot
//   VALID     holds a line that was evicted from the cache; a hit on it starts a swap back
//   MOVING    its line was copied into an MSHR entry for a swap back; the slot is reserved for the victim of
//             that install, and requests that need it wait (SEAT_WAIT_ANY_MSHR)
//   WBPEND    a dirty line being written to memory; loads are still answered from it; it is freed only by the
//             AXI B response, and store-class requests wait for it (SEAT_WAIT_VC)
localparam [2:0] VC_SLOT_FREE     = 3'd0;
localparam [2:0] VC_SLOT_VALID    = 3'd1;
localparam [2:0] VC_SLOT_MOVING   = 3'd2;  // being swapped back through an MSHR
localparam [2:0] VC_SLOT_WB_PEND   = 3'd3;  // dirty, writeback sent, waiting for the AXI B response
localparam [2:0] VC_SLOT_RESERVED = 3'd4;  // not used in v2 (a snoop answers from the slot in place)

// Kind of operation travelling down a bank pipeline (S1, S2 registers)
// Kind of operation travelling down the bank pipeline (S1, S2 registers). A "token" is a request that is not
// from the CPU but made by the cache itself: the MSHR asks Priority Select for a refill slot, l1d_maint asks
// for a flush/clean slot, and a snoop comes from the snoop buffer.
localparam [1:0] KIND_LSU    = 2'd0;   // load or store from the LSU (cacheable or not)
localparam [1:0] KIND_REFILL = 2'd1;   // refill / swap token from the MSHR: installs a line
localparam [1:0] KIND_MAINTENANCE  = 2'd2;   // flush / clean token from l1d_maint: one set and way
localparam [1:0] KIND_SNOOP  = 2'd3;   // snoop from the snoop buffer: one pass, never tracked

// LSU Request Buffer seat state
// LSU Request Buffer seat states. A seat is the place of one waiting request:
//   EMPTY   free
//   READY   waiting for Priority Select to grant it
//   INFL    granted, travelling in the pipeline (S1..S3). It still owns its seat!
//   WMSHR   Stage 2 found the line already being fetched: wait until THAT MSHR entry is freed (line installed),
//           then retry (the retry will hit)
//   WANY    all MSHR entries were busy (or a victim-cache slot was MOVING): wait until ANY entry is freed
//   WVC     a store-class request found its line in a victim slot with a pending writeback: wait for the B response
//   WNC     the non-cacheable queue was full: wait until a place is free
//   OWNED   handed to an MSHR / NC entry; that entry will answer the CPU, and the seat is freed then
localparam [2:0] SEAT_EMPTY  = 3'd0;  // free
localparam [2:0] SEAT_READY  = 3'd1;  // waiting for a grant
localparam [2:0] SEAT_IN_FLIGHT   = 3'd2;  // granted, in the pipeline
localparam [2:0] SEAT_WAIT_MSHR  = 3'd3;  // waiting for one MSHR entry to be freed (its line installed)
localparam [2:0] SEAT_WAIT_ANY_MSHR   = 3'd4;  // waiting for any MSHR entry to be freed (MSHR was full)
localparam [2:0] SEAT_WAIT_VC    = 3'd5;  // waiting for one victim-cache slot to be freed (writeback B)
localparam [2:0] SEAT_WAIT_NC    = 3'd6;  // waiting for a free non-cacheable entry
localparam [2:0] SEAT_OWNED  = 3'd7;  // handed to an MSHR / NC entry, which will answer it

// What Stage 2 decides for an LSU request that does not answer now
// What Stage 2 decides for an LSU request. Each code becomes the matching waiting seat state above
// (ACTION_WAIT_MSHR -> SEAT_WAIT_MSHR, ..., ACTION_OWNED -> SEAT_OWNED). The "wait" codes come with the number of the MSHR
// entry or victim slot waited for (lsu_s2_action_wait_id).
localparam [2:0] ACTION_NONE    = 3'd0;  // answered (response goes to S3) - seat freed when it leaves S3; with s2_kill: ghost, entry back to READY
localparam [2:0] ACTION_WAIT_MSHR   = 3'd1;
localparam [2:0] ACTION_WAIT_ANY_MSHR    = 3'd2;
localparam [2:0] ACTION_WAIT_VC     = 3'd3;
localparam [2:0] ACTION_WAIT_NC     = 3'd4;
localparam [2:0] ACTION_OWNED   = 3'd5;
localparam [2:0] ACTION_WAIT_ECC_SCRUB    = 3'd6;  // cache_v6: a correctable ECC error in the accessed line: no answer, the line is scrubbed in S3, the entry is READY again

// cache_v6: request tracker entry states (l1d_req_tracker), ONE-HOT, bit numbers. An entry with valid = 0 is free.
//   READY   waiting to be booked (its dependencies are 0 or not yet checked)
//   BOOKED  chosen by the booking in cycle c-1: it issues in cycle c
//   INFL    in the pipeline (G .. S2)
//   WAIT    sent back by Stage 2 to wait for a miss-unit event (its mask says which)
localparam TRACKER_READY_BIT  = 0;
localparam TRACKER_BOOKED_BIT = 1;
localparam TRACKER_IN_FLIGHT_BIT   = 2;
localparam TRACKER_WAIT_BIT   = 3;
localparam TRACKER_STATE_WIDTH  = 4;                 // TRACKER_STATE_WIDTH = 4 bits (one-hot)

// cache_v6: prefetch feedback result (pf_feedback_result of l1d_top, PORTS_v5 section 6)
localparam [1:0] PF_FEEDBACK_ISSUED   = 2'd0;  // an MSHR entry fetches the line
localparam [1:0] PF_FEEDBACK_IN_CACHE = 2'd1;  // dropped: the line is already in the cache (or the victim cache)
localparam [1:0] PF_FEEDBACK_IN_FLIGHT = 2'd2; // dropped: an MSHR entry already fetches the line
localparam [1:0] PF_FEEDBACK_DROPPED  = 2'd3;  // dropped: no MSHR entry free for a prefetch (or overwritten in the prefetch register)

// cache_v6: what booked operation enters the pipeline (l1d_book_select -> l1d_bank_s0), ONE-HOT bit numbers
localparam BOOK_SNOOP_BIT  = 0;
localparam BOOK_REFILL_BIT = 1;
localparam BOOK_MAINTENANCE_BIT  = 2;
localparam BOOK_ENTRY_BIT  = 3;                // a tracker entry (READY, or an arrival of the booking cycle)
localparam BOOK_PF_BIT     = 4;
localparam BOOK_KIND_WIDTH   = 5;                // BOOK_KIND_WIDTH = 5 bits (one-hot)

// Snoop buffer head state (l1d_snoop_buf)
// Snoop buffer entry states (l1d_snoop_buf): the snoop twin of the seat states.
localparam [1:0] SNP_HEAD_READY = 2'd0;   // head waiting for a grant
localparam [1:0] SNP_HEAD_IN_FLIGHT  = 2'd1;   // head in the pipeline
localparam [1:0] SNP_HEAD_WAIT_MSHR = 2'd2;   // head waits for one MSHR entry (line being installed)
localparam [1:0] SNP_HEAD_WAIT_VC   = 2'd3;   // head waits for one victim-cache slot (writeback B)

// What Stage 2 decides for a snoop
// What Stage 2 decides for a snoop: answered (leave the buffer), or wait for an MSHR install / a victim writeback.
localparam [1:0] SNP_ACTION_DONE  = 2'd0; // answered: pop the head
localparam [1:0] SNP_ACTION_WAIT_MSHR = 2'd1;
localparam [1:0] SNP_ACTION_WAIT_VC   = 2'd2;

// ---- AMO operation (cache_v2_bank_pipe, request field amo_operation, 4 bits). The AMO unit in Stage 2 of the bank computes
//      new = f(old, operand) on 32 bits (size 2) or 64 bits (size 3); MIN / MAX compare signed, MINU / MAXU unsigned.
localparam [3:0] AMO_SWAP = 4'd0;  // new = operand
localparam [3:0] AMO_ADD  = 4'd1;  // new = old + operand
localparam [3:0] AMO_XOR  = 4'd2;  // new = old ^ operand
localparam [3:0] AMO_AND  = 4'd3;  // new = old & operand
localparam [3:0] AMO_OR   = 4'd4;  // new = old | operand
localparam [3:0] AMO_MIN  = 4'd5;  // new = signed min (old, operand)
localparam [3:0] AMO_MAX  = 4'd6;  // new = signed max
localparam [3:0] AMO_MIN_UNSIGNED = 4'd7;  // new = unsigned min
localparam [3:0] AMO_MAX_UNSIGNED = 4'd8;  // new = unsigned max

// Maintenance operation
// Maintenance operation of the flush/clean walk (clean = write back dirty lines, flush = also invalidate).
localparam MAINTENANCE_CLEAN = 1'b0;
localparam MAINTENANCE_FLUSH = 1'b1;

// AXI4
// AXI4 constants: burst type, response codes, cache attributes, protection.
localparam [1:0] AXI_BURST_FIXED = 2'b00;
localparam [1:0] AXI_BURST_INCR  = 2'b01;
localparam [1:0] AXI_BURST_WRAP  = 2'b10;
localparam [1:0] AXI_RSP_OKAY   = 2'b00;
localparam [1:0] AXI_RSP_EXCLUSIVE_OKAY = 2'b01;
localparam [1:0] AXI_RSP_SLAVE_ERROR = 2'b10;
localparam [1:0] AXI_RSP_DECODE_ERROR = 2'b11;
localparam [3:0] AXI_CACHE_WB    = 4'b1111; // cacheable refills and writebacks: write-back, read/write allocate
localparam [3:0] AXI_CACHE_DEVICE   = 4'b0000; // non-cacheable accesses: device, non-bufferable
localparam [2:0] AXI_PROTECTION_DATA   = 3'b000;  // unprivileged, secure, data
