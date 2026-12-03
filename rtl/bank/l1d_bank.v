// ============================================================================
// l1d_bank.v  -  ONE BANK of the L1 data cache (cache_v6: tracker S0, ECC, prefetch)
// ============================================================================
// IN SIMPLE WORDS
//   The cache is split into NUM_BANKS (4) independent banks, selected by the address bits just above the line offset.
//   l1d_top places four copies of this file in a generate loop (BANK_ID = 0..3). A bank is a small complete cache
//   with its own tag RAM, data RAM, MESI / PLRU / pf flops, request tracker, miss handling (MSHR), victim cache, a snoop
//   buffer, and the LR/SC reservation unit. Requests that arrive go through a 4-step PIPELINE.
//
// THE PIPELINE   (one operation can enter per cycle; nothing stalls once it has entered)
//
//   G   (cache_v6, PLAN_v6.md section 4, l1d_bank_s0) Every CPU request of this bank gets an entry in the REQUEST TRACKER
//       (8 per bank) in its arrival cycle, up to 4 in one cycle (one per port); the lowest port issues FRESH at once when
//       nothing is booked and its port has a response credit. Internal work (snoop > refill token > flush/clean token >
//       oldest READY entry > an arrival that could not issue > prefetch hint) is BOOKED one cycle early from flops. The set
//       address goes to the tag and data SRAMs through one 2:1 select (booked set, or the lowest arriving port's set).
//       Same-set dependencies are computed once at allocation and kept as bits; a fresh request is checked in stage R.
//   R   (l1d_bank_r) The SRAMs are read; their coded outputs (4 tags with 7 check bits, 4 lines with 64 check bits) are
//       REGISTERED at the end of R. The R CHECK cancels a fresh request with a dependency bit set or whose set was written at
//       its read edge: it runs on as a ghost. The SRAM write port (refill, store, ECC scrub, S3 AMO) with its ECC encoders.
//   S1  (l1d_bank_s1) Tag compare in all ways (hit?) on the registered tags; state, PLRU and pf bits read and written here.
//       The load word of EVERY way is cut out beside the compare. 32 + 4 SYNDROME units check the registered words; a tag
//       error in a valid way blocks the request. A refill picks its victim way and a victim-cache slot (held if none).
//   S2  (l1d_bank_s2) CPU hits pick their word with the registered hit way and answer AT ONCE (pushed into the response
//       merger this cycle) when the hit way is clean; a correctable error is scrubbed (corrected line written) and the
//       request re-issued from its entry; a store hit writes its merged line; misses: MSHR, then victim cache, then a new
//       MSHR entry. Prefetch ops are decided here (drop / prefetch MSHR entry) with feedback; the training record and the
//       eviction event for the prefetch unit are made here. Snoops, refill installs, victim inserts, reservation events.
//   Requests that cannot finish now WAIT IN THEIR TRACKER ENTRY (or the snoop buffer entry) and are booked again after a
//   wake-up; the CPU never sees a retry. Load / store hit at the bank pins: 4 cycles (c0 issue, c0+1 R, c0+2 S1, c0+3 S2 ->
//   output register, valid at c0+4). Latency table: PLAN_v6.md 4.7.
//
// SPLIT INTO ONE MODULE PER STAGE (cache_v5 C-21; cache_v6 keeps it)
//   This file is a THIN WRAPPER: the stages are their own modules, so each one can be synthesised, placed and routed and
//   timed alone (TOP=<module> in flow/run_pnr.sh) and a GR-1 gap can be named per stage.
//     u_bank_s0       l1d_bank_s0       stage G: request tracker, booking, address lane, decision lane, credits, G -> R
//     u_bank_r        l1d_bank_r        stage R: tag / data SRAMs (coded words), ECC encoders of the write port (store / refill line and
//                                  AMO line; scrub check bits from u_bank_s2, CB-6), R check, R -> S1
//     u_bank_s1       l1d_bank_s1       stage S1: tag compare, MESI / PLRU / pf bits, victim choice, SC check, syndromes, S1 -> S2
//     u_bank_s2       l1d_bank_s2       stage S2: decisions, ECC scrub, prefetch decision, training / eviction / feedback, S2 -> S3
//     u_bank_s3       l1d_bank_s3       S3 AMO merge, response arbiter (pipeline / MSHR / NC), memory channels
//   The miss units keep their own modules and are placed here too: u_reservation_unit (reservation / AMO lock), u_mshr, u_mshr_nc (non-
//   cacheable queue), u_victim_cache (victim cache), u_maintenance_walker (flush / clean walker), u_vector_store_buf (vector store data places). The only
//   logic left in this file: bit fields taken out of s2_req for the miss units, the read-beat / write-response routing to
//   the MSHR / NC / VC, and the bank-idle AND for the flush walker.
//
// HOW TO READ THE INTERNAL SIGNAL NAMES  (the PORTS carry long names; internal wires keep the short stage names)
//   r_ s1_ s2_ s3_   register or wire that belongs to pipeline stage R / 1 / 2 / 3 (s1_valid = stage 1 holds an operation)
//   sram_read_en, sram_read_set   the SRAM read of this cycle and its set (stage G)
//   refill_token_gnt / maintenance_token_gnt   the refill token / the flush-clean token issues now
//   tok_*            the MSHR REFILL TOKEN (refill_token_valid, refill_token_mshr_id = MSHR entry, refill_token_line_addr)
//   mt_*             the flush/clean MAINTENANCE token (maintenance_token_valid, maintenance_token_set, maintenance_token_way, maintenance_token_is_flush)
//   act_*            what Stage 2 decided for a CPU request (s2_action_code = ACT_*, s2_action_wait_id = what it waits for); snp_act_* for a snoop
//   mshr_allocate/mshr_allocate_swap/m_resp_*/m_rd_*  the cacheable MSHR (allocate, swap, its response, its read request)
//   n_*              the non-cacheable queue (nc_allocate, n_rd_*, n_wr_*, n_resp_*)
//   vc_*             the victim cache (vc_hit, vc_hit_slot, vc_hit_slot_state, vc_hit_line_data, vc_insert, vc_swap_start, vc_wr_*)
//   q1_* q2_*        data of the MSHR entry being INSTALLED, read in Stage 1 (state, swap, slot, prefetch) and Stage 2 (line)
//   ev_*             events for the reservation unit (an LR / SC / store completed)
//   s1_coded_tags, s1_coded_lines   the registered coded SRAM words of all ways (R -> S1)
//   lock_*           the AMO lock of this bank (never set in this version) from l1d_reservation_unit
//
// CREDITS (why no response or snoop answer is ever lost)
//   A CPU request issues only if its port's response FIFO (in l1d_resp_merge) has a free place left after counting the
//   operations already promised (credit_q per port in l1d_bank_s0, from the FIFO's free_slots and this bank's own push, crossbank step 1). MSHR / NC responses
//   need a place beyond those in R / S1 (miss_rsp_push_ok). A snoop is booked only if the snoop-answer FIFO has a free place.
//
// PORTS (name, meaning)                                                        N = 0..3: the request port
//   arrival_request_N / arrival_packet_N / arrival_pc_N   port N's pins request is for this bank (its ring is empty); its packet, PC
//   drain_request / drain_packet / drain_pc              the oldest skidded request for this bank (ring not empty); its packet, PC
//   arrival_allocated_N / drain_allocated                the tracker took it this cycle (the front pushes the others into the skids)
//   tracker_free_cnt                                 flop: free tracker entries (the front's room rule)
//   vector_slot_available                                   a vector store data place is free (the front's room rule for vector stores)
//   lsu_request_line_data                                the line of a vector store arriving at the bank door (C-20)
//   lsu_response_valid / _packet / _line_data            the bank pushes a response into its FIFO in the response merger; the VPU line
//   lsu_response_fifo_free_N / _free_next_N              free places in this bank's response FIFO of port N: now, and after this cycle
//   snoop_request_* / snoop_response_*                   snoops from l1d_snoop_ctrl and the answers back; snoop_response_fifo_free = credit
//   prefetch_request_valid / _line_addr / _unique / _ready  a prefetch hint for this bank (l1d_prefetch_unit); ready = not booked
//   axi_read_* / axi_write_*                             the memory channels to l1d_l2_port (names kept from cache_v2_bank_pipe)
//   refill_handover_busy                                 the L2 port is handing a line to this bank: start no snoop
//   maintenance_start / maintenance_is_flush / maintenance_done         start a flush or clean walk of this bank; the walk finished (pulse)
//   amo_lock_timeout_pulse                               one-cycle pulse: an AMO lock timed out (never in this version)
//   reservation_event_pulse / other_bank_reservation_event               an LR or SC completed here / in another bank last cycle (global reservation)
//   train_valid / _port / _pc / _addr / _is_store / _miss / _pf_hit / _no_train   the training record (registered, to the prefetch unit)
//   evict_valid / evict_line_addr                        a line left the array (registered, to the prefetch unit)
//   pf_feedback_valid / pf_feedback_line_addr / pf_feedback_result         the prefetch feedback (registered, to the prefetch unit)
//   ecc_correctable / ecc_uncorrectable                  one-cycle pulses: a scrub was written / an uncorrectable error was seen
//
// VERILOG WORDS USED IN THIS FILE
//   module l1d_bank #(`L1D_PARAMS, parameter BANK_ID = 0) (...)   parameters first, then the port NAMES; each port is
//                                  declared (input / output) in the body ("non-ANSI" style)
//   wire x;                        a connection between two instances (no logic)
//   .port_name (signal)            connects the port of an instance to a signal of this module
//   x[A +: W]                      the W bits of x starting at bit A (a field of a packet)
// ============================================================================

`default_nettype none
`include "l1d_defines.vh"

module l1d_bank #(`L1D_PARAMS, parameter BANK_ID = 0) (
    clk, rst,
    arrival_request_0, arrival_request_1, arrival_request_2, arrival_request_3,
    arrival_packet_0, arrival_packet_1, arrival_packet_2, arrival_packet_3,
    arrival_pc_0, arrival_pc_1, arrival_pc_2, arrival_pc_3,
    drain_request, drain_packet, drain_pc,
    arrival_allocated_0, arrival_allocated_1, arrival_allocated_2, arrival_allocated_3, drain_allocated,
    tracker_free_cnt, vector_slot_available,
    lsu_request_line_data,
    lsu_response_valid, lsu_response_packet, lsu_response_line_data,
    lsu_response_fifo_free_0, lsu_response_fifo_free_1, lsu_response_fifo_free_2, lsu_response_fifo_free_3,
    lsu_response_fifo_free_next_0, lsu_response_fifo_free_next_1, lsu_response_fifo_free_next_2, lsu_response_fifo_free_next_3,
    snoop_request_valid, snoop_request_line_addr, snoop_request_invalidate, snoop_request_ready,
    snoop_response_valid, snoop_response_packet, snoop_response_fifo_free,
    prefetch_request_valid, prefetch_request_line_addr, prefetch_request_unique, prefetch_request_ready,
    axi_read_req_valid, axi_read_req_ready, axi_read_req_addr, axi_read_req_burst_len, axi_read_req_size, axi_read_req_sub_id, axi_read_req_non_cacheable, axi_read_req_unique,
    axi_read_data_valid, axi_read_data_sub_id, axi_read_data_non_cacheable, axi_read_data, axi_read_data_last, axi_read_data_error, axi_read_data_shared, axi_read_data_dirty,
    axi_write_req_valid, axi_write_req_ready, axi_write_req_addr, axi_write_req_burst_len, axi_write_req_size, axi_write_req_sub_id, axi_write_req_non_cacheable, axi_write_req_data, axi_write_req_strobe,
    axi_write_rsp_valid, axi_write_rsp_sub_id, axi_write_rsp_non_cacheable, axi_write_rsp_error,
    refill_handover_busy,
    maintenance_start, maintenance_is_flush, maintenance_done,
    amo_lock_timeout_pulse,
    reservation_event_pulse, other_bank_reservation_event,
    train_valid, train_port, train_pc, train_addr, train_triple_offset, train_is_store, train_miss, train_pf_hit, train_no_train,
    evict_valid, evict_line_addr,
    pf_feedback_valid, pf_feedback_line_addr, pf_feedback_result,
    ecc_correctable, ecc_uncorrectable
);
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"
    localparam TRAIN_TRIPLE_WIDTH = $clog2(`L1D_PF_PAGE_BYTES) + 2;   // 2g5-5: 3 x the stride prefetcher's page offset, 12 + 2 = 14 bits
    localparam S2_WAY_COPIES = GRANULES + 4;                  // CB-3: one-hot copies of s2_write_way (u_bank_s1 -> u_bank_s2), 12 (same value in l1d_bank_s1 / _s2)
    localparam S2_LIVE_COPIES = GRANULES + 2;                 // CB-4c: copies of s2_live (u_bank_s1 -> u_bank_s2), 10 (same value in l1d_bank_s1 / _s2)
    localparam STORED_CHECK_WIDTH = WAYS * GRANULES * (DATA_HAMMING_WIDTH + 1);   // CB-6: default 256 bits: stored check bits of all ways
                                                                      // (also without ECC: then tied 0; same value in l1d_bank_s1, l1d_bank_s2)
    localparam SCRUB_CHECK_WIDTH  = GRANULES * (DATA_HAMMING_WIDTH + 1);          // CB-6: default 64 bits: scrub check bits of one line
                                                                      // (same value in l1d_bank_s2, l1d_bank_r)

    // ======================================================================
    // Ports
    // ======================================================================
    input  wire                     clk;                  // clock: all registers change on its rising edge
    input  wire                     rst;                  // synchronous reset, active high (control state goes to its idle value)
    // ---- arrivals from the port front (cache_v6) ----
    input  wire                     arrival_request_0;    // port 0's pins request is for this bank (ring empty)
    input  wire                     arrival_request_1;    // port 1
    input  wire                     arrival_request_2;    // port 2
    input  wire                     arrival_request_3;    // port 3 (VPU)
    input  wire [REQ_WIDTH-1:0]         arrival_packet_0;     // port 0 request packet, REQ_WIDTH = 148 bits
    input  wire [REQ_WIDTH-1:0]         arrival_packet_1;     // port 1 packet, 148 bits
    input  wire [REQ_WIDTH-1:0]         arrival_packet_2;     // port 2 packet, 148 bits
    input  wire [REQ_WIDTH-1:0]         arrival_packet_3;     // port 3 packet, 148 bits
    input  wire [PC_WIDTH-1:0]          arrival_pc_0;         // port 0 instruction PC, PC_WIDTH = 64 bits
    input  wire [PC_WIDTH-1:0]          arrival_pc_1;         // port 1 PC, 64 bits
    input  wire [PC_WIDTH-1:0]          arrival_pc_2;         // port 2 PC, 64 bits
    input  wire [PC_WIDTH-1:0]          arrival_pc_3;         // port 3 PC, 64 bits (0: the VPU has no PC pin)
    input  wire                     drain_request;        // the oldest skidded request for this bank asks for an entry
    input  wire [REQ_WIDTH-1:0]         drain_packet;         // its packet, 148 bits
    input  wire [PC_WIDTH-1:0]          drain_pc;             // its PC, 64 bits
    output wire                     arrival_allocated_0;  // the tracker took port 0's arrival this cycle
    output wire                     arrival_allocated_1;  // port 1
    output wire                     arrival_allocated_2;  // port 2
    output wire                     arrival_allocated_3;  // port 3
    output wire                     drain_allocated;      // the tracker took the drained request this cycle
    output wire [TRACKER_FREE_CNT_WIDTH-1:0]     tracker_free_cnt; // flop: free tracker entries, TRACKER_FREE_CNT_WIDTH = 4 bits
    output wire                     vector_slot_available;   // a vector store data place is free (C-20, the front's room rule)
    // cache_v5 C-20: the line data of the VPU port beside the packets (the packets keep their 64-bit data field)
    input  wire [LINE_WIDTH-1:0]        lsu_request_line_data;   // the line of a vector store at the bank door, LINE_WIDTH = 512 bits
    // ---- response to this bank's FIFO in the response merger ----
    output wire                     lsu_response_valid;   // the bank pushes a response into its FIFO in the response merger
    output wire [RSP_WIDTH-1:0]        lsu_response_packet;  // the response packet, RSP_WIDTH = 74 bits
    output wire [LINE_WIDTH-1:0]        lsu_response_line_data;  // the line a vector load answers with (valid with its answer), 512 bits
    input  wire [RSP_FREE_CNT_WIDTH-1:0]        lsu_response_fifo_free_0;  // free places of port 0 response FIFO for this bank, RSP_FREE_CNT_WIDTH = 3 bits
    input  wire [RSP_FREE_CNT_WIDTH-1:0]        lsu_response_fifo_free_1;  // ... port 1, 3 bits
    input  wire [RSP_FREE_CNT_WIDTH-1:0]        lsu_response_fifo_free_2;  // ... port 2, 3 bits
    input  wire [RSP_FREE_CNT_WIDTH-1:0]        lsu_response_fifo_free_3;  // ... port 3 (VPU), 3 bits
    input  wire [RSP_FREE_CNT_WIDTH-1:0]        lsu_response_fifo_free_next_0;  // free places of port 0's FIFO after this cycle (the next credit), 3 bits
    input  wire [RSP_FREE_CNT_WIDTH-1:0]        lsu_response_fifo_free_next_1;  // ... port 1
    input  wire [RSP_FREE_CNT_WIDTH-1:0]        lsu_response_fifo_free_next_2;  // ... port 2
    input  wire [RSP_FREE_CNT_WIDTH-1:0]        lsu_response_fifo_free_next_3;  // ... port 3
    // ---- A2 global LR/SC reservation: this bank reports its LR/SC, the top tells it about the LR/SC of the other banks ----
    output wire                     reservation_event_pulse;      // an LR or SC completed in Stage 2 of this bank
    input  wire                     other_bank_reservation_event; // an LR or SC completed in another bank last cycle (registered in l1d_top)
    // ---- snoop request from l1d_snoop_ctrl and the answer back ----
    input  wire                     snoop_request_valid;  // a snoop from the snoop controller
    input  wire [LINE_ADDR_WIDTH-1:0]   snoop_request_line_addr;  // line address of the snoop, LINE_ADDR_WIDTH = 58 bits
    input  wire                     snoop_request_invalidate;  // 1 = invalidate, 0 = read
    output wire                     snoop_request_ready;  // the snoop buffer has a free entry
    output wire                     snoop_response_valid; // the bank pushes a snoop answer
    output wire [SNP_RSP_WIDTH-1:0]        snoop_response_packet;  // the answer packet (present, dirty, line address, line data), 572 bits
    input  wire [SNP_RSP_FREE_CNT_WIDTH-1:0]    snoop_response_fifo_free;  // free places in the snoop controller's FIFO for this bank, 2 bits
    // ---- prefetch hint (l1d_prefetch_unit through l1d_top) ----
    input  wire                     prefetch_request_valid;  // a prefetch hint for this bank
    input  wire [LINE_ADDR_WIDTH-1:0]   prefetch_request_line_addr;  // its line address, 58 bits
    input  wire                     prefetch_request_unique; // it wants the line unique (store-line prefetch)
    output wire                     prefetch_request_ready;  // a new hint may replace the waiting one (0 while it is booked)
    // ---- memory read channel (to l1d_l2_port) ----
    output wire                     axi_read_req_valid;   // the bank offers a read request
    input  wire                     axi_read_req_ready;   // the L2 port took it
    output wire [AXI_ADDR_WIDTH-1:0]    axi_read_req_addr;    // read address, AXI_ADDR_WIDTH = 64 bits
    output wire [7:0]               axi_read_req_burst_len;  // beats minus one
    output wire [2:0]               axi_read_req_size;    // beat size
    output wire [AXI_SUB_ID_WIDTH-1:0]   axi_read_req_sub_id;  // MSHR entry number (0 for non-cacheable), part of the id, 3 bits
    output wire                     axi_read_req_non_cacheable;  // 1 = non-cacheable access, part of the id
    output wire                     axi_read_req_unique;  // the line is wanted unique
    input  wire                     axi_read_data_valid;  // a read beat for this bank
    input  wire [AXI_SUB_ID_WIDTH-1:0]   axi_read_data_sub_id; // entry number from the id, 3 bits
    input  wire                     axi_read_data_non_cacheable;  // non-cacheable flag from the id
    input  wire [AXI_DATA_WIDTH-1:0]    axi_read_data;        // beat data, AXI_DATA_WIDTH = 128 bits
    input  wire                     axi_read_data_last;   // last beat of the burst
    input  wire                     axi_read_data_error;  // error response
    input  wire                     axi_read_data_shared; // another cache keeps a copy
    input  wire                     axi_read_data_dirty;  // the L2 hands the line over dirty (PD = 1, state UD): install M; valid with the read beats, 0 for NC
    input  wire                     refill_handover_busy; // the L2 port is handing a line to this bank beat by beat: start no snoop
    // ---- memory write channel (to l1d_l2_port) ----
    output wire                     axi_write_req_valid;  // the bank offers a write request
    input  wire                     axi_write_req_ready;  // the L2 port took it
    output wire [AXI_ADDR_WIDTH-1:0]    axi_write_req_addr;   // write address, 64 bits
    output wire [7:0]               axi_write_req_burst_len;  // beats minus one
    output wire [2:0]               axi_write_req_size;   // beat size
    output wire [AXI_SUB_ID_WIDTH-1:0]   axi_write_req_sub_id; // victim-cache slot number (0 for non-cacheable), part of the id, 3 bits
    output wire                     axi_write_req_non_cacheable;  // 1 = non-cacheable access
    output wire [LINE_WIDTH-1:0]        axi_write_req_data;   // whole line (beat k at [k*AXI_DATA_WIDTH +: AXI_DATA_WIDTH]), 512 bits
    output wire [AXI_STROBE_WIDTH-1:0]    axi_write_req_strobe; // strobes of a single-beat (non-cacheable) write, 16 bits
    input  wire                     axi_write_rsp_valid; // a write response for this bank
    input  wire [AXI_SUB_ID_WIDTH-1:0]   axi_write_rsp_sub_id;  // slot number from the id, 3 bits
    input  wire                     axi_write_rsp_non_cacheable;  // non-cacheable flag from the id
    input  wire                     axi_write_rsp_error; // error response
    // ---- flush / clean ----
    input  wire                     maintenance_start;          // start a flush or clean walk of this bank
    input  wire                     maintenance_is_flush;    // 0 = clean, 1 = flush
    output wire                     maintenance_done;           // one-cycle pulse: this bank finished the walk
    // ---- AMO lock time-out (pulse) ----
    output wire                     amo_lock_timeout_pulse;  // reserved, always 0 (was: one-cycle pulse, an AMO lock timed out; lock retired)
    // ---- cache_v6: records for the prefetch unit (registered in l1d_bank_s2, valid one cycle) ----
    output wire                     train_valid;          // a training record this cycle
    output wire [PORT_IDX_WIDTH-1:0]        train_port;           // its request port, PORT_IDX_WIDTH = 2 bits
    output wire [PC_WIDTH-1:0]          train_pc;             // its instruction PC, 64 bits
    output wire [ADDR_WIDTH-1:0]        train_addr;           // its byte address, ADDR_WIDTH = 64 bits
    output wire [TRAIN_TRIPLE_WIDTH-1:0] train_triple_offset; // 2g5-5: 3 x its page offset (stride prefetcher), TRAIN_TRIPLE_WIDTH = 14 bits
    output wire                     train_is_store;       // store class
    output wire                     train_miss;           // the access missed
    output wire                     train_pf_hit;         // the access hit a prefetched line (first use)
    output wire                     train_no_train;       // atomic, non-cacheable or not the LSU: ignore
    output wire                     evict_valid;          // a line left the array this cycle
    output wire [LINE_ADDR_WIDTH-1:0]   evict_line_addr;      // its line address, 58 bits
    output wire                     pf_feedback_valid;          // a prefetch op finished in S2
    output wire [LINE_ADDR_WIDTH-1:0]   pf_feedback_line_addr;      // its line address, 58 bits
    output wire [1:0]               pf_feedback_result;         // PF_FB_* (l1d_encodings.vh)
    // ---- cache_v6: ECC pulses (registered in l1d_bank_s2) ----
    output wire                     ecc_correctable;      // a corrected line or tag was written (scrub)
    output wire                     ecc_uncorrectable;    // an uncorrectable error was seen

    // ======================================================================
    // Wires between the stages (named as in the stage modules; see the header for the name codes)
    // ======================================================================
    // ---- from u_bank_s0 (stage G) ----
    wire                    sram_read_en;                      // the SRAMs read set sram_read_set this cycle
    wire [INDEX_WIDTH-1:0]      sram_read_set;                        // the set they read, INDEX_WIDTH = 6 bits
    wire                    refill_token_gnt, maintenance_token_gnt;        // the refill token / the flush-clean token issues now
    wire                    r_valid;                      // Stage R holds an operation
    wire [1:0]              r_kind;                       // its kind (KIND_LSU, KIND_REFILL, KIND_MAINTENANCE, KIND_SNOOP)
    wire [SEAT_IDX_WIDTH-1:0]       r_seat;                       // its tracker entry, SEAT_IDX_WIDTH = 3 bits
    wire [REQ_WIDTH-1:0]        r_req;                        // its request packet, REQ_WIDTH = 148 bits
    wire                    r_fresh_issue;                       // the CPU request issued fresh (the R check applies)
    wire [MSHR_ID_WIDTH-1:0]    r_mshr_id;                        // MSHR entry of a refill token, MSHR_ID_WIDTH = 3 bits
    wire [LINE_ADDR_WIDTH-1:0]  r_line_addr;                       // its line address, LINE_ADDR_WIDTH = 58 bits
    wire [WAY_WIDTH-1:0]        r_maintenance_way;                       // way of a flush/clean token, WAY_WIDTH = 2 bits
    wire                    r_maintenance_is_flush;                        // operation of a flush/clean token
    wire                    r_snp_inv;                       // snoop: 1 = invalidate
    wire [SNP_BUF_IDX_WIDTH-1:0]     r_snp_id;                        // snoop buffer entry, SNP_BUF_IDX_WIDTH = 1 bit
    wire [TRACKER_ENTRIES-1:0]  r_seat_dependencies;                       // dependency bits of the entry in R (tracker flops), 8 bits
    wire                    tracker_empty;                // no tracker entry in use (bank idle check)
    wire                    miss_rsp_push_ok;                      // an MSHR / NC answer may be pushed now
    // CROSSBANK STEP 1 (2026-11-25): this bank pushes an answer for port p this cycle = lsu_response_valid and the port field of the packet.
    // Only this bank pushes into its own FIFO of port p in the merger, so the credit in l1d_bank_s0 can use free_slots (flop) instead of free_slots_next.
    wire [LSU_PORTS-1:0]    own_response_push_port;       // bit p: an answer for port p is pushed now, LSU_PORTS = 4 bits
    // TIMING OPT (CB-1): the one-hot port of the push now comes from l1d_bank_s3 (own_response_push_port), decoded per source, not from the packet mux.
    wire                    s2_seat_trained;              // the entry in S2 already sent its training record
    wire [PC_WIDTH-1:0]         s2_seat_pc;                   // its PC, 64 bits
    // ---- from u_bank_r (stage R) ----
    wire                    s1_valid;                     // stage S1 holds an operation
    wire [1:0]              s1_kind;                      // its kind
    wire [SEAT_IDX_WIDTH-1:0]       s1_seat;                      // its tracker entry, 3 bits
    wire [REQ_WIDTH-1:0]        s1_req;                       // its request packet, 148 bits
    wire [MSHR_ID_WIDTH-1:0]    s1_mshr_id;                       // MSHR entry of the refill token, 3 bits
    wire [LINE_ADDR_WIDTH-1:0]  s1_line_addr;                      // its line address, 58 bits
    wire [WAY_WIDTH-1:0]        s1_maintenance_way;                      // way of the flush/clean token, 2 bits
    wire                    s1_maintenance_is_flush;                       // operation of the flush/clean token
    wire                    s1_snp_inv;                      // snoop: 1 = invalidate
    wire [SNP_BUF_IDX_WIDTH-1:0]     s1_snp_id;                       // snoop buffer entry, 1 bit
    wire                    s1_kill;                      // a fresh request cancelled in R (ghost)
    wire [WAYS*CODED_TAG_WIDTH-1:0] s1_coded_tags;                  // registered coded tags of all ways, WAYS*CODED_TAG_WIDTH = 228 bits
    wire [WAYS*CODED_LINE_WIDTH-1:0] s1_coded_lines;                     // registered coded lines of all ways, WAYS*CODED_LINE_WIDTH = 2304 bits
    wire [LINE_BYTES-1:0]           s1_store_byte_en;                   // 2g5-1: store byte enables of s1_req, made in R (u_bank_r -> u_bank_s1), 64 bits
    // ---- from u_bank_s1 (stage S1) ----
    wire                    refill_held;                       // the refill token in S1 is held (no victim-cache slot)
    wire                    reservation_clear_valid;              // a snoop or an eviction clears the reservation of reservation_clear_line
    wire [LINE_ADDR_WIDTH-1:0]  reservation_clear_line;               // that line, 58 bits
    wire                    clear_line_is_s2_line;             // CB-3: reservation_clear_line == s2_line_addr (u_bank_s1 -> u_reservation_unit)
    wire                    clear_line_is_reservation;            // CB-3: reservation_clear_line == reservation line (u_bank_s1 -> u_reservation_unit)
    wire [S2_WAY_COPIES*WAYS-1:0]    s2_way_onehot_copy;  // CB-3: 12 registered one-hot copies of s2_write_way (u_bank_s1 -> u_bank_s2), 48 bits
    wire [GRANULES*MSHR_ENTRIES-1:0] s2_mshr_id_onehot_copy;  // CB-3: 8 registered one-hot copies of s2_mshr_id (u_bank_s1 -> u_mshr), 64 bits
    wire [KIND_SNOOP:KIND_LSU]             s2_kind_onehot_copy; // CB-4c: bit k = (s2_valid && s2_kind == k), registered (u_bank_s1 -> u_bank_s2), 4 bits
    wire [S2_LIVE_COPIES-1:0]        s2_live_copy;        // CB-4c: 10 registered copies of s2_live (u_bank_s1 -> u_bank_s2), 10 bits
    wire                    s2_valid;                     // stage S2 holds an operation
    wire [1:0]              s2_kind;                      // its kind
    wire [SEAT_IDX_WIDTH-1:0]       s2_seat;                      // its tracker entry, 3 bits
    wire [REQ_WIDTH-1:0]        s2_req;                       // its request packet, 148 bits
    wire [MSHR_ID_WIDTH-1:0]    s2_mshr_id;                       // MSHR entry of the refill token being installed, 3 bits
    wire [LINE_ADDR_WIDTH-1:0]  s2_line_addr;                      // its line address, 58 bits
    wire                    s2_snp_inv;                      // snoop: 1 = invalidate
    wire [SNP_BUF_IDX_WIDTH-1:0]     s2_snp_id;                       // snoop buffer entry, 1 bit
    wire                    s2_hit;                       // the CPU request was a served cache hit in S1
    wire                    s2_sc_fail;                    // an SC whose reservation check failed in S1
    wire                    s2_snp_hit;                   // snoop: the tags hit
    wire                    s2_snp_hands_data;                      // snoop: the line was M, its data is handed over
    wire [WAY_WIDTH-1:0]        s2_way;                       // the way used in S1, 2 bits
    wire                    s2_token_held;                      // the refill / maintenance token was held in S1
    wire                    s2_refill_is_swap;                      // the refill is a swap back from the victim cache
    wire                    s2_kill;                      // the fresh request was cancelled in R
    wire [WAYS*WRITE_DATA_WIDTH-1:0] s2_load_words;            // the load word of every way, WAYS*64 = 256 bits
    wire [WAYS*LINE_WIDTH-1:0]  s2_lines;                     // the lines of all ways, 2048 bits
    wire [WAYS*TAG_WIDTH-1:0]   s2_tags;                      // the raw tags of all ways, 200 bits
    wire [LINE_BYTES-1:0]   s2_store_byte_en;                     // byte enables of a store hit, LINE_BYTES = 64 bits
    wire [LINE_WIDTH-1:0]       s2_store_line_data;                    // store data at its byte position, LINE_WIDTH = 512 bits
    wire                    s2_victim_wb_pend;                    // the victim is a flush/clean line
    wire                    s2_victim_valid;                    // a line is being evicted
    wire                    s2_victim_dirty;                    // ... dirty
    wire                    s2_victim_shared;                   // ... shared
    wire [LINE_ADDR_WIDTH-1:0]  s2_victim_line_addr;                     // ... its line address, 58 bits
    wire [VC_ID_WIDTH-1:0]      s2_victim_vc_slot;                      // victim-cache slot that takes it, VC_ID_WIDTH = 3 bits
    wire                    s2_tag_hit;                   // the tags hit (prefetch decision)
    wire                    s2_pf_hit;                    // a demand hit used a prefetched line
    wire                    s2_tag_blocked;               // the CPU request was blocked by a tag ECC error
    wire [WAYS*GRANULES*DATA_HAMMING_WIDTH-1:0] s2_data_syndrome;     // data syndromes of all ways and granules, 224 bits
    wire [WAYS*GRANULES-1:0] s2_data_granule_correctable;                 // correctable per way and granule, 32 bits
    wire [WAYS-1:0]         s2_data_way_correctable;                   // per way: some granule correctable, 4 bits
    wire [WAYS-1:0]         s2_data_way_uncorrectable;                   // per way: some granule uncorrectable, 4 bits
    wire [WAYS*TAG_HAMMING_WIDTH-1:0] s2_tag_syndrome;                // tag syndromes of all ways, 24 bits
    wire [WAYS-1:0]         s2_tag_correctable;                    // per way: tag correctable and valid, 4 bits
    wire [WAYS-1:0]         s2_tag_uncorrectable;                    // per way: tag uncorrectable and valid, 4 bits
    wire [STORED_CHECK_WIDTH-1:0] s2_stored_check;            // CB-6: stored check bits of all ways (u_bank_s1 -> u_bank_s2), 256 bits
    // ---- from u_bank_s2 (stage S2) ----
    wire                    s2_refill_install;                    // the refill installs (line + tag write) this cycle
    wire                    s2_maintenance_valid;                     // a flush/clean token is in S2
    wire                    s2_line_wr;                     // a line is written now (merged store line or corrected line)
    wire                    s2_tag_scrub_wr;                // a corrected tag is written now
    wire [WAY_WIDTH-1:0]        s2_write_way;                 // the way of the S2 write, 2 bits
    wire [WAYS-1:0]         s2_write_way_onehot;          // CB-3: the same way, one-hot (u_bank_s2 -> u_bank_r), 4 bits
    wire [LINE_WIDTH-1:0]       s2_store_or_refill_line;      // CB-6: the S2 store / refill line to encode (u_bank_s2 -> u_bank_r), 512 bits
    wire [SCRUB_CHECK_WIDTH-1:0] s2_store_or_refill_check;    // 2g5-2: its check bits, encoded in u_bank_s2 (u_bank_s2 -> u_bank_r), 64 bits
    wire [LINE_BYTES-1:0]       s2_new_byte_sel;              // 2g5-2: live && store byte enable, per byte (u_bank_s1 -> u_bank_s2), 64 bits
    wire [LINE_BYTES-1:0]       s2_keep_byte_sel;             // 2g5-2: live && !store byte enable, per byte (u_bank_s1 -> u_bank_s2), 64 bits
    wire [GRANULES*WAYS-1:0]    s2_keep_way_sel;              // 2g5-2: way select of the kept bytes, per granule (u_bank_s1 -> u_bank_s2), 32 bits
    wire [LINE_WIDTH-1:0]       s2_scrub_line;                   // CB-6: the corrected line of a scrub (u_bank_s2 -> u_bank_r), 512 bits
    wire [SCRUB_CHECK_WIDTH-1:0] s2_scrub_check;              // CB-6: its check bits, from the stored ones (u_bank_s2 -> u_bank_r), 64 bits
    wire [GRANULES-1:0]     s2_scrub_granule_mask;         // CB-6: 1 = the S2 write is a scrub, per granule (u_bank_s2 -> u_bank_r), 8 bits
    wire [TAG_WIDTH-1:0]        s2_write_tag;                 // the tag S2 writes, TAG_WIDTH = 50 bits
    wire [TAG_HAMMING_WIDTH:0]  s2_write_tag_check;           // 2g5-3: its check bits, encoded in u_bank_s2 (u_bank_s2 -> u_bank_r), 7 bits
    wire                    s2_needs_unique;                      // the request needs the line in E / M
    wire                    s2_is_amo;                      // the request is a one-request AMO
    wire                    s2_allocate_is_write;            // an MSHR allocation is a write
    wire                    s2_allocate_no_response;         // the MSHR fetches without answering
    wire                    s2_allocate_is_pf;         // the MSHR allocation is a prefetch
    wire [LINE_WIDTH-1:0]       s2_used_way_line;                       // the line of the way used in S1, 512 bits
    wire                    s2_action_valid;                    // the CPU request in S2 waits, re-issues or was handed to a miss unit
    wire [2:0]              s2_action_code;                     // ACT_* (l1d_encodings.vh)
    wire [WAIT_ID_WIDTH-1:0]        s2_action_wait_id;                       // MSHR entry or victim slot it waits for, WAIT_ID_WIDTH = 3 bits
    wire                    s2_rsp_valid;                      // the CPU request in S2 answers now
    wire [RSP_WIDTH-1:0]       s2_rsp_packet;                       // its response packet, RSP_WIDTH = 74 bits
    wire                    mshr_allocate, mshr_allocate_swap;              // allocate an MSHR entry; as a swap from the victim cache
    wire                    vc_swap_start;                      // start the swap on victim-cache slot vc_hit_slot
    wire                    nc_allocate;                      // queue the request in the non-cacheable unit
    wire                    s2_lr_completed, s2_sc_completed, s2_write_completed;          // reservation events: LR / SC / cacheable write completed
    wire                    s2_amo_read_completed, s2_amo_write_completed;             // AMO read / write half completed (always 0 in this version)
    wire                    snp_action_valid;                // the snoop in S2 has a result
    wire [1:0]              snp_action_code;                 // SNP_ACTION_DONE / SNP_ACTION_WAIT_MSHR / SNP_ACTION_WAIT_VC
    wire [WAIT_ID_WIDTH-1:0]        snp_action_wait_id;                   // MSHR entry or victim slot the snoop waits for, 3 bits
    wire                    vc_snp_hit;                       // the snoop acts on a VALID victim-cache slot
    wire                    vc_insert;                       // insert a victim into the victim cache
    wire                    vc_release;                       // release a MOVING victim-cache slot
    wire                    s3_amo_valid;                     // S3 holds an AMO hit: it writes its line this cycle
    wire [LINE_ADDR_WIDTH-1:0]  s3_line_addr;                      // its line address, 58 bits
    wire [WAY_WIDTH-1:0]        s3_way;                       // its way, 2 bits
    wire [LINE_WIDTH-1:0]       s3_old_line;                       // the old line, 512 bits
    wire [LINE_BYTES-1:0]   s3_amo_byte_en;                        // bytes of the AMO word, 64 bits
    wire [OFFSET_WIDTH-1:0]     s3_amo_byte_offset;                       // byte offset of the AMO word, OFFSET_WIDTH = 6 bits
    wire [WRITE_DATA_WIDTH-1:0] s3_amo_new_word;                   // the AMO unit's result, 64 bits
    wire                    s2_train_sent;                // S2 sends the training record of the entry in S2 now
    // ---- from u_bank_s3 ----
    wire [LINE_WIDTH-1:0]       s3_merged_line;                    // the old line with the AMO result in place, 512 bits
    wire                    done_valid;                   // a response leaves the bank (unused since the tracker frees at S2)
    wire [SEAT_IDX_WIDTH-1:0]       done_seat;                    // that entry, 3 bits (unused)
    wire                    mshr_rsp_taken, nc_rsp_taken;       // the MSHR / NC answer is taken this cycle
    wire                    mshr_rd_ready, nc_rd_ready;       // the MSHR / NC read request is taken
    wire                    vc_wr_ready, nc_wr_ready;      // the victim-cache / NC write request is taken
    // ---- from the reservation unit ----
    wire                    sc_reservation_matches;                 // the reservation covers the line in S1 (SC check)
    wire                    amo_lock_valid, amo_lock_snoop_hold;         // a line is AMO-locked; a snoop to it must wait (never in this version)
    wire [LINE_ADDR_WIDTH-1:0]  amo_lock_line;                    // the locked line, 58 bits
    wire [LINE_ADDR_WIDTH-1:0]  reservation_line_addr;        // CB-3: the reservation line (u_reservation_unit flop -> u_bank_s1), 58 bits
    // ---- from the MSHR ----
    wire                    mshr_hit, mshr_can_allocate, mshr_hit_has_data;  // lookup of s2_line_addr: hit; an entry can be allocated; the entry holds data
    wire [MSHR_ID_WIDTH-1:0]    mshr_hit_entry_id, mshr_allocate_entry_id;           // the hit entry; the entry an allocation takes, 3 bits
    wire                    prefetch_can_allocate;                 // a prefetch may take an MSHR entry (flop)
    wire                    mshr_rd_valid, mshr_rd_unique;      // the MSHR offers a line read; wanted unique
    wire [LINE_ADDR_WIDTH-1:0]  mshr_rd_line_addr;                    // its line address, 58 bits
    wire [MSHR_ID_WIDTH-1:0]    mshr_rd_entry_id;                     // its MSHR entry, 3 bits
    wire                    mshr_rsp_valid;                 // an MSHR answer waits
    wire [RSP_WIDTH-1:0]       mshr_rsp_packet;                   // its packet, 74 bits
    wire [SEAT_IDX_WIDTH-1:0]       mshr_rsp_seat;                  // its entry, 3 bits
    wire                    refill_token_valid;                    // the MSHR offers a refill token
    wire [MSHR_ID_WIDTH-1:0]    refill_token_mshr_id;                       // its entry, 3 bits
    wire [LINE_ADDR_WIDTH-1:0]  refill_token_line_addr;                     // its line address, 58 bits
    wire [1:0]              install_state;                     // the entry being installed (refill token in S1): state to install
    wire                    install_is_swap;                      // ... it is a swap
    wire [VC_ID_WIDTH-1:0]      install_vc_slot;                      // ... its victim-cache slot, 3 bits
    wire                    install_is_pf;               // ... it is a prefetch (the installed line gets the pf bit)
    wire [LINE_WIDTH-1:0]       s2_install_line_data;                      // the line of the entry being installed (S2), 512 bits
    wire                    mshr_busy;                    // some MSHR entry is busy
    wire [MSHR_ENTRIES-1:0] mshr_freed;                   // one pulse per MSHR entry that became free, MSHR_ENTRIES = 8 bits
    // ---- from the non-cacheable queue ----
    wire                    nc_can_allocate;                       // the NC queue can take a request
    wire                    nc_rd_valid, nc_wr_valid;       // it offers a read / a write
    wire [ADDR_WIDTH-1:0]       nc_rd_addr, nc_wr_addr;         // their byte addresses, ADDR_WIDTH = 64 bits
    wire [2:0]              nc_rd_size, nc_wr_size;         // their sizes
    wire [AXI_DATA_WIDTH-1:0]   nc_wr_data;                    // the write beat, AXI_DATA_WIDTH = 128 bits
    wire [AXI_STROBE_WIDTH-1:0]   nc_wr_strobe;                    // its strobes, AXI_STROBE_WIDTH = 16 bits
    wire                    nc_rsp_valid;                 // an NC answer waits
    wire [RSP_WIDTH-1:0]       nc_rsp_packet;                   // its packet, 74 bits
    wire [SEAT_IDX_WIDTH-1:0]       nc_rsp_seat;                  // its entry, 3 bits
    wire                    nc_empty;                     // the NC queue is empty
    wire                    nc_freed;                     // an NC place became free (wake-up)
    // ---- from the victim cache ----
    wire                    vc_hit, vc_hit_dirty, vc_hit_shared;  // lookup of s2_line_addr: hit; the line is dirty; shared
    wire [VC_ID_WIDTH-1:0]      vc_hit_slot;                      // the hit slot, 3 bits
    wire [2:0]              vc_hit_slot_state;                     // its state (VC_SLOT_VALID / VC_SLOT_WB_PEND / VC_SLOT_MOVING)
    wire [LINE_WIDTH-1:0]       vc_hit_line_data;                      // its line, 512 bits
    wire                    vc_has_free_slot;                     // a slot is free for a victim
    wire [VC_ID_WIDTH-1:0]      vc_free_slot;                   // its number, 3 bits
    wire                    vc_wr_valid;                  // the victim cache offers a writeback
    wire [LINE_ADDR_WIDTH-1:0]  vc_wr_line_addr;                   // its line address, 58 bits
    wire [VC_ID_WIDTH-1:0]      vc_wr_slot_id;                    // its slot, 3 bits
    wire [LINE_WIDTH-1:0]       vc_wr_data;                   // its line, 512 bits
    wire                    vc_empty;                     // all slots are free
    wire [VC_SLOTS-1:0]     vc_freed;                     // one pulse per slot that became free, VC_SLOTS = 8 bits
    wire [VC_SLOTS-1:0]     vc_writeback_pending_mask;    // cache_v7 R2: slot is WBPEND (no write-back ack yet), 8 bits
    wire [VC_SLOTS*LINE_ADDR_WIDTH-1:0] vc_slot_line_addr_flat;  // cache_v7 R2: line of every slot, 8 x 58 bits (snoop hold)
    // ---- from the flush / clean walker ----
    wire                    maintenance_token_valid;                     // a flush/clean token is offered
    wire [INDEX_WIDTH-1:0]      maintenance_token_set;                       // its set, 6 bits
    wire [WAY_WIDTH-1:0]        maintenance_token_way;                       // its way, 2 bits
    wire                    maintenance_token_is_flush;                        // 0 = clean, 1 = flush
    wire                    vc_drain;                     // the victim cache must write back its dirty lines now
    // ---- cache_v5 C-20: vector store data places and the vector line answer ----
    wire                    vector_slot_free;                // a vector data place is free (internal copy of the output)
    wire [VECTOR_SLOT_IDX_WIDTH-1:0]   vector_write_slot;               // the lowest free place, VECTOR_SLOT_IDX_WIDTH = 1 bit
    wire                    vector_write_valid;              // a vector store is allocated now: its line goes into vector_write_slot
    wire [VECTOR_SLOT_IDX_WIDTH-1:0]   vector_read_slot;                // the place of the vector store in S1, 1 bit
    wire [LINE_WIDTH-1:0]       vector_read_line_data;           // its line, 512 bits
    wire                    vector_release_valid;            // the vector store in S2 wrote its line: free its place
    wire [VECTOR_SLOT_IDX_WIDTH-1:0]   vector_release_slot;             // that place, 1 bit
    wire [LINE_WIDTH-1:0]       s2_line_answer;               // the line a vector load answers with, 512 bits

    // fields of the CPU request in S2, taken out of its packet for the miss units (wires only)
    wire [ADDR_WIDTH-1:0]           s2_addr;                  // byte address, 64 bits
    wire [OFFSET_WIDTH-1:0]         s2_byte_offset;                   // byte offset in the line, 6 bits
    wire [ACCESS_SIZE_WIDTH-1:0]    s2_access_size;                  // access size, 2 bits
    wire [MASTER_ID_WIDTH-1:0]   s2_master_id;                 // master id, 2 bits
    wire [ROB_IDX_WIDTH-1:0]         s2_rob_idx;                   // ROB index, 3 bits
    wire [PORT_IDX_WIDTH-1:0]           s2_port;                  // request port, PORT_IDX_WIDTH = 2 bits
    wire [WRITE_DATA_WIDTH-1:0] s2_store_data;                 // store data / AMO operand, 64 bits
    assign s2_addr  = s2_req[REQ_ADDR_LSB +: ADDR_WIDTH];
    assign s2_byte_offset   = s2_addr[OFFSET_WIDTH-1:0];
    assign s2_access_size  = s2_req[REQ_SIZE_LSB +: ACCESS_SIZE_WIDTH];
    assign s2_master_id = s2_req[REQ_MASTER_ID_LSB +: MASTER_ID_WIDTH];
    assign s2_rob_idx   = s2_req[REQ_ROB_IDX_LSB +: ROB_IDX_WIDTH];
    assign s2_port  = s2_req[REQ_PORT_LSB +: PORT_IDX_WIDTH];
    assign s2_store_data = s2_req[REQ_DATA_LSB +: WRITE_DATA_WIDTH];
    // the shared memory beats and responses, split for the cacheable and the non-cacheable units
    wire axi_read_beat_cacheable;                         // a read beat for the MSHR
    wire axi_read_beat_nc;                                // a read beat for the NC queue
    wire axi_write_rsp_nc;                               // a write response for the NC queue
    wire axi_write_rsp_cacheable;                        // a write response for the victim cache
    assign axi_read_beat_cacheable  = axi_read_data_valid  && !axi_read_data_non_cacheable;
    assign axi_read_beat_nc         = axi_read_data_valid  &&  axi_read_data_non_cacheable;
    assign axi_write_rsp_nc        = axi_write_rsp_valid &&  axi_write_rsp_non_cacheable;
    assign axi_write_rsp_cacheable = axi_write_rsp_valid && !axi_write_rsp_non_cacheable;

    // ======================================================================
    // cache_v5 C-20: vector store data places (written at the bank door, read in S1, freed in S2) and the line answer
    // ======================================================================
    l1d_vec_store_buf #(`L1D_PARAMS_PASS, .BANK_ID(BANK_ID)) u_vector_store_buf (
        .clk             (clk),
        .rst             (rst),
        .write_valid     (vector_write_valid),
        .write_line_data (lsu_request_line_data),
        .slot_available  (vector_slot_free),
        .write_slot      (vector_write_slot),
        .read_slot       (vector_read_slot),
        .read_line_data  (vector_read_line_data),
        .release_valid   (vector_release_valid),
        .release_slot    (vector_release_slot)
    );
    assign vector_slot_available = vector_slot_free;
    // the line a vector load answers with leaves beside the response packet (only the VPU port's merger keeps it)
    assign lsu_response_line_data = s2_line_answer;

    // ======================================================================
    // The five stage modules
    // ======================================================================
    l1d_bank_s0 #(`L1D_PARAMS_PASS, .BANK_ID(BANK_ID)) u_bank_s0 (
        .clk                           (clk),
        .rst                           (rst),
        .arrival_request_0             (arrival_request_0),
        .arrival_request_1             (arrival_request_1),
        .arrival_request_2             (arrival_request_2),
        .arrival_request_3             (arrival_request_3),
        .arrival_packet_0              (arrival_packet_0),
        .arrival_packet_1              (arrival_packet_1),
        .arrival_packet_2              (arrival_packet_2),
        .arrival_packet_3              (arrival_packet_3),
        .arrival_pc_0                  (arrival_pc_0),
        .arrival_pc_1                  (arrival_pc_1),
        .arrival_pc_2                  (arrival_pc_2),
        .arrival_pc_3                  (arrival_pc_3),
        .drain_request                 (drain_request),
        .drain_packet                  (drain_packet),
        .drain_pc                      (drain_pc),
        .arrival_allocated_0           (arrival_allocated_0),
        .arrival_allocated_1           (arrival_allocated_1),
        .arrival_allocated_2           (arrival_allocated_2),
        .arrival_allocated_3           (arrival_allocated_3),
        .drain_allocated               (drain_allocated),
        .tracker_free_cnt          (tracker_free_cnt),
        .lsu_response_fifo_free_0      (lsu_response_fifo_free_0),
        .lsu_response_fifo_free_1      (lsu_response_fifo_free_1),
        .lsu_response_fifo_free_2      (lsu_response_fifo_free_2),
        .lsu_response_fifo_free_3      (lsu_response_fifo_free_3),
        .lsu_response_fifo_free_next_0 (lsu_response_fifo_free_next_0),
        .lsu_response_fifo_free_next_1 (lsu_response_fifo_free_next_1),
        .lsu_response_fifo_free_next_2 (lsu_response_fifo_free_next_2),
        .lsu_response_fifo_free_next_3 (lsu_response_fifo_free_next_3),
        .snoop_request_valid           (snoop_request_valid),
        .snoop_request_line_addr       (snoop_request_line_addr),
        .snoop_request_invalidate      (snoop_request_invalidate),
        .snoop_request_ready           (snoop_request_ready),
        .snoop_response_fifo_free      (snoop_response_fifo_free),
        .prefetch_request_valid        (prefetch_request_valid),
        .prefetch_request_line_addr    (prefetch_request_line_addr),
        .prefetch_request_unique       (prefetch_request_unique),
        .prefetch_request_ready        (prefetch_request_ready),
        .refill_handover_busy          (refill_handover_busy),
        .s1_valid (s1_valid), .s1_kind (s1_kind), .s1_req (s1_req),
        .s2_valid (s2_valid), .s2_kind (s2_kind), .s2_req (s2_req), .s2_hit (s2_hit),
        .s2_snp_id (s2_snp_id), .s2_line_addr (s2_line_addr), .s2_seat (s2_seat), .s2_kill (s2_kill), .s2_answered (s2_rsp_valid),
        .s2_action_valid (s2_action_valid), .s2_action_code (s2_action_code), .s2_action_wait_id (s2_action_wait_id),
        .snp_action_valid (snp_action_valid), .snp_action_code (snp_action_code), .snp_action_wait_id (snp_action_wait_id),
        .s2_train_sent (s2_train_sent), .s2_seat_trained (s2_seat_trained), .s2_seat_pc (s2_seat_pc),
        .s3_amo_valid (s3_amo_valid),
        .amo_lock_valid (amo_lock_valid), .amo_lock_snoop_hold (amo_lock_snoop_hold), .amo_lock_line (amo_lock_line), .s2_amo_read_completed (s2_amo_read_completed),
        .refill_token_valid (refill_token_valid), .refill_token_mshr_id (refill_token_mshr_id), .refill_token_line_addr (refill_token_line_addr),
        .maintenance_token_valid (maintenance_token_valid), .maintenance_token_set (maintenance_token_set), .maintenance_token_way (maintenance_token_way), .maintenance_token_is_flush (maintenance_token_is_flush),
        .mshr_rsp_valid (mshr_rsp_valid), .nc_rsp_valid (nc_rsp_valid),
        .mshr_freed (mshr_freed), .vc_freed (vc_freed), .nc_freed (nc_freed),
        .vc_writeback_pending_mask (vc_writeback_pending_mask), .vc_slot_line_addr_flat (vc_slot_line_addr_flat),   // cache_v7 R2
        .sram_read_en (sram_read_en), .sram_read_set (sram_read_set), .refill_token_gnt (refill_token_gnt), .maintenance_token_gnt (maintenance_token_gnt),
        .r_valid (r_valid), .r_kind (r_kind), .r_seat (r_seat), .r_req (r_req), .r_fresh_issue (r_fresh_issue), .r_mshr_id (r_mshr_id),
        .r_line_addr (r_line_addr), .r_maintenance_way (r_maintenance_way), .r_maintenance_is_flush (r_maintenance_is_flush), .r_snp_inv (r_snp_inv), .r_snp_id (r_snp_id), .r_seat_dependencies (r_seat_dependencies),
        .tracker_empty (tracker_empty), .miss_rsp_push_ok (miss_rsp_push_ok), .own_response_push_port (own_response_push_port),
        .vector_slot_available (vector_slot_free), .vector_write_slot (vector_write_slot), .vector_write_valid (vector_write_valid)
    );

    l1d_bank_r #(`L1D_PARAMS_PASS, .BANK_ID(BANK_ID)) u_bank_r (
        .clk (clk), .rst (rst),
        .sram_read_en (sram_read_en), .sram_read_set (sram_read_set),
        .r_valid (r_valid), .r_kind (r_kind), .r_seat (r_seat), .r_req (r_req), .r_fresh_issue (r_fresh_issue), .r_mshr_id (r_mshr_id),
        .r_line_addr (r_line_addr), .r_maintenance_way (r_maintenance_way), .r_maintenance_is_flush (r_maintenance_is_flush), .r_snp_inv (r_snp_inv), .r_snp_id (r_snp_id),
        .r_seat_dependencies (r_seat_dependencies),
        .s2_refill_install (s2_refill_install), .s2_line_wr (s2_line_wr), .s2_tag_scrub_wr (s2_tag_scrub_wr), .s2_write_way (s2_write_way),
        .s2_write_way_onehot (s2_write_way_onehot),                                                 // CB-3
        .s2_line_addr (s2_line_addr),
        .s2_store_or_refill_line (s2_store_or_refill_line), .s2_store_or_refill_check (s2_store_or_refill_check),   // 2g5-2
        .s2_scrub_line (s2_scrub_line),                                                                 // CB-6
        .s2_scrub_check (s2_scrub_check), .s2_scrub_granule_mask (s2_scrub_granule_mask),                 // CB-6
        .s2_write_tag (s2_write_tag), .s2_write_tag_check (s2_write_tag_check),   // 2g5-3
        .s3_amo_valid (s3_amo_valid), .s3_way (s3_way), .s3_line_addr (s3_line_addr), .s3_merged_line (s3_merged_line),
        .s1_valid (s1_valid), .s1_kind (s1_kind), .s1_seat (s1_seat), .s1_req (s1_req), .s1_mshr_id (s1_mshr_id),
        .s1_line_addr (s1_line_addr), .s1_maintenance_way (s1_maintenance_way), .s1_maintenance_is_flush (s1_maintenance_is_flush), .s1_snp_inv (s1_snp_inv), .s1_snp_id (s1_snp_id),
        .s1_kill (s1_kill), .s1_coded_tags (s1_coded_tags), .s1_coded_lines (s1_coded_lines),
        .s1_store_byte_en (s1_store_byte_en)                                                      // 2g5-1
    );

    l1d_bank_s1 #(`L1D_PARAMS_PASS, .BANK_ID(BANK_ID)) u_bank_s1 (
        .clk (clk), .rst (rst),
        .s1_valid (s1_valid), .s1_kind (s1_kind), .s1_seat (s1_seat), .s1_req (s1_req), .s1_mshr_id (s1_mshr_id),
        .s1_line_addr (s1_line_addr), .s1_maintenance_way (s1_maintenance_way), .s1_maintenance_is_flush (s1_maintenance_is_flush), .s1_snp_inv (s1_snp_inv), .s1_snp_id (s1_snp_id),
        .s1_kill (s1_kill), .s1_coded_tags (s1_coded_tags), .s1_coded_lines (s1_coded_lines),
        .s1_store_byte_en (s1_store_byte_en),                                                     // 2g5-1
        .r_line_addr (r_line_addr),                                                               // 2g5-2
        .amo_lock_valid (amo_lock_valid), .amo_lock_line (amo_lock_line),
        .install_state (install_state), .install_is_swap (install_is_swap), .install_vc_slot (install_vc_slot), .install_is_pf (install_is_pf),
        .vc_has_free_slot (vc_has_free_slot), .vc_free_slot (vc_free_slot),
        .sc_reservation_matches (sc_reservation_matches), .reservation_line_addr (reservation_line_addr),          // CB-3
        .refill_held (refill_held), .reservation_clear_valid (reservation_clear_valid), .reservation_clear_line (reservation_clear_line),
        .clear_line_is_s2_line (clear_line_is_s2_line), .clear_line_is_reservation (clear_line_is_reservation),          // CB-3
        .vector_read_slot (vector_read_slot), .vector_read_line_data (vector_read_line_data),
        .s2_valid (s2_valid), .s2_kind (s2_kind), .s2_seat (s2_seat), .s2_req (s2_req), .s2_mshr_id (s2_mshr_id),
        .s2_line_addr (s2_line_addr), .s2_snp_inv (s2_snp_inv), .s2_snp_id (s2_snp_id),
        .s2_hit (s2_hit), .s2_sc_fail (s2_sc_fail), .s2_snp_hit (s2_snp_hit), .s2_snp_hands_data (s2_snp_hands_data), .s2_way (s2_way),
        .s2_token_held (s2_token_held), .s2_refill_is_swap (s2_refill_is_swap), .s2_kill (s2_kill),
        .s2_load_words (s2_load_words), .s2_lines (s2_lines), .s2_store_byte_en (s2_store_byte_en), .s2_store_line_data (s2_store_line_data),
        .s2_victim_wb_pend (s2_victim_wb_pend), .s2_victim_valid (s2_victim_valid), .s2_victim_dirty (s2_victim_dirty), .s2_victim_shared (s2_victim_shared),
        .s2_victim_line_addr (s2_victim_line_addr), .s2_victim_vc_slot (s2_victim_vc_slot),
        .s2_tag_hit (s2_tag_hit), .s2_pf_hit (s2_pf_hit),
        .s2_data_syndrome (s2_data_syndrome), .s2_data_granule_correctable (s2_data_granule_correctable), .s2_data_way_correctable (s2_data_way_correctable), .s2_data_way_uncorrectable (s2_data_way_uncorrectable),
        .s2_stored_check (s2_stored_check),                                                   // CB-6
        .s2_tag_syndrome (s2_tag_syndrome), .s2_tag_correctable_raw (), .s2_tag_correctable (s2_tag_correctable), .s2_tag_uncorrectable (s2_tag_uncorrectable),
        .s2_tag_blocked (s2_tag_blocked), .s2_tags (s2_tags),
        .s2_way_onehot_copy (s2_way_onehot_copy), .s2_mshr_id_onehot_copy (s2_mshr_id_onehot_copy),  // CB-3
        .s2_kind_onehot_copy (s2_kind_onehot_copy), .s2_live_copy (s2_live_copy),            // CB-4c
        .s2_new_byte_sel (s2_new_byte_sel), .s2_keep_byte_sel (s2_keep_byte_sel), .s2_keep_way_sel (s2_keep_way_sel)   // 2g5-2
    );

    l1d_bank_s2 #(`L1D_PARAMS_PASS, .BANK_ID(BANK_ID)) u_bank_s2 (
        .clk (clk), .rst (rst),
        .s2_valid (s2_valid), .s2_kind (s2_kind), .s2_seat (s2_seat), .s2_req (s2_req), .s2_mshr_id (s2_mshr_id),
        .s2_line_addr (s2_line_addr), .s2_snp_inv (s2_snp_inv),
        .s2_hit (s2_hit), .s2_sc_fail (s2_sc_fail), .s2_snp_hit (s2_snp_hit), .s2_snp_hands_data (s2_snp_hands_data), .s2_way (s2_way),
        .s2_token_held (s2_token_held), .s2_refill_is_swap (s2_refill_is_swap), .s2_kill (s2_kill),
        .s2_way_onehot_copy (s2_way_onehot_copy),                                             // CB-3
        .s2_kind_onehot_copy (s2_kind_onehot_copy), .s2_live_copy (s2_live_copy),             // CB-4c
        .s2_new_byte_sel (s2_new_byte_sel), .s2_keep_byte_sel (s2_keep_byte_sel), .s2_keep_way_sel (s2_keep_way_sel),  // 2g5-2
        .s2_load_words (s2_load_words), .s2_lines (s2_lines), .s2_tags (s2_tags), .s2_store_byte_en (s2_store_byte_en), .s2_store_line_data (s2_store_line_data),
        .s2_victim_wb_pend (s2_victim_wb_pend), .s2_victim_valid (s2_victim_valid), .s2_victim_dirty (s2_victim_dirty), .s2_victim_shared (s2_victim_shared),
        .s2_victim_line_addr (s2_victim_line_addr), .s2_victim_vc_slot (s2_victim_vc_slot),
        .s2_tag_hit (s2_tag_hit), .s2_pf_hit (s2_pf_hit), .s2_tag_blocked (s2_tag_blocked),
        .s2_data_syndrome (s2_data_syndrome), .s2_data_granule_correctable (s2_data_granule_correctable), .s2_data_way_correctable (s2_data_way_correctable), .s2_data_way_uncorrectable (s2_data_way_uncorrectable),
        .s2_stored_check (s2_stored_check),                                                   // CB-6
        .s2_tag_syndrome (s2_tag_syndrome), .s2_tag_correctable (s2_tag_correctable), .s2_tag_uncorrectable (s2_tag_uncorrectable),
        .s2_seat_trained (s2_seat_trained), .s2_seat_pc (s2_seat_pc),
        .s2_install_line_data (s2_install_line_data),
        .mshr_hit (mshr_hit), .mshr_hit_entry_id (mshr_hit_entry_id), .mshr_hit_has_data (mshr_hit_has_data), .mshr_can_allocate (mshr_can_allocate), .mshr_allocate_entry_id (mshr_allocate_entry_id),
        .prefetch_can_allocate (prefetch_can_allocate),
        .vc_hit (vc_hit), .vc_hit_slot (vc_hit_slot), .vc_hit_slot_state (vc_hit_slot_state), .vc_hit_line_data (vc_hit_line_data), .vc_hit_dirty (vc_hit_dirty),
        .nc_can_allocate (nc_can_allocate),
        .s2_refill_install (s2_refill_install), .s2_maintenance_valid (s2_maintenance_valid), .s2_line_wr (s2_line_wr), .s2_tag_scrub_wr (s2_tag_scrub_wr),
        .s2_write_way (s2_write_way), .s2_write_way_onehot (s2_write_way_onehot),            // CB-3
        .s2_store_or_refill_line (s2_store_or_refill_line), .s2_store_or_refill_check (s2_store_or_refill_check),   // 2g5-2
        .s2_scrub_line (s2_scrub_line),                                                                 // CB-6
        .s2_scrub_check (s2_scrub_check), .s2_scrub_granule_mask (s2_scrub_granule_mask),                 // CB-6
        .s2_write_tag (s2_write_tag), .s2_write_tag_check (s2_write_tag_check),   // 2g5-3
        .s2_needs_unique (s2_needs_unique), .s2_is_amo (s2_is_amo), .s2_allocate_is_write (s2_allocate_is_write),
        .s2_allocate_no_response (s2_allocate_no_response), .s2_allocate_is_pf (s2_allocate_is_pf),
        .s2_line_answer (s2_line_answer), .vector_release_valid (vector_release_valid), .vector_release_slot (vector_release_slot),
        .s2_used_way_line (s2_used_way_line),
        .s2_action_valid (s2_action_valid), .s2_action_code (s2_action_code), .s2_action_wait_id (s2_action_wait_id),
        .s2_rsp_valid (s2_rsp_valid), .s2_rsp_packet (s2_rsp_packet),
        .mshr_allocate (mshr_allocate), .mshr_allocate_swap (mshr_allocate_swap), .vc_swap_start (vc_swap_start), .nc_allocate (nc_allocate),
        .s2_lr_completed (s2_lr_completed), .s2_sc_completed (s2_sc_completed), .s2_write_completed (s2_write_completed), .s2_amo_read_completed (s2_amo_read_completed), .s2_amo_write_completed (s2_amo_write_completed),
        .reservation_event_pulse (reservation_event_pulse),
        .snoop_response_valid (snoop_response_valid), .snoop_response_packet (snoop_response_packet),
        .snp_action_valid (snp_action_valid), .snp_action_code (snp_action_code), .snp_action_wait_id (snp_action_wait_id),
        .vc_snp_hit (vc_snp_hit), .vc_insert (vc_insert), .vc_release (vc_release),
        .s3_amo_valid (s3_amo_valid), .s3_line_addr (s3_line_addr), .s3_way (s3_way), .s3_old_line (s3_old_line),
        .s3_amo_byte_en (s3_amo_byte_en), .s3_amo_byte_offset (s3_amo_byte_offset), .s3_amo_new_word (s3_amo_new_word),
        .s2_train_sent (s2_train_sent), .train_valid (train_valid), .train_port (train_port), .train_pc (train_pc),
        .train_addr (train_addr), .train_triple_offset (train_triple_offset), .train_is_store (train_is_store), .train_miss (train_miss),
        .train_pf_hit (train_pf_hit), .train_no_train (train_no_train),
        .evict_valid (evict_valid), .evict_line_addr (evict_line_addr),
        .pf_feedback_valid (pf_feedback_valid), .pf_feedback_line_addr (pf_feedback_line_addr), .pf_feedback_result (pf_feedback_result),
        .ecc_correctable (ecc_correctable), .ecc_uncorrectable (ecc_uncorrectable)
    );

    l1d_bank_s3 #(`L1D_PARAMS_PASS, .BANK_ID(BANK_ID)) u_bank_s3 (
        .clk (clk), .rst (rst),
        .s3_old_line (s3_old_line), .s3_amo_byte_en (s3_amo_byte_en), .s3_amo_byte_offset (s3_amo_byte_offset), .s3_amo_new_word (s3_amo_new_word), .s3_merged_line (s3_merged_line),
        .s2_rsp_valid (s2_rsp_valid), .s2_rsp_packet (s2_rsp_packet), .s2_seat (s2_seat),
        .mshr_rsp_valid (mshr_rsp_valid), .mshr_rsp_packet (mshr_rsp_packet), .mshr_rsp_seat (mshr_rsp_seat), .mshr_rsp_taken (mshr_rsp_taken),
        .nc_rsp_valid (nc_rsp_valid), .nc_rsp_packet (nc_rsp_packet), .nc_rsp_seat (nc_rsp_seat), .nc_rsp_taken (nc_rsp_taken),
        .miss_rsp_push_ok (miss_rsp_push_ok), .lsu_response_fifo_free_0 (lsu_response_fifo_free_0), .lsu_response_fifo_free_1 (lsu_response_fifo_free_1),
        .lsu_response_fifo_free_2 (lsu_response_fifo_free_2), .lsu_response_fifo_free_3 (lsu_response_fifo_free_3),
        .lsu_response_valid (lsu_response_valid), .lsu_response_packet (lsu_response_packet), .own_response_push_port (own_response_push_port),
        .done_valid (done_valid), .done_seat (done_seat),
        .mshr_rd_valid (mshr_rd_valid), .mshr_rd_ready (mshr_rd_ready), .mshr_rd_line_addr (mshr_rd_line_addr), .mshr_rd_entry_id (mshr_rd_entry_id), .mshr_rd_unique (mshr_rd_unique),
        .nc_rd_valid (nc_rd_valid), .nc_rd_ready (nc_rd_ready), .nc_rd_addr (nc_rd_addr), .nc_rd_size (nc_rd_size),
        .vc_wr_valid (vc_wr_valid), .vc_wr_ready (vc_wr_ready), .vc_wr_line_addr (vc_wr_line_addr), .vc_wr_slot_id (vc_wr_slot_id), .vc_wr_data (vc_wr_data),
        .nc_wr_valid (nc_wr_valid), .nc_wr_ready (nc_wr_ready), .nc_wr_addr (nc_wr_addr), .nc_wr_size (nc_wr_size),
        .nc_wr_data (nc_wr_data), .nc_wr_strobe (nc_wr_strobe),
        .axi_read_req_valid (axi_read_req_valid), .axi_read_req_ready (axi_read_req_ready),
        .axi_read_req_addr (axi_read_req_addr), .axi_read_req_burst_len (axi_read_req_burst_len),
        .axi_read_req_size (axi_read_req_size), .axi_read_req_sub_id (axi_read_req_sub_id),
        .axi_read_req_non_cacheable (axi_read_req_non_cacheable), .axi_read_req_unique (axi_read_req_unique),
        .axi_write_req_valid (axi_write_req_valid), .axi_write_req_ready (axi_write_req_ready),
        .axi_write_req_addr (axi_write_req_addr), .axi_write_req_burst_len (axi_write_req_burst_len),
        .axi_write_req_size (axi_write_req_size), .axi_write_req_sub_id (axi_write_req_sub_id),
        .axi_write_req_non_cacheable (axi_write_req_non_cacheable), .axi_write_req_data (axi_write_req_data),
        .axi_write_req_strobe (axi_write_req_strobe)
    );

    // ======================================================================
    // Reservation (LR / SC) and AMO lock
    // ======================================================================
    // ---- RESERVATION (LR / SC) and AMO LOCK: l1d_reservation_unit. Evicting the reserved line clears the reservation (when enabled). ----
    l1d_reservation_unit #(`L1D_PARAMS_PASS) u_reservation_unit (
        .clk                    (clk),
        .rst                    (rst),
        .sc_check_line_addr     (s1_line_addr),
        .sc_reservation_matches (sc_reservation_matches),
        .s2_line_addr           (s2_line_addr),
        .s2_lr_completed        (s2_lr_completed),
        .s2_sc_completed        (s2_sc_completed),
        .s2_write_completed     (s2_write_completed),
        .s2_amo_read_completed  (s2_amo_read_completed),
        .s2_amo_read_was_hit    (s2_hit),
        .s2_amo_write_completed (s2_amo_write_completed),
        .s2_install_valid       (s2_refill_install),
        .s2_install_line_addr   (s2_line_addr),
        .s1_clear_valid         (reservation_clear_valid),        // a snoop in S1, or the eviction of a line (computed in u_bank_s1)
        .s1_clear_line_addr     (reservation_clear_line),         // CB-3: debug print and check only
        .clear_line_is_s2_line       (clear_line_is_s2_line),       // CB-3: the two compares of the clear line, made in u_bank_s1
        .clear_line_is_reservation      (clear_line_is_reservation),
        .maintenance_clear            (maintenance_start),
        .other_bank_reservation_clear   (other_bank_reservation_event),   // A2: an LR/SC in another bank ends this reservation
        .reservation_valid      (),
        .reservation_line_addr  (reservation_line_addr),  // CB-3: to u_bank_s1 (per-way clear compares)
        .amo_lock_valid         (amo_lock_valid),
        .amo_lock_snoop_hold    (amo_lock_snoop_hold),
        .amo_lock_line          (amo_lock_line),
        .amo_lock_timeout_pulse (amo_lock_timeout_pulse)
    );

    // ======================================================================
    // Miss units: MSHR, NC entries, victim cache, flush / clean
    // ======================================================================
    // ---- MISS UNITS: cacheable MSHR, non-cacheable queue, victim cache, flush/clean walker ----
    l1d_mshr #(`L1D_PARAMS_PASS) u_mshr (
        .clk                      (clk),
        .rst                      (rst),
        .lookup_line_addr_next    (s1_line_addr),              // TIMING OPT (CB-4): s1_line_addr becomes s2_line_addr at the next edge (no stall)
        .lookup_line_addr         (s2_line_addr),              // CB-4: read only by the simulation check in l1d_mshr
        .lookup_hit               (mshr_hit),
        .lookup_entry_id          (mshr_hit_entry_id),
        .lookup_entry_has_data    (mshr_hit_has_data),
        .allocate_valid           (mshr_allocate),
        .allocate_line_addr       (s2_line_addr),
        .allocate_is_swap         (mshr_allocate_swap),
        .allocate_swap_line_data  (vc_hit_line_data),
        .allocate_swap_dirty      (vc_hit_dirty),
        .allocate_swap_shared     (vc_hit_shared),
        .allocate_swap_vc_slot    (vc_hit_slot),
        .allocate_unique_read     (s2_needs_unique),
        .allocate_seat            (s2_seat),
        .allocate_is_write        (s2_allocate_is_write),                  // an AMO miss is fetched like a read (no operand merge)
        .allocate_no_response     (s2_allocate_no_response),               // an AMO / vector / prefetch miss is not answered by the MSHR
        .allocate_is_prefetch     (s2_allocate_is_pf),               // cache_v6: a prefetch entry (at most PF_MSHR_MAX busy)
        .allocate_access_size     (s2_access_size),
        .allocate_master_id       (s2_master_id),
        .allocate_rob_index       (s2_rob_idx),
        .allocate_port            (s2_port),                            // A2: the refill answer goes back to this port
        .allocate_byte_offset     (s2_byte_offset),
        .allocate_store_data      (s2_store_data),
        .can_allocate             (mshr_can_allocate),
        .allocate_entry_id        (mshr_allocate_entry_id),
        .prefetch_can_allocate    (prefetch_can_allocate),
        .axi_read_req_valid       (mshr_rd_valid),
        .axi_read_req_ready       (mshr_rd_ready),
        .axi_read_req_line_addr   (mshr_rd_line_addr),
        .axi_read_req_sub_id      (mshr_rd_entry_id),
        .axi_read_req_unique      (mshr_rd_unique),
        .axi_read_beat_valid      (axi_read_beat_cacheable),
        .axi_read_beat_sub_id     (axi_read_data_sub_id[MSHR_ID_WIDTH-1:0]),
        .axi_read_beat_data       (axi_read_data),
        .axi_read_beat_last       (axi_read_data_last),
        .axi_read_beat_error      (axi_read_data_error),
        .axi_read_beat_shared     (axi_read_data_shared),
        .axi_read_beat_dirty      (axi_read_data_dirty),                // L2 grant UD: the refilled line installs M (dirty)
        .response_valid           (mshr_rsp_valid),
        .response_packet          (mshr_rsp_packet),
        .response_seat            (mshr_rsp_seat),
        .response_taken           (mshr_rsp_taken),
        .refill_token_valid       (refill_token_valid),
        .refill_token_entry_id    (refill_token_mshr_id),
        .refill_token_line_addr   (refill_token_line_addr),
        .refill_token_granted     (refill_token_gnt),
        .s1_install_entry_id      (s1_mshr_id),
        .s1_install_state         (install_state),
        .s1_install_is_swap       (install_is_swap),
        .s1_install_vc_slot       (install_vc_slot),
        .s1_install_is_prefetch   (install_is_pf),
        .s2_install_entry_id      (s2_mshr_id),
        .s2_install_entry_onehot  (s2_mshr_id_onehot_copy),           // CB-3: one-hot copies of s2_mshr_id (u_bank_s1 flops)
        .s2_install_line_data     (s2_install_line_data),
        .s1_token_held_valid      (refill_held),
        .s1_token_held_entry_id   (s1_mshr_id),
        .s2_install_done_valid    (s2_refill_install),
        .s2_install_done_entry_id (s2_mshr_id),
        .any_entry_busy           (mshr_busy),
        .entry_freed_pulses       (mshr_freed)
    );

    // non-cacheable queue
    l1d_mshr_nc #(`L1D_PARAMS_PASS) u_mshr_nc (
        .clk                  (clk),
        .rst                  (rst),
        .allocate_valid       (nc_allocate),
        .allocate_seat        (s2_seat),
        .allocate_is_write    (s2_req[REQ_IS_WRITE_BIT]),
        .allocate_access_size (s2_access_size),
        .allocate_master_id   (s2_master_id),
        .allocate_rob_index   (s2_rob_idx),
        .allocate_port        (s2_port),                    // A2: the NC answer goes back to this port
        .allocate_addr        (s2_addr),
        .allocate_store_data  (s2_store_data),
        .can_allocate         (nc_can_allocate),
        .axi_read_req_valid   (nc_rd_valid),
        .axi_read_req_ready   (nc_rd_ready),
        .axi_read_req_addr    (nc_rd_addr),
        .axi_read_req_size    (nc_rd_size),
        .axi_read_beat_valid  (axi_read_beat_nc),
        .axi_read_beat_data   (axi_read_data),
        .axi_read_beat_error  (axi_read_data_error),
        .axi_write_req_valid  (nc_wr_valid),
        .axi_write_req_ready  (nc_wr_ready),
        .axi_write_req_addr   (nc_wr_addr),
        .axi_write_req_size   (nc_wr_size),
        .axi_write_req_data   (nc_wr_data),
        .axi_write_req_strobe (nc_wr_strobe),
        .axi_write_rsp_valid (axi_write_rsp_nc),
        .axi_write_rsp_error (axi_write_rsp_error),
        .response_valid       (nc_rsp_valid),
        .response_packet      (nc_rsp_packet),
        .response_seat        (nc_rsp_seat),
        .response_taken       (nc_rsp_taken),
        .queue_empty          (nc_empty),
        .entry_freed_pulse    (nc_freed)
    );

    // victim cache
    // victim insert: a refill's victim (VALID) or a flush/clean line (WBPEND).  vc_release: a swap that installed into an empty way
    // leaves its MOVING slot without a victim, so the slot is released. Lines enter and leave raw (no ECC bits, PLAN_v6 O-5).
    l1d_victim_cache #(`L1D_PARAMS_PASS) u_victim_cache (
        .clk                         (clk),
        .rst                         (rst),
        .lookup_line_addr_next       (s1_line_addr),             // TIMING OPT (V-5): s1_line_addr becomes s2_line_addr at the next edge (no stall)
        .lookup_line_addr            (s2_line_addr),
        .lookup_hit                  (vc_hit),
        .lookup_slot                 (vc_hit_slot),
        .lookup_slot_state           (vc_hit_slot_state),
        .lookup_line_data            (vc_hit_line_data),
        .lookup_dirty                (vc_hit_dirty),
        .lookup_shared               (vc_hit_shared),
        .victim_slot_available       (vc_has_free_slot),
        .victim_slot_index           (vc_free_slot),
        .insert_valid                (vc_insert),
        .insert_slot                 (s2_victim_vc_slot),
        .insert_line_addr            (s2_victim_line_addr),
        .insert_line_data            (s2_used_way_line),
        .insert_dirty                (s2_victim_dirty),
        .insert_shared               (s2_victim_shared),
        .insert_as_writeback_pending (s2_victim_wb_pend),
        .swap_start_valid            (vc_swap_start),
        .swap_start_slot             (vc_hit_slot),
        .release_valid               (vc_release),
        .release_slot                (s2_victim_vc_slot),
        .snoop_hit_valid             (vc_snp_hit),
        .snoop_hit_slot              (vc_hit_slot),
        .snoop_invalidate            (s2_snp_inv),
        .drain_enable                (vc_drain),
        .writeback_req_valid         (vc_wr_valid),
        .writeback_req_ready         (vc_wr_ready),
        .writeback_req_line_addr     (vc_wr_line_addr),
        .writeback_req_slot_id       (vc_wr_slot_id),
        .writeback_req_data          (vc_wr_data),
        .writeback_done_valid        (axi_write_rsp_cacheable),
        .writeback_done_slot_id      (axi_write_rsp_sub_id[VC_ID_WIDTH-1:0]),
        .all_slots_free              (vc_empty),
        .slot_freed_pulses           (vc_freed),
        .writeback_pending_mask      (vc_writeback_pending_mask),   // cache_v7 R2: to the snoop buffer hold (via u_bank_s0)
        .slot_line_addr_flat         (vc_slot_line_addr_flat)       // cache_v7 R2: its slot lines
    );

    // flush / clean walker. The bank is idle when no tracker entry is in use, the pipeline and the miss units are empty and
    // no AMO lock is held (the AMO lock is retired: amo_lock_valid is a reserved constant 0, so this term is never false).
    wire bank_idle;                                       // nothing in flight in this bank
    assign bank_idle = tracker_empty && !r_valid && !s1_valid && !s2_valid && !s3_amo_valid && !mshr_busy && nc_empty && !amo_lock_valid;

    l1d_maint #(`L1D_PARAMS_PASS) u_maintenance_walker (
        .clk                (clk),
        .rst                (rst),
        .maintenance_start        (maintenance_start),
        .maintenance_is_flush  (maintenance_is_flush),
        .bank_idle          (bank_idle),
        .victim_cache_empty (vc_empty),
        .victim_cache_drain (vc_drain),
        .token_valid        (maintenance_token_valid),
        .token_set          (maintenance_token_set),
        .token_way          (maintenance_token_way),
        .token_is_flush  (maintenance_token_is_flush),
        .token_granted      (maintenance_token_gnt),
        .s2_result_valid    (s2_maintenance_valid),
        .s2_result_held     (s2_token_held),
        .maintenance_done         (maintenance_done),
        .maintenance_busy         ()
    );

endmodule

`default_nettype wire
