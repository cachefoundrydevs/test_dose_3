// ============================================================================
// l1d_bank_s2.v  -  bank stage S2: the decision for each operation, the hit answer, the ECC decision and scrub, the
//                   prefetch decision, the training / eviction / feedback records, the snoop answer, the S2 -> S3 registers
// ============================================================================
// IN SIMPLE WORDS
//   S2 is where each operation learns its fate. A CPU request that hit picks its word with the registered hit way and
//   answers at once (s2_rsp_valid = 1: the answer is pushed into the response merger in this cycle, see l1d_bank_s3). A store
//   hit merges its bytes into the old line and writes the whole line. A miss looks into the MSHR (line already coming?)
//   and the victim cache (line just evicted?) and either waits in its tracker entry, swaps the line back, or gets a new
//   MSHR entry. A snoop answers present / dirty / data, or waits for a line that is being installed or written back. A
//   refill installs its line; its victim goes into the victim cache. An AMO hit answers its OLD value here and the AMO
//   unit computes the NEW value, which is written one cycle later in S3 (the s3_* registers at the end of this module).
//
//   NEW IN cache_v6 (PLAN_v6.md sections 5 and 6)
//   ECC      S1 registered the syndromes of every way. S2 looks only at the HIT way (an AND-OR by s2_write_way): no error -> the
//            answer goes as before; a CORRECTABLE error -> no answer, no store write, the corrected line (s2_scrub_line,
//            8 x l1d_ecc_fix) and its check bits (s2_scrub_check, from the STORED check bits, CB-6: no encoder) go to
//            l1d_bank_r and are written NOW (s2_line_wr, s2_scrub_granule_mask) and the request is re-issued from
//            its tracker entry (s2_action_code = ACTION_WAIT_ECC_SCRUB); an UNCORRECTABLE error -> the answer goes as before and the sticky
//            flag of the top is raised. A TAG error in any valid way of the set blocked the request in S1
//            (s2_tag_blocked): S2 writes the corrected tag of the first erroneous way (s2_tag_scrub_wr, s2_write_way,
//            s2_write_tag) and re-issues the request (ACTION_WAIT_ECC_SCRUB).
//   PREFETCH a prefetch op (s2_req[REQ_PF_BIT]) never answers and has no tracker entry. Tags hit, MSHR hit or a line in the
//            victim cache -> dropped; else, with a free MSHR entry and room for a prefetch entry -> mshr_allocate as a prefetch
//            (no answer, unique if REQ_PF_UNIQUE_BIT); else dropped. Every outcome is reported to the prefetch unit (pf_fb_*).
//   TRAINING the first non-cancelled S2 pass of a tracked CPU request sends one training record (train_*) to the prefetch
//            unit: port, PC (from the tracker), byte address, store, miss, hit on a prefetched line, "do not train".
//   EVICTION a refill's victim, a snoop invalidate hit or a flush / clean line leaving the array is reported (evict_*).
//
//   s2_* registers (from l1d_bank_s1) --+--> decision (first match wins, see below) ------> act_*, mshr_allocate, nc_allocate, vc_swap_start,
//   MSHR / victim-cache / NC lookups ---+                                                  s2_rsp_valid, s2_rsp_packet, pf_fb_* (regs)
//                                       +--> ECC (hit way) --> s2_line_wr / s2_tag_scrub_wr, s2_scrub_line + s2_scrub_check, s2_write_tag, ACTION_WAIT_ECC_SCRUB
//                                       +--> store / refill line (CB-6) --> s2_store_or_refill_line (encoded in l1d_bank_r)
//                                       +--> snoop decision --> snoop_response_* , snp_act_*, vc_snp_hit
//                                       +--> AMO unit --> s3_* registers (to l1d_bank_s3)
//                                       +--> training record, eviction event (registered, to l1d_prefetch_unit)
//
// THE DECISION FOR A CPU REQUEST (the big always @* block; first match wins)
//   prefetch op .......... drop (feedback IN_CACHE / IN_FLIGHT), allocate a prefetch MSHR entry (ISSUED), or drop (DROPPED)
//   cancelled in R ....... ACTION_NONE with s2_kill: the tracker puts the entry back to READY
//   tag ECC error ........ ACTION_WAIT_ECC_SCRUB: the tag of the first erroneous way is corrected and written; the entry is READY again
//   not cacheable ........ SC: answer "fail"; AMO: answer 0; everything else: NC queue (ACTION_OWNED), or wait (ACTION_WAIT_NC)
//   SC without reservation  answer "fail" (data word = 1)
//   tag HIT, data CE ..... ACTION_WAIT_ECC_SCRUB: the corrected line is written now; the entry is READY again (no answer)
//   tag HIT .............. answer from the cache line (s2_rsp_valid); a UE raises the sticky flag and still answers
//   MSHR hit ............. the line is already coming: the entry waits for THAT MSHR entry (ACTION_WAIT_MSHR)
//   victim-cache hit, VALID   plain load: answer from the slot and swap it back (if an MSHR entry is free);
//                             store class: swap back (ACTION_WAIT_MSHR) or wait for any MSHR entry (ACTION_WAIT_ANY_MSHR), then retry
//   victim-cache hit, WBPEND  plain load: answer from the slot; store class: wait for the B response (ACTION_WAIT_VC)
//   victim-cache hit, MOVING  wait for any MSHR entry (ACTION_WAIT_ANY_MSHR)
//   real miss ............ allocate an MSHR entry (ACTION_OWNED), or all busy: ACTION_WAIT_ANY_MSHR
//
// STAGE / CYCLE
//   Cycle c0+3 of a hit (the answer is valid at the pins at c0+4). Inputs: the S2 registers and the lookups of the miss
//   units (combinational in this cycle). Outputs: combinational decisions (used by the miss units, the response arbiter,
//   the SRAM write port and the tracker in this cycle), and registers: the S3 AMO registers, the training record, the
//   eviction event, the prefetch feedback, the two ECC pulses.
//   ESTIMATED LOGIC LEVELS (T-9, not measured): the answer path is unchanged from cache_v5 (hit word AND-OR 2 + decision
//   tree about 5 + response select 2); the decision tree grows by 2 levels (the CE gate: hit-way AND-OR of 4 flags = 2
//   levels, in parallel with the tree); CB-6 write port (docs/CB6_DESIGN.md section 8, estimates): the store / refill line
//   is one AO222 per byte from flops and one-hot selects (live copy g, byte enables) in front of the 8 encoders of
//   l1d_bank_r (way copies 2 + way AND-OR 2 + AO222 + encoder 6 + AO222 = about 13 levels to the pins); the scrub line
//   (s2_scrub_line, about 8 levels) and its check bits (s2_scrub_check: hit_syndromes, mask and parity 3-4 levels, AND / XOR)
//   meet the encoded word only at the last AND-OR of l1d_bank_r, no encoder; the tag scrub path is a find-first over 4 flops (2) + 50-bit
//   AND-OR (2) + l1d_ecc_fix decode (3) + XOR (1) + encoder (7 XOR levels) = about 15 levels into the tag SRAM: this path
//   is OVER the budget by estimate (PLAN_v6 O-6 class); it is a rare path (a tag error) and is listed as a known gap.
//   TIMING OPT (S2-I1, 5 GHz study): the AMO unit runs once per way on the registered words (s2_load_words) and the hit way
//   picks the RESULT (late select); the data ECC decisions pick per-way pre-qualified flags with the one-hot hit way
//   (hit_way_onehot). Measured before: 502.5 ps into s3_amo_new_word; expected after: about 335 ps (AMO unit bound, a known gap).
//   TIMING OPT (S2-I3): the AMO arithmetic is inline per way (one merged signed / unsigned compare, Kogge-Stone carry,
//   no XOR on a raw old / operand pin pair) and every arm is pre-qualified by the early one-hot way and op decode, so the
//   late compare result and carry enter one AND level and one OR level before s3_amo_new_word (see "AMO: S2 computes").
//   Measured before: 369.8 ps; expected after: about 315 to 335 ps (estimate; still over the 200 ps goal, a known gap).
//   TIMING OPT (S2-I4): Ling pseudo carries (first stage g(i) | g(i-1), one cell less) for the ADD and the compare
//   trees, the hit way folded into the last ADD stage, the ADD sum chosen by the late pseudo carry between two early
//   arms, shared op-qualified operand nets (fewer operand pin loads). Measured before: 329.5 ps; expected after: about
//   295 to 300 ps, compare bound (estimate, not measured; still over the 200 ps goal, a known gap of about 95 ps).
//
// INSTANTIATED BY
//   l1d_bank, instance u_s2 (one per bank).
//
// PARAMETERS
//   `L1D_PARAMS   all cache parameters (l1d_defines.vh); used here: WAYS (4), LINE_BYTES (64), WRITE_DATA_WIDTH (64),
//                 ACCESS_SIZE_WIDTH (2), PC_WIDTH (64), HAS_ECC (1) and the widths of l1d_fields.vh
//   BANK_ID       default 0: number of this bank (debug messages only)
//
// PORTS (name, direction, width at the defaults, meaning)
//   clk, rst                          in   1      clock; synchronous reset, active high
//   s2_valid ... s2_victim_vc_slot              in   regs   the S2 registers (from l1d_bank_s1)
//   s2_tags                           in   200    the raw tags of all ways (tag scrub)
//   s2_tag_hit, s2_pf_hit             in   1/1    the tags hit (prefetch decision); a demand hit used a prefetched line
//   s2_tag_blocked                    in   1      the CPU request was blocked in S1 by a tag ECC error
//   s2_data_syndrome/_fix/_ce/_ue         in   224/32/4/4  data ECC of every way and granule (syndrome, correctable) / per way CE, UE
//   s2_stored_check                   in   256    (CB-6) the stored check bits of every way and granule (flops of l1d_bank_s1)
//   s2_tag_syndrome/_ce/_ue               in   24/4/4 tag ECC per way (syndrome; correctable and valid; uncorrectable and valid)
//   s2_seat_trained, s2_seat_pc       in   1/64   the entry in S2 sent its training record already; its PC (tracker)
//   s2_install_line_data                           in   512    the line of the MSHR entry being installed (refill write)
//   mshr_hit/_hid/_hasd/_can/_aid     in   1/3/1/1/3  MSHR lookup of s2_line_addr: hit, entry, entry holds data, can allocate, new entry
//   prefetch_can_allocate             in   1      fewer than PF_MSHR_MAX prefetch entries are busy (flop of the MSHR)
//   vc_hit/_slot/_state/_data/_dirty  in   1/3/3/512/1  victim-cache lookup of s2_line_addr
//   nc_can_allocate                            in   1      the non-cacheable queue can take a request
//   s2_refill_install, s2_maintenance_valid               out  1      a refill installs / a flush-clean result (this cycle)
//   s2_line_wr                          out  1      a line is written in way s2_write_way now: merged store line or corrected line
//   s2_store_or_refill_line           out  512    (CB-6) per granule: the merged store line (live op) or the refill line;
//                                                 never the scrub line (l1d_bank_r encodes it)
//   s2_write_tag_check                out  7      (2g5-3) check bits of s2_write_tag: enc(line tag), or the scrub way's fixed tag
//                                                 encoded per way before the way pick
//   s2_store_or_refill_check          out  64     (2g5-2) the check bits of s2_store_or_refill_line (8 per granule), encoded here
//                                                 per source and per way (ECC is linear), the way picked after the encoders
//   s2_new_byte_sel / s2_keep_byte_sel in  64/64  (2g5-2) flops of u_s1: live && be[b] / live && !be[b]
//   s2_keep_way_sel                   in   32     (2g5-2) flops of u_s1: bit g*4+w = (s2_write_way == w) && !(all bytes of granule g enabled)
//   s2_scrub_line, s2_scrub_check        out  512/64 (CB-6) the corrected line of a scrub and its check bits (from the stored ones)
//   s2_scrub_granule_mask              out  8      (CB-6) = ecc_data_scrub, one copy per granule (l1d_bank_r's scrub select)
//   s2_tag_scrub_wr, s2_write_tag       out  1/50   a corrected tag is written in way s2_write_way; the tag written (refill or fix)
//   s2_write_way                      out  2      the way of the S2 write (the hit way, or the erroneous tag's way)
//   s2_write_way_onehot               out  4      (CB-3) the same way, one-hot (SRAM write enables in l1d_bank_r)
//   s2_way_onehot_copy                in   48     (CB-3) 12 registered one-hot copies of s2_write_way (l1d_bank_s1)
//   s2_kind_onehot_copy               in   4      (CB-4c) registered: bit k = (s2_valid && s2_kind == k) (l1d_bank_s1)
//   s2_live_copy                      in   10     (CB-4c) registered copies of s2_live: 0..7 granule write select,
//                                                 8 decision and data ECC flags, 9 tag fix / store write / AMO / training
//   s2_needs_unique, s2_is_amo, s2_allocate_is_write  out 1    the request needs E/M; is a one-request AMO; allocates as a write
//   s2_allocate_no_response              out  1      the MSHR fetches the line WITHOUT answering (AMO, vector or prefetch miss)
//   s2_allocate_is_pf              out  1      the MSHR allocation is a prefetch (counted against PF_MSHR_MAX)
//   s2_line_answer                    out  512    (C-20) the whole line a vector load answers with (cache way or victim cache)
//   vector_release_valid/_slot           out  1/1    (C-20) a vector store wrote its line: free its data place
//   s2_used_way_line                            out  512    the line of the way used in S1 (CB-6: st_merged removed, its job is in
//                                                 s2_store_or_refill_line)
//   s2_action_valid/_code/_id               out  1/3/3  result for a CPU request that waits, re-issues or was handed to a miss unit
//   s2_rsp_valid, s2_rsp_packet                   out  1/74   the request answers now, and its response packet
//   mshr_allocate, mshr_allocate_swap, vc_swap_start, nc_allocate out  1      allocate an MSHR entry (as a swap) / start a VC swap / queue as NC
//   s2_lr_completed, s2_sc_completed, s2_write_completed, s2_amo_read_completed, s2_amo_write_completed  out 1  events for the reservation unit
//   reservation_event_pulse                   out  1      an LR or SC completed here (to l1d_top, global reservation)
//   snoop_response_valid/_packet      out  1/572  the snoop answer (present, dirty, line address, line data)
//   snp_action_valid/_code/_id           out  1/2/3  result for a snoop that waits
//   vc_snp_hit, vc_insert, vc_release            out  1      snoop hit on a VC slot / insert a victim / release a MOVING slot
//   s3_amo_valid ... s3_amo_new_word               out  regs   the S3 registers of an AMO hit
//   s2_train_sent                     out  1      the training record of the entry in S2 goes now (to the tracker)
//   train_valid ... train_no_train    out  regs   the training record (1 / 2 / 64 / 64 / 1 / 1 / 1 / 1), valid one cycle
//   evict_valid, evict_line_addr      out  regs   a line left the array (1 / 58), valid one cycle
//   pf_feedback_valid/_line_addr/_result    out  regs   the prefetch feedback (1 / 58 / 2, PF_FB_*), valid one cycle
//   ecc_correctable, ecc_uncorrectable  out regs  one-cycle pulses: a scrub was written / an uncorrectable error was seen
//
// WORKED EXAMPLE (load hit in way 2 with one flipped bit in granule 5)
//   S1: tag way 2 hits; the syndrome unit of way 2 granule 5 says "correctable". At the edge: s2_hit = 1, s2_write_way = 2,
//   s2_data_way_correctable[2] = 1, s2_data_granule_correctable[2*8+5] = 1. S2: hit_data_correctable = 1 -> no s2_rsp_valid, s2_action_valid = 1, s2_action_code = ACTION_WAIT_ECC_SCRUB;
//   s2_line_wr = 1, s2_scrub_granule_mask = 1111_1111: l1d_bank_r writes s2_scrub_line = s2_used_way_line with granule 5 corrected and
//   s2_scrub_check (granule 5: its stored check bits kept, as a data bit was flipped back; CB-6, no encoder);
//   ecc_correctable pulses next cycle. The tracker puts the entry back to READY; it is booked, issues, reads the corrected
//   line and answers (7 to 8 cycles after arrival instead of 4: the rare-case limit of DESIGN_RULES section 4).
//
// ASSUMPTIONS (V-9.2)
//   A1 a prefetch op is never issued fresh (s2_kill = 0 for it: it is always booked);  A2 at most one tag fix and one data
//   fix per cycle (one op in S2);  A3 the victim cache and the MSHR buffers hold lines without check bits (PLAN_v6 O-5).
//   A4 (CB-6) correctable == parity_odd in l1d_ecc_syn; the scrub check identity (s2_scrub_check) uses s2_data_granule_correctable as the
//   parity flag (docs/CB6_DESIGN.md section 6.4). A change of the correctable rule in l1d_ecc_syn breaks it ("ERROR CB-6").
//
// VERILOG WORDS USED IN THIS FILE
//   output reg x (in always @*)   a port driven by combinational logic written like a program (NOT a flip-flop)
//   output reg x (in always @(posedge clk))   a port that is a flip-flop
// ============================================================================
`ifndef L1D_BANK_S2_V
`define L1D_BANK_S2_V
`default_nettype none
`include "l1d_defines.vh"

module l1d_bank_s2 #(
    `L1D_PARAMS,                                       // all cache parameters (l1d_defines.vh)
    parameter BANK_ID = 0                              // default 0: number of this bank (debug messages only)
) (
    clk, rst,
    s2_valid, s2_kind, s2_seat, s2_req, s2_mshr_id, s2_line_addr, s2_snp_inv,
    s2_hit, s2_sc_fail, s2_snp_hit, s2_snp_hands_data, s2_way, s2_way_onehot_copy, s2_token_held, s2_refill_is_swap, s2_kill,
    s2_kind_onehot_copy, s2_live_copy, s2_new_byte_sel, s2_keep_byte_sel, s2_keep_way_sel,
    s2_load_words, s2_lines, s2_tags, s2_store_byte_en, s2_store_line_data,
    s2_victim_wb_pend, s2_victim_valid, s2_victim_dirty, s2_victim_shared, s2_victim_line_addr, s2_victim_vc_slot,
    s2_tag_hit, s2_pf_hit, s2_tag_blocked,
    s2_data_syndrome, s2_data_granule_correctable, s2_data_way_correctable, s2_data_way_uncorrectable, s2_stored_check,
    s2_tag_syndrome, s2_tag_correctable, s2_tag_uncorrectable,
    s2_seat_trained, s2_seat_pc,
    s2_install_line_data,
    mshr_hit, mshr_hit_entry_id, mshr_hit_has_data, mshr_can_allocate, mshr_allocate_entry_id, prefetch_can_allocate,
    vc_hit, vc_hit_slot, vc_hit_slot_state, vc_hit_line_data, vc_hit_dirty,
    nc_can_allocate,
    s2_refill_install, s2_maintenance_valid, s2_line_wr, s2_tag_scrub_wr, s2_write_way, s2_write_way_onehot,
    s2_store_or_refill_line, s2_store_or_refill_check, s2_scrub_line, s2_scrub_check, s2_scrub_granule_mask, s2_write_tag, s2_write_tag_check,
    s2_needs_unique, s2_is_amo, s2_allocate_is_write, s2_allocate_no_response, s2_allocate_is_pf,
    s2_line_answer, vector_release_valid, vector_release_slot,
    s2_used_way_line,
    s2_action_valid, s2_action_code, s2_action_wait_id,
    s2_rsp_valid, s2_rsp_packet,
    mshr_allocate, mshr_allocate_swap, vc_swap_start, nc_allocate,
    s2_lr_completed, s2_sc_completed, s2_write_completed, s2_amo_read_completed, s2_amo_write_completed, reservation_event_pulse,
    snoop_response_valid, snoop_response_packet,
    snp_action_valid, snp_action_code, snp_action_wait_id,
    vc_snp_hit, vc_insert, vc_release,
    s3_amo_valid, s3_line_addr, s3_way, s3_old_line, s3_amo_byte_en, s3_amo_byte_offset, s3_amo_new_word,
    s2_train_sent, train_valid, train_port, train_pc, train_addr, train_triple_offset, train_is_store, train_miss, train_pf_hit, train_no_train,
    evict_valid, evict_line_addr,
    pf_feedback_valid, pf_feedback_line_addr, pf_feedback_result,
    ecc_correctable, ecc_uncorrectable
);
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"

    // ---- local constants (value at the defaults) ----
    localparam [WRITE_DATA_WIDTH-1:0] SC_FAIL_DATA_WORD = {{(WRITE_DATA_WIDTH-1){1'b0}}, SC_RESULT_FAIL};   // SC result word: 1 = fail, 64 bits
    localparam ALL_WAYS_SYNDROME_WIDTH  = WAYS * GRANULES * DATA_HAMMING_WIDTH;         // all data syndromes, 4*8*7 = 224 bits
    localparam HIT_WAY_SYNDROME_WIDTH = GRANULES * DATA_HAMMING_WIDTH;                // the syndromes of one way, 8*7 = 56 bits
    localparam TRAIN_PAGE_OFFSET_WIDTH = $clog2(`L1D_PF_PAGE_BYTES);                // 2g5-5: page offset of the stride prefetcher, 12 bits
    localparam TRAIN_TRIPLE_WIDTH = TRAIN_PAGE_OFFSET_WIDTH + 2;                       // 2g5-5: 3 x the page offset, 14 bits
    localparam ALL_WAYS_FIXABLE_WIDTH   = WAYS * GRANULES;                      // "correctable" per way and granule, 32 bits
    localparam ALL_TAG_SYNDROME_WIDTH = WAYS * TAG_HAMMING_WIDTH;                     // all tag syndromes, 4*6 = 24 bits
    // CB-3: the copies of s2_write_way from l1d_bank_s1; copy c is at s2_way_onehot_copy[c*WAYS +: WAYS]
    localparam S2_WAY_COPIES = GRANULES + 4;                   // 12 (same value in l1d_bank_s1, l1d_bank)
    localparam WAY_COPY_LOAD_WORD     = GRANULES;                       // copy 8: the load word (hit_load_data); copies 0..7: s2_used_way_line granules
    localparam WAY_COPY_ECC      = GRANULES + 1;                   // copy 9: syndromes, fix flags and (CB-6) stored check bits of the hit way
    localparam WAY_COPY_CONTROL     = GRANULES + 2;                   // copy 10: ECC fix / UE decision, write way
    localparam WAY_COPY_AMO      = GRANULES + 3;                   // copy 11: the AMO arms (hit_way_onehot)
    // CB-4c: the copies of s2_live from l1d_bank_s1 (each = s2_live in every cycle): copy g < GRANULES = the
    // write select of granule g; copy GRANULES (8) = decision tree and data ECC flags; GRANULES + 1 (9) = the rest
    localparam S2_LIVE_COPIES = GRANULES + 2;                  // 10 (same value in l1d_bank_s1, l1d_bank)
    // CB-6: widths of the stored / scrubbed check bits, also without ECC (then tied 0), like ALL_WAYS_SYNDROME_WIDTH / ALL_WAYS_FIXABLE_WIDTH
    localparam STORED_CHECK_WIDTH = WAYS * GRANULES * (DATA_HAMMING_WIDTH + 1);   // default 256 bits: all ways (same value in l1d_bank_s1, l1d_bank)
    localparam SCRUB_CHECK_WIDTH  = GRANULES * (DATA_HAMMING_WIDTH + 1);          // default 64 bits: one line (same value in l1d_bank_r, l1d_bank)
    // CB-6: the code word positions that hold a DATA bit of a granule (l1d_ecc_fix flips only when the syndrome equals one of them)
    function integer find_data_bit_position;                      // same algorithm as find_code_position of l1d_ecc_enc / l1d_ecc_fix
        input integer data_bit_idx;                          // data bit number 0 .. GRANULE_DATA_WIDTH-1
        integer candidate_position;                               // loop variable: code word position 1 .. GRANULE_DATA_WIDTH + DATA_HAMMING_WIDTH
        integer data_positions_seen;                                   // data positions passed so far
        integer candidate_is_power_of_two;                           // 1 = the candidate is a check bit position (a power of two)
        integer power_idx;                                   // loop variable: power of two tested
        begin
            find_data_bit_position = 0;
            data_positions_seen         = 0;
            for (candidate_position = 1; candidate_position <= GRANULE_DATA_WIDTH + DATA_HAMMING_WIDTH; candidate_position = candidate_position + 1) begin
                candidate_is_power_of_two = 0;
                for (power_idx = 0; power_idx <= DATA_HAMMING_WIDTH; power_idx = power_idx + 1)
                    if (candidate_position == (1 << power_idx)) candidate_is_power_of_two = 1;
                if (candidate_is_power_of_two == 0) begin
                    if (data_positions_seen == data_bit_idx) find_data_bit_position = candidate_position;
                    data_positions_seen = data_positions_seen + 1;
                end
            end
        end
    endfunction
    function [(1 << DATA_HAMMING_WIDTH)-1:0] build_data_position_mask;    // bit s = 1: syndrome s names a data bit, 2**7 = 128 bits
        input integer unused_input;                          // Verilog-2005 functions need an input
        integer data_bit_idx;                                // loop variable: data bit
        begin
            build_data_position_mask = {(1 << DATA_HAMMING_WIDTH){1'b0}};
            for (data_bit_idx = 0; data_bit_idx < GRANULE_DATA_WIDTH; data_bit_idx = data_bit_idx + 1)
                build_data_position_mask[find_data_bit_position(data_bit_idx)] = 1'b1;
        end
    endfunction
    localparam [(1 << DATA_HAMMING_WIDTH)-1:0] DATA_POSITION_MASK = build_data_position_mask(0); // default 128 bits: 3,5,6,7,9..15,17..31,33..63,65..71

    // ======================================================================
    // Ports
    // ======================================================================
    input  wire                        clk;                      // clock: all registers change on its rising edge
    input  wire                        rst;                      // synchronous reset, active high
    // ---- S2 registers (from l1d_bank_s1) ----
    input  wire                        s2_valid;                 // stage S2 holds an operation (CB-4c: debug and check only)
    input  wire [1:0]                  s2_kind;                  // its kind (KIND_LSU, KIND_REFILL, KIND_MAINTENANCE, KIND_SNOOP) (CB-4c: debug and check only)
    input  wire [SEAT_IDX_WIDTH-1:0]           s2_seat;                  // its tracker entry, SEAT_IDX_WIDTH = 3 bits
    input  wire [REQ_WIDTH-1:0]            s2_req;                   // its request packet, REQ_WIDTH = 148 bits
    input  wire [MSHR_ID_WIDTH-1:0]        s2_mshr_id;                   // MSHR entry of the refill token (debug messages only), 3 bits
    input  wire [LINE_ADDR_WIDTH-1:0]      s2_line_addr;                  // its line address, LINE_ADDR_WIDTH = 58 bits
    input  wire                        s2_snp_inv;                  // snoop: 1 = invalidate
    input  wire                        s2_hit;                   // the CPU request was a served cache hit in S1
    input  wire                        s2_sc_fail;                // an SC whose reservation check failed in S1
    input  wire                        s2_snp_hit;               // snoop: the tags hit
    input  wire                        s2_snp_hands_data;                  // snoop: the line was M, its data is handed over
    input  wire [WAY_WIDTH-1:0]            s2_way;                   // the way used in S1, WAY_WIDTH = 2 bits (CB-3: s3_way and debug only)
    input  wire [S2_WAY_COPIES*WAYS-1:0] s2_way_onehot_copy;     // CB-3: 12 one-hot copies of s2_write_way (flops of u_s1, each = its decode), 48 bits
    input  wire [LINE_BYTES-1:0]       s2_new_byte_sel;          // 2g5-2: byte b = s2_live && s2_store_byte_en[b] (flop of u_s1), LINE_BYTES = 64 bits
    input  wire [LINE_BYTES-1:0]       s2_keep_byte_sel;         // 2g5-2: byte b = s2_live && !s2_store_byte_en[b] (flop of u_s1), 64 bits
    input  wire [GRANULES*WAYS-1:0]    s2_keep_way_sel;          // 2g5-2: bit g*WAYS+w = (s2_write_way == w) && !&be[granule g] (flop of u_s1), 32 bits
    input  wire                        s2_token_held;                  // the refill / maintenance token was held in S1
    input  wire                        s2_refill_is_swap;                  // the refill is a swap back from the victim cache
    input  wire                        s2_kill;                  // the fresh request was cancelled in R (ghost)
    input  wire [KIND_SNOOP:KIND_LSU]        s2_kind_onehot_copy;      // CB-4c: bit k = (s2_valid && s2_kind == k), flops of u_s1, KIND_SNOOP:KIND_LSU = 4 bits
    input  wire [S2_LIVE_COPIES-1:0]   s2_live_copy;             // CB-4c: each bit = s2_live (flops of u_s1), S2_LIVE_COPIES = 10 bits
    input  wire [WAYS*WRITE_DATA_WIDTH-1:0] s2_load_words;            // the load word of every way, WAYS*64 = 256 bits
    input  wire [WAYS*LINE_WIDTH-1:0]      s2_lines;                 // the lines of all ways, WAYS*LINE_WIDTH = 2048 bits
    input  wire [WAYS*TAG_WIDTH-1:0]       s2_tags;                  // the raw tags of all ways, WAYS*TAG_WIDTH = 200 bits
    input  wire [LINE_BYTES-1:0]       s2_store_byte_en;                 // byte enables of a store hit, LINE_BYTES = 64 bits
    input  wire [LINE_WIDTH-1:0]           s2_store_line_data;                // store data at its byte position, LINE_WIDTH = 512 bits
    input  wire                        s2_victim_wb_pend;                // the victim is a flush/clean line
    input  wire                        s2_victim_valid;                // a line is being evicted
    input  wire                        s2_victim_dirty;                // ... dirty (debug messages here; the victim cache takes it directly)
    input  wire                        s2_victim_shared;               // ... shared (debug messages here; the victim cache takes it directly)
    input  wire [LINE_ADDR_WIDTH-1:0]      s2_victim_line_addr;                 // ... its line address, 58 bits
    input  wire [VC_ID_WIDTH-1:0]          s2_victim_vc_slot;                  // victim-cache slot that takes it (debug messages here), 3 bits
    input  wire                        s2_tag_hit;               // the tags hit (cacheable CPU op or prefetch, no state check)
    input  wire                        s2_pf_hit;                // a demand hit used a prefetched line (its first use)
    input  wire                        s2_tag_blocked;           // the CPU request was blocked in S1 by a tag ECC error
    input  wire [ALL_WAYS_SYNDROME_WIDTH-1:0]           s2_data_syndrome;             // data syndromes, way w granule g at [(w*8+g)*7 +: 7], 224 bits
    input  wire [ALL_WAYS_FIXABLE_WIDTH-1:0]            s2_data_granule_correctable;              // correctable per way and granule, 32 bits
    input  wire [WAYS-1:0]             s2_data_way_correctable;               // some granule of the way is correctable, 4 bits
    input  wire [WAYS-1:0]             s2_data_way_uncorrectable;               // some granule of the way is uncorrectable, 4 bits
    input  wire [STORED_CHECK_WIDTH-1:0]   s2_stored_check;          // CB-6: stored check bits of all ways (flops of u_s1), 256 bits
    input  wire [ALL_TAG_SYNDROME_WIDTH-1:0]          s2_tag_syndrome;              // tag syndromes, way w at [w*6 +: 6], 24 bits
    input  wire [WAYS-1:0]             s2_tag_correctable;                // tag correctable AND the way is valid, 4 bits
    input  wire [WAYS-1:0]             s2_tag_uncorrectable;                // tag uncorrectable AND the way is valid, 4 bits
    input  wire                        s2_seat_trained;          // the entry in S2 already sent its training record (tracker)
    input  wire [PC_WIDTH-1:0]             s2_seat_pc;               // its PC, PC_WIDTH = 64 bits (tracker)
    input  wire [LINE_WIDTH-1:0]           s2_install_line_data;                  // the line of the MSHR entry being installed, 512 bits
    // ---- lookups of the miss units for s2_line_addr ----
    input  wire                        mshr_hit;                 // an MSHR entry holds this line
    input  wire [MSHR_ID_WIDTH-1:0]        mshr_hit_entry_id;                 // ... that entry, MSHR_ID_WIDTH = 3 bits
    input  wire                        mshr_hit_has_data;                // ... and it already holds the line data
    input  wire                        mshr_can_allocate;                 // a free MSHR entry exists
    input  wire [MSHR_ID_WIDTH-1:0]        mshr_allocate_entry_id;                 // ... the entry an allocation takes, 3 bits
    input  wire                        prefetch_can_allocate;    // a prefetch may take an entry (fewer than PF_MSHR_MAX busy)
    input  wire                        vc_hit;                   // a victim-cache slot holds this line
    input  wire [VC_ID_WIDTH-1:0]          vc_hit_slot;                  // ... that slot, VC_ID_WIDTH = 3 bits
    input  wire [2:0]                  vc_hit_slot_state;                 // ... its state (VC_SLOT_VALID / VC_SLOT_WB_PEND / VC_SLOT_MOVING)
    input  wire [LINE_WIDTH-1:0]           vc_hit_line_data;                  // ... its line data, 512 bits
    input  wire                        vc_hit_dirty;                 // ... the line is dirty
    input  wire                        nc_can_allocate;                   // the non-cacheable queue can take a request
    // ---- S2 results (combinational, this cycle) ----
    output wire                        s2_refill_install;                // the refill really installs (a held token does not)
    output wire                        s2_maintenance_valid;                 // a flush/clean token is in S2 (result to l1d_maint)
    output wire                        s2_line_wr;                 // a line is written now: a store hit's merged line or a corrected line
    output wire                        s2_tag_scrub_wr;            // a corrected tag is written now (tag scrub)
    output wire [WAY_WIDTH-1:0]            s2_write_way;             // the way of the S2 write: the hit way, or the erroneous tag's way, 2 bits
    output wire [WAYS-1:0]             s2_write_way_onehot;      // CB-3: the same way, one-hot (= decode of s2_write_way), WAYS = 4 bits
    output reg  [LINE_WIDTH-1:0]           s2_store_or_refill_line;  // CB-6: per granule: the merged store line (live op) or the
                                                                 // refill line (no live op); never the scrub line, 512 bits
    output wire [SCRUB_CHECK_WIDTH-1:0]    s2_store_or_refill_check; // 2g5-2: enc(s2_store_or_refill_line), 8 per granule, 64 bits (0 without ECC)
    output wire [LINE_WIDTH-1:0]           s2_scrub_line;               // CB-6 (port; was a local wire): s2_used_way_line with every
                                                                 // correctable granule put right (8 x l1d_ecc_fix), 512 bits
    output wire [SCRUB_CHECK_WIDTH-1:0]    s2_scrub_check;           // CB-6: check bits of s2_scrub_line, from the stored check bits
                                                                 // of the hit way (no encoder), 64 bits
    output wire [GRANULES-1:0]         s2_scrub_granule_mask;     // CB-6 (port; was a local wire): = ecc_data_scrub, one copy per
                                                                 // granule (u_r's scrub select), GRANULES = 8 bits
    output wire [TAG_WIDTH-1:0]            s2_write_tag;             // the tag S2 writes: the refill's tag, or the corrected tag, 50 bits
    output wire [TAG_HAMMING_WIDTH:0]      s2_write_tag_check;       // 2g5-3: its check bits (encoded here, per way for the scrub), 7 bits (0 without ECC)
    output wire                        s2_needs_unique;                  // the request needs the line in E / M (store, atomic, unique prefetch)
    output wire                        s2_is_amo;                  // the request is a one-request AMO
    output wire                        s2_allocate_is_write;        // an MSHR allocation is a write (an AMO miss is fetched like a read)
    output wire                        s2_allocate_no_response;     // the MSHR fetches without answering (AMO, vector or prefetch miss)
    output wire                        s2_allocate_is_pf;     // the MSHR allocation is a prefetch
    output wire [LINE_WIDTH-1:0]           s2_line_answer;           // C-20: the line a vector load answers with, LINE_WIDTH = 512 bits
    output wire                        vector_release_valid;        // C-20: a vector store wrote its line: free its data place
    output wire [VECTOR_SLOT_IDX_WIDTH-1:0]       vector_release_slot;         // C-20: that place, VECTOR_SLOT_IDX_WIDTH = 1 bit
    output reg  [LINE_WIDTH-1:0]           s2_used_way_line;                   // the line of the way used in S1 (victim / snoop data), 512 bits
    output reg                         s2_action_valid;                // the CPU request waits, re-issues or was handed to a miss unit
    output reg  [2:0]                  s2_action_code;                 // ACTION_NONE / WMSHR / WANY / WVC / WNC / OWNED / WECC
    output reg  [WAIT_ID_WIDTH-1:0]            s2_action_wait_id;                   // MSHR entry or victim slot it waits for, WAIT_ID_WIDTH = 3 bits
    output reg                         s2_rsp_valid;                  // the CPU request answers now (pushed this cycle)
    output wire [RSP_WIDTH-1:0]           s2_rsp_packet;                   // its response packet, RSP_WIDTH = 74 bits
    output reg                         mshr_allocate;                  // allocate an MSHR entry
    output reg                         mshr_allocate_swap;                   // ... as a swap from the victim cache (else a fetch)
    output reg                         vc_swap_start;                  // start the swap on victim-cache slot vc_hit_slot
    output reg                         nc_allocate;                  // queue the request in the non-cacheable unit
    output wire                        s2_lr_completed;                    // an LR completed (reservation set)
    output wire                        s2_sc_completed;                    // an SC completed
    output wire                        s2_write_completed;                    // a write to a cacheable line completed
    output wire                        s2_amo_read_completed;                  // AMO read half completed (always 0 in this version)
    output wire                        s2_amo_write_completed;                  // AMO write half completed (always 0 in this version)
    output wire                        reservation_event_pulse;          // an LR or SC completed here (to l1d_top)
    output wire                        snoop_response_valid;     // push a snoop answer
    output wire [SNP_RSP_WIDTH-1:0]           snoop_response_packet;    // the answer packet, SNP_RSP_WIDTH = 572 bits
    output reg                         snp_action_valid;            // the snoop in S2 has a result
    output reg  [1:0]                  snp_action_code;             // SNP_ACTION_DONE / SNP_ACTION_WAIT_MSHR / SNP_ACTION_WAIT_VC
    output reg  [WAIT_ID_WIDTH-1:0]            snp_action_wait_id;               // MSHR entry or victim slot it waits for, 3 bits
    output reg                         vc_snp_hit;                   // the snoop acts on a VALID victim-cache slot
    output wire                        vc_insert;                   // insert a victim (refill victim or flush/clean line)
    output wire                        vc_release;                   // release a MOVING slot (swap installed into an empty way)
    // ---- S2 -> S3 registers (an AMO hit writes its line in S3) ----
    output reg                         s3_amo_valid;                 // S3 holds an AMO hit
    output reg  [LINE_ADDR_WIDTH-1:0]      s3_line_addr;                  // its line address, 58 bits
    output reg  [WAY_WIDTH-1:0]            s3_way;                   // its way, 2 bits
    output reg  [LINE_WIDTH-1:0]           s3_old_line;                   // the old line (read at its grant), 512 bits
    output reg  [LINE_BYTES-1:0]       s3_amo_byte_en;                    // bytes of the AMO word, 64 bits
    output reg  [OFFSET_WIDTH-1:0]         s3_amo_byte_offset;                   // byte offset of the AMO word, OFFSET_WIDTH = 6 bits
    output reg  [WRITE_DATA_WIDTH-1:0] s3_amo_new_word;                   // the AMO unit's result, aligned to bit 0, 64 bits
    // ---- training record (to l1d_prefetch_unit through l1d_bank and l1d_top; registered, valid one cycle) ----
    output wire                        s2_train_sent;            // the record of the entry in S2 goes now (the tracker marks it)
    output reg                         train_valid;              // a record this cycle
    output reg  [PORT_IDX_WIDTH-1:0]           train_port;               // the request port, PORT_IDX_WIDTH = 2 bits
    output reg  [PC_WIDTH-1:0]             train_pc;                 // the instruction PC, 64 bits
    output reg  [ADDR_WIDTH-1:0]           train_addr;               // the byte address, ADDR_WIDTH = 64 bits
    output reg  [TRAIN_TRIPLE_WIDTH-1:0]   train_triple_offset;      // 2g5-5: 3 x the page offset of train_addr, TRAIN_TRIPLE_WIDTH = 14 bits (for the stride prefetcher)
    output reg                         train_is_store;           // store class
    output reg                         train_miss;               // the access missed (no served hit)
    output reg                         train_pf_hit;             // the access hit a prefetched line (first use)
    output reg                         train_no_train;           // atomic, non-cacheable or not the LSU: ignore the record
    // ---- eviction event (registered, valid one cycle) ----
    output reg                         evict_valid;              // a line left the array this cycle
    output reg  [LINE_ADDR_WIDTH-1:0]      evict_line_addr;          // its line address, 58 bits
    // ---- prefetch feedback (registered, valid one cycle) ----
    output reg                         pf_feedback_valid;              // a prefetch op finished in S2
    output reg  [LINE_ADDR_WIDTH-1:0]      pf_feedback_line_addr;          // its line address, 58 bits
    output reg  [1:0]                  pf_feedback_result;             // PF_FEEDBACK_ISSUED / IN_CACHE / IN_FLIGHT / DROPPED
    // ---- ECC pulses (registered, one cycle each) ----
    output reg                         ecc_correctable;          // a corrected line or tag was written (scrub)
    output reg                         ecc_uncorrectable;        // an uncorrectable error was seen (data of the hit way, or a tag)

    // ======================================================================
    // Fields of the operation in S2
    // ======================================================================
    wire               s2_lsu;                                   // the operation in S2 is a CPU request or a prefetch
    wire               s2_pf;                                    // the request packet is a prefetch op
    wire               s2_pf_unique;                                   // ... that wants the line unique
    wire               s2_lsu_pf;                                 // a prefetch op is in S2
    wire               s2_cpu;                                   // a tracked CPU request is in S2 (not a prefetch)
    wire               s2_live;                                  // ... and it was not cancelled in R
    wire               s2_whole_line_access;                               // C-20: a whole-line VPU access (vector load or store)
    wire               s2_cacheable;                                 // cacheable
    wire               s2_store;                                 // store class
    wire               s2_is_atomic;                                   // atomic (LR / SC / AMO)
    wire               s2_read_modify_write;                                   // with amo: 1 = AMO, 0 = LR / SC
    wire               s2_is_lr;                                 // an LR
    wire               s2_is_sc;                                 // an SC
    wire [ADDR_WIDTH-1:0]  s2_addr;                                  // byte address, 64 bits
    wire [OFFSET_WIDTH-1:0]         s2_byte_offset;                          // byte offset in the line, 6 bits
    wire [ACCESS_SIZE_WIDTH-1:0]    s2_access_size;                         // access size, 2 bits
    wire [MASTER_ID_WIDTH-1:0]   s2_master_id;                        // master id, 2 bits
    wire [ROB_IDX_WIDTH-1:0]         s2_rob_idx;                          // ROB index, 3 bits
    wire [PORT_IDX_WIDTH-1:0]           s2_port;                         // request port, PORT_IDX_WIDTH = 2 bits (goes into the answer)
    wire [WRITE_DATA_WIDTH-1:0] s2_store_data;                        // store data / AMO operand, 64 bits
    // TIMING OPT (CB-4c, 2026-11-26): s2_lsu and s2_live come from flop copies made in l1d_bank_s1, not from a
    // decode of the binary s2_valid / s2_kind flops. CB-3 ASAP7 run: s2_kind[0] (fan-out 7) -> INV -> OR5 (the
    // "not live" decode, 108.1 ps) -> OR5 (142.5 ps) -> decision -> lsu_response_valid -> merger FIFO, l1d_top
    // -343.4 ps; the same decode fed the store write select (l1d_bank -319.3 ps).
    // Same values in every cycle (proof at onehot_copy_proc in l1d_bank_s1; checked below, "ERROR CB-4c"):
    //   s2_kind_onehot_copy[k] = s2_valid && (s2_kind == k)
    //   s2_live_copy[c]        = s2_valid && (s2_kind == KIND_LSU) && !s2_pf && !s2_kill   (the old s2_live)
    // Copy use: s2_live (this wire) = copy GRANULES (8): decision tree and data ECC flags (live_cacheable_hit);
    // copy GRANULES + 1 (9): ecc_tag_blocked, store_hit_wr, s3_amo_valid, train_now; copy g < GRANULES: granule g's
    // scrub select and (CB-6) the store / refill byte selects of granule g. s2_lsu (kind bit KIND_LSU): s2_lsu_pf, the
    // ghost branch, s2_cpu.
    // Worked example: a load of port 1 in S2, not a prefetch, not cancelled: kind copy = 0001, every live copy = 1
    //   -> s2_lsu = 1, s2_cpu = 1, s2_live = 1. The same load as a ghost (s2_kill = 1): kind copy 0001, live
    //   copies 0 -> s2_lsu = 1, s2_cpu = 1, s2_live = 0 (old: 1 && !0 && !1 = 0).
    assign s2_lsu     = s2_kind_onehot_copy[KIND_LSU];           // CB-4c: was s2_valid && (s2_kind == KIND_LSU)
    assign s2_pf      = s2_req[REQ_PF_BIT];
    assign s2_pf_unique     = s2_req[REQ_PF_UNIQUE_BIT];
    assign s2_lsu_pf   = s2_lsu && s2_pf;
    assign s2_cpu     = s2_lsu && !s2_pf;
    assign s2_live    = s2_live_copy[GRANULES];              // CB-4c: decision copy (8); was s2_cpu && !s2_kill
    assign s2_whole_line_access = s2_req[REQ_WHOLE_LINE_BIT];
    assign s2_cacheable   = s2_req[REQ_CACHEABLE_BIT];
    assign s2_store   = (s2_req[REQ_IS_WRITE_BIT] == OPERATION_WRITE);
    assign s2_is_atomic     = s2_req[REQ_AMO_BIT];
    assign s2_read_modify_write     = s2_req[REQ_READ_MODIFY_WRITE_BIT];
    assign s2_is_lr   = s2_is_atomic && !s2_read_modify_write && !s2_store;
    assign s2_is_sc   = s2_is_atomic && !s2_read_modify_write &&  s2_store;
    assign s2_is_amo    = s2_is_atomic && s2_read_modify_write;                      // a one-request AMO (computed in S2, written in S3)
    assign s2_addr    = s2_req[REQ_ADDR_LSB +: ADDR_WIDTH];
    // 2g5-5: 3 x page offset (offset + 2 x offset) for the stride prefetcher's train record; s2_req is a flop, so the add runs
    // early in S2 instead of after the train_addr flop in the prefetcher's S1 (same value, one stage earlier)
    wire [TRAIN_TRIPLE_WIDTH-1:0] s2_triple_offset = {2'b00, s2_addr[TRAIN_PAGE_OFFSET_WIDTH-1:0]}
                                                   + {1'b0, s2_addr[TRAIN_PAGE_OFFSET_WIDTH-1:0], 1'b0};   // TRAIN_TRIPLE_WIDTH = 14 bits
    assign s2_byte_offset     = s2_addr[OFFSET_WIDTH-1:0];
    assign s2_access_size    = s2_req[REQ_SIZE_LSB +: ACCESS_SIZE_WIDTH];
    assign s2_master_id   = s2_req[REQ_MASTER_ID_LSB +: MASTER_ID_WIDTH];
    assign s2_rob_idx     = s2_req[REQ_ROB_IDX_LSB +: ROB_IDX_WIDTH];
    assign s2_port    = s2_req[REQ_PORT_LSB +: PORT_IDX_WIDTH];
    assign s2_store_data   = s2_req[REQ_DATA_LSB +: WRITE_DATA_WIDTH];
    // the fetch of a miss: unique for a store / atomic / unique prefetch; an AMO, vector or prefetch miss is fetched like a read
    // (no operand merge in the MSHR) and not answered by the MSHR (the AMO / vector op retries, the prefetch has nobody to answer)
    assign s2_needs_unique               = s2_pf ? s2_pf_unique : (s2_store || s2_is_atomic);
    assign s2_allocate_is_write     = s2_req[REQ_IS_WRITE_BIT] && !s2_is_amo && !s2_whole_line_access;
    assign s2_allocate_no_response  = s2_is_amo || s2_whole_line_access || s2_pf;
    assign s2_allocate_is_pf  = s2_pf;

    // the operation in S2 is a refill that really installs (a held token does not)
    wire s2_snp;                                                 // a snoop is in S2
    // TIMING OPT (CB-4c, 2026-11-26): from the one-hot kind copy (bit k = s2_valid && s2_kind == k), no decode.
    // !s2_token_held stays a separate AND: its D input (refill_held <- vc_has_free_slot of the victim cache) is late, so it is
    // not folded into a copy. Worked example: a refill token that was not held: copy = 0010, s2_token_held = 0 ->
    // s2_refill_install = 1, s2_maintenance_valid = 0, s2_snp = 0 (old: 1 && (1 == 1) && 1).
    assign s2_refill_install = s2_kind_onehot_copy[KIND_REFILL] && !s2_token_held;   // was s2_valid && (s2_kind == KIND_REFILL) && !s2_token_held
    assign s2_maintenance_valid  = s2_kind_onehot_copy[KIND_MAINTENANCE];                // was s2_valid && (s2_kind == KIND_MAINTENANCE)
    assign s2_snp    = s2_kind_onehot_copy[KIND_SNOOP];                // was s2_valid && (s2_kind == KIND_SNOOP)

    // cache_v2_bank_pipe: the line of the way used in S1 (hit way, victim way or maintenance way), from the registered lines:
    // the victim for the victim cache, the snoop answer data and the line the ECC scrub corrects
    // TIMING OPT (CB-3, 2026-11-26), part c: granule g is picked by its own copy g of s2_write_way (64 AND loads
    // per copy bit instead of 2048 on the two s2_write_way flops). Copy g = decode(s2_write_way) in every cycle, so each
    // granule is the old (s2_write_way == lw) AND-OR. Worked example: s2_write_way = 2, copy 5 = 0100 ->
    // s2_used_way_line[383:320] = bits 383:320 of way 2's line.
    integer line_way_idx;                                                  // loop variable: way
    integer line_granule_idx;                                    // CB-3: loop variable: granule (= copy number)
    always @* begin
        s2_used_way_line = {LINE_WIDTH{1'b0}};
        for (line_granule_idx = 0; line_granule_idx < GRANULES; line_granule_idx = line_granule_idx + 1) begin
            for (line_way_idx = 0; line_way_idx < WAYS; line_way_idx = line_way_idx + 1) begin
                s2_used_way_line[line_granule_idx*GRANULE_DATA_WIDTH +: GRANULE_DATA_WIDTH] = s2_used_way_line[line_granule_idx*GRANULE_DATA_WIDTH +: GRANULE_DATA_WIDTH] |
                    ({GRANULE_DATA_WIDTH{s2_way_onehot_copy[line_granule_idx*WAYS + line_way_idx]}} &
                     s2_lines[line_way_idx*LINE_WIDTH + line_granule_idx*GRANULE_DATA_WIDTH +: GRANULE_DATA_WIDTH]);
            end
        end
    end

    // CB-6: the store read-modify-write merge (was st_merged here) is now store_or_refill_line_proc at the S2 write port.

    // ======================================================================
    // TIMING OPT (S2-I1): the hit way as a one-hot, decoded once from the S2 register s2_write_way
    // ======================================================================
    // s2_write_way is the latest and most loaded signal of S2 (it selects 512-bit lines, syndromes and words; post-synthesis its
    // buffer tree alone is about 169 ps). The paths rebuilt below (AMO result select, ECC flags) take it as the LAST
    // input: everything that does not need the way is computed per way first, then one AND-OR by this one-hot picks it.
    // Exactly one bit is set when s2_write_way names a way (always at WAYS = 4); all zero for a code >= WAYS (WAYS not a power of 2).
    wire [WAYS-1:0] hit_way_onehot;                              // bit w = (s2_write_way == w), WAYS = 4 bits
    generate
        genvar hit_way_idx;                                      // loop variable: way
        for (hit_way_idx = 0; hit_way_idx < WAYS; hit_way_idx = hit_way_idx + 1) begin : g_hit_way_onehot
            // TIMING OPT (CB-3, 2026-11-26), part c: the AMO copy of s2_write_way (= s2_write_way == hit_way_idx); only
            // the AMO arms read it now (the ECC decisions read the control copy)
            assign hit_way_onehot[hit_way_idx] = s2_way_onehot_copy[WAY_COPY_AMO*WAYS + hit_way_idx];   // 1 bit
        end
    endgenerate

    // ======================================================================
    // ECC of the HIT way (data) and of the first erroneous way (tag): flags, syndromes, corrected words
    // ======================================================================
    reg  [HIT_WAY_SYNDROME_WIDTH-1:0] hit_syndromes;                                 // the hit way's syndromes, 56 bits
    reg  [GRANULES-1:0] hit_fixable;                                 // the hit way's correctable granules, 8 bits
    reg                hit_data_correctable;                              // the hit way has a correctable granule
    reg                hit_data_uncorrectable;                              // the hit way has an uncorrectable granule
    reg  [SCRUB_CHECK_WIDTH-1:0] hit_stored_check;                   // CB-6: the hit way's stored check bits, 64 bits
    integer ecc_way_idx;                                                  // loop variable: way
    always @* begin
        hit_syndromes    = {HIT_WAY_SYNDROME_WIDTH{1'b0}};
        hit_fixable     = {GRANULES{1'b0}};
        hit_data_correctable = 1'b0;
        hit_data_uncorrectable = 1'b0;
        hit_stored_check = {SCRUB_CHECK_WIDTH{1'b0}};
        for (ecc_way_idx = 0; ecc_way_idx < WAYS; ecc_way_idx = ecc_way_idx + 1) begin
            // CB-3 part c: the ECC copy of s2_write_way (bit ew = (s2_write_way == ew))
            hit_syndromes    = hit_syndromes    | ({HIT_WAY_SYNDROME_WIDTH{s2_way_onehot_copy[WAY_COPY_ECC*WAYS + ecc_way_idx]}}  & s2_data_syndrome[ecc_way_idx*HIT_WAY_SYNDROME_WIDTH +: HIT_WAY_SYNDROME_WIDTH]);
            // CB-6: the same copy picks the stored check bits, so C, syndrome and parity flag belong to one way
            hit_stored_check = hit_stored_check | ({SCRUB_CHECK_WIDTH{s2_way_onehot_copy[WAY_COPY_ECC*WAYS + ecc_way_idx]}} &
                                                   s2_stored_check[ecc_way_idx*SCRUB_CHECK_WIDTH +: SCRUB_CHECK_WIDTH]);
            hit_fixable     = hit_fixable     | ({GRANULES{s2_way_onehot_copy[WAY_COPY_ECC*WAYS + ecc_way_idx]}} & s2_data_granule_correctable[ecc_way_idx*GRANULES +: GRANULES]);
            hit_data_correctable = hit_data_correctable | (s2_way_onehot_copy[WAY_COPY_ECC*WAYS + ecc_way_idx] & s2_data_way_correctable[ecc_way_idx]);
            hit_data_uncorrectable = hit_data_uncorrectable | (s2_way_onehot_copy[WAY_COPY_ECC*WAYS + ecc_way_idx] & s2_data_way_uncorrectable[ecc_way_idx]);
        end
    end
    // the first way with a correctable tag error (find-first over 4 flops), its tag and its syndrome
    reg  [WAYS-1:0]    tag_scrub_way_onehot;                           // one-hot (or zero), 4 bits
    reg                tag_scrub_seen;                             // a lower way already has the error
    reg  [WAY_WIDTH-1:0]   tag_scrub_way;                              // its number, 2 bits
    reg  [TAG_WIDTH-1:0]   tag_scrub_raw_tag;                              // its raw tag, 50 bits
    reg  [TAG_HAMMING_WIDTH-1:0] tag_scrub_syndrome;                           // its syndrome, 6 bits
    wire               tag_correctable_any;                            // some valid way has a correctable tag error
    wire               tag_uncorrectable_any;                               // some valid way has an uncorrectable tag error
    integer tag_way_idx;                                                  // loop variable: way
    always @* begin
        tag_scrub_seen = 1'b0;
        tag_scrub_way  = {WAY_WIDTH{1'b0}};
        tag_scrub_raw_tag  = {TAG_WIDTH{1'b0}};
        tag_scrub_syndrome = {TAG_HAMMING_WIDTH{1'b0}};
        for (tag_way_idx = 0; tag_way_idx < WAYS; tag_way_idx = tag_way_idx + 1) begin
            tag_scrub_way_onehot[tag_way_idx] = s2_tag_correctable[tag_way_idx] & ~tag_scrub_seen;
            tag_scrub_seen       = tag_scrub_seen | s2_tag_correctable[tag_way_idx];
            tag_scrub_way        = tag_scrub_way  | ({WAY_WIDTH{tag_scrub_way_onehot[tag_way_idx]}} & tag_way_idx[WAY_WIDTH-1:0]);
            tag_scrub_raw_tag        = tag_scrub_raw_tag  | ({TAG_WIDTH{tag_scrub_way_onehot[tag_way_idx]}} & s2_tags[tag_way_idx*TAG_WIDTH +: TAG_WIDTH]);
            tag_scrub_syndrome       = tag_scrub_syndrome | ({TAG_HAMMING_WIDTH{tag_scrub_way_onehot[tag_way_idx]}} & s2_tag_syndrome[tag_way_idx*TAG_HAMMING_WIDTH +: TAG_HAMMING_WIDTH]);
        end
    end
    assign tag_correctable_any = |s2_tag_correctable;
    assign tag_uncorrectable_any    = |s2_tag_uncorrectable;
    // the ECC decisions of this cycle (a tracked, cacheable, served hit; or the tag block of S1)
    wire ecc_data_scrub;                                           // data CE in the hit way: scrub, no answer, re-issue
    wire ecc_data_uncorrectable;                                            // data UE in the hit way: answer as today, sticky flag
    wire ecc_tag_blocked;                                            // the request was blocked by a tag error: re-issue
    wire ecc_tag_scrub_wr;                                         // ... and a correctable tag is written now
    wire ecc_tag_uncorrectable;                                             // ... and only uncorrectable tag errors exist (sticky flag)
    // TIMING OPT (S2-I1): the two data ECC decisions with the hit way LAST. Before: the way AND-OR of the CE / UE flags
    // (hit_data_correctable, hit_data_uncorrectable), then the AND with the request qualifiers and the NOT of UE: way tree + 2 AO levels + AND.
    // Now: the qualifiers and "CE and not UE" are formed per way from S2 registers only (early), and the one-hot hit way
    // picks the result in one AND-OR (AO22 + OR2 at WAYS = 4), saving about 1 to 2 gate levels (about 20 to 30 ps) on the
    // ecc_correctable / ecc_uncorrectable / s3_amo_valid flops and on the decision (s2_rsp_valid, act_*) and the write select.
    // Same function: for the selected way k, (q & ce[k] & !ue[k]) = q & hit_data_correctable & !hit_data_uncorrectable; no way selected -> 0 both.
    wire            live_cacheable_hit;                          // a live, cacheable, served hit is in S2 (early, 1 bit)
    wire [WAYS-1:0] way_data_scrub_flag;                           // per way: that hit would be scrubbed (CE, no UE), WAYS = 4 bits
    wire [WAYS-1:0] way_data_uncorrectable_flag;                            // per way: that hit has an uncorrectable granule, WAYS = 4 bits
    assign live_cacheable_hit = s2_live && s2_cacheable && s2_hit;
    assign way_data_scrub_flag  = {WAYS{live_cacheable_hit}} & s2_data_way_correctable & ~s2_data_way_uncorrectable;   // WAYS = 4 bits
    assign way_data_uncorrectable_flag   = {WAYS{live_cacheable_hit}} & s2_data_way_uncorrectable;                 // WAYS = 4 bits
    // old form (kept for reference): ecc_data_uncorrectable = s2_live && s2_cacheable && s2_hit && hit_data_uncorrectable;
    //                                ecc_data_scrub = s2_live && s2_cacheable && s2_hit && hit_data_correctable && !hit_data_uncorrectable;
    // CB-3 part c: the control copy of s2_write_way (a few loads), not hit_way_onehot (now the AMO copy)
    assign ecc_data_uncorrectable    = |(s2_way_onehot_copy[WAY_COPY_CONTROL*WAYS +: WAYS] & way_data_uncorrectable_flag);
    assign ecc_data_scrub   = |(s2_way_onehot_copy[WAY_COPY_CONTROL*WAYS +: WAYS] & way_data_scrub_flag);
    // TIMING OPT (CB-4c): copy GRANULES + 1 (9) of s2_live (= s2_live in every cycle), so the decision copy keeps 2
    // loads. Example: a live load blocked by a tag CE in S1: copy 9 = 1, s2_tag_blocked = 1 -> 1 (as before).
    assign ecc_tag_blocked    = s2_live_copy[GRANULES + 1] && s2_tag_blocked;
    assign ecc_tag_scrub_wr = ecc_tag_blocked && tag_correctable_any;
    assign ecc_tag_uncorrectable     = ecc_tag_blocked && !tag_correctable_any && tag_uncorrectable_any;
    // the corrected line (8 x l1d_ecc_fix on the hit way's line, output port s2_scrub_line, CB-6), its check bits
    // (s2_scrub_check, CB-6) and the corrected tag
    wire [TAG_WIDTH-1:0]  scrub_fixed_tag;                                 // the erroneous way's tag put right, 50 bits
    generate
        if (HAS_ECC != 0) begin : g_ecc_fix
            genvar fix_granule_idx;                                           // loop variable: granule
            for (fix_granule_idx = 0; fix_granule_idx < GRANULES; fix_granule_idx = fix_granule_idx + 1) begin : g_fix_granule
                l1d_ecc_fix #(.DATA_WIDTH(GRANULE_DATA_WIDTH), .HAMMING_WIDTH(DATA_HAMMING_WIDTH)) u_granule_ecc_fix (
                    .data       (s2_used_way_line[fix_granule_idx*GRANULE_DATA_WIDTH +: GRANULE_DATA_WIDTH]),
                    .syndrome   (hit_syndromes[fix_granule_idx*DATA_HAMMING_WIDTH +: DATA_HAMMING_WIDTH]),
                    .fix_enable (hit_fixable[fix_granule_idx]),
                    .fixed_data      (s2_scrub_line[fix_granule_idx*GRANULE_DATA_WIDTH +: GRANULE_DATA_WIDTH])
                );
                // TIMING OPT (CB-6, 2026-11-28): the check bits of the corrected granule from the STORED check bits, no encoder (A1(e')).
                // l1d_ecc_enc is XOR-only: enc(fixed) = enc(data) ^ enc(flip), enc(data) = stored ^ delta with
                // delta = {parity_odd ^ ^syndrome, syndrome}; a flip of data bit d (only when syndrome = position of d)
                // encodes to {~^syndrome, syndrome}, and then parity_odd = 1, so the two cancel:
                //   fixed check = flips ? stored : stored ^ delta          (exact for every syndrome, docs/CB6_DESIGN.md 6.4)
                // Example: data bit at position 15 flipped -> syndrome 15, odd -> flips -> stored bits kept;
                //          Hamming bit 2 flipped -> syndrome 4 (no data bit) -> stored ^ {1^1, 0000100}: bit 2 put right.
                wire [DATA_HAMMING_WIDTH-1:0] granule_syndrome;          // the hit way's syndrome of granule fg, DATA_HAMMING_WIDTH = 7 bits
                wire                  granule_flips_data;        // u_granule_ecc_fix flips one data bit of granule fg
                wire [DATA_ECC_WIDTH-1:0] granule_check_delta;       // stored ^ recomputed check bits, DATA_ECC_WIDTH = 8 bits
                assign granule_syndrome    = hit_syndromes[fix_granule_idx*DATA_HAMMING_WIDTH +: DATA_HAMMING_WIDTH];
                assign granule_flips_data  = hit_fixable[fix_granule_idx] & DATA_POSITION_MASK[granule_syndrome];
                assign granule_check_delta = {hit_fixable[fix_granule_idx] ^ (^granule_syndrome), granule_syndrome};
                assign s2_scrub_check[fix_granule_idx*DATA_ECC_WIDTH +: DATA_ECC_WIDTH] =
                       hit_stored_check[fix_granule_idx*DATA_ECC_WIDTH +: DATA_ECC_WIDTH] ^
                       ({DATA_ECC_WIDTH{~granule_flips_data}} & granule_check_delta);
            end
            // TIMING OPT (2g5-3, 2026-12-03): the tag fix and its encoder per way, the way pick behind them. test_dose_3
            // iteration 1 (ASAP7, 400 ps, l1d_bank): s2_tag_correctable[1] -> 2 BUF -> find-first NAND -> 2 BUF -> raw tag
            // AND-OR -> l1d_ecc_fix -> s2_write_tag -> l1d_ecc_enc in l1d_bank_r -> tag macro b_wdata: -74.4 ps.
            // Old: fixed = fix(raw tag of the picked way, its syndrome, enable = tag_correctable_any), check = enc(s2_write_tag).
            // New: fixed_w = fix(s2_tags[w], syndrome_w, enable = s2_tag_correctable[w]) and check_w = enc(fixed_w) from flops
            // only, then one AND-OR by tag_scrub_way_onehot. Exact: the picked way k has s2_tag_correctable[k] = 1 =
            // tag_correctable_any, so fixed_k is the old fixed tag; no way picked (tag_correctable_any = 0): the old fix with
            // enable 0 gave the raw tag 0 (AND-OR of nothing), the new pick gives 0 too.
            // Worked example: way 2 tag with bit 7 flipped, ways 0, 1 clean: onehot = 0100 -> fixed_2 (bit 7 put right) and
            //   enc(fixed_2).
            genvar fix_way_idx;                                          // loop variable: way
            wire [WAYS*TAG_WIDTH-1:0]           way_fixed_tag;           // fix(s2_tags[w]), 4*50 = 200 bits
            wire [WAYS*(TAG_HAMMING_WIDTH+1)-1:0] way_fixed_tag_check;   // enc(way_fixed_tag[w]), 4*7 = 28 bits
            for (fix_way_idx = 0; fix_way_idx < WAYS; fix_way_idx = fix_way_idx + 1) begin : g_tag_fix_way
                l1d_ecc_fix #(.DATA_WIDTH(TAG_WIDTH), .HAMMING_WIDTH(TAG_HAMMING_WIDTH)) u_tag_ecc_fix (
                    .data       (s2_tags[fix_way_idx*TAG_WIDTH +: TAG_WIDTH]),
                    .syndrome   (s2_tag_syndrome[fix_way_idx*TAG_HAMMING_WIDTH +: TAG_HAMMING_WIDTH]),
                    .fix_enable (s2_tag_correctable[fix_way_idx]),
                    .fixed_data (way_fixed_tag[fix_way_idx*TAG_WIDTH +: TAG_WIDTH])
                );
                l1d_ecc_enc #(.DATA_WIDTH(TAG_WIDTH), .HAMMING_WIDTH(TAG_HAMMING_WIDTH)) u_fixed_tag_ecc_enc (
                    .data       (way_fixed_tag[fix_way_idx*TAG_WIDTH +: TAG_WIDTH]),
                    .check_bits (way_fixed_tag_check[fix_way_idx*(TAG_HAMMING_WIDTH+1) +: TAG_HAMMING_WIDTH+1])
                );
            end
            reg [TAG_WIDTH-1:0]         picked_fixed_tag;                // the scrub way's fixed tag, 50 bits
            reg [TAG_HAMMING_WIDTH:0]   picked_fixed_tag_check;          // its check bits, 7 bits
            wire [TAG_HAMMING_WIDTH:0]  line_tag_check;                  // enc(the S2 line's tag), 7 bits
            integer pick_way_idx;                                        // loop variable: way
            always @* begin : fixed_tag_pick_proc
                picked_fixed_tag       = {TAG_WIDTH{1'b0}};
                picked_fixed_tag_check = {(TAG_HAMMING_WIDTH+1){1'b0}};
                for (pick_way_idx = 0; pick_way_idx < WAYS; pick_way_idx = pick_way_idx + 1) begin
                    picked_fixed_tag       = picked_fixed_tag | ({TAG_WIDTH{tag_scrub_way_onehot[pick_way_idx]}} &
                                             way_fixed_tag[pick_way_idx*TAG_WIDTH +: TAG_WIDTH]);
                    picked_fixed_tag_check = picked_fixed_tag_check | ({(TAG_HAMMING_WIDTH+1){tag_scrub_way_onehot[pick_way_idx]}} &
                                             way_fixed_tag_check[pick_way_idx*(TAG_HAMMING_WIDTH+1) +: TAG_HAMMING_WIDTH+1]);
                end
            end // always fixed_tag_pick_proc
            l1d_ecc_enc #(.DATA_WIDTH(TAG_WIDTH), .HAMMING_WIDTH(TAG_HAMMING_WIDTH)) u_line_tag_ecc_enc (
                .data       (s2_line_addr[LINE_ADDR_TAG_LSB +: TAG_WIDTH]),
                .check_bits (line_tag_check)
            );
            assign scrub_fixed_tag    = picked_fixed_tag;
            assign s2_write_tag_check = ecc_tag_scrub_wr ? picked_fixed_tag_check : line_tag_check;   // = enc(s2_write_tag), 7 bits
        end else begin : g_no_ecc_fix
            assign s2_scrub_line = s2_used_way_line;
            assign scrub_fixed_tag  = tag_scrub_raw_tag;
            assign s2_write_tag_check = {(TAG_HAMMING_WIDTH+1){1'b0}};   // 2g5-3: no tag check bits without ECC, 7 bits
            assign s2_scrub_check = {SCRUB_CHECK_WIDTH{1'b0}};       // CB-6: no check bits without ECC, 64 bits
        end
    endgenerate

    // ======================================================================
    // Load data: from the cache line and from a victim-cache line
    // ======================================================================
    // ---- load data: pick the requested bytes out of the cache line (hit_load_data) and out of a victim-cache line (vc_load_data) ----
    wire [WRITE_DATA_WIDTH-1:0] vc_load_data;                 // the requested bytes of the victim-cache line, 64 bits
    // cache_v2_bank_pipe: the hit word = the registered word of the hit way (cut per way in S1): one AND-OR, no shifter here
    reg  [WRITE_DATA_WIDTH-1:0] hit_load_data;                 // WRITE_DATA_WIDTH = 64 bits
    integer load_way_idx;                                           // loop variable: way
    always @* begin
        hit_load_data = {WRITE_DATA_WIDTH{1'b0}};
        for (load_way_idx = 0; load_way_idx < WAYS; load_way_idx = load_way_idx + 1)
            hit_load_data = hit_load_data | ({WRITE_DATA_WIDTH{s2_way_onehot_copy[WAY_COPY_LOAD_WORD*WAYS + load_way_idx]}} &   // CB-3: word copy
                                   s2_load_words[load_way_idx*WRITE_DATA_WIDTH +: WRITE_DATA_WIDTH]);
    end
    l1d_resp_gen #(.BLOCK_BYTES(LINE_BYTES), .WRITE_DATA_WIDTH(WRITE_DATA_WIDTH),
                   .ACCESS_SIZE_WIDTH(ACCESS_SIZE_WIDTH), .OFFSET_WIDTH(OFFSET_WIDTH)) u_vc_load_rsp_gen (
        .source_block (vc_hit_line_data), .byte_offset (s2_byte_offset), .access_size (s2_access_size), .load_data (vc_load_data)
    );

    // ======================================================================
    // Stage 2 decision for a CPU request or a prefetch op
    // ======================================================================
    reg  rsp_from_vc;                                      // the answer takes victim-cache data
    reg  rsp_sc_fail;                                       // the answer is a failed SC: data word = 1
    reg  rsp_zero;                                         // the answer data word is 0 (non-cacheable AMO)
    reg  [1:0] pf_result;                                 // the prefetch outcome (PF_FB_*)
    wire vc_line_present;                                 // the victim cache holds a usable copy (VALID or WBPEND)
    assign vc_line_present = vc_hit && ((vc_hit_slot_state == VC_SLOT_VALID) || (vc_hit_slot_state == VC_SLOT_WB_PEND));

    // The decision tree (see the header, first match wins). Defaults first (no response, no allocation, no action), then the branches.
    always @* begin
        s2_rsp_valid    = 1'b0;
        rsp_from_vc = 1'b0;
        rsp_sc_fail  = 1'b0;
        rsp_zero    = 1'b0;
        mshr_allocate    = 1'b0;
        mshr_allocate_swap     = 1'b0;
        vc_swap_start    = 1'b0;
        nc_allocate    = 1'b0;
        s2_action_valid  = 1'b0;
        s2_action_code   = ACTION_NONE;
        s2_action_wait_id     = {WAIT_ID_WIDTH{1'b0}};
        pf_result  = PF_FEEDBACK_DROPPED;
        if (s2_lsu_pf) begin
            // cache_v6: a prefetch op. Never an answer, never a tracker action, never a reservation event. The line is in the
            // cache or already on its way -> dropped with the reason; else a prefetch MSHR entry fetches it (at most
            // PF_MSHR_MAX per bank), else dropped (no room).
            if (s2_tag_hit || vc_line_present) begin
                pf_result = PF_FEEDBACK_IN_CACHE;
            end else if (mshr_hit) begin
                pf_result = PF_FEEDBACK_IN_FLIGHT;
            end else if (mshr_can_allocate && prefetch_can_allocate) begin
                mshr_allocate   = 1'b1;
                pf_result = PF_FEEDBACK_ISSUED;
            end else begin
                pf_result = PF_FEEDBACK_DROPPED;
            end
        end else if (s2_lsu && s2_kill) begin
            // a fresh request cancelled in R (deps, or a write to its set at its read edge): nothing changed; its entry goes
            // back to READY (ACTION_NONE with s2_kill, read by the tracker) and is booked again by the normal rules (rule F-0)
            s2_action_valid = 1'b1;
            s2_action_code  = ACTION_NONE;
        end else if (s2_live) begin
            // TIMING OPT (CB-4c, 2026-11-26): was "else if (s2_lsu)". The two branches above were not taken, so
            // !(s2_lsu && s2_pf) and !(s2_lsu && s2_kill): here s2_lsu = s2_lsu && !s2_pf && !s2_kill = s2_live,
            // and s2_live is the decision flop copy (8): no decode in front of the tree.
            // Example: a cacheable load hit, not a ghost, not a prefetch: s2_live = 1 -> this branch (as before);
            //   a prefetch takes the first branch, a ghost the second (s2_live = 0 for both).
            if (s2_tag_blocked) begin
                // cache_v6: a tag ECC error in a valid way of the set made the hit / miss decision unreliable: S1 blocked the
                // request; the tag is corrected and written now (ecc_tag_scrub_wr) and the request is re-issued from its entry
                s2_action_valid = 1'b1;
                s2_action_code  = ACTION_WAIT_ECC_SCRUB;
            end else if (!s2_cacheable) begin
                if (s2_is_sc) begin
                    s2_rsp_valid   = 1'b1;                              // non-cacheable SC: fail, no access
                    rsp_sc_fail = 1'b1;
                end else if (s2_is_amo) begin
                    s2_rsp_valid = 1'b1;                                // cache_v2_bank_pipe: non-cacheable AMO: answer 0, no access
                    rsp_zero = 1'b1;
                end else begin
                    // non-cacheable (LR / AMO halves too, with no reservation or lock)
                    s2_action_valid = 1'b1;
                    if (nc_can_allocate) begin
                        nc_allocate  = 1'b1;
                        s2_action_code = ACTION_OWNED;
                    end else begin
                        s2_action_code = ACTION_WAIT_NC;
                    end
                end
            end else if (s2_sc_fail) begin
                s2_rsp_valid   = 1'b1;                                  // SC without a valid reservation: fail
                rsp_sc_fail = 1'b1;
            end else if (s2_hit && ecc_data_scrub) begin
                // cache_v6: a correctable error in the hit way's line: no answer and no store write; the corrected line is
                // written now (s2_line_wr with s2_scrub_line) and the request is re-issued from its entry (it then reads the clean line)
                s2_action_valid = 1'b1;
                s2_action_code  = ACTION_WAIT_ECC_SCRUB;
            end else if (s2_hit) begin
                s2_rsp_valid = 1'b1;                                    // (1) hit: load data or store ack (a UE answers too: sticky flag)
            end else if (mshr_hit) begin
                s2_action_valid = 1'b1;                                  // line already coming: wait for it
                s2_action_code  = ACTION_WAIT_MSHR;
                s2_action_wait_id    = mshr_hit_entry_id;
            end else if (vc_hit && vc_hit_slot_state == VC_SLOT_VALID) begin
                if (!s2_needs_unique) begin
                    s2_rsp_valid    = 1'b1;                             // (3) victim-cache hit answers the load
                    rsp_from_vc = 1'b1;
                    if (mshr_can_allocate) begin                            // and the line is swapped back
                        mshr_allocate = 1'b1;
                        mshr_allocate_swap  = 1'b1;
                        vc_swap_start = 1'b1;
                    end
                end else begin
                    s2_action_valid = 1'b1;
                    if (mshr_can_allocate) begin                            // store class: swap back, then retry
                        mshr_allocate  = 1'b1;
                        mshr_allocate_swap   = 1'b1;
                        vc_swap_start  = 1'b1;
                        s2_action_code = ACTION_WAIT_MSHR;
                        s2_action_wait_id   = mshr_allocate_entry_id;
                    end else begin
                        s2_action_code = ACTION_WAIT_ANY_MSHR;
                    end
                end
            end else if (vc_hit && vc_hit_slot_state == VC_SLOT_WB_PEND) begin
                if (!s2_needs_unique) begin
                    s2_rsp_valid    = 1'b1;                             // load answered from the slot
                    rsp_from_vc = 1'b1;
                end else begin
                    s2_action_valid = 1'b1;                              // store class: wait for the B response,
                    s2_action_code  = ACTION_WAIT_VC;                           // then fetch from memory
                    s2_action_wait_id    = vc_hit_slot;
                end
            end else if (vc_hit) begin
                s2_action_valid = 1'b1;                                  // MOVING slot: its MSHR entry will free
                s2_action_code  = ACTION_WAIT_ANY_MSHR;
            end else begin
                s2_action_valid = 1'b1;                                  // real miss (or upgrade): fetch
                if (mshr_can_allocate) begin
                    mshr_allocate  = 1'b1;
                    if (s2_is_amo || s2_whole_line_access) begin
                        // cache_v2_bank_pipe: an AMO miss is fetched WITHOUT an answer (no_response); the AMO waits for that entry,
                        // is retried after the install and is then computed in the pipeline as a hit.
                        // cache_v5 C-20: a vector load / store miss does the same (the MSHR answers only 64-bit words): after the
                        // install the retry hits; a vector store then writes its whole line (CC-15: fetch, then overwrite)
                        s2_action_code = ACTION_WAIT_MSHR;
                        s2_action_wait_id   = mshr_allocate_entry_id;
                    end else begin
                        s2_action_code = ACTION_OWNED;
                    end
                end else begin
                    s2_action_code = ACTION_WAIT_ANY_MSHR;
                end
            end
        end
    end

    // ======================================================================
    // The S2 write port: a store hit's merged line, the ECC-corrected line, the refill line; the tag (refill or fix)
    // ======================================================================
    wire store_hit_wr;                                           // a served store-class hit (not an AMO, not scrubbed) writes its line
    // TIMING OPT (CB-4c): copy GRANULES + 1 (9) of s2_live (= s2_live in every cycle). Example: a store hit in
    // way 1 without CE: copy 9 = 1, ecc_data_scrub = 0 -> store_hit_wr = 1, s2_line_wr = 1 (as before).
    assign store_hit_wr  = s2_live_copy[GRANULES + 1] && s2_hit && s2_store && !s2_is_amo && !ecc_data_scrub;
    assign s2_line_wr      = store_hit_wr || ecc_data_scrub;
    assign s2_tag_scrub_wr = ecc_tag_scrub_wr;
    assign s2_write_way  = ecc_tag_scrub_wr ? tag_scrub_way : s2_way;
    // TIMING OPT (CB-3, 2026-11-26), part c: the write way one-hot for the SRAM enables (l1d_bank_r: tag_wr_way_onehot,
    // data array b_en / b_we), from the control copy. = decode(s2_write_way): ecc_tag_scrub_wr = 1 needs
    // tag_correctable_any (some s2_tag_correctable bit), so tag_scrub_way_onehot is one-hot at tag_scrub_way; else the copy = decode(s2_write_way).
    // Worked example: a store hit in way 1 -> 0010; a tag fix of way 3 (lowest CE way) -> 1000.
    assign s2_write_way_onehot = ecc_tag_scrub_wr ? tag_scrub_way_onehot : s2_way_onehot_copy[WAY_COPY_CONTROL*WAYS +: WAYS];
    // TIMING OPT (CB-3), part c: the scrub select per granule from that granule's own copy (64 loads each), so
    // ecc_data_scrub / store_hit_wr keep a small fan-out (decision, s2_line_wr -> b_en).
    // s2_scrub_granule_mask[g] = |(copy g & way_data_scrub_flag) = ecc_data_scrub (CB-6: an output port, read by u_r only).
    // Worked example: a store hit in way 1, no CE: every s2_scrub_granule_mask = 0 -> u_r writes
    //   s2_store_or_refill_line (the merged store line); a CE in way 1: 1 -> u_r writes s2_scrub_line (as before).
    // TIMING OPT (CB-6, 2026-11-28): the line u_r ENCODES for an S2 store or refill write, from flops and one-hot selects
    // only. No S2 decision (s2_hit, ecc_data_scrub, store_hit_wr) and no scrub data enters it: the scrub word and the
    // final AMO / scrub / store select are in l1d_bank_r, behind the encoders. Per byte ONE AND-OR level:
    //   live op (store hit; a scrub is replaced in u_r): be ? store byte : old byte;  no live op (refill): refill byte.
    // Exact on every S2 write (section 6.3 of docs/CB6_DESIGN.md): a store write has s2_live = 1, a refill has
    // s2_live = 0 (kind KIND_REFILL), a scrub is overridden by s2_scrub_granule_mask in u_r. Other cycles: not written.
    // The store read-modify-write (user decision 2026-11-03: no byte-write-enable memory, for ASIC): the store read its
    // line at the grant like every request; in S2 its bytes are merged into the hit way's old line (s2_used_way_line, from
    // registers) and the WHOLE line is written. The old line is current: a same-set store is ordered by the tracker (one
    // issued fresh in the write cycle is cancelled in R, last_write_hit), and snoops / refills / flush tokens are not booked while
    // a store is in R, S1 or S2.
    // Worked example: store of 1 byte at offset 9, way 1 hit: bytes 8..15 (granule 1) -> new_sel = 0000_0010,
    //   old_sel = 1111_1101 -> byte 9 = store byte, other bytes = s2_used_way_line; a refill: live copies 0 -> s2_install_line_data.
    // TIMING OPT (2g5-2, 2026-12-03): the byte selects are flops of u_s1 with a different D each (s2_new_byte_sel,
    // s2_keep_byte_sel, s2_keep_way_sel; see onehot_copy_proc in l1d_bank_s1). Before, they were built here from the
    // live and way copies, which synthesis merges into one flop each (no keep attribute, SYNTH_RULES S-1): the old-byte
    // way select hung behind a 5-level buffer tree (test_dose_3 iteration 1: -89.4 ps into the data macro b_wdata).
    // Old: new_sel[b] = live_g & be[b]; old byte = live_g & ~be[b] & OR_w(way_copy_g[w] & line_w[b]).
    // New: new_sel[b] = s2_new_byte_sel[b]; old byte = s2_keep_byte_sel[b] & OR_w(s2_keep_way_sel[g,w] & line_w[b]);
    // the same value in every cycle (l1d_bank_s1 gives the proof). The refill leg (~live_g & install) is unchanged.
    genvar write_granule_idx;                                    // loop variable: granule
    generate
        for (write_granule_idx = 0; write_granule_idx < GRANULES; write_granule_idx = write_granule_idx + 1) begin : g_write_granule
            // TIMING OPT (CB-4c, 2026-11-26): granule g reads its own live copy g (fan-out 2, CB-6: about 80), so the
            // fix leg of granule g starts at its own flop and no granule waits for the decode or the buffer tree of
            // s2_live. Old fix term: |(copy g & way_data_scrub_flag) with way_data_scrub_flag = {WAYS{s2_live && s2_cacheable &&
            // s2_hit}} & s2_data_way_correctable & ~s2_data_way_uncorrectable; the live && cache && hit factor is common to every way, so it moves
            // out of the AND-OR, and live copy g (= s2_live) replaces s2_live: the same value in every cycle.
            // Worked example: a store hit in way 1 with a CE in way 1: live copy g = 1, s2_cacheable = 1, s2_hit = 1,
            //   copy g & ce & ~ue = 0010 -> s2_scrub_granule_mask[g] = 1 -> s2_scrub_line. Without the CE: 0. A ghost: 0.
            assign s2_scrub_granule_mask[write_granule_idx]   =
                   s2_live_copy[write_granule_idx] && s2_cacheable && s2_hit &&
                   (|(s2_way_onehot_copy[write_granule_idx*WAYS +: WAYS] & s2_data_way_correctable & ~s2_data_way_uncorrectable));   // WAYS = 4 bits
        end
    endgenerate
    integer store_byte_idx;                                      // CB-6: loop variable: byte of the line
    integer keep_way_idx;                                        // 2g5-2: loop variable: way of the old byte
    always @* begin : store_or_refill_line_proc
        for (store_byte_idx = 0; store_byte_idx < LINE_BYTES; store_byte_idx = store_byte_idx + 1) begin
            s2_store_or_refill_line[store_byte_idx*8 +: 8] =
                ({8{s2_new_byte_sel[store_byte_idx]}}                         & s2_store_line_data[store_byte_idx*8 +: 8]) |
                ({8{~s2_live_copy[store_byte_idx / WRITE_DATA_BYTES]}}            & s2_install_line_data[store_byte_idx*8 +: 8]);
            for (keep_way_idx = 0; keep_way_idx < WAYS; keep_way_idx = keep_way_idx + 1)
                s2_store_or_refill_line[store_byte_idx*8 +: 8] = s2_store_or_refill_line[store_byte_idx*8 +: 8] |
                    ({8{s2_keep_byte_sel[store_byte_idx] & s2_keep_way_sel[(store_byte_idx / WRITE_DATA_BYTES)*WAYS + keep_way_idx]}} &
                     s2_lines[keep_way_idx*LINE_WIDTH + store_byte_idx*8 +: 8]);
        end
    end // always store_or_refill_line_proc

    // TIMING OPT (2g5-2, 2026-12-03): the check bits of s2_store_or_refill_line, made here instead of by one encoder per
    // granule in l1d_bank_r behind the way select. The ECC code is linear (every check bit is an XOR of data bits, enc(0)
    // = 0), and the three legs of a byte are disjoint (new: live & be, keep: live & ~be, refill: ~live) and the way
    // select is one-hot, so the OR of the legs is their XOR and
    //   enc(line_g) = enc(new_g) ^ (~live_g & enc(install_g)) ^ XOR_w(keep_way_sel[g,w] & enc(keep_g & line_w_g)).
    // Every encoder input is a flop AND a flop; the late selects (live, way) meet the 8 check bits of each source
    // after the encoders, one AND level and the XOR of 6 terms. Cost: 6 encoders per granule instead of 1.
    // Worked example: a 1-byte store at offset 9, way 1: granule 1 check = enc(store byte 9 only) ^ enc(way 1 bytes
    //   8, 10..15) = enc(merged granule 1); granule 0 check = enc(way 1 granule 0) (new leg 0, refill leg 0).
    generate
        if (HAS_ECC != 0) begin : g_store_or_refill_ecc
            genvar check_granule_idx;                            // loop variable: granule
            genvar check_way_idx;                                // loop variable: way
            for (check_granule_idx = 0; check_granule_idx < GRANULES; check_granule_idx = check_granule_idx + 1) begin : g_check_granule
                wire [GRANULE_DATA_WIDTH-1:0]   new_granule;          // the store bytes of the granule, 64 bits
                wire [DATA_HAMMING_WIDTH:0]     new_check;            // enc(new_granule), 8 bits
                wire [DATA_HAMMING_WIDTH:0]     install_check;        // enc(refill granule), 8 bits
                wire [WAYS*(DATA_HAMMING_WIDTH+1)-1:0] keep_check;    // enc(kept bytes of way w), 4*8 = 32 bits
                wire [DATA_HAMMING_WIDTH:0]     keep_check_picked;    // the hit way's, 8 bits
                genvar new_byte_idx;                             // loop variable: byte of the granule
                for (new_byte_idx = 0; new_byte_idx < WRITE_DATA_BYTES; new_byte_idx = new_byte_idx + 1) begin : g_new_byte
                    assign new_granule[new_byte_idx*8 +: 8] = {8{s2_new_byte_sel[check_granule_idx*WRITE_DATA_BYTES + new_byte_idx]}} &
                                                              s2_store_line_data[(check_granule_idx*WRITE_DATA_BYTES + new_byte_idx)*8 +: 8];
                end
                l1d_ecc_enc #(.DATA_WIDTH(GRANULE_DATA_WIDTH), .HAMMING_WIDTH(DATA_HAMMING_WIDTH)) u_new_ecc_enc (
                    .data       (new_granule),
                    .check_bits (new_check)
                );
                l1d_ecc_enc #(.DATA_WIDTH(GRANULE_DATA_WIDTH), .HAMMING_WIDTH(DATA_HAMMING_WIDTH)) u_install_ecc_enc (
                    .data       (s2_install_line_data[check_granule_idx*GRANULE_DATA_WIDTH +: GRANULE_DATA_WIDTH]),
                    .check_bits (install_check)
                );
                for (check_way_idx = 0; check_way_idx < WAYS; check_way_idx = check_way_idx + 1) begin : g_keep_way
                    wire [GRANULE_DATA_WIDTH-1:0] keep_granule;     // kept bytes of this way's granule, 64 bits
                    genvar keep_byte_idx;                        // loop variable: byte of the granule
                    for (keep_byte_idx = 0; keep_byte_idx < WRITE_DATA_BYTES; keep_byte_idx = keep_byte_idx + 1) begin : g_keep_byte
                        assign keep_granule[keep_byte_idx*8 +: 8] = {8{s2_keep_byte_sel[check_granule_idx*WRITE_DATA_BYTES + keep_byte_idx]}} &
                               s2_lines[check_way_idx*LINE_WIDTH + (check_granule_idx*WRITE_DATA_BYTES + keep_byte_idx)*8 +: 8];
                    end
                    l1d_ecc_enc #(.DATA_WIDTH(GRANULE_DATA_WIDTH), .HAMMING_WIDTH(DATA_HAMMING_WIDTH)) u_keep_ecc_enc (
                        .data       (keep_granule),
                        .check_bits (keep_check[check_way_idx*(DATA_HAMMING_WIDTH+1) +: DATA_HAMMING_WIDTH+1])
                    );
                end
                // the hit way's kept-byte check bits: AND per way with its select, XOR over the ways (one-hot, = the OR)
                wire [(WAYS+1)*(DATA_HAMMING_WIDTH+1)-1:0] keep_check_chain;  // running XOR over ways 0..w-1, (4+1)*8 = 40 bits
                assign keep_check_chain[0 +: DATA_HAMMING_WIDTH+1] = {(DATA_HAMMING_WIDTH+1){1'b0}};
                for (check_way_idx = 0; check_way_idx < WAYS; check_way_idx = check_way_idx + 1) begin : g_keep_pick
                    assign keep_check_chain[(check_way_idx+1)*(DATA_HAMMING_WIDTH+1) +: DATA_HAMMING_WIDTH+1] =                // 8 bits
                           keep_check_chain[check_way_idx*(DATA_HAMMING_WIDTH+1) +: DATA_HAMMING_WIDTH+1] ^
                           ({(DATA_HAMMING_WIDTH+1){s2_keep_way_sel[check_granule_idx*WAYS + check_way_idx]}} &
                            keep_check[check_way_idx*(DATA_HAMMING_WIDTH+1) +: DATA_HAMMING_WIDTH+1]);
                end
                assign keep_check_picked = keep_check_chain[WAYS*(DATA_HAMMING_WIDTH+1) +: DATA_HAMMING_WIDTH+1];       // 8 bits
                assign s2_store_or_refill_check[check_granule_idx*(DATA_HAMMING_WIDTH+1) +: DATA_HAMMING_WIDTH+1] =      // 8 bits
                       new_check ^ ({(DATA_HAMMING_WIDTH+1){~s2_live_copy[check_granule_idx]}} & install_check) ^ keep_check_picked;
            end
        end else begin : g_no_store_or_refill_ecc
            assign s2_store_or_refill_check = {SCRUB_CHECK_WIDTH{1'b0}};
        end
    endgenerate
    assign s2_write_tag  = ecc_tag_scrub_wr ? scrub_fixed_tag : s2_line_addr[LINE_ADDR_TAG_LSB +: TAG_WIDTH];

    // ---- response packet built in S2: | rd_wr | size | master_id | idx | data |. The data word: 1 for a failed SC, 0 for a store ack,
    //      else the loaded bytes (from the victim-cache line or the cache line). ----
    // cache_v2_bank_pipe: an AMO answers its OLD value (hit_load_data) as load data (rd_wr = 0 in the answer); a non-cacheable AMO
    // (not supported: the PMA check should fault it) answers 0 and changes nothing.
    wire [WRITE_DATA_WIDTH-1:0] s2_rsp_data;                        // the data word of the answer, 64 bits
    assign s2_rsp_data = rsp_sc_fail ? SC_FAIL_DATA_WORD :
                      rsp_zero   ? {WRITE_DATA_WIDTH{1'b0}} :
                      (s2_store && !s2_is_amo) ? {WRITE_DATA_WIDTH{1'b0}} :
                      (rsp_from_vc ? vc_load_data : hit_load_data);
    assign s2_rsp_packet = {s2_port, (s2_req[REQ_IS_WRITE_BIT] && !s2_is_amo), s2_access_size, s2_master_id, s2_rob_idx, s2_rsp_data};

    // ---- cache_v5 C-20: the whole line a vector load answers with: the hit way's line (s2_used_way_line, the 4:1 way select already
    //      used for victims and snoops) or the victim-cache line. It leaves the bank beside s2_rsp_packet (lsu_response_line_data)
    //      and is kept only by the VPU port's response merger. A vector store answers a plain write acknowledge. ----
    assign s2_line_answer    = rsp_from_vc ? vc_hit_line_data : s2_used_way_line;
    // a vector store answers only after its line was written (hit in E / M, s2_line_wr): then its data place is free again
    assign vector_release_valid = s2_cpu && s2_rsp_valid && s2_whole_line_access && s2_store;
    assign vector_release_slot  = s2_req[REQ_DATA_LSB +: VECTOR_SLOT_IDX_WIDTH];

    // ---- completion of the CPU request in S2: answered, or handed to an MSHR / NC entry. A pass that ends in "wait and retry" changes
    //      no reservation or lock. These events go to the reservation unit. A prefetch op never completes anything here. ----
    wire s2_cpu_done;                                            // the tracked CPU request completes in S2
    assign s2_cpu_done = s2_cpu && (s2_rsp_valid || (s2_action_valid && s2_action_code == ACTION_OWNED));
    assign s2_lr_completed   = s2_cpu_done && s2_cacheable && s2_is_lr;
    assign s2_sc_completed   = s2_cpu_done && s2_is_sc;            // an SC completed (cacheable or not: a non-cacheable SC also ends the LR/SC pair)
    // A2: tell the top that an LR or SC finished here, so the other banks drop their reservation (one reservation per hart).
    assign reservation_event_pulse = s2_lr_completed || s2_sc_completed;
    assign s2_write_completed   = s2_cpu_done && s2_cacheable && s2_store && !s2_is_sc;
    // cache_v2_bank_pipe: the AMO is one request computed in the cache; there is no AMO lock any more (no lock set or released).
    // An AMO is store class (rd_wr = 1), so its completion is an s2_write_completed for the reservation unit (a write to the line).
    assign s2_amo_read_completed = 1'b0;
    assign s2_amo_write_completed = 1'b0;

    // ======================================================================
    // AMO: S2 computes, S3 writes
    // ======================================================================
    // ---- An AMO hit (line E or M) reads its line at the grant like every request; S1 cuts the old word (s2_load_words) and makes the line
    //      M; S2 answers the OLD value and the AMO unit computes the new one; S3 merges the new value into the old line and writes the
    //      whole line on the write port. No lock: same-set requests are ordered by the tracker (an AMO is store class) and a fresh
    //      request that read the line before the S3 write is cancelled in R (amo_write_hit / last_write_hit). A CE in the hit way takes the scrub
    //      path instead (no AMO write, the AMO re-issues). ----
    wire [WRITE_DATA_WIDTH-1:0] amo_new_word;                  // new = f(old, operand), aligned to bit 0, 64 bits
    // TIMING OPT (S2-I1): the way select moves from IN FRONT OF the AMO unit to BEHIND it.
    // Measured before (post-synthesis, ASAP7, 200 ps clock): s2_write_way[1] -> buffer tree 169 ps -> hit_load_data way AND-OR
    // (AO21 + OA21, 39 ps) -> l1d_amo_alu (adder / compare / op select, 294 ps) -> s3_amo_new_word D at 502.5 ps (slack -322.9).
    // The AMO unit's inputs other than the old word (op, size, operand) are early S2 registers, and the old word of every
    // way is already cut per way in S1 (s2_load_words, 64 bits per way). So the AMO arithmetic runs once per way on
    // f(word of way w, operand) straight from the S2 registers, in parallel with the s2_write_way buffer tree, and the one-hot
    // hit way picks the result. Measured after: 369.8 ps (kept).
    // Same function: old amo_new_word = f(hit_load_data) with hit_load_data = word of way s2_write_way (0 for a code >= WAYS);
    // new amo_new_word = f(word of the selected way), or f(0, operand) for a code >= WAYS (the extra unit below, only when
    // WAYS is not a power of 2; none at WAYS = 4).
    //
    // TIMING OPT (S2-I3): the AMO arithmetic is written INLINE per way (no l1d_amo_alu instance at WAYS = 4) and every
    // late signal enters exactly ONE AND level before the final OR.
    // Measured before (S2-I1, post-synthesis): 369.8 ps, path s2_req[43] (operand) -> INV (fan-out 10, 28 ps) -> HAxp5
    // (32 ps: Yosys extract_fa paired the compare leaf ~old | operand with the old ^ operand of the ADD / XOR arms) ->
    // compare tree (AND4 ... AO221, 7 cells) -> lt at 249 ps -> fan-out buffers 39 ps -> ALU output AND-OR (AO21) -> OR4
    // -> way AND-OR (AO32) -> s3_amo_new_word D at 350.6 ps (+ setup and uncertainty = 369.8 ps).
    // Changes (all combined, one cycle, no new flop):
    //   (1) no 2-input XOR on (old bit, operand bit) is left anywhere: old ^ operand is formed from the QUALIFIED inputs
    //       ((q & old) ^ (q & operand), q = way hit & (ADD or XOR)), so extract_fa finds no half adder to share with the
    //       compare leaves and the Kogge-Stone leaves (old & operand, old | operand); the compare leaves are single gates
    //       ~old & operand and ~old | operand (the inversion on the per-way old word only, the operand pin in true
    //       polarity, its ideal pin drive feeds all four ways). Expected gain: the INV + HA head (60 ps) becomes about
    //       20 to 25 ps, about 35 ps.
    //   (2) ONE compare per way instead of two (signed and unsigned): the sign flip (signed MIN / MAX) and the access
    //       width (is64) are folded into early terms around two 31-bit balanced trees (bits 62:32 and 30:0, 5 levels each,
    //       the same depth as the iteration-6 32-bit trees), so the compare result is one AO221 after the trees:
    //         64-bit: lt = g63' | p63' & G[62:32] | p63' & P[62:32] & (g31 | p31 & G[30:0])
    //         32-bit: lt = g31' | p31' & G[30:0]
    //       (g / p primed = bit 63 or 31 with the sign flip for MIN / MAX: g = old & ~operand, p = old | ~operand).
    //       lt is only read by the MIN / MAX / MINU / MAXU arms, so a signed compare for MIN / MAX and an unsigned one for
    //       MINU / MAXU gives the same result bit for bit; for every other code the arms are zero.
    //       Each bit now has 2 compare AND terms per way (lt & pick, ~lt & pick) instead of 4 (lt_s and lt_u).
    //   (3) the ADD sum as (sum for carry 0) & ~carry | (sum for carry 1) & carry, with the hit way's carry picked first
    //       (the carry tree is about 100 ps earlier than the compare): one AO22 per bit on the late carry, not XOR then AND.
    //   (4) all arms are pre-qualified with the early one-hot hit way and op decode (way_min, way_max, way_and, way_or,
    //       way_logic): per bit the final logic is 8 compare terms + 2 ADD terms + 1 early term, one AND level (AO22 /
    //       AO222) and one OR level (OR4), instead of AO21 -> OR4 -> AO32 (3 levels, 62 ps). Expected gain 10 to 20 ps.
    // Expected after: lt about 210 ps, buffers about 39 ps, final 2 levels about 45 ps -> about 295 ps at the D pin,
    // about 315 to 335 ps with setup and uncertainty (estimate, not measured; ABC may restructure).
    // Same function: per way w the arms are those of l1d_amo_alu (iteration 6) ANDed with (s2_write_way == w); exactly one way
    // is selected at WAYS = 4, so the OR over the ways is the old AND-OR of the per-way results. SWAP / any other code
    // gives the operand for every way and for the no-way case alike, so its arm needs no way qualifier.
    // Written for WRITE_DATA_WIDTH = 64 (bit numbers 63 / 62:32 / 31 / 30:0 and 6 carry stages), like l1d_amo_alu.
    // TIMING OPT (S2-I4): Ling pseudo carries (one leaf level less) for the ADD and the compare, the hit way folded into
    // the last carry stage, the ADD sum chosen by the pseudo carry between two early arms, fewer operand pin loads.
    // Measured before (S2-I3, post-synthesis): 329.5 ps. Worst path s2_req[2] (operand bit 2) -> BUFx2 + BUFx3 (operand
    // fan-out, 39 ps) -> AO21, AO221, MAJx2, OA221, OA31, AO21, AO221 (the Kogge-Stone carry, 7 cells, 162 ps; the MAJ is
    // Yosys / ABC seeing g | p & g' with g = old & operand, p = old | operand as a full-adder carry) -> AND2, AND3, OR5
    // (the hit way's carry pick and the ADD qualifier, 62 ps) -> XOR2 (ABC merges ~c & x | c & ~x into c ^ x, because
    // amo_add_hit_way equals amo_is_add at WAYS = 4) -> AO221 -> s3_amo_new_word[53] D at 304.2 ps. Second family (-121 ps):
    // s2_load_words (old word) -> BUF + INV -> compare tree (9 cells) -> lt at 237 ps -> BUFx6f -> AO221 -> OR4 -> s3_amo_new_word.
    // Changes (all combined, one cycle, no new flop):
    //   (1) Ling pseudo carry instead of the carry, for the ADD and for the compare. With OR-propagate t = a | b and
    //       g = a & b (g implies t) the carry out of bits i..0 is C(i) = t(i) & H(i), where H(i) is the prefix of the pairs
    //       (g(i), t(i-1)): the propagate of every bit is SHIFTED by one. The first stage then simplifies:
    //         H over bits (i, i-1) = g(i) | t(i-1) & g(i-1) = g(i) | g(i-1)     (one AO22 straight from the pins)
    //         propagate over (i, i-1) = t(i-1) & t(i-2)                          (one OA22 straight from the pins)
    //       instead of g(i) | p(i) & g(i-1) = MAJ(a(i), b(i), g(i-1)) behind g(i-1) = a & b (2 cells). One cell less on the
    //       whole tree, and no 3-input cut is a full-adder carry any more (no MAJ chain).
    //       ADD: 5 stages (2, 4, 8, 16, 32 bits) per way, the 6th (64 bits) folded with the way (2). The sum needs no
    //       AND with t(i-1) behind the tree: sum(i) = x(i) ^ (t(i-1) & H(i-1)) = H(i-1) ? (x(i) ^ t(i-1)) : x(i), and both
    //       arms are early (x = old ^ operand), so the late H(i-1) meets one AO22-type level.
    //       Compare: the two 31-bit trees (bits 62:32, 30:0) are Ling trees of 16 pair leaves (4 levels behind the pair
    //       leaf instead of 5 behind the bit leaf); the t of bit 63 (or 31) that C = t & H needs is early and goes into
    //       the early factors:
    //         64-bit: lt = g63' | (t63' & t62) & U | t63' & P[62:32] & g31 | (t63' & P[62:30]) & L
    //         32-bit: lt = g31' | (t31' & t30) & L
    //       (U = H over bits 62:32, L = H over bits 30:0, primed = with the sign flip of MIN / MAX, P = AND of the t).
    //   (2) the hit way is folded into the last ADD stage: per way onehot & X32 | onehot & Y32 & X32(-32) (AO32 type),
    //       and the OR over the ways, instead of the 6th stage AO21 then AND2 / AND3 / OR5. About 2 cells less.
    //   (3) the ADD sum: carry 1 arm = way-qualified x ^ (t << 1), carry 0 arm = way-qualified x, both early; the last
    //       level is the pseudo carry choosing between them (pc & arm1 | ~pc & arm0) inside the final AND-OR.
    //   (4) operand pin loads (fan-out) cut from about 29 to about 20 per bit: old ^ operand is formed per way from
    //       (op & old) ^ (op & operand) with ONE shared op & operand net (amo_add_xor_operand) instead of four way-qualified
    //       copies (the way is applied after the XOR, still no XOR on a raw pin pair); the MIN / MAX arms use two shared
    //       nets op & operand (amo_min_operand, amo_max_operand) instead of eight way-qualified ones; the AND / OR arms
    //       reuse the ADD leaves old & operand and old | operand.
    // Expected after (estimate, not measured; ABC may restructure): ADD about 39 + 20 + 4 x 22 + 2 x 23 + 22 + 22 =
    // about 237 ps at the D pin (about 260 to 280 ps with setup and uncertainty); compare one leaf level less (about
    // 22 ps) and the operand side unchanged, about 295 to 300 ps: the compare (s2_load_words -> lt -> s3_amo_new_word) is the next
    // family. Still over the 200 ps goal: a known gap (GR-1), about 95 to 100 ps.
    // Same function: (1) H is an exact rewrite of the carry (C = t & H because g implies t); (2), (3), (4) only move the
    // way and op qualifiers: exactly one way is selected at WAYS = 4 and every per-way arm is zero for the other ways;
    // for a code >= WAYS (WAYS not a power of 2) every per-way arm is zero and amo_new_no_way gives f(0, operand), as
    // before. The upper bits of a 32-bit ADD / AND / OR / XOR / SWAP and the MIN / MAX pick of whole 64-bit words are
    // those of l1d_amo_alu (iteration 6), bit for bit.
    // ---- early decodes (S2 register bits only) ----
    wire [AMO_OPERATION_WIDTH-1:0] amo_operation_code;                        // the AMO operation, AMO_OPERATION_WIDTH = 4 bits
    wire               amo_size_is64;                      // a 64-bit access (size 3); else the compare uses 32 bits
    wire               amo_is_add;                         // AMO_ADD
    wire               amo_is_xor;                         // AMO_XOR
    wire               amo_is_and;                         // AMO_AND
    wire               amo_is_or;                          // AMO_OR
    wire               amo_is_min_any;                     // AMO_MIN or AMO_MIN_UNSIGNED: new = the smaller value
    wire               amo_is_max_any;                     // AMO_MAX or AMO_MAX_UNSIGNED: new = the larger value
    wire               amo_compare_signed;                      // AMO_MIN or AMO_MAX: the compare is signed
    wire               amo_is_swap_or_other;                  // AMO_SWAP and every code that is none of the 8 others: new = operand
    wire               amo_is_add_or_xor;                       // TIMING OPT (S2-I4): AMO_ADD or AMO_XOR (both need old ^ operand)
    wire [WRITE_DATA_WIDTH-1:0] amo_add_xor_operand;        // TIMING OPT (S2-I4): operand if ADD or XOR, else 0; shared by the ways, 64 bits
    wire [WRITE_DATA_WIDTH-1:0] amo_min_operand;          // TIMING OPT (S2-I4): operand if MIN or MINU, else 0; shared by the ways, 64 bits
    wire [WRITE_DATA_WIDTH-1:0] amo_max_operand;          // TIMING OPT (S2-I4): operand if MAX or MAXU, else 0; shared by the ways, 64 bits
    assign amo_operation_code       = s2_req[REQ_AMO_OPERATION_LSB +: AMO_OPERATION_WIDTH];                           // AMO_OPERATION_WIDTH = 4 bits
    assign amo_size_is64     = (s2_access_size == 2'd3);
    assign amo_is_add        = (amo_operation_code == AMO_ADD);
    assign amo_is_xor        = (amo_operation_code == AMO_XOR);
    assign amo_is_and        = (amo_operation_code == AMO_AND);
    assign amo_is_or         = (amo_operation_code == AMO_OR);
    assign amo_is_min_any    = (amo_operation_code == AMO_MIN) | (amo_operation_code == AMO_MIN_UNSIGNED);
    assign amo_is_max_any    = (amo_operation_code == AMO_MAX) | (amo_operation_code == AMO_MAX_UNSIGNED);
    assign amo_compare_signed     = (amo_operation_code == AMO_MIN) | (amo_operation_code == AMO_MAX);
    assign amo_is_swap_or_other = ~(amo_is_add | amo_is_xor | amo_is_and | amo_is_or | amo_is_min_any | amo_is_max_any);
    assign amo_is_add_or_xor      = amo_is_add | amo_is_xor;
    assign amo_add_xor_operand = {WRITE_DATA_WIDTH{amo_is_add_or_xor}}   & s2_store_data;                // 64 bits
    assign amo_min_operand   = {WRITE_DATA_WIDTH{amo_is_min_any}} & s2_store_data;                // 64 bits
    assign amo_max_operand   = {WRITE_DATA_WIDTH{amo_is_max_any}} & s2_store_data;                // 64 bits
    // ---- per way: compare, pseudo-carry tree and the pre-qualified arms ----
    wire [WAYS*WRITE_DATA_WIDTH-1:0] amo_new_way;         // way w: its compare and AND / OR arms, already qualified by way and op, at [w*64 +: 64], 256 bits
    wire [WAYS*WRITE_DATA_WIDTH-1:0] amo_xor_way;         // way w: (old ^ operand) qualified by way & (ADD or XOR), 256 bits
    wire [WAYS*WRITE_DATA_WIDTH-1:0] amo_sum_if_carry_way; // TIMING OPT (S2-I4): way w: the ADD sum bit if the carry into it is 1, (old ^ operand) ^ (t << 1), qualified by the way (by ADD in the final), 256 bits
    wire [WAYS*WRITE_DATA_WIDTH-1:0] amo_carry_way;       // way w: the Ling pseudo carry of the bits below every bit (H(i-1)), qualified by the way, 256 bits
    wire [WRITE_DATA_WIDTH-1:0]      amo_new_no_way;      // f(0, operand): the result when s2_write_way names no way, 64 bits
    wire                             hit_way_none;        // s2_write_way names no way (a code >= WAYS; constant 0 at WAYS = 4)
    generate
        genvar amo_way_idx;                               // loop variable: way
        for (amo_way_idx = 0; amo_way_idx < WAYS; amo_way_idx = amo_way_idx + 1) begin : g_amo_way
            wire [WRITE_DATA_WIDTH-1:0] old_word;         // the registered old word of this way (no way select in front), 64 bits
            wire way_and;                                 // this way hits and the op is AND
            wire way_or;                                  // this way hits and the op is OR
            wire way_min;                                 // this way hits and the op is MIN or MINU
            wire way_max;                                 // this way hits and the op is MAX or MAXU
            assign old_word  = s2_load_words[amo_way_idx*WRITE_DATA_WIDTH +: WRITE_DATA_WIDTH];   // 64 bits
            assign way_and   = hit_way_onehot[amo_way_idx] & amo_is_and;
            assign way_or    = hit_way_onehot[amo_way_idx] & amo_is_or;
            assign way_min   = hit_way_onehot[amo_way_idx] & amo_is_min_any;
            assign way_max   = hit_way_onehot[amo_way_idx] & amo_is_max_any;
            // ---- compare old < operand: carry of operand + ~old, unsigned leaves g = ~old & operand, p = ~old | operand ----
            wire [WRITE_DATA_WIDTH-1:0] compare_generate;          // per bit: old 0, operand 1 (this bit decides "less"), 64 bits
            wire [WRITE_DATA_WIDTH-1:0] compare_propagate;         // per bit: old 0 or operand 1 (a lower decision passes), 64 bits
            wire compare_generate_top;                             // bit 63 leaf g with the sign flip of MIN / MAX (old 1, operand 0)
            wire compare_propagate_top;                            // bit 63 leaf p with the sign flip of MIN / MAX
            wire compare_generate_half;                            // bit 31 leaf g with the sign flip (the sign bit of a 32-bit access)
            wire compare_propagate_half;                           // bit 31 leaf p with the sign flip
            wire compare_upper_generate;                           // TIMING OPT (S2-I4): Ling U = H over bits 62:32 (pair leaves g(i) | g(i-1), 4 levels)
            wire compare_upper_propagate;                          // P[62:32]: bits 62:32 are all "pass"
            wire compare_lower_generate;                           // TIMING OPT (S2-I4): Ling L = H over bits 30:0 (pair leaves g(i) | g(i-1), 4 levels)
            wire compare_early_generate;                           // the early terms of lt that need no tree output
            wire compare_early_upper;                         // the early factor of U in lt
            wire compare_early_lower;                         // the early factor of L in lt
            wire old_less;                                // old < operand (signed for MIN / MAX, unsigned else; 32 or 64 bits)
            assign compare_generate         = ~old_word & s2_store_data;                                   // 64 bits
            assign compare_propagate        = ~old_word | s2_store_data;                                   // 64 bits
            assign compare_generate_top     = (amo_compare_signed & old_word[63] & ~s2_store_data[63]) | (~amo_compare_signed & compare_generate[63]);
            assign compare_propagate_top    = (amo_compare_signed & (old_word[63] | ~s2_store_data[63])) | (~amo_compare_signed & compare_propagate[63]);
            assign compare_generate_half    = (amo_compare_signed & old_word[31] & ~s2_store_data[31]) | (~amo_compare_signed & compare_generate[31]);
            assign compare_propagate_half   = (amo_compare_signed & (old_word[31] | ~s2_store_data[31])) | (~amo_compare_signed & compare_propagate[31]);
            // Ling trees: H[hi:lo] = H[hi:mid] | (t(hi-1) & ... & t(mid-1)) & H[mid-1:lo], pair leaf H[i:i-1] = g(i) | g(i-1)
            assign compare_upper_generate   = ((((compare_generate[62] | compare_propagate[61] & (compare_generate[61] | compare_generate[60])) | &compare_propagate[61:59] & ((compare_generate[59] | compare_generate[58]) | &compare_propagate[58:57] & (compare_generate[57] | compare_generate[56]))) | &compare_propagate[61:55] & (((compare_generate[55] | compare_generate[54]) | &compare_propagate[54:53] & (compare_generate[53] | compare_generate[52])) | &compare_propagate[54:51] & ((compare_generate[51] | compare_generate[50]) | &compare_propagate[50:49] & (compare_generate[49] | compare_generate[48])))) | &compare_propagate[61:47] & ((((compare_generate[47] | compare_generate[46]) | &compare_propagate[46:45] & (compare_generate[45] | compare_generate[44])) | &compare_propagate[46:43] & ((compare_generate[43] | compare_generate[42]) | &compare_propagate[42:41] & (compare_generate[41] | compare_generate[40]))) | &compare_propagate[46:39] & (((compare_generate[39] | compare_generate[38]) | &compare_propagate[38:37] & (compare_generate[37] | compare_generate[36])) | &compare_propagate[38:35] & ((compare_generate[35] | compare_generate[34]) | &compare_propagate[34:33] & (compare_generate[33] | compare_generate[32])))));
            assign compare_upper_propagate  = &compare_propagate[62:32];
            assign compare_lower_generate   = ((((compare_generate[30] | compare_propagate[29] & (compare_generate[29] | compare_generate[28])) | &compare_propagate[29:27] & ((compare_generate[27] | compare_generate[26]) | &compare_propagate[26:25] & (compare_generate[25] | compare_generate[24]))) | &compare_propagate[29:23] & (((compare_generate[23] | compare_generate[22]) | &compare_propagate[22:21] & (compare_generate[21] | compare_generate[20])) | &compare_propagate[22:19] & ((compare_generate[19] | compare_generate[18]) | &compare_propagate[18:17] & (compare_generate[17] | compare_generate[16])))) | &compare_propagate[29:15] & ((((compare_generate[15] | compare_generate[14]) | &compare_propagate[14:13] & (compare_generate[13] | compare_generate[12])) | &compare_propagate[14:11] & ((compare_generate[11] | compare_generate[10]) | &compare_propagate[10:9] & (compare_generate[9] | compare_generate[8]))) | &compare_propagate[14:7] & (((compare_generate[7] | compare_generate[6]) | &compare_propagate[6:5] & (compare_generate[5] | compare_generate[4])) | &compare_propagate[6:3] & ((compare_generate[3] | compare_generate[2]) | &compare_propagate[2:1] & (compare_generate[1] | compare_generate[0])))));
            // 64-bit: lt = g63' | (t63' & t62) & U | t63' & P[62:32] & g31 | (t63' & P[62:30]) & L (bits 62:0 unflipped)
            // 32-bit: lt = g31' | (t31' & t30) & L (bit 31 flipped for a signed compare)
            assign compare_early_generate   = (amo_size_is64 & compare_generate_top) | (amo_size_is64 & compare_propagate_top & compare_upper_propagate & compare_generate[31]) |
                                     (~amo_size_is64 & compare_generate_half);
            assign compare_early_upper = amo_size_is64 & compare_propagate_top & compare_propagate[62];
            assign compare_early_lower = (amo_size_is64 & compare_propagate_top & (&compare_propagate[62:30])) | (~amo_size_is64 & compare_propagate_half & compare_propagate[30]);
            assign old_less        = compare_early_generate | (compare_early_upper & compare_upper_generate) | (compare_early_lower & compare_lower_generate);
            // ---- old + operand: Ling pseudo-carry tree (Kogge-Stone form), OR-propagate, from the pins ----
            // TIMING OPT (S2-I4): span N gen = H over the N bits ending at bit i, span N prop = t(i-1) & ... & t(i-N)
            wire [WRITE_DATA_WIDTH-1:0] add_bit_generate;      // per bit: old & operand (also the AND arm), 64 bits
            wire [WRITE_DATA_WIDTH-1:0] add_bit_propagate;     // per bit: old | operand (also the OR arm), 64 bits
            wire [WRITE_DATA_WIDTH-1:0] add_span2_generate;    // pseudo carry of the 2 bits ending at bit i: g(i) | g(i-1), 64 bits
            wire [WRITE_DATA_WIDTH-1:0] add_span2_propagate;   // t(i-1) & t(i-2), 64 bits
            wire [WRITE_DATA_WIDTH-1:0] add_span4_generate;    // ... 4 bits, 64 bits
            wire [WRITE_DATA_WIDTH-1:0] add_span4_propagate;   // ... 4 bits, 64 bits
            wire [WRITE_DATA_WIDTH-1:0] add_span8_generate;    // ... 8 bits, 64 bits
            wire [WRITE_DATA_WIDTH-1:0] add_span8_propagate;   // ... 8 bits, 64 bits
            wire [WRITE_DATA_WIDTH-1:0] add_span16_generate;   // ... 16 bits, 64 bits
            wire [WRITE_DATA_WIDTH-1:0] add_span16_propagate;  // ... 16 bits, 64 bits
            wire [WRITE_DATA_WIDTH-1:0] add_span32_generate;   // ... 32 bits, 64 bits
            wire [WRITE_DATA_WIDTH-1:0] add_span32_propagate;  // ... 32 bits, 64 bits
            wire [WRITE_DATA_WIDTH-1:0] old_xor_operand;  // TIMING OPT (S2-I4): old ^ operand if ADD or XOR, else 0, 64 bits
            assign add_bit_generate     = old_word & s2_store_data;                                    // 64 bits
            assign add_bit_propagate    = old_word | s2_store_data;                                    // 64 bits
            assign add_span2_generate   = add_bit_generate     | (add_bit_generate      << 1);              // g(i) | t(i-1) & g(i-1) = g(i) | g(i-1)
            assign add_span2_propagate  = (add_bit_propagate   << 1) & (add_bit_propagate << 2);
            assign add_span4_generate   = add_span2_generate   | (add_span2_propagate   & (add_span2_generate   << 2));
            assign add_span4_propagate  = add_span2_propagate  & (add_span2_propagate   << 2);
            assign add_span8_generate   = add_span4_generate   | (add_span4_propagate   & (add_span4_generate   << 4));
            assign add_span8_propagate  = add_span4_propagate  & (add_span4_propagate   << 4);
            assign add_span16_generate  = add_span8_generate   | (add_span8_propagate   & (add_span8_generate   << 8));
            assign add_span16_propagate = add_span8_propagate  & (add_span8_propagate   << 8);
            assign add_span32_generate  = add_span16_generate  | (add_span16_propagate  & (add_span16_generate  << 16));
            assign add_span32_propagate = add_span16_propagate & (add_span16_propagate  << 16);
            // old ^ operand from op-qualified inputs (no XOR on the raw pin pair; one shared operand net, see (4))
            assign old_xor_operand = ({WRITE_DATA_WIDTH{amo_is_add_or_xor}} & old_word) ^ amo_add_xor_operand;    // 64 bits
            // ---- outputs of the way (all qualified by this way) ----
            // compare and AND / OR arms, pre-qualified (old_less is the only late signal: one AND level per bit)
            assign amo_new_way[amo_way_idx*WRITE_DATA_WIDTH +: WRITE_DATA_WIDTH] =                                   // 64 bits
                       ({WRITE_DATA_WIDTH{ old_less}} & (({WRITE_DATA_WIDTH{way_min}} & old_word) | ({WRITE_DATA_WIDTH{hit_way_onehot[amo_way_idx]}} & amo_max_operand)))
                     | ({WRITE_DATA_WIDTH{~old_less}} & (({WRITE_DATA_WIDTH{way_max}} & old_word) | ({WRITE_DATA_WIDTH{hit_way_onehot[amo_way_idx]}} & amo_min_operand)))
                     | ({WRITE_DATA_WIDTH{way_and}} & add_bit_generate)
                     | ({WRITE_DATA_WIDTH{way_or}}  & add_bit_propagate);
            assign amo_xor_way[amo_way_idx*WRITE_DATA_WIDTH +: WRITE_DATA_WIDTH] =                                   // 64 bits
                       {WRITE_DATA_WIDTH{hit_way_onehot[amo_way_idx]}} & old_xor_operand;
            assign amo_sum_if_carry_way[amo_way_idx*WRITE_DATA_WIDTH +: WRITE_DATA_WIDTH] =                          // 64 bits
                       {WRITE_DATA_WIDTH{hit_way_onehot[amo_way_idx]}} & (old_xor_operand ^ (add_bit_propagate << 1));
            // the 6th (64-bit) stage with the way folded in: H(i-1) = X32(i-1) | Y32(i-1) & X32(i-33), each term AND the way
            assign amo_carry_way[amo_way_idx*WRITE_DATA_WIDTH +: WRITE_DATA_WIDTH] =                                 // 64 bits
                       ({WRITE_DATA_WIDTH{hit_way_onehot[amo_way_idx]}} & (add_span32_generate << 1))
                     | ({WRITE_DATA_WIDTH{hit_way_onehot[amo_way_idx]}} & (add_span32_propagate << 1) & (add_span32_generate << 33));
        end
        if (WAYS < (1 << WAY_WIDTH)) begin : g_amo_no_way
            // WAYS not a power of 2: a code >= WAYS selects no word, the old unit then saw old value 0
            l1d_amo_alu #(.DATA_WIDTH(WRITE_DATA_WIDTH), .ACCESS_SIZE_WIDTH(ACCESS_SIZE_WIDTH)) u_amo_no_way_alu (
                .amo_operation      (s2_req[REQ_AMO_OPERATION_LSB +: AMO_OPERATION_WIDTH]),                                    // AMO_OPERATION_WIDTH = 4 bits
                .access_size (s2_access_size),                                                             // ACCESS_SIZE_WIDTH = 2 bits
                .old_value   ({WRITE_DATA_WIDTH{1'b0}}),                                            // 64 bits
                .operand     (s2_store_data),                                                            // 64 bits
                .new_value   (amo_new_no_way)                                                       // 64 bits
            );
            assign hit_way_none = ~|hit_way_onehot;
        end else begin : g_amo_all_ways
            // WAYS a power of 2 (the default 4): every code names a way
            assign amo_new_no_way = {WRITE_DATA_WIDTH{1'b0}};
            assign hit_way_none   = 1'b0;
        end
    endgenerate
    // ---- the OR over the ways (every term is already qualified by its way) ----
    reg  [WRITE_DATA_WIDTH-1:0] amo_new_hit_way;          // OR of the ways' compare / AND / OR arms (and f(0, operand) for no way), 64 bits
    reg  [WRITE_DATA_WIDTH-1:0] amo_xor_hit_way;          // old ^ operand of the hit way (zero unless ADD or XOR), 64 bits
    reg  [WRITE_DATA_WIDTH-1:0] amo_sum_if_carry_hit_way; // TIMING OPT (S2-I4): the hit way's ADD sum if the carry into the bit is 1, 64 bits
    reg  [WRITE_DATA_WIDTH-1:0] amo_carry_hit_way;        // TIMING OPT (S2-I4): the hit way's Ling pseudo carry H(i-1) of every bit, 64 bits
    integer amo_or_way_idx;                                  // loop variable: way
    always @* begin
        amo_new_hit_way          = {WRITE_DATA_WIDTH{hit_way_none}} & amo_new_no_way;
        amo_xor_hit_way          = {WRITE_DATA_WIDTH{1'b0}};
        amo_sum_if_carry_hit_way = {WRITE_DATA_WIDTH{1'b0}};
        amo_carry_hit_way        = {WRITE_DATA_WIDTH{1'b0}};
        for (amo_or_way_idx = 0; amo_or_way_idx < WAYS; amo_or_way_idx = amo_or_way_idx + 1) begin
            amo_new_hit_way          = amo_new_hit_way          | amo_new_way[amo_or_way_idx*WRITE_DATA_WIDTH +: WRITE_DATA_WIDTH];
            amo_xor_hit_way          = amo_xor_hit_way          | amo_xor_way[amo_or_way_idx*WRITE_DATA_WIDTH +: WRITE_DATA_WIDTH];
            amo_sum_if_carry_hit_way = amo_sum_if_carry_hit_way | amo_sum_if_carry_way[amo_or_way_idx*WRITE_DATA_WIDTH +: WRITE_DATA_WIDTH];
            amo_carry_hit_way        = amo_carry_hit_way        | amo_carry_way[amo_or_way_idx*WRITE_DATA_WIDTH +: WRITE_DATA_WIDTH];
        end
    end
    // final: early arms (XOR, SWAP / other), the ADD sum as pc ? arm1 : arm0 on the late pseudo carry pc (sum(i) =
    // x(i) ^ (t(i-1) & H(i-1)) = H(i-1) ? x(i) ^ t(i-1) : x(i)), the ways' compare / AND / OR arms
    assign amo_new_word = ({WRITE_DATA_WIDTH{amo_is_xor}}        & amo_xor_hit_way)                            // XOR
                   | ({WRITE_DATA_WIDTH{amo_is_swap_or_other}} & s2_store_data)                                   // SWAP and other codes
                   | (~amo_carry_hit_way & ({WRITE_DATA_WIDTH{amo_is_add}} & amo_xor_hit_way))            // ADD, carry 0
                   | ( amo_carry_hit_way & ({WRITE_DATA_WIDTH{amo_is_add}} & amo_sum_if_carry_hit_way))   // ADD, carry 1
                   | amo_new_hit_way;                                                                     // MIN / MAX / AND / OR

    always @(posedge clk) begin : s2_to_s3_proc
        if (rst) s3_amo_valid <= 1'b0;
        else     s3_amo_valid <= s2_live_copy[GRANULES + 1] && s2_hit && s2_is_amo && !ecc_data_scrub;   // served AMO hit (not cancelled, not an upgrade, not scrubbed); CB-4c: copy 9 of s2_live
        s3_line_addr <= s2_line_addr;
        s3_way  <= s2_way;
        s3_old_line  <= s2_used_way_line;                                // the hit way's line, read at the AMO's grant
        s3_amo_byte_en   <= s2_store_byte_en;                              // the AMO word's bytes (offset, size)
        s3_amo_byte_offset  <= s2_byte_offset;
        s3_amo_new_word  <= amo_new_word;
    end // always s2_to_s3_proc

    // ======================================================================
    // Training record, eviction event, prefetch feedback, ECC pulses (registered: one flop stage before the top-level wires)
    // ======================================================================
    // the record goes once per request: the first S2 pass that is not a ghost and not tag-blocked (a tag-blocked pass has no
    // reliable hit / miss); the tracker remembers it (s2_train_sent -> trained bit)
    wire train_now;                                              // the record of the entry in S2 goes now
    wire evict_now;                                              // a line leaves the array now
    wire [LINE_ADDR_WIDTH-1:0] evict_line_addr_now;                       // its line address, 58 bits
    // TIMING OPT (CB-4c): copy GRANULES + 1 (9) of s2_live (= s2_live in every cycle). Example: the first live pass
    // of a load, not tag-blocked, not trained yet: copy 9 = 1 -> train_now = 1 (as before); a ghost: 0.
    assign train_now      = s2_live_copy[GRANULES + 1] && !s2_tag_blocked && !s2_seat_trained;
    assign s2_train_sent  = train_now;
    assign evict_now      = (s2_refill_install && s2_victim_valid) || (s2_snp && s2_snp_hit && s2_snp_inv) || (s2_maintenance_valid && !s2_token_held && s2_victim_valid);
    assign evict_line_addr_now = s2_snp ? s2_line_addr : s2_victim_line_addr;
    always @(posedge clk) begin : records_proc
        if (rst) begin
            train_valid       <= 1'b0;
            evict_valid       <= 1'b0;
            pf_feedback_valid       <= 1'b0;
            ecc_correctable   <= 1'b0;
            ecc_uncorrectable <= 1'b0;
        end else begin
            train_valid       <= train_now;
            evict_valid       <= evict_now;
            pf_feedback_valid       <= s2_lsu_pf;
            ecc_correctable   <= ecc_data_scrub || ecc_tag_scrub_wr;
            ecc_uncorrectable <= ecc_data_uncorrectable || ecc_tag_uncorrectable;
        end
        // the wide fields load every cycle (no enable on wide data); their valid bits qualify them
        train_port      <= s2_port;
        train_pc        <= s2_seat_pc;
        train_addr      <= s2_addr;
        train_triple_offset <= s2_triple_offset;   // 2g5-5: the stride prefetcher's 3 x offset add, one stage earlier (same value)
        train_is_store  <= s2_store;
        train_miss      <= !s2_hit;
        train_pf_hit    <= s2_pf_hit;
        train_no_train  <= s2_is_atomic || !s2_cacheable || (s2_master_id != MASTER_ID_LSU);
        evict_line_addr <= evict_line_addr_now;
        pf_feedback_line_addr <= s2_line_addr;
        pf_feedback_result    <= pf_result;
    end // always records_proc

    // ======================================================================
    // Stage 2 decision for a snoop
    // ======================================================================
    // ---- Stage 2 decisions for a snoop: answer now (snp_rsp_push), with present / dirty / data from the cache line or the victim cache,
    //      or wait (snp_act_*). ----
    reg  snp_rsp_push;                 // answer goes to the snoop response FIFO
    reg  snp_present;              // the cache held the line
    reg  snp_dirty;                // the answer carries a dirty line
    reg  snp_from_vc;              // the answer data comes from the victim cache

    always @* begin
        snp_rsp_push      = 1'b0;
        snp_present   = 1'b0;
        snp_dirty     = 1'b0;
        snp_from_vc   = 1'b0;
        vc_snp_hit        = 1'b0;
        snp_action_valid = 1'b0;
        snp_action_code  = SNP_ACTION_DONE;
        snp_action_wait_id    = {WAIT_ID_WIDTH{1'b0}};
        if (s2_snp) begin
            snp_action_valid = 1'b1;
            if (s2_snp_hit) begin
                snp_rsp_push    = 1'b1;                                // state changed in S1
                snp_present = 1'b1;
                snp_dirty   = s2_snp_hands_data;                             // M: line read in S1
            end else if (mshr_hit) begin
                if (mshr_hit_has_data) begin
                    snp_action_code = SNP_ACTION_WAIT_MSHR;                     // line about to be installed: wait
                    snp_action_wait_id   = mshr_hit_entry_id;
                end else begin
                    snp_rsp_push = 1'b1;                               // still on its way: not ours yet
                end
            end else if (vc_hit && vc_hit_slot_state == VC_SLOT_VALID) begin
                snp_rsp_push    = 1'b1;
                snp_present = 1'b1;
                snp_dirty   = vc_hit_dirty;
                snp_from_vc = 1'b1;
                vc_snp_hit      = 1'b1;                                // slot -> FREE, or shared + clean
            end else if (vc_hit && vc_hit_slot_state == VC_SLOT_WB_PEND) begin
                snp_action_code = SNP_ACTION_WAIT_VC;                           // wait for the B response
                snp_action_wait_id   = vc_hit_slot;
            end else if (vc_hit) begin
                snp_action_code = SNP_ACTION_WAIT_MSHR;                         // MOVING: cannot happen without an
                snp_action_wait_id   = mshr_hit_entry_id;                           // MSHR entry (caught above)
            end else begin
                snp_rsp_push = 1'b1;                                   // nowhere: not present
            end
        end
    end

    // the snoop answer packet = { present, dirty, line address, line data } (the line leaves raw, without ECC correction: O-5)
    assign snoop_response_valid  = snp_rsp_push;
    assign snoop_response_packet = {snp_present, snp_dirty, s2_line_addr, (snp_from_vc ? vc_hit_line_data : s2_used_way_line)};

    // ======================================================================
    // Victim-cache insert and release
    // ======================================================================
    // victim insert: a refill's victim (VALID) or a flush/clean line (WBPEND).  vc_release: a swap that installed into an empty way
    // leaves its MOVING slot without a victim, so the slot is released.
    assign vc_insert = (s2_refill_install && s2_victim_valid) || (s2_maintenance_valid && !s2_token_held && s2_victim_valid);
    // a swap that installed into an empty way leaves its MOVING slot empty
    assign vc_release = s2_refill_install && s2_refill_is_swap && !s2_victim_valid;

// ---- simulation-only trace (compiled only when L1D_DEBUG is defined): the S2 result of each operation ----

endmodule

`default_nettype wire
`endif // L1D_BANK_S2_V
