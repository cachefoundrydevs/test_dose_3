// ============================================================================
// l1d_bank_s1.v  -  bank stage S1: tag compare, MESI / PLRU update, victim choice, SC check, ECC syndromes, the S1 -> S2 registers
// ============================================================================
// IN SIMPLE WORDS
//   S1 looks at the registered tags of all 4 ways and decides "hit or miss, and in which way". In the same cycle it reads
//   and writes the line states (MESI), the PLRU bits and the "prefetched, not yet used" bits of the set (flip-flops,
//   l1d_meta_flops), chooses the victim way for a refill (never the AMO-locked line) and a victim-cache slot for it, checks an
//   SC against the reservation, makes the byte enables and shifted data of a store, and cuts the load word out of the line of
//   EVERY way (beside the compare, so Stage 2 only has to pick one). Everything it decided is registered into the s2_* registers.
//   cache_v6 ECC: beside the tag compare, 32 syndrome units (4 ways x 8 granules, l1d_ecc_syn) and 4 tag syndrome units check the
//   registered SRAM words. Their results go to S2 as flops: S2 answers only when the hit way is clean, else it writes the corrected
//   word and re-issues the request. A TAG error in any valid way of the set makes the hit / miss decision unreliable, so the CPU
//   request is BLOCKED in S1 (no state change, as a cancelled request) and S2 scrubs the tag.
//   cache_v6 prefetch: a prefetch (REQ_PF_BIT) runs like a load but changes no state and no PLRU; S2 gets its raw tag hit.
//
//   s1_coded_tags, s1_coded_lines (from l1d_bank_r) --> l1d_s1_lookup (hit, hit_way, victim, PLRU) --+--> s2_* registers (to S2)
//   l1d_meta_flops (states, PLRU, pf bits) <--> l1d_mesi_next (next state)                  |
//   per-way load word (l1d_resp_gen x 4), store byte enables, SC check, ECC syndromes --------+
//
// STAGE / CYCLE
//   Cycle c0+2 of a hit. Inputs: the S1 registers (from l1d_bank_r), the reservation / lock state, the MSHR entry being
//   installed and the free victim-cache slot. Outputs: the S2 registers, and three combinational signals used in this
//   same cycle by the MSHR (refill_held) and the reservation unit (reservation_clear_valid / reservation_clear_line).
//   Estimated depth (not measured): tag compare 50 bits + hit + MESI next + state write about 12 levels (unchanged from the
//   lean S0, plus 1 level for the tag-error gate); a 72-input syndrome XOR tree about 10 gate equivalents into flops (PLAN_v6 O-6).
//
// INSTANTIATED BY
//   l1d_bank, instance u_s1 (one per bank).
//
// PARAMETERS
//   `L1D_PARAMS   all cache parameters (l1d_defines.vh); used here: SETS (64), WAYS (4), LINE_BYTES (64), WRITE_DATA_WIDTH (64),
//                 ACCESS_SIZE_WIDTH (2), RESERVATION_CLEAR_ON_EVICT (1), HAS_ECC and the widths of l1d_fields.vh
//   BANK_ID       default 0: number of this bank (its bank bits in a victim's line address)
//
// PORTS (name, direction, width at the defaults, meaning)
//   clk, rst                     in   1      clock; synchronous reset, active high
//   s1_valid ... s1_snp_id, s1_kill in   regs   the S1 registers (from l1d_bank_r)
//   s1_coded_tags, s1_coded_lines        in   228/2304  registered coded tags and lines of all ways
//   s1_store_byte_en             in   64     2g5-1: store byte enables of s1_req, made one stage earlier in l1d_bank_r
//   r_line_addr                  in   58     2g5-2: line address of the op in R; its set is read from the meta flops one cycle early
//   amo_lock_valid, amo_lock_line        in   1/58   the AMO-locked line (never chosen as a victim)
//   install_state, install_is_swap, install_vc_slot   in   2/1/3  the MSHR entry being installed: its state, swap or not, its reserved VC slot
//   install_is_pf               in   1      ... it is a prefetch (the installed line gets the pf bit)
//   vc_has_free_slot, vc_free_slot         in   1/3    a free victim-cache slot exists, and its number
//   sc_reservation_matches                 in   1      the reservation covers the line in S1 (SC check)
//   refill_held                       out  1      a refill token in S1 has no victim-cache slot: it is held (to the MSHR)
//   reservation_clear_valid/_line        out  1/58   a snoop or an eviction clears the reservation of this line (to the unit)
//   reservation_line_addr        in   58     (CB-3) the reservation line (flop of l1d_reservation_unit)
//   clear_line_is_s2_line/_rsv_line   out  1/1    (CB-3) reservation_clear_line == s2_line_addr / == reservation line, combinational
//   s2_way_onehot_copy           out  48     (CB-3) 12 registered one-hot copies of s2_write_way (to l1d_bank_s2)
//   s2_mshr_id_onehot_copy           out  64     (CB-3) 8 registered one-hot copies of s2_mshr_id (to l1d_mshr)
//   s2_kind_onehot_copy          out  4      (CB-4c) registered: bit k = (s2_valid && s2_kind == k) (to l1d_bank_s2)
//   s2_live_copy                 out  10     (CB-4c) 10 registered copies of s2_live (valid CPU op, not PF, not a ghost)
//   s2_new_byte_sel              out  64     (2g5-2) registered per byte: s2_live && store byte enable (take the store byte)
//   s2_keep_byte_sel             out  64     (2g5-2) registered per byte: s2_live && !store byte enable (keep the old byte)
//   s2_keep_way_sel              out  32     (2g5-2) registered per granule g, way w: (s2_write_way == w) && not all 8 bytes of g enabled
//   vector_read_slot                out  1      (C-20) data place of the vector store in S1 (to l1d_vec_store_buf)
//   vector_read_line_data           in   512    (C-20) its line: the store data of a vector store (all 64 byte enables on)
//   s2_valid ... s2_victim_vc_slot         out  regs   the S2 registers (see their comments)
//   s2_tag_hit, s2_pf_hit        out  regs   the tags hit (any CPU op, prefetch too); a demand hit used a prefetched line
//   s2_data_syndrome/_fix/_ce/_ue    out  regs   ECC: per way and granule the syndrome (7 bits) and "correctable"; per way any CE / UE
//   s2_tag_syndrome/_fix/_ce/_ue, s2_tag_blocked  out regs  ECC of the tags: per way; the CPU request was blocked by a tag error
//   s2_tags                      out  200    the raw tags of all ways (S2 corrects the erroneous one and writes it back)
//   s2_stored_check              out  256    (CB-6) registered stored check bits of all ways (to l1d_bank_s2: scrub check bits)
//
// WORKED EXAMPLE (load hit in way 2, line in state E)
//   tag way 2 = the load's tag -> hit = 1, hit_way = 2, hit_state = E; meta_event_code = EVENT_LOAD_HIT -> state stays E, PLRU points
//   away from way 2 (plru_wr_en = 1). s1_coded_lines holds the load word of every way. At the edge: s2_hit = 1, s2_write_way = 2,
//   s2_load_words = the 4 words; Stage 2 then answers with word 2 if s2_data_way_correctable[2] = 0.
// ============================================================================
`ifndef L1D_BANK_S1_V
`define L1D_BANK_S1_V
`default_nettype none
`include "l1d_defines.vh"

module l1d_bank_s1 #(
    `L1D_PARAMS,                                       // all cache parameters (l1d_defines.vh)
    parameter BANK_ID = 0                              // default 0: number of this bank (its bank bits in a line address)
) (
    clk, rst,
    s1_valid, s1_kind, s1_seat, s1_req, s1_mshr_id, s1_line_addr, s1_maintenance_way, s1_maintenance_is_flush, s1_snp_inv, s1_snp_id, s1_kill,
    s1_coded_tags, s1_coded_lines, s1_store_byte_en, r_line_addr,
    amo_lock_valid, amo_lock_line,
    install_state, install_is_swap, install_vc_slot, install_is_pf, vc_has_free_slot, vc_free_slot,
    sc_reservation_matches, reservation_line_addr,
    refill_held, reservation_clear_valid, reservation_clear_line, clear_line_is_s2_line, clear_line_is_reservation,
    vector_read_slot, vector_read_line_data,
    s2_valid, s2_kind, s2_seat, s2_req, s2_mshr_id, s2_line_addr, s2_snp_inv, s2_snp_id,
    s2_hit, s2_sc_fail, s2_snp_hit, s2_snp_hands_data, s2_way, s2_token_held, s2_refill_is_swap, s2_kill,
    s2_load_words, s2_lines, s2_store_byte_en, s2_store_line_data,
    s2_victim_wb_pend, s2_victim_valid, s2_victim_dirty, s2_victim_shared, s2_victim_line_addr, s2_victim_vc_slot,
    s2_tag_hit, s2_pf_hit,
    s2_data_syndrome, s2_data_granule_correctable, s2_data_way_correctable, s2_data_way_uncorrectable, s2_stored_check,
    s2_tag_syndrome, s2_tag_correctable_raw, s2_tag_correctable, s2_tag_uncorrectable, s2_tag_blocked,
    s2_tags, s2_way_onehot_copy, s2_mshr_id_onehot_copy,
    s2_kind_onehot_copy, s2_live_copy,
    s2_new_byte_sel, s2_keep_byte_sel, s2_keep_way_sel
);
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"

    // ---- local constants ----
    localparam [BANK_WIDTH-1:0]   BANK_FIELD = BANK_ID;                  // this bank's number in a line address, BANK_WIDTH = 2 bits
    localparam DATA_SYNDROME_WIDTH   = WAYS * GRANULES * DATA_HAMMING_WIDTH;          // all data syndromes, 4*8*7 = 224 bits
    localparam TAG_SYNDROME_WIDTH  = WAYS * TAG_HAMMING_WIDTH;                      // all tag syndromes, 4*6 = 24 bits
    localparam GRANULE_FLAGS_WIDTH    = WAYS * GRANULES;                       // "correctable" per way and granule, 32 bits
    localparam S2_WAY_COPIES = GRANULES + 4;                     // CB-3: copies of s2_write_way, 8 granule + 4 = 12 (same value in l1d_bank_s2, l1d_bank)
    localparam S2_LIVE_COPIES = GRANULES + 2;                    // CB-4c: copies of s2_live, 8 granule + decision + write port = 10 (same value in l1d_bank_s2, l1d_bank)
    localparam STORED_CHECK_WIDTH = WAYS * GRANULES * (DATA_HAMMING_WIDTH + 1); // CB-6: default 256 bits: stored check bits of all ways
                                                                    // (also without ECC: then tied 0; same value in l1d_bank_s2, l1d_bank)

    // ======================================================================
    // Ports
    // ======================================================================
    input  wire                        clk;                      // clock: all registers change on its rising edge
    input  wire                        rst;                      // synchronous reset, active high
    // ---- S1 registers (from l1d_bank_r) ----
    input  wire                        s1_valid;                 // stage S1 holds an operation
    input  wire [1:0]                  s1_kind;                  // its kind (KIND_LSU, KIND_REFILL, KIND_MAINTENANCE, KIND_SNOOP)
    input  wire [SEAT_IDX_WIDTH-1:0]           s1_seat;                  // its tracker entry, SEAT_IDX_WIDTH = 3 bits
    input  wire [REQ_WIDTH-1:0]            s1_req;                   // its request packet, REQ_WIDTH = 148 bits
    input  wire [MSHR_ID_WIDTH-1:0]        s1_mshr_id;                   // MSHR entry of the refill token, 3 bits
    input  wire [LINE_ADDR_WIDTH-1:0]      s1_line_addr;                  // its line address, 58 bits
    input  wire [WAY_WIDTH-1:0]            s1_maintenance_way;                  // way of the flush/clean token, WAY_WIDTH = 2 bits
    input  wire                        s1_maintenance_is_flush;                   // operation of the flush/clean token (0 clean, 1 flush)
    input  wire                        s1_snp_inv;                  // snoop: 1 = invalidate
    input  wire [SNP_BUF_IDX_WIDTH-1:0]         s1_snp_id;                   // snoop buffer entry, 1 bit
    input  wire                        s1_kill;                  // a fresh request cancelled in R
    input  wire [WAYS*CODED_TAG_WIDTH-1:0]     s1_coded_tags;              // the coded tags of all ways, WAYS*CODED_TAG_WIDTH = 228 bits
    input  wire [WAYS*CODED_LINE_WIDTH-1:0]     s1_coded_lines;                 // the coded lines of all ways, WAYS*CODED_LINE_WIDTH = 2304 bits
    input  wire [LINE_BYTES-1:0]           s1_store_byte_en;           // 2g5-1: store byte enables of s1_req, made in R (l1d_bank_r), LINE_BYTES = 64 bits
    input  wire [LINE_ADDR_WIDTH-1:0]      r_line_addr;                // 2g5-2: line address of the op in R (enters S1 next cycle), 58 bits
    // ---- side inputs ----
    input  wire                        amo_lock_valid;               // reserved, always 0: AMO lock retired (was: a line of this bank is AMO-locked)
    input  wire [LINE_ADDR_WIDTH-1:0]      amo_lock_line;                // reserved, always 0: AMO lock retired (was: the locked line), 58 bits
    input  wire [1:0]                  install_state;                 // MSHR entry being installed (refill token in S1): state to install
    input  wire                        install_is_swap;                  // ... it is a swap back from the victim cache
    input  wire [VC_ID_WIDTH-1:0]          install_vc_slot;                  // ... its victim-cache slot (for a swap), VC_ID_WIDTH = 3 bits
    input  wire                        install_is_pf;           // ... it is a prefetch: the installed line gets the pf bit
    input  wire                        vc_has_free_slot;                 // a victim-cache slot is free for a victim
    input  wire [VC_ID_WIDTH-1:0]          vc_free_slot;               // its number, 3 bits
    input  wire                        sc_reservation_matches;             // the reservation covers the line in S1
    input  wire [LINE_ADDR_WIDTH-1:0]      reservation_line_addr;    // CB-3: the reservation line (flop of u_reservation_unit), 58 bits
    // ---- combinational results of S1 used in this cycle ----
    output wire                        refill_held;                   // the refill token in S1 is held (no victim-cache slot)
    output wire                        reservation_clear_valid;          // a snoop or an eviction clears the reservation of reservation_clear_line
    output wire [LINE_ADDR_WIDTH-1:0]      reservation_clear_line;           // that line, 58 bits
    output wire                        clear_line_is_s2_line;         // CB-3: reservation_clear_line == s2_line_addr, combinational
    output wire                        clear_line_is_reservation;        // CB-3: reservation_clear_line == reservation_line_addr, combinational
    // ---- cache_v5 C-20: the line of a vector store (l1d_vec_store_buf) ----
    output wire [VECTOR_SLOT_IDX_WIDTH-1:0]       vector_read_slot;            // data place of the vector store in S1, VECTOR_SLOT_IDX_WIDTH = 1 bit
    input  wire [LINE_WIDTH-1:0]           vector_read_line_data;       // its line, LINE_WIDTH = 512 bits
    // ---- S1 -> S2 registers ----
    output reg                         s2_valid;                 // stage S2 holds an operation
    output reg  [1:0]                  s2_kind;                  // its kind
    output reg  [SEAT_IDX_WIDTH-1:0]           s2_seat;                  // its tracker entry, 3 bits
    output reg  [REQ_WIDTH-1:0]            s2_req;                   // its request packet, 148 bits
    output reg  [MSHR_ID_WIDTH-1:0]        s2_mshr_id;                   // MSHR entry of the refill token being installed, 3 bits
    output reg  [LINE_ADDR_WIDTH-1:0]      s2_line_addr;                  // its line address, 58 bits
    output reg                         s2_snp_inv;                  // snoop: 1 = invalidate
    output reg  [SNP_BUF_IDX_WIDTH-1:0]         s2_snp_id;                   // snoop buffer entry, 1 bit
    output reg                         s2_hit;                   // the CPU request was a served cache hit in S1
    output reg                         s2_sc_fail;                // an SC whose reservation check failed in S1
    output reg                         s2_snp_hit;               // snoop: the tags hit
    output reg                         s2_snp_hands_data;                  // snoop: the line was M, its data is handed over
    output reg  [WAY_WIDTH-1:0]            s2_way;                   // the way used in S1 (hit, victim or maintenance way), 2 bits
    output reg                         s2_token_held;                  // the refill / maintenance token was held in S1
    output reg                         s2_refill_is_swap;                  // the refill is a swap back from the victim cache
    output reg                         s2_kill;                  // the fresh request was cancelled in R
    output reg  [WAYS*WRITE_DATA_WIDTH-1:0] s2_load_words;            // the load word of every way, WAYS*64 = 256 bits
    output reg  [WAYS*LINE_WIDTH-1:0]      s2_lines;                 // the data lines of all ways (victim / snoop / merge), 2048 bits
    output reg  [LINE_BYTES-1:0]       s2_store_byte_en;                 // byte enables of a store hit, LINE_BYTES = 64 bits
    output reg  [LINE_WIDTH-1:0]           s2_store_line_data;                // store data at its byte position, LINE_WIDTH = 512 bits
    output reg                         s2_victim_wb_pend;                // the victim is a flush/clean line (inserted as WBPEND)
    output reg                         s2_victim_valid;                // a line is being evicted
    output reg                         s2_victim_dirty;                // ... it is dirty
    output reg                         s2_victim_shared;               // ... it is shared
    output reg  [LINE_ADDR_WIDTH-1:0]      s2_victim_line_addr;                 // ... its line address, 58 bits
    output reg  [VC_ID_WIDTH-1:0]          s2_victim_vc_slot;                  // victim-cache slot that takes it, 3 bits
    output reg                         s2_tag_hit;               // the tags hit for a cacheable CPU op or prefetch (no state check)
    output reg                         s2_pf_hit;                // a demand hit on a line that a prefetch brought in (first use)
    output reg  [DATA_SYNDROME_WIDTH-1:0]           s2_data_syndrome;             // ECC: syndromes, way w granule g at [(w*GRANULES+g)*7 +: 7], 224 bits
    output reg  [GRANULE_FLAGS_WIDTH-1:0]            s2_data_granule_correctable;              // ECC: correctable per way and granule, 32 bits
    output reg  [WAYS-1:0]             s2_data_way_correctable;               // ECC: some granule of the way is correctable, 4 bits
    output reg  [WAYS-1:0]             s2_data_way_uncorrectable;               // ECC: some granule of the way is uncorrectable, 4 bits
    // TIMING OPT (CB-6, 2026-11-28): the check bits of every way's coded line, registered like s2_lines; l1d_bank_s2 builds
    // the check bits of a scrubbed line from them (no encoder on the scrub write path)
    output reg  [STORED_CHECK_WIDTH-1:0]   s2_stored_check;          // CB-6: way w granule g at [(w*GRANULES+g)*8 +: 8], 256 bits, registered
    output reg  [TAG_SYNDROME_WIDTH-1:0]          s2_tag_syndrome;              // ECC: tag syndromes, way w at [w*6 +: 6], 24 bits
    output reg  [WAYS-1:0]             s2_tag_correctable_raw;               // ECC: tag correctable per way, 4 bits
    output reg  [WAYS-1:0]             s2_tag_correctable;                // ECC: tag correctable AND the way is valid, 4 bits
    output reg  [WAYS-1:0]             s2_tag_uncorrectable;                // ECC: tag uncorrectable AND the way is valid, 4 bits
    output reg                         s2_tag_blocked;           // the CPU request in S2 was blocked by a tag error (scrub, re-issue)
    output reg  [WAYS*TAG_WIDTH-1:0]       s2_tags;                  // the raw tags of all ways (the tag scrub of S2 corrects one), 200 bits
    output reg  [S2_WAY_COPIES*WAYS-1:0] s2_way_onehot_copy;     // CB-3: 12 one-hot copies of s2_write_way, copy c at [c*4 +: 4], 48 bits, registered
    output reg  [GRANULES*MSHR_ENTRIES-1:0] s2_mshr_id_onehot_copy;  // CB-3: 8 one-hot copies of s2_mshr_id, copy g at [g*8 +: 8], 64 bits, registered
    // CB-4c: (* keep = "true" *) on the declarations too (CB-3 review: keep on the always block alone may not stop a
    // tool from merging flops with equal D inputs; all 10 live copies have the same D)
    output reg [KIND_SNOOP:KIND_LSU] s2_kind_onehot_copy;      // CB-4c: bit k = (s2_valid && s2_kind == k), KIND_SNOOP:KIND_LSU = 4 bits, registered
    output reg [S2_LIVE_COPIES-1:0] s2_live_copy;        // CB-4c: each bit = s2_live of l1d_bank_s2, S2_LIVE_COPIES = 10 bits, registered
    output reg [LINE_BYTES-1:0]     s2_new_byte_sel;     // 2g5-2: byte b = s2_live && s2_store_byte_en[b], LINE_BYTES = 64 bits, registered
    output reg [LINE_BYTES-1:0]     s2_keep_byte_sel;    // 2g5-2: byte b = s2_live && !s2_store_byte_en[b], 64 bits, registered
    output reg [GRANULES*WAYS-1:0]  s2_keep_way_sel;     // 2g5-2: bit g*WAYS+w = (s2_write_way == w) && !(all bytes of granule g enabled), 8*4 = 32 bits, registered

    // ======================================================================
    // The coded words split into tags / lines and their check bits
    // ======================================================================
    wire [WAYS*TAG_WIDTH-1:0]    s1_tags;                              // the tags of all ways, 4*50 = 200 bits
    wire [WAYS*LINE_WIDTH-1:0]   s1_lines;                           // the data lines of all ways, 2048 bits
    genvar split_way_idx;                                                   // loop variable: way
    generate
        for (split_way_idx = 0; split_way_idx < WAYS; split_way_idx = split_way_idx + 1) begin : g_split_way
            assign s1_tags[split_way_idx*TAG_WIDTH +: TAG_WIDTH]      = s1_coded_tags[split_way_idx*CODED_TAG_WIDTH +: TAG_WIDTH];
            assign s1_lines[split_way_idx*LINE_WIDTH +: LINE_WIDTH] = s1_coded_lines[split_way_idx*CODED_LINE_WIDTH +: LINE_WIDTH];
        end
    endgenerate

    // ======================================================================
    // Fields of the operation in S1
    // ======================================================================
    wire [INDEX_WIDTH-1:0] s1_set;                                   // set number of the operation in S1, 6 bits
    wire [TAG_WIDTH-1:0]   s1_tag;                                   // tag of the operation in S1, 50 bits
    wire               s1_cacheable;                                 // the request is cacheable
    wire               s1_store;                                 // write type: store, SC or AMO write
    wire               s1_amo;                                   // the request is an atomic (LR / SC / AMO)
    wire               s1_is_sc;                                 // the request is an SC
    wire               s1_pf;                                    // the operation is a prefetch
    wire [OFFSET_WIDTH-1:0] s1_byte_offset;                                  // byte offset of the access in the line, 6 bits
    wire [ACCESS_SIZE_WIDTH-1:0] s1_access_size;                            // access size, 2 bits
    wire [WRITE_DATA_WIDTH-1:0] s1_write_data;                        // store data, 64 bits
    wire               s1_lsu, s1_refill, s1_maintenance_valid, s1_snp;      // the kind of the operation in S1
    wire               s1_whole_line;                               // a whole-line VPU access
    wire               s2_lsu;                                   // a CPU request is in S2 (the SC check needs it)
    assign s1_set     = s1_line_addr[LINE_ADDR_SET_LSB +: INDEX_WIDTH];
    wire [INDEX_WIDTH-1:0] r_set;                                    // 2g5-2: set number of the op in R (s1_set of the next cycle), 6 bits
    assign r_set      = r_line_addr[LINE_ADDR_SET_LSB +: INDEX_WIDTH];
    assign s1_tag     = s1_line_addr[LINE_ADDR_TAG_LSB +: TAG_WIDTH];
    assign s1_cacheable   = s1_req[REQ_CACHEABLE_BIT];
    assign s1_store   = (s1_req[REQ_IS_WRITE_BIT] == OPERATION_WRITE);
    assign s1_amo     = s1_req[REQ_AMO_BIT];
    assign s1_is_sc   = s1_amo && !s1_req[REQ_READ_MODIFY_WRITE_BIT] && s1_store;
    assign s1_pf      = s1_req[REQ_PF_BIT];
    assign s1_byte_offset     = s1_req[REQ_ADDR_LSB +: OFFSET_WIDTH];
    assign s1_access_size    = s1_req[REQ_SIZE_LSB +: ACCESS_SIZE_WIDTH];
    assign s1_write_data   = s1_req[REQ_DATA_LSB +: WRITE_DATA_WIDTH];
    assign s1_lsu     = s1_valid && (s1_kind == KIND_LSU);
    assign s1_refill  = s1_valid && (s1_kind == KIND_REFILL);
    assign s1_maintenance_valid   = s1_valid && (s1_kind == KIND_MAINTENANCE);
    assign s1_snp     = s1_valid && (s1_kind == KIND_SNOOP);
    assign s1_whole_line = s1_req[REQ_WHOLE_LINE_BIT];
    assign s2_lsu     = s2_valid && (s2_kind == KIND_LSU);
    assign vector_read_slot = s1_req[REQ_DATA_LSB +: VECTOR_SLOT_IDX_WIDTH];

    // ======================================================================
    // Line states, PLRU bits and pf bits (flops): read in S1 with s1_set, written in S1
    // ======================================================================
    wire [2*WAYS-1:0] set_way_states;                                  // state of every way, 8 bits
    wire [WAYS-2:0]   set_plru_bits;                                    // PLRU bits, 3 bits
    wire [WAYS-1:0]   set_pf_bits;                                 // pf bit of every way, 4 bits
    wire              state_wr_en;                                     // write a state
    wire [WAY_WIDTH-1:0]  state_wr_way;                                    // ... of this way
    wire [1:0]        state_wr_value;                                    // ... this value
    wire              plru_wr_en;                                     // write the PLRU bits
    wire [WAYS-2:0]   plru_wr_value;                                  // ... this value
    wire              pf_wr_en;                                     // write a pf bit
    wire              pf_wr_value;                                    // ... this value
    wire [WAY_WIDTH-1:0]  s1_way;                                    // the way the operation in S1 uses (declared below)
    // tm_opt s1 iter 3/4 (new signals): u_meta reads with a one-hot set (READ_ONEHOT) and gives the valid bits of the set
    // (set_way_valid, made before the read); the state and pf writes go to u_meta with one enable and one value PER WAY
    // (WRITE_ONEHOT), so no way number is encoded here and decoded again in u_meta. The v6 write ports keep their values
    // (the simulation trace of u_meta reads them).
    wire [WAYS-1:0]   set_way_valid;                                   // way w of the set holds a line (state != I), WAYS = 4 bits
    wire [WAYS-1:0]   state_wr_way_en;                                 // write the state of way w, WAYS = 4 bits
    wire [2*WAYS-1:0] state_wr_way_value;                                // ... with this value at [2*w +: 2], 2 x WAYS = 8 bits
    wire [WAYS-1:0]   pf_wr_way_en;                                 // write pf_wr_value to the pf bit of way w, WAYS = 4 bits
    // tm_opt s1 iter 14 (new signal): the PLRU write per way too: way w's enable writes plru_next_per_way of way w (PLRU_ONEHOT)
    wire [WAYS-1:0]   plru_wr_way_en;                                 // write the PLRU bits of an access of way w, WAYS = 4 bits
    // cache_for_synth 2026-12-01 (Genus VLOGPT-20, SYNTH_RULES S-3): plru_next_per_way is declared here, before its first use at the
    // u_meta port plru_write_way_value below (it was declared further down, next to the one-hot vectors; driven by u_plru_way)
    wire [WAYS*(WAYS-1)-1:0] plru_next_per_way;                          // PLRU bits after an access of way w, WAYS x (WAYS-1) = 12 bits
    // tm_opt s1 iter 16 outputs of u_meta, not used by the kept S1: first_invalid_onehot / any_invalid below are made here
    // from way_valid (= u_meta read_way_valid), the same values
    wire [WAYS-1:0]   meta_first_invalid_onehot_unused;                  // u_meta read_first_invalid_onehot, not read, WAYS = 4 bits
    wire              meta_any_invalid_unused;                           // u_meta read_any_invalid, not read
    // tm_opt s1 iter 23: u_meta WRITE_BEHIND = 1: the per-way writes of this cycle go into u_meta's pending register (~50
    // flops) instead of the 64-set storage; the storage takes them one cycle later from flops, and every read sees them
    // (forwarding after the read). Same values on every read and in u_meta.states / plru / pf_bit, cycle by cycle.
    l1d_meta_flops #(.SETS(SETS), .WAYS(WAYS), .INDEX_WIDTH(INDEX_WIDTH), .WAY_WIDTH(WAY_WIDTH),
                     .READ_ONEHOT(1), .WRITE_ONEHOT(1), .PLRU_ONEHOT(1), .WRITE_BEHIND(3)) u_meta (   // 2g5-2: early read (was 1)
        .clk                    (clk),
        .rst                    (rst),
        .read_set               (s1_set),
        .read_set_next          (r_set),                 // 2g5-2: the set entering S1 next cycle (s1_line_addr <= r_line_addr)
        .read_way_states_flat   (set_way_states),
        .read_way_valid         (set_way_valid),
        .read_plru_bits         (set_plru_bits),
        .read_pf_bits           (set_pf_bits),
        .read_first_invalid_onehot (meta_first_invalid_onehot_unused),
        .read_any_invalid       (meta_any_invalid_unused),
        .state_write_enable     (state_wr_en),
        .state_write_set        (s1_set),
        .state_write_way        (state_wr_way),
        .state_write_value      (state_wr_value),
        .state_write_way_enable (state_wr_way_en),
        .state_write_way_value  (state_wr_way_value),
        .plru_write_enable      (plru_wr_en),
        .plru_write_set         (s1_set),
        .plru_write_value       (plru_wr_value),
        .plru_write_way_enable  (plru_wr_way_en),
        .plru_write_way_value   (plru_next_per_way),
        .pf_write_enable        (pf_wr_en),
        .pf_write_set           (s1_set),
        .pf_write_way           (s1_way),
        .pf_write_value         (pf_wr_value),
        .pf_write_way_enable    (pf_wr_way_en)
    );

    // ======================================================================
    // ECC syndromes of all ways (HAS_ECC): data per granule, tags per way; a tag error of a VALID way blocks the CPU request
    // ======================================================================
    wire [DATA_SYNDROME_WIDTH-1:0]  data_syndrome;                                // 224 bits
    wire [GRANULE_FLAGS_WIDTH-1:0]   data_granule_correctable;                                 // correctable per way and granule, 32 bits
    wire [GRANULE_FLAGS_WIDTH-1:0]   data_granule_uncorrectable;                                // uncorrectable per way and granule, 32 bits
    wire [WAYS-1:0]    data_way_correctable;                                  // per way, 4 bits
    wire [WAYS-1:0]    data_way_uncorrectable;                                  // per way, 4 bits
    wire [TAG_SYNDROME_WIDTH-1:0] tag_syndrome;                                 // 24 bits
    wire [WAYS-1:0]    tag_correctable_raw;                                  // tag correctable per way, 4 bits
    wire [WAYS-1:0]    tag_uncorrectable_raw;                               // tag uncorrectable per way, 4 bits
    wire [WAYS-1:0]    way_valid;                                // the way holds a line (state != I), 4 bits
    wire [WAYS-1:0]    tag_correctable;                                   // correctable tag error of a valid way, 4 bits
    wire [WAYS-1:0]    tag_uncorrectable;                                   // uncorrectable tag error of a valid way, 4 bits
    wire               tag_err_any;                              // some valid way of the set has a tag error
    wire [STORED_CHECK_WIDTH-1:0] s1_stored_check;                   // CB-6: the check bits of s1_coded_lines, all ways, 256 bits
    generate
        if (HAS_ECC != 0) begin : g_ecc
            genvar ecc_way_idx, ecc_granule_idx;                                       // loop variables: way, granule
            for (ecc_way_idx = 0; ecc_way_idx < WAYS; ecc_way_idx = ecc_way_idx + 1) begin : g_ecc_way
                for (ecc_granule_idx = 0; ecc_granule_idx < GRANULES; ecc_granule_idx = ecc_granule_idx + 1) begin : g_ecc_granule
                    wire parity_unused;                              // parity flag (correctable is used)
                    l1d_ecc_syn #(.DATA_WIDTH(GRANULE_DATA_WIDTH), .HAMMING_WIDTH(DATA_HAMMING_WIDTH)) u_data_ecc_syn (
                        .data          (s1_coded_lines[ecc_way_idx*CODED_LINE_WIDTH + ecc_granule_idx*GRANULE_DATA_WIDTH +: GRANULE_DATA_WIDTH]),
                        .check_bits         (s1_coded_lines[ecc_way_idx*CODED_LINE_WIDTH + LINE_WIDTH + ecc_granule_idx*DATA_ECC_WIDTH +: DATA_ECC_WIDTH]),
                        .syndrome      (data_syndrome[(ecc_way_idx*GRANULES + ecc_granule_idx)*DATA_HAMMING_WIDTH +: DATA_HAMMING_WIDTH]),
                        .parity_odd    (parity_unused),
                        .correctable   (data_granule_correctable[ecc_way_idx*GRANULES + ecc_granule_idx]),
                        .uncorrectable (data_granule_uncorrectable[ecc_way_idx*GRANULES + ecc_granule_idx])
                    );
                end
                assign data_way_correctable[ecc_way_idx] = |data_granule_correctable[ecc_way_idx*GRANULES +: GRANULES];
                // CB-6: the stored check bits of way ew (the same bits u_data_ecc_syn reads), LINE_ECC_WIDTH = 64 bits
                assign s1_stored_check[ecc_way_idx*LINE_ECC_WIDTH +: LINE_ECC_WIDTH] = s1_coded_lines[ecc_way_idx*CODED_LINE_WIDTH + LINE_WIDTH +: LINE_ECC_WIDTH];
                assign data_way_uncorrectable[ecc_way_idx] = |data_granule_uncorrectable[ecc_way_idx*GRANULES +: GRANULES];
                wire tag_parity_unused;                                 // tag parity flag
                l1d_ecc_syn #(.DATA_WIDTH(TAG_WIDTH), .HAMMING_WIDTH(TAG_HAMMING_WIDTH)) u_tag_ecc_syn (
                    .data          (s1_coded_tags[ecc_way_idx*CODED_TAG_WIDTH +: TAG_WIDTH]),
                    .check_bits         (s1_coded_tags[ecc_way_idx*CODED_TAG_WIDTH + TAG_WIDTH +: TAG_ECC_WIDTH]),
                    .syndrome      (tag_syndrome[ecc_way_idx*TAG_HAMMING_WIDTH +: TAG_HAMMING_WIDTH]),
                    .parity_odd    (tag_parity_unused),
                    .correctable   (tag_correctable_raw[ecc_way_idx]),
                    .uncorrectable (tag_uncorrectable_raw[ecc_way_idx])
                );
            end
        end else begin : g_no_ecc
            assign data_syndrome  = {DATA_SYNDROME_WIDTH{1'b0}};
            assign data_granule_correctable   = {GRANULE_FLAGS_WIDTH{1'b0}};
            assign data_granule_uncorrectable  = {GRANULE_FLAGS_WIDTH{1'b0}};
            assign data_way_correctable    = {WAYS{1'b0}};
            assign data_way_uncorrectable    = {WAYS{1'b0}};
            assign tag_syndrome   = {TAG_SYNDROME_WIDTH{1'b0}};
            assign tag_correctable_raw    = {WAYS{1'b0}};
            assign tag_uncorrectable_raw = {WAYS{1'b0}};
            assign s1_stored_check = {STORED_CHECK_WIDTH{1'b0}};     // CB-6: no check bits without ECC, 256 bits
        end
    endgenerate
    genvar valid_way_idx;                                                   // loop variable: way
    generate
        for (valid_way_idx = 0; valid_way_idx < WAYS; valid_way_idx = valid_way_idx + 1) begin : g_way_valid
            assign way_valid[valid_way_idx] = set_way_valid[valid_way_idx];                  // tm_opt s1 iter 3: = (set_way_states[2*vw +: 2] != STATE_INVALID), made before the read
            assign tag_correctable[valid_way_idx]    = tag_correctable_raw[valid_way_idx] & way_valid[valid_way_idx];
            assign tag_uncorrectable[valid_way_idx]    = tag_uncorrectable_raw[valid_way_idx] & way_valid[valid_way_idx];
        end
    endgenerate
    assign tag_err_any = |(tag_correctable | tag_uncorrectable);

    // ======================================================================
    // Tag compare, victim choice, PLRU update
    // ======================================================================
    wire             tag_hit;                                        // the tag of a valid way matches
    wire [WAY_WIDTH-1:0] hit_way, victim_way, refill_victim_way;              // hit way; PLRU victim; victim with the lock rule, 2 bits each
    wire [WAY_WIDTH-1:0] accessed_way;                                    // the way the PLRU update is about, 2 bits
    assign accessed_way = (s1_kind == KIND_LSU) ? hit_way : refill_victim_way;
    wire [WAYS-2:0]  lookup_plru_bits_next;                           // u_lookup's PLRU bits after the access (tm_opt s1 iter 2: unused), WAYS-1 = 3 bits
    wire             lookup_hit;                                 // u_lookup's hit (tm_opt s1 iter 3: unused; hit = |way_tag_match, same value)
    wire [WAY_WIDTH-1:0] lookup_hit_way;                             // u_lookup's hit way (tm_opt s1 iter 13: unused; hit_way from hit_way_onehot)
    l1d_s1_lookup #(.WAYS(WAYS), .TAG_WIDTH(TAG_WIDTH), .WAY_WIDTH(WAY_WIDTH)) u_lookup (
        .way_tags_flat   (s1_tags),
        .way_states_flat (set_way_states),
        .plru_bits       (set_plru_bits),
        .lookup_tag      (s1_tag),
        .accessed_way    (accessed_way),
        .hit             (lookup_hit),
        .hit_way         (lookup_hit_way),
        .victim_way      (victim_way),
        .plru_bits_next  (lookup_plru_bits_next)
    );

    // ---- tm_opt s1 iter 2: the hit way as a ONE-HOT vector, and the PLRU update of every way in parallel ----
    // Before: match -> l1d_pri_enc (binary hit_way) -> accessed_way mux -> l1d_plru update -> plru_wr_value, and every "value of the hit
    // way" (state, next state, pf bit) a binary-indexed mux after hit_way. Now hit_way_onehot is built from the per-way match in one
    // parallel level (the lowest matching way, as l1d_pri_enc picks it; way 0 when no way matches, as l1d_pri_enc gives 0), so
    // every select by the hit way is one AND-OR. The PLRU bits after an access are computed for all WAYS accessed ways at once
    // from the PLRU bits read (u_plru_way, early), and the one-hot accessed way picks one at the end. Same values for all inputs:
    // hit_way_onehot has its 1 exactly at hit_way, accessed_way_onehot exactly at accessed_way. u_lookup keeps accessed_way, so its own PLRU output
    // (lookup_plru_bits_next) equals plru_wr_value; it is not used any more.
    wire [WAYS-1:0]   way_tag_match;                             // way w is valid and its tag is the lookup tag, WAYS = 4 bits
    wire [WAYS-1:0]   hit_way_onehot;                                // 1 at hit_way: the lowest matching way, or way 0, WAYS = 4 bits
    wire [WAYS-1:0]   refill_victim_onehot;                               // 1 at refill_victim_way, WAYS = 4 bits
    wire [WAYS-1:0]   accessed_way_onehot;                                // 1 at accessed_way, WAYS = 4 bits
    // plru_next_per_way (PLRU bits after an access of way w, 12 bits) is declared above u_meta, before its first use
    // tm_opt s1 iter 4: hit_first_onehot = hit_way_onehot without the "no match -> way 0" default (used where a hit is required anyway)
    wire [WAYS-1:0]   hit_first_onehot;                                 // 1 at the lowest matching way, all 0 without a match, WAYS = 4 bits
    // tm_opt s1 iter 6: the victim as a one-hot vector, every way in parallel (was: valid -> l1d_pri_enc -> victim_way_onehot ->
    // lock compare select -> refill_victim_way -> refill_victim_onehot compare)
    wire [WAYS*WAY_WIDTH-1:0] plru_victim_per_way;                         // PLRU victim from every u_plru_way (all equal), WAYS x WAY_WIDTH = 8 bits
    wire [WAYS-1:0]   first_invalid_onehot;                                 // way w is the lowest invalid way, WAYS = 4 bits
    wire              any_invalid;                               // some way of the set is invalid
    wire [WAYS-1:0]   plru_victim_onehot;                             // 1 at the PLRU victim, WAYS = 4 bits
    wire [WAYS-1:0]   victim_before_lock_onehot;                             // 1 at victim_way_onehot (before the lock rule), WAYS = 4 bits
    wire [WAYS-1:0]   way_is_locked;                                  // way w holds the locked line (amo_lock_valid and way_line_is_locked[w]), WAYS = 4 bits
    wire [WAYS-1:0]   partner_valid;                             // way w ^ 1 (the lock rule's other way) is valid, WAYS = 4 bits
    assign any_invalid = !(&way_valid);
    genvar lookup_way_idx;                                                   // loop variable: way
    generate
        for (lookup_way_idx = 0; lookup_way_idx < WAYS; lookup_way_idx = lookup_way_idx + 1) begin : g_hit_onehot
            wire [WAY_WIDTH-1:0] plru_access_way;                           // way number hw, WAY_WIDTH = 2 bits
            assign plru_access_way           = lookup_way_idx;
            assign way_tag_match[lookup_way_idx]  = way_valid[lookup_way_idx] && (s1_tags[lookup_way_idx*TAG_WIDTH +: TAG_WIDTH] == s1_tag);
            if (lookup_way_idx == 0) begin : g_first_way
                assign hit_way_onehot[lookup_way_idx] = way_tag_match[lookup_way_idx] || !(|way_tag_match);   // lowest match, or no match at all
                assign hit_first_onehot[lookup_way_idx]  = way_tag_match[lookup_way_idx];
                assign first_invalid_onehot[lookup_way_idx]  = !way_valid[lookup_way_idx];
            end else begin : g_upper_way
                assign hit_way_onehot[lookup_way_idx] = way_tag_match[lookup_way_idx] && !(|way_tag_match[lookup_way_idx-1:0]);
                assign hit_first_onehot[lookup_way_idx]  = hit_way_onehot[lookup_way_idx];
                assign first_invalid_onehot[lookup_way_idx]  = !way_valid[lookup_way_idx] && (&way_valid[lookup_way_idx-1:0]);
            end
            assign accessed_way_onehot[lookup_way_idx]     = (s1_kind == KIND_LSU) ? hit_way_onehot[lookup_way_idx] : refill_victim_onehot[lookup_way_idx];
            l1d_plru #(.WAYS(WAYS), .WAY_WIDTH(WAY_WIDTH), .PLRU_NODES(WAYS-1)) u_plru_way (
                .plru_bits      (set_plru_bits),
                .accessed_way   (plru_access_way),
                .victim_way     (plru_victim_per_way[lookup_way_idx*WAY_WIDTH +: WAY_WIDTH]),
                .plru_bits_next (plru_next_per_way[lookup_way_idx*(WAYS-1) +: WAYS-1])
            );
        end
    endgenerate
    // one AND-OR per bit by a one-hot select (exactly one bit of the select is 1)
    assign tag_hit = |way_tag_match;                                 // tm_opt s1 iter 3: from the valid bits made before the read
    reg  [WAYS-2:0] plru_pick;                                   // the PLRU bits of the accessed way, WAYS-1 = 3 bits
    reg  [1:0]      hit_state_pick;                                 // the state of the hit way
    reg  [WAY_WIDTH-1:0] hit_way_pick;                               // tm_opt s1 iter 13: = l1d_pri_enc of the match (0 without a match), 2 bits
    integer         pick_way_idx;                                          // loop variable: way
    always @* begin
        plru_pick   = {(WAYS-1){1'b0}};
        hit_state_pick = 2'b00;
        hit_way_pick = {WAY_WIDTH{1'b0}};
        for (pick_way_idx = 0; pick_way_idx < WAYS; pick_way_idx = pick_way_idx + 1) begin
            hit_way_pick = hit_way_pick | ({WAY_WIDTH{hit_way_onehot[pick_way_idx]}} & pick_way_idx[WAY_WIDTH-1:0]);
            plru_pick   = plru_pick   | ({(WAYS-1){accessed_way_onehot[pick_way_idx]}} & plru_next_per_way[pick_way_idx*(WAYS-1) +: WAYS-1]);
            hit_state_pick = hit_state_pick | ({2{hit_way_onehot[pick_way_idx]}} & set_way_states[2*pick_way_idx +: 2]);
        end
    end
    assign plru_wr_value = plru_pick;
    wire [1:0] hit_state;                                           // MESI state of the hit way
    assign hit_state = hit_state_pick;                                 // = set_way_states[2*hit_way +: 2]
    // tm_opt s1 iter 13: hit_way_onehot has its 1 exactly at the lowest matching way (way 0 without a match), so its number is
    // u_lookup's hit_way; nothing reads u_lookup any more (synthesis removes it), its read-side copy of valid / match /
    // victim no longer loads the meta read
    assign hit_way = hit_way_pick;

    // ---- SC check: the reservation must cover the line, and no LR / SC may be completing in S2 this cycle ----
    wire s2_lr_or_sc;                                                // an LR / SC completes in S2 now
    wire sc_may_succeed;                                                  // the SC may succeed
    wire s1_live;                                                // a CPU request that counts: not a ghost, not a prefetch, not tag-blocked
    wire s1_sc_fail;                                              // an SC that fails
    wire s1_lsu_tag_hit;                                              // a cacheable tag hit that is served or upgraded
    assign s2_lr_or_sc   = s2_lsu && s2_req[REQ_AMO_BIT] && !s2_req[REQ_READ_MODIFY_WRITE_BIT];
    assign sc_may_succeed     = sc_reservation_matches && !s2_lr_or_sc;
    assign s1_live   = s1_lsu && !s1_kill && !s1_pf && !tag_err_any;
    assign s1_sc_fail = s1_live && s1_cacheable && s1_is_sc && !sc_may_succeed;
    assign s1_lsu_tag_hit = s1_live && s1_cacheable && tag_hit && !s1_sc_fail;
    // tm_opt s1 iter 1 (new signal): the same served-or-upgraded CPU tag hit WITHOUT the tag-error gate. Equal to s1_lsu_tag_hit
    // whenever tag_err_any = 0 (s1_lsu_tag_hit = s1_lsu_tag_hit_early && !tag_err_any). The late tag syndrome (4 x l1d_ecc_syn on
    // s1_coded_tags, then the valid-way mask) now enters only the last AND of the state write / hit terms below.
    wire s1_lsu_tag_hit_early;                                        // cacheable tag hit, served or upgraded, before the tag-error gate
    // tm_opt s1 iter 4 (new signal): the same without the hit (the per-way writes AND it with the way's own first match)
    wire s1_lsu_served_if_hit;                                              // a cacheable CPU request that is served or upgraded if it hits
    assign s1_lsu_served_if_hit       = s1_lsu && !s1_kill && !s1_pf && s1_cacheable && !(s1_is_sc && !sc_may_succeed);
    assign s1_lsu_tag_hit_early = s1_lsu_served_if_hit && tag_hit;

    // ---- refill: victim way and its line; the AMO-locked line is never evicted ----
    wire [LINE_ADDR_WIDTH-1:0] lookup_victim_line;                              // line of the PLRU victim, 58 bits
    wire                   victim_is_locked;                             // ... it is the locked line
    wire [1:0]             victim_state;                                 // state of the victim way
    wire                   victim_valid, victim_dirty;                     // the victim holds a line; it is dirty
    wire [LINE_ADDR_WIDTH-1:0] victim_line_addr;                               // line of the victim way, 58 bits
    wire [VC_ID_WIDTH-1:0]     refill_vc_slot;                               // victim-cache slot the victim takes, 3 bits
    assign lookup_victim_line  = {s1_tags[victim_way*TAG_WIDTH +: TAG_WIDTH], s1_set, BANK_FIELD};
    // tm_opt s1 iter 1 (new signal): the 58-bit compare with the locked line runs for EVERY way in parallel with the PLRU
    // victim choice; the late victim_way_onehot only selects one compare result (was: select the victim's tag, then compare).
    // Same value: way_line_is_locked[victim_way_onehot] == (lookup_victim_line == amo_lock_line).
    wire [WAYS-1:0] way_line_is_locked;                                  // way w's line is the locked line, WAYS = 4 bits
    genvar lock_way_idx;                                                   // loop variable: way
    generate
        for (lock_way_idx = 0; lock_way_idx < WAYS; lock_way_idx = lock_way_idx + 1) begin : g_lock_compare
            assign way_line_is_locked[lock_way_idx] = ({s1_tags[lock_way_idx*TAG_WIDTH +: TAG_WIDTH], s1_set, BANK_FIELD} == amo_lock_line);
        end
    endgenerate
    // tm_opt s1 iter 6: victim_way_onehot = the lowest invalid way if there is one, otherwise the PLRU victim (as u_lookup); the lock
    // rule moves the victim to way ^ 1 when the victim holds the locked line. So way vh is the final victim when it is the
    // victim and not locked, or when its partner vh ^ 1 is the victim and locked: one AND-OR, no binary way number.
    // Same value as (refill_victim_way == plru_access_way).
    genvar victim_way_idx;                                                   // loop variable: way
    generate
        for (victim_way_idx = 0; victim_way_idx < WAYS; victim_way_idx = victim_way_idx + 1) begin : g_victim_onehot
            wire [WAY_WIDTH-1:0] victim_way_number;                          // way number vh, WAY_WIDTH = 2 bits
            assign victim_way_number          = victim_way_idx;
            assign plru_victim_onehot[victim_way_idx]  = (plru_victim_per_way[WAY_WIDTH-1:0] == victim_way_number);
            assign victim_before_lock_onehot[victim_way_idx]  = any_invalid ? first_invalid_onehot[victim_way_idx] : plru_victim_onehot[victim_way_idx];
            assign way_is_locked[victim_way_idx]       = amo_lock_valid && way_line_is_locked[victim_way_idx];
            assign partner_valid[victim_way_idx]  = way_valid[victim_way_idx ^ 1];
            assign refill_victim_onehot[victim_way_idx]    = (victim_before_lock_onehot[victim_way_idx] && !way_is_locked[victim_way_idx]) || (victim_before_lock_onehot[victim_way_idx ^ 1] && way_is_locked[victim_way_idx ^ 1]);
        end
    endgenerate
    assign victim_is_locked = |(victim_before_lock_onehot & way_is_locked);               // tm_opt s1 iter 6: = amo_lock_valid && way_line_is_locked[victim_way_onehot]
    // tm_opt s1 iter 10: the victim's way number, state and tag are picked by the one-hot refill_victim_onehot (one AND-OR each)
    // instead of a 4:1 select by the binary refill_victim_way (was: u_lookup's binary victim_way_onehot, then the lock flip, then the select).
    // Same values: refill_victim_onehot has its 1 exactly at victim_is_locked ? victim_way_onehot ^ 1 : victim_way_onehot.
    reg  [WAY_WIDTH-1:0] victim_way_pick;                              // = refill_victim_way, WAY_WIDTH = 2 bits
    reg  [1:0]       victim_state_pick;                               // = set_way_states[2*refill_victim_way +: 2]
    reg  [TAG_WIDTH-1:0] victim_tag_pick;                              // = s1_tags[refill_victim_way*TAG_WIDTH +: TAG_WIDTH], TAG_WIDTH = 50 bits
    integer          victim_pick_idx;                                         // loop variable: way
    always @* begin
        victim_way_pick = {WAY_WIDTH{1'b0}};
        victim_state_pick  = 2'b00;
        victim_tag_pick = {TAG_WIDTH{1'b0}};
        for (victim_pick_idx = 0; victim_pick_idx < WAYS; victim_pick_idx = victim_pick_idx + 1) begin
            victim_way_pick = victim_way_pick | ({WAY_WIDTH{refill_victim_onehot[victim_pick_idx]}} & victim_pick_idx[WAY_WIDTH-1:0]);
            victim_state_pick  = victim_state_pick  | ({2{refill_victim_onehot[victim_pick_idx]}}     & set_way_states[2*victim_pick_idx +: 2]);
            victim_tag_pick = victim_tag_pick | ({TAG_WIDTH{refill_victim_onehot[victim_pick_idx]}} & s1_tags[victim_pick_idx*TAG_WIDTH +: TAG_WIDTH]);
        end
    end
    assign refill_victim_way = victim_way_pick;
    assign victim_state     = victim_state_pick;
    // tm_opt s1 iter 6: = (victim_state != STATE_INVALID) without the victim select: with every way valid the victim is valid whatever the
    // lock rule picks; otherwise the victim is the lowest invalid way, valid only when the lock rule moves it to its partner
    assign victim_valid  = !any_invalid || |(first_invalid_onehot & way_is_locked & partner_valid);
    assign victim_dirty  = (victim_state == STATE_MODIFIED);
    assign victim_line_addr   = {victim_tag_pick, s1_set, BANK_FIELD};          // tm_opt s1 iter 10: one-hot tag pick
    assign refill_vc_slot   = install_is_swap ? install_vc_slot : vc_free_slot;
    assign refill_held   = s1_refill && victim_valid && !install_is_swap && !vc_has_free_slot;

    // ---- flush/clean token: the state and line of the way it examines ----
    wire [1:0]             walk_state;                                // state of the examined way
    wire                   walk_dirty;                             // ... it is dirty
    wire [LINE_ADDR_WIDTH-1:0] walk_line_addr;                             // its line, 58 bits
    wire                   maintenance_held;                               // the token is held (no victim-cache slot for the dirty line)
    assign walk_state    = set_way_states[2*s1_maintenance_way +: 2];
    assign walk_dirty = (walk_state == STATE_MODIFIED);
    assign walk_line_addr = {s1_tags[s1_maintenance_way*TAG_WIDTH +: TAG_WIDTH], s1_set, BANK_FIELD};
    assign maintenance_held   = s1_maintenance_valid && walk_dirty && !vc_has_free_slot;

    // ======================================================================
    // MESI state logic: ONE event per cycle (served CPU hit, refill install, maintenance walk, snoop hit)
    // ======================================================================
    reg  [3:0] meta_event_code;                                             // the event (EV_*)
    wire [1:0] meta_state_next;                                            // the next state
    wire       meta_state_wr_en, upgrade_needed, snp_hands_data;                              // write it; upgrade needed; snoop hands data over
    always @* begin
        meta_event_code  = EVENT_NONE;
        if (s1_lsu_tag_hit)
            meta_event_code = s1_store ? EVENT_WRITE_HIT : (s1_amo ? EVENT_UNIQUE_HIT : EVENT_LOAD_HIT);
        else if (s1_refill && !refill_held)
            meta_event_code = EVENT_INSTALL;
        else if (s1_maintenance_valid && !maintenance_held) begin
            meta_event_code  = (s1_maintenance_is_flush == MAINTENANCE_FLUSH) ? EVENT_FLUSH : EVENT_CLEAN;
        end else if (s1_snp && tag_hit)
            meta_event_code = s1_snp_inv ? EVENT_SNP_INV : EVENT_SNP_READ;
    end
    // tm_opt s1 iter 1: meta_event_code above is kept for the debug print only (meta_event_state, unread, removed 2026-12-02). The next state is no longer computed AFTER the
    // tag compare (hit_way -> hit_state -> meta_event_code -> l1d_mesi_next) but in parallel with it:
    //   - hit-type events (CPU hit, snoop hit) apply to the hit way: one l1d_mesi_next per way (u_mesi_way) runs on the
    //     way's own state with the event of the request kind (early: from the S1 registers only), and hit_way selects;
    //   - the flush / clean walk applies to way s1_maintenance_way (a flop): u_walk_mesi_next runs on walk_state;
    //   - the install writes install_state.
    // The case of the old priority chain (s1_lsu_tag_hit, refill and not held, maint and not held, snoop hit, none) then selects.
    // The kinds exclude each other (s1_kind), so at most one case is open. Every output is the same as before for all inputs.
    reg  [3:0] hit_event_code;                                           // the event a hit of this request kind would make (EV_*)
    always @* begin
        if (s1_snp)
            hit_event_code = s1_snp_inv ? EVENT_SNP_INV : EVENT_SNP_READ;
        else
            hit_event_code = s1_store ? EVENT_WRITE_HIT : (s1_amo ? EVENT_UNIQUE_HIT : EVENT_LOAD_HIT);
    end
    wire [2*WAYS-1:0] way_state_next;                                   // next state of every way for hit_event_code, 2 x WAYS = 8 bits
    wire [WAYS-1:0]   way_state_wr_en, way_upgrade_needed, way_hands_data;                 // ... write, upgrade, hand over data, WAYS = 4 bits each
    genvar mesi_way_idx;                                                   // loop variable: way
    generate
        for (mesi_way_idx = 0; mesi_way_idx < WAYS; mesi_way_idx = mesi_way_idx + 1) begin : g_mesi_way
            l1d_mesi_next u_mesi_way (
                .event_code            (hit_event_code),
                .current_state         (set_way_states[2*mesi_way_idx +: 2]),
                .install_state         (install_state),
                .next_state            (way_state_next[2*mesi_way_idx +: 2]),
                .state_write_enable    (way_state_wr_en[mesi_way_idx]),
                .upgrade_needed        (way_upgrade_needed[mesi_way_idx]),
                .snoop_hands_over_data (way_hands_data[mesi_way_idx])
            );
        end
    endgenerate
    wire [1:0] hit_state_next;                                          // next state of the hit way
    wire       hit_state_wr_en, hit_upgrade_needed, hit_hands_data;                        // ... write, upgrade, hand over data
    // tm_opt s1 iter 2: selected by the one-hot hit way (one AND-OR), same values as the binary-indexed selects by hit_way
    reg  [1:0] hit_state_next_pick;                                     // next state of the hit way
    reg        hit_state_wr_en_pick, hit_upgrade_pick, hit_hands_data_pick;         // ... write, upgrade, hand over data
    integer    hit_pick_idx;                                               // loop variable: way
    always @* begin
        hit_state_next_pick  = 2'b00;
        hit_state_wr_en_pick   = 1'b0;
        hit_upgrade_pick  = 1'b0;
        hit_hands_data_pick = 1'b0;
        for (hit_pick_idx = 0; hit_pick_idx < WAYS; hit_pick_idx = hit_pick_idx + 1) begin
            hit_state_next_pick  = hit_state_next_pick  | ({2{hit_way_onehot[hit_pick_idx]}} & way_state_next[2*hit_pick_idx +: 2]);
            hit_state_wr_en_pick   = hit_state_wr_en_pick   | (hit_way_onehot[hit_pick_idx] & way_state_wr_en[hit_pick_idx]);
            hit_upgrade_pick  = hit_upgrade_pick  | (hit_way_onehot[hit_pick_idx] & way_upgrade_needed[hit_pick_idx]);
            hit_hands_data_pick = hit_hands_data_pick | (hit_way_onehot[hit_pick_idx] & way_hands_data[hit_pick_idx]);
        end
    end
    assign hit_state_next  = hit_state_next_pick;
    assign hit_state_wr_en   = hit_state_wr_en_pick;
    assign hit_upgrade_needed  = hit_upgrade_pick;
    assign hit_hands_data = hit_hands_data_pick;
    wire [1:0] walk_state_next;                                           // next state of the walked way (flush / clean)
    wire       walk_state_wr_en, walk_upgrade_unused, walk_hands_data_unused;             // ... write; upgrade and hand-over are always 0 for a walk
    l1d_mesi_next u_walk_mesi_next (
        .event_code            ((s1_maintenance_is_flush == MAINTENANCE_FLUSH) ? EVENT_FLUSH : EVENT_CLEAN),
        .current_state         (walk_state),
        .install_state         (install_state),
        .next_state            (walk_state_next),
        .state_write_enable    (walk_state_wr_en),
        .upgrade_needed        (walk_upgrade_unused),
        .snoop_hands_over_data (walk_hands_data_unused)
    );
    wire event_is_cpu_hit, event_is_install, event_is_walk, event_is_snp_hit;               // which event of the old priority chain is open
    assign event_is_cpu_hit  = s1_lsu_tag_hit;                                // (kinds exclude each other: at most one is 1)
    assign event_is_install = s1_refill && !refill_held;
    assign event_is_walk = s1_maintenance_valid && !maintenance_held;
    assign event_is_snp_hit  = s1_snp && tag_hit;
    // the tag-error gate (inside s1_lsu_tag_hit) is the last term of the CPU leg
    assign meta_state_wr_en   = (s1_lsu_tag_hit_early && hit_state_wr_en && !tag_err_any) || event_is_install || (event_is_walk && walk_state_wr_en) || (event_is_snp_hit && hit_state_wr_en);
    assign upgrade_needed  = s1_lsu_tag_hit_early && hit_upgrade_needed && !tag_err_any;  // only a CPU hit can need an upgrade
    assign snp_hands_data = event_is_snp_hit && hit_hands_data;                        // only a snoop hit hands data over
    assign meta_state_next  = (event_is_cpu_hit || event_is_snp_hit) ? hit_state_next :
                    event_is_install              ? install_state :
                    event_is_walk              ? walk_state_next : hit_state;    // no event: the state is unchanged (hit_state)
    wire s1_hit;                                                 // a served CPU hit (an upgrade is not a hit)
    // tm_opt s1 iter 5: = s1_lsu_tag_hit_early && !hit_upgrade_needed && !tag_err_any (= s1_lsu_tag_hit && !upgrade_needed), as an OR over the ways of
    // (first match AND no upgrade): the per-way upgrade flag no longer waits for the select by the hit way
    assign s1_hit = s1_lsu_served_if_hit && !tag_err_any && |(hit_first_onehot & ~way_upgrade_needed);
    assign s1_way = (s1_kind == KIND_REFILL) ? refill_victim_way :
                    (s1_kind == KIND_MAINTENANCE)  ? s1_maintenance_way : hit_way;
    assign state_wr_en  = meta_state_wr_en;
    assign state_wr_way = s1_way;
    assign state_wr_value = meta_state_next;
    assign plru_wr_en  = s1_hit || (s1_refill && !refill_held);

    // ---- the pf bit: set at a prefetch install; cleared at the first demand hit, a demand install, a snoop invalidate, a flush ----
    wire pf_demand_hit;                                          // a demand hit used a prefetched line (its first use)
    assign pf_demand_hit = s1_hit && |(hit_way_onehot & set_pf_bits);   // tm_opt s1 iter 2: = set_pf_bits[hit_way], one-hot select
    assign pf_wr_en  = pf_demand_hit || (s1_refill && !refill_held) || (s1_snp && tag_hit && s1_snp_inv) ||
                    (s1_maintenance_valid && !maintenance_held && (s1_maintenance_is_flush == MAINTENANCE_FLUSH));
    assign pf_wr_value = s1_refill && install_is_pf;

    // ---- tm_opt s1 iter 4: the state and pf writes PER WAY, every way in parallel (u_meta WRITE_ONEHOT) ----
    // Before: the legs were ORed into one enable (meta_state_wr_en, pf_wr_en), the way number s1_way was chosen by the kind (binary hit_way
    // from l1d_pri_enc, refill_victim_way or s1_maintenance_way), the value meta_state_next was selected by the hit way, and u_meta decoded the way number
    // again. Now way pw gets its own enable from its own first match, victim bit or walk bit, and its own next state:
    //   CPU hit or snoop hit : (s1_lsu_served_if_hit and no tag error, or a snoop) and hit_first_onehot[pw] and way_state_wr_en[pw]  -> way_state_next of way pw
    //   refill install       : s1_refill and refill_victim_onehot[pw] and not held (victim invalid, or swap / free slot) -> install_state
    //   flush / clean walk   : event_is_walk and walk_state_wr_en and s1_maintenance_way == pw                                         -> walk_state_next
    // The kinds exclude each other, so at most one leg is open and it names exactly the way and the value of the v6 write
    // (state_wr_en, state_wr_way, state_wr_value; pf_wr_en, s1_way). For the pf bit the legs are those of pf_wr_en, at the same ways.
    wire       refill_may_evict;                                        // a valid victim may leave: swap, or a free victim-cache slot
    wire [WAYS-1:0] install_way_onehot;                                    // the refill installs into way w now (event_is_install at refill_victim_way), WAYS = 4 bits
    wire [WAYS-1:0] walk_way_onehot;                                    // 1 at s1_maintenance_way (the walked way), WAYS = 4 bits
    assign refill_may_evict = install_is_swap || vc_has_free_slot;
    genvar write_way_idx;                                                   // loop variable: way
    generate
        for (write_way_idx = 0; write_way_idx < WAYS; write_way_idx = write_way_idx + 1) begin : g_write_way
            wire [WAY_WIDTH-1:0] write_way_number;                         // way number pw, WAY_WIDTH = 2 bits
            assign write_way_number    = write_way_idx;
            assign walk_way_onehot[write_way_idx]  = (s1_maintenance_way == write_way_number);
            assign install_way_onehot[write_way_idx]  = s1_refill && refill_victim_onehot[write_way_idx] && (!way_valid[write_way_idx] || refill_may_evict);   // = event_is_install at way pw
            assign state_wr_way_en[write_way_idx] = (((s1_lsu_served_if_hit && !tag_err_any) || s1_snp) && hit_first_onehot[write_way_idx] && way_state_wr_en[write_way_idx]) ||
                                   install_way_onehot[write_way_idx] || (event_is_walk && walk_state_wr_en && walk_way_onehot[write_way_idx]);
            assign state_wr_way_value[2*write_way_idx +: 2] = (s1_kind == KIND_REFILL) ? install_state :
                                           (s1_kind == KIND_MAINTENANCE)  ? walk_state_next : way_state_next[2*write_way_idx +: 2];
            // iter 14: = plru_wr_en at way accessed_way: a served CPU hit (s1_hit) at its first match, or the refill install at its way
            assign plru_wr_way_en[write_way_idx] = (s1_lsu_served_if_hit && !tag_err_any && hit_first_onehot[write_way_idx] && !way_upgrade_needed[write_way_idx]) || install_way_onehot[write_way_idx];
            assign pf_wr_way_en[write_way_idx] = (s1_lsu_served_if_hit && !tag_err_any && hit_first_onehot[write_way_idx] && !way_upgrade_needed[write_way_idx] && set_pf_bits[write_way_idx]) ||
                                   install_way_onehot[write_way_idx] || (s1_snp && s1_snp_inv && hit_first_onehot[write_way_idx]) ||
                                   (event_is_walk && (s1_maintenance_is_flush == MAINTENANCE_FLUSH) && walk_way_onehot[write_way_idx]);
        end
    endgenerate

    // ======================================================================
    // Store bytes and per-way load words
    // ======================================================================
    wire [LINE_WIDTH-1:0]     store_data_extended;                               // store data zero-extended to a line, 512 bits
    wire [LINE_WIDTH-1:0]     store_line_data;                                // store data at its byte position, 512 bits
    assign store_data_extended = {{(LINE_WIDTH-WRITE_DATA_WIDTH){1'b0}}, s1_write_data};
    assign store_line_data  = s1_whole_line ? vector_read_line_data : (store_data_extended << {s1_byte_offset, 3'b000});
    // 2g5-1: the store byte enables (byte b when whole line, or offset <= b < offset + (1 << size)) are made in R from r_req and
    // come in registered as s1_store_byte_en (same function of the same request bits); S1 only passes them to S2
    wire [WAYS*WRITE_DATA_WIDTH-1:0] s1_load_words;                // the load word of every way, 256 bits
    genvar word_way_idx;                                                  // loop variable: way
    generate
        for (word_way_idx = 0; word_way_idx < WAYS; word_way_idx = word_way_idx + 1) begin : g_load_word
            l1d_resp_gen #(.BLOCK_BYTES(LINE_BYTES), .WRITE_DATA_WIDTH(WRITE_DATA_WIDTH),
                           .ACCESS_SIZE_WIDTH(ACCESS_SIZE_WIDTH), .OFFSET_WIDTH(OFFSET_WIDTH)) u_load_word (
                .source_block (s1_lines[word_way_idx*LINE_WIDTH +: LINE_WIDTH]), .byte_offset (s1_byte_offset), .access_size (s1_access_size),
                .load_data    (s1_load_words[word_way_idx*WRITE_DATA_WIDTH +: WRITE_DATA_WIDTH])
            );
        end
    endgenerate

    // ======================================================================
    // Reservation clear: a snoop, or the eviction of the reserved line (when enabled)
    // ======================================================================
    wire s1_evict;                                               // a valid line is evicted by the refill
    assign s1_evict        = (RESERVATION_CLEAR_ON_EVICT != 0) && s1_refill && !refill_held && victim_valid;
    assign reservation_clear_valid = s1_snp || s1_evict;
    assign reservation_clear_line  = s1_snp ? s1_line_addr : victim_line_addr;
    // TIMING OPT (CB-3, 2026-11-26), part b: the two compares of the clear line for l1d_reservation_unit,
    // from flops, with the late victim one-hot LAST. Before, u_reservation_unit compared reservation_clear_line, i.e. after the
    // victim pick victim_line_addr (F3: meta read -> victim one-hot -> 50-bit tag pick -> 58-bit compare).
    // Way w's line is {s1_tags of way w, s1_set, BANK_FIELD} (as way_line_is_locked). refill_victim_onehot is exactly one-hot
    // for every input: victim_before_lock_onehot has one bit v (first_invalid_onehot when a way is invalid, else the decode of
    // the PLRU victim); the lock rule keeps it at v (way_is_locked[v] = 0) or moves it to v ^ 1, all other
    // bits are 0. So victim_line_addr == X is |(refill_victim_onehot & (way w's line == X)). The snoop leg is folded into
    // the same AND-OR (the way terms are 0 for a snoop):
    //   (reservation_clear_line == X) = s1_snp ? (s1_line_addr == X) : (victim_line_addr == X), X = s2_line_addr or the reservation line.
    // Worked example: an eviction, refill_victim_onehot = 0100, way 2's line = s2_line_addr and not the reservation
    //   line -> way_line_is_s2_line = 0100, way_line_is_reservation = 0000 -> clear_line_is_s2_line = 1,
    //   clear_line_is_reservation = 0 (old: reservation_clear_line = victim_line_addr = s2_line_addr). A snoop on line L: way terms 0,
    //   clear_line_is_s2_line = (L == s2_line_addr).
    wire [WAYS-1:0] way_line_is_s2_line;                              // no snoop, and way w's line == s2_line_addr, WAYS = 4 bits
    wire [WAYS-1:0] way_line_is_reservation;                             // no snoop, and way w's line == reservation line, 4 bits
    wire            snp_line_is_s2_line;                            // a snoop, and s1_line_addr == s2_line_addr
    wire            snp_line_is_reservation;                           // a snoop, and s1_line_addr == reservation line
    genvar clear_way_idx;                                        // loop variable: way
    generate
        for (clear_way_idx = 0; clear_way_idx < WAYS; clear_way_idx = clear_way_idx + 1) begin : g_clear_match
            assign way_line_is_s2_line[clear_way_idx]  = !s1_snp &&
                   ({s1_tags[clear_way_idx*TAG_WIDTH +: TAG_WIDTH], s1_set, BANK_FIELD} == s2_line_addr);                 // 58-bit compare
            assign way_line_is_reservation[clear_way_idx] = !s1_snp &&
                   ({s1_tags[clear_way_idx*TAG_WIDTH +: TAG_WIDTH], s1_set, BANK_FIELD} == reservation_line_addr);   // 58-bit compare
        end
    endgenerate
    assign snp_line_is_s2_line  = s1_snp && (s1_line_addr == s2_line_addr);
    assign snp_line_is_reservation = s1_snp && (s1_line_addr == reservation_line_addr);
    assign clear_line_is_s2_line  = snp_line_is_s2_line  || |(refill_victim_onehot & way_line_is_s2_line);
    assign clear_line_is_reservation = snp_line_is_reservation || |(refill_victim_onehot & way_line_is_reservation);
    // ======================================================================
    // TIMING OPT (CB-3, 2026-11-26), part c: one-hot flop copies of s2_write_way and s2_mshr_id (rule T-6)
    // ======================================================================
    // s2_write_way (2 flops) selected the 512-bit lines, syndromes, words, AMO arms and the write way: about
    // 2300 loads per bit, 7 to 15 BUFx2 in series in the CB-2 report (F2: -352.3 ps into the data macro
    // port_b_wr_data, -348.8 ps into b_en / b_we). Each consumer group in l1d_bank_s2 now reads its own copy
    // (copy g < GRANULES: s2_used_way_line granule g and its write select; then word, ECC, control, AMO). s2_mshr_id
    // gets one copy per granule for the install line in l1d_mshr.
    // Exact, cycle by cycle:
    //   - rst = 0: s2_write_way <= s1_way and copy <= s1_way_onehot; s1_way_onehot has its one 1 at s1_way for
    //     EVERY input (hit_way_onehot: lowest match or way 0, = hit_way; refill_victim_onehot: exactly one-hot,
    //     = refill_victim_way; walk_way_onehot = decode of s1_maintenance_way), also when S1 holds no valid op (same stale value);
    //   - rst = 1: s2_write_way holds (enable !rst); the copy loads decode(s2_write_way), so it still equals it.
    //   So one edge after ANY state copy = decode(s2_write_way) (likewise s2_mshr_id). No constant reset on purpose
    //   (s2_write_way has none). Before the first edge both are uninitialised (X in simulation).
    // (* keep *): the copies have equal D inputs; without it opt_merge folds them back into one flop
    // (same pattern as in_send_addr_arb_q / in_send_addr_control_q in l1d_mshr_entry, which the CB-2 netlist keeps as separate flops).
    // Worked example: a load hits way 2: hit_way_onehot = 0100, kind LSU -> s1_way_onehot = 0100; at the edge
    //   s2_write_way = 2 and every copy = 0100. A refill of MSHR entry 5: every s2_mshr_id copy = 0010_0000.
    //   Reset held with s2_write_way = 3: every copy = 1000.
    wire [WAYS-1:0]         s1_way_onehot;                       // 1 at s1_way, WAYS = 4 bits
    wire [WAYS-1:0]         s2_way_decoded;                      // decode of the s2_write_way flop (reset leg, check), 4 bits
    wire [MSHR_ENTRIES-1:0] s1_mshr_id_onehot;                       // decode of s1_mshr_id, MSHR_ENTRIES = 8 bits
    wire [MSHR_ENTRIES-1:0] s2_mshr_id_decoded;                      // decode of the s2_mshr_id flop (reset leg, check), 8 bits
    assign s1_way_onehot = (s1_kind == KIND_REFILL) ? refill_victim_onehot :
                           (s1_kind == KIND_MAINTENANCE)  ? walk_way_onehot : hit_way_onehot;   // the kind select of s1_way
    genvar decode_way_idx;                                       // loop variable: way
    generate
        for (decode_way_idx = 0; decode_way_idx < WAYS; decode_way_idx = decode_way_idx + 1) begin : g_way_decode
            wire [WAY_WIDTH-1:0] decode_way_number;                         // way number decode_way_idx, WAY_WIDTH = 2 bits
            assign decode_way_number                     = decode_way_idx;
            assign s2_way_decoded[decode_way_idx] = (s2_way == decode_way_number);
        end
    endgenerate
    genvar decode_entry_idx;                                     // loop variable: MSHR entry
    generate
        for (decode_entry_idx = 0; decode_entry_idx < MSHR_ENTRIES; decode_entry_idx = decode_entry_idx + 1) begin : g_mshr_id_decode
            wire [MSHR_ID_WIDTH-1:0] entry_number;                   // entry number decode_entry_idx, MSHR_ID_WIDTH = 3 bits
            assign entry_number                     = decode_entry_idx;
            assign s1_mshr_id_onehot[decode_entry_idx]  = (s1_mshr_id == entry_number);
            assign s2_mshr_id_decoded[decode_entry_idx] = (s2_mshr_id == entry_number);
        end
    endgenerate
    // ======================================================================
    // TIMING OPT (CB-4c, 2026-11-26): flop copies of the S2 kind decode and of s2_live (rule T-6)
    // ======================================================================
    // CB-3 ASAP7 run (200 ps): s2_kind[0] QN (fan-out 7, 47.3 ps) -> INV -> OR5 ("not live", 108.1 ps) -> OR5
    // (142.5 ps) -> S2 decision -> s2_rsp_valid -> lsu_response_valid -> merger FIFO: l1d_top -343.4 ps. In l1d_bank
    // alone the same decode (98.0 ps) and a 2-level buffer tree (138.3 ps) feed the store write select -> S3 AMO
    // mux -> l1d_ecc_enc -> data macro port_b_wr_data: -319.3 ps. l1d_bank_s2 now reads these flops instead:
    //   s2_kind_onehot_copy[k] = s2_valid && (s2_kind == k)                                  (4 bits, k = K_*)
    //   s2_live_copy[c]        = s2_valid && (s2_kind == KIND_LSU) && !s2_req[REQ_PF_BIT] && !s2_kill  (= s2_live)
    //   live copy c < GRANULES: write select of granule c (CB-6: also the store / refill byte selects of
    //   granule c in l1d_bank_s2, fan-out about 80, was 2); c = GRANULES: decision tree and data ECC flags;
    //   c = GRANULES + 1: ecc_tag_blocked, store_hit_wr, s3_amo_valid, train_now (fan-out 2 to 4 each).
    // Exact, cycle by cycle (s1_to_s2_proc below: s2_valid resets to 0; every other S2 flop holds in reset and
    // loads its S1 flop at every edge out of reset, with no enable):
    //   - rst = 0: s2_valid <= s1_valid, s2_kind <= s1_kind, s2_req <= s1_req, s2_kill <= s1_kill, and the copies
    //     load the same functions of the same S1 flops (s1_lsu = s1_valid && s1_kind == KIND_LSU, s1_refill,
    //     s1_maintenance_valid, s1_snp likewise; s1_pf = s1_req[REQ_PF_BIT]). S1 without a valid op: s1_valid = 0 -> every
    //     copy loads 0, and s2_valid = 0 makes every old decode 0;
    //   - rst = 1: s2_valid <= 0 and every copy <= 0; s2_kind / s2_req / s2_kill hold (X before their first load),
    //     but every old decode is ANDed with s2_valid = 0 (0 && X = 0), so it is 0 as well;
    //   - ghost (s1_kill = 1): kind bit KIND_LSU = 1 (as s2_lsu), live copies 0 (as s2_live); prefetch: the same.
    //   Before the first clock edge both sides are X; the check in l1d_bank_s2 runs only out of reset.
    // Only flops enter the D inputs: s1_valid, s1_kind, s1_req, s1_kill are registers of l1d_bank_r (s1_kill <=
    // r_kill, not late); one decode level and one AND. No S1 decision (s1_hit, refill_held) is folded in.
    // Worked example: a load of port 1 in S1 (valid, KIND_LSU, not a prefetch, not cancelled): at the edge
    //   s2_kind_onehot_copy = 0001 and all 10 live copies = 1. The same load cancelled in R (s1_kill = 1): 0001
    //   and all live copies 0. A refill token: 0010 and 0. A snoop: 1000 and 0. Reset: 0000 and 0.
    // TIMING OPT (2g5-2, 2026-12-03): the store read-modify-write selects of l1d_bank_s2 as distinct flops.
    // The test_dose_3 run of iteration 1 (ASAP7, 400 ps): u_bank_s1.s2_way_onehot_copy[45] -> 5 BUFx2 levels (158 ps)
    // -> way AND-OR -> l1d_ecc_enc -> data macro b_wdata[575]: -89.4 ps. The 12 way copies (and the 10 live copies)
    // have equal D inputs; with no keep attribute allowed (SYNTH_RULES S-1) synthesis merges them into ONE flop per
    // way with about 2300 loads. These flops have a different D each, so they stay separate:
    //   s2_new_byte_sel[b]   = live && be[b]             (old: s2_live_copy[g] &  s2_store_byte_en[b] in l1d_bank_s2)
    //   s2_keep_byte_sel[b]  = live && !be[b]            (old: s2_live_copy[g] & ~s2_store_byte_en[b])
    //   s2_keep_way_sel[g,w] = way_onehot[w] && !&be[g]  (old: s2_way_onehot_copy[g*WAYS+w] in the old-byte AND-OR)
    // Exact: the keep term of byte b is keep_byte_sel[b] & OR_w(keep_way_sel[g,w] & line_w[b]); when keep_byte_sel[b]
    // = 1, be[b] = 0, so !&be[g] = 1 and keep_way_sel[g,w] = way_onehot[w], the old select. When it is 0, both terms
    // are 0. live = s1_lsu && !s1_pf && !s1_kill, the D of s2_live_copy; be = s1_store_byte_en, the D of s2_store_byte_en.
    // Worked example: a 1-byte store at offset 9 hitting way 1: new_byte_sel = bit 9, keep_byte_sel = all but bit 9,
    //   keep_way_sel granule 1 = 0010 (bytes 8..15 not all enabled), every other granule 0010 too.
    wire                     s1_store_live;                      // 2g5-2: = the D of s2_live_copy (live CPU op, not PF, not cancelled)
    wire [GRANULES*WAYS-1:0] keep_way_sel_next;                  // 2g5-2: D of s2_keep_way_sel, 8*4 = 32 bits
    assign s1_store_live = s1_lsu && !s1_pf && !s1_kill;
    genvar keep_granule_idx;                                     // 2g5-2: loop variable: granule
    generate
        for (keep_granule_idx = 0; keep_granule_idx < GRANULES; keep_granule_idx = keep_granule_idx + 1) begin : g_keep_way_sel
            assign keep_way_sel_next[keep_granule_idx*WAYS +: WAYS] =                                    // WAYS = 4 bits
                   s1_way_onehot & {WAYS{~&s1_store_byte_en[keep_granule_idx*WRITE_DATA_BYTES +: WRITE_DATA_BYTES]}};   // 8 bytes
        end
    endgenerate
    always @(posedge clk) begin : onehot_copy_proc
        if (rst) begin
            s2_way_onehot_copy <= {S2_WAY_COPIES{s2_way_decoded}};   // reset: follow the held s2_write_way
            s2_mshr_id_onehot_copy <= {GRANULES{s2_mshr_id_decoded}};        // reset: follow the held s2_mshr_id
            // CB-4c: s2_valid resets to 0, so every decode of it is 0
            s2_kind_onehot_copy[KIND_LSU]    <= 1'b0;
            s2_kind_onehot_copy[KIND_REFILL] <= 1'b0;
            s2_kind_onehot_copy[KIND_MAINTENANCE]  <= 1'b0;
            s2_kind_onehot_copy[KIND_SNOOP]  <= 1'b0;
            s2_live_copy                  <= {S2_LIVE_COPIES{1'b0}};   // S2_LIVE_COPIES = 10 bits
            s2_new_byte_sel               <= {LINE_BYTES{1'b0}};       // 2g5-2: s2_live = 0 in reset, LINE_BYTES = 64 bits
            s2_keep_byte_sel              <= {LINE_BYTES{1'b0}};       // 2g5-2: 64 bits
            s2_keep_way_sel               <= {(GRANULES*WAYS){1'b0}};  // 2g5-2: read only behind s2_keep_byte_sel = 0, 32 bits
        end else begin
            s2_way_onehot_copy <= {S2_WAY_COPIES{s1_way_onehot}};    // = decode of s2_write_way after this edge
            s2_mshr_id_onehot_copy <= {GRANULES{s1_mshr_id_onehot}};         // = decode of s2_mshr_id after this edge
            // CB-4c: bit k = s1_valid && (s1_kind == k) = s2_valid && (s2_kind == k) after this edge
            s2_kind_onehot_copy[KIND_LSU]    <= s1_lsu;                 // s1_valid && (s1_kind == KIND_LSU)
            s2_kind_onehot_copy[KIND_REFILL] <= s1_refill;              // s1_valid && (s1_kind == KIND_REFILL)
            s2_kind_onehot_copy[KIND_MAINTENANCE]  <= s1_maintenance_valid;               // s1_valid && (s1_kind == KIND_MAINTENANCE)
            s2_kind_onehot_copy[KIND_SNOOP]  <= s1_snp;                 // s1_valid && (s1_kind == KIND_SNOOP)
            // CB-4c: = s2_valid && s2_kind == KIND_LSU && !s2_req[REQ_PF_BIT] && !s2_kill (s2_live) after this edge
            s2_live_copy                  <= {S2_LIVE_COPIES{s1_lsu && !s1_pf && !s1_kill}};
            // 2g5-2: the store merge selects as flops, each with its own D (no two equal, so no tool merges them)
            s2_new_byte_sel               <= {LINE_BYTES{s1_store_live}} &  s1_store_byte_en;   // 64 bits
            s2_keep_byte_sel              <= {LINE_BYTES{s1_store_live}} & ~s1_store_byte_en;   // 64 bits
            s2_keep_way_sel               <= keep_way_sel_next;                                 // 32 bits
        end
    end // always onehot_copy_proc

    // ======================================================================
    // S1 -> S2 registers
    // ======================================================================
    always @(posedge clk) begin : s1_to_s2_proc
        if (rst) begin
            s2_valid <= 1'b0;
        end else begin
            s2_valid       <= s1_valid;
            s2_kind        <= s1_kind;
            s2_seat        <= s1_seat;
            s2_req         <= s1_req;
            s2_mshr_id         <= s1_mshr_id;
            s2_line_addr        <= s1_line_addr;
            s2_snp_inv        <= s1_snp_inv;
            s2_snp_id         <= s1_snp_id;
            s2_hit         <= s1_hit;
            s2_sc_fail      <= s1_sc_fail;
            s2_snp_hit     <= s1_snp && tag_hit;
            s2_snp_hands_data        <= snp_hands_data;
            s2_way         <= s1_way;
            s2_token_held        <= refill_held || maintenance_held;
            s2_refill_is_swap        <= install_is_swap;
            s2_kill        <= s1_kill;
            s2_load_words       <= s1_load_words;
            s2_lines       <= s1_lines;
            s2_store_byte_en       <= s1_store_byte_en;
            s2_store_line_data      <= store_line_data;
            s2_victim_wb_pend      <= s1_maintenance_valid;
            s2_tag_hit     <= s1_lsu && s1_cacheable && tag_hit;
            s2_pf_hit      <= pf_demand_hit;
            s2_data_syndrome   <= data_syndrome;
            s2_data_granule_correctable    <= data_granule_correctable;
            s2_data_way_correctable     <= data_way_correctable;
            s2_data_way_uncorrectable     <= data_way_uncorrectable;
            s2_stored_check <= s1_stored_check;                  // CB-6: same edge and same hold in reset as the syndromes
            s2_tag_syndrome    <= tag_syndrome;
            s2_tag_correctable_raw     <= tag_correctable_raw;
            s2_tag_correctable      <= tag_correctable;
            s2_tag_uncorrectable      <= tag_uncorrectable;
            s2_tag_blocked <= s1_lsu && !s1_kill && !s1_pf && tag_err_any;
            s2_tags        <= s1_tags;
            if (s1_maintenance_valid) begin
                s2_victim_valid  <= walk_dirty;
                s2_victim_dirty  <= 1'b1;
                s2_victim_shared <= 1'b0;
                s2_victim_line_addr   <= walk_line_addr;
                s2_victim_vc_slot    <= vc_free_slot;
            end else begin
                s2_victim_valid  <= victim_valid;
                s2_victim_dirty  <= victim_dirty;
                s2_victim_shared <= (victim_state == STATE_SHARED);
                s2_victim_line_addr   <= victim_line_addr;
                s2_victim_vc_slot    <= refill_vc_slot;
            end
        end
    end // always s1_to_s2_proc

// ---- simulation-only trace (compiled only when L1D_DEBUG is defined): the S1 lookup of each operation ----

endmodule

`default_nettype wire
`endif // L1D_BANK_S1_V
