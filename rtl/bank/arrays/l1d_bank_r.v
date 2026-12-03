// ============================================================================
// l1d_bank_r.v  -  bank stage R: the tag and data SRAMs (coded words), the ECC encoders of the write path (CB-6: 8 on the
//                  S3 AMO line; 2g5-2: the S2 store / refill line comes encoded from l1d_bank_s2), the R check of a fresh request, the R -> S1 registers
// ============================================================================
// IN SIMPLE WORDS
//   The granted operation's set was sent to the SRAMs in stage G (l1d_bank_s0). In stage R the SRAMs give back the coded
//   tags of all 4 ways (l1d_tag_array, 57 bits each: 50 tag + 7 check bits) and the coded lines of all 4 ways
//   (l1d_data_array, 576 bits each: 512 data + 64 check bits). Their outputs go straight into flip-flops at the end of R
//   (s1_coded_tags, s1_coded_lines): no logic between the SRAM and the flop, so the slow SRAM read has the whole cycle.
//   The SRAM WRITE port is also here: Stage 2 writes a refill line, a store's merged line or an ECC-corrected line (cache_v6),
//   Stage 3 an AMO's line. 2g5-2: the S2 store / refill line comes with its check bits (encoded in l1d_bank_s2 in front of
//   the way select), the S3 AMO line gets them from 8 encoders (l1d_ecc_enc); the scrub word's check bits come from u_s2 (s2_scrub_check, from the stored check bits, no encoder).
//   One AND-OR per pin selects AMO > scrub > store / refill. A written tag gets its 7 check bits.
//   THE R CHECK (cache_v6, PLAN_v6 3.5): a request that issued FRESH (in its arrival cycle, on trust) is cancelled here when
//   (1) its tracker entry has a dependency bit set (an older request of its set where one of the two writes), or (2) a store
//   or AMO wrote its set at the very SRAM edge of its read (read-first: it got the old line), or (3) an AMO writes its set
//   now in S3. It runs on as a ghost (s1_kill) that changes nothing; at S2 its entry goes back to READY. A booked (non-fresh)
//   request is never cancelled: its dependencies were 0 when it was booked.
//
//   sram_read_set (stage G) --> tag SRAMs (4 ways) --> s1_coded_tags (register, to S1)
//                   --> data SRAMs (4 ways) --> s1_coded_lines    (register, to S1)
//   r_* registers ------------------------------------> s1_* registers (to S1) + s1_kill (R check)
//   write port (CB-6): store / refill line + check (S2, 2g5-2) --+
//                      AMO line (S3)            --> 8 encoders --+--> AND-OR per pin --> data SRAM
//                      ECC fix line + its check bits (S2) -------+
//                      refill / ECC fix tag + check (S2, 2g5-3) --> tag SRAM
//
// STAGE / CYCLE
//   Cycle c0+1 of a hit. Inputs: the grant and set (combinational from stage G), the r_* registers, the dependency bits of the
//   entry in R (flops of the tracker), the write data of S2 / S3 (combinational in their cycle). Outputs: only registers.
//   Estimated depth of the R check: deps OR (2) + 6-bit set compares (3) + OR (1) + AND (1) = 7 levels into s1_kill.
//
// INSTANTIATED BY
//   l1d_bank, instance u_r (one per bank).
//
// PARAMETERS
//   `L1D_PARAMS   all cache parameters (l1d_defines.vh); used here: SETS (64), WAYS (4), LINE_BYTES (64), HAS_ECC and the
//                 widths of l1d_fields.vh (TAG_WIDTH 50, CODED_TAG_WIDTH 57, LINE_WIDTH 512, CODED_LINE_WIDTH 576, INDEX_WIDTH 6, WAY_WIDTH 2, REQ_WIDTH 148, ...)
//   BANK_ID       default 0: number of this bank (debug messages only)
//
// PORTS (name, direction, width at the defaults, meaning)
//   clk, rst                     in   1      clock; synchronous reset, active high
//   sram_read_en, sram_read_set               in   1/6    stage G reads the SRAMs; the set they read
//   r_valid ... r_snp_id            in   regs   the Stage R registers (from l1d_bank_s0); r_seat = tracker entry, r_fresh_issue = fresh issue
//   r_seat_dependencies                       in   8      the dependency bits of the entry in R (tracker flops): any set = cancel a fresh op
//   s2_refill_install                    in   1      S2 installs a refill: write its line and its tag in way s2_write_way, set of s2_line_addr
//   s2_line_wr                     in   1      S2 writes a line in way s2_write_way: a store's merged line, or an ECC-corrected line
//   s2_tag_scrub_wr                in   1      S2 writes an ECC-corrected tag in way s2_write_way (cache_v6)
//   s2_write_way, s2_line_addr              in   2/58   way and line address of the S2 write
//   s2_write_way_onehot                in   4      (CB-3) the same way, one-hot (from u_s2; SRAM write enables)
//   s2_store_or_refill_line      in   512    (CB-6) the S2 store / refill line (never the scrub line)
//   s2_store_or_refill_check     in   64     (2g5-2) its check bits, encoded in u_s2 per source and way (no encoder here)
//   s2_scrub_line                   in   512    (CB-6) the corrected line of a scrub (u_s2)
//   s2_scrub_check               in   64     (CB-6) its check bits, from the stored ones (u_s2)
//   s2_scrub_granule_mask         in   8      (CB-6) 1 = the S2 write is a scrub (= ecc_data_scrub), per granule
//   s2_write_tag                 in   50     the tag S2 writes (the refill's tag, or the corrected tag)
//   s2_write_tag_check           in   7      (2g5-3) its check bits, encoded in u_s2 (the scrub fix per way before the way pick)
//   s3_amo_valid, s3_way, s3_line_addr    in   1/2/58 S3 AMO write: way and line
//   s3_merged_line                    in   512    the AMO's merged line
//   s1_valid ... s1_snp_id, s1_kill out  regs   the S1 registers (fields of the operation now in S1); s1_kill = cancelled
//   s1_coded_tags                  out  228    the coded tags of all ways (registered SRAM output), WAYS*CODED_TAG_WIDTH = 4*57 bits
//   s1_coded_lines                     out  2304   the coded lines of all ways (registered SRAM output), WAYS*CODED_LINE_WIDTH = 4*576 bits
//   s1_store_byte_en               out  64     2g5-1: the store byte enables of s1_req, made in R from r_req and registered with it
//                                              (the same function of the same packet bits that S1 used to compute; S1 now only copies it)
//
// WORKED EXAMPLE (a fresh load, the same set was written by a store in S2 one cycle earlier)
//   c0  : the store is in S2 and writes its line (s2_line_wr = 1); the load issues fresh and its SRAM read starts.
//   c0+1: last_write_valid_q = 1 and last_write_set_q = the store's set = r_set -> last_write_hit = 1 -> r_kill = 1: the read data may be the old
//         line, so s1_kill = 1 at the edge. In S2 the load gives s2_action_code = ACTION_NONE with s2_kill: its entry goes back to
//         READY, it is booked again and then reads the new line.
// ============================================================================
`ifndef L1D_BANK_R_V
`define L1D_BANK_R_V
`default_nettype none
`include "l1d_defines.vh"

module l1d_bank_r #(
    `L1D_PARAMS,                                       // all cache parameters (l1d_defines.vh)
    parameter BANK_ID = 0                              // default 0: number of this bank (debug messages only)
) (
    clk, rst,
    sram_read_en, sram_read_set,
    r_valid, r_kind, r_seat, r_req, r_fresh_issue, r_mshr_id, r_line_addr, r_maintenance_way, r_maintenance_is_flush, r_snp_inv, r_snp_id,
    r_seat_dependencies,
    s2_refill_install, s2_line_wr, s2_tag_scrub_wr, s2_write_way, s2_write_way_onehot, s2_line_addr,
    s2_store_or_refill_line, s2_store_or_refill_check, s2_scrub_line, s2_scrub_check, s2_scrub_granule_mask, s2_write_tag, s2_write_tag_check,
    s3_amo_valid, s3_way, s3_line_addr, s3_merged_line,
    s1_valid, s1_kind, s1_seat, s1_req, s1_mshr_id, s1_line_addr, s1_maintenance_way, s1_maintenance_is_flush, s1_snp_inv, s1_snp_id, s1_kill,
    s1_coded_tags, s1_coded_lines, s1_store_byte_en
);
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"
    localparam SCRUB_CHECK_WIDTH = GRANULES * (DATA_HAMMING_WIDTH + 1);      // CB-6: default 64 bits: scrub check bits of a line (also without
                                                                 // ECC; same value in l1d_bank_s2, l1d_bank)

    // ======================================================================
    // Ports
    // ======================================================================
    input  wire                        clk;                      // clock: all registers change on its rising edge
    input  wire                        rst;                      // synchronous reset, active high
    // ---- the grant of stage G ----
    input  wire                        sram_read_en;                  // the SRAMs read this cycle
    input  wire [INDEX_WIDTH-1:0]          sram_read_set;                    // the set they read, INDEX_WIDTH = 6 bits
    // ---- the Stage R registers (from l1d_bank_s0) ----
    input  wire                        r_valid;                  // Stage R holds an operation
    input  wire [1:0]                  r_kind;                   // its kind (KIND_LSU, KIND_REFILL, KIND_MAINTENANCE, KIND_SNOOP)
    input  wire [SEAT_IDX_WIDTH-1:0]           r_seat;                   // its tracker entry, SEAT_IDX_WIDTH = 3 bits
    input  wire [REQ_WIDTH-1:0]            r_req;                    // its request packet, REQ_WIDTH = 148 bits
    input  wire                        r_fresh_issue;                   // the CPU request issued fresh (R check applies)
    input  wire [MSHR_ID_WIDTH-1:0]        r_mshr_id;                    // MSHR entry of a refill token, 3 bits
    input  wire [LINE_ADDR_WIDTH-1:0]      r_line_addr;                   // its line address, LINE_ADDR_WIDTH = 58 bits
    input  wire [WAY_WIDTH-1:0]            r_maintenance_way;                   // way of a flush/clean token, WAY_WIDTH = 2 bits
    input  wire                        r_maintenance_is_flush;                    // operation of a flush/clean token
    input  wire                        r_snp_inv;                   // snoop: 1 = invalidate
    input  wire [SNP_BUF_IDX_WIDTH-1:0]         r_snp_id;                    // snoop buffer entry, 1 bit
    input  wire [TRACKER_ENTRIES-1:0]      r_seat_dependencies;                   // dependency bits of the entry in R, TRACKER_ENTRIES = 8 bits
    // ---- the write port (S2 and S3) ----
    input  wire                        s2_refill_install;                // S2 installs a refill (line + tag)
    input  wire                        s2_line_wr;                 // S2 writes a line (store merge or ECC fix)
    input  wire                        s2_tag_scrub_wr;            // S2 writes a corrected tag (ECC fix)
    input  wire [WAY_WIDTH-1:0]            s2_write_way;                   // way of the S2 write, 2 bits (CB-3: debug / check only)
    input  wire [WAYS-1:0]             s2_write_way_onehot;            // CB-3: the same way, one-hot (= decode of s2_write_way), WAYS = 4 bits
    input  wire [LINE_ADDR_WIDTH-1:0]      s2_line_addr;                  // line address of the operation in S2, 58 bits
    input  wire [LINE_WIDTH-1:0]           s2_store_or_refill_line;  // CB-6: the S2 store / refill line (never the scrub line), 512 bits
    input  wire [SCRUB_CHECK_WIDTH-1:0]    s2_store_or_refill_check; // 2g5-2: its check bits, encoded in u_s2 (0 without ECC), 64 bits
    input  wire [LINE_WIDTH-1:0]           s2_scrub_line;               // CB-6: the corrected line of a scrub (u_s2), 512 bits
    input  wire [SCRUB_CHECK_WIDTH-1:0]    s2_scrub_check;           // CB-6: its check bits, from the stored ones (u_s2), 64 bits
    input  wire [GRANULES-1:0]         s2_scrub_granule_mask;     // CB-6: 1 = the S2 write is a scrub (= ecc_data_scrub), per granule, 8 bits
    input  wire [TAG_WIDTH-1:0]            s2_write_tag;             // the tag S2 writes, TAG_WIDTH = 50 bits
    input  wire [TAG_HAMMING_WIDTH:0]      s2_write_tag_check;       // 2g5-3: its check bits, encoded in u_s2 (0 without ECC), 7 bits
    input  wire                        s3_amo_valid;                 // S3 holds an AMO hit: it writes its line
    input  wire [WAY_WIDTH-1:0]            s3_way;                   // its way, 2 bits
    input  wire [LINE_ADDR_WIDTH-1:0]      s3_line_addr;                  // its line address, 58 bits
    input  wire [LINE_WIDTH-1:0]           s3_merged_line;                // the old line with the AMO result in place, 512 bits
    // ---- the S1 registers (R -> S1) ----
    output reg                         s1_valid;                 // stage S1 holds an operation
    output reg  [1:0]                  s1_kind;                  // its kind
    output reg  [SEAT_IDX_WIDTH-1:0]           s1_seat;                  // its tracker entry, 3 bits
    output reg  [REQ_WIDTH-1:0]            s1_req;                   // its request packet, 148 bits
    output reg  [MSHR_ID_WIDTH-1:0]        s1_mshr_id;                   // MSHR entry of the refill token, 3 bits
    output reg  [LINE_ADDR_WIDTH-1:0]      s1_line_addr;                  // its line address, 58 bits
    output reg  [WAY_WIDTH-1:0]            s1_maintenance_way;                  // way of the flush/clean token, 2 bits
    output reg                         s1_maintenance_is_flush;                   // operation of the flush/clean token (0 clean, 1 flush)
    output reg                         s1_snp_inv;                  // snoop: 1 = invalidate
    output reg  [SNP_BUF_IDX_WIDTH-1:0]         s1_snp_id;                   // snoop buffer entry, 1 bit
    output reg                         s1_kill;                  // a fresh request that was cancelled in R (ghost)
    output reg  [WAYS*CODED_TAG_WIDTH-1:0]     s1_coded_tags;              // the coded tags of all ways, WAYS*CODED_TAG_WIDTH = 228 bits
    output reg  [WAYS*CODED_LINE_WIDTH-1:0]     s1_coded_lines;                 // the coded lines of all ways, WAYS*CODED_LINE_WIDTH = 2304 bits
    output reg  [LINE_BYTES-1:0]           s1_store_byte_en;           // 2g5-1: store byte enables of s1_req (made in R), LINE_BYTES = 64 bits

    // set numbers of the S2 and S3 writes and of the op in R
    wire [INDEX_WIDTH-1:0] s2_write_set;                                   // set of the S2 write, 6 bits
    wire [INDEX_WIDTH-1:0] s3_amo_set;                                   // set of the S3 AMO write, 6 bits
    wire [INDEX_WIDTH-1:0] r_set;                                    // set of the op in R, 6 bits
    assign s2_write_set = s2_line_addr[LINE_ADDR_SET_LSB +: INDEX_WIDTH];
    assign s3_amo_set = s3_line_addr[LINE_ADDR_SET_LSB +: INDEX_WIDTH];
    assign r_set  = r_line_addr[LINE_ADDR_SET_LSB +: INDEX_WIDTH];

    // ======================================================================
    // Write path: the line (S3 AMO first, else S2) and its check bits; the tag and its check bits
    // ======================================================================
    wire                   data_wr;                              // some line is written this cycle
    wire [WAY_WIDTH-1:0]       data_wr_way;                          // its way, 2 bits (CB-3: debug / check only)
    wire [WAYS-1:0]        data_wr_way_onehot;                   // CB-3: its way, one-hot (= decode of data_wr_way), 4 bits
    wire [WAYS-1:0]        s3_way_onehot;                        // CB-3: decode of the s3_way flop, 4 bits
    wire [INDEX_WIDTH-1:0]     data_wr_set;                          // its set, 6 bits
    wire [LINE_WIDTH-1:0]      data_wr_line;                         // the line, 512 bits
    wire [LINE_ECC_WIDTH-1:0]  data_wr_check;                        // its check bits, 8 granules x 8 = 64 bits (0 wide without ECC)
    wire [CODED_LINE_WIDTH-1:0]     data_wr_word;                         // the coded line, 576 bits
    assign data_wr      = s2_refill_install || s2_line_wr || s3_amo_valid;
    assign data_wr_way  = s3_amo_valid ? s3_way : s2_write_way;
    // TIMING OPT (CB-3, 2026-11-26), part c: the SRAM write enables use the one-hot way: the S2 way from
    // u_s2's control copy (not the 2300-load s2_write_way flops), the S3 way decoded from its own flop.
    // = decode(data_wr_way) in every cycle. Worked example: AMO in S3, way 3 -> 1000; else a store hit
    // in way 1 -> s2_write_way_onehot = 0010.
    assign data_wr_way_onehot = s3_amo_valid ? s3_way_onehot : s2_write_way_onehot;
    assign data_wr_set  = s3_amo_valid ? s3_amo_set : s2_write_set;
    // TIMING OPT (CB-6, 2026-11-28): three sources per granule, one AND-OR level in front of the pins. The AMO word
    // has priority as before (s3_amo_valid; an S2 write in the same cycle is a bubble error, checked below), then the
    // scrub word (s2_scrub_line + s2_scrub_check), else the store / refill word and its encoded check bits.
    // Same word as before on every write (docs/CB6_DESIGN.md section 6). Worked example: store hit, no AMO in S3:
    //   amo 0, write_fix 0 -> store_or_refill_granule_sel = 1 for every granule -> the store line and its encoder.
    wire [GRANULES-1:0] scrub_granule_sel;                         // CB-6: granule g takes the scrub word (no AMO write), 8 bits
    wire [GRANULES-1:0] store_or_refill_granule_sel;             // CB-6: granule g takes the store / refill word (no AMO, no scrub), 8 bits
    assign scrub_granule_sel             = {GRANULES{~s3_amo_valid}} &  s2_scrub_granule_mask;
    assign store_or_refill_granule_sel = {GRANULES{~s3_amo_valid}} & ~s2_scrub_granule_mask;
    genvar write_granule_idx;                                    // CB-6: loop variable: granule
    generate
        for (write_granule_idx = 0; write_granule_idx < GRANULES; write_granule_idx = write_granule_idx + 1) begin : g_write_line
            assign data_wr_line[write_granule_idx*GRANULE_DATA_WIDTH +: GRANULE_DATA_WIDTH] =                              // GRANULE_DATA_WIDTH = 64 bits
                   ({GRANULE_DATA_WIDTH{s3_amo_valid}}                                     & s3_merged_line[write_granule_idx*GRANULE_DATA_WIDTH +: GRANULE_DATA_WIDTH])  |
                   ({GRANULE_DATA_WIDTH{scrub_granule_sel[write_granule_idx]}}             & s2_scrub_line[write_granule_idx*GRANULE_DATA_WIDTH +: GRANULE_DATA_WIDTH]) |
                   ({GRANULE_DATA_WIDTH{store_or_refill_granule_sel[write_granule_idx]}} & s2_store_or_refill_line[write_granule_idx*GRANULE_DATA_WIDTH +: GRANULE_DATA_WIDTH]);
        end
    endgenerate
    wire                   tag_wr;                               // a tag is written this cycle
    wire [WAYS-1:0]        tag_wr_way_onehot;                               // one-hot way of that write, WAYS = 4 bits
    wire [TAG_ECC_WIDTH-1:0]   tag_wr_check;                         // its check bits, 7 bits (0 wide without ECC)
    wire [CODED_TAG_WIDTH-1:0]     tag_wr_word;                          // the coded tag, 57 bits
    assign tag_wr = s2_refill_install || s2_tag_scrub_wr;
    genvar way_idx;                                                   // loop variable: way whose write enable is built
    generate
        for (way_idx = 0; way_idx < WAYS; way_idx = way_idx + 1) begin : g_write_way_decode
            wire [WAY_WIDTH-1:0] write_way_number;                   // CB-3: way number gw, WAY_WIDTH = 2 bits
            assign write_way_number  = way_idx;
            assign s3_way_onehot[way_idx] = (s3_way == write_way_number);   // CB-3
            assign tag_wr_way_onehot[way_idx]        = tag_wr && s2_write_way_onehot[way_idx];      // CB-3: was tag_wr && (s2_write_way == gw)
        end
    endgenerate
    generate
        if (HAS_ECC != 0) begin : g_ecc_enc
            // CB-6: per 64-bit granule two encoders (store / refill line, AMO line) and the check AND-OR; one for the tag
            genvar encode_granule_idx;                           // loop variable: granule (was ge)
            for (encode_granule_idx = 0; encode_granule_idx < GRANULES; encode_granule_idx = encode_granule_idx + 1) begin : g_encode_granule
                wire [DATA_ECC_WIDTH-1:0] store_or_refill_granule_check; // CB-6: enc(store / refill granule), DATA_ECC_WIDTH = 8 bits
                wire [DATA_ECC_WIDTH-1:0] amo_granule_check;            // CB-6: enc(AMO granule), 8 bits
                // TIMING OPT (2g5-2, 2026-12-03): the store / refill check bits come encoded from u_s2, where the encoders sit
                // in front of the late way and live selects (ECC is linear); the same 8 bits as enc(s2_store_or_refill_line granule)
                assign store_or_refill_granule_check = s2_store_or_refill_check[encode_granule_idx*DATA_ECC_WIDTH +: DATA_ECC_WIDTH];
                l1d_ecc_enc #(.DATA_WIDTH(GRANULE_DATA_WIDTH), .HAMMING_WIDTH(DATA_HAMMING_WIDTH)) u_amo_ecc_enc (                  // CB-6: new
                    .data  (s3_merged_line[encode_granule_idx*GRANULE_DATA_WIDTH +: GRANULE_DATA_WIDTH]),
                    .check_bits (amo_granule_check)
                );
                assign data_wr_check[encode_granule_idx*DATA_ECC_WIDTH +: DATA_ECC_WIDTH] =                    // 8 bits
                       ({DATA_ECC_WIDTH{s3_amo_valid}}                                       & amo_granule_check) |
                       ({DATA_ECC_WIDTH{scrub_granule_sel[encode_granule_idx]}}             & s2_scrub_check[encode_granule_idx*DATA_ECC_WIDTH +: DATA_ECC_WIDTH]) |
                       ({DATA_ECC_WIDTH{store_or_refill_granule_sel[encode_granule_idx]}} & store_or_refill_granule_check);
            end
            // 2g5-3: the tag check bits come encoded from u_s2 (= enc(s2_write_tag), the scrub fix and encoder per way there)
            assign tag_wr_check = s2_write_tag_check[TAG_ECC_WIDTH-1:0];
            assign data_wr_word = {data_wr_check, data_wr_line};
            assign tag_wr_word  = {tag_wr_check, s2_write_tag};
        end else begin : g_no_ecc_enc
            assign data_wr_word = data_wr_line;
            assign tag_wr_word  = s2_write_tag;
        end
    endgenerate

    // ======================================================================
    // Tag array: read at the grant (all ways), output REGISTERED at the end of R; written in S2 (refill tag, ECC-corrected tag)
    // ======================================================================
    wire [WAYS*CODED_TAG_WIDTH-1:0] r_coded_tags;                              // SRAM outputs in Stage R, 228 bits
    l1d_tag_array #(.SETS(SETS), .WAYS(WAYS), .CODED_TAG_WIDTH(CODED_TAG_WIDTH), .INDEX_WIDTH(INDEX_WIDTH)) u_tag_array (
        .clk              (clk),
        .read_enable      (sram_read_en),
        .read_set_index   (sram_read_set),
        .way_write_enable (tag_wr_way_onehot),
        .write_set_index  (s2_write_set),
        .write_word       (tag_wr_word),
        .read_words_flat  (r_coded_tags)
    );

    // ======================================================================
    // Data array: one SRAM per way, read at the grant (all ways), output REGISTERED at the end of R; written from flops in S2 / S3
    // ======================================================================
    wire [WAYS*CODED_LINE_WIDTH-1:0] r_coded_lines;                             // SRAM outputs in Stage R, 2304 bits
    l1d_data_array #(.SETS(SETS), .WAYS(WAYS), .CODED_LINE_WIDTH(CODED_LINE_WIDTH), .INDEX_WIDTH(INDEX_WIDTH), .WAY_WIDTH(WAY_WIDTH)) u_data_array (
        .clk               (clk),
        .read_enable       (sram_read_en),
        .read_set_index    (sram_read_set),
        .write_enable      (data_wr),
        .write_way         (data_wr_way),
        .write_way_onehot  (data_wr_way_onehot),                 // CB-3
        .write_set_index   (data_wr_set),
        .write_word        (data_wr_word),
        .read_words_flat   (r_coded_lines)
    );

    // ======================================================================
    // The R check of a fresh CPU request (PLAN_v6 3.5)
    // ======================================================================
    wire r_lsu;                                                  // the op in R is a CPU request (or a prefetch)
    wire r_fresh_cpu;                                            // ... a fresh, tracked CPU request (the check applies)
    assign r_lsu       = r_valid && (r_kind == KIND_LSU);
    assign r_fresh_cpu = r_lsu && r_fresh_issue && !r_req[REQ_PF_BIT];
    // (2) a write to the set at the SRAM edge of the read (read-first: the old line came back): a store / ECC fix (S2) or an AMO (S3)
    //     wrote at the end of the grant cycle; (3) an AMO writes the set now in S3 (the read is done, the data is stale)
    reg                last_write_valid_q;                               // in the previous cycle a line of this bank was written ...
    reg  [INDEX_WIDTH-1:0] last_write_set_q;                                 // ... in this set, 6 bits
    always @(posedge clk) begin : last_write_proc
        if (rst) last_write_valid_q <= 1'b0;
        else     last_write_valid_q <= data_wr;
        last_write_set_q <= data_wr_set;
    end // always last_write_proc
    wire last_write_hit;                                                 // the set was written at the edge of this op's read
    wire amo_write_hit;                                                // an AMO writes the set now
    wire dependency_hit;                                               // the entry waits for an older request of its set
    wire r_kill;                                                 // the fresh request is cancelled
    assign last_write_hit   = last_write_valid_q && (last_write_set_q == r_set);
    assign amo_write_hit  = s3_amo_valid && (s3_amo_set == r_set);
    assign dependency_hit = |r_seat_dependencies;
    assign r_kill   = r_fresh_cpu && (dependency_hit || last_write_hit || amo_write_hit);

    // ======================================================================
    // 2g5-1 (timing, no function change): the store byte enables of the request, made here in R from r_req (a flop)
    // instead of in S1 from s1_req. Same formula as S1 had: byte b is written when the access is a whole line, or when
    // offset <= b < offset + (1 << size). s1_store_byte_en loads in the same cycles as s1_req (every cycle out of reset,
    // both hold in reset), so s1_store_byte_en is always this function of s1_req. Why: in S1 the offset bits drive about
    // 60 loads (load word select, store shifter) and the adder sat behind that buffer chain (-102 ps at 400 ps).
    // Example: offset 6, size 1 (2 bytes) -> end byte 8 -> bytes 6 and 7 enabled.
    // ======================================================================
    wire [OFFSET_WIDTH-1:0]      r_byte_offset;                          // byte offset of the access in the line, OFFSET_WIDTH = 6 bits
    wire [ACCESS_SIZE_WIDTH-1:0] r_access_size;                          // access size code 0 .. 3 (1, 2, 4, 8 bytes), ACCESS_SIZE_WIDTH = 2 bits
    wire                         r_whole_line;                           // a whole-line VPU access
    reg  [OFFSET_WIDTH:0]        r_access_bytes;                         // bytes of the access: 1, 2, 4 or 8, OFFSET_WIDTH+1 = 7 bits
    reg  [OFFSET_WIDTH:0]        r_access_end_byte;                      // first byte after the access = offset + bytes = 1 .. 71, 7 bits
    reg  [LINE_BYTES-1:0]        r_store_byte_en;                        // byte enables of the store, LINE_BYTES = 64 bits
    integer                      byte_en_idx;                            // loop variable: byte of the line
    assign r_byte_offset = r_req[REQ_ADDR_LSB +: OFFSET_WIDTH];
    assign r_access_size = r_req[REQ_SIZE_LSB +: ACCESS_SIZE_WIDTH];
    assign r_whole_line  = r_req[REQ_WHOLE_LINE_BIT];
    always @* begin : store_byte_en_proc
        r_access_bytes    = {{OFFSET_WIDTH{1'b0}}, 1'b1} << r_access_size;        // 1 << size in OFFSET_WIDTH+1 = 7 bits
        r_access_end_byte = {1'b0, r_byte_offset} + r_access_bytes;               // 7-bit sum, at most 63 + 8 = 71 < 128 (never wraps)
        for (byte_en_idx = 0; byte_en_idx < LINE_BYTES; byte_en_idx = byte_en_idx + 1)
            r_store_byte_en[byte_en_idx] = r_whole_line || ((byte_en_idx >= r_byte_offset) && (byte_en_idx[OFFSET_WIDTH:0] < r_access_end_byte));   // byte_en_idx = 0 .. 63 fits 7 bits
    end // always store_byte_en_proc

    // ======================================================================
    // R -> S1 registers (the SRAM outputs are registered here: no logic between the SRAM and these flops)
    // ======================================================================
    always @(posedge clk) begin : r_to_s1_proc
        if (rst) begin
            s1_valid <= 1'b0;
        end else begin
            s1_valid    <= r_valid;
            s1_kind     <= r_kind;
            s1_seat     <= r_seat;
            s1_req      <= r_req;
            s1_mshr_id      <= r_mshr_id;
            s1_line_addr     <= r_line_addr;
            s1_maintenance_way     <= r_maintenance_way;
            s1_maintenance_is_flush      <= r_maintenance_is_flush;
            s1_snp_inv     <= r_snp_inv;
            s1_snp_id      <= r_snp_id;
            s1_kill     <= r_kill;
            s1_coded_tags <= r_coded_tags;
            s1_coded_lines    <= r_coded_lines;
            s1_store_byte_en  <= r_store_byte_en;     // 2g5-1: with s1_req
        end
    end // always r_to_s1_proc

// ---- simulation checks (always on): a booked (non-fresh) request must never see a hazard here; an S2 and an S3 write never meet ----

endmodule

`default_nettype wire
`endif // L1D_BANK_R_V
