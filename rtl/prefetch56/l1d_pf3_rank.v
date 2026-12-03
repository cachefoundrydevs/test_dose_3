// ==========================================================================
// l1d_pf3_rank.v - S3 of the prefetch system: per bank the highest-rank
//                  request (stride > stream > SMS), hold, duplicates, SMS
//                  bank credits, and the output register pf_req_*
// ==========================================================================
// IN SIMPLE WORDS : each prefetcher offers at most one request per cycle.
//   For every bank this block sends the best offer for that bank (rule
//   SH-1: stride first, then stream, then SMS), if the bank's prefetch
//   register has room. An offer that loses waits here ("held") and tries
//   again, at most PF_HOLD_MAX decision cycles in total, then it is
//   dropped. An offer for the same line as a higher-rank offer is
//   dropped at once (duplicate). A newer stride offer replaces a held
//   stride offer (the stride's "newest first" rule); stream and SMS only
//   offer when their place is empty, so their offers are never replaced.
//   SMS requests also need a bank credit: at most CREDIT_PER_BANK SMS
//   requests per bank wait for their feedback (as the SMS expander did).
//
// STAGE / CYCLE   : S3. Inputs: the stride candidate (combinational from
//   the stride's S2 flops, about 5 cells), the stream and SMS candidates
//   (flops), the held offers (flops here), pf_req_ready (bank flops).
//   Outputs pf_req_* are registered: they are the unit's output register.
// INSTANTIATED BY : l1d_prefetch_unit, instance u_rank, 1 copy.
//
// PARAMETERS:
//   name             default unit    meaning
//   BANKS               4       banks   cache banks
//   LINE_ADDR_WIDTH           58      bits    cache line address
//   HOLD_MAX         2       cycles  decision cycles of an offer (>= 1)
//   CREDIT_PER_BANK  2       count   SMS requests without feedback / bank
//   CREDIT_WAIT_MAX  64      cycles  SMS wait for a credit, then all
//                                    credits are given back (bound, S-1)
//
// PORTS (default widths):
//   clk, rst, pf_enable          in  1        clock, reset, on / off
//   pf_req_ready                 in  4        bank b takes a hint (flop)
//   stride_valid, stride_line_addr, stride_bank_onehot,     in  1/58/4/1 stride candidate (S3 comb.)
//   stride_unique
//   stream_valid_copies                   in  5        stream_valid, BANKS+1 more copies
//   stride_valid_copies                   in  5        stride_valid, BANKS+1 more copies:
//                                             bit b picks bank b's line
//                                             (last, kept 2:1), bit BANKS the
//                                             offer line / unique / loads
//   stream_valid, stream_line_addr, stream_bank_onehot,     in  1/58/4/1 stream candidate (flops)
//   stream_unique
//   sms_valid, sms_line_addr, sms_bank_onehot      in  1/58/4   SMS candidate (flops)
//   sms_valid_copy                   in  1        the same valid, a separate
//                                             copy for the line / hold
//                                             selects (fanout split)
//   stream_scan_line_addr, stream_direct_line_addr,  in  58/58/1  the stream's two possible
//   stream_pick_scan                               lines (flops) and its own
//                                             copy of the select flop:
//                                             stream_line_addr = pick ? scan : direct
//   sms_scan_line_addr, sms_direct_line_addr,  in  58/58/1  the same for the SMS line
//   sms_pick_scan                               (the direct one is the load)
//   pf_feedback_valid                     in  4        feedback from bank b: returns
//                                             one SMS credit of bank b
//   stream_held, sms_held               out 1        stream / SMS place is busy
//   pf_req_valid/_line/_unique   out 4/4x58/4 per bank hint (registered)
//
// WORKED EXAMPLE : stride and stream both offer line 0x1200 (bank 0),
//   bank 0 ready: stride's offer goes out, stream's is a duplicate and is
//   dropped. Next cycle stream offers 0x1201 (bank 1), bank 1 not ready:
//   it is held; one cycle later bank 1 is ready and it goes out.
//
// LOGIC LEVELS (T-9, estimate): offer select 1-2, bank & ready 1, rank
//   chain 1, valid OR 1; the stride offer comes in at about 5 cells, so
//   pf_req_valid D is at about 8; pf_req_line_addr: the line for both stride
//   cases and both stream cases is built from flops and the banks, and
//   each bank's own copy of stream_valid, then of stride_valid, picks (kept 2:1
//   last), so stride_valid -> pf_req_line_addr D is about 3 with its buffer. SMS credit:
//   both next counts from flops, sms_win_bank (about 7) + 2:1 select 1 = 8 (the
//   select is a kept l1d_pf3_mux2 per bank, so it stays last).
//   SMS offer: sent / duplicate / kept / waits are made for a new and
//   for the held offer (A1), the late sms_valid picks last (1); the same
//   for the stream offer and stream_valid (the S3 OR of the stream's flags).
//   Stream / SMS decisions: two copies of l1d_pf3_rank_low (u_new_stride_rank_low,
//   u_held_stride_rank_low), one per stride case, in each of the two stream
//   cases g_stream_case[0/1] (parameter STREAM_NEW_CASE = stream_case_idx,
//   Step 5), 4 copies, about 6 levels from flops; the
//   stride's late stride_valid picks last (1), so stride_valid -> hold flags /
//   credits is about 3 levels. The stream / SMS hold valids: per case
//   "would keep" AND the case select (and sms_valid), then the duplicate
//   bits from the line compares enter last in l1d_pf3_keep_or (u_stream_keep_or,
//   u_sms_keep_or, 3 levels), so a compare result is about 4 levels from the
//   hold flop.
//
// ASSUMPTIONS (V-9.2): A1 stream_valid only when stream_held is 0, sms_valid only when
//   sms_held is 0 (the prefetchers check it). A2 the bank of a line is its
//   lowest log2(BANKS) bits, and *_bank is that one-hot.
// ==========================================================================
`ifndef L1D_PF3_RANK_V
`define L1D_PF3_RANK_V
`default_nettype none

module l1d_pf3_rank #(
    // ---- parameters first, each with its default (V-7.10) ----
    parameter BANKS              = 4,  // default 4 banks
    parameter LINE_ADDR_WIDTH          = 58, // default 58 bits: line address
    parameter HOLD_MAX        = 2,  // default 2 decision cycles
    parameter CREDIT_PER_BANK = 2,  // default 2 SMS credits per bank
    parameter CREDIT_WAIT_MAX = 64  // default 64 cycles: credit wait
) (
    // ---- clock and reset ----
    input  wire                 clk,          // clock
    input  wire                 rst,          // sync reset, high
    input  wire                 pf_enable,    // 1 = on
    // ---- banks ----
    input  wire [BANKS-1:0]        pf_req_ready, // 4: bank takes a hint
    // ---- stride candidate (S3, combinational) ----
    input  wire                 stride_valid,      // candidate valid (late)
    input  wire [BANKS:0]          stride_valid_copies,   // BANKS+1 = 5: same, data copies
    input  wire [LINE_ADDR_WIDTH-1:0]    stride_line_addr,       // 58 bits
    input  wire [BANKS-1:0]        stride_bank_onehot,       // 4: one-hot bank
    input  wire                 stride_unique,     // ask unique
    // ---- stream candidate (flops) ----
    input  wire                 stream_valid,      // candidate valid
    input  wire [BANKS:0]          stream_valid_copies,   // BANKS+1 = 5: same, data copies
    input  wire [LINE_ADDR_WIDTH-1:0]    stream_line_addr,       // 58 bits
    input  wire [LINE_ADDR_WIDTH-1:0]    stream_scan_line_addr,  // 58 bits: scan line
    input  wire [LINE_ADDR_WIDTH-1:0]    stream_direct_line_addr,// 58 bits: direct line
    input  wire                 stream_pick_scan,  // stream_line_addr = scan line
    input  wire [BANKS-1:0]        stream_bank_onehot,       // 4: one-hot bank
    input  wire                 stream_unique,     // ask unique
    // ---- SMS candidate (flops) ----
    input  wire                 sms_valid,      // candidate valid
    input  wire                 sms_valid_copy,   // same, data copy
    input  wire [LINE_ADDR_WIDTH-1:0]    sms_line_addr,       // 58 bits
    input  wire [LINE_ADDR_WIDTH-1:0]    sms_scan_line_addr,  // 58 bits: scan line
    input  wire [LINE_ADDR_WIDTH-1:0]    sms_direct_line_addr,// 58 bits: direct line
    input  wire                 sms_pick_scan,  // sms_line_addr = scan line
    input  wire [BANKS-1:0]        sms_bank_onehot,       // 4: one-hot bank
    // ---- SMS credit return ----
    input  wire [BANKS-1:0]        pf_feedback_valid,     // 4: feedback per bank
    // ---- to the prefetchers ----
    output wire                 stream_held,       // stream place busy
    output wire                 sms_held,       // SMS place busy
    // ---- the unit's output register ----
    output reg  [BANKS-1:0]        pf_req_valid, // 4: hint per bank
    output reg  [BANKS*LINE_ADDR_WIDTH-1:0] pf_req_line_addr,  // 4 x 58 bits
    output reg  [BANKS-1:0]        pf_req_unique // 4: ask unique
);

    // ---- local constants (value at the default) ----
    localparam HOLD_CNT_WIDTH = $clog2(HOLD_MAX + 1);          // 2 bits
    localparam CREDIT_CNT_WIDTH = $clog2(CREDIT_PER_BANK + 1);   // 2 bits
    localparam WAIT_CNT_WIDTH = $clog2(CREDIT_WAIT_MAX + 1);   // 7 bits
    localparam [HOLD_CNT_WIDTH-1:0] HOLD_ONE  = 1;             // first held cycle
    localparam [HOLD_CNT_WIDTH-1:0] HOLD_LAST = HOLD_MAX - 1;  // last chance count
    localparam [CREDIT_CNT_WIDTH-1:0] CREDIT_MAX  = CREDIT_PER_BANK; // 2
    localparam CASE_WIN_WIDTH  = 2*BANKS;                      // 8 bits: t / m wins
    localparam CASE_KEEP_WIDTH   = 6;    // 6 keep bits per case: t base / dup, new
                              //   SMS base / dup, held SMS base / dup
    localparam NUM_CASES = 4;                         // 4 cases: stride_valid x stream_valid
    localparam [WAIT_CNT_WIDTH-1:0] WAIT_LAST = CREDIT_WAIT_MAX; // 64
    localparam NUM_SMS_LINE_COMPARES  = 5;    // 5 compares with the SMS line, picked by
                              //   sms_pick_scan
    localparam NUM_STREAM_LINE_COMPARES  = 4;    // 4 compares with the stream line, picked
                              //   by stream_pick_scan

    // ---- held offers (one place per prefetcher) ----
    reg                  stride_hold_vld_q;   // stride offer held
    reg  [LINE_ADDR_WIDTH-1:0]    stride_hold_line_addr_q;  // 58 bits
    reg  [BANKS-1:0]        stride_hold_bank_onehot_q;  // 4
    reg                  stride_hold_unique_q;  // ask unique
    reg  [HOLD_CNT_WIDTH-1:0]    stride_hold_cnt_q;   // decision cycles spent, 2 bits
    reg                  stream_hold_vld_q;   // stream offer held
    reg  [LINE_ADDR_WIDTH-1:0]    stream_hold_line_addr_q;  // 58 bits
    reg  [BANKS-1:0]        stream_hold_bank_onehot_q;  // 4
    reg                  stream_hold_unique_q;  // ask unique
    reg  [HOLD_CNT_WIDTH-1:0]    stream_hold_cnt_q;   // 2 bits
    reg                  sms_hold_vld_q;   // SMS offer held
    reg  [LINE_ADDR_WIDTH-1:0]    sms_hold_line_addr_q;  // 58 bits
    reg  [BANKS-1:0]        sms_hold_bank_onehot_q;  // 4
    reg  [HOLD_CNT_WIDTH-1:0]    sms_hold_cnt_q;   // 2 bits

    // ---- SMS credits ----
    reg  [BANKS*CREDIT_CNT_WIDTH-1:0] sms_credit_cnt_q;     // 4 x 2: SMS hints in flight
    reg  [BANKS-1:0]        sms_credit_ok_q;  // 4: sms_credit_cnt_q < CREDIT_PER_BANK
    reg  [WAIT_CNT_WIDTH-1:0]    sms_credit_wait_cnt_q;       // 7: cycles an SMS offer waited
    reg  [BANKS*CREDIT_CNT_WIDTH-1:0] sms_credit_cnt_next;  // 4 x 2
    reg  [CREDIT_CNT_WIDTH-1:0]    bank_credit_cnt;   // scratch: one bank's count
    reg  [CREDIT_CNT_WIDTH-1:0]    credit_cnt_if_sent;   // scratch: count if bank b's SMS
                                       //   hint is sent now, 2 bits
    reg  [CREDIT_CNT_WIDTH-1:0]    credit_cnt_if_not_sent;  // scratch: count if it is not, 2 bits
    reg  [BANKS-1:0]        sms_credit_ok_next;      // 4: next sms_credit_ok_q
    reg  [BANKS*(CREDIT_CNT_WIDTH+1)-1:0] credit_if_sent_all;  // 4 x 3: {ok, count} if sent
    reg  [BANKS*(CREDIT_CNT_WIDTH+1)-1:0] credit_if_not_sent_all; // 4 x 3: {ok, count} if not
    wire [BANKS*(CREDIT_CNT_WIDTH+1)-1:0] credit_picked;     // 4 x 3: the picked one

    // ---- this cycle's offers ----
    wire                 stride_offer;        // stride offers
    wire [BANKS-1:0]        stride_offer_bank_onehot;   // 4
    wire                 stride_offer_unique;   // ask unique
    wire [HOLD_CNT_WIDTH-1:0]    stride_offer_cnt;    // decisions before this one
    wire [BANKS-1:0]        stream_offer_bank_onehot;   // 4
    wire                 stream_offer_unique;   // ask unique
    wire [HOLD_CNT_WIDTH-1:0]    stream_offer_cnt;    // 2 bits
    wire [LINE_ADDR_WIDTH-1:0]    sms_offer_line_addr;   // 58 bits
    wire [HOLD_CNT_WIDTH-1:0]    sms_offer_cnt;    // 2 bits
    // the hold counters run freely and wrap on purpose; they are only read while the matching hold_vld is set, where the count stays below HOLD_MAX
    wire [HOLD_CNT_WIDTH:0]      stride_hold_cnt_sum = {1'b0, stride_offer_cnt} + HOLD_ONE; // HOLD_CNT_WIDTH + 1 = 3 bits: the sum cannot overflow
    wire [HOLD_CNT_WIDTH:0]      stream_hold_cnt_sum = {1'b0, stream_offer_cnt} + HOLD_ONE; // 3 bits
    wire [HOLD_CNT_WIDTH:0]      sms_hold_cnt_sum = {1'b0, sms_offer_cnt} + HOLD_ONE; // 3 bits
    wire [BANKS-1:0]        stride_want_bank;       // 4: stride wants bank b
    wire [BANKS-1:0]        stream_want_bank;       // 4: stream wants bank b
    wire [BANKS-1:0]        stride_win_bank;        // 4: stride sends to bank b
    wire [BANKS-1:0]        stream_win_bank;        // 4: stream sends to bank b
    wire [BANKS-1:0]        sms_win_bank;        // 4: SMS sends to bank b
    wire                 stride_sent;      // stride offer sent
    wire                 stride_keep;       // stride offer stays held
    wire                 stream_keep;       // stream offer stays held
    wire                 sms_keep;       // SMS offer stays held
    wire                 sms_waits_credit;      // SMS offer has no credit
    // the stream / SMS decisions are made by four copies of
    // l1d_pf3_rank_low: stride offer new (stride_valid = 1) or held, times a
    // new stream offer (stream_valid = 1) or not; both late bits pick through
    // one kept one-hot AND-OR (rule T-9). Inside, sms_valid picks the new
    // or held SMS offer (A1)
    wire [BANKS-1:0]        new_stride_want_bank;     // 4: new stride offer's bank (on)
    wire [BANKS-1:0]        held_stride_want_bank;     // 4: held stride offer's bank (on)
    wire                 new_stride_match_new_stream;     // new stride line = new stream line
    wire                 new_stride_match_held_stream;     // new stride line = held stream line
    wire                 new_stride_match_new_sms;     // new stride line = new SMS line
    wire                 new_stride_match_held_sms;     // new stride line = held SMS line
    wire                 held_stride_match_new_stream;     // held stride line = new stream line
    wire                 held_stride_match_held_stream;     // held stride line = held stream line
    wire                 held_stride_match_new_sms;     // held stride line = new SMS line
    wire                 held_stride_match_held_sms;     // held stride line = held SMS line
    wire                 new_stream_match_new_sms;     // new stream line = new SMS line
    wire                 held_stream_match_new_sms;     // held stream line = new SMS line
    wire                 new_stream_match_held_sms;     // new stream line = held SMS line
    wire                 held_stream_match_held_sms;     // held stream line = held SMS line
    wire [NUM_SMS_LINE_COMPARES-1:0]     sms_scan_line_match;     // NUM_SMS_LINE_COMPARES = 5: compares with the
                                       //   SMS scan line
    wire [NUM_SMS_LINE_COMPARES-1:0]     sms_direct_line_match;   // 5: the same with the direct line
    wire [NUM_SMS_LINE_COMPARES-1:0]     sms_line_match_pick;     // 5: the picked ones
    wire [NUM_STREAM_LINE_COMPARES-1:0]     stream_scan_line_match;     // NUM_STREAM_LINE_COMPARES = 4: compares with the
                                       //   stream scan line
    wire [NUM_STREAM_LINE_COMPARES-1:0]     stream_direct_line_match;   // 4: the same with the direct line
    wire [NUM_STREAM_LINE_COMPARES-1:0]     stream_line_match_pick;     // 4: the picked ones
    wire                 stream_scan_match_new_sms;     // stream scan line = new SMS line
    wire                 stream_direct_match_new_sms;     // stream direct line = new SMS line
    wire                 new_sms_waits_credit;     // new SMS offer has no credit
    wire                 held_sms_waits_credit;     // held SMS offer has no credit
    wire [NUM_CASES*CASE_WIN_WIDTH-1:0] case_win_banks;  // 4 x 8: wins per case
    wire [NUM_CASES*CASE_KEEP_WIDTH-1:0] case_keep_bits;  // 4 x 6: keep bits per case
    reg  [NUM_CASES-1:0]    stream_keep_terms;    // 4: case k chosen, stream would keep
    reg  [NUM_CASES-1:0]    stream_drop_terms;  // 4: case k's stream offer is a dup
    reg  [2*NUM_CASES-1:0]  sms_keep_terms;    // 8: case k x (new, held) SMS offer
    reg  [2*NUM_CASES-1:0]  sms_drop_terms;  // 8: the same, duplicate
                                       //   (2 x stream_valid + stride_valid)
    wire [NUM_CASES-1:0]    case_sel_onehot;   // NUM_CASES = 4: one-hot case select
    wire                 sms_credit_timeout;    // the credit wait reached its bound
    reg  [BANKS-1:0]        pf_req_valid_next;   // 4: hint per bank next cycle
    wire [BANKS*LINE_ADDR_WIDTH-1:0] pf_req_line_addr_next;    // 4 x 58: next pf_req_line_addr
    reg  [BANKS-1:0]        pf_req_unique_next;  // 4
    reg  [LINE_ADDR_WIDTH-1:0]    stream_or_sms_line_new;     // 58: stream / SMS line, new stream
    reg  [LINE_ADDR_WIDTH-1:0]    stream_or_sms_line_held;     // 58: stream / SMS line, no new one
    // the line per bank for the four cases (k = 2 x stream_valid + stride_valid)
    reg  [BANKS*NUM_CASES*LINE_ADDR_WIDTH-1:0] case_line_addr; // 4 x 4 x 58
    reg  [BANKS*NUM_CASES-1:0] line_case_sel_onehot;  // 4 x 4: one-hot case per bank
    wire [BANKS-1:0]        new_stream_want_bank;    // 4: new stream offer's bank (on)
    wire [BANKS-1:0]        held_stream_want_bank;    // 4: held stream offer's bank (on)

    // ======================================================================
    // this cycle's offer of each prefetcher: a new candidate first
    // ======================================================================
    assign stride_offer      = stride_valid | stride_hold_vld_q;
    assign stride_offer_bank_onehot = stride_valid ? stride_bank_onehot : (stride_hold_bank_onehot_q & {BANKS{stride_hold_vld_q}});
    assign stride_offer_unique = stride_valid_copies[BANKS] ? stride_unique : stride_hold_unique_q;
    assign stride_offer_cnt  = stride_valid ? {HOLD_CNT_WIDTH{1'b0}} : stride_hold_cnt_q;
    assign stream_offer_bank_onehot = stream_valid ? stream_bank_onehot : (stream_hold_bank_onehot_q & {BANKS{stream_hold_vld_q}});
    assign stream_offer_unique = stream_valid_copies[BANKS] ? stream_unique : stream_hold_unique_q;
    assign stream_offer_cnt  = stream_valid ? {HOLD_CNT_WIDTH{1'b0}} : stream_hold_cnt_q;
    assign sms_offer_line_addr = sms_valid_copy ? sms_line_addr : sms_hold_line_addr_q;
    assign sms_offer_cnt  = sms_valid_copy ? {HOLD_CNT_WIDTH{1'b0}} : sms_hold_cnt_q;

    // ======================================================================
    // per bank: rank chain stride > stream > SMS (a priority on purpose)
    // ======================================================================
    assign stride_want_bank = stride_offer_bank_onehot & {BANKS{pf_enable}};
    assign stream_want_bank = stream_offer_bank_onehot & {BANKS{pf_enable}};
    assign new_stream_want_bank = stream_bank_onehot & {BANKS{pf_enable}};
    assign held_stream_want_bank = stream_hold_bank_onehot_q & {BANKS{stream_hold_vld_q & pf_enable}};
    assign stride_win_bank  = stride_want_bank & pf_req_ready;
    assign stride_sent = |stride_win_bank;
    assign new_stride_want_bank = stride_bank_onehot & {BANKS{pf_enable}};
    assign held_stride_want_bank = stride_hold_bank_onehot_q & {BANKS{stride_hold_vld_q & pf_enable}};

    // the 58-bit line compares, all from inputs and flops (none waits for
    // a late valid bit). The stream and SMS lines are each a 2:1 select
    // by a flop; so each compare with them is made for both possible
    // lines (all flops, or the SMS load), and the select flop's own copy
    // picks the result (rule T-9): the select and its 58-bit fanout are
    // no longer in front of the compare trees. The pick is plain logic,
    // not a kept l1d_pf3_mux2: a kept block's output looks early to the
    // tool when it builds the decisions after it (run top48)
    assign sms_scan_line_match   = {(stream_direct_line_addr == sms_scan_line_addr),
                         (stream_scan_line_addr   == sms_scan_line_addr),
                         stream_hold_vld_q & (stream_hold_line_addr_q == sms_scan_line_addr),
                         (stride_hold_line_addr_q   == sms_scan_line_addr),
                         (stride_line_addr        == sms_scan_line_addr)};
    assign sms_direct_line_match = {(stream_direct_line_addr == sms_direct_line_addr),
                         (stream_scan_line_addr   == sms_direct_line_addr),
                         stream_hold_vld_q & (stream_hold_line_addr_q == sms_direct_line_addr),
                         (stride_hold_line_addr_q   == sms_direct_line_addr),
                         (stride_line_addr        == sms_direct_line_addr)};
    assign sms_line_match_pick = sms_pick_scan ? sms_scan_line_match : sms_direct_line_match;
    assign new_stride_match_new_sms = sms_line_match_pick[0];
    assign held_stride_match_new_sms = sms_line_match_pick[1];
    assign held_stream_match_new_sms = sms_line_match_pick[2];
    assign stream_scan_match_new_sms = sms_line_match_pick[3];
    assign stream_direct_match_new_sms = sms_line_match_pick[4];
    assign stream_scan_line_match   = {stream_scan_match_new_sms,
                         (stream_scan_line_addr   == sms_hold_line_addr_q),
                         (stride_hold_line_addr_q   == stream_scan_line_addr),
                         (stride_line_addr        == stream_scan_line_addr)};
    assign stream_direct_line_match = {stream_direct_match_new_sms,
                         (stream_direct_line_addr == sms_hold_line_addr_q),
                         (stride_hold_line_addr_q   == stream_direct_line_addr),
                         (stride_line_addr        == stream_direct_line_addr)};
    assign stream_line_match_pick = stream_pick_scan ? stream_scan_line_match : stream_direct_line_match;
    assign new_stride_match_new_stream = stream_line_match_pick[0];
    assign held_stride_match_new_stream = stream_line_match_pick[1];
    assign new_stream_match_held_sms = stream_line_match_pick[2];
    assign new_stream_match_new_sms = stream_line_match_pick[3];
    assign new_stride_match_held_stream = (stride_line_addr == stream_hold_line_addr_q);
    assign new_stride_match_held_sms = (stride_line_addr == sms_hold_line_addr_q);
    assign held_stride_match_held_stream = (stride_hold_line_addr_q == stream_hold_line_addr_q);
    assign held_stride_match_held_sms = (stride_hold_line_addr_q == sms_hold_line_addr_q);
    assign held_stream_match_held_sms = stream_hold_vld_q & (stream_hold_line_addr_q == sms_hold_line_addr_q);

    // the four cases (stride offer new / held) x (stream offer new or
    // not), all built with both late bits fixed; stride_valid and stream_valid (both
    // late) are decoded to one-hot selects and pick through one kept
    // AND-OR (rule T-9: one select level on every path)
    assign case_sel_onehot = {stride_valid & stream_valid, ~stride_valid & stream_valid,
                         stride_valid & ~stream_valid, ~stride_valid & ~stream_valid};
    genvar stream_case_idx; // generate index: 1 = stream_valid case, 0 = no new stream
    generate
        for (stream_case_idx = 0; stream_case_idx < 2; stream_case_idx = stream_case_idx + 1) begin : g_stream_case
            // STREAM_NEW_CASE = stream_case_idx replaces the old pin
            // .stream_valid (stream_case_idx == 1): same value (Step 5)
            l1d_pf3_rank_low #(.BANKS (BANKS), .HOLD_MAX (HOLD_MAX),
                               .STREAM_NEW_CASE (stream_case_idx)) u_new_stride_rank_low (
                .pf_enable    (pf_enable),    .pf_req_ready (pf_req_ready),
                .sms_credit_ok    (sms_credit_ok_q),
                .stride_want_bank       (new_stride_want_bank),     .stride_offer        (1'b1),
                .stride_match_new_stream      (new_stride_match_new_stream),     .stride_match_held_stream      (new_stride_match_held_stream),
                .stride_match_new_sms      (new_stride_match_new_sms),     .stride_match_held_sms      (new_stride_match_held_sms),
                .stream_bank_onehot       (stream_bank_onehot),
                .stream_hold_vld   (stream_hold_vld_q),   .stream_hold_bank_onehot  (stream_hold_bank_onehot_q),
                .stream_hold_cnt   (stream_hold_cnt_q),
                .sms_valid      (sms_valid),      .sms_bank_onehot       (sms_bank_onehot),
                .sms_hold_vld   (sms_hold_vld_q),   .sms_hold_bank_onehot  (sms_hold_bank_onehot_q),
                .sms_hold_cnt   (sms_hold_cnt_q),
                .new_stream_match_new_sms     (new_stream_match_new_sms),     .held_stream_match_new_sms     (held_stream_match_new_sms),
                .new_stream_match_held_sms     (new_stream_match_held_sms),     .held_stream_match_held_sms     (held_stream_match_held_sms),
                .new_sms_waits_credit     (new_sms_waits_credit),     .held_sms_waits_credit     (held_sms_waits_credit),
                .stream_win_bank        (case_win_banks[(2*stream_case_idx+1)*CASE_WIN_WIDTH + BANKS +: BANKS]),
                .sms_win_bank        (case_win_banks[(2*stream_case_idx+1)*CASE_WIN_WIDTH +: BANKS]),
                .stream_would_keep       (case_keep_bits[(2*stream_case_idx+1)*CASE_KEEP_WIDTH + 5]),
                .stream_duplicate        (case_keep_bits[(2*stream_case_idx+1)*CASE_KEEP_WIDTH + 4]),
                .new_sms_would_keep      (case_keep_bits[(2*stream_case_idx+1)*CASE_KEEP_WIDTH + 3]),
                .new_sms_duplicate       (case_keep_bits[(2*stream_case_idx+1)*CASE_KEEP_WIDTH + 2]),
                .held_sms_would_keep      (case_keep_bits[(2*stream_case_idx+1)*CASE_KEEP_WIDTH + 1]),
                .held_sms_duplicate       (case_keep_bits[(2*stream_case_idx+1)*CASE_KEEP_WIDTH])
            );
            // STREAM_NEW_CASE = stream_case_idx: as u_new_stride_rank_low
            l1d_pf3_rank_low #(.BANKS (BANKS), .HOLD_MAX (HOLD_MAX),
                               .STREAM_NEW_CASE (stream_case_idx)) u_held_stride_rank_low (
                .pf_enable    (pf_enable),    .pf_req_ready (pf_req_ready),
                .sms_credit_ok    (sms_credit_ok_q),
                .stride_want_bank       (held_stride_want_bank),     .stride_offer        (stride_hold_vld_q),
                .stride_match_new_stream      (held_stride_match_new_stream),     .stride_match_held_stream      (held_stride_match_held_stream),
                .stride_match_new_sms      (held_stride_match_new_sms),     .stride_match_held_sms      (held_stride_match_held_sms),
                .stream_bank_onehot       (stream_bank_onehot),
                .stream_hold_vld   (stream_hold_vld_q),   .stream_hold_bank_onehot  (stream_hold_bank_onehot_q),
                .stream_hold_cnt   (stream_hold_cnt_q),
                .sms_valid      (sms_valid),      .sms_bank_onehot       (sms_bank_onehot),
                .sms_hold_vld   (sms_hold_vld_q),   .sms_hold_bank_onehot  (sms_hold_bank_onehot_q),
                .sms_hold_cnt   (sms_hold_cnt_q),
                .new_stream_match_new_sms     (new_stream_match_new_sms),     .held_stream_match_new_sms     (held_stream_match_new_sms),
                .new_stream_match_held_sms     (new_stream_match_held_sms),     .held_stream_match_held_sms     (held_stream_match_held_sms),
                .new_sms_waits_credit     (new_sms_waits_credit),     .held_sms_waits_credit     (held_sms_waits_credit),
                .stream_win_bank        (case_win_banks[(2*stream_case_idx)*CASE_WIN_WIDTH + BANKS +: BANKS]),
                .sms_win_bank        (case_win_banks[(2*stream_case_idx)*CASE_WIN_WIDTH +: BANKS]),
                .stream_would_keep       (case_keep_bits[(2*stream_case_idx)*CASE_KEEP_WIDTH + 5]),
                .stream_duplicate        (case_keep_bits[(2*stream_case_idx)*CASE_KEEP_WIDTH + 4]),
                .new_sms_would_keep      (case_keep_bits[(2*stream_case_idx)*CASE_KEEP_WIDTH + 3]),
                .new_sms_duplicate       (case_keep_bits[(2*stream_case_idx)*CASE_KEEP_WIDTH + 2]),
                .held_sms_would_keep      (case_keep_bits[(2*stream_case_idx)*CASE_KEEP_WIDTH + 1]),
                .held_sms_duplicate       (case_keep_bits[(2*stream_case_idx)*CASE_KEEP_WIDTH])
            );
        end // for stream_case_idx
    endgenerate
    // case k of case_win_banks: k = 2 * t + s (s = 1: stride offer new), so the
    // one-hot bit {s & t, ~s & t, s & ~t, ~s & ~t} = case 3, 2, 1, 0
    l1d_pf3_mux4oh #(.WIDTH (CASE_WIN_WIDTH), .NUM_INPUTS (NUM_CASES)) u_case_win_select (
        .sel_onehot (case_sel_onehot),
        .value_3    (case_win_banks[3*CASE_WIN_WIDTH +: CASE_WIN_WIDTH]),
        .value_2    (case_win_banks[2*CASE_WIN_WIDTH +: CASE_WIN_WIDTH]),
        .value_1    (case_win_banks[1*CASE_WIN_WIDTH +: CASE_WIN_WIDTH]),
        .value_0    (case_win_banks[0 +: CASE_WIN_WIDTH]),
        .selected_value    ({stream_win_bank, sms_win_bank})
    );

    // the keeps: per case, "would keep" ANDed with the case select (and
    // sms_valid for the SMS), then the duplicate bits (late: the line
    // compares) enter last in a small kept AND-NOT-OR in front of the
    // hold valid flops (l1d_pf3_keep_or)
    always @* begin : keep_terms_proc
        integer case_idx; // walks the four cases
        for (case_idx = 0; case_idx < NUM_CASES; case_idx = case_idx + 1) begin
            stream_keep_terms[case_idx]   = case_sel_onehot[case_idx]
                                    & case_keep_bits[case_idx*CASE_KEEP_WIDTH + 5];
            stream_drop_terms[case_idx] = case_keep_bits[case_idx*CASE_KEEP_WIDTH + 4];
            sms_keep_terms[2*case_idx + 1]   = case_sel_onehot[case_idx] & sms_valid
                                          & case_keep_bits[case_idx*CASE_KEEP_WIDTH + 3];
            sms_drop_terms[2*case_idx + 1] = case_keep_bits[case_idx*CASE_KEEP_WIDTH + 2];
            sms_keep_terms[2*case_idx]       = case_sel_onehot[case_idx] & ~sms_valid
                                          & case_keep_bits[case_idx*CASE_KEEP_WIDTH + 1];
            sms_drop_terms[2*case_idx]     = case_keep_bits[case_idx*CASE_KEEP_WIDTH];
        end // for case_idx
    end // always keep_terms_proc
    l1d_pf3_keep_or #(.TERMS (NUM_CASES)) u_stream_keep_or (
        .keep_terms   (stream_keep_terms),
        .drop_terms (stream_drop_terms),
        .any_kept  (stream_keep)
    );
    l1d_pf3_keep_or #(.TERMS (2*NUM_CASES)) u_sms_keep_or (
        .keep_terms   (sms_keep_terms),
        .drop_terms (sms_drop_terms),
        .any_kept  (sms_keep)
    );

    always @* begin : pf_req_next_proc
        integer bank_idx; // walks the banks
        for (bank_idx = 0; bank_idx < BANKS; bank_idx = bank_idx + 1) begin
            pf_req_valid_next[bank_idx] = stride_win_bank[bank_idx] | stream_win_bank[bank_idx]
                                   | sms_win_bank[bank_idx];
            // the data needs no ready: valid qualifies it. The line for
            // the four cases (stride new / held, stream new / not); the
            // bank copies of stride_valid and stream_valid pick through one kept
            // one-hot AND-OR (below)
            stream_or_sms_line_new = new_stream_want_bank[bank_idx] ? stream_line_addr : sms_offer_line_addr;
            stream_or_sms_line_held = held_stream_want_bank[bank_idx] ? stream_hold_line_addr_q : sms_offer_line_addr;
            case_line_addr[(bank_idx*NUM_CASES + 3)*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH] =
                new_stride_want_bank[bank_idx] ? stride_line_addr : stream_or_sms_line_new;
            case_line_addr[(bank_idx*NUM_CASES + 2)*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH] =
                held_stride_want_bank[bank_idx] ? stride_hold_line_addr_q : stream_or_sms_line_new;
            case_line_addr[(bank_idx*NUM_CASES + 1)*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH] =
                new_stride_want_bank[bank_idx] ? stride_line_addr : stream_or_sms_line_held;
            case_line_addr[(bank_idx*NUM_CASES)*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH] =
                held_stride_want_bank[bank_idx] ? stride_hold_line_addr_q : stream_or_sms_line_held;
            line_case_sel_onehot[bank_idx*NUM_CASES +: NUM_CASES] = {
                stride_valid_copies[bank_idx] & stream_valid_copies[bank_idx],
                ~stride_valid_copies[bank_idx] & stream_valid_copies[bank_idx],
                stride_valid_copies[bank_idx] & ~stream_valid_copies[bank_idx],
                ~stride_valid_copies[bank_idx] & ~stream_valid_copies[bank_idx]};
            pf_req_unique_next[bank_idx] = stride_want_bank[bank_idx] ? stride_offer_unique
                                    : (stream_want_bank[bank_idx] & stream_offer_unique);
        end // for bank_idx
    end // always pf_req_next_proc

    // per bank, stride_valid (its own copy) picks the line last
    genvar line_bank_idx; // generate index: bank of the line select
    generate
        for (line_bank_idx = 0; line_bank_idx < BANKS; line_bank_idx = line_bank_idx + 1) begin : g_line_select
            l1d_pf3_mux4oh #(.WIDTH (LINE_ADDR_WIDTH), .NUM_INPUTS (NUM_CASES)) u_line_select (
                .sel_onehot (line_case_sel_onehot[line_bank_idx*NUM_CASES +: NUM_CASES]),
                .value_3    (case_line_addr[(line_bank_idx*NUM_CASES + 3)*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH]),
                .value_2    (case_line_addr[(line_bank_idx*NUM_CASES + 2)*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH]),
                .value_1    (case_line_addr[(line_bank_idx*NUM_CASES + 1)*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH]),
                .value_0    (case_line_addr[(line_bank_idx*NUM_CASES)*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH]),
                .selected_value    (pf_req_line_addr_next[line_bank_idx*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH])
            );
        end // for line_bank_idx
    endgenerate

    always @(posedge clk) begin : pf_req_reg_proc
        if (rst) begin
            pf_req_valid  <= {BANKS{1'b0}};
            pf_req_unique <= {BANKS{1'b0}};
        end
        else begin
            pf_req_valid  <= pf_req_valid_next;
            pf_req_unique <= pf_req_unique_next;
        end // else (rst)
        pf_req_line_addr <= pf_req_line_addr_next;  // wide data: pf_req_valid qualifies it
    end // always pf_req_reg_proc

    // ======================================================================
    // hold, duplicate drop, newest first (only the valid bits are late)
    // ======================================================================
    // an offer stays while it has decision cycles left (HOLD_MAX); the
    // stream / SMS keeps come from l1d_pf3_rank_low above
    assign stride_keep = stride_offer & ~stride_sent & (stride_offer_cnt != HOLD_LAST);

    always @(posedge clk) begin : hold_control_proc
        if (rst || !pf_enable) begin
            stride_hold_vld_q <= 1'b0;
            stream_hold_vld_q <= 1'b0;
            sms_hold_vld_q <= 1'b0;
        end
        else begin
            stride_hold_vld_q <= stride_keep;
            stream_hold_vld_q <= stream_keep;
            sms_hold_vld_q <= sms_keep;
        end // else (run)
        stride_hold_cnt_q <= stride_hold_cnt_sum[HOLD_CNT_WIDTH-1:0];      // keep the low 2 bits: the wrap is written out
        stream_hold_cnt_q <= stream_hold_cnt_sum[HOLD_CNT_WIDTH-1:0];
        sms_hold_cnt_q <= sms_waits_credit ? sms_offer_cnt : sms_hold_cnt_sum[HOLD_CNT_WIDTH-1:0];
    end // always hold_control_proc

    // held data loads from a new candidate (stream / SMS enables are
    // flops; the stride enable is its filter result, about 5 cells)
    always @(posedge clk) begin : hold_data_proc
        if (stride_valid_copies[BANKS]) begin
            stride_hold_line_addr_q <= stride_line_addr;
            stride_hold_bank_onehot_q <= stride_bank_onehot;
            stride_hold_unique_q <= stride_unique;
        end
        if (stream_valid_copies[BANKS]) begin
            stream_hold_line_addr_q <= stream_line_addr;
            stream_hold_bank_onehot_q <= stream_bank_onehot;
            stream_hold_unique_q <= stream_unique;
        end
        if (sms_valid_copy) begin
            sms_hold_line_addr_q <= sms_line_addr;
            sms_hold_bank_onehot_q <= sms_bank_onehot;
        end
    end // always hold_data_proc

    assign stream_held = stream_hold_vld_q;
    assign sms_held = sms_hold_vld_q;

    // ======================================================================
    // SMS bank credits: +1 when an SMS hint is sent, -1 on feedback
    // ======================================================================
    assign new_sms_waits_credit  = ~(|(sms_bank_onehot & sms_credit_ok_q)) & pf_enable;
    assign held_sms_waits_credit  = sms_hold_vld_q & ~(|(sms_hold_bank_onehot_q & sms_credit_ok_q)) & pf_enable;
    assign sms_waits_credit   = sms_valid ? new_sms_waits_credit : held_sms_waits_credit;
    assign sms_credit_timeout = sms_waits_credit & (sms_credit_wait_cnt_q == WAIT_LAST);

    // both outcomes are worked out from flops (count, feedback, timeout)
    // and sms_win_bank, the late bit, picks one of them last (rule T-9)
    always @* begin : credit_next_proc
        integer bank_idx; // walks the banks
        for (bank_idx = 0; bank_idx < BANKS; bank_idx = bank_idx + 1) begin
            bank_credit_cnt = sms_credit_cnt_q[bank_idx*CREDIT_CNT_WIDTH +: CREDIT_CNT_WIDTH];
            // sent: +1, unless a feedback returns one in the same cycle
            credit_cnt_if_sent  = (pf_feedback_valid[bank_idx] && (bank_credit_cnt != {CREDIT_CNT_WIDTH{1'b0}}))
                          ? bank_credit_cnt : (bank_credit_cnt + 1'b1);
            // not sent: -1 on a feedback
            credit_cnt_if_not_sent = (pf_feedback_valid[bank_idx] && (bank_credit_cnt != {CREDIT_CNT_WIDTH{1'b0}}))
                          ? (bank_credit_cnt - 1'b1) : bank_credit_cnt;
            // both outcomes with their terminal compare (kept as a flop,
            // T-8); the kept 2:1 below picks by sms_win_bank, and the late
            // sms_credit_timeout (all credits back) clears after it (count 0, ok 1)
            credit_if_sent_all[bank_idx*(CREDIT_CNT_WIDTH+1) +: CREDIT_CNT_WIDTH+1] =
                {(credit_cnt_if_sent < CREDIT_MAX), credit_cnt_if_sent};
            credit_if_not_sent_all[bank_idx*(CREDIT_CNT_WIDTH+1) +: CREDIT_CNT_WIDTH+1] =
                {(credit_cnt_if_not_sent < CREDIT_MAX), credit_cnt_if_not_sent};
        end // for bank_idx
    end // always credit_next_proc

    // sms_win_bank comes late (stream and SMS valids, stride case select): one
    // kept 2:1 per bank, so synthesis keeps it the last gate (T-9)
    genvar credit_bank_idx; // generate index: bank of the credit select
    generate
        for (credit_bank_idx = 0; credit_bank_idx < BANKS; credit_bank_idx = credit_bank_idx + 1) begin : g_credit_select
            l1d_pf3_mux2 #(.WIDTH (CREDIT_CNT_WIDTH + 1)) u_credit_select (
                .sel (sms_win_bank[credit_bank_idx]),
                .value_if_sel (credit_if_sent_all[credit_bank_idx*(CREDIT_CNT_WIDTH+1) +: CREDIT_CNT_WIDTH+1]),
                .value_if_not_sel (credit_if_not_sent_all[credit_bank_idx*(CREDIT_CNT_WIDTH+1) +: CREDIT_CNT_WIDTH+1]),
                .selected_value (credit_picked[credit_bank_idx*(CREDIT_CNT_WIDTH+1) +: CREDIT_CNT_WIDTH+1])
            );
            always @* begin : credit_split_proc
                sms_credit_cnt_next[credit_bank_idx*CREDIT_CNT_WIDTH +: CREDIT_CNT_WIDTH] =
                    credit_picked[credit_bank_idx*(CREDIT_CNT_WIDTH+1) +: CREDIT_CNT_WIDTH]
                    & {CREDIT_CNT_WIDTH{~sms_credit_timeout}};
                sms_credit_ok_next[credit_bank_idx] = credit_picked[credit_bank_idx*(CREDIT_CNT_WIDTH+1) + CREDIT_CNT_WIDTH]
                                   | sms_credit_timeout;
            end // always credit_split_proc
        end // for credit_bank_idx
    endgenerate

    always @(posedge clk) begin : credit_proc
        if (rst) begin
            sms_credit_cnt_q    <= {(BANKS*CREDIT_CNT_WIDTH){1'b0}};
            sms_credit_ok_q <= {BANKS{1'b1}};
            sms_credit_wait_cnt_q      <= {WAIT_CNT_WIDTH{1'b0}};
        end
        else begin
            sms_credit_cnt_q    <= sms_credit_cnt_next;
            sms_credit_ok_q <= sms_credit_ok_next;
            if (sms_waits_credit && !sms_credit_timeout) begin
                sms_credit_wait_cnt_q <= sms_credit_wait_cnt_q + 1'b1;
            end
            else begin
                sms_credit_wait_cnt_q <= {WAIT_CNT_WIDTH{1'b0}};
            end // else (no wait)
        end // else (run)
    end // always credit_proc


endmodule

`default_nettype wire
`endif // L1D_PF3_RANK_V
