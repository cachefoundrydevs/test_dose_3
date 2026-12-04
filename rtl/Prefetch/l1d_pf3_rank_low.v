// ==========================================================================
// l1d_pf3_rank_low.v - the stream and SMS decisions of l1d_pf3_rank for
//                      one given stride offer (one copy per stride case)
// ==========================================================================
// IN SIMPLE WORDS : the rank sends, per bank, the stride offer first, then
//   the stream offer, then the SMS offer. Whether the stream and SMS
//   offers are sent, kept (held) or dropped as duplicates depends on the
//   stride offer. The stride's "I have a new offer" bit (stride_valid) comes
//   late in the cycle, so the rank works these decisions out twice, once
//   as if the stride offer is new and once as if it is the held one, and
//   stride_valid only picks one of the two results at the end. This module is
//   that decision for one stride case. The rank's stream_valid is late too,
//   so the rank also builds both stream cases: the parameter STREAM_NEW_CASE
//   fixes the stream case of a copy (1 = a new stream offer, 0 = none, so
//   the held stream offer counts), and only that case's logic is built.
//
// STAGE / CYCLE   : S3, combinational, inside l1d_pf3_rank.
// INSTANTIATED BY : l1d_pf3_rank, u_new_stride_rank_low (stride offer = the new
//   candidate) and u_held_stride_rank_low (stride offer = the held one), in
//   each of g_stream_case[0] (STREAM_NEW_CASE = 0) and g_stream_case[1]
//   (STREAM_NEW_CASE = 1): 4 copies.
//
// PARAMETERS:
//   name             default unit    meaning
//   BANKS            4       banks   cache banks
//   HOLD_MAX         2       cycles  decision cycles of an offer (>= 1)
//   STREAM_NEW_CASE  0       flag    1 = this copy is the "new stream offer"
//                                    case (rank stream_valid = 1); 0 = the
//                                    "no new stream offer" case (held offer)
//   (Step 5, 2026-12-03: STREAM_NEW_CASE replaces the old input port
//   stream_valid, which the rank tied to the constant stream_case_idx == 1;
//   Superlint BLK_NO_RCHB #4-#8. Same function, same pins of l1d_pf3_rank.)
//
// PORTS (default widths; "this case" = the stride offer this copy assumes):
//   pf_enable              in  1    prefetch on
//   pf_req_ready           in  4    bank b takes a hint (flop)
//   sms_credit_ok              in  4    bank b has an SMS credit (flop)
//   stride_want_bank                 in  4    this case: the stride offer's bank
//   stride_offer                  in  1    this case: the stride offers
//   stride_match_new_stream, stride_match_held_stream       in  1    this case: stride line == new / held
//                                   stream line
//   stride_match_new_sms, stride_match_held_sms       in  1    this case: stride line == new / held
//                                   SMS line
//   stream_bank_onehot        in  4    new stream offer's bank (read only
//                                   when STREAM_NEW_CASE = 1)
//   stream_hold_vld, stream_hold_bank_onehot, stream_hold_cnt  in 1, 4, 2  held stream offer
//                                   (read for the stream decision only
//                                   when STREAM_NEW_CASE = 0)
//   sms_valid, sms_bank_onehot        in  1, 4 new SMS offer (late valid) and bank
//   sms_hold_vld, sms_hold_bank_onehot, sms_hold_cnt  in 1, 4, 2  held SMS offer
//   new_stream_match_new_sms, held_stream_match_new_sms     in  1    new / held stream line == new SMS line
//                                   (th_*: 0 when no stream offer is held)
//   new_stream_match_held_sms, held_stream_match_held_sms     in  1    the same with the held SMS line
//   new_sms_waits_credit, held_sms_waits_credit     in  1    new / held SMS offer has no credit
//   stream_win_bank, sms_win_bank           out 4    stream / SMS offer sent to bank b
//   stream_would_keep, stream_duplicate          out 1    stream offer of this case (new when
//                                   STREAM_NEW_CASE = 1, else held): would be kept
//                                   (not sent, cycles left) / is a
//                                   duplicate of the stride line; it is
//                                   held when stream_would_keep AND NOT stream_duplicate
//   new_sms_would_keep, new_sms_duplicate        out 1    the same for the new SMS offer
//   held_sms_would_keep, held_sms_duplicate        out 1    the same for the held SMS offer (the
//                                   rank's sms_valid picks, in l1d_pf3_keep_or)
//
// WORKED EXAMPLE: this case stride_want_bank = 0001, stride_match_new_stream = 1, STREAM_NEW_CASE = 1, stream_bank_onehot
//   = 0001: the stream offer is the stride's line -> dropped (stream_duplicate = 1,
//   stream_win_bank = 0000). With stride_match_new_stream = 0, bank 0 ready: the stride takes bank
//   0, the stream offer waits: stream_would_keep = 1, stream_duplicate = 0 (HOLD_MAX = 2).
//
// LOGIC LEVELS (T-9, estimate): bank AND / rank chain 2, any-sent OR 2,
//   base AND 1 = about 5, all from flops and the stride case inputs; the
//   duplicate bits are 1 to 2 levels after the line compares (the keep
//   AND-NOT is in l1d_pf3_keep_or, last before the hold flops).
//
// ASSUMPTIONS (V-9.2): A1 the rank's stream_valid only when stream_hold_vld is 0
//   (so a STREAM_NEW_CASE = 1 copy is only picked then), sms_valid only
//   when sms_hold_vld is 0 (as l1d_pf3_rank A1).
// ==========================================================================
`ifndef L1D_PF3_RANK_LOW_V
`define L1D_PF3_RANK_LOW_V
`default_nettype none

module l1d_pf3_rank_low #(
    // ---- parameters first, each with its default (V-7.10) ----
    parameter BANKS       = 4, // default 4 banks
    parameter HOLD_MAX = 2, // default 2 decision cycles
    parameter STREAM_NEW_CASE = 0 // default 0: stream case of this copy
    // STREAM_NEW_CASE: 1 = the rank's late stream_valid is 1 (new stream
    // offer), 0 = it is 0 (held offer, if any); the rank passes its
    // generate index stream_case_idx (0 or 1)
) (
    // ---- control ----
    input  wire                         pf_enable,    // 1 = on
    input  wire [BANKS-1:0]                pf_req_ready, // 4: bank takes a hint
    input  wire [BANKS-1:0]                sms_credit_ok,    // 4: SMS credit left
    // ---- the stride offer of this case ----
    input  wire [BANKS-1:0]                stride_want_bank,       // 4: its bank
    input  wire                         stride_offer,        // it offers
    input  wire                         stride_match_new_stream,      // = new stream line
    input  wire                         stride_match_held_stream,      // = held stream line
    input  wire                         stride_match_new_sms,      // = new SMS line
    input  wire                         stride_match_held_sms,      // = held SMS line
    // ---- stream offer (new: STREAM_NEW_CASE = 1; held: = 0) ----
    input  wire [BANKS-1:0]                stream_bank_onehot,       // 4: its bank
    input  wire                         stream_hold_vld,   // an offer is held
    input  wire [BANKS-1:0]                stream_hold_bank_onehot,  // 4: its bank
    input  wire [$clog2(HOLD_MAX+1)-1:0] stream_hold_cnt,  // HOLD_CNT_WIDTH = 2 bits
    // ---- SMS offer ----
    input  wire                         sms_valid,      // new offer (late)
    input  wire [BANKS-1:0]                sms_bank_onehot,       // 4: its bank
    input  wire                         sms_hold_vld,   // an offer is held
    input  wire [BANKS-1:0]                sms_hold_bank_onehot,  // 4: its bank
    input  wire [$clog2(HOLD_MAX+1)-1:0] sms_hold_cnt,  // HOLD_CNT_WIDTH = 2 bits
    // ---- stream / SMS line compares and SMS credit waits ----
    input  wire                         new_stream_match_new_sms,     // new stream = new SMS
    input  wire                         held_stream_match_new_sms,     // held stream = new SMS
    input  wire                         new_stream_match_held_sms,     // new stream = held SMS
    input  wire                         held_stream_match_held_sms,     // held stream = held SMS
    input  wire                         new_sms_waits_credit,     // new SMS: no credit
    input  wire                         held_sms_waits_credit,     // held SMS: no credit
    // ---- decisions ----
    output wire [BANKS-1:0]                stream_win_bank,        // 4: stream sent to b
    output wire [BANKS-1:0]                sms_win_bank,        // 4: SMS sent to b
    output wire                         stream_would_keep,       // stream: would keep
    output wire                         stream_duplicate,        // stream: duplicate
    output wire                         new_sms_would_keep,      // new SMS: would keep
    output wire                         new_sms_duplicate,       // new SMS: duplicate
    output wire                         held_sms_would_keep,      // held SMS: would keep
    output wire                         held_sms_duplicate        // held SMS: duplicate
);

    // ---- local constants (value at the default) ----
    localparam HOLD_CNT_WIDTH = $clog2(HOLD_MAX + 1);          // 2 bits
    localparam [HOLD_CNT_WIDTH-1:0] HOLD_LAST = HOLD_MAX - 1;  // last chance count
    localparam [HOLD_CNT_WIDTH-1:0] HOLD_NEW  = 0;             // count of a new offer

    // ---- signals ----
    wire [BANKS-1:0] new_stream_want_bank;   // 4: new stream offer's bank (on)
    wire [BANKS-1:0] held_stream_want_bank;   // 4: held stream offer's bank (on, held)
    wire [BANKS-1:0] stream_want_bank;     // 4: the stream offer's bank
    wire          new_stream_duplicate;     // new stream offer = stride offer
    wire          held_stream_duplicate;     // held stream offer = stride offer
    wire          new_stream_would_keep;    // new stream offer would stay held
    wire          held_stream_would_keep;    // held stream offer would stay held
    wire [BANKS-1:0] sms_bank_ok;       // 4: SMS may use bank b (credit, ready, on,
                              //   no stride offer there)
    wire [BANKS-1:0] new_sms_win_bank;     // 4: new SMS offer sent to bank b
    wire [BANKS-1:0] held_sms_win_bank;     // 4: held SMS offer sent to bank b
    wire          stream_match_new_sms;    // this case's stream offer line
                                           //   == new SMS line
    wire          stream_match_held_sms;   // this case's stream offer line
                                           //   == held SMS line

    // ======================================================================
    // stream: sent below the stride, dropped when it is the stride's line,
    // else held while it has decision cycles left
    // ======================================================================
    assign new_stream_want_bank = stream_bank_onehot & {BANKS{pf_enable}};
    assign held_stream_want_bank = stream_hold_bank_onehot & {BANKS{stream_hold_vld & pf_enable}};
    // stream_want_bank: driven in the case generate below
    assign stream_win_bank    = stream_want_bank & pf_req_ready & ~stride_want_bank;
    assign new_stream_duplicate   = stride_offer & stride_match_new_stream;
    assign held_stream_duplicate   = stride_offer & stream_hold_vld & stride_match_held_stream;
    assign new_stream_would_keep  = ~(|(new_stream_want_bank & pf_req_ready & ~stride_want_bank))
                      & (HOLD_NEW != HOLD_LAST);
    assign held_stream_would_keep  = stream_hold_vld & ~(|(held_stream_want_bank & pf_req_ready & ~stride_want_bank))
                      & (stream_hold_cnt != HOLD_LAST);

    // ======================================================================
    // stream case of this copy (Step 5, 2026-12-03): the old code picked
    // new_* or held_* with the input stream_valid, which the rank tied to
    // the constant (stream_case_idx == 1), so one arm was never used
    // (Superlint BLK_NO_RCHB #4-#8). Now STREAM_NEW_CASE (same value)
    // builds only the arm that constant picked: same outputs, no mux.
    // ======================================================================
    generate
        if (STREAM_NEW_CASE != 0) begin : g_new_stream_case
            // rank stream_valid = 1 in this copy: the new stream offer
            assign stream_want_bank      = new_stream_want_bank;
            assign stream_would_keep     = new_stream_would_keep;
            assign stream_duplicate      = new_stream_duplicate;
            assign stream_match_new_sms  = new_stream_match_new_sms;
            assign stream_match_held_sms = new_stream_match_held_sms;
        end // if (STREAM_NEW_CASE != 0)
        else begin : g_held_stream_case
            // rank stream_valid = 0 in this copy: the held offer (if any)
            assign stream_want_bank      = held_stream_want_bank;
            assign stream_would_keep     = held_stream_would_keep;
            assign stream_duplicate      = held_stream_duplicate;
            assign stream_match_new_sms  = held_stream_match_new_sms;
            assign stream_match_held_sms = held_stream_match_held_sms;
        end // else (STREAM_NEW_CASE != 0)
    endgenerate

    // ======================================================================
    // SMS: sent below stride and stream with a credit, dropped when it is a
    // higher offer's line, else held (no ageing while it waits for credit)
    // ======================================================================
    assign sms_bank_ok    = sms_credit_ok & {BANKS{pf_enable}} & pf_req_ready & ~stride_want_bank
                     & ~stream_want_bank;
    assign new_sms_win_bank  = sms_bank_onehot & sms_bank_ok;
    assign held_sms_win_bank  = sms_hold_bank_onehot & {BANKS{sms_hold_vld}} & sms_bank_ok;
    assign sms_win_bank   = sms_valid ? new_sms_win_bank : held_sms_win_bank;
    assign new_sms_duplicate  = (stride_offer & stride_match_new_sms) | stream_match_new_sms;
    assign held_sms_duplicate  = sms_hold_vld
                     & ((stride_offer & stride_match_held_sms) | stream_match_held_sms);
    assign new_sms_would_keep = ~(|new_sms_win_bank) & (new_sms_waits_credit | (HOLD_NEW != HOLD_LAST));
    assign held_sms_would_keep = sms_hold_vld & ~(|held_sms_win_bank)
                     & (held_sms_waits_credit | (sms_hold_cnt != HOLD_LAST));

endmodule

`default_nettype wire
`endif // L1D_PF3_RANK_LOW_V
