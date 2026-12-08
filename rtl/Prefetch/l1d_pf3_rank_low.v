`ifndef L1D_PF3_RANK_LOW_V
`define L1D_PF3_RANK_LOW_V
`default_nettype none
module l1d_pf3_rank_low #(
    parameter BANKS       = 4,
    parameter HOLD_MAX = 2,
    parameter STREAM_NEW_CASE = 0
) (
    input  wire                         pf_enable,
    input  wire [BANKS-1:0]                pf_req_ready,
    input  wire [BANKS-1:0]                sms_credit_ok,
    input  wire [BANKS-1:0]                stride_want_bank,
    input  wire                         stride_offer,
    input  wire                         stride_match_new_stream,
    input  wire                         stride_match_held_stream,
    input  wire                         stride_match_new_sms,
    input  wire                         stride_match_held_sms,
    input  wire [BANKS-1:0]                stream_bank_onehot,
    input  wire                         stream_hold_vld,
    input  wire [BANKS-1:0]                stream_hold_bank_onehot,
    input  wire [$clog2(HOLD_MAX+1)-1:0] stream_hold_cnt,
    input  wire                         sms_valid,
    input  wire [BANKS-1:0]                sms_bank_onehot,
    input  wire                         sms_hold_vld,
    input  wire [BANKS-1:0]                sms_hold_bank_onehot,
    input  wire [$clog2(HOLD_MAX+1)-1:0] sms_hold_cnt,
    input  wire                         new_stream_match_new_sms,
    input  wire                         held_stream_match_new_sms,
    input  wire                         new_stream_match_held_sms,
    input  wire                         held_stream_match_held_sms,
    input  wire                         new_sms_waits_credit,
    input  wire                         held_sms_waits_credit,
    output wire [BANKS-1:0]                stream_win_bank,
    output wire [BANKS-1:0]                sms_win_bank,
    output wire                         stream_would_keep,
    output wire                         stream_duplicate,
    output wire                         new_sms_would_keep,
    output wire                         new_sms_duplicate,
    output wire                         held_sms_would_keep,
    output wire                         held_sms_duplicate
);
    localparam HOLD_CNT_WIDTH = $clog2(HOLD_MAX + 1);
    localparam [HOLD_CNT_WIDTH-1:0] HOLD_LAST = HOLD_MAX - 1;
    localparam [HOLD_CNT_WIDTH-1:0] HOLD_NEW  = 0;
    wire [BANKS-1:0] new_stream_want_bank;
    wire [BANKS-1:0] held_stream_want_bank;
    wire [BANKS-1:0] stream_want_bank;
    wire          new_stream_duplicate;
    wire          held_stream_duplicate;
    wire          new_stream_would_keep;
    wire          held_stream_would_keep;
    wire [BANKS-1:0] sms_bank_ok;
    wire [BANKS-1:0] new_sms_win_bank;
    wire [BANKS-1:0] held_sms_win_bank;
    wire          stream_match_new_sms;
    wire          stream_match_held_sms;
    assign new_stream_want_bank = stream_bank_onehot & {BANKS{pf_enable}};
    assign held_stream_want_bank = stream_hold_bank_onehot & {BANKS{stream_hold_vld & pf_enable}};
    assign stream_win_bank    = stream_want_bank & pf_req_ready & ~stride_want_bank;
    assign new_stream_duplicate   = stride_offer & stride_match_new_stream;
    assign held_stream_duplicate   = stride_offer & stream_hold_vld & stride_match_held_stream;
    assign new_stream_would_keep  = ~(|(new_stream_want_bank & pf_req_ready & ~stride_want_bank))
                      & (HOLD_NEW != HOLD_LAST);
    assign held_stream_would_keep  = stream_hold_vld & ~(|(held_stream_want_bank & pf_req_ready & ~stride_want_bank))
                      & (stream_hold_cnt != HOLD_LAST);
    generate
        if (STREAM_NEW_CASE != 0) begin : g_new_stream_case
            assign stream_want_bank      = new_stream_want_bank;
            assign stream_would_keep     = new_stream_would_keep;
            assign stream_duplicate      = new_stream_duplicate;
            assign stream_match_new_sms  = new_stream_match_new_sms;
            assign stream_match_held_sms = new_stream_match_held_sms;
        end
        else begin : g_held_stream_case
            assign stream_want_bank      = held_stream_want_bank;
            assign stream_would_keep     = held_stream_would_keep;
            assign stream_duplicate      = held_stream_duplicate;
            assign stream_match_new_sms  = held_stream_match_new_sms;
            assign stream_match_held_sms = held_stream_match_held_sms;
        end
    endgenerate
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
`endif
