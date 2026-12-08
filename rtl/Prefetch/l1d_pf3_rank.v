`ifndef L1D_PF3_RANK_V
`define L1D_PF3_RANK_V
`default_nettype none
module l1d_pf3_rank #(
    parameter BANKS              = 4,
    parameter LINE_ADDR_WIDTH          = 58,
    parameter HOLD_MAX        = 2,
    parameter CREDIT_PER_BANK = 2,
    parameter CREDIT_WAIT_MAX = 64
) (
    input  wire                 clk,
    input  wire                 rst,
    input  wire                 pf_enable,
    input  wire [BANKS-1:0]        pf_req_ready,
    input  wire                 stride_valid,
    input  wire [BANKS:0]          stride_valid_copies,
    input  wire [LINE_ADDR_WIDTH-1:0]    stride_line_addr,
    input  wire [BANKS-1:0]        stride_bank_onehot,
    input  wire                 stride_unique,
    input  wire                 stream_valid,
    input  wire [BANKS:0]          stream_valid_copies,
    input  wire [LINE_ADDR_WIDTH-1:0]    stream_line_addr,
    input  wire [LINE_ADDR_WIDTH-1:0]    stream_scan_line_addr,
    input  wire [LINE_ADDR_WIDTH-1:0]    stream_direct_line_addr,
    input  wire                 stream_pick_scan,
    input  wire [BANKS-1:0]        stream_bank_onehot,
    input  wire                 stream_unique,
    input  wire                 sms_valid,
    input  wire                 sms_valid_copy,
    input  wire [LINE_ADDR_WIDTH-1:0]    sms_line_addr,
    input  wire [LINE_ADDR_WIDTH-1:0]    sms_scan_line_addr,
    input  wire [LINE_ADDR_WIDTH-1:0]    sms_direct_line_addr,
    input  wire                 sms_pick_scan,
    input  wire [BANKS-1:0]        sms_bank_onehot,
    input  wire [BANKS-1:0]        pf_feedback_valid,
    output wire                 stream_held,
    output wire                 sms_held,
    output reg  [BANKS-1:0]        pf_req_valid,
    output reg  [BANKS*LINE_ADDR_WIDTH-1:0] pf_req_line_addr,
    output reg  [BANKS-1:0]        pf_req_unique
);
    localparam HOLD_CNT_WIDTH = $clog2(HOLD_MAX + 1);
    localparam CREDIT_CNT_WIDTH = $clog2(CREDIT_PER_BANK + 1);
    localparam WAIT_CNT_WIDTH = $clog2(CREDIT_WAIT_MAX + 1);
    localparam [HOLD_CNT_WIDTH-1:0] HOLD_ONE  = 1;
    localparam [HOLD_CNT_WIDTH-1:0] HOLD_LAST = HOLD_MAX - 1;
    localparam [CREDIT_CNT_WIDTH-1:0] CREDIT_MAX  = CREDIT_PER_BANK;
    localparam CASE_WIN_WIDTH  = 2*BANKS;
    localparam CASE_KEEP_WIDTH   = 6;
    localparam NUM_CASES = 4;
    localparam [WAIT_CNT_WIDTH-1:0] WAIT_LAST = CREDIT_WAIT_MAX;
    localparam NUM_SMS_LINE_COMPARES  = 5;
    localparam NUM_STREAM_LINE_COMPARES  = 4;
    reg                  stride_hold_vld_q;
    reg  [LINE_ADDR_WIDTH-1:0]    stride_hold_line_addr_q;
    reg  [BANKS-1:0]        stride_hold_bank_onehot_q;
    reg                  stride_hold_unique_q;
    reg  [HOLD_CNT_WIDTH-1:0]    stride_hold_cnt_q;
    reg                  stream_hold_vld_q;
    reg  [LINE_ADDR_WIDTH-1:0]    stream_hold_line_addr_q;
    reg  [BANKS-1:0]        stream_hold_bank_onehot_q;
    reg                  stream_hold_unique_q;
    reg  [HOLD_CNT_WIDTH-1:0]    stream_hold_cnt_q;
    reg                  sms_hold_vld_q;
    reg  [LINE_ADDR_WIDTH-1:0]    sms_hold_line_addr_q;
    reg  [BANKS-1:0]        sms_hold_bank_onehot_q;
    reg  [HOLD_CNT_WIDTH-1:0]    sms_hold_cnt_q;
    reg  [BANKS*CREDIT_CNT_WIDTH-1:0] sms_credit_cnt_q;
    reg  [BANKS-1:0]        sms_credit_ok_q;
    reg  [WAIT_CNT_WIDTH-1:0]    sms_credit_wait_cnt_q;
    reg  [BANKS*CREDIT_CNT_WIDTH-1:0] sms_credit_cnt_next;
    reg  [CREDIT_CNT_WIDTH-1:0]    bank_credit_cnt;
    reg  [CREDIT_CNT_WIDTH-1:0]    credit_cnt_if_sent;
    reg  [CREDIT_CNT_WIDTH-1:0]    credit_cnt_if_not_sent;
    reg  [BANKS-1:0]        sms_credit_ok_next;
    reg  [BANKS*(CREDIT_CNT_WIDTH+1)-1:0] credit_if_sent_all;
    reg  [BANKS*(CREDIT_CNT_WIDTH+1)-1:0] credit_if_not_sent_all;
    wire [BANKS*(CREDIT_CNT_WIDTH+1)-1:0] credit_picked;
    wire                 stride_offer;
    wire [BANKS-1:0]        stride_offer_bank_onehot;
    wire                 stride_offer_unique;
    wire [HOLD_CNT_WIDTH-1:0]    stride_offer_cnt;
    wire [BANKS-1:0]        stream_offer_bank_onehot;
    wire                 stream_offer_unique;
    wire [HOLD_CNT_WIDTH-1:0]    stream_offer_cnt;
    wire [LINE_ADDR_WIDTH-1:0]    sms_offer_line_addr;
    wire [HOLD_CNT_WIDTH-1:0]    sms_offer_cnt;
    wire [HOLD_CNT_WIDTH:0]      stride_hold_cnt_sum = {1'b0, stride_offer_cnt} + HOLD_ONE;
    wire [HOLD_CNT_WIDTH:0]      stream_hold_cnt_sum = {1'b0, stream_offer_cnt} + HOLD_ONE;
    wire [HOLD_CNT_WIDTH:0]      sms_hold_cnt_sum = {1'b0, sms_offer_cnt} + HOLD_ONE;
    wire [BANKS-1:0]        stride_want_bank;
    wire [BANKS-1:0]        stream_want_bank;
    wire [BANKS-1:0]        stride_win_bank;
    wire [BANKS-1:0]        stream_win_bank;
    wire [BANKS-1:0]        sms_win_bank;
    wire                 stride_sent;
    wire                 stride_keep;
    wire                 stream_keep;
    wire                 sms_keep;
    wire                 sms_waits_credit;
    wire [BANKS-1:0]        new_stride_want_bank;
    wire [BANKS-1:0]        held_stride_want_bank;
    wire                 new_stride_match_new_stream;
    wire                 new_stride_match_held_stream;
    wire                 new_stride_match_new_sms;
    wire                 new_stride_match_held_sms;
    wire                 held_stride_match_new_stream;
    wire                 held_stride_match_held_stream;
    wire                 held_stride_match_new_sms;
    wire                 held_stride_match_held_sms;
    wire                 new_stream_match_new_sms;
    wire                 held_stream_match_new_sms;
    wire                 new_stream_match_held_sms;
    wire                 held_stream_match_held_sms;
    wire [NUM_SMS_LINE_COMPARES-1:0]     sms_scan_line_match;
    wire [NUM_SMS_LINE_COMPARES-1:0]     sms_direct_line_match;
    wire [NUM_SMS_LINE_COMPARES-1:0]     sms_line_match_pick;
    wire [NUM_STREAM_LINE_COMPARES-1:0]     stream_scan_line_match;
    wire [NUM_STREAM_LINE_COMPARES-1:0]     stream_direct_line_match;
    wire [NUM_STREAM_LINE_COMPARES-1:0]     stream_line_match_pick;
    wire                 stream_scan_match_new_sms;
    wire                 stream_direct_match_new_sms;
    wire                 new_sms_waits_credit;
    wire                 held_sms_waits_credit;
    wire [NUM_CASES*CASE_WIN_WIDTH-1:0] case_win_banks;
    wire [NUM_CASES*CASE_KEEP_WIDTH-1:0] case_keep_bits;
    reg  [NUM_CASES-1:0]    stream_keep_terms;
    reg  [NUM_CASES-1:0]    stream_drop_terms;
    reg  [2*NUM_CASES-1:0]  sms_keep_terms;
    reg  [2*NUM_CASES-1:0]  sms_drop_terms;
    wire [NUM_CASES-1:0]    case_sel_onehot;
    wire                 sms_credit_timeout;
    reg  [BANKS-1:0]        pf_req_valid_next;
    wire [BANKS*LINE_ADDR_WIDTH-1:0] pf_req_line_addr_next;
    reg  [BANKS-1:0]        pf_req_unique_next;
    reg  [LINE_ADDR_WIDTH-1:0]    stream_or_sms_line_new;
    reg  [LINE_ADDR_WIDTH-1:0]    stream_or_sms_line_held;
    reg  [BANKS*NUM_CASES*LINE_ADDR_WIDTH-1:0] case_line_addr;
    reg  [BANKS*NUM_CASES-1:0] line_case_sel_onehot;
    wire [BANKS-1:0]        new_stream_want_bank;
    wire [BANKS-1:0]        held_stream_want_bank;
    assign stride_offer      = stride_valid | stride_hold_vld_q;
    assign stride_offer_bank_onehot = stride_valid ? stride_bank_onehot : (stride_hold_bank_onehot_q & {BANKS{stride_hold_vld_q}});
    assign stride_offer_unique = stride_valid_copies[BANKS] ? stride_unique : stride_hold_unique_q;
    assign stride_offer_cnt  = stride_valid ? {HOLD_CNT_WIDTH{1'b0}} : stride_hold_cnt_q;
    assign stream_offer_bank_onehot = stream_valid ? stream_bank_onehot : (stream_hold_bank_onehot_q & {BANKS{stream_hold_vld_q}});
    assign stream_offer_unique = stream_valid_copies[BANKS] ? stream_unique : stream_hold_unique_q;
    assign stream_offer_cnt  = stream_valid ? {HOLD_CNT_WIDTH{1'b0}} : stream_hold_cnt_q;
    assign sms_offer_line_addr = sms_valid_copy ? sms_line_addr : sms_hold_line_addr_q;
    assign sms_offer_cnt  = sms_valid_copy ? {HOLD_CNT_WIDTH{1'b0}} : sms_hold_cnt_q;
    assign stride_want_bank = stride_offer_bank_onehot & {BANKS{pf_enable}};
    assign stream_want_bank = stream_offer_bank_onehot & {BANKS{pf_enable}};
    assign new_stream_want_bank = stream_bank_onehot & {BANKS{pf_enable}};
    assign held_stream_want_bank = stream_hold_bank_onehot_q & {BANKS{stream_hold_vld_q & pf_enable}};
    assign stride_win_bank  = stride_want_bank & pf_req_ready;
    assign stride_sent = |stride_win_bank;
    assign new_stride_want_bank = stride_bank_onehot & {BANKS{pf_enable}};
    assign held_stride_want_bank = stride_hold_bank_onehot_q & {BANKS{stride_hold_vld_q & pf_enable}};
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
    assign case_sel_onehot = {stride_valid & stream_valid, ~stride_valid & stream_valid,
                         stride_valid & ~stream_valid, ~stride_valid & ~stream_valid};
    genvar stream_case_idx;
    generate
        for (stream_case_idx = 0; stream_case_idx < 2; stream_case_idx = stream_case_idx + 1) begin : g_stream_case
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
        end
    endgenerate
    l1d_pf3_mux4oh #(.WIDTH (CASE_WIN_WIDTH), .NUM_INPUTS (NUM_CASES)) u_case_win_select (
        .sel_onehot (case_sel_onehot),
        .value_3    (case_win_banks[3*CASE_WIN_WIDTH +: CASE_WIN_WIDTH]),
        .value_2    (case_win_banks[2*CASE_WIN_WIDTH +: CASE_WIN_WIDTH]),
        .value_1    (case_win_banks[1*CASE_WIN_WIDTH +: CASE_WIN_WIDTH]),
        .value_0    (case_win_banks[0 +: CASE_WIN_WIDTH]),
        .selected_value    ({stream_win_bank, sms_win_bank})
    );
    always @* begin : keep_terms_proc
        integer case_idx;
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
        end
    end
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
        integer bank_idx;
        for (bank_idx = 0; bank_idx < BANKS; bank_idx = bank_idx + 1) begin
            pf_req_valid_next[bank_idx] = stride_win_bank[bank_idx] | stream_win_bank[bank_idx]
                                   | sms_win_bank[bank_idx];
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
        end
    end
    genvar line_bank_idx;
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
        end
    endgenerate
    always @(posedge clk) begin : pf_req_reg_proc
        if (rst) begin
            pf_req_valid  <= {BANKS{1'b0}};
            pf_req_unique <= {BANKS{1'b0}};
        end
        else begin
            pf_req_valid  <= pf_req_valid_next;
            pf_req_unique <= pf_req_unique_next;
        end
        pf_req_line_addr <= pf_req_line_addr_next;
    end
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
        end
        stride_hold_cnt_q <= stride_hold_cnt_sum[HOLD_CNT_WIDTH-1:0];
        stream_hold_cnt_q <= stream_hold_cnt_sum[HOLD_CNT_WIDTH-1:0];
        sms_hold_cnt_q <= sms_waits_credit ? sms_offer_cnt : sms_hold_cnt_sum[HOLD_CNT_WIDTH-1:0];
    end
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
    end
    assign stream_held = stream_hold_vld_q;
    assign sms_held = sms_hold_vld_q;
    assign new_sms_waits_credit  = ~(|(sms_bank_onehot & sms_credit_ok_q)) & pf_enable;
    assign held_sms_waits_credit  = sms_hold_vld_q & ~(|(sms_hold_bank_onehot_q & sms_credit_ok_q)) & pf_enable;
    assign sms_waits_credit   = sms_valid ? new_sms_waits_credit : held_sms_waits_credit;
    assign sms_credit_timeout = sms_waits_credit & (sms_credit_wait_cnt_q == WAIT_LAST);
    always @* begin : credit_next_proc
        integer bank_idx;
        for (bank_idx = 0; bank_idx < BANKS; bank_idx = bank_idx + 1) begin
            bank_credit_cnt = sms_credit_cnt_q[bank_idx*CREDIT_CNT_WIDTH +: CREDIT_CNT_WIDTH];
            credit_cnt_if_sent  = (pf_feedback_valid[bank_idx] && (bank_credit_cnt != {CREDIT_CNT_WIDTH{1'b0}}))
                          ? bank_credit_cnt : (bank_credit_cnt + 1'b1);
            credit_cnt_if_not_sent = (pf_feedback_valid[bank_idx] && (bank_credit_cnt != {CREDIT_CNT_WIDTH{1'b0}}))
                          ? (bank_credit_cnt - 1'b1) : bank_credit_cnt;
            credit_if_sent_all[bank_idx*(CREDIT_CNT_WIDTH+1) +: CREDIT_CNT_WIDTH+1] =
                {(credit_cnt_if_sent < CREDIT_MAX), credit_cnt_if_sent};
            credit_if_not_sent_all[bank_idx*(CREDIT_CNT_WIDTH+1) +: CREDIT_CNT_WIDTH+1] =
                {(credit_cnt_if_not_sent < CREDIT_MAX), credit_cnt_if_not_sent};
        end
    end
    genvar credit_bank_idx;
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
            end
        end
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
            end
        end
    end
endmodule
`default_nettype wire
`endif
