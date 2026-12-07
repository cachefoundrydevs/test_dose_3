`ifndef L1D_PF3_RANK_V
`define L1D_PF3_RANK_V
`default_nettype none
module l1d_pf3_rank (
    input  wire                 clk,
    input  wire                 rst,
    input  wire                 pf_enable,
    input  wire [3:0]        pf_req_ready,
    input  wire                 stride_valid,
    input  wire [4:0]          stride_valid_copies,
    input  wire [57:0]    stride_line_addr,
    input  wire [3:0]        stride_bank_onehot,
    input  wire                 stride_unique,
    input  wire                 stream_valid,
    input  wire [4:0]          stream_valid_copies,
    input  wire [57:0]    stream_line_addr,
    input  wire [57:0]    stream_scan_line_addr,
    input  wire [57:0]    stream_direct_line_addr,
    input  wire                 stream_pick_scan,
    input  wire [3:0]        stream_bank_onehot,
    input  wire                 stream_unique,
    input  wire                 sms_valid,
    input  wire                 sms_valid_copy,
    input  wire [57:0]    sms_line_addr,
    input  wire [57:0]    sms_scan_line_addr,
    input  wire [57:0]    sms_direct_line_addr,
    input  wire                 sms_pick_scan,
    input  wire [3:0]        sms_bank_onehot,
    input  wire [3:0]        pf_feedback_valid,
    output wire                 stream_held,
    output wire                 sms_held,
    output reg  [3:0]        pf_req_valid,
    output reg  [231:0] pf_req_line_addr,
    output reg  [3:0]        pf_req_unique
);
    reg                  stride_hold_vld_q;
    reg  [57:0]    stride_hold_line_addr_q;
    reg  [3:0]        stride_hold_bank_onehot_q;
    reg                  stride_hold_unique_q;
    reg  [1:0]    stride_hold_cnt_q;
    reg                  stream_hold_vld_q;
    reg  [57:0]    stream_hold_line_addr_q;
    reg  [3:0]        stream_hold_bank_onehot_q;
    reg                  stream_hold_unique_q;
    reg  [1:0]    stream_hold_cnt_q;
    reg                  sms_hold_vld_q;
    reg  [57:0]    sms_hold_line_addr_q;
    reg  [3:0]        sms_hold_bank_onehot_q;
    reg  [1:0]    sms_hold_cnt_q;
    reg  [7:0] sms_credit_cnt_q;
    reg  [3:0]        sms_credit_ok_q;
    reg  [6:0]    sms_credit_wait_cnt_q;
    reg  [7:0] sms_credit_cnt_next;
    reg  [1:0]    bank_credit_cnt;
    reg  [1:0]    credit_cnt_if_sent;
    reg  [1:0]    credit_cnt_if_not_sent;
    reg  [3:0]        sms_credit_ok_next;
    reg  [11:0] credit_if_sent_all;
    reg  [11:0] credit_if_not_sent_all;
    wire [11:0] credit_picked;
    wire                 stride_offer;
    wire [3:0]        stride_offer_bank_onehot;
    wire                 stride_offer_unique;
    wire [1:0]    stride_offer_cnt;
    wire [3:0]        stream_offer_bank_onehot;
    wire                 stream_offer_unique;
    wire [1:0]    stream_offer_cnt;
    wire [57:0]    sms_offer_line_addr;
    wire [1:0]    sms_offer_cnt;
    wire [2:0]      stride_hold_cnt_sum = {1'b0, stride_offer_cnt} + 2'd1;
    wire [2:0]      stream_hold_cnt_sum = {1'b0, stream_offer_cnt} + 2'd1;
    wire [2:0]      sms_hold_cnt_sum = {1'b0, sms_offer_cnt} + 2'd1;
    wire [3:0]        stride_want_bank;
    wire [3:0]        stream_want_bank;
    wire [3:0]        stride_win_bank;
    wire [3:0]        stream_win_bank;
    wire [3:0]        sms_win_bank;
    wire                 stride_sent;
    wire                 stride_keep;
    wire                 stream_keep;
    wire                 sms_keep;
    wire                 sms_waits_credit;
    wire [3:0]        new_stride_want_bank;
    wire [3:0]        held_stride_want_bank;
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
    wire [4:0]     sms_scan_line_match;
    wire [4:0]     sms_direct_line_match;
    wire [4:0]     sms_line_match_pick;
    wire [3:0]     stream_scan_line_match;
    wire [3:0]     stream_direct_line_match;
    wire [3:0]     stream_line_match_pick;
    wire                 stream_scan_match_new_sms;
    wire                 stream_direct_match_new_sms;
    wire                 new_sms_waits_credit;
    wire                 held_sms_waits_credit;
    wire [31:0] case_win_banks;
    wire [23:0] case_keep_bits;
    reg  [3:0]    stream_keep_terms;
    reg  [3:0]    stream_drop_terms;
    reg  [7:0]  sms_keep_terms;
    reg  [7:0]  sms_drop_terms;
    wire [3:0]    case_sel_onehot;
    wire                 sms_credit_timeout;
    reg  [3:0]        pf_req_valid_next;
    wire [231:0] pf_req_line_addr_next;
    reg  [3:0]        pf_req_unique_next;
    reg  [57:0]    stream_or_sms_line_new;
    reg  [57:0]    stream_or_sms_line_held;
    reg  [927:0] case_line_addr;
    reg  [15:0] line_case_sel_onehot;
    wire [3:0]        new_stream_want_bank;
    wire [3:0]        held_stream_want_bank;
    assign stride_offer      = stride_valid | stride_hold_vld_q;
    assign stride_offer_bank_onehot = stride_valid ? stride_bank_onehot : (stride_hold_bank_onehot_q & {4{stride_hold_vld_q}});
    assign stride_offer_unique = stride_valid_copies[4] ? stride_unique : stride_hold_unique_q;
    assign stride_offer_cnt  = stride_valid ? {2{1'b0}} : stride_hold_cnt_q;
    assign stream_offer_bank_onehot = stream_valid ? stream_bank_onehot : (stream_hold_bank_onehot_q & {4{stream_hold_vld_q}});
    assign stream_offer_unique = stream_valid_copies[4] ? stream_unique : stream_hold_unique_q;
    assign stream_offer_cnt  = stream_valid ? {2{1'b0}} : stream_hold_cnt_q;
    assign sms_offer_line_addr = sms_valid_copy ? sms_line_addr : sms_hold_line_addr_q;
    assign sms_offer_cnt  = sms_valid_copy ? {2{1'b0}} : sms_hold_cnt_q;
    assign stride_want_bank = stride_offer_bank_onehot & {4{pf_enable}};
    assign stream_want_bank = stream_offer_bank_onehot & {4{pf_enable}};
    assign new_stream_want_bank = stream_bank_onehot & {4{pf_enable}};
    assign held_stream_want_bank = stream_hold_bank_onehot_q & {4{stream_hold_vld_q & pf_enable}};
    assign stride_win_bank  = stride_want_bank & pf_req_ready;
    assign stride_sent = |stride_win_bank;
    assign new_stride_want_bank = stride_bank_onehot & {4{pf_enable}};
    assign held_stride_want_bank = stride_hold_bank_onehot_q & {4{stride_hold_vld_q & pf_enable}};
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
            l1d_pf3_rank_low #(.STREAM_NEW_CASE (stream_case_idx)) u_new_stride_rank_low (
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
                .stream_win_bank        (case_win_banks[(2*stream_case_idx+1)*8 + 4 +: 4]),
                .sms_win_bank        (case_win_banks[(2*stream_case_idx+1)*8 +: 4]),
                .stream_would_keep       (case_keep_bits[(2*stream_case_idx+1)*6 + 5]),
                .stream_duplicate        (case_keep_bits[(2*stream_case_idx+1)*6 + 4]),
                .new_sms_would_keep      (case_keep_bits[(2*stream_case_idx+1)*6 + 3]),
                .new_sms_duplicate       (case_keep_bits[(2*stream_case_idx+1)*6 + 2]),
                .held_sms_would_keep      (case_keep_bits[(2*stream_case_idx+1)*6 + 1]),
                .held_sms_duplicate       (case_keep_bits[(2*stream_case_idx+1)*6])
            );
            l1d_pf3_rank_low #(.STREAM_NEW_CASE (stream_case_idx)) u_held_stride_rank_low (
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
                .stream_win_bank        (case_win_banks[(2*stream_case_idx)*8 + 4 +: 4]),
                .sms_win_bank        (case_win_banks[(2*stream_case_idx)*8 +: 4]),
                .stream_would_keep       (case_keep_bits[(2*stream_case_idx)*6 + 5]),
                .stream_duplicate        (case_keep_bits[(2*stream_case_idx)*6 + 4]),
                .new_sms_would_keep      (case_keep_bits[(2*stream_case_idx)*6 + 3]),
                .new_sms_duplicate       (case_keep_bits[(2*stream_case_idx)*6 + 2]),
                .held_sms_would_keep      (case_keep_bits[(2*stream_case_idx)*6 + 1]),
                .held_sms_duplicate       (case_keep_bits[(2*stream_case_idx)*6])
            );
        end
    endgenerate
    l1d_pf3_mux4oh #(.WIDTH (8), .NUM_INPUTS (4)) u_case_win_select (
        .sel_onehot (case_sel_onehot),
        .value_3    (case_win_banks[24 +: 8]),
        .value_2    (case_win_banks[16 +: 8]),
        .value_1    (case_win_banks[8 +: 8]),
        .value_0    (case_win_banks[0 +: 8]),
        .selected_value    ({stream_win_bank, sms_win_bank})
    );
    always @* begin : keep_terms_proc
        integer case_idx;
        for (case_idx = 0; case_idx < 4; case_idx = case_idx + 1) begin
            stream_keep_terms[case_idx]   = case_sel_onehot[case_idx]
                                    & case_keep_bits[case_idx*6 + 5];
            stream_drop_terms[case_idx] = case_keep_bits[case_idx*6 + 4];
            sms_keep_terms[2*case_idx + 1]   = case_sel_onehot[case_idx] & sms_valid
                                          & case_keep_bits[case_idx*6 + 3];
            sms_drop_terms[2*case_idx + 1] = case_keep_bits[case_idx*6 + 2];
            sms_keep_terms[2*case_idx]       = case_sel_onehot[case_idx] & ~sms_valid
                                          & case_keep_bits[case_idx*6 + 1];
            sms_drop_terms[2*case_idx]     = case_keep_bits[case_idx*6];
        end
    end
    l1d_pf3_keep_or #(.TERMS (4)) u_stream_keep_or (
        .keep_terms   (stream_keep_terms),
        .drop_terms (stream_drop_terms),
        .any_kept  (stream_keep)
    );
    l1d_pf3_keep_or #(.TERMS (8)) u_sms_keep_or (
        .keep_terms   (sms_keep_terms),
        .drop_terms (sms_drop_terms),
        .any_kept  (sms_keep)
    );
    always @* begin : pf_req_next_proc
        integer bank_idx;
        for (bank_idx = 0; bank_idx < 4; bank_idx = bank_idx + 1) begin
            pf_req_valid_next[bank_idx] = stride_win_bank[bank_idx] | stream_win_bank[bank_idx]
                                   | sms_win_bank[bank_idx];
            stream_or_sms_line_new = new_stream_want_bank[bank_idx] ? stream_line_addr : sms_offer_line_addr;
            stream_or_sms_line_held = held_stream_want_bank[bank_idx] ? stream_hold_line_addr_q : sms_offer_line_addr;
            case_line_addr[(bank_idx*4 + 3)*58 +: 58] =
                new_stride_want_bank[bank_idx] ? stride_line_addr : stream_or_sms_line_new;
            case_line_addr[(bank_idx*4 + 2)*58 +: 58] =
                held_stride_want_bank[bank_idx] ? stride_hold_line_addr_q : stream_or_sms_line_new;
            case_line_addr[(bank_idx*4 + 1)*58 +: 58] =
                new_stride_want_bank[bank_idx] ? stride_line_addr : stream_or_sms_line_held;
            case_line_addr[(bank_idx*4)*58 +: 58] =
                held_stride_want_bank[bank_idx] ? stride_hold_line_addr_q : stream_or_sms_line_held;
            line_case_sel_onehot[bank_idx*4 +: 4] = {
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
        for (line_bank_idx = 0; line_bank_idx < 4; line_bank_idx = line_bank_idx + 1) begin : g_line_select
            l1d_pf3_mux4oh #(.WIDTH (58), .NUM_INPUTS (4)) u_line_select (
                .sel_onehot (line_case_sel_onehot[line_bank_idx*4 +: 4]),
                .value_3    (case_line_addr[(line_bank_idx*4 + 3)*58 +: 58]),
                .value_2    (case_line_addr[(line_bank_idx*4 + 2)*58 +: 58]),
                .value_1    (case_line_addr[(line_bank_idx*4 + 1)*58 +: 58]),
                .value_0    (case_line_addr[(line_bank_idx*4)*58 +: 58]),
                .selected_value    (pf_req_line_addr_next[line_bank_idx*58 +: 58])
            );
        end
    endgenerate
    always @(posedge clk) begin : pf_req_reg_proc
        if (rst) begin
            pf_req_valid  <= {4{1'b0}};
            pf_req_unique <= {4{1'b0}};
        end
        else begin
            pf_req_valid  <= pf_req_valid_next;
            pf_req_unique <= pf_req_unique_next;
        end
        pf_req_line_addr <= pf_req_line_addr_next;
    end
    assign stride_keep = stride_offer & ~stride_sent & (stride_offer_cnt != 2'd1);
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
        stride_hold_cnt_q <= stride_hold_cnt_sum[1:0];
        stream_hold_cnt_q <= stream_hold_cnt_sum[1:0];
        sms_hold_cnt_q <= sms_waits_credit ? sms_offer_cnt : sms_hold_cnt_sum[1:0];
    end
    always @(posedge clk) begin : hold_data_proc
        if (stride_valid_copies[4]) begin
            stride_hold_line_addr_q <= stride_line_addr;
            stride_hold_bank_onehot_q <= stride_bank_onehot;
            stride_hold_unique_q <= stride_unique;
        end
        if (stream_valid_copies[4]) begin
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
    assign sms_credit_timeout = sms_waits_credit & (sms_credit_wait_cnt_q == 7'd64);
    always @* begin : credit_next_proc
        integer bank_idx;
        for (bank_idx = 0; bank_idx < 4; bank_idx = bank_idx + 1) begin
            bank_credit_cnt = sms_credit_cnt_q[bank_idx*2 +: 2];
            credit_cnt_if_sent  = (pf_feedback_valid[bank_idx] && (bank_credit_cnt != {2{1'b0}}))
                          ? bank_credit_cnt : (bank_credit_cnt + 1'b1);
            credit_cnt_if_not_sent = (pf_feedback_valid[bank_idx] && (bank_credit_cnt != {2{1'b0}}))
                          ? (bank_credit_cnt - 1'b1) : bank_credit_cnt;
            credit_if_sent_all[bank_idx*3 +: 3] =
                {(credit_cnt_if_sent < 2'd2), credit_cnt_if_sent};
            credit_if_not_sent_all[bank_idx*3 +: 3] =
                {(credit_cnt_if_not_sent < 2'd2), credit_cnt_if_not_sent};
        end
    end
    genvar credit_bank_idx;
    generate
        for (credit_bank_idx = 0; credit_bank_idx < 4; credit_bank_idx = credit_bank_idx + 1) begin : g_credit_select
            l1d_pf3_mux2 #(.WIDTH (3)) u_credit_select (
                .sel (sms_win_bank[credit_bank_idx]),
                .value_if_sel (credit_if_sent_all[credit_bank_idx*3 +: 3]),
                .value_if_not_sel (credit_if_not_sent_all[credit_bank_idx*3 +: 3]),
                .selected_value (credit_picked[credit_bank_idx*3 +: 3])
            );
            always @* begin : credit_split_proc
                sms_credit_cnt_next[credit_bank_idx*2 +: 2] =
                    credit_picked[credit_bank_idx*3 +: 2]
                    & {2{~sms_credit_timeout}};
                sms_credit_ok_next[credit_bank_idx] = credit_picked[credit_bank_idx*3 + 2]
                                   | sms_credit_timeout;
            end
        end
    endgenerate
    always @(posedge clk) begin : credit_proc
        if (rst) begin
            sms_credit_cnt_q    <= {8{1'b0}};
            sms_credit_ok_q <= {4{1'b1}};
            sms_credit_wait_cnt_q      <= {7{1'b0}};
        end
        else begin
            sms_credit_cnt_q    <= sms_credit_cnt_next;
            sms_credit_ok_q <= sms_credit_ok_next;
            if (sms_waits_credit && !sms_credit_timeout) begin
                sms_credit_wait_cnt_q <= sms_credit_wait_cnt_q + 1'b1;
            end
            else begin
                sms_credit_wait_cnt_q <= {7{1'b0}};
            end
        end
    end
endmodule
`default_nettype wire
`endif
