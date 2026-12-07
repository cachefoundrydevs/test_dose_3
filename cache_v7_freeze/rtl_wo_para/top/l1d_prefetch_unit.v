`ifndef L1D_PREFETCH_UNIT_V
`define L1D_PREFETCH_UNIT_V
`default_nettype none
`include "l1d_defines.vh"
module l1d_prefetch_unit #(
    parameter PF_TRAIN_FRONT = `L1D_PF_TRAIN_FRONT
) (
    clk, rst, pf_enable,
    train_valid, train_pc, train_addr, train_triple_offset, train_is_store, train_miss,
    train_pf_hit, train_no_train,
    front_valid, front_pc, front_addr, front_store,
    evict_valid, evict_line_addr,
    pf_feedback_valid, pf_feedback_line_addr, pf_feedback_result,
    pf_req_ready, pf_req_valid, pf_req_line_addr, pf_req_unique
);
`ifdef VISHWA_PF_ENGINES
    localparam [2:0] PF_ENGINE_ENABLE = `VISHWA_PF_ENGINES;
`else
    localparam [2:0] PF_ENGINE_ENABLE = 3'b111;
`endif
`ifdef VISHWA_PF_STREAM_DEPTH
    localparam PF_STREAM_LEAD_DEPTH = `VISHWA_PF_STREAM_DEPTH;
`else
    localparam PF_STREAM_LEAD_DEPTH = 4;
`endif
    input  wire                      clk;
    input  wire                      rst;
    input  wire                      pf_enable;
    input  wire [3:0]             train_valid;
    input  wire [255:0]        train_pc;
    input  wire [255:0]      train_addr;
    input  wire [55:0] train_triple_offset;
    input  wire [3:0]             train_is_store;
    input  wire [3:0]             train_miss;
    input  wire [3:0]             train_pf_hit;
    input  wire [3:0]             train_no_train;
    input  wire [2:0]            front_valid;
    input  wire [191:0]   front_pc;
    input  wire [191:0] front_addr;
    input  wire [2:0]            front_store;
    input  wire [3:0]             evict_valid;
    input  wire [231:0] evict_line_addr;
    input  wire [3:0]             pf_feedback_valid;
    input  wire [231:0] pf_feedback_line_addr;
    input  wire [7:0]           pf_feedback_result;
    input  wire [3:0]             pf_req_ready;
    output wire [3:0]             pf_req_valid;
    output wire [231:0] pf_req_line_addr;
    output wire [3:0]             pf_req_unique;
    wire                   stride_clear;
    wire                   stride_valid;
    wire [4:0]            stride_valid_copies;
    wire [57:0] stride_line_addr;
    wire [3:0]          stride_bank_onehot;
    wire                   stride_unique;
    wire                   stream_valid;
    wire [4:0]            stream_valid_copies;
    wire [57:0] stream_line_addr;
    wire [57:0] stream_scan_line_addr;
    wire [57:0] stream_direct_line_addr;
    wire                   stream_pick_scan;
    wire [3:0]          stream_bank_onehot;
    wire                   stream_unique;
    wire                   stream_held;
    wire                   sms_valid;
    wire                   sms_valid_copy;
    wire [57:0] sms_line_addr;
    wire [57:0] sms_scan_line_addr;
    wire [57:0] sms_direct_line_addr;
    wire                   sms_pick_scan;
    wire [3:0]          sms_bank_onehot;
    wire                   sms_held;
    wire                   load_valid;
    wire [44:0] load_region;
    wire [4:0]   load_trigger_line;
    wire [4:0]   load_first_line;
    wire [3:0]          load_first_bank_onehot;
    wire [4:0]   load_second_line;
    wire [31:0]   load_rest_mask;
    wire                   feedback_unused;
    wire                   stride_valid_raw;
    wire [4:0]         stride_valid_copies_raw;
    wire                   stream_valid_raw;
    wire [4:0]         stream_valid_copies_raw;
    wire                   sms_valid_raw;
    wire                   sms_valid_copy_raw;
    wire [3:0]                    engine_train_valid;
    wire [255:0]           engine_train_pc;
    wire [255:0]         engine_train_addr;
    wire [55:0] engine_triple_offset;
    wire [3:0]                    engine_train_is_store;
    wire [3:0]                    engine_train_miss;
    wire [3:0]                    engine_train_pf_hit;
    wire [3:0]                    engine_train_no_train;
    wire [3:0]                    stream_push_valid;
    wire [255:0]         stream_push_addr;
    assign stride_clear = 1'b0;
    assign feedback_unused    = &{1'b0, pf_feedback_line_addr, pf_feedback_result};
    assign stride_valid        = stride_valid_raw & PF_ENGINE_ENABLE[0];
    assign stride_valid_copies = stride_valid_copies_raw & {5{PF_ENGINE_ENABLE[0]}};
    assign stream_valid        = stream_valid_raw & PF_ENGINE_ENABLE[1];
    assign stream_valid_copies = stream_valid_copies_raw & {5{PF_ENGINE_ENABLE[1]}};
    assign sms_valid           = sms_valid_raw & PF_ENGINE_ENABLE[2];
    assign sms_valid_copy      = sms_valid_copy_raw & PF_ENGINE_ENABLE[2];
    generate
        if (PF_TRAIN_FRONT != 0) begin : g_front
            wire                          queue_valid;
            wire [63:0]           queue_pc;
            wire [63:0]         queue_addr;
            wire [13:0] queue_triple_offset;
            wire                          queue_store;
            l1d_pf3_train_queue u_train_queue (
                .clk               (clk),
                .rst               (rst),
                .pf_enable         (pf_enable),
                .in_valid          (front_valid),
                .in_pc             (front_pc),
                .in_addr           (front_addr),
                .in_store          (front_store),
                .out_valid         (queue_valid),
                .out_pc            (queue_pc),
                .out_addr          (queue_addr),
                .out_triple_offset (queue_triple_offset),
                .out_store         (queue_store)
            );
            assign engine_train_valid    = {{3{1'b0}}, queue_valid};
            assign engine_train_pc       = {{192{1'b0}}, queue_pc};
            assign engine_train_addr     = {{192{1'b0}}, queue_addr};
            assign engine_triple_offset  = {{42{1'b0}},
                                            queue_triple_offset};
            assign engine_train_is_store = {{3{1'b0}}, queue_store};
            assign engine_train_miss     = {4{1'b0}};
            assign engine_train_pf_hit   = {4{1'b0}};
            assign engine_train_no_train = {4{1'b0}};
            assign stream_push_valid     = train_valid & ~train_no_train
                                           & (train_miss | train_pf_hit);
            assign stream_push_addr      = train_addr;
        end
        else begin : g_bank
            assign engine_train_valid    = train_valid;
            assign engine_train_pc       = train_pc;
            assign engine_train_addr     = train_addr;
            assign engine_triple_offset  = train_triple_offset;
            assign engine_train_is_store = train_is_store;
            assign engine_train_miss     = train_miss;
            assign engine_train_pf_hit   = train_pf_hit;
            assign engine_train_no_train = train_no_train;
            assign stream_push_valid     = {4{1'b0}};
            assign stream_push_addr      = {256{1'b0}};
        end
    endgenerate
    l1d_pf3_stride u_stride (
        .clk            (clk),
        .rst            (rst),
        .pf_enable      (pf_enable),
        .clear          (stride_clear),
        .train_valid    (engine_train_valid),
        .train_no_train (engine_train_no_train),
        .train_is_store (engine_train_is_store),
        .train_pc       (engine_train_pc),
        .train_addr     (engine_train_addr),
        .train_triple_offset (engine_triple_offset),
        .candidate_valid     (stride_valid_raw),
        .candidate_valid_copies  (stride_valid_copies_raw),
        .candidate_line_addr      (stride_line_addr),
        .candidate_bank_onehot      (stride_bank_onehot),
        .candidate_unique    (stride_unique)
    );
    l1d_pf3_stream #(
        .LEAD_DEPTH (PF_STREAM_LEAD_DEPTH),
        .FRONT_TRAIN (PF_TRAIN_FRONT)
    ) u_stream (
        .clk            (clk),
        .rst            (rst),
        .pf_enable      (pf_enable),
        .train_valid    (engine_train_valid),
        .train_no_train (engine_train_no_train),
        .train_addr     (engine_train_addr),
        .train_is_store (engine_train_is_store),
        .train_miss     (engine_train_miss),
        .train_pf_hit   (engine_train_pf_hit),
        .push_valid     (stream_push_valid),
        .push_addr      (stream_push_addr),
        .offer_held           (stream_held),
        .candidate_valid     (stream_valid_raw),
        .candidate_valid_data  (stream_valid_copies_raw),
        .candidate_line      (stream_line_addr),
        .candidate_line_scan   (stream_scan_line_addr),
        .candidate_line_direct (stream_direct_line_addr),
        .candidate_pick_scan   (stream_pick_scan),
        .candidate_bank      (stream_bank_onehot),
        .candidate_unique    (stream_unique)
    );
    l1d_pf3_sms_core u_sms_core (
        .clk             (clk),
        .rst             (rst),
        .pf_enable       (pf_enable),
        .train_valid     (engine_train_valid),
        .train_no_train  (engine_train_no_train),
        .train_pc        (engine_train_pc),
        .train_addr      (engine_train_addr),
        .evict_valid     (evict_valid),
        .evict_line_addr (evict_line_addr),
        .load_valid      (load_valid),
        .load_region     (load_region),
        .load_trigger_line       (load_trigger_line),
        .load_first_line      (load_first_line),
        .load_first_bank_onehot (load_first_bank_onehot),
        .load_second_line     (load_second_line),
        .load_rest_mask       (load_rest_mask)
    );
    l1d_pf3_sms_expand u_sms_expand (
        .clk             (clk),
        .rst             (rst),
        .pf_enable       (pf_enable),
        .load_valid      (load_valid),
        .load_region     (load_region),
        .load_trigger_line       (load_trigger_line),
        .load_first_line      (load_first_line),
        .load_first_bank_onehot (load_first_bank_onehot),
        .load_second_line     (load_second_line),
        .load_rest_mask       (load_rest_mask),
        .offer_held            (sms_held),
        .candidate_valid      (sms_valid_raw),
        .candidate_line       (sms_line_addr),
        .candidate_bank       (sms_bank_onehot),
        .candidate_valid_data   (sms_valid_copy_raw),
        .candidate_line_scan  (sms_scan_line_addr),
        .candidate_line_direct(sms_direct_line_addr),
        .candidate_pick_scan  (sms_pick_scan)
    );
    l1d_pf3_rank u_rank (
        .clk           (clk),
        .rst           (rst),
        .pf_enable     (pf_enable),
        .pf_req_ready  (pf_req_ready),
        .stride_valid       (stride_valid),
        .stride_valid_copies    (stride_valid_copies),
        .stride_line_addr        (stride_line_addr),
        .stride_bank_onehot        (stride_bank_onehot),
        .stride_unique      (stride_unique),
        .stream_valid       (stream_valid),
        .stream_valid_copies    (stream_valid_copies),
        .stream_line_addr        (stream_line_addr),
        .stream_scan_line_addr   (stream_scan_line_addr),
        .stream_direct_line_addr (stream_direct_line_addr),
        .stream_pick_scan   (stream_pick_scan),
        .stream_bank_onehot        (stream_bank_onehot),
        .stream_unique      (stream_unique),
        .sms_valid       (sms_valid),
        .sms_valid_copy    (sms_valid_copy),
        .sms_line_addr        (sms_line_addr),
        .sms_scan_line_addr   (sms_scan_line_addr),
        .sms_direct_line_addr (sms_direct_line_addr),
        .sms_pick_scan   (sms_pick_scan),
        .sms_bank_onehot        (sms_bank_onehot),
        .pf_feedback_valid      (pf_feedback_valid),
        .stream_held        (stream_held),
        .sms_held        (sms_held),
        .pf_req_valid  (pf_req_valid),
        .pf_req_line_addr   (pf_req_line_addr),
        .pf_req_unique (pf_req_unique)
    );
endmodule
`default_nettype wire
`endif
