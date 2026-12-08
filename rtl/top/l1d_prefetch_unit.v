`ifndef L1D_PREFETCH_UNIT_V
`define L1D_PREFETCH_UNIT_V
`default_nettype none
`include "l1d_defines.vh"
module l1d_prefetch_unit #(
    `L1D_PARAMS,
    parameter PF_HOLD_MAX = `L1D_PF_HOLD_MAX,
    parameter PF_PHYSICAL_ADDR_WIDTH     = 56,
    parameter PF_REGION_BYTES = 2048,
    parameter PF_TRAIN_FRONT = `L1D_PF_TRAIN_FRONT,
    parameter PF_FRONT_DEPTH = 8
) (
    clk, rst, pf_enable,
    train_valid, train_pc, train_addr, train_triple_offset, train_is_store, train_miss,
    train_pf_hit, train_no_train,
    front_valid, front_pc, front_addr, front_store,
    evict_valid, evict_line_addr,
    pf_feedback_valid, pf_feedback_line_addr, pf_feedback_result,
    pf_req_ready, pf_req_valid, pf_req_line_addr, pf_req_unique
);
    `include "l1d_fields.vh"
    localparam BANKS = NUM_BANKS;
    localparam TRAIN_TRIPLE_WIDTH = $clog2(`L1D_PF_PAGE_BYTES) + 2;
    localparam SMS_LINE_IN_REGION_WIDTH = $clog2(PF_REGION_BYTES / LINE_BYTES);
    localparam SMS_PATTERN_WIDTH = (1 << SMS_LINE_IN_REGION_WIDTH);
    localparam FRONT_PORTS = 3;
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
    input  wire [BANKS-1:0]             train_valid;
    input  wire [BANKS*PC_WIDTH-1:0]        train_pc;
    input  wire [BANKS*ADDR_WIDTH-1:0]      train_addr;
    input  wire [BANKS*TRAIN_TRIPLE_WIDTH-1:0] train_triple_offset;
    input  wire [BANKS-1:0]             train_is_store;
    input  wire [BANKS-1:0]             train_miss;
    input  wire [BANKS-1:0]             train_pf_hit;
    input  wire [BANKS-1:0]             train_no_train;
    input  wire [FRONT_PORTS-1:0]            front_valid;
    input  wire [FRONT_PORTS*PC_WIDTH-1:0]   front_pc;
    input  wire [FRONT_PORTS*ADDR_WIDTH-1:0] front_addr;
    input  wire [FRONT_PORTS-1:0]            front_store;
    input  wire [BANKS-1:0]             evict_valid;
    input  wire [BANKS*LINE_ADDR_WIDTH-1:0] evict_line_addr;
    input  wire [BANKS-1:0]             pf_feedback_valid;
    input  wire [BANKS*LINE_ADDR_WIDTH-1:0] pf_feedback_line_addr;
    input  wire [BANKS*2-1:0]           pf_feedback_result;
    input  wire [BANKS-1:0]             pf_req_ready;
    output wire [BANKS-1:0]             pf_req_valid;
    output wire [BANKS*LINE_ADDR_WIDTH-1:0] pf_req_line_addr;
    output wire [BANKS-1:0]             pf_req_unique;
    wire                   stride_clear;
    wire                   stride_valid;
    wire [BANKS:0]            stride_valid_copies;
    wire [LINE_ADDR_WIDTH-1:0] stride_line_addr;
    wire [BANKS-1:0]          stride_bank_onehot;
    wire                   stride_unique;
    wire                   stream_valid;
    wire [BANKS:0]            stream_valid_copies;
    wire [LINE_ADDR_WIDTH-1:0] stream_line_addr;
    wire [LINE_ADDR_WIDTH-1:0] stream_scan_line_addr;
    wire [LINE_ADDR_WIDTH-1:0] stream_direct_line_addr;
    wire                   stream_pick_scan;
    wire [BANKS-1:0]          stream_bank_onehot;
    wire                   stream_unique;
    wire                   stream_held;
    wire                   sms_valid;
    wire                   sms_valid_copy;
    wire [LINE_ADDR_WIDTH-1:0] sms_line_addr;
    wire [LINE_ADDR_WIDTH-1:0] sms_scan_line_addr;
    wire [LINE_ADDR_WIDTH-1:0] sms_direct_line_addr;
    wire                   sms_pick_scan;
    wire [BANKS-1:0]          sms_bank_onehot;
    wire                   sms_held;
    wire                   load_valid;
    wire [PF_PHYSICAL_ADDR_WIDTH-OFFSET_WIDTH-SMS_LINE_IN_REGION_WIDTH-1:0] load_region;
    wire [SMS_LINE_IN_REGION_WIDTH-1:0]   load_trigger_line;
    wire [SMS_LINE_IN_REGION_WIDTH-1:0]   load_first_line;
    wire [BANKS-1:0]          load_first_bank_onehot;
    wire [SMS_LINE_IN_REGION_WIDTH-1:0]   load_second_line;
    wire [SMS_PATTERN_WIDTH-1:0]   load_rest_mask;
    wire                   feedback_unused;
    wire                   stride_valid_raw;
    wire [BANKS:0]         stride_valid_copies_raw;
    wire                   stream_valid_raw;
    wire [BANKS:0]         stream_valid_copies_raw;
    wire                   sms_valid_raw;
    wire                   sms_valid_copy_raw;
    wire [BANKS-1:0]                    engine_train_valid;
    wire [BANKS*PC_WIDTH-1:0]           engine_train_pc;
    wire [BANKS*ADDR_WIDTH-1:0]         engine_train_addr;
    wire [BANKS*TRAIN_TRIPLE_WIDTH-1:0] engine_triple_offset;
    wire [BANKS-1:0]                    engine_train_is_store;
    wire [BANKS-1:0]                    engine_train_miss;
    wire [BANKS-1:0]                    engine_train_pf_hit;
    wire [BANKS-1:0]                    engine_train_no_train;
    wire [BANKS-1:0]                    stream_push_valid;
    wire [BANKS*ADDR_WIDTH-1:0]         stream_push_addr;
    assign stride_clear = 1'b0;
    assign feedback_unused    = &{1'b0, pf_feedback_line_addr, pf_feedback_result};
    assign stride_valid        = stride_valid_raw & PF_ENGINE_ENABLE[0];
    assign stride_valid_copies = stride_valid_copies_raw & {(BANKS+1){PF_ENGINE_ENABLE[0]}};
    assign stream_valid        = stream_valid_raw & PF_ENGINE_ENABLE[1];
    assign stream_valid_copies = stream_valid_copies_raw & {(BANKS+1){PF_ENGINE_ENABLE[1]}};
    assign sms_valid           = sms_valid_raw & PF_ENGINE_ENABLE[2];
    assign sms_valid_copy      = sms_valid_copy_raw & PF_ENGINE_ENABLE[2];
    generate
        if (PF_TRAIN_FRONT != 0) begin : g_front
            wire                          queue_valid;
            wire [PC_WIDTH-1:0]           queue_pc;
            wire [ADDR_WIDTH-1:0]         queue_addr;
            wire [TRAIN_TRIPLE_WIDTH-1:0] queue_triple_offset;
            wire                          queue_store;
            l1d_pf3_train_queue #(
                .PORTS      (FRONT_PORTS),
                .PC_WIDTH   (PC_WIDTH),
                .ADDR_WIDTH (ADDR_WIDTH),
                .DEPTH      (PF_FRONT_DEPTH),
                .PAGE_BYTES (`L1D_PF_PAGE_BYTES)
            ) u_train_queue (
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
            assign engine_train_valid    = {{(BANKS-1){1'b0}}, queue_valid};
            assign engine_train_pc       = {{((BANKS-1)*PC_WIDTH){1'b0}}, queue_pc};
            assign engine_train_addr     = {{((BANKS-1)*ADDR_WIDTH){1'b0}}, queue_addr};
            assign engine_triple_offset  = {{((BANKS-1)*TRAIN_TRIPLE_WIDTH){1'b0}},
                                            queue_triple_offset};
            assign engine_train_is_store = {{(BANKS-1){1'b0}}, queue_store};
            assign engine_train_miss     = {BANKS{1'b0}};
            assign engine_train_pf_hit   = {BANKS{1'b0}};
            assign engine_train_no_train = {BANKS{1'b0}};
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
            assign stream_push_valid     = {BANKS{1'b0}};
            assign stream_push_addr      = {(BANKS*ADDR_WIDTH){1'b0}};
        end
    endgenerate
    l1d_pf3_stride #(
        .BANKS         (BANKS),
        .PC_WIDTH       (PC_WIDTH),
        .ADDR_WIDTH     (ADDR_WIDTH),
        .PHYSICAL_ADDR_WIDTH       (PF_PHYSICAL_ADDR_WIDTH),
        .LINE_BYTES (LINE_BYTES),
        .PAGE_BYTES (`L1D_PF_PAGE_BYTES)
    ) u_stride (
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
        .BANKS         (BANKS),
        .ADDR_WIDTH     (ADDR_WIDTH),
        .PHYSICAL_ADDR_WIDTH       (PF_PHYSICAL_ADDR_WIDTH),
        .LINE_BYTES (LINE_BYTES),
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
    l1d_pf3_sms_core #(
        .BANKS         (BANKS),
        .PC_WIDTH       (PC_WIDTH),
        .ADDR_WIDTH     (ADDR_WIDTH),
        .PHYSICAL_ADDR_WIDTH       (PF_PHYSICAL_ADDR_WIDTH),
        .LINE_BYTES (LINE_BYTES),
        .REGION_BYTES (PF_REGION_BYTES),
        .LINE_ADDR_WIDTH     (LINE_ADDR_WIDTH)
    ) u_sms_core (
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
    l1d_pf3_sms_expand #(
        .BANKS           (BANKS),
        .LINE_ADDR_WIDTH       (LINE_ADDR_WIDTH),
        .REGION_NUMBER_WIDTH (PF_PHYSICAL_ADDR_WIDTH - OFFSET_WIDTH - SMS_LINE_IN_REGION_WIDTH),
        .LINE_IN_REGION_WIDTH        (SMS_LINE_IN_REGION_WIDTH)
    ) u_sms_expand (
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
    l1d_pf3_rank #(
        .BANKS       (BANKS),
        .LINE_ADDR_WIDTH   (LINE_ADDR_WIDTH),
        .HOLD_MAX (PF_HOLD_MAX)
    ) u_rank (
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
