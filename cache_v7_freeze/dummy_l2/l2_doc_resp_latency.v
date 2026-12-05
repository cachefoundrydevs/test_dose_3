`ifndef L2_DOC_RESP_LATENCY_V
`define L2_DOC_RESP_LATENCY_V
`default_nettype none
module l2_doc_resp_latency #(
    parameter L2_LATENCY        = 7,
    parameter DELAY_WRITES      = 0,
    parameter LINE_BYTES        = 64,
    parameter PACKET_ADDR_WIDTH = 64,
    parameter MASTER_ID_WIDTH   = 2,
    parameter ID_WIDTH          = 6,
    parameter REQ_PACKET_WIDTH  = PACKET_ADDR_WIDTH + 1 + MASTER_ID_WIDTH + ID_WIDTH + LINE_BYTES*8 + 3,
    parameter RSP_PACKET_WIDTH  = MASTER_ID_WIDTH + ID_WIDTH + LINE_BYTES*8 + 2
) (
    input  wire                        clk,
    input  wire                        rst,
    input  wire                        request_valid,
    input  wire                        request_ready,
    input  wire [REQ_PACKET_WIDTH-1:0] request_packet,
    input  wire                        bridge_rsp_valid,
    input  wire [RSP_PACKET_WIDTH-1:0] bridge_rsp_data,
    output wire                        bridge_rsp_ready,
    output wire                        cache_rsp_valid,
    input  wire                        cache_rsp_ready
);
    localparam LINE_WIDTH      = LINE_BYTES * 8;
    localparam REQ_TRID_LSB    = 3 + LINE_WIDTH;
    localparam REQ_RW_BIT      = REQ_TRID_LSB + ID_WIDTH + MASTER_ID_WIDTH;
    localparam RSP_TRID_LSB    = 2 + LINE_WIDTH;
    localparam ID_COUNT        = 1 << ID_WIDTH;
    localparam COUNT_WIDTH     = (L2_LATENCY > 1) ? $clog2(L2_LATENCY) : 1;
    localparam [COUNT_WIDTH-1:0] COUNT_START = (L2_LATENCY > 1) ? (L2_LATENCY - 1) : 0;
    localparam [COUNT_WIDTH-1:0] COUNT_ONE   = 1;
    localparam                   RIPE_AT_ONCE_READ = (L2_LATENCY <= 1) ? 1 : 0;
    localparam                   RIPE_AT_ONCE_WRITE = ((DELAY_WRITES == 0) || (L2_LATENCY <= 1)) ? 1 : 0;
    wire [ID_WIDTH-1:0]          request_trid;
    wire                         request_is_write;
    wire                         request_taken;
    wire                         request_ripe_at_once;
    wire [ID_WIDTH-1:0]          answer_trid;
    wire [ID_COUNT-1:0]          answer_trid_onehot;
    wire                         answer_old_enough;
    reg  [ID_COUNT-1:0]          ripe_q;
    reg  [ID_COUNT*COUNT_WIDTH-1:0] countdown_q;
    integer                      trid_idx;
    genvar                       trid_gen;
    assign request_trid         = request_packet[REQ_TRID_LSB +: ID_WIDTH];
    assign request_is_write     = request_packet[REQ_RW_BIT];
    assign request_taken        = request_valid & request_ready;
    assign request_ripe_at_once = request_is_write ? (RIPE_AT_ONCE_WRITE != 0) : (RIPE_AT_ONCE_READ != 0);
    assign answer_trid          = bridge_rsp_data[RSP_TRID_LSB +: ID_WIDTH];
    generate
        for (trid_gen = 0; trid_gen < ID_COUNT; trid_gen = trid_gen + 1) begin : g_trid_decode
            assign answer_trid_onehot[trid_gen] = (answer_trid == trid_gen);
        end
    endgenerate
    always @(posedge clk) begin : timer_proc
        if (rst) begin
            ripe_q      <= {ID_COUNT{1'b0}};
            countdown_q <= {(ID_COUNT*COUNT_WIDTH){1'b0}};
        end else begin
            for (trid_idx = 0; trid_idx < ID_COUNT; trid_idx = trid_idx + 1) begin
                if (request_taken && (request_trid == trid_idx)) begin
                    ripe_q[trid_idx] <= request_ripe_at_once;
                    countdown_q[trid_idx*COUNT_WIDTH +: COUNT_WIDTH] <= COUNT_START;
                end else begin
                    if (countdown_q[trid_idx*COUNT_WIDTH +: COUNT_WIDTH] == COUNT_ONE) begin
                        ripe_q[trid_idx] <= 1'b1;
                    end
                    if (countdown_q[trid_idx*COUNT_WIDTH +: COUNT_WIDTH] != {COUNT_WIDTH{1'b0}}) begin
                        countdown_q[trid_idx*COUNT_WIDTH +: COUNT_WIDTH]
                            <= countdown_q[trid_idx*COUNT_WIDTH +: COUNT_WIDTH] - COUNT_ONE;
                    end
                end
            end
        end
    end
    assign answer_old_enough = (L2_LATENCY == 0) ? 1'b1 : (|(answer_trid_onehot & ripe_q));
    assign cache_rsp_valid   = bridge_rsp_valid && answer_old_enough;
    assign bridge_rsp_ready  = cache_rsp_ready  && answer_old_enough;
endmodule
`default_nettype wire
`endif
