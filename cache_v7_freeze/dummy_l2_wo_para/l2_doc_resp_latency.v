`ifndef L2_DOC_RESP_LATENCY_V
`define L2_DOC_RESP_LATENCY_V
`default_nettype none
module l2_doc_resp_latency #(
    parameter L2_LATENCY        = 7
) (
    input  wire                        clk,
    input  wire                        rst,
    input  wire                        request_valid,
    input  wire                        request_ready,
    input  wire [587:0]                request_packet,
    input  wire                        bridge_rsp_valid,
    input  wire [521:0]                bridge_rsp_data,
    output wire                        bridge_rsp_ready,
    output wire                        cache_rsp_valid,
    input  wire                        cache_rsp_ready
);
    localparam COUNT_WIDTH     = (L2_LATENCY > 1) ? $clog2(L2_LATENCY) : 1;
    localparam [COUNT_WIDTH-1:0] COUNT_START = (L2_LATENCY > 1) ? (L2_LATENCY - 1) : 0;
    localparam [COUNT_WIDTH-1:0] COUNT_ONE   = 1;
    localparam                   RIPE_AT_ONCE_READ = (L2_LATENCY <= 1) ? 1 : 0;
    wire [5:0]                   request_trid;
    wire                         request_is_write;
    wire                         request_taken;
    wire                         request_ripe_at_once;
    wire [5:0]                   answer_trid;
    wire [63:0]                  answer_trid_onehot;
    wire                         answer_old_enough;
    reg  [63:0]                  ripe_q;
    reg  [64*COUNT_WIDTH-1:0] countdown_q;
    integer                      trid_idx;
    genvar                       trid_gen;
    assign request_trid         = request_packet[515 +: 6];
    assign request_is_write     = request_packet[523];
    assign request_taken        = request_valid & request_ready;
    assign request_ripe_at_once = request_is_write ? (1 != 0) : (RIPE_AT_ONCE_READ != 0);
    assign answer_trid          = bridge_rsp_data[514 +: 6];
    generate
        for (trid_gen = 0; trid_gen < 64; trid_gen = trid_gen + 1) begin : g_trid_decode
            assign answer_trid_onehot[trid_gen] = (answer_trid == trid_gen);
        end
    endgenerate
    always @(posedge clk) begin : timer_proc
        if (rst) begin
            ripe_q      <= {64{1'b0}};
            countdown_q <= {(64*COUNT_WIDTH){1'b0}};
        end else begin
            for (trid_idx = 0; trid_idx < 64; trid_idx = trid_idx + 1) begin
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
