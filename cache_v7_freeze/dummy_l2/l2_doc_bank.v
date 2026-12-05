`ifndef L2_DOC_BANK_V
`define L2_DOC_BANK_V
`default_nettype none
module l2_doc_bank #(
    parameter L2_MODEL           = 1,
    parameter L2_MODEL_INIT_FILE = "rom_image.hex",
    parameter L2_LATENCY         = 7,
    parameter LINE_BYTES         = 64,
    parameter PACKET_ADDR_WIDTH  = 64,
    parameter MASTER_ID_WIDTH    = 2,
    parameter ID_WIDTH           = 6,
    parameter AXI_ADDR_WIDTH     = 64,
    parameter AXI_DATA_WIDTH     = 128,
    parameter SLOTS              = 16,
    parameter REQ_PACKET_WIDTH   = PACKET_ADDR_WIDTH + 1 + MASTER_ID_WIDTH + ID_WIDTH + LINE_BYTES*8 + 3,
    parameter RSP_PACKET_WIDTH   = MASTER_ID_WIDTH + ID_WIDTH + LINE_BYTES*8 + 2
) (
    input  wire                          clk,
    input  wire                          rst,
    input  wire                          l1_dcache_req_valid,
    input  wire [REQ_PACKET_WIDTH-1:0]   l1_dcache_req,
    input  wire                          l1_dcache_req_nc,
    input  wire [LINE_BYTES-1:0]         l1_dcache_req_mask,
    output wire                          s0_dcache_req_ready,
    input  wire                          l1d_rsp_ready,
    output wire                          l1d_rsp_valid,
    output wire [RSP_PACKET_WIDTH-1:0]   l1d_rsp_data,
    output wire                          l1d_rsp_err,
    input  wire                          m_axi_arready,
    output wire [ID_WIDTH-1:0]           m_axi_arid,
    output wire [AXI_ADDR_WIDTH-1:0]     m_axi_araddr,
    output wire [7:0]                    m_axi_arlen,
    output wire [2:0]                    m_axi_arsize,
    output wire [1:0]                    m_axi_arburst,
    output wire [3:0]                    m_axi_arcache,
    output wire [2:0]                    m_axi_arprot,
    output wire                          m_axi_arvalid,
    input  wire [ID_WIDTH-1:0]           m_axi_rid,
    input  wire [AXI_DATA_WIDTH-1:0]     m_axi_rdata,
    input  wire [1:0]                    m_axi_rresp,
    input  wire                          m_axi_rlast,
    input  wire                          m_axi_rvalid,
    output wire                          m_axi_rready,
    input  wire                          m_axi_awready,
    output wire [ID_WIDTH-1:0]           m_axi_awid,
    output wire [AXI_ADDR_WIDTH-1:0]     m_axi_awaddr,
    output wire [7:0]                    m_axi_awlen,
    output wire [2:0]                    m_axi_awsize,
    output wire [1:0]                    m_axi_awburst,
    output wire [3:0]                    m_axi_awcache,
    output wire [2:0]                    m_axi_awprot,
    output wire                          m_axi_awvalid,
    input  wire                          m_axi_wready,
    output wire [AXI_DATA_WIDTH-1:0]     m_axi_wdata,
    output wire [AXI_DATA_WIDTH/8-1:0]   m_axi_wstrb,
    output wire                          m_axi_wlast,
    output wire                          m_axi_wvalid,
    input  wire [ID_WIDTH-1:0]           m_axi_bid,
    input  wire [1:0]                    m_axi_bresp,
    input  wire                          m_axi_bvalid,
    output wire                          m_axi_bready
);
`ifdef SYNTHESIS
    localparam USE_L2_MODEL = 0;
`else
    localparam USE_L2_MODEL = L2_MODEL;
`endif
    wire                         model_owns;
    wire                         to_model;
    wire                         model_request_valid;
    wire                         model_request_ready;
    wire                         model_response_valid;
    wire                         model_response_ready;
    wire [RSP_PACKET_WIDTH-1:0]  model_response_packet;
    wire                         bridge_request_valid;
    wire                         bridge_request_ready;
    wire                         bridge_response_valid;
    wire                         bridge_response_ready;
    wire [RSP_PACKET_WIDTH-1:0]  bridge_response_packet;
    wire                         bridge_response_error;
    wire                         latency_response_valid;
    wire                         latency_response_ready;
    assign to_model               = (USE_L2_MODEL != 0) && model_owns;
    assign model_request_valid    = l1_dcache_req_valid && to_model;
    assign bridge_request_valid   = l1_dcache_req_valid && !to_model;
    assign s0_dcache_req_ready    = to_model ? model_request_ready : bridge_request_ready;
    assign l1d_rsp_valid          = model_response_valid || latency_response_valid;
    assign l1d_rsp_data           = model_response_valid ? model_response_packet : bridge_response_packet;
    assign l1d_rsp_err            = model_response_valid ? 1'b0 : bridge_response_error;
    assign model_response_ready   = l1d_rsp_ready;
    assign latency_response_ready = l1d_rsp_ready && !model_response_valid;
`ifndef SYNTHESIS
    generate
        if (USE_L2_MODEL != 0) begin : g_l2_model
            l2_doc_line_memory #(
                .L2_LATENCY        (L2_LATENCY),
                .INIT_FILE         (L2_MODEL_INIT_FILE),
                .LINE_BYTES        (LINE_BYTES),
                .PACKET_ADDR_WIDTH (PACKET_ADDR_WIDTH),
                .MASTER_ID_WIDTH   (MASTER_ID_WIDTH),
                .ID_WIDTH          (ID_WIDTH)
            ) u_l2_model (
                .clk            (clk),
                .rst            (rst),
                .request_packet (l1_dcache_req),
                .request_nc     (l1_dcache_req_nc),
                .request_mask   (l1_dcache_req_mask),
                .owns           (model_owns),
                .request_valid  (model_request_valid),
                .request_ready  (model_request_ready),
                .response_valid (model_response_valid),
                .response_ready (model_response_ready),
                .response_data  (model_response_packet)
            );
        end else begin : g_no_l2_model
            assign model_owns            = 1'b0;
            assign model_request_ready   = 1'b0;
            assign model_response_valid  = 1'b0;
            assign model_response_packet = {RSP_PACKET_WIDTH{1'b0}};
        end
    endgenerate
`else
    assign model_owns            = 1'b0;
    assign model_request_ready   = 1'b0;
    assign model_response_valid  = 1'b0;
    assign model_response_packet = {RSP_PACKET_WIDTH{1'b0}};
`endif
    l2_doc_resp_latency #(
        .L2_LATENCY        ((USE_L2_MODEL != 0) ? 0 : L2_LATENCY),
        .DELAY_WRITES      (0),
        .LINE_BYTES        (LINE_BYTES),
        .PACKET_ADDR_WIDTH (PACKET_ADDR_WIDTH),
        .MASTER_ID_WIDTH   (MASTER_ID_WIDTH),
        .ID_WIDTH          (ID_WIDTH)
    ) u_l2_latency (
        .clk              (clk),
        .rst              (rst),
        .request_valid    (bridge_request_valid),
        .request_ready    (bridge_request_ready),
        .request_packet   (l1_dcache_req),
        .bridge_rsp_valid (bridge_response_valid),
        .bridge_rsp_data  (bridge_response_packet),
        .bridge_rsp_ready (bridge_response_ready),
        .cache_rsp_valid  (latency_response_valid),
        .cache_rsp_ready  (latency_response_ready)
    );
    l2_doc_axi_bridge #(
        .LINE_BYTES        (LINE_BYTES),
        .PACKET_ADDR_WIDTH (PACKET_ADDR_WIDTH),
        .MASTER_ID_WIDTH   (MASTER_ID_WIDTH),
        .ID_WIDTH          (ID_WIDTH),
        .AXI_ADDR_WIDTH    (AXI_ADDR_WIDTH),
        .AXI_DATA_WIDTH    (AXI_DATA_WIDTH),
        .SLOTS             (SLOTS)
    ) u_axi_bridge (
        .clk                 (clk),
        .rst                 (rst),
        .l1_dcache_req_valid (bridge_request_valid),
        .l1_dcache_req       (l1_dcache_req),
        .l1_dcache_req_nc    (l1_dcache_req_nc),
        .l1_dcache_req_mask  (l1_dcache_req_mask),
        .s0_dcache_req_ready (bridge_request_ready),
        .l1d_rsp_ready       (bridge_response_ready),
        .l1d_rsp_valid       (bridge_response_valid),
        .l1d_rsp_data        (bridge_response_packet),
        .l1d_rsp_err         (bridge_response_error),
        .m_axi_arready       (m_axi_arready),
        .m_axi_arid          (m_axi_arid),
        .m_axi_araddr        (m_axi_araddr),
        .m_axi_arlen         (m_axi_arlen),
        .m_axi_arsize        (m_axi_arsize),
        .m_axi_arburst       (m_axi_arburst),
        .m_axi_arcache       (m_axi_arcache),
        .m_axi_arprot        (m_axi_arprot),
        .m_axi_arvalid       (m_axi_arvalid),
        .m_axi_rid           (m_axi_rid),
        .m_axi_rdata         (m_axi_rdata),
        .m_axi_rresp         (m_axi_rresp),
        .m_axi_rlast         (m_axi_rlast),
        .m_axi_rvalid        (m_axi_rvalid),
        .m_axi_rready        (m_axi_rready),
        .m_axi_awready       (m_axi_awready),
        .m_axi_awid          (m_axi_awid),
        .m_axi_awaddr        (m_axi_awaddr),
        .m_axi_awlen         (m_axi_awlen),
        .m_axi_awsize        (m_axi_awsize),
        .m_axi_awburst       (m_axi_awburst),
        .m_axi_awcache       (m_axi_awcache),
        .m_axi_awprot        (m_axi_awprot),
        .m_axi_awvalid       (m_axi_awvalid),
        .m_axi_wready        (m_axi_wready),
        .m_axi_wdata         (m_axi_wdata),
        .m_axi_wstrb         (m_axi_wstrb),
        .m_axi_wlast         (m_axi_wlast),
        .m_axi_wvalid        (m_axi_wvalid),
        .m_axi_bid           (m_axi_bid),
        .m_axi_bresp         (m_axi_bresp),
        .m_axi_bvalid        (m_axi_bvalid),
        .m_axi_bready        (m_axi_bready)
    );
endmodule
`default_nettype wire
`endif
