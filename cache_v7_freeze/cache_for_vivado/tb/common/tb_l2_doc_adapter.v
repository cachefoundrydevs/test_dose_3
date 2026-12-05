`timescale 1ns/1ps
`default_nettype none
module tb_l2_doc_adapter #(
    parameter ADDR_WIDTH        = 64,
    parameter LINE_BYTES        = 64,
    parameter PACKET_ADDR_WIDTH = 64,
    parameter MASTER_ID_WIDTH   = 2,
    parameter ID_WIDTH          = 6,
    parameter SNP_ADDR_WIDTH    = 60,
    parameter SNP_ID_WIDTH      = 3,
    parameter AXI_ADDR_WIDTH    = 64,
    parameter REQ_PACKET_WIDTH  = PACKET_ADDR_WIDTH + 1 + MASTER_ID_WIDTH + ID_WIDTH + LINE_BYTES*8 + 3,
    parameter RSP_PACKET_WIDTH  = MASTER_ID_WIDTH + ID_WIDTH + LINE_BYTES*8 + 2,
    parameter SNP_PACKET_WIDTH  = SNP_ADDR_WIDTH + SNP_ID_WIDTH + 2,
    parameter ANS_PACKET_WIDTH  = LINE_BYTES*8 + 1 + SNP_ID_WIDTH,
    parameter PEND_SLOTS        = (1 << ID_WIDTH)
) (
    input  wire                              clk,
    input  wire                              rst,
    input  wire                              snoop_request_valid,
    output wire                              snoop_request_ready,
    input  wire [ADDR_WIDTH-1:0]             snoop_request_addr,
    input  wire                              snoop_request_invalidate,
    output wire                              snoop_response_valid,
    input  wire                              snoop_response_ready,
    output wire [ADDR_WIDTH-1:0]             snoop_response_addr,
    output wire                              snoop_response_present,
    output wire                              snoop_response_dirty,
    output wire [LINE_BYTES*8-1:0]           snoop_response_data,
    input  wire                              answer_present,
    output wire                              l1d_snp_valid,
    output wire [SNP_PACKET_WIDTH-1:0]       l1d_snp_data,
    input  wire                              l1d_snp_ready,
    input  wire                              l1d_ans_valid,
    input  wire [ANS_PACKET_WIDTH-1:0]       l1d_ans_data,
    output wire                              l1d_ans_ready,
    input  wire                              l1_dcache_req_valid,
    input  wire [REQ_PACKET_WIDTH-1:0]       l1_dcache_req,
    input  wire                              l1_dcache_req_nc,
    input  wire                              s0_dcache_req_ready,
    input  wire                              bridge_rsp_valid,
    input  wire [RSP_PACKET_WIDTH-1:0]       bridge_rsp_data,
    input  wire                              bridge_rsp_err,
    output wire                              bridge_rsp_ready,
    output wire                              l1d_rsp_valid,
    output wire [RSP_PACKET_WIDTH-1:0]       l1d_rsp_data,
    output wire                              l1d_rsp_err,
    input  wire                              l1d_rsp_ready,
    input  wire [ID_WIDTH-1:0]               m_axi_arid,
    output wire                              m_axi_aruser,
    input  wire                              m_axi_rvalid,
    input  wire                              m_axi_rready,
    input  wire                              m_axi_rlast,
    input  wire [ID_WIDTH-1:0]               m_axi_rid,
    input  wire                              m_axi_ruser,
    output wire [PEND_SLOTS-1:0]             rd_pend_valid,
    output wire [PEND_SLOTS*AXI_ADDR_WIDTH-1:0] rd_pend_addr
);
    localparam OFFSET_BITS = $clog2(LINE_BYTES);
    localparam SID_COUNT   = (1 << SNP_ID_WIDTH);
    localparam REQ_RU_BIT     = 0;
    localparam REQ_TRID_LSB   = 3 + LINE_BYTES*8;
    localparam REQ_MID_LSB    = REQ_TRID_LSB + ID_WIDTH;
    localparam REQ_RW_BIT     = REQ_MID_LSB + MASTER_ID_WIDTH;
    localparam REQ_ADDR_LSB   = REQ_RW_BIT + 1;
    localparam RSP_IS_BIT     = 1;
    localparam RSP_TRID_LSB   = 2 + LINE_BYTES*8;
    localparam SNP_SID_LSB    = 2;
    localparam SNP_ADDR_LSB   = 2 + SNP_ID_WIDTH;
    localparam ANS_DIRTY_BIT  = SNP_ID_WIDTH;
    localparam ANS_DATA_LSB   = SNP_ID_WIDTH + 1;
    integer k;
    reg                  sid_open   [0:SID_COUNT-1];
    reg [ADDR_WIDTH-1:0] sid_line   [0:SID_COUNT-1];
    reg                  offer_held_q;
    reg [SNP_ID_WIDTH-1:0] offer_sid_q;
    reg [SNP_ID_WIDTH-1:0] free_sid;
    reg                    free_found;
    always @* begin
        free_found = 1'b0;
        free_sid   = {SNP_ID_WIDTH{1'b0}};
        for (k = SID_COUNT - 1; k >= 0; k = k - 1)
            if (!sid_open[k]) begin free_found = 1'b1; free_sid = k; end
    end
    wire                    can_offer  = offer_held_q || free_found;
    wire [SNP_ID_WIDTH-1:0] offer_sid  = offer_held_q ? offer_sid_q : free_sid;
    wire [ADDR_WIDTH-1:0]   req_line   = snoop_request_addr & ~{{(ADDR_WIDTH-OFFSET_BITS){1'b0}}, {OFFSET_BITS{1'b1}}};
    wire [SNP_ADDR_WIDTH-1:0] snp_field = req_line[SNP_ADDR_WIDTH-1:0];
    assign l1d_snp_valid       = snoop_request_valid && can_offer;
    assign l1d_snp_data        = {snp_field, offer_sid, (snoop_request_invalidate ? 2'b00 : 2'b01)};
    assign snoop_request_ready = l1d_snp_ready && can_offer;
    wire snoop_taken  = l1d_snp_valid && l1d_snp_ready;
    wire [SNP_ID_WIDTH-1:0] ans_sid = l1d_ans_data[SNP_ID_WIDTH-1:0];
    assign snoop_response_valid   = l1d_ans_valid;
    assign l1d_ans_ready          = snoop_response_ready;
    assign snoop_response_addr    = sid_line[ans_sid];
    assign snoop_response_present = answer_present;
    assign snoop_response_dirty   = l1d_ans_data[ANS_DIRTY_BIT];
    assign snoop_response_data    = l1d_ans_data[ANS_DATA_LSB +: LINE_BYTES*8];
    wire answer_taken = l1d_ans_valid && l1d_ans_ready;
    always @(posedge clk) begin
        if (rst) begin
            offer_held_q <= 1'b0;
            offer_sid_q  <= {SNP_ID_WIDTH{1'b0}};
            for (k = 0; k < SID_COUNT; k = k + 1) begin sid_open[k] <= 1'b0; sid_line[k] <= {ADDR_WIDTH{1'b0}}; end
        end else begin
            offer_held_q <= l1d_snp_valid && !l1d_snp_ready;
            if (l1d_snp_valid && !l1d_snp_ready) offer_sid_q <= offer_sid;
            if (answer_taken) begin
                if (!sid_open[ans_sid])
                    $display("[%0t] L1D-TB ERROR tb_l2_doc_adapter: snoop answer with SID %0d, but no snoop with that SID is open", $time, ans_sid);
                sid_open[ans_sid] <= 1'b0;
            end
            if (snoop_taken) begin
                sid_open[offer_sid] <= 1'b1;
                sid_line[offer_sid] <= req_line;
            end
            if (snoop_request_valid && !l1d_snp_valid && !can_offer) begin end
        end
    end
    reg                      trid_busy      [0:PEND_SLOTS-1];
    reg                      trid_line_read [0:PEND_SLOTS-1];
    reg                      trid_unique    [0:PEND_SLOTS-1];
    reg [AXI_ADDR_WIDTH-1:0] trid_line      [0:PEND_SLOTS-1];
    reg                      trid_rdone     [0:PEND_SLOTS-1];
    reg                      trid_shared    [0:PEND_SLOTS-1];
    wire                     req_taken = l1_dcache_req_valid && s0_dcache_req_ready;
    wire [ID_WIDTH-1:0]      req_trid  = l1_dcache_req[REQ_TRID_LSB +: ID_WIDTH];
    wire [AXI_ADDR_WIDTH-1:0] req_addr = l1_dcache_req[REQ_ADDR_LSB +: AXI_ADDR_WIDTH];
    wire                     r_last_taken = m_axi_rvalid && m_axi_rready && m_axi_rlast;
    wire [ID_WIDTH-1:0]      rsp_trid  = bridge_rsp_data[RSP_TRID_LSB +: ID_WIDTH];
    wire                     rsp_taken = bridge_rsp_valid && l1d_rsp_ready;
    assign m_axi_aruser     = trid_unique[m_axi_arid];
    assign bridge_rsp_ready = l1d_rsp_ready;
    assign l1d_rsp_valid    = bridge_rsp_valid;
    assign l1d_rsp_err      = bridge_rsp_err;
    assign l1d_rsp_data     = trid_line_read[rsp_trid]
                            ? {bridge_rsp_data[RSP_PACKET_WIDTH-1:RSP_IS_BIT+1], (trid_shared[rsp_trid] && !trid_unique[rsp_trid]), bridge_rsp_data[RSP_IS_BIT-1:0]}
                            : bridge_rsp_data;
    genvar g;
    generate
        for (g = 0; g < PEND_SLOTS; g = g + 1) begin : g_pend
            assign rd_pend_valid[g] = trid_busy[g] && trid_line_read[g]
                                   && (trid_rdone[g] || (r_last_taken && m_axi_rid == g));
            assign rd_pend_addr[g*AXI_ADDR_WIDTH +: AXI_ADDR_WIDTH] = trid_line[g];
        end
    endgenerate
    integer s;
    reg     open_on_line;
    always @(posedge clk) begin
        if (rst) begin
            for (k = 0; k < PEND_SLOTS; k = k + 1) begin
                trid_busy[k] <= 1'b0; trid_line_read[k] <= 1'b0; trid_unique[k] <= 1'b0;
                trid_line[k] <= {AXI_ADDR_WIDTH{1'b0}}; trid_rdone[k] <= 1'b0; trid_shared[k] <= 1'b0;
            end
        end else begin
            if (rsp_taken) begin
                if (!trid_busy[rsp_trid])
                    $display("[%0t] L1D-TB ERROR tb_l2_doc_adapter: response with TRID %0d, but no request with that TRID is open", $time, rsp_trid);
                open_on_line = 1'b0;
                for (s = 0; s < SID_COUNT; s = s + 1)
                    if (sid_open[s] && sid_line[s][AXI_ADDR_WIDTH-1:0] == trid_line[rsp_trid]) open_on_line = 1'b1;
                if (trid_line_read[rsp_trid] && open_on_line)
                    $display("[%0t] L1D-TB ERROR tb_l2_doc_adapter: line-read response (TRID %0d, line %h) given while a snoop on that line is open (L2 requirement 1)",
                             $time, rsp_trid, trid_line[rsp_trid]);
                trid_busy[rsp_trid]  <= 1'b0;
                trid_rdone[rsp_trid] <= 1'b0;
            end
            if (r_last_taken) begin
                trid_rdone[m_axi_rid]  <= 1'b1;
                trid_shared[m_axi_rid] <= m_axi_ruser;
            end
            if (req_taken) begin
                if (trid_busy[req_trid] && !(rsp_taken && rsp_trid == req_trid))
                    $display("[%0t] L1D-TB ERROR tb_l2_doc_adapter: request reuses TRID %0d while its response is still open", $time, req_trid);
                trid_busy[req_trid]      <= 1'b1;
                trid_line_read[req_trid] <= !l1_dcache_req[REQ_RW_BIT] && !l1_dcache_req_nc;
                trid_unique[req_trid]    <= l1_dcache_req[REQ_RU_BIT];
                trid_line[req_trid]      <= req_addr & ~{{(AXI_ADDR_WIDTH-OFFSET_BITS){1'b0}}, {OFFSET_BITS{1'b1}}};
                trid_rdone[req_trid]     <= 1'b0;
                trid_shared[req_trid]    <= 1'b0;
            end
        end
    end
endmodule
`default_nettype wire
