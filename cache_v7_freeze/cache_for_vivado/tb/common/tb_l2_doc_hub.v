`timescale 1ns/1ps
`default_nettype none
module tb_l2_doc_hub #(
    parameter ADDR_WIDTH     = 64,
    parameter LINE_BYTES     = 64,
    parameter AXI_ADDR_WIDTH = 64,
    parameter AXI_DATA_WIDTH = 128,
    parameter AXI_ID_W       = 8,
    parameter BRIDGE_SLOTS   = 16,
    parameter L2_LATENCY     = 0,
    parameter PEND_SLOTS     = 256
) (
    input  wire                         clk,
    input  wire                         rst,
    input  wire                         l1_dcache_req_valid_b0,    input  wire [587:0] l1_dcache_req_b0,
    input  wire                         l1_dcache_req_nc_b0,       input  wire [63:0]  l1_dcache_req_mask_b0,
    output wire                         s0_dcache_req_ready_b0,
    output wire                         l1d_rsp_valid_b0,          output wire [521:0] l1d_rsp_data_b0,
    output wire                         l1d_rsp_err_b0,            input  wire         l1d_rsp_ready_b0,
    output wire                         l1d_snp_valid_b0,          output wire [64:0]  l1d_snp_data_b0,
    input  wire                         l1d_snp_ready_b0,
    input  wire                         l1d_ans_valid_b0,          input  wire [515:0] l1d_ans_data_b0,
    output wire                         l1d_ans_ready_b0,
    input  wire                         l1_dcache_req_valid_b1,    input  wire [587:0] l1_dcache_req_b1,
    input  wire                         l1_dcache_req_nc_b1,       input  wire [63:0]  l1_dcache_req_mask_b1,
    output wire                         s0_dcache_req_ready_b1,
    output wire                         l1d_rsp_valid_b1,          output wire [521:0] l1d_rsp_data_b1,
    output wire                         l1d_rsp_err_b1,            input  wire         l1d_rsp_ready_b1,
    output wire                         l1d_snp_valid_b1,          output wire [64:0]  l1d_snp_data_b1,
    input  wire                         l1d_snp_ready_b1,
    input  wire                         l1d_ans_valid_b1,          input  wire [515:0] l1d_ans_data_b1,
    output wire                         l1d_ans_ready_b1,
    input  wire                         l1_dcache_req_valid_b2,    input  wire [587:0] l1_dcache_req_b2,
    input  wire                         l1_dcache_req_nc_b2,       input  wire [63:0]  l1_dcache_req_mask_b2,
    output wire                         s0_dcache_req_ready_b2,
    output wire                         l1d_rsp_valid_b2,          output wire [521:0] l1d_rsp_data_b2,
    output wire                         l1d_rsp_err_b2,            input  wire         l1d_rsp_ready_b2,
    output wire                         l1d_snp_valid_b2,          output wire [64:0]  l1d_snp_data_b2,
    input  wire                         l1d_snp_ready_b2,
    input  wire                         l1d_ans_valid_b2,          input  wire [515:0] l1d_ans_data_b2,
    output wire                         l1d_ans_ready_b2,
    input  wire                         l1_dcache_req_valid_b3,    input  wire [587:0] l1_dcache_req_b3,
    input  wire                         l1_dcache_req_nc_b3,       input  wire [63:0]  l1_dcache_req_mask_b3,
    output wire                         s0_dcache_req_ready_b3,
    output wire                         l1d_rsp_valid_b3,          output wire [521:0] l1d_rsp_data_b3,
    output wire                         l1d_rsp_err_b3,            input  wire         l1d_rsp_ready_b3,
    output wire                         l1d_snp_valid_b3,          output wire [64:0]  l1d_snp_data_b3,
    input  wire                         l1d_snp_ready_b3,
    input  wire                         l1d_ans_valid_b3,          input  wire [515:0] l1d_ans_data_b3,
    output wire                         l1d_ans_ready_b3,
    input  wire                         snoop_request_valid,
    output wire                         snoop_request_ready,
    input  wire [ADDR_WIDTH-1:0]        snoop_request_addr,
    input  wire                         snoop_request_invalidate,
    output wire                         snoop_response_valid,
    input  wire                         snoop_response_ready,
    output wire [ADDR_WIDTH-1:0]        snoop_response_addr,
    output wire                         snoop_response_present,
    output wire                         snoop_response_dirty,
    output wire [LINE_BYTES*8-1:0]      snoop_response_data,
    input  wire [3:0]                   answer_present,
    output wire [AXI_ID_W-1:0]          m_axi_awid,    output wire [AXI_ADDR_WIDTH-1:0] m_axi_awaddr,
    output wire [7:0]                   m_axi_awlen,   output wire [2:0]  m_axi_awsize,
    output wire [1:0]                   m_axi_awburst, output wire [3:0]  m_axi_awcache,
    output wire [2:0]                   m_axi_awprot,  output wire        m_axi_awvalid,
    input  wire                         m_axi_awready,
    output wire [AXI_DATA_WIDTH-1:0]    m_axi_wdata,   output wire [AXI_DATA_WIDTH/8-1:0] m_axi_wstrb,
    output wire                         m_axi_wlast,   output wire        m_axi_wvalid,
    input  wire                         m_axi_wready,
    input  wire [AXI_ID_W-1:0]          m_axi_bid,     input  wire [1:0]  m_axi_bresp,
    input  wire                         m_axi_bvalid,  output wire        m_axi_bready,
    output wire [AXI_ID_W-1:0]          m_axi_arid,    output wire [AXI_ADDR_WIDTH-1:0] m_axi_araddr,
    output wire [7:0]                   m_axi_arlen,   output wire [2:0]  m_axi_arsize,
    output wire [1:0]                   m_axi_arburst, output wire [3:0]  m_axi_arcache,
    output wire [2:0]                   m_axi_arprot,  output wire        m_axi_aruser,
    output wire                         m_axi_arvalid, input  wire        m_axi_arready,
    input  wire [AXI_ID_W-1:0]          m_axi_rid,     input  wire [AXI_DATA_WIDTH-1:0] m_axi_rdata,
    input  wire [1:0]                   m_axi_rresp,   input  wire        m_axi_rlast,
    input  wire                         m_axi_ruser,   input  wire        m_axi_rvalid,
    output wire                         m_axi_rready,
    output wire [PEND_SLOTS-1:0]            rd_pend_valid,
    output wire [PEND_SLOTS*AXI_ADDR_WIDTH-1:0] rd_pend_addr
);
    localparam BANKS    = 4;
    localparam TRID_W   = 6;
    localparam MERGE_ID = 2 + TRID_W;
    localparam REQ_W = 588, RSP_W = 522, SNP_W = 65, ANS_W = 516;
    localparam AW    = AXI_ADDR_WIDTH, DW = AXI_DATA_WIDTH, SW = AXI_DATA_WIDTH/8;
    integer k;
    initial if (AXI_ID_W < MERGE_ID)
        $display("L1D-TB ERROR tb_l2_doc_hub: AXI_ID_W = %0d, needs at least %0d ({bank, TRID})", AXI_ID_W, MERGE_ID);
    wire [BANKS-1:0]       c_req_valid = {l1_dcache_req_valid_b3, l1_dcache_req_valid_b2, l1_dcache_req_valid_b1, l1_dcache_req_valid_b0};
    wire [BANKS*REQ_W-1:0] c_req       = {l1_dcache_req_b3, l1_dcache_req_b2, l1_dcache_req_b1, l1_dcache_req_b0};
    wire [BANKS-1:0]       c_req_nc    = {l1_dcache_req_nc_b3, l1_dcache_req_nc_b2, l1_dcache_req_nc_b1, l1_dcache_req_nc_b0};
    wire [BANKS*64-1:0]    c_req_mask  = {l1_dcache_req_mask_b3, l1_dcache_req_mask_b2, l1_dcache_req_mask_b1, l1_dcache_req_mask_b0};
    wire [BANKS-1:0]       c_rsp_ready = {l1d_rsp_ready_b3, l1d_rsp_ready_b2, l1d_rsp_ready_b1, l1d_rsp_ready_b0};
    wire [BANKS-1:0]       c_snp_ready = {l1d_snp_ready_b3, l1d_snp_ready_b2, l1d_snp_ready_b1, l1d_snp_ready_b0};
    wire [BANKS-1:0]       c_ans_valid = {l1d_ans_valid_b3, l1d_ans_valid_b2, l1d_ans_valid_b1, l1d_ans_valid_b0};
    wire [BANKS*ANS_W-1:0] c_ans_data  = {l1d_ans_data_b3, l1d_ans_data_b2, l1d_ans_data_b1, l1d_ans_data_b0};
    wire [BANKS-1:0]       c_req_ready, c_rsp_valid, c_rsp_err, c_snp_valid, c_ans_ready;
    wire [BANKS*RSP_W-1:0] c_rsp_data;
    wire [BANKS*SNP_W-1:0] c_snp_data;
    assign {s0_dcache_req_ready_b3, s0_dcache_req_ready_b2, s0_dcache_req_ready_b1, s0_dcache_req_ready_b0} = c_req_ready;
    assign {l1d_rsp_valid_b3, l1d_rsp_valid_b2, l1d_rsp_valid_b1, l1d_rsp_valid_b0} = c_rsp_valid;
    assign {l1d_rsp_data_b3, l1d_rsp_data_b2, l1d_rsp_data_b1, l1d_rsp_data_b0}     = c_rsp_data;
    assign {l1d_rsp_err_b3, l1d_rsp_err_b2, l1d_rsp_err_b1, l1d_rsp_err_b0}         = c_rsp_err;
    assign {l1d_snp_valid_b3, l1d_snp_valid_b2, l1d_snp_valid_b1, l1d_snp_valid_b0} = c_snp_valid;
    assign {l1d_snp_data_b3, l1d_snp_data_b2, l1d_snp_data_b1, l1d_snp_data_b0}     = c_snp_data;
    assign {l1d_ans_ready_b3, l1d_ans_ready_b2, l1d_ans_ready_b1, l1d_ans_ready_b0} = c_ans_ready;
    wire [1:0]       snoop_port = snoop_request_addr[7:6];
    wire [BANKS-1:0] adapter_snoop_ready;
    assign snoop_request_ready = adapter_snoop_ready[snoop_port];
    wire [BANKS-1:0]            adapter_answer_valid, adapter_answer_present, adapter_answer_dirty;
    wire [BANKS*ADDR_WIDTH-1:0] adapter_answer_addr;
    wire [BANKS*LINE_BYTES*8-1:0] adapter_answer_data;
    reg  [1:0] answer_turn_q;
    reg  [1:0] answer_port;
    reg        answer_any;
    always @* begin
        answer_any  = 1'b0;
        answer_port = answer_turn_q;
        for (k = BANKS - 1; k >= 0; k = k - 1)
            if (adapter_answer_valid[(answer_turn_q + k) % BANKS]) begin answer_any = 1'b1; answer_port = (answer_turn_q + k) % BANKS; end
    end
    always @(posedge clk) begin
        if (rst) answer_turn_q <= 2'd0;
        else if (answer_any && snoop_response_ready) answer_turn_q <= answer_port + 2'd1;
    end
    assign snoop_response_valid   = answer_any;
    assign snoop_response_addr    = adapter_answer_addr[answer_port*ADDR_WIDTH +: ADDR_WIDTH];
    assign snoop_response_present = adapter_answer_present[answer_port];
    assign snoop_response_dirty   = adapter_answer_dirty[answer_port];
    assign snoop_response_data    = adapter_answer_data[answer_port*LINE_BYTES*8 +: LINE_BYTES*8];
    wire [BANKS*TRID_W-1:0] b_arid, b_awid;
    wire [BANKS*AW-1:0]     b_araddr, b_awaddr;
    wire [BANKS*8-1:0]      b_arlen, b_awlen;
    wire [BANKS*3-1:0]      b_arsize, b_awsize, b_arprot, b_awprot;
    wire [BANKS*2-1:0]      b_arburst, b_awburst;
    wire [BANKS*4-1:0]      b_arcache, b_awcache;
    wire [BANKS-1:0]        b_arvalid, b_arready, b_awvalid, b_awready, b_rvalid, b_rready, b_wlast, b_wvalid, b_wready,
                            b_bvalid, b_bready;
    wire [BANKS*DW-1:0]     b_wdata;
    wire [BANKS*SW-1:0]     b_wstrb;
    wire [TRID_W-1:0]       b_rid, b_bid;
    wire [DW-1:0]           b_rdata;
    wire [1:0]              b_rresp, b_bresp;
    wire                    b_rlast;
    wire [BANKS-1:0]        adapter_aruser;
    wire [1:0]        r_bank = m_axi_rid[TRID_W +: 2];
    wire [1:0]        ar_bank = m_axi_arid[TRID_W +: 2];
    assign m_axi_aruser = adapter_aruser[ar_bank];
    genvar b;
    generate
        for (b = 0; b < BANKS; b = b + 1) begin : g_bank
            wire               bank_rsp_valid, bank_rsp_err, bank_rsp_ready;
            wire [RSP_W-1:0]   bank_rsp_data;
            tb_l2_doc_adapter #(.ADDR_WIDTH(ADDR_WIDTH), .LINE_BYTES(LINE_BYTES), .ID_WIDTH(TRID_W), .AXI_ADDR_WIDTH(AXI_ADDR_WIDTH)) u_adapter (
                .clk(clk), .rst(rst),
                .snoop_request_valid(snoop_request_valid && (snoop_port == b)), .snoop_request_ready(adapter_snoop_ready[b]),
                .snoop_request_addr(snoop_request_addr), .snoop_request_invalidate(snoop_request_invalidate),
                .snoop_response_valid(adapter_answer_valid[b]),
                .snoop_response_ready(snoop_response_ready && answer_any && (answer_port == b)),
                .snoop_response_addr(adapter_answer_addr[b*ADDR_WIDTH +: ADDR_WIDTH]),
                .snoop_response_present(adapter_answer_present[b]), .snoop_response_dirty(adapter_answer_dirty[b]),
                .snoop_response_data(adapter_answer_data[b*LINE_BYTES*8 +: LINE_BYTES*8]),
                .answer_present(answer_present[b]),
                .l1d_snp_valid(c_snp_valid[b]), .l1d_snp_data(c_snp_data[b*SNP_W +: SNP_W]), .l1d_snp_ready(c_snp_ready[b]),
                .l1d_ans_valid(c_ans_valid[b]), .l1d_ans_data(c_ans_data[b*ANS_W +: ANS_W]), .l1d_ans_ready(c_ans_ready[b]),
                .l1_dcache_req_valid(c_req_valid[b]), .l1_dcache_req(c_req[b*REQ_W +: REQ_W]), .l1_dcache_req_nc(c_req_nc[b]),
                .s0_dcache_req_ready(c_req_ready[b]),
                .bridge_rsp_valid(bank_rsp_valid), .bridge_rsp_data(bank_rsp_data), .bridge_rsp_err(bank_rsp_err),
                .bridge_rsp_ready(bank_rsp_ready),
                .l1d_rsp_valid(c_rsp_valid[b]), .l1d_rsp_data(c_rsp_data[b*RSP_W +: RSP_W]), .l1d_rsp_err(c_rsp_err[b]),
                .l1d_rsp_ready(c_rsp_ready[b]),
                .m_axi_arid(m_axi_arid[TRID_W-1:0]), .m_axi_aruser(adapter_aruser[b]),
                .m_axi_rvalid(m_axi_rvalid && (r_bank == b)), .m_axi_rready(m_axi_rready), .m_axi_rlast(m_axi_rlast),
                .m_axi_rid(m_axi_rid[TRID_W-1:0]), .m_axi_ruser(m_axi_ruser),
                .rd_pend_valid(rd_pend_valid[b*64 +: 64]), .rd_pend_addr(rd_pend_addr[b*64*AXI_ADDR_WIDTH +: 64*AXI_ADDR_WIDTH])
            );
            l2_doc_bank #(.L2_MODEL(0), .L2_LATENCY(L2_LATENCY), .LINE_BYTES(LINE_BYTES), .ID_WIDTH(TRID_W),
                          .AXI_ADDR_WIDTH(AXI_ADDR_WIDTH), .AXI_DATA_WIDTH(AXI_DATA_WIDTH), .SLOTS(BRIDGE_SLOTS)) u_l2_bank (
                .clk(clk), .rst(rst),
                .l1_dcache_req_valid(c_req_valid[b]), .l1_dcache_req(c_req[b*REQ_W +: REQ_W]), .l1_dcache_req_nc(c_req_nc[b]),
                .l1_dcache_req_mask(c_req_mask[b*64 +: 64]), .s0_dcache_req_ready(c_req_ready[b]),
                .l1d_rsp_ready(bank_rsp_ready), .l1d_rsp_valid(bank_rsp_valid), .l1d_rsp_data(bank_rsp_data), .l1d_rsp_err(bank_rsp_err),
                .m_axi_arready(b_arready[b]), .m_axi_arid(b_arid[b*TRID_W +: TRID_W]), .m_axi_araddr(b_araddr[b*AW +: AW]),
                .m_axi_arlen(b_arlen[b*8 +: 8]), .m_axi_arsize(b_arsize[b*3 +: 3]), .m_axi_arburst(b_arburst[b*2 +: 2]),
                .m_axi_arcache(b_arcache[b*4 +: 4]), .m_axi_arprot(b_arprot[b*3 +: 3]), .m_axi_arvalid(b_arvalid[b]),
                .m_axi_rid(b_rid), .m_axi_rdata(b_rdata), .m_axi_rresp(b_rresp), .m_axi_rlast(b_rlast), .m_axi_rvalid(b_rvalid[b]),
                .m_axi_rready(b_rready[b]),
                .m_axi_awready(b_awready[b]), .m_axi_awid(b_awid[b*TRID_W +: TRID_W]), .m_axi_awaddr(b_awaddr[b*AW +: AW]),
                .m_axi_awlen(b_awlen[b*8 +: 8]), .m_axi_awsize(b_awsize[b*3 +: 3]), .m_axi_awburst(b_awburst[b*2 +: 2]),
                .m_axi_awcache(b_awcache[b*4 +: 4]), .m_axi_awprot(b_awprot[b*3 +: 3]), .m_axi_awvalid(b_awvalid[b]),
                .m_axi_wready(b_wready[b]), .m_axi_wdata(b_wdata[b*DW +: DW]), .m_axi_wstrb(b_wstrb[b*SW +: SW]),
                .m_axi_wlast(b_wlast[b]), .m_axi_wvalid(b_wvalid[b]),
                .m_axi_bid(b_bid), .m_axi_bresp(b_bresp), .m_axi_bvalid(b_bvalid[b]), .m_axi_bready(b_bready[b])
            );
        end
    endgenerate
    wire [MERGE_ID-1:0] merged_awid, merged_arid;
    l2_bank_axi_merge #(.BANKS(BANKS), .ID_WIDTH(TRID_W), .ADDR_WIDTH(AXI_ADDR_WIDTH), .DATA_WIDTH(AXI_DATA_WIDTH),
                        .READ_OUT_ID_WIDTH(MERGE_ID), .WRITE_OUT_ID_WIDTH(MERGE_ID)) u_axi_merge (
        .clk(clk), .rst(rst),
        .bank_arid(b_arid), .bank_araddr(b_araddr), .bank_arlen(b_arlen), .bank_arsize(b_arsize), .bank_arburst(b_arburst),
        .bank_arcache(b_arcache), .bank_arprot(b_arprot), .bank_arvalid(b_arvalid), .bank_arready(b_arready),
        .bank_rid(b_rid), .bank_rdata(b_rdata), .bank_rresp(b_rresp), .bank_rlast(b_rlast), .bank_rvalid(b_rvalid),
        .bank_rready(b_rready),
        .bank_awid(b_awid), .bank_awaddr(b_awaddr), .bank_awlen(b_awlen), .bank_awsize(b_awsize), .bank_awburst(b_awburst),
        .bank_awcache(b_awcache), .bank_awprot(b_awprot), .bank_awvalid(b_awvalid), .bank_awready(b_awready),
        .bank_wdata(b_wdata), .bank_wstrb(b_wstrb), .bank_wlast(b_wlast), .bank_wvalid(b_wvalid), .bank_wready(b_wready),
        .bank_bid(b_bid), .bank_bresp(b_bresp), .bank_bvalid(b_bvalid), .bank_bready(b_bready),
        .m_axi_arready(m_axi_arready), .m_axi_arid(merged_arid), .m_axi_araddr(m_axi_araddr), .m_axi_arlen(m_axi_arlen),
        .m_axi_arsize(m_axi_arsize), .m_axi_arburst(m_axi_arburst), .m_axi_arcache(m_axi_arcache), .m_axi_arprot(m_axi_arprot),
        .m_axi_arvalid(m_axi_arvalid),
        .m_axi_rid(m_axi_rid[MERGE_ID-1:0]), .m_axi_rdata(m_axi_rdata), .m_axi_rresp(m_axi_rresp), .m_axi_rlast(m_axi_rlast),
        .m_axi_rvalid(m_axi_rvalid), .m_axi_rready(m_axi_rready),
        .m_axi_awready(m_axi_awready), .m_axi_awid(merged_awid), .m_axi_awaddr(m_axi_awaddr), .m_axi_awlen(m_axi_awlen),
        .m_axi_awsize(m_axi_awsize), .m_axi_awburst(m_axi_awburst), .m_axi_awcache(m_axi_awcache), .m_axi_awprot(m_axi_awprot),
        .m_axi_awvalid(m_axi_awvalid),
        .m_axi_wready(m_axi_wready), .m_axi_wid(), .m_axi_wdata(m_axi_wdata), .m_axi_wstrb(m_axi_wstrb), .m_axi_wlast(m_axi_wlast),
        .m_axi_wvalid(m_axi_wvalid),
        .m_axi_bid(m_axi_bid[MERGE_ID-1:0]), .m_axi_bresp(m_axi_bresp), .m_axi_bvalid(m_axi_bvalid), .m_axi_bready(m_axi_bready)
    );
    assign m_axi_awid = merged_awid;
    assign m_axi_arid = merged_arid;
endmodule
`default_nettype wire
