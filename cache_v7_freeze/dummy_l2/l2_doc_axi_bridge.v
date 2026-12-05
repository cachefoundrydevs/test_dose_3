`ifndef L2_DOC_AXI_BRIDGE_V
`define L2_DOC_AXI_BRIDGE_V
`default_nettype none
module l2_doc_axi_bridge #(
    parameter LINE_BYTES        = 64,
    parameter PACKET_ADDR_WIDTH = 64,
    parameter MASTER_ID_WIDTH   = 2,
    parameter ID_WIDTH          = 6,
    parameter AXI_ADDR_WIDTH    = 64,
    parameter AXI_DATA_WIDTH    = 128,
    parameter SLOTS             = 16,
    parameter REQ_PACKET_WIDTH  = PACKET_ADDR_WIDTH + 1 + MASTER_ID_WIDTH
                                  + ID_WIDTH + LINE_BYTES*8 + 3,
    parameter RSP_PACKET_WIDTH  = MASTER_ID_WIDTH + ID_WIDTH
                                  + LINE_BYTES*8 + 2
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
    localparam LINE_WIDTH         = LINE_BYTES * 8;
    localparam REQ_DATA_LSB       = 3;
    localparam REQ_TRID_LSB       = REQ_DATA_LSB + LINE_WIDTH;
    localparam REQ_MID_LSB        = REQ_TRID_LSB + ID_WIDTH;
    localparam REQ_RW_BIT         = REQ_MID_LSB + MASTER_ID_WIDTH;
    localparam REQ_ADDR_LSB       = REQ_RW_BIT + 1;
    localparam STROBE_WIDTH       = AXI_DATA_WIDTH / 8;
    localparam BYTE_LANE_WIDTH    = $clog2(STROBE_WIDTH);
    localparam BEATS              = LINE_WIDTH / AXI_DATA_WIDTH;
    localparam BEAT_IDX_WIDTH     = $clog2(BEATS);
    localparam LINE_OFFSET_WIDTH  = $clog2(LINE_BYTES);
    localparam SLOT_IDX_WIDTH     = $clog2(SLOTS);
    localparam [7:0] LINE_BURST_LEN   = BEATS - 1;
    localparam [7:0] SINGLE_BEAT_LEN  = 8'd0;
    localparam [2:0] FULL_BEAT_SIZE   = BYTE_LANE_WIDTH;
    localparam [1:0] BURST_INCR       = 2'b01;
    localparam [3:0] CACHE_WRITE_BACK = 4'b1111;
    localparam [3:0] CACHE_DEVICE     = 4'b0000;
    localparam [2:0] PROT_DATA        = 3'b000;
    localparam       RESP_ERROR_BIT   = 1;
    localparam       RSP_IS_VALUE     = 1'b0;
    localparam       RSP_PD_VALUE     = 1'b0;
    wire [PACKET_ADDR_WIDTH-1:0] request_addr;
    wire                         request_is_write;
    wire [MASTER_ID_WIDTH-1:0]   request_master_id;
    wire [ID_WIDTH-1:0]          request_trid;
    wire [LINE_WIDTH-1:0]        request_line;
    wire [BEAT_IDX_WIDTH-1:0]    request_beat_idx;
    wire [STROBE_WIDTH-1:0]      request_beat_mask;
    reg  [STROBE_WIDTH-1:0]      size_tree;
    reg                          size_group_found;
    reg  [2:0]                   request_nc_size;
    wire [AXI_ADDR_WIDTH-1:0]    request_axi_addr;
    wire [7:0]                   request_axi_len;
    wire [2:0]                   request_axi_size;
    wire [3:0]                   request_axi_cache;
    integer                      size_level;
    integer                      pair_idx;
    wire                         any_slot_free;
    wire [SLOTS-1:0]             slot_free_onehot;
    wire                         request_ready;
    wire                         request_taken;
    wire [SLOTS-1:0]             slot_allocate;
    reg  [SLOTS-1:0]             slot_valid_q;
    reg  [SLOTS-1:0]             slot_done_q;
    reg  [SLOTS-1:0]             slot_is_write_q;
    reg  [SLOTS-1:0]             slot_error_q;
    reg  [SLOTS*ID_WIDTH-1:0]    slot_trid_q;
    reg  [SLOTS*MASTER_ID_WIDTH-1:0] slot_master_id_q;
    reg  [SLOTS*BEAT_IDX_WIDTH-1:0]  slot_beat_q;
    reg  [SLOTS*LINE_WIDTH-1:0]  slot_line_q;
    integer                      control_slot_idx;
    integer                      payload_slot_idx;
    integer                      select_slot_idx;
    integer                      beat_idx;
    wire [SLOTS-1:0]             slot_read_match;
    wire [SLOTS-1:0]             slot_write_match;
    wire [SLOTS-1:0]             slot_read_beat;
    wire [SLOTS-1:0]             slot_write_ack;
    wire                         read_beat_error;
    wire                         write_ack_error;
    wire [SLOTS-1:0]             response_grant;
    wire [SLOT_IDX_WIDTH-1:0]    response_grant_index_unused;
    wire                         response_any;
    wire                         response_load;
    reg  [ID_WIDTH-1:0]          select_trid;
    reg  [MASTER_ID_WIDTH-1:0]   select_master_id;
    reg  [LINE_WIDTH-1:0]        select_line;
    reg                          select_error;
    reg                          response_valid_q;
    reg  [ID_WIDTH-1:0]          response_trid_q;
    reg  [MASTER_ID_WIDTH-1:0]   response_master_id_q;
    reg  [LINE_WIDTH-1:0]        response_line_q;
    reg                          response_error_q;
    reg                          read_addr_valid_q;
    reg  [ID_WIDTH-1:0]          read_addr_id_q;
    reg  [AXI_ADDR_WIDTH-1:0]    read_addr_q;
    reg  [7:0]                   read_len_q;
    reg  [2:0]                   read_size_q;
    reg  [3:0]                   read_cache_q;
    wire                         read_addr_accepted;
    reg                          write_busy_q;
    reg                          write_addr_done_q;
    reg                          write_data_done_q;
    reg  [BEAT_IDX_WIDTH-1:0]    write_beat_q;
    reg  [BEAT_IDX_WIDTH-1:0]    write_end_beat_q;
    reg  [ID_WIDTH-1:0]          write_id_q;
    reg  [AXI_ADDR_WIDTH-1:0]    write_addr_q;
    reg  [7:0]                   write_len_q;
    reg  [2:0]                   write_size_q;
    reg  [3:0]                   write_cache_q;
    reg  [LINE_WIDTH-1:0]        write_line_q;
    reg  [LINE_BYTES-1:0]        write_mask_q;
    wire                         write_addr_fire;
    wire                         write_data_fire;
    wire                         write_last_beat;
    genvar                       slot_gen;
    assign request_addr      = l1_dcache_req[REQ_ADDR_LSB +: PACKET_ADDR_WIDTH];
    assign request_is_write  = l1_dcache_req[REQ_RW_BIT];
    assign request_master_id = l1_dcache_req[REQ_MID_LSB +: MASTER_ID_WIDTH];
    assign request_trid      = l1_dcache_req[REQ_TRID_LSB +: ID_WIDTH];
    assign request_line      = l1_dcache_req[REQ_DATA_LSB +: LINE_WIDTH];
    assign request_beat_idx  = request_addr[BYTE_LANE_WIDTH +: BEAT_IDX_WIDTH];
    assign request_beat_mask =
        l1_dcache_req_mask[request_beat_idx*STROBE_WIDTH +: STROBE_WIDTH];
    always @* begin : nc_size_proc
        size_tree       = request_beat_mask;
        size_group_found = 1'b0;
        request_nc_size = 3'd0;
        for (size_level = 1; size_level <= BYTE_LANE_WIDTH;
             size_level = size_level + 1) begin
            size_group_found = 1'b0;
            for (pair_idx = 0; pair_idx < (STROBE_WIDTH >> size_level);
                 pair_idx = pair_idx + 1) begin
                size_tree[pair_idx] = size_tree[2*pair_idx]
                                    & size_tree[2*pair_idx + 1];
                size_group_found = size_group_found | size_tree[pair_idx];
            end
            if (size_group_found) begin
                request_nc_size = size_level[2:0];
            end
        end
    end
    assign request_axi_addr  = l1_dcache_req_nc
        ? request_addr[AXI_ADDR_WIDTH-1:0]
        : {request_addr[AXI_ADDR_WIDTH-1:LINE_OFFSET_WIDTH],
           {LINE_OFFSET_WIDTH{1'b0}}};
    assign request_axi_len   = l1_dcache_req_nc ? SINGLE_BEAT_LEN : LINE_BURST_LEN;
    assign request_axi_size  = l1_dcache_req_nc ? request_nc_size : FULL_BEAT_SIZE;
    assign request_axi_cache = l1_dcache_req_nc ? CACHE_DEVICE : CACHE_WRITE_BACK;
    assign any_slot_free = ~(&slot_valid_q);
    generate
        for (slot_gen = 0; slot_gen < SLOTS; slot_gen = slot_gen + 1)
        begin : g_free_pick
            if (slot_gen == 0) begin : g_first
                assign slot_free_onehot[slot_gen] = ~slot_valid_q[slot_gen];
            end else begin : g_rest
                assign slot_free_onehot[slot_gen] = ~slot_valid_q[slot_gen]
                    & (&slot_valid_q[slot_gen-1:0]);
            end
        end
    endgenerate
    assign request_ready       = any_slot_free & ~read_addr_valid_q
                                 & ~write_busy_q;
    assign request_taken       = l1_dcache_req_valid & request_ready;
    assign slot_allocate       = {SLOTS{request_taken}} & slot_free_onehot;
    assign s0_dcache_req_ready = request_ready;
    generate
        for (slot_gen = 0; slot_gen < SLOTS; slot_gen = slot_gen + 1)
        begin : g_match
            assign slot_read_match[slot_gen] = slot_valid_q[slot_gen]
                & ~slot_done_q[slot_gen] & ~slot_is_write_q[slot_gen]
                & (slot_trid_q[slot_gen*ID_WIDTH +: ID_WIDTH] == m_axi_rid);
            assign slot_write_match[slot_gen] = slot_valid_q[slot_gen]
                & ~slot_done_q[slot_gen] & slot_is_write_q[slot_gen]
                & (slot_trid_q[slot_gen*ID_WIDTH +: ID_WIDTH] == m_axi_bid);
        end
    endgenerate
    assign slot_read_beat  = {SLOTS{m_axi_rvalid}} & slot_read_match;
    assign slot_write_ack  = {SLOTS{m_axi_bvalid}} & slot_write_match;
    assign read_beat_error = m_axi_rresp[RESP_ERROR_BIT];
    assign write_ack_error = m_axi_bresp[RESP_ERROR_BIT];
    always @(posedge clk) begin : slot_control_proc
        if (rst) begin
            slot_valid_q <= {SLOTS{1'b0}};
            slot_done_q  <= {SLOTS{1'b0}};
            slot_error_q <= {SLOTS{1'b0}};
        end else begin
            for (control_slot_idx = 0; control_slot_idx < SLOTS; control_slot_idx = control_slot_idx + 1) begin
                if (slot_allocate[control_slot_idx]) begin
                    slot_valid_q[control_slot_idx] <= 1'b1;
                    slot_done_q[control_slot_idx]  <= 1'b0;
                    slot_error_q[control_slot_idx] <= 1'b0;
                end else if (response_load && response_grant[control_slot_idx]) begin
                    slot_valid_q[control_slot_idx] <= 1'b0;
                    slot_done_q[control_slot_idx]  <= 1'b0;
                end else if (slot_read_beat[control_slot_idx]) begin
                    slot_error_q[control_slot_idx] <= slot_error_q[control_slot_idx]
                                              | read_beat_error;
                    if (m_axi_rlast) begin
                        slot_done_q[control_slot_idx] <= 1'b1;
                    end
                end else if (slot_write_ack[control_slot_idx]) begin
                    slot_error_q[control_slot_idx] <= write_ack_error;
                    slot_done_q[control_slot_idx]  <= 1'b1;
                end
            end
        end
    end
    always @(posedge clk) begin : slot_payload_proc
        for (payload_slot_idx = 0; payload_slot_idx < SLOTS; payload_slot_idx = payload_slot_idx + 1) begin
            if (slot_allocate[payload_slot_idx]) begin
                slot_is_write_q[payload_slot_idx] <= request_is_write;
                slot_trid_q[payload_slot_idx*ID_WIDTH +: ID_WIDTH] <= request_trid;
                slot_master_id_q[payload_slot_idx*MASTER_ID_WIDTH +: MASTER_ID_WIDTH]
                    <= request_master_id;
                slot_beat_q[payload_slot_idx*BEAT_IDX_WIDTH +: BEAT_IDX_WIDTH]
                    <= l1_dcache_req_nc ? request_beat_idx
                                        : {BEAT_IDX_WIDTH{1'b0}};
            end else if (slot_read_beat[payload_slot_idx]) begin
                slot_beat_q[payload_slot_idx*BEAT_IDX_WIDTH +: BEAT_IDX_WIDTH]
                    <= slot_beat_q[payload_slot_idx*BEAT_IDX_WIDTH +: BEAT_IDX_WIDTH]
                       + 1'b1;
            end
            for (beat_idx = 0; beat_idx < BEATS; beat_idx = beat_idx + 1) begin
                if (slot_read_beat[payload_slot_idx]
                    && (slot_beat_q[payload_slot_idx*BEAT_IDX_WIDTH +: BEAT_IDX_WIDTH]
                        == beat_idx)) begin
                    slot_line_q[(payload_slot_idx*BEATS + beat_idx)*AXI_DATA_WIDTH
                                +: AXI_DATA_WIDTH] <= m_axi_rdata;
                end
            end
        end
    end
    l1d_arb_rr_flat #(
        .REQUESTERS (SLOTS)
    ) u_response_round_robin (
        .clk          (clk),
        .rst          (rst),
        .request_bits (slot_done_q),
        .grant_taken  (response_load),
        .grant_onehot (response_grant),
        .grant_index  (response_grant_index_unused),
        .any_request  (response_any)
    );
    assign response_load = response_any
                           & (~response_valid_q | l1d_rsp_ready);
    always @* begin : response_select_proc
        select_trid      = {ID_WIDTH{1'b0}};
        select_master_id = {MASTER_ID_WIDTH{1'b0}};
        select_line      = {LINE_WIDTH{1'b0}};
        select_error     = 1'b0;
        for (select_slot_idx = 0; select_slot_idx < SLOTS; select_slot_idx = select_slot_idx + 1) begin
            select_trid = select_trid
                | ({ID_WIDTH{response_grant[select_slot_idx]}}
                   & slot_trid_q[select_slot_idx*ID_WIDTH +: ID_WIDTH]);
            select_master_id = select_master_id
                | ({MASTER_ID_WIDTH{response_grant[select_slot_idx]}}
                   & slot_master_id_q[select_slot_idx*MASTER_ID_WIDTH
                                      +: MASTER_ID_WIDTH]);
            select_line = select_line
                | ({LINE_WIDTH{response_grant[select_slot_idx]
                               & ~slot_is_write_q[select_slot_idx]}}
                   & slot_line_q[select_slot_idx*LINE_WIDTH +: LINE_WIDTH]);
            select_error = select_error
                | (response_grant[select_slot_idx] & slot_error_q[select_slot_idx]);
        end
    end
    always @(posedge clk) begin : response_control_proc
        if (rst) begin
            response_valid_q <= 1'b0;
            response_error_q <= 1'b0;
        end else if (response_load) begin
            response_valid_q <= 1'b1;
            response_error_q <= select_error;
        end else if (l1d_rsp_ready) begin
            response_valid_q <= 1'b0;
            response_error_q <= 1'b0;
        end
    end
    always @(posedge clk) begin : response_payload_proc
        if (response_load) begin
            response_trid_q      <= select_trid;
            response_master_id_q <= select_master_id;
            response_line_q      <= select_line;
        end
    end
    assign l1d_rsp_valid = response_valid_q;
    assign l1d_rsp_data  = {response_master_id_q, response_trid_q,
                            response_line_q, RSP_IS_VALUE, RSP_PD_VALUE};
    assign l1d_rsp_err   = response_error_q;
    assign read_addr_accepted = read_addr_valid_q & m_axi_arready;
    always @(posedge clk) begin : read_addr_control_proc
        if (rst) begin
            read_addr_valid_q <= 1'b0;
        end else if (request_taken && !request_is_write) begin
            read_addr_valid_q <= 1'b1;
        end else if (read_addr_accepted) begin
            read_addr_valid_q <= 1'b0;
        end
    end
    always @(posedge clk) begin : read_addr_payload_proc
        if (request_taken && !request_is_write) begin
            read_addr_id_q <= request_trid;
            read_addr_q    <= request_axi_addr;
            read_len_q     <= request_axi_len;
            read_size_q    <= request_axi_size;
            read_cache_q   <= request_axi_cache;
        end
    end
    assign write_addr_fire = write_busy_q & ~write_addr_done_q & m_axi_awready;
    assign write_data_fire = write_busy_q & ~write_data_done_q & m_axi_wready;
    assign write_last_beat = (write_beat_q == write_end_beat_q);
    always @(posedge clk) begin : write_control_proc
        if (rst) begin
            write_busy_q      <= 1'b0;
            write_addr_done_q <= 1'b0;
            write_data_done_q <= 1'b0;
            write_beat_q      <= {BEAT_IDX_WIDTH{1'b0}};
        end else if (request_taken && request_is_write) begin
            write_busy_q      <= 1'b1;
            write_addr_done_q <= 1'b0;
            write_data_done_q <= 1'b0;
            write_beat_q      <= l1_dcache_req_nc ? request_beat_idx
                                                  : {BEAT_IDX_WIDTH{1'b0}};
        end else if (write_busy_q) begin
            if (write_addr_fire) begin
                write_addr_done_q <= 1'b1;
            end
            if (write_data_fire) begin
                if (write_last_beat) begin
                    write_data_done_q <= 1'b1;
                end else begin
                    write_beat_q <= write_beat_q + 1'b1;
                end
            end
            if ((write_addr_done_q || write_addr_fire)
                && (write_data_done_q || (write_data_fire && write_last_beat)))
            begin
                write_busy_q <= 1'b0;
            end
        end
    end
    always @(posedge clk) begin : write_payload_proc
        if (request_taken && request_is_write) begin
            write_end_beat_q <= l1_dcache_req_nc
                                ? request_beat_idx
                                : LINE_BURST_LEN[BEAT_IDX_WIDTH-1:0];
            write_id_q       <= request_trid;
            write_addr_q     <= request_axi_addr;
            write_len_q      <= request_axi_len;
            write_size_q     <= request_axi_size;
            write_cache_q    <= request_axi_cache;
            write_line_q     <= request_line;
            write_mask_q     <= l1_dcache_req_mask;
        end
    end
    assign m_axi_arvalid = read_addr_valid_q;
    assign m_axi_arid    = read_addr_id_q;
    assign m_axi_araddr  = read_addr_q;
    assign m_axi_arlen   = read_len_q;
    assign m_axi_arsize  = read_size_q;
    assign m_axi_arburst = BURST_INCR;
    assign m_axi_arcache = read_cache_q;
    assign m_axi_arprot  = PROT_DATA;
    assign m_axi_rready  = 1'b1;
    assign m_axi_awvalid = write_busy_q & ~write_addr_done_q;
    assign m_axi_awid    = write_id_q;
    assign m_axi_awaddr  = write_addr_q;
    assign m_axi_awlen   = write_len_q;
    assign m_axi_awsize  = write_size_q;
    assign m_axi_awburst = BURST_INCR;
    assign m_axi_awcache = write_cache_q;
    assign m_axi_awprot  = PROT_DATA;
    assign m_axi_wvalid  = write_busy_q & ~write_data_done_q;
    assign m_axi_wdata   =
        write_line_q[write_beat_q*AXI_DATA_WIDTH +: AXI_DATA_WIDTH];
    assign m_axi_wstrb   =
        write_mask_q[write_beat_q*STROBE_WIDTH +: STROBE_WIDTH];
    assign m_axi_wlast   = write_last_beat;
    assign m_axi_bready  = 1'b1;
endmodule
`default_nettype wire
`endif
