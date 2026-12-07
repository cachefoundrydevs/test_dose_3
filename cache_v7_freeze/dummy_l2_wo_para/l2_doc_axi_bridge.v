`ifndef L2_DOC_AXI_BRIDGE_V
`define L2_DOC_AXI_BRIDGE_V
`default_nettype none
module l2_doc_axi_bridge (
    input  wire                          clk,
    input  wire                          rst,
    input  wire                          l1_dcache_req_valid,
    input  wire [587:0]                  l1_dcache_req,
    input  wire                          l1_dcache_req_nc,
    input  wire [63:0]                   l1_dcache_req_mask,
    output wire                          s0_dcache_req_ready,
    input  wire                          l1d_rsp_ready,
    output wire                          l1d_rsp_valid,
    output wire [521:0]                  l1d_rsp_data,
    output wire                          l1d_rsp_err,
    input  wire                          m_axi_arready,
    output wire [5:0]                    m_axi_arid,
    output wire [63:0]                   m_axi_araddr,
    output wire [7:0]                    m_axi_arlen,
    output wire [2:0]                    m_axi_arsize,
    output wire [1:0]                    m_axi_arburst,
    output wire [3:0]                    m_axi_arcache,
    output wire [2:0]                    m_axi_arprot,
    output wire                          m_axi_arvalid,
    input  wire [5:0]                    m_axi_rid,
    input  wire [127:0]                  m_axi_rdata,
    input  wire [1:0]                    m_axi_rresp,
    input  wire                          m_axi_rlast,
    input  wire                          m_axi_rvalid,
    output wire                          m_axi_rready,
    input  wire                          m_axi_awready,
    output wire [5:0]                    m_axi_awid,
    output wire [63:0]                   m_axi_awaddr,
    output wire [7:0]                    m_axi_awlen,
    output wire [2:0]                    m_axi_awsize,
    output wire [1:0]                    m_axi_awburst,
    output wire [3:0]                    m_axi_awcache,
    output wire [2:0]                    m_axi_awprot,
    output wire                          m_axi_awvalid,
    input  wire                          m_axi_wready,
    output wire [127:0]                  m_axi_wdata,
    output wire [15:0]                   m_axi_wstrb,
    output wire                          m_axi_wlast,
    output wire                          m_axi_wvalid,
    input  wire [5:0]                    m_axi_bid,
    input  wire [1:0]                    m_axi_bresp,
    input  wire                          m_axi_bvalid,
    output wire                          m_axi_bready
);
    wire [63:0]                  request_addr;
    wire                         request_is_write;
    wire [1:0]                   request_master_id;
    wire [5:0]                   request_trid;
    wire [511:0]                 request_line;
    wire [1:0]                   request_beat_idx;
    wire [15:0]                  request_beat_mask;
    reg  [15:0]                  size_tree;
    reg                          size_group_found;
    reg  [2:0]                   request_nc_size;
    wire [63:0]                  request_axi_addr;
    wire [7:0]                   request_axi_len;
    wire [2:0]                   request_axi_size;
    wire [3:0]                   request_axi_cache;
    integer                      size_level;
    integer                      pair_idx;
    wire                         any_slot_free;
    wire [15:0]                  slot_free_onehot;
    wire                         request_ready;
    wire                         request_taken;
    wire [15:0]                  slot_allocate;
    reg  [15:0]                  slot_valid_q;
    reg  [15:0]                  slot_done_q;
    reg  [15:0]                  slot_is_write_q;
    reg  [15:0]                  slot_error_q;
    reg  [95:0]                  slot_trid_q;
    reg  [31:0]                  slot_master_id_q;
    reg  [31:0]                  slot_beat_q;
    reg  [8191:0]                slot_line_q;
    integer                      control_slot_idx;
    integer                      payload_slot_idx;
    integer                      select_slot_idx;
    integer                      beat_idx;
    wire [15:0]                  slot_read_match;
    wire [15:0]                  slot_write_match;
    wire [15:0]                  slot_read_beat;
    wire [15:0]                  slot_write_ack;
    wire                         read_beat_error;
    wire                         write_ack_error;
    wire [15:0]                  response_grant;
    wire [3:0]                   response_grant_index_unused;
    wire                         response_any;
    wire                         response_load;
    reg  [5:0]                   select_trid;
    reg  [1:0]                   select_master_id;
    reg  [511:0]                 select_line;
    reg                          select_error;
    reg                          response_valid_q;
    reg  [5:0]                   response_trid_q;
    reg  [1:0]                   response_master_id_q;
    reg  [511:0]                 response_line_q;
    reg                          response_error_q;
    reg                          read_addr_valid_q;
    reg  [5:0]                   read_addr_id_q;
    reg  [63:0]                  read_addr_q;
    reg  [7:0]                   read_len_q;
    reg  [2:0]                   read_size_q;
    reg  [3:0]                   read_cache_q;
    wire                         read_addr_accepted;
    reg                          write_busy_q;
    reg                          write_addr_done_q;
    reg                          write_data_done_q;
    reg  [1:0]                   write_beat_q;
    reg  [1:0]                   write_end_beat_q;
    reg  [5:0]                   write_id_q;
    reg  [63:0]                  write_addr_q;
    reg  [7:0]                   write_len_q;
    reg  [2:0]                   write_size_q;
    reg  [3:0]                   write_cache_q;
    reg  [511:0]                 write_line_q;
    reg  [63:0]                  write_mask_q;
    wire                         write_addr_fire;
    wire                         write_data_fire;
    wire                         write_last_beat;
    genvar                       slot_gen;
    assign request_addr      = l1_dcache_req[524 +: 64];
    assign request_is_write  = l1_dcache_req[523];
    assign request_master_id = l1_dcache_req[521 +: 2];
    assign request_trid      = l1_dcache_req[515 +: 6];
    assign request_line      = l1_dcache_req[3 +: 512];
    assign request_beat_idx  = request_addr[4 +: 2];
    assign request_beat_mask =
        l1_dcache_req_mask[request_beat_idx*16 +: 16];
    always @* begin : nc_size_proc
        size_tree       = request_beat_mask;
        size_group_found = 1'b0;
        request_nc_size = 3'd0;
        for (size_level = 1; size_level <= 4;
             size_level = size_level + 1) begin
            size_group_found = 1'b0;
            for (pair_idx = 0; pair_idx < (16 >> size_level);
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
        ? request_addr[63:0]
        : {request_addr[63:6],
           {6{1'b0}}};
    assign request_axi_len   = l1_dcache_req_nc ? 8'd0 : 8'd3;
    assign request_axi_size  = l1_dcache_req_nc ? request_nc_size : 3'd4;
    assign request_axi_cache = l1_dcache_req_nc ? 4'b0000 : 4'b1111;
    assign any_slot_free = ~(&slot_valid_q);
    generate
        for (slot_gen = 0; slot_gen < 16; slot_gen = slot_gen + 1)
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
    assign slot_allocate       = {16{request_taken}} & slot_free_onehot;
    assign s0_dcache_req_ready = request_ready;
    generate
        for (slot_gen = 0; slot_gen < 16; slot_gen = slot_gen + 1)
        begin : g_match
            assign slot_read_match[slot_gen] = slot_valid_q[slot_gen]
                & ~slot_done_q[slot_gen] & ~slot_is_write_q[slot_gen]
                & (slot_trid_q[slot_gen*6 +: 6] == m_axi_rid);
            assign slot_write_match[slot_gen] = slot_valid_q[slot_gen]
                & ~slot_done_q[slot_gen] & slot_is_write_q[slot_gen]
                & (slot_trid_q[slot_gen*6 +: 6] == m_axi_bid);
        end
    endgenerate
    assign slot_read_beat  = {16{m_axi_rvalid}} & slot_read_match;
    assign slot_write_ack  = {16{m_axi_bvalid}} & slot_write_match;
    assign read_beat_error = m_axi_rresp[1];
    assign write_ack_error = m_axi_bresp[1];
    always @(posedge clk) begin : slot_control_proc
        if (rst) begin
            slot_valid_q <= {16{1'b0}};
            slot_done_q  <= {16{1'b0}};
            slot_error_q <= {16{1'b0}};
        end else begin
            for (control_slot_idx = 0; control_slot_idx < 16; control_slot_idx = control_slot_idx + 1) begin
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
        for (payload_slot_idx = 0; payload_slot_idx < 16; payload_slot_idx = payload_slot_idx + 1) begin
            if (slot_allocate[payload_slot_idx]) begin
                slot_is_write_q[payload_slot_idx] <= request_is_write;
                slot_trid_q[payload_slot_idx*6 +: 6] <= request_trid;
                slot_master_id_q[payload_slot_idx*2 +: 2]
                    <= request_master_id;
                slot_beat_q[payload_slot_idx*2 +: 2]
                    <= l1_dcache_req_nc ? request_beat_idx
                                        : {2{1'b0}};
            end else if (slot_read_beat[payload_slot_idx]) begin
                slot_beat_q[payload_slot_idx*2 +: 2]
                    <= slot_beat_q[payload_slot_idx*2 +: 2]
                       + 1'b1;
            end
            for (beat_idx = 0; beat_idx < 4; beat_idx = beat_idx + 1) begin
                if (slot_read_beat[payload_slot_idx]
                    && (slot_beat_q[payload_slot_idx*2 +: 2]
                        == beat_idx)) begin
                    slot_line_q[(payload_slot_idx*4 + beat_idx)*128
                                +: 128] <= m_axi_rdata;
                end
            end
        end
    end
    l1d_arb_rr_flat #(
        .REQUESTERS (16)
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
        select_trid      = {6{1'b0}};
        select_master_id = {2{1'b0}};
        select_line      = {512{1'b0}};
        select_error     = 1'b0;
        for (select_slot_idx = 0; select_slot_idx < 16; select_slot_idx = select_slot_idx + 1) begin
            select_trid = select_trid
                | ({6{response_grant[select_slot_idx]}}
                   & slot_trid_q[select_slot_idx*6 +: 6]);
            select_master_id = select_master_id
                | ({2{response_grant[select_slot_idx]}}
                   & slot_master_id_q[select_slot_idx*2
                                      +: 2]);
            select_line = select_line
                | ({512{response_grant[select_slot_idx]
                               & ~slot_is_write_q[select_slot_idx]}}
                   & slot_line_q[select_slot_idx*512 +: 512]);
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
                            response_line_q, 1'b0, 1'b0};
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
            write_beat_q      <= {2{1'b0}};
        end else if (request_taken && request_is_write) begin
            write_busy_q      <= 1'b1;
            write_addr_done_q <= 1'b0;
            write_data_done_q <= 1'b0;
            write_beat_q      <= l1_dcache_req_nc ? request_beat_idx
                                                  : {2{1'b0}};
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
                                : 2'd3;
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
    assign m_axi_arburst = 2'b01;
    assign m_axi_arcache = read_cache_q;
    assign m_axi_arprot  = 3'b000;
    assign m_axi_rready  = 1'b1;
    assign m_axi_awvalid = write_busy_q & ~write_addr_done_q;
    assign m_axi_awid    = write_id_q;
    assign m_axi_awaddr  = write_addr_q;
    assign m_axi_awlen   = write_len_q;
    assign m_axi_awsize  = write_size_q;
    assign m_axi_awburst = 2'b01;
    assign m_axi_awcache = write_cache_q;
    assign m_axi_awprot  = 3'b000;
    assign m_axi_wvalid  = write_busy_q & ~write_data_done_q;
    assign m_axi_wdata   =
        write_line_q[write_beat_q*128 +: 128];
    assign m_axi_wstrb   =
        write_mask_q[write_beat_q*16 +: 16];
    assign m_axi_wlast   = write_last_beat;
    assign m_axi_bready  = 1'b1;
endmodule
`default_nettype wire
`endif
