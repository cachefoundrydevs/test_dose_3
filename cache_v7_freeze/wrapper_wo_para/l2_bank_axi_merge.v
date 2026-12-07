`ifndef L2_BANK_AXI_MERGE_V
`define L2_BANK_AXI_MERGE_V
`default_nettype none
module l2_bank_axi_merge (
    input  wire                           clk,
    input  wire                           rst,
    input  wire [23:0]      bank_arid,
    input  wire [255:0]    bank_araddr,
    input  wire [31:0]             bank_arlen,
    input  wire [11:0]             bank_arsize,
    input  wire [7:0]             bank_arburst,
    input  wire [15:0]             bank_arcache,
    input  wire [11:0]             bank_arprot,
    input  wire [3:0]               bank_arvalid,
    output wire [3:0]               bank_arready,
    output wire [5:0]            bank_rid,
    output wire [127:0]          bank_rdata,
    output wire [1:0]                     bank_rresp,
    output wire                           bank_rlast,
    output wire [3:0]               bank_rvalid,
    input  wire [3:0]               bank_rready,
    input  wire [23:0]      bank_awid,
    input  wire [255:0]    bank_awaddr,
    input  wire [31:0]             bank_awlen,
    input  wire [11:0]             bank_awsize,
    input  wire [7:0]             bank_awburst,
    input  wire [15:0]             bank_awcache,
    input  wire [11:0]             bank_awprot,
    input  wire [3:0]               bank_awvalid,
    output wire [3:0]               bank_awready,
    input  wire [511:0]    bank_wdata,
    input  wire [63:0]  bank_wstrb,
    input  wire [3:0]               bank_wlast,
    input  wire [3:0]               bank_wvalid,
    output wire [3:0]               bank_wready,
    output wire [5:0]            bank_bid,
    output wire [1:0]                     bank_bresp,
    output wire [3:0]               bank_bvalid,
    input  wire [3:0]               bank_bready,
    input  wire                           m_axi_arready,
    output wire [5:0]   m_axi_arid,
    output wire [63:0]          m_axi_araddr,
    output wire [7:0]                     m_axi_arlen,
    output wire [2:0]                     m_axi_arsize,
    output wire [1:0]                     m_axi_arburst,
    output wire [3:0]                     m_axi_arcache,
    output wire [2:0]                     m_axi_arprot,
    output wire                           m_axi_arvalid,
    input  wire [5:0]   m_axi_rid,
    input  wire [127:0]          m_axi_rdata,
    input  wire [1:0]                     m_axi_rresp,
    input  wire                           m_axi_rlast,
    input  wire                           m_axi_rvalid,
    output wire                           m_axi_rready,
    input  wire                           m_axi_awready,
    output wire [8:0]  m_axi_awid,
    output wire [63:0]          m_axi_awaddr,
    output wire [7:0]                     m_axi_awlen,
    output wire [2:0]                     m_axi_awsize,
    output wire [1:0]                     m_axi_awburst,
    output wire [3:0]                     m_axi_awcache,
    output wire [2:0]                     m_axi_awprot,
    output wire                           m_axi_awvalid,
    input  wire                           m_axi_wready,
    output wire [8:0]  m_axi_wid,
    output wire [127:0]          m_axi_wdata,
    output wire [15:0]        m_axi_wstrb,
    output wire                           m_axi_wlast,
    output wire                           m_axi_wvalid,
    input  wire [8:0]  m_axi_bid,
    input  wire [1:0]                     m_axi_bresp,
    input  wire                           m_axi_bvalid,
    output wire                           m_axi_bready
);
    wire [3:0]              read_grant;
    wire [1:0]     read_grant_index;
    wire                          read_any;
    wire                          read_tag_free;
    wire [5:0]  read_free_tag;
    wire                          read_addr_load;
    wire [7:0]      read_long_id;
    wire [5:0]  read_out_id;
    reg  [5:0]           read_select_id;
    reg  [63:0]         read_select_addr;
    reg  [7:0]          read_select_len;
    reg  [2:0]         read_select_size;
    reg  [1:0]        read_select_burst;
    reg  [3:0]        read_select_cache;
    reg  [2:0]         read_select_prot;
    reg                           read_addr_valid_q;
    reg  [5:0]  read_addr_id_q;
    reg  [63:0]         read_addr_q;
    reg  [7:0]          read_len_q;
    reg  [2:0]         read_size_q;
    reg  [1:0]        read_burst_q;
    reg  [3:0]        read_cache_q;
    reg  [2:0]         read_prot_q;
    wire [7:0]      read_return_long_id;
    wire                          read_data_taken;
    wire                          read_data_room;
    wire                          read_data_load;
    wire                          read_tag_release;
    reg                           read_data_valid_q;
    reg  [1:0]     read_data_bank_q;
    reg  [5:0]           read_data_id_q;
    reg  [127:0]         read_data_q;
    reg  [1:0]         read_resp_q;
    reg                           read_last_q;
    wire [3:0]              write_grant;
    wire [1:0]     write_grant_index;
    wire                          write_any;
    wire                          write_tag_free;
    wire [8:0] write_free_tag;
    wire                          write_addr_load;
    wire [7:0]      write_long_id;
    wire [8:0] write_out_id;
    reg  [5:0]           write_select_id;
    reg  [63:0]         write_select_addr;
    reg  [7:0]          write_select_len;
    reg  [2:0]         write_select_size;
    reg  [1:0]        write_select_burst;
    reg  [3:0]        write_select_cache;
    reg  [2:0]         write_select_prot;
    reg                           write_addr_valid_q;
    reg  [8:0] write_addr_id_q;
    reg  [63:0]         write_addr_q;
    reg  [7:0]          write_len_q;
    reg  [2:0]         write_size_q;
    reg  [1:0]        write_burst_q;
    reg  [3:0]        write_cache_q;
    reg  [2:0]         write_prot_q;
    reg                           write_owner_valid_q;
    reg  [1:0]     write_owner_q;
    reg  [8:0] write_data_id_q;
    wire [3:0]              write_owner_onehot;
    wire                          write_last_sent;
    reg  [127:0]         write_select_data;
    reg  [15:0]       write_select_strobe;
    reg                           write_select_last;
    wire [7:0]      write_return_long_id;
    wire                          write_resp_taken;
    wire                          write_resp_room;
    wire                          write_resp_load;
    reg                           write_resp_valid_q;
    reg  [1:0]     write_resp_bank_q;
    reg  [5:0]           write_resp_id_q;
    reg  [1:0]         write_resp_q;
    integer                       read_bank_idx;
    integer                       write_bank_idx;
    integer                       data_bank_idx;
    genvar                        bank_gen;
    l1d_arb_rr_flat #(
        .REQUESTERS (4)
    ) u_read_round_robin (
        .clk          (clk),
        .rst          (rst),
        .request_bits (bank_arvalid),
        .grant_taken  (read_addr_load),
        .grant_onehot (read_grant),
        .grant_index  (read_grant_index),
        .any_request  (read_any)
    );
    always @* begin : read_select_proc
        read_select_id    = {6{1'b0}};
        read_select_addr  = {64{1'b0}};
        read_select_len   = {8{1'b0}};
        read_select_size  = {3{1'b0}};
        read_select_burst = {2{1'b0}};
        read_select_cache = {4{1'b0}};
        read_select_prot  = {3{1'b0}};
        for (read_bank_idx = 0; read_bank_idx < 4; read_bank_idx = read_bank_idx + 1) begin
            read_select_id    = read_select_id
                              | ({6{read_grant[read_bank_idx]}} & bank_arid[read_bank_idx*6 +: 6]);
            read_select_addr  = read_select_addr
                              | ({64{read_grant[read_bank_idx]}} & bank_araddr[read_bank_idx*64 +: 64]);
            read_select_len   = read_select_len
                              | ({8{read_grant[read_bank_idx]}} & bank_arlen[read_bank_idx*8 +: 8]);
            read_select_size  = read_select_size
                              | ({3{read_grant[read_bank_idx]}} & bank_arsize[read_bank_idx*3 +: 3]);
            read_select_burst = read_select_burst
                              | ({2{read_grant[read_bank_idx]}} & bank_arburst[read_bank_idx*2 +: 2]);
            read_select_cache = read_select_cache
                              | ({4{read_grant[read_bank_idx]}} & bank_arcache[read_bank_idx*4 +: 4]);
            read_select_prot  = read_select_prot
                              | ({3{read_grant[read_bank_idx]}} & bank_arprot[read_bank_idx*3 +: 3]);
        end
    end
    assign read_long_id   = {read_grant_index, read_select_id};
    assign read_addr_load = read_any & (~read_addr_valid_q | m_axi_arready) & read_tag_free;
    assign bank_arready   = read_grant & {4{read_addr_load}};
    always @(posedge clk) begin : read_addr_control_proc
        if (rst) begin
            read_addr_valid_q <= 1'b0;
        end else if (read_addr_load) begin
            read_addr_valid_q <= 1'b1;
        end else if (m_axi_arready) begin
            read_addr_valid_q <= 1'b0;
        end
    end
    always @(posedge clk) begin : read_addr_payload_proc
        if (read_addr_load) begin
            read_addr_id_q <= read_out_id;
            read_addr_q    <= read_select_addr;
            read_len_q     <= read_select_len;
            read_size_q    <= read_select_size;
            read_burst_q   <= read_select_burst;
            read_cache_q   <= read_select_cache;
            read_prot_q    <= read_select_prot;
        end
    end
    assign m_axi_arvalid = read_addr_valid_q;
    assign m_axi_arid    = read_addr_id_q;
    assign m_axi_araddr  = read_addr_q;
    assign m_axi_arlen   = read_len_q;
    assign m_axi_arsize  = read_size_q;
    assign m_axi_arburst = read_burst_q;
    assign m_axi_arcache = read_cache_q;
    assign m_axi_arprot  = read_prot_q;
    assign read_data_taken = |(bank_rvalid & bank_rready);
    assign read_data_room  = ~read_data_valid_q | read_data_taken;
    assign read_data_load  = m_axi_rvalid & read_data_room;
    assign read_tag_release = read_data_load & m_axi_rlast;
    assign m_axi_rready    = read_data_room;
    always @(posedge clk) begin : read_data_control_proc
        if (rst) begin
            read_data_valid_q <= 1'b0;
        end else if (read_data_load) begin
            read_data_valid_q <= 1'b1;
        end else if (read_data_taken) begin
            read_data_valid_q <= 1'b0;
        end
    end
    always @(posedge clk) begin : read_data_payload_proc
        if (read_data_load) begin
            read_data_bank_q <= read_return_long_id[6 +: 2];
            read_data_id_q   <= read_return_long_id[5:0];
            read_data_q      <= m_axi_rdata;
            read_resp_q      <= m_axi_rresp;
            read_last_q      <= m_axi_rlast;
        end
    end
    assign bank_rid   = read_data_id_q;
    assign bank_rdata = read_data_q;
    assign bank_rresp = read_resp_q;
    assign bank_rlast = read_last_q;
    l1d_arb_rr_flat #(
        .REQUESTERS (4)
    ) u_write_round_robin (
        .clk          (clk),
        .rst          (rst),
        .request_bits (bank_awvalid),
        .grant_taken  (write_addr_load),
        .grant_onehot (write_grant),
        .grant_index  (write_grant_index),
        .any_request  (write_any)
    );
    always @* begin : write_select_proc
        write_select_id    = {6{1'b0}};
        write_select_addr  = {64{1'b0}};
        write_select_len   = {8{1'b0}};
        write_select_size  = {3{1'b0}};
        write_select_burst = {2{1'b0}};
        write_select_cache = {4{1'b0}};
        write_select_prot  = {3{1'b0}};
        for (write_bank_idx = 0; write_bank_idx < 4; write_bank_idx = write_bank_idx + 1) begin
            write_select_id    = write_select_id
                               | ({6{write_grant[write_bank_idx]}} & bank_awid[write_bank_idx*6 +: 6]);
            write_select_addr  = write_select_addr
                               | ({64{write_grant[write_bank_idx]}} & bank_awaddr[write_bank_idx*64 +: 64]);
            write_select_len   = write_select_len
                               | ({8{write_grant[write_bank_idx]}} & bank_awlen[write_bank_idx*8 +: 8]);
            write_select_size  = write_select_size
                               | ({3{write_grant[write_bank_idx]}} & bank_awsize[write_bank_idx*3 +: 3]);
            write_select_burst = write_select_burst
                               | ({2{write_grant[write_bank_idx]}} & bank_awburst[write_bank_idx*2 +: 2]);
            write_select_cache = write_select_cache
                               | ({4{write_grant[write_bank_idx]}} & bank_awcache[write_bank_idx*4 +: 4]);
            write_select_prot  = write_select_prot
                               | ({3{write_grant[write_bank_idx]}} & bank_awprot[write_bank_idx*3 +: 3]);
        end
    end
    assign write_long_id   = {write_grant_index, write_select_id};
    assign write_addr_load = write_any & (~write_addr_valid_q | m_axi_awready) & ~write_owner_valid_q & write_tag_free;
    assign bank_awready    = write_grant & {4{write_addr_load}};
    always @(posedge clk) begin : write_addr_control_proc
        if (rst) begin
            write_addr_valid_q <= 1'b0;
        end else if (write_addr_load) begin
            write_addr_valid_q <= 1'b1;
        end else if (m_axi_awready) begin
            write_addr_valid_q <= 1'b0;
        end
    end
    always @(posedge clk) begin : write_addr_payload_proc
        if (write_addr_load) begin
            write_addr_id_q <= write_out_id;
            write_addr_q    <= write_select_addr;
            write_len_q     <= write_select_len;
            write_size_q    <= write_select_size;
            write_burst_q   <= write_select_burst;
            write_cache_q   <= write_select_cache;
            write_prot_q    <= write_select_prot;
        end
    end
    assign m_axi_awvalid = write_addr_valid_q;
    assign m_axi_awid    = write_addr_id_q;
    assign m_axi_awaddr  = write_addr_q;
    assign m_axi_awlen   = write_len_q;
    assign m_axi_awsize  = write_size_q;
    assign m_axi_awburst = write_burst_q;
    assign m_axi_awcache = write_cache_q;
    assign m_axi_awprot  = write_prot_q;
    generate
        for (bank_gen = 0; bank_gen < 4; bank_gen = bank_gen + 1) begin : g_write_owner
            assign write_owner_onehot[bank_gen] = write_owner_valid_q & (write_owner_q == bank_gen);
        end
    endgenerate
    always @* begin : write_data_select_proc
        write_select_data   = {128{1'b0}};
        write_select_strobe = {16{1'b0}};
        write_select_last   = 1'b0;
        for (data_bank_idx = 0; data_bank_idx < 4; data_bank_idx = data_bank_idx + 1) begin
            write_select_data   = write_select_data
                                | ({128{write_owner_onehot[data_bank_idx]}} & bank_wdata[data_bank_idx*128 +: 128]);
            write_select_strobe = write_select_strobe
                                | ({16{write_owner_onehot[data_bank_idx]}}
                                   & bank_wstrb[data_bank_idx*16 +: 16]);
            write_select_last   = write_select_last | (write_owner_onehot[data_bank_idx] & bank_wlast[data_bank_idx]);
        end
    end
    assign m_axi_wvalid    = |(write_owner_onehot & bank_wvalid);
    assign m_axi_wdata     = write_select_data;
    assign m_axi_wstrb     = write_select_strobe;
    assign m_axi_wlast     = write_select_last;
    assign m_axi_wid       = write_data_id_q;
    assign bank_wready     = write_owner_onehot & {4{m_axi_wready}};
    assign write_last_sent = m_axi_wvalid & m_axi_wready & m_axi_wlast;
    always @(posedge clk) begin : write_owner_proc
        if (rst) begin
            write_owner_valid_q <= 1'b0;
        end else if (write_addr_load) begin
            write_owner_valid_q <= 1'b1;
        end else if (write_last_sent) begin
            write_owner_valid_q <= 1'b0;
        end
    end
    always @(posedge clk) begin : write_owner_payload_proc
        if (write_addr_load) begin
            write_owner_q   <= write_grant_index;
            write_data_id_q <= write_out_id;
        end
    end
    assign write_resp_taken = |(bank_bvalid & bank_bready);
    assign write_resp_room  = ~write_resp_valid_q | write_resp_taken;
    assign write_resp_load  = m_axi_bvalid & write_resp_room;
    assign m_axi_bready     = write_resp_room;
    always @(posedge clk) begin : write_resp_control_proc
        if (rst) begin
            write_resp_valid_q <= 1'b0;
        end else if (write_resp_load) begin
            write_resp_valid_q <= 1'b1;
        end else if (write_resp_taken) begin
            write_resp_valid_q <= 1'b0;
        end
    end
    always @(posedge clk) begin : write_resp_payload_proc
        if (write_resp_load) begin
            write_resp_bank_q <= write_return_long_id[6 +: 2];
            write_resp_id_q   <= write_return_long_id[5:0];
            write_resp_q      <= m_axi_bresp;
        end
    end
    assign bank_bid   = write_resp_id_q;
    assign bank_bresp = write_resp_q;
    generate
        for (bank_gen = 0; bank_gen < 4; bank_gen = bank_gen + 1) begin : g_return_valid
            assign bank_rvalid[bank_gen] = read_data_valid_q  & (read_data_bank_q  == bank_gen);
            assign bank_bvalid[bank_gen] = write_resp_valid_q & (write_resp_bank_q == bank_gen);
        end
    endgenerate
    generate
        if (1 != 0) begin : g_read_retag
            l2_axi_id_retag #(
                .OUT_ID_WIDTH (6)
            ) u_read_retag (
                .clk            (clk),
                .rst            (rst),
                .allocate_valid (read_addr_load),
                .allocate_id    (read_long_id),
                .free_tag_valid (read_tag_free),
                .free_tag       (read_free_tag),
                .lookup_tag     (m_axi_rid),
                .lookup_id      (read_return_long_id),
                .release_valid  (read_tag_release),
                .release_tag    (m_axi_rid)
            );
            assign read_out_id = read_free_tag;
        end else if (-2 > 0) begin : g_read_pad
            assign read_tag_free       = 1'b1;
            assign read_free_tag       = {6{1'b0}};
            assign read_out_id         = {{-2{1'b0}}, read_long_id};
            assign read_return_long_id = m_axi_rid[7:0];
        end else begin : g_read_exact
            assign read_tag_free       = 1'b1;
            assign read_free_tag       = {6{1'b0}};
            assign read_out_id         = read_long_id;
            assign read_return_long_id = m_axi_rid[7:0];
        end
        if (0 != 0) begin : g_write_retag
            l2_axi_id_retag #(
                .OUT_ID_WIDTH (9)
            ) u_write_retag (
                .clk            (clk),
                .rst            (rst),
                .allocate_valid (write_addr_load),
                .allocate_id    (write_long_id),
                .free_tag_valid (write_tag_free),
                .free_tag       (write_free_tag),
                .lookup_tag     (m_axi_bid),
                .lookup_id      (write_return_long_id),
                .release_valid  (write_resp_load),
                .release_tag    (m_axi_bid)
            );
            assign write_out_id = write_free_tag;
        end else if (1 > 0) begin : g_write_pad
            assign write_tag_free       = 1'b1;
            assign write_free_tag       = {9{1'b0}};
            assign write_out_id         = {{1{1'b0}}, write_long_id};
            assign write_return_long_id = m_axi_bid[7:0];
        end else begin : g_write_exact
            assign write_tag_free       = 1'b1;
            assign write_free_tag       = {9{1'b0}};
            assign write_out_id         = write_long_id;
            assign write_return_long_id = m_axi_bid[7:0];
        end
    endgenerate
endmodule
`default_nettype wire
`endif
