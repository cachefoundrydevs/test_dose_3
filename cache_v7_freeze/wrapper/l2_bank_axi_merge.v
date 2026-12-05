`ifndef L2_BANK_AXI_MERGE_V
`define L2_BANK_AXI_MERGE_V
`default_nettype none
module l2_bank_axi_merge #(
    parameter BANKS              = 4,
    parameter ID_WIDTH           = 6,
    parameter ADDR_WIDTH         = 64,
    parameter DATA_WIDTH         = 128,
    parameter READ_OUT_ID_WIDTH  = 8,
    parameter WRITE_OUT_ID_WIDTH = 8
) (
    input  wire                           clk,
    input  wire                           rst,
    input  wire [BANKS*ID_WIDTH-1:0]      bank_arid,
    input  wire [BANKS*ADDR_WIDTH-1:0]    bank_araddr,
    input  wire [BANKS*8-1:0]             bank_arlen,
    input  wire [BANKS*3-1:0]             bank_arsize,
    input  wire [BANKS*2-1:0]             bank_arburst,
    input  wire [BANKS*4-1:0]             bank_arcache,
    input  wire [BANKS*3-1:0]             bank_arprot,
    input  wire [BANKS-1:0]               bank_arvalid,
    output wire [BANKS-1:0]               bank_arready,
    output wire [ID_WIDTH-1:0]            bank_rid,
    output wire [DATA_WIDTH-1:0]          bank_rdata,
    output wire [1:0]                     bank_rresp,
    output wire                           bank_rlast,
    output wire [BANKS-1:0]               bank_rvalid,
    input  wire [BANKS-1:0]               bank_rready,
    input  wire [BANKS*ID_WIDTH-1:0]      bank_awid,
    input  wire [BANKS*ADDR_WIDTH-1:0]    bank_awaddr,
    input  wire [BANKS*8-1:0]             bank_awlen,
    input  wire [BANKS*3-1:0]             bank_awsize,
    input  wire [BANKS*2-1:0]             bank_awburst,
    input  wire [BANKS*4-1:0]             bank_awcache,
    input  wire [BANKS*3-1:0]             bank_awprot,
    input  wire [BANKS-1:0]               bank_awvalid,
    output wire [BANKS-1:0]               bank_awready,
    input  wire [BANKS*DATA_WIDTH-1:0]    bank_wdata,
    input  wire [BANKS*DATA_WIDTH/8-1:0]  bank_wstrb,
    input  wire [BANKS-1:0]               bank_wlast,
    input  wire [BANKS-1:0]               bank_wvalid,
    output wire [BANKS-1:0]               bank_wready,
    output wire [ID_WIDTH-1:0]            bank_bid,
    output wire [1:0]                     bank_bresp,
    output wire [BANKS-1:0]               bank_bvalid,
    input  wire [BANKS-1:0]               bank_bready,
    input  wire                           m_axi_arready,
    output wire [READ_OUT_ID_WIDTH-1:0]   m_axi_arid,
    output wire [ADDR_WIDTH-1:0]          m_axi_araddr,
    output wire [7:0]                     m_axi_arlen,
    output wire [2:0]                     m_axi_arsize,
    output wire [1:0]                     m_axi_arburst,
    output wire [3:0]                     m_axi_arcache,
    output wire [2:0]                     m_axi_arprot,
    output wire                           m_axi_arvalid,
    input  wire [READ_OUT_ID_WIDTH-1:0]   m_axi_rid,
    input  wire [DATA_WIDTH-1:0]          m_axi_rdata,
    input  wire [1:0]                     m_axi_rresp,
    input  wire                           m_axi_rlast,
    input  wire                           m_axi_rvalid,
    output wire                           m_axi_rready,
    input  wire                           m_axi_awready,
    output wire [WRITE_OUT_ID_WIDTH-1:0]  m_axi_awid,
    output wire [ADDR_WIDTH-1:0]          m_axi_awaddr,
    output wire [7:0]                     m_axi_awlen,
    output wire [2:0]                     m_axi_awsize,
    output wire [1:0]                     m_axi_awburst,
    output wire [3:0]                     m_axi_awcache,
    output wire [2:0]                     m_axi_awprot,
    output wire                           m_axi_awvalid,
    input  wire                           m_axi_wready,
    output wire [WRITE_OUT_ID_WIDTH-1:0]  m_axi_wid,
    output wire [DATA_WIDTH-1:0]          m_axi_wdata,
    output wire [DATA_WIDTH/8-1:0]        m_axi_wstrb,
    output wire                           m_axi_wlast,
    output wire                           m_axi_wvalid,
    input  wire [WRITE_OUT_ID_WIDTH-1:0]  m_axi_bid,
    input  wire [1:0]                     m_axi_bresp,
    input  wire                           m_axi_bvalid,
    output wire                           m_axi_bready
);
    localparam BANK_IDX_WIDTH = $clog2(BANKS);
    localparam LONG_ID_WIDTH  = BANK_IDX_WIDTH + ID_WIDTH;
    localparam STROBE_WIDTH   = DATA_WIDTH / 8;
    localparam LEN_WIDTH      = 8;
    localparam SIZE_WIDTH     = 3;
    localparam BURST_WIDTH    = 2;
    localparam CACHE_WIDTH    = 4;
    localparam PROT_WIDTH     = 3;
    localparam RESP_WIDTH     = 2;
    localparam READ_RETAG     = (READ_OUT_ID_WIDTH  < LONG_ID_WIDTH) ? 1 : 0;
    localparam WRITE_RETAG    = (WRITE_OUT_ID_WIDTH < LONG_ID_WIDTH) ? 1 : 0;
    localparam READ_ID_PAD    = READ_OUT_ID_WIDTH  - LONG_ID_WIDTH;
    localparam WRITE_ID_PAD   = WRITE_OUT_ID_WIDTH - LONG_ID_WIDTH;
    wire [BANKS-1:0]              read_grant;
    wire [BANK_IDX_WIDTH-1:0]     read_grant_index;
    wire                          read_any;
    wire                          read_tag_free;
    wire [READ_OUT_ID_WIDTH-1:0]  read_free_tag;
    wire                          read_addr_load;
    wire [LONG_ID_WIDTH-1:0]      read_long_id;
    wire [READ_OUT_ID_WIDTH-1:0]  read_out_id;
    reg  [ID_WIDTH-1:0]           read_select_id;
    reg  [ADDR_WIDTH-1:0]         read_select_addr;
    reg  [LEN_WIDTH-1:0]          read_select_len;
    reg  [SIZE_WIDTH-1:0]         read_select_size;
    reg  [BURST_WIDTH-1:0]        read_select_burst;
    reg  [CACHE_WIDTH-1:0]        read_select_cache;
    reg  [PROT_WIDTH-1:0]         read_select_prot;
    reg                           read_addr_valid_q;
    reg  [READ_OUT_ID_WIDTH-1:0]  read_addr_id_q;
    reg  [ADDR_WIDTH-1:0]         read_addr_q;
    reg  [LEN_WIDTH-1:0]          read_len_q;
    reg  [SIZE_WIDTH-1:0]         read_size_q;
    reg  [BURST_WIDTH-1:0]        read_burst_q;
    reg  [CACHE_WIDTH-1:0]        read_cache_q;
    reg  [PROT_WIDTH-1:0]         read_prot_q;
    wire [LONG_ID_WIDTH-1:0]      read_return_long_id;
    wire                          read_data_taken;
    wire                          read_data_room;
    wire                          read_data_load;
    wire                          read_tag_release;
    reg                           read_data_valid_q;
    reg  [BANK_IDX_WIDTH-1:0]     read_data_bank_q;
    reg  [ID_WIDTH-1:0]           read_data_id_q;
    reg  [DATA_WIDTH-1:0]         read_data_q;
    reg  [RESP_WIDTH-1:0]         read_resp_q;
    reg                           read_last_q;
    wire [BANKS-1:0]              write_grant;
    wire [BANK_IDX_WIDTH-1:0]     write_grant_index;
    wire                          write_any;
    wire                          write_tag_free;
    wire [WRITE_OUT_ID_WIDTH-1:0] write_free_tag;
    wire                          write_addr_load;
    wire [LONG_ID_WIDTH-1:0]      write_long_id;
    wire [WRITE_OUT_ID_WIDTH-1:0] write_out_id;
    reg  [ID_WIDTH-1:0]           write_select_id;
    reg  [ADDR_WIDTH-1:0]         write_select_addr;
    reg  [LEN_WIDTH-1:0]          write_select_len;
    reg  [SIZE_WIDTH-1:0]         write_select_size;
    reg  [BURST_WIDTH-1:0]        write_select_burst;
    reg  [CACHE_WIDTH-1:0]        write_select_cache;
    reg  [PROT_WIDTH-1:0]         write_select_prot;
    reg                           write_addr_valid_q;
    reg  [WRITE_OUT_ID_WIDTH-1:0] write_addr_id_q;
    reg  [ADDR_WIDTH-1:0]         write_addr_q;
    reg  [LEN_WIDTH-1:0]          write_len_q;
    reg  [SIZE_WIDTH-1:0]         write_size_q;
    reg  [BURST_WIDTH-1:0]        write_burst_q;
    reg  [CACHE_WIDTH-1:0]        write_cache_q;
    reg  [PROT_WIDTH-1:0]         write_prot_q;
    reg                           write_owner_valid_q;
    reg  [BANK_IDX_WIDTH-1:0]     write_owner_q;
    reg  [WRITE_OUT_ID_WIDTH-1:0] write_data_id_q;
    wire [BANKS-1:0]              write_owner_onehot;
    wire                          write_last_sent;
    reg  [DATA_WIDTH-1:0]         write_select_data;
    reg  [STROBE_WIDTH-1:0]       write_select_strobe;
    reg                           write_select_last;
    wire [LONG_ID_WIDTH-1:0]      write_return_long_id;
    wire                          write_resp_taken;
    wire                          write_resp_room;
    wire                          write_resp_load;
    reg                           write_resp_valid_q;
    reg  [BANK_IDX_WIDTH-1:0]     write_resp_bank_q;
    reg  [ID_WIDTH-1:0]           write_resp_id_q;
    reg  [RESP_WIDTH-1:0]         write_resp_q;
    integer                       read_bank_idx;
    integer                       write_bank_idx;
    integer                       data_bank_idx;
    genvar                        bank_gen;
    l1d_arb_rr_flat #(
        .REQUESTERS (BANKS)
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
        read_select_id    = {ID_WIDTH{1'b0}};
        read_select_addr  = {ADDR_WIDTH{1'b0}};
        read_select_len   = {LEN_WIDTH{1'b0}};
        read_select_size  = {SIZE_WIDTH{1'b0}};
        read_select_burst = {BURST_WIDTH{1'b0}};
        read_select_cache = {CACHE_WIDTH{1'b0}};
        read_select_prot  = {PROT_WIDTH{1'b0}};
        for (read_bank_idx = 0; read_bank_idx < BANKS; read_bank_idx = read_bank_idx + 1) begin
            read_select_id    = read_select_id
                              | ({ID_WIDTH{read_grant[read_bank_idx]}} & bank_arid[read_bank_idx*ID_WIDTH +: ID_WIDTH]);
            read_select_addr  = read_select_addr
                              | ({ADDR_WIDTH{read_grant[read_bank_idx]}} & bank_araddr[read_bank_idx*ADDR_WIDTH +: ADDR_WIDTH]);
            read_select_len   = read_select_len
                              | ({LEN_WIDTH{read_grant[read_bank_idx]}} & bank_arlen[read_bank_idx*LEN_WIDTH +: LEN_WIDTH]);
            read_select_size  = read_select_size
                              | ({SIZE_WIDTH{read_grant[read_bank_idx]}} & bank_arsize[read_bank_idx*SIZE_WIDTH +: SIZE_WIDTH]);
            read_select_burst = read_select_burst
                              | ({BURST_WIDTH{read_grant[read_bank_idx]}} & bank_arburst[read_bank_idx*BURST_WIDTH +: BURST_WIDTH]);
            read_select_cache = read_select_cache
                              | ({CACHE_WIDTH{read_grant[read_bank_idx]}} & bank_arcache[read_bank_idx*CACHE_WIDTH +: CACHE_WIDTH]);
            read_select_prot  = read_select_prot
                              | ({PROT_WIDTH{read_grant[read_bank_idx]}} & bank_arprot[read_bank_idx*PROT_WIDTH +: PROT_WIDTH]);
        end
    end
    assign read_long_id   = {read_grant_index, read_select_id};
    assign read_addr_load = read_any & (~read_addr_valid_q | m_axi_arready) & read_tag_free;
    assign bank_arready   = read_grant & {BANKS{read_addr_load}};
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
            read_data_bank_q <= read_return_long_id[ID_WIDTH +: BANK_IDX_WIDTH];
            read_data_id_q   <= read_return_long_id[ID_WIDTH-1:0];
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
        .REQUESTERS (BANKS)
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
        write_select_id    = {ID_WIDTH{1'b0}};
        write_select_addr  = {ADDR_WIDTH{1'b0}};
        write_select_len   = {LEN_WIDTH{1'b0}};
        write_select_size  = {SIZE_WIDTH{1'b0}};
        write_select_burst = {BURST_WIDTH{1'b0}};
        write_select_cache = {CACHE_WIDTH{1'b0}};
        write_select_prot  = {PROT_WIDTH{1'b0}};
        for (write_bank_idx = 0; write_bank_idx < BANKS; write_bank_idx = write_bank_idx + 1) begin
            write_select_id    = write_select_id
                               | ({ID_WIDTH{write_grant[write_bank_idx]}} & bank_awid[write_bank_idx*ID_WIDTH +: ID_WIDTH]);
            write_select_addr  = write_select_addr
                               | ({ADDR_WIDTH{write_grant[write_bank_idx]}} & bank_awaddr[write_bank_idx*ADDR_WIDTH +: ADDR_WIDTH]);
            write_select_len   = write_select_len
                               | ({LEN_WIDTH{write_grant[write_bank_idx]}} & bank_awlen[write_bank_idx*LEN_WIDTH +: LEN_WIDTH]);
            write_select_size  = write_select_size
                               | ({SIZE_WIDTH{write_grant[write_bank_idx]}} & bank_awsize[write_bank_idx*SIZE_WIDTH +: SIZE_WIDTH]);
            write_select_burst = write_select_burst
                               | ({BURST_WIDTH{write_grant[write_bank_idx]}} & bank_awburst[write_bank_idx*BURST_WIDTH +: BURST_WIDTH]);
            write_select_cache = write_select_cache
                               | ({CACHE_WIDTH{write_grant[write_bank_idx]}} & bank_awcache[write_bank_idx*CACHE_WIDTH +: CACHE_WIDTH]);
            write_select_prot  = write_select_prot
                               | ({PROT_WIDTH{write_grant[write_bank_idx]}} & bank_awprot[write_bank_idx*PROT_WIDTH +: PROT_WIDTH]);
        end
    end
    assign write_long_id   = {write_grant_index, write_select_id};
    assign write_addr_load = write_any & (~write_addr_valid_q | m_axi_awready) & ~write_owner_valid_q & write_tag_free;
    assign bank_awready    = write_grant & {BANKS{write_addr_load}};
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
        for (bank_gen = 0; bank_gen < BANKS; bank_gen = bank_gen + 1) begin : g_write_owner
            assign write_owner_onehot[bank_gen] = write_owner_valid_q & (write_owner_q == bank_gen);
        end
    endgenerate
    always @* begin : write_data_select_proc
        write_select_data   = {DATA_WIDTH{1'b0}};
        write_select_strobe = {STROBE_WIDTH{1'b0}};
        write_select_last   = 1'b0;
        for (data_bank_idx = 0; data_bank_idx < BANKS; data_bank_idx = data_bank_idx + 1) begin
            write_select_data   = write_select_data
                                | ({DATA_WIDTH{write_owner_onehot[data_bank_idx]}} & bank_wdata[data_bank_idx*DATA_WIDTH +: DATA_WIDTH]);
            write_select_strobe = write_select_strobe
                                | ({STROBE_WIDTH{write_owner_onehot[data_bank_idx]}}
                                   & bank_wstrb[data_bank_idx*STROBE_WIDTH +: STROBE_WIDTH]);
            write_select_last   = write_select_last | (write_owner_onehot[data_bank_idx] & bank_wlast[data_bank_idx]);
        end
    end
    assign m_axi_wvalid    = |(write_owner_onehot & bank_wvalid);
    assign m_axi_wdata     = write_select_data;
    assign m_axi_wstrb     = write_select_strobe;
    assign m_axi_wlast     = write_select_last;
    assign m_axi_wid       = write_data_id_q;
    assign bank_wready     = write_owner_onehot & {BANKS{m_axi_wready}};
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
            write_resp_bank_q <= write_return_long_id[ID_WIDTH +: BANK_IDX_WIDTH];
            write_resp_id_q   <= write_return_long_id[ID_WIDTH-1:0];
            write_resp_q      <= m_axi_bresp;
        end
    end
    assign bank_bid   = write_resp_id_q;
    assign bank_bresp = write_resp_q;
    generate
        for (bank_gen = 0; bank_gen < BANKS; bank_gen = bank_gen + 1) begin : g_return_valid
            assign bank_rvalid[bank_gen] = read_data_valid_q  & (read_data_bank_q  == bank_gen);
            assign bank_bvalid[bank_gen] = write_resp_valid_q & (write_resp_bank_q == bank_gen);
        end
    endgenerate
    generate
        if (READ_RETAG != 0) begin : g_read_retag
            l2_axi_id_retag #(
                .IN_ID_WIDTH  (LONG_ID_WIDTH),
                .OUT_ID_WIDTH (READ_OUT_ID_WIDTH)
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
        end else if (READ_ID_PAD > 0) begin : g_read_pad
            assign read_tag_free       = 1'b1;
            assign read_free_tag       = {READ_OUT_ID_WIDTH{1'b0}};
            assign read_out_id         = {{READ_ID_PAD{1'b0}}, read_long_id};
            assign read_return_long_id = m_axi_rid[LONG_ID_WIDTH-1:0];
        end else begin : g_read_exact
            assign read_tag_free       = 1'b1;
            assign read_free_tag       = {READ_OUT_ID_WIDTH{1'b0}};
            assign read_out_id         = read_long_id;
            assign read_return_long_id = m_axi_rid[LONG_ID_WIDTH-1:0];
        end
        if (WRITE_RETAG != 0) begin : g_write_retag
            l2_axi_id_retag #(
                .IN_ID_WIDTH  (LONG_ID_WIDTH),
                .OUT_ID_WIDTH (WRITE_OUT_ID_WIDTH)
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
        end else if (WRITE_ID_PAD > 0) begin : g_write_pad
            assign write_tag_free       = 1'b1;
            assign write_free_tag       = {WRITE_OUT_ID_WIDTH{1'b0}};
            assign write_out_id         = {{WRITE_ID_PAD{1'b0}}, write_long_id};
            assign write_return_long_id = m_axi_bid[LONG_ID_WIDTH-1:0];
        end else begin : g_write_exact
            assign write_tag_free       = 1'b1;
            assign write_free_tag       = {WRITE_OUT_ID_WIDTH{1'b0}};
            assign write_out_id         = write_long_id;
            assign write_return_long_id = m_axi_bid[LONG_ID_WIDTH-1:0];
        end
    endgenerate
endmodule
`default_nettype wire
`endif
