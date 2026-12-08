`ifndef L1D_PF3_TRAIN_QUEUE_V
`define L1D_PF3_TRAIN_QUEUE_V
`default_nettype none
module l1d_pf3_train_queue #(
    parameter PORTS      = 3,
    parameter PC_WIDTH   = 64,
    parameter ADDR_WIDTH = 64,
    parameter DEPTH      = 8,
    parameter PAGE_BYTES = 4096
) (
    input  wire                        clk,
    input  wire                        rst,
    input  wire                        pf_enable,
    input  wire [PORTS-1:0]            in_valid,
    input  wire [PORTS*PC_WIDTH-1:0]   in_pc,
    input  wire [PORTS*ADDR_WIDTH-1:0] in_addr,
    input  wire [PORTS-1:0]            in_store,
    output reg                         out_valid,
    output reg  [PC_WIDTH-1:0]         out_pc,
    output reg  [ADDR_WIDTH-1:0]       out_addr,
    output reg  [$clog2(PAGE_BYTES)+1:0] out_triple_offset,
    output reg                         out_store
);
    localparam PAGE_OFFSET_WIDTH = $clog2(PAGE_BYTES);
    localparam TRIPLE_WIDTH  = PAGE_OFFSET_WIDTH + 2;
    localparam CAPTURE_WIDTH = PC_WIDTH + ADDR_WIDTH + 1;
    localparam RECORD_WIDTH  = TRIPLE_WIDTH + CAPTURE_WIDTH;
    localparam PTR_WIDTH     = $clog2(DEPTH);
    localparam CNT_WIDTH     = $clog2(DEPTH + 1);
    localparam RANK_WIDTH    = $clog2(PORTS + 1);
    localparam [CNT_WIDTH-1:0] DEPTH_CNT = DEPTH;
    localparam [PTR_WIDTH-1:0] PTR_ONE   = 1;
    reg  [PORTS-1:0]               capture_valid_q;
    reg  [PORTS*CAPTURE_WIDTH-1:0] capture_record_q;
    reg  [RECORD_WIDTH-1:0]  place_record_q [0:DEPTH-1];
    reg  [PTR_WIDTH-1:0]     rd_ptr_q;
    reg  [PTR_WIDTH-1:0]     wr_ptr_q;
    reg  [CNT_WIDTH-1:0]     wait_cnt_q;
    reg  [PORTS*TRIPLE_WIDTH-1:0]  lane_triple_offset;
    reg  [PORTS*RECORD_WIDTH-1:0]  lane_record;
    reg  [PORTS*RANK_WIDTH-1:0]    lane_rank;
    reg  [RANK_WIDTH-1:0]    capture_cnt;
    wire                     queue_busy;
    wire                     bypass_first;
    wire [CNT_WIDTH-1:0]     free_places;
    reg  [PORTS-1:0]         lane_to_queue;
    reg  [PORTS*PTR_WIDTH-1:0] lane_place_idx;
    reg  [RANK_WIDTH-1:0]    queued_cnt;
    reg  [DEPTH-1:0]         place_wr_en;
    reg  [DEPTH*RECORD_WIDTH-1:0] place_wr_data;
    reg  [RECORD_WIDTH-1:0]  first_record;
    wire [RECORD_WIDTH-1:0]  head_record;
    wire [RECORD_WIDTH-1:0]  next_record;
    wire                     next_valid;
    always @(posedge clk) begin : capture_proc
        integer port_idx;
        if (rst) begin
            capture_valid_q <= {PORTS{1'b0}};
        end
        else begin
            capture_valid_q <= in_valid & {PORTS{pf_enable}};
        end
        for (port_idx = 0; port_idx < PORTS; port_idx = port_idx + 1) begin
            capture_record_q[port_idx*CAPTURE_WIDTH +: CAPTURE_WIDTH] <= {
                in_store[port_idx],
                in_pc[port_idx*PC_WIDTH +: PC_WIDTH],
                in_addr[port_idx*ADDR_WIDTH +: ADDR_WIDTH]};
        end
    end
    always @* begin : lane_triple_proc
        integer lane_idx;
        reg [PAGE_OFFSET_WIDTH-1:0] page_offset;
        lane_triple_offset = {(PORTS*TRIPLE_WIDTH){1'b0}};
        lane_record        = {(PORTS*RECORD_WIDTH){1'b0}};
        for (lane_idx = 0; lane_idx < PORTS; lane_idx = lane_idx + 1) begin
            page_offset = capture_record_q[lane_idx*CAPTURE_WIDTH
                                           +: PAGE_OFFSET_WIDTH];
            lane_triple_offset[lane_idx*TRIPLE_WIDTH +: TRIPLE_WIDTH] =
                {2'b00, page_offset} + {1'b0, page_offset, 1'b0};
            lane_record[lane_idx*RECORD_WIDTH +: RECORD_WIDTH] = {
                lane_triple_offset[lane_idx*TRIPLE_WIDTH +: TRIPLE_WIDTH],
                capture_record_q[lane_idx*CAPTURE_WIDTH +: CAPTURE_WIDTH]};
        end
    end
    always @* begin : rank_proc
        integer lane_idx;
        reg [RANK_WIDTH-1:0] seen_cnt;
        seen_cnt  = {RANK_WIDTH{1'b0}};
        lane_rank = {(PORTS*RANK_WIDTH){1'b0}};
        for (lane_idx = 0; lane_idx < PORTS; lane_idx = lane_idx + 1) begin
            lane_rank[lane_idx*RANK_WIDTH +: RANK_WIDTH] = seen_cnt;
            seen_cnt = seen_cnt
                + {{(RANK_WIDTH-1){1'b0}}, capture_valid_q[lane_idx]};
        end
        capture_cnt = seen_cnt;
    end
    assign queue_busy   = (wait_cnt_q != {CNT_WIDTH{1'b0}});
    assign bypass_first = ~queue_busy;
    assign free_places  = DEPTH_CNT - wait_cnt_q
                          + {{(CNT_WIDTH-1){1'b0}}, queue_busy};
    always @* begin : place_proc
        integer lane_idx;
        reg [RANK_WIDTH-1:0] rank_one;
        reg [RANK_WIDTH-1:0] order_idx;
        reg [CNT_WIDTH-1:0]  order_wide;
        lane_to_queue  = {PORTS{1'b0}};
        lane_place_idx = {(PORTS*PTR_WIDTH){1'b0}};
        queued_cnt     = {RANK_WIDTH{1'b0}};
        for (lane_idx = 0; lane_idx < PORTS; lane_idx = lane_idx + 1) begin
            rank_one   = lane_rank[lane_idx*RANK_WIDTH +: RANK_WIDTH];
            order_idx  = rank_one - {{(RANK_WIDTH-1){1'b0}}, bypass_first};
            order_wide = {{(CNT_WIDTH-RANK_WIDTH){1'b0}}, order_idx};
            if (capture_valid_q[lane_idx]
                && !(bypass_first && (rank_one == {RANK_WIDTH{1'b0}}))
                && (order_wide < free_places)) begin
                lane_to_queue[lane_idx] = 1'b1;
                lane_place_idx[lane_idx*PTR_WIDTH +: PTR_WIDTH] =
                    wr_ptr_q + order_wide[PTR_WIDTH-1:0];
                queued_cnt = queued_cnt + {{(RANK_WIDTH-1){1'b0}}, 1'b1};
            end
        end
    end
    always @* begin : place_write_proc
        integer place_idx;
        integer lane_idx;
        place_wr_en   = {DEPTH{1'b0}};
        place_wr_data = {(DEPTH*RECORD_WIDTH){1'b0}};
        for (place_idx = 0; place_idx < DEPTH; place_idx = place_idx + 1) begin
            for (lane_idx = 0; lane_idx < PORTS; lane_idx = lane_idx + 1) begin
                if (lane_to_queue[lane_idx]
                    && (lane_place_idx[lane_idx*PTR_WIDTH +: PTR_WIDTH]
                        == place_idx[PTR_WIDTH-1:0])) begin
                    place_wr_en[place_idx] = 1'b1;
                    place_wr_data[place_idx*RECORD_WIDTH +: RECORD_WIDTH] =
                        place_wr_data[place_idx*RECORD_WIDTH +: RECORD_WIDTH]
                        | lane_record[lane_idx*RECORD_WIDTH +: RECORD_WIDTH];
                end
            end
        end
    end
    always @* begin : first_proc
        integer lane_idx;
        first_record = {RECORD_WIDTH{1'b0}};
        for (lane_idx = 0; lane_idx < PORTS; lane_idx = lane_idx + 1) begin
            if (capture_valid_q[lane_idx]
                && (lane_rank[lane_idx*RANK_WIDTH +: RANK_WIDTH]
                    == {RANK_WIDTH{1'b0}})) begin
                first_record =
                    lane_record[lane_idx*RECORD_WIDTH +: RECORD_WIDTH];
            end
        end
    end
    assign head_record = place_record_q[rd_ptr_q];
    assign next_record = queue_busy ? head_record : first_record;
    assign next_valid  = queue_busy | (capture_cnt != {RANK_WIDTH{1'b0}});
    always @(posedge clk) begin : queue_control_proc
        if (rst || !pf_enable) begin
            rd_ptr_q   <= {PTR_WIDTH{1'b0}};
            wr_ptr_q   <= {PTR_WIDTH{1'b0}};
            wait_cnt_q <= {CNT_WIDTH{1'b0}};
            out_valid  <= 1'b0;
        end
        else begin
            if (queue_busy) begin
                rd_ptr_q <= rd_ptr_q + PTR_ONE;
            end
            wr_ptr_q   <= wr_ptr_q
                          + {{(PTR_WIDTH-RANK_WIDTH){1'b0}}, queued_cnt};
            wait_cnt_q <= wait_cnt_q - {{(CNT_WIDTH-1){1'b0}}, queue_busy}
                          + {{(CNT_WIDTH-RANK_WIDTH){1'b0}}, queued_cnt};
            out_valid  <= next_valid;
        end
    end
    always @(posedge clk) begin : queue_data_proc
        integer place_idx;
        for (place_idx = 0; place_idx < DEPTH; place_idx = place_idx + 1) begin
            if (place_wr_en[place_idx]) begin
                place_record_q[place_idx] <=
                    place_wr_data[place_idx*RECORD_WIDTH +: RECORD_WIDTH];
            end
        end
        out_triple_offset <= next_record[CAPTURE_WIDTH +: TRIPLE_WIDTH];
        out_store         <= next_record[CAPTURE_WIDTH-1];
        out_pc            <= next_record[ADDR_WIDTH +: PC_WIDTH];
        out_addr          <= next_record[ADDR_WIDTH-1:0];
    end
endmodule
`default_nettype wire
`endif
