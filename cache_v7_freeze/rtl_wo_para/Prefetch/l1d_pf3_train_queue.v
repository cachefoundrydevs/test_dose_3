`ifndef L1D_PF3_TRAIN_QUEUE_V
`define L1D_PF3_TRAIN_QUEUE_V
`default_nettype none
module l1d_pf3_train_queue (
    input  wire                        clk,
    input  wire                        rst,
    input  wire                        pf_enable,
    input  wire [2:0]            in_valid,
    input  wire [191:0]   in_pc,
    input  wire [191:0] in_addr,
    input  wire [2:0]            in_store,
    output reg                         out_valid,
    output reg  [63:0]         out_pc,
    output reg  [63:0]       out_addr,
    output reg  [13:0] out_triple_offset,
    output reg                         out_store
);
    reg  [2:0]               capture_valid_q;
    reg  [386:0] capture_record_q;
    reg  [142:0]  place_record_q [0:7];
    reg  [2:0]     rd_ptr_q;
    reg  [2:0]     wr_ptr_q;
    reg  [3:0]     wait_cnt_q;
    reg  [41:0]  lane_triple_offset;
    reg  [428:0]  lane_record;
    reg  [5:0]    lane_rank;
    reg  [1:0]    capture_cnt;
    wire                     queue_busy;
    wire                     bypass_first;
    wire [3:0]     free_places;
    reg  [2:0]         lane_to_queue;
    reg  [8:0] lane_place_idx;
    reg  [1:0]    queued_cnt;
    reg  [7:0]         place_wr_en;
    reg  [1143:0] place_wr_data;
    reg  [142:0]  first_record;
    wire [142:0]  head_record;
    wire [142:0]  next_record;
    wire                     next_valid;
    always @(posedge clk) begin : capture_proc
        integer port_idx;
        if (rst) begin
            capture_valid_q <= {3{1'b0}};
        end
        else begin
            capture_valid_q <= in_valid & {3{pf_enable}};
        end
        for (port_idx = 0; port_idx < 3; port_idx = port_idx + 1) begin
            capture_record_q[port_idx*129 +: 129] <= {
                in_store[port_idx],
                in_pc[port_idx*64 +: 64],
                in_addr[port_idx*64 +: 64]};
        end
    end
    always @* begin : lane_triple_proc
        integer lane_idx;
        reg [11:0] page_offset;
        lane_triple_offset = {42{1'b0}};
        lane_record        = {429{1'b0}};
        for (lane_idx = 0; lane_idx < 3; lane_idx = lane_idx + 1) begin
            page_offset = capture_record_q[lane_idx*129
                                           +: 12];
            lane_triple_offset[lane_idx*14 +: 14] =
                {2'b00, page_offset} + {1'b0, page_offset, 1'b0};
            lane_record[lane_idx*143 +: 143] = {
                lane_triple_offset[lane_idx*14 +: 14],
                capture_record_q[lane_idx*129 +: 129]};
        end
    end
    always @* begin : rank_proc
        integer lane_idx;
        reg [1:0] seen_cnt;
        seen_cnt  = {2{1'b0}};
        lane_rank = {6{1'b0}};
        for (lane_idx = 0; lane_idx < 3; lane_idx = lane_idx + 1) begin
            lane_rank[lane_idx*2 +: 2] = seen_cnt;
            seen_cnt = seen_cnt
                + {{1{1'b0}}, capture_valid_q[lane_idx]};
        end
        capture_cnt = seen_cnt;
    end
    assign queue_busy   = (wait_cnt_q != {4{1'b0}});
    assign bypass_first = ~queue_busy;
    assign free_places  = 4'd8 - wait_cnt_q
                          + {{3{1'b0}}, queue_busy};
    always @* begin : place_proc
        integer lane_idx;
        reg [1:0] rank_one;
        reg [1:0] order_idx;
        reg [3:0]  order_wide;
        lane_to_queue  = {3{1'b0}};
        lane_place_idx = {9{1'b0}};
        queued_cnt     = {2{1'b0}};
        for (lane_idx = 0; lane_idx < 3; lane_idx = lane_idx + 1) begin
            rank_one   = lane_rank[lane_idx*2 +: 2];
            order_idx  = rank_one - {{1{1'b0}}, bypass_first};
            order_wide = {{2{1'b0}}, order_idx};
            if (capture_valid_q[lane_idx]
                && !(bypass_first && (rank_one == {2{1'b0}}))
                && (order_wide < free_places)) begin
                lane_to_queue[lane_idx] = 1'b1;
                lane_place_idx[lane_idx*3 +: 3] =
                    wr_ptr_q + order_wide[2:0];
                queued_cnt = queued_cnt + {{1{1'b0}}, 1'b1};
            end
        end
    end
    always @* begin : place_write_proc
        integer place_idx;
        integer lane_idx;
        place_wr_en   = {8{1'b0}};
        place_wr_data = {1144{1'b0}};
        for (place_idx = 0; place_idx < 8; place_idx = place_idx + 1) begin
            for (lane_idx = 0; lane_idx < 3; lane_idx = lane_idx + 1) begin
                if (lane_to_queue[lane_idx]
                    && (lane_place_idx[lane_idx*3 +: 3]
                        == place_idx[2:0])) begin
                    place_wr_en[place_idx] = 1'b1;
                    place_wr_data[place_idx*143 +: 143] =
                        place_wr_data[place_idx*143 +: 143]
                        | lane_record[lane_idx*143 +: 143];
                end
            end
        end
    end
    always @* begin : first_proc
        integer lane_idx;
        first_record = {143{1'b0}};
        for (lane_idx = 0; lane_idx < 3; lane_idx = lane_idx + 1) begin
            if (capture_valid_q[lane_idx]
                && (lane_rank[lane_idx*2 +: 2]
                    == {2{1'b0}})) begin
                first_record =
                    lane_record[lane_idx*143 +: 143];
            end
        end
    end
    assign head_record = place_record_q[rd_ptr_q];
    assign next_record = queue_busy ? head_record : first_record;
    assign next_valid  = queue_busy | (capture_cnt != {2{1'b0}});
    always @(posedge clk) begin : queue_control_proc
        if (rst || !pf_enable) begin
            rd_ptr_q   <= {3{1'b0}};
            wr_ptr_q   <= {3{1'b0}};
            wait_cnt_q <= {4{1'b0}};
            out_valid  <= 1'b0;
        end
        else begin
            if (queue_busy) begin
                rd_ptr_q <= rd_ptr_q + 3'd1;
            end
            wr_ptr_q   <= wr_ptr_q
                          + {{1{1'b0}}, queued_cnt};
            wait_cnt_q <= wait_cnt_q - {{3{1'b0}}, queue_busy}
                          + {{2{1'b0}}, queued_cnt};
            out_valid  <= next_valid;
        end
    end
    always @(posedge clk) begin : queue_data_proc
        integer place_idx;
        for (place_idx = 0; place_idx < 8; place_idx = place_idx + 1) begin
            if (place_wr_en[place_idx]) begin
                place_record_q[place_idx] <=
                    place_wr_data[place_idx*143 +: 143];
            end
        end
        out_triple_offset <= next_record[129 +: 14];
        out_store         <= next_record[128];
        out_pc            <= next_record[64 +: 64];
        out_addr          <= next_record[63:0];
    end
endmodule
`default_nettype wire
`endif
