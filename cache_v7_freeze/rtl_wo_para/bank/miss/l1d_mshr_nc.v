`default_nettype none
`include "l1d_defines.vh"
module l1d_mshr_nc  (
    clk, rst,
    allocate_valid, allocate_seat, allocate_is_write, allocate_access_size, allocate_master_id, allocate_rob_index, allocate_port, allocate_addr, allocate_store_data, can_allocate,
    axi_read_req_valid, axi_read_req_ready, axi_read_req_addr, axi_read_req_size,
    axi_read_beat_valid, axi_read_beat_data, axi_read_beat_error,
    axi_write_req_valid, axi_write_req_ready, axi_write_req_addr, axi_write_req_size, axi_write_req_data, axi_write_req_strobe,
    axi_write_rsp_valid, axi_write_rsp_error,
    response_valid, response_packet, response_seat, response_taken,
    queue_empty, entry_freed_pulse
);
    `include "l1d_encodings.vh"
    input  wire                        clk;
    input  wire                        rst;
    input  wire                        allocate_valid;
    input  wire [2:0]           allocate_seat;
    input  wire                        allocate_is_write;
    input  wire [1:0]    allocate_access_size;
    input  wire [1:0]   allocate_master_id;
    input  wire [2:0]         allocate_rob_index;
    input  wire [1:0]           allocate_port;
    input  wire [63:0]           allocate_addr;
    input  wire [63:0] allocate_store_data;
    output wire                        can_allocate;
    output wire                        axi_read_req_valid;
    input  wire                        axi_read_req_ready;
    output wire [63:0]           axi_read_req_addr;
    output wire [2:0]                  axi_read_req_size;
    input  wire                        axi_read_beat_valid;
    input  wire [127:0]       axi_read_beat_data;
    input  wire                        axi_read_beat_error;
    output wire                        axi_write_req_valid;
    input  wire                        axi_write_req_ready;
    output wire [63:0]           axi_write_req_addr;
    output wire [2:0]                  axi_write_req_size;
    output wire [127:0]       axi_write_req_data;
    output wire [15:0]       axi_write_req_strobe;
    input  wire                        axi_write_rsp_valid;
    input  wire                        axi_write_rsp_error;
    output wire                        response_valid;
    output wire [73:0]           response_packet;
    output wire [2:0]           response_seat;
    input  wire                        response_taken;
    output wire                        queue_empty;
    output wire                        entry_freed_pulse;
    wire [140:0] fifo_head;
    wire           fifo_empty, fifo_full;
    wire           fifo_pop;
    wire [1:0] request_fifo_free_slots_next_unused;
    l1d_fifo #(.WIDTH(141), .DEPTH(2)) u_request_fifo (
        .clk        (clk),
        .rst        (rst),
        .push       (allocate_valid),
        .data_write (allocate_valid),
        .push_data  ({allocate_port, allocate_seat, allocate_is_write, allocate_access_size, allocate_master_id, allocate_rob_index, allocate_addr, allocate_store_data}),
        .pop        (fifo_pop),
        .front_data (fifo_head),
        .empty      (fifo_empty),
        .full       (fifo_full),
        .used_slots (),
        .free_slots (),
        .free_slots_next (request_fifo_free_slots_next_unused)
    );
    reg [1:0] used_places_cnt;
    assign can_allocate = (2 < 2) ? (used_places_cnt == 2'd0) : !fifo_full;
    reg  [140:0]              head_q;
    reg  [15:0]       lane_onehot_q;
    reg  [7:0]           size_byte_mask_q;
    wire [3:0]        fifo_head_lane = fifo_head[64 +: 4];
    wire [1:0]    fifo_head_size = fifo_head[133 +: 2];
    integer head_byte_idx;
    always @(posedge clk) begin
        head_q <= fifo_head;
        for (head_byte_idx = 0; head_byte_idx < 16; head_byte_idx = head_byte_idx + 1)
            lane_onehot_q[head_byte_idx] <= (fifo_head_lane == head_byte_idx[3:0]);
        for (head_byte_idx = 0; head_byte_idx < 8; head_byte_idx = head_byte_idx + 1)
            size_byte_mask_q[head_byte_idx] <= (head_byte_idx < (1 << fifo_head_size));
    end
    wire [63:0]           head_addr  = head_q[64 +: 64];
    wire [63:0] head_store_data = head_q[0 +: 64];
    wire [1:0]    head_access_size  = head_q[133 +: 2];
    wire                        head_is_write = head_q[135];
    reg [1:0]            head_state;
    reg [127:0] read_beat;
    reg                  head_error;
    always @(posedge clk) begin
        if (rst) begin
            head_state     <= 2'd0 ;
            head_error   <= 1'b0;
            used_places_cnt <= 2'd0;
        end else begin
            case ({allocate_valid, fifo_pop})
                2'b10:   used_places_cnt <= used_places_cnt + 1'b1;
                2'b01:   used_places_cnt <= used_places_cnt - 1'b1;
                default: used_places_cnt <= used_places_cnt;
            endcase
            case (head_state)
                2'd0 :  if (!fifo_empty) head_state <= 2'd1 ;
                2'd1 : if ((head_is_write == OPERATION_READ) ? axi_read_req_ready : axi_write_req_ready) head_state <= 2'd2 ;
                2'd2 : begin
                    if (head_is_write == OPERATION_READ && axi_read_beat_valid) begin
                        read_beat <= axi_read_beat_data;
                        head_error  <= axi_read_beat_error;
                        head_state    <= 2'd3 ;
                    end else if (head_is_write == OPERATION_WRITE && axi_write_rsp_valid) begin
                        head_error  <= axi_write_rsp_error;
                        head_state    <= 2'd3 ;
                    end
                end
                2'd3 :  if (response_taken) head_state <= 2'd0 ;
                default: head_state <= 2'd0 ;
            endcase
        end
    end
    assign fifo_pop = (head_state == 2'd3 ) && response_taken;
    assign entry_freed_pulse = fifo_pop;
    assign queue_empty = fifo_empty;
    integer beat_byte_idx, store_byte_idx;
    reg [15:0] write_strobe;
    reg [127:0] write_beat_data;
    always @* begin
        for (beat_byte_idx = 0; beat_byte_idx < 16; beat_byte_idx = beat_byte_idx + 1) begin
            write_strobe[beat_byte_idx]          = 1'b0;
            write_beat_data[beat_byte_idx*8 +: 8] = 8'h00;
            for (store_byte_idx = 0; store_byte_idx < 8; store_byte_idx = store_byte_idx + 1)
                if (beat_byte_idx - store_byte_idx >= 0) begin
                    write_strobe[beat_byte_idx]            = write_strobe[beat_byte_idx] | (lane_onehot_q[beat_byte_idx-store_byte_idx] & size_byte_mask_q[store_byte_idx]);
                    write_beat_data[beat_byte_idx*8 +: 8] = write_beat_data[beat_byte_idx*8 +: 8] | ({8{lane_onehot_q[beat_byte_idx-store_byte_idx]}} & head_store_data[store_byte_idx*8 +: 8]);
                end
        end
    end
    assign axi_read_req_valid = (head_state == 2'd1 ) && (head_is_write == OPERATION_READ);
    wire [2:0] head_axi_size = {1'b0, head_access_size};
    assign axi_read_req_addr  = head_addr;
    assign axi_read_req_size  = head_axi_size;
    assign axi_write_req_valid = (head_state == 2'd1 ) && (head_is_write == OPERATION_WRITE);
    assign axi_write_req_addr  = head_addr;
    assign axi_write_req_size  = head_axi_size;
    assign axi_write_req_data  = write_beat_data;
    assign axi_write_req_strobe  = write_strobe;
    reg [63:0] load_data;
    integer load_byte_idx, lane_idx;
    always @* begin
        for (load_byte_idx = 0; load_byte_idx < 8; load_byte_idx = load_byte_idx + 1) begin
            load_data[load_byte_idx*8 +: 8] = 8'h00;
            for (lane_idx = 0; lane_idx < 16; lane_idx = lane_idx + 1)
                if (lane_idx + load_byte_idx < 16)
                    load_data[load_byte_idx*8 +: 8] = load_data[load_byte_idx*8 +: 8] | ({8{size_byte_mask_q[load_byte_idx] & lane_onehot_q[lane_idx]}} & read_beat[(lane_idx+load_byte_idx)*8 +: 8]);
        end
    end
    assign response_valid = (head_state == 2'd3 );
    assign response_seat  = head_q[136 +: 3];
    assign response_packet   = {head_q[139 +: 2], head_is_write, head_access_size, head_q[131 +: 2], head_q[128 +: 3],
                         (head_is_write == OPERATION_WRITE) ? {64{1'b0}} : load_data};
endmodule
`default_nettype wire
