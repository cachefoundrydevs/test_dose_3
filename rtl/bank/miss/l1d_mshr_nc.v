`default_nettype none
`include "l1d_defines.vh"
module l1d_mshr_nc #(`L1D_PARAMS) (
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
    `include "l1d_fields.vh"
    localparam QUEUE_DEPTH = (MSHR_NC_ENTRIES < 2) ? 2 : MSHR_NC_ENTRIES;
    localparam QUEUE_STORE_DATA_LSB = 0;
    localparam QUEUE_ADDR_LSB  = QUEUE_STORE_DATA_LSB + WRITE_DATA_WIDTH;
    localparam QUEUE_ROB_IDX_LSB   = QUEUE_ADDR_LSB  + ADDR_WIDTH;
    localparam QUEUE_MASTER_ID_LSB   = QUEUE_ROB_IDX_LSB   + ROB_IDX_WIDTH;
    localparam QUEUE_SIZE_LSB  = QUEUE_MASTER_ID_LSB   + MASTER_ID_WIDTH;
    localparam QUEUE_IS_WRITE_BIT  = QUEUE_SIZE_LSB  + ACCESS_SIZE_WIDTH;
    localparam QUEUE_SEAT_LSB  = QUEUE_IS_WRITE_BIT  + 1;
    localparam QUEUE_PORT_LSB  = QUEUE_SEAT_LSB  + SEAT_IDX_WIDTH;
    localparam QUEUE_ENTRY_WIDTH     = QUEUE_PORT_LSB  + PORT_IDX_WIDTH;
    input  wire                        clk;
    input  wire                        rst;
    input  wire                        allocate_valid;
    input  wire [SEAT_IDX_WIDTH-1:0]           allocate_seat;
    input  wire                        allocate_is_write;
    input  wire [ACCESS_SIZE_WIDTH-1:0]    allocate_access_size;
    input  wire [MASTER_ID_WIDTH-1:0]   allocate_master_id;
    input  wire [ROB_IDX_WIDTH-1:0]         allocate_rob_index;
    input  wire [PORT_IDX_WIDTH-1:0]           allocate_port;
    input  wire [ADDR_WIDTH-1:0]           allocate_addr;
    input  wire [WRITE_DATA_WIDTH-1:0] allocate_store_data;
    output wire                        can_allocate;
    output wire                        axi_read_req_valid;
    input  wire                        axi_read_req_ready;
    output wire [ADDR_WIDTH-1:0]           axi_read_req_addr;
    output wire [2:0]                  axi_read_req_size;
    input  wire                        axi_read_beat_valid;
    input  wire [AXI_DATA_WIDTH-1:0]       axi_read_beat_data;
    input  wire                        axi_read_beat_error;
    output wire                        axi_write_req_valid;
    input  wire                        axi_write_req_ready;
    output wire [ADDR_WIDTH-1:0]           axi_write_req_addr;
    output wire [2:0]                  axi_write_req_size;
    output wire [AXI_DATA_WIDTH-1:0]       axi_write_req_data;
    output wire [AXI_STROBE_WIDTH-1:0]       axi_write_req_strobe;
    input  wire                        axi_write_rsp_valid;
    input  wire                        axi_write_rsp_error;
    output wire                        response_valid;
    output wire [RSP_WIDTH-1:0]           response_packet;
    output wire [SEAT_IDX_WIDTH-1:0]           response_seat;
    input  wire                        response_taken;
    output wire                        queue_empty;
    output wire                        entry_freed_pulse;
    wire [QUEUE_ENTRY_WIDTH-1:0] fifo_head;
    wire           fifo_empty, fifo_full;
    wire           fifo_pop;
    wire [$clog2(QUEUE_DEPTH + 1)-1:0] request_fifo_free_slots_next_unused;
    l1d_fifo #(.WIDTH(QUEUE_ENTRY_WIDTH), .DEPTH(QUEUE_DEPTH)) u_request_fifo (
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
    assign can_allocate = (MSHR_NC_ENTRIES < 2) ? (used_places_cnt == 2'd0) : !fifo_full;
    localparam STORE_WORD_BYTES = WRITE_DATA_WIDTH / 8;
    reg  [QUEUE_ENTRY_WIDTH-1:0]              head_q;
    reg  [AXI_STROBE_WIDTH-1:0]       lane_onehot_q;
    reg  [STORE_WORD_BYTES-1:0]           size_byte_mask_q;
    wire [AXI_BYTE_OFFSET_WIDTH-1:0]        fifo_head_lane = fifo_head[QUEUE_ADDR_LSB +: AXI_BYTE_OFFSET_WIDTH];
    wire [ACCESS_SIZE_WIDTH-1:0]    fifo_head_size = fifo_head[QUEUE_SIZE_LSB +: ACCESS_SIZE_WIDTH];
    integer head_byte_idx;
    always @(posedge clk) begin
        head_q <= fifo_head;
        for (head_byte_idx = 0; head_byte_idx < AXI_STROBE_WIDTH; head_byte_idx = head_byte_idx + 1)
            lane_onehot_q[head_byte_idx] <= (fifo_head_lane == head_byte_idx[AXI_BYTE_OFFSET_WIDTH-1:0]);
        for (head_byte_idx = 0; head_byte_idx < STORE_WORD_BYTES; head_byte_idx = head_byte_idx + 1)
            size_byte_mask_q[head_byte_idx] <= (head_byte_idx < (1 << fifo_head_size));
    end
    wire [ADDR_WIDTH-1:0]           head_addr  = head_q[QUEUE_ADDR_LSB +: ADDR_WIDTH];
    wire [WRITE_DATA_WIDTH-1:0] head_store_data = head_q[QUEUE_STORE_DATA_LSB +: WRITE_DATA_WIDTH];
    wire [ACCESS_SIZE_WIDTH-1:0]    head_access_size  = head_q[QUEUE_SIZE_LSB +: ACCESS_SIZE_WIDTH];
    wire                        head_is_write = head_q[QUEUE_IS_WRITE_BIT];
    localparam [1:0] HEAD_IDLE  = 2'd0;
    localparam [1:0] HEAD_ISSUE = 2'd1;
    localparam [1:0] HEAD_WAIT  = 2'd2;
    localparam [1:0] HEAD_RESPOND  = 2'd3;
    reg [1:0]            head_state;
    reg [AXI_DATA_WIDTH-1:0] read_beat;
    reg                  head_error;
    always @(posedge clk) begin
        if (rst) begin
            head_state     <= HEAD_IDLE;
            head_error   <= 1'b0;
            used_places_cnt <= 2'd0;
        end else begin
            case ({allocate_valid, fifo_pop})
                2'b10:   used_places_cnt <= used_places_cnt + 1'b1;
                2'b01:   used_places_cnt <= used_places_cnt - 1'b1;
                default: used_places_cnt <= used_places_cnt;
            endcase
            case (head_state)
                HEAD_IDLE:  if (!fifo_empty) head_state <= HEAD_ISSUE;
                HEAD_ISSUE: if ((head_is_write == OPERATION_READ) ? axi_read_req_ready : axi_write_req_ready) head_state <= HEAD_WAIT;
                HEAD_WAIT: begin
                    if (head_is_write == OPERATION_READ && axi_read_beat_valid) begin
                        read_beat <= axi_read_beat_data;
                        head_error  <= axi_read_beat_error;
                        head_state    <= HEAD_RESPOND;
                    end else if (head_is_write == OPERATION_WRITE && axi_write_rsp_valid) begin
                        head_error  <= axi_write_rsp_error;
                        head_state    <= HEAD_RESPOND;
                    end
                end
                HEAD_RESPOND:  if (response_taken) head_state <= HEAD_IDLE;
                default: head_state <= HEAD_IDLE;
            endcase
        end
    end
    assign fifo_pop = (head_state == HEAD_RESPOND) && response_taken;
    assign entry_freed_pulse = fifo_pop;
    assign queue_empty = fifo_empty;
    integer beat_byte_idx, store_byte_idx;
    reg [AXI_STROBE_WIDTH-1:0] write_strobe;
    reg [AXI_DATA_WIDTH-1:0] write_beat_data;
    always @* begin
        for (beat_byte_idx = 0; beat_byte_idx < AXI_STROBE_WIDTH; beat_byte_idx = beat_byte_idx + 1) begin
            write_strobe[beat_byte_idx]          = 1'b0;
            write_beat_data[beat_byte_idx*8 +: 8] = 8'h00;
            for (store_byte_idx = 0; store_byte_idx < STORE_WORD_BYTES; store_byte_idx = store_byte_idx + 1)
                if (beat_byte_idx - store_byte_idx >= 0) begin
                    write_strobe[beat_byte_idx]            = write_strobe[beat_byte_idx] | (lane_onehot_q[beat_byte_idx-store_byte_idx] & size_byte_mask_q[store_byte_idx]);
                    write_beat_data[beat_byte_idx*8 +: 8] = write_beat_data[beat_byte_idx*8 +: 8] | ({8{lane_onehot_q[beat_byte_idx-store_byte_idx]}} & head_store_data[store_byte_idx*8 +: 8]);
                end
        end
    end
    assign axi_read_req_valid = (head_state == HEAD_ISSUE) && (head_is_write == OPERATION_READ);
    wire [2:0] head_axi_size = {1'b0, head_access_size};
    assign axi_read_req_addr  = head_addr;
    assign axi_read_req_size  = head_axi_size;
    assign axi_write_req_valid = (head_state == HEAD_ISSUE) && (head_is_write == OPERATION_WRITE);
    assign axi_write_req_addr  = head_addr;
    assign axi_write_req_size  = head_axi_size;
    assign axi_write_req_data  = write_beat_data;
    assign axi_write_req_strobe  = write_strobe;
    reg [WRITE_DATA_WIDTH-1:0] load_data;
    integer load_byte_idx, lane_idx;
    always @* begin
        for (load_byte_idx = 0; load_byte_idx < STORE_WORD_BYTES; load_byte_idx = load_byte_idx + 1) begin
            load_data[load_byte_idx*8 +: 8] = 8'h00;
            for (lane_idx = 0; lane_idx < AXI_STROBE_WIDTH; lane_idx = lane_idx + 1)
                if (lane_idx + load_byte_idx < AXI_STROBE_WIDTH)
                    load_data[load_byte_idx*8 +: 8] = load_data[load_byte_idx*8 +: 8] | ({8{size_byte_mask_q[load_byte_idx] & lane_onehot_q[lane_idx]}} & read_beat[(lane_idx+load_byte_idx)*8 +: 8]);
        end
    end
    assign response_valid = (head_state == HEAD_RESPOND);
    assign response_seat  = head_q[QUEUE_SEAT_LSB +: SEAT_IDX_WIDTH];
    assign response_packet   = {head_q[QUEUE_PORT_LSB +: PORT_IDX_WIDTH], head_is_write, head_access_size, head_q[QUEUE_MASTER_ID_LSB +: MASTER_ID_WIDTH], head_q[QUEUE_ROB_IDX_LSB +: ROB_IDX_WIDTH],
                         (head_is_write == OPERATION_WRITE) ? {WRITE_DATA_WIDTH{1'b0}} : load_data};
endmodule
`default_nettype wire
