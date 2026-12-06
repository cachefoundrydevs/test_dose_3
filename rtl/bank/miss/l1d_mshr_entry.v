`define L1D_CHECK_M11
`default_nettype none
`include "l1d_defines.vh"
module l1d_mshr_entry #(`L1D_PARAMS,
    parameter ENTRY_ID = 0
) (
    clk, rst,
    allocate_valid, allocate_line_addr, allocate_is_swap, allocate_swap_line_data, allocate_swap_dirty, allocate_swap_shared, allocate_swap_vc_slot,
    allocate_unique_read, allocate_seat, allocate_is_write, allocate_no_response, allocate_is_prefetch, allocate_access_size, allocate_master_id, allocate_rob_index, allocate_port, allocate_byte_offset, allocate_store_data,
    axi_read_addr_accepted, axi_read_beat_valid, axi_read_beat_data, axi_read_beat_last, axi_read_beat_error, axi_read_beat_shared, axi_read_beat_dirty,
    response_taken, refill_token_granted, refill_token_held_by_s1, install_done_by_s2,
    entry_busy, entry_line_addr, axi_read_addr_request, axi_read_is_unique, response_request, response_packet, response_seat, refill_token_request,
    axi_read_addr_request_control, response_request_control, refill_token_request_control,
    line_buffer_data, install_state, line_buffer_has_data, entry_is_swap, entry_swap_vc_slot, entry_freed_pulse, entry_is_prefetch,
    entry_busy_prefetch
);
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"
    input  wire                        clk;
    input  wire                        rst;
    input  wire                        allocate_valid;
    input  wire [LINE_ADDR_WIDTH-1:0]      allocate_line_addr;
    input  wire                        allocate_is_swap;
    input  wire [LINE_WIDTH-1:0]           allocate_swap_line_data;
    input  wire                        allocate_swap_dirty;
    input  wire                        allocate_swap_shared;
    input  wire [VC_ID_WIDTH-1:0]          allocate_swap_vc_slot;
    input  wire                        allocate_unique_read;
    input  wire [SEAT_IDX_WIDTH-1:0]           allocate_seat;
    input  wire                        allocate_is_write;
    input  wire                        allocate_no_response;
    input  wire                        allocate_is_prefetch;
    input  wire [ACCESS_SIZE_WIDTH-1:0]    allocate_access_size;
    input  wire [MASTER_ID_WIDTH-1:0]   allocate_master_id;
    input  wire [ROB_IDX_WIDTH-1:0]         allocate_rob_index;
    input  wire [PORT_IDX_WIDTH-1:0]           allocate_port;
    input  wire [OFFSET_WIDTH-1:0]         allocate_byte_offset;
    input  wire [WRITE_DATA_WIDTH-1:0] allocate_store_data;
    input  wire                        axi_read_addr_accepted;
    input  wire                        axi_read_beat_valid;
    input  wire [AXI_DATA_WIDTH-1:0]       axi_read_beat_data;
    input  wire                        axi_read_beat_last;
    input  wire                        axi_read_beat_error;
    input  wire                        axi_read_beat_shared;
    input  wire                        axi_read_beat_dirty;
    input  wire                        response_taken;
    input  wire                        refill_token_granted;
    input  wire                        refill_token_held_by_s1;
    input  wire                        install_done_by_s2;
    output wire                        entry_busy;
    output wire [LINE_ADDR_WIDTH-1:0]      entry_line_addr;
    output wire                        axi_read_addr_request;
    output wire                        axi_read_is_unique;
    output wire                        response_request;
    output wire [RSP_WIDTH-1:0]           response_packet;
    output wire [SEAT_IDX_WIDTH-1:0]           response_seat;
    output wire                        refill_token_request;
    output wire                        axi_read_addr_request_control;
    output wire                        response_request_control;
    output wire                        refill_token_request_control;
    output wire [LINE_WIDTH-1:0]           line_buffer_data;
    output wire [1:0]                  install_state;
    output wire                        line_buffer_has_data;
    output wire                        entry_is_swap;
    output wire [VC_ID_WIDTH-1:0]          entry_swap_vc_slot;
    output wire                        entry_freed_pulse;
    output wire                        entry_is_prefetch;
    output wire                        entry_busy_prefetch;
    localparam [2:0] ENTRY_IDLE    = 3'd0;
    localparam [2:0] ENTRY_SEND_READ_ADDR      = 3'd1;
    localparam [2:0] ENTRY_COLLECT_BEATS    = 3'd2;
    localparam [2:0] ENTRY_MERGE_STORE   = 3'd3;
    localparam [2:0] ENTRY_RESPOND    = 3'd4;
    localparam [2:0] ENTRY_WAIT_TOKEN   = 3'd5;
    localparam [2:0] ENTRY_INSTALL = 3'd6;
    reg [2:0]                  entry_state;
    reg [LINE_ADDR_WIDTH-1:0]      line_addr_q;
    reg [LINE_WIDTH-1:0]           line_buffer_q;
    reg                        install_dirty_q;
    reg                        install_shared_q;
    reg                        unique_read_q;
    reg                        is_swap_q;
    reg                        no_response_q;
    reg                        is_prefetch_q;
    wire                       skip_response;
    reg [VC_ID_WIDTH-1:0]          swap_vc_slot_q;
    reg                        read_error_q;
    reg [BEAT_IDX_WIDTH-1:0]           beat_cnt_q;
    reg                        busy_q;
    reg                        in_send_addr_q;
    reg                        in_collect_q;
    reg                        in_merge_q;
    reg                        in_respond_q;
    reg                        in_wait_token_q;
    reg                        in_install_q;
    reg                        in_send_addr_arb_q;
    reg                        in_respond_arb_q;
    reg                        in_wait_token_arb_q;
    reg                        in_send_addr_control_q, in_respond_control_q, in_wait_token_control_q;
    reg [AXI_BEATS-1:0]        beat_onehot_q;
    reg [SEAT_IDX_WIDTH-1:0]           primary_seat;
    reg                        primary_is_write;
    reg [ACCESS_SIZE_WIDTH-1:0]    primary_access_size;
    reg [MASTER_ID_WIDTH-1:0]   primary_master_id;
    reg [ROB_IDX_WIDTH-1:0]         primary_rob_idx;
    reg [PORT_IDX_WIDTH-1:0]           primary_port;
    reg [OFFSET_WIDTH-1:0]         primary_byte_offset;
    reg [WRITE_DATA_WIDTH-1:0] primary_store_data;
    localparam STORE_WORD_BYTES = WRITE_DATA_WIDTH / 8;
    localparam BEAT_BYTES = AXI_DATA_WIDTH / 8;
    localparam BEAT_OFFSET_WIDTH = $clog2(BEAT_BYTES);
    localparam BEATS_PER_LINE = LINE_BYTES / BEAT_BYTES;
    reg  [BEATS_PER_LINE-1:0]       offset_beat_onehot_q;
    reg  [BEAT_BYTES-1:0] offset_byte_onehot_q;
    reg  [LINE_BYTES-1:0] offset_onehot_q;
    reg  [STORE_WORD_BYTES-1:0]     size_byte_mask_q;
    reg  [LINE_BYTES-1:0] store_byte_mask_q;
    reg  [LINE_WIDTH-1:0]     store_line_data_q;
    reg  [LINE_BYTES-1:0] store_byte_mask_next;
    reg  [LINE_WIDTH-1:0]     store_line_data_next;
    integer offset_idx, store_byte_idx, line_byte_idx;
    always @(posedge clk) begin
        for (offset_idx = 0; offset_idx < BEATS_PER_LINE; offset_idx = offset_idx + 1)
            offset_beat_onehot_q[offset_idx] <= (primary_byte_offset[OFFSET_WIDTH-1:BEAT_OFFSET_WIDTH] == offset_idx[OFFSET_WIDTH-BEAT_OFFSET_WIDTH-1:0]);
        for (offset_idx = 0; offset_idx < BEAT_BYTES; offset_idx = offset_idx + 1)
            offset_byte_onehot_q[offset_idx] <= (primary_byte_offset[BEAT_OFFSET_WIDTH-1:0] == offset_idx[BEAT_OFFSET_WIDTH-1:0]);
        for (offset_idx = 0; offset_idx < LINE_BYTES; offset_idx = offset_idx + 1)
            offset_onehot_q[offset_idx] <= offset_beat_onehot_q[offset_idx / BEAT_BYTES] & offset_byte_onehot_q[offset_idx % BEAT_BYTES];
        for (store_byte_idx = 0; store_byte_idx < STORE_WORD_BYTES; store_byte_idx = store_byte_idx + 1)
            size_byte_mask_q[store_byte_idx] <= (store_byte_idx < (1 << primary_access_size));
    end
    always @* begin
        for (line_byte_idx = 0; line_byte_idx < LINE_BYTES; line_byte_idx = line_byte_idx + 1) begin
            store_byte_mask_next[line_byte_idx]        = 1'b0;
            store_line_data_next[line_byte_idx*8 +: 8] = 8'h00;
            for (store_byte_idx = 0; store_byte_idx < STORE_WORD_BYTES; store_byte_idx = store_byte_idx + 1)
                if (line_byte_idx - store_byte_idx >= 0) begin
                    store_byte_mask_next[line_byte_idx]        = store_byte_mask_next[line_byte_idx] | (offset_onehot_q[line_byte_idx-store_byte_idx] & size_byte_mask_q[store_byte_idx]);
                    store_line_data_next[line_byte_idx*8 +: 8] = store_line_data_next[line_byte_idx*8 +: 8] | ({8{offset_onehot_q[line_byte_idx-store_byte_idx]}} & primary_store_data[store_byte_idx*8 +: 8]);
                end
        end
    end
    always @(posedge clk) begin
        store_byte_mask_q <= store_byte_mask_next;
        store_line_data_q <= store_line_data_next;
    end
    reg [WRITE_DATA_WIDTH-1:0] rsp_load_data_q;
    reg [AXI_DATA_WIDTH-1:0] load_beat_q;
    reg [LINE_WIDTH-1:0] merged_line;
    integer merge_byte_idx;
    always @* begin
        for (merge_byte_idx = 0; merge_byte_idx < LINE_BYTES; merge_byte_idx = merge_byte_idx + 1)
            merged_line[merge_byte_idx*8 +: 8] = store_byte_mask_q[merge_byte_idx] ? store_line_data_q[merge_byte_idx*8 +: 8] : line_buffer_q[merge_byte_idx*8 +: 8];
    end
    reg [WRITE_DATA_WIDTH-1:0] load_data;
    integer load_byte_idx, beat_byte_idx;
    always @* begin
        for (load_byte_idx = 0; load_byte_idx < STORE_WORD_BYTES; load_byte_idx = load_byte_idx + 1) begin
            load_data[load_byte_idx*8 +: 8] = 8'h00;
            for (beat_byte_idx = 0; beat_byte_idx < BEAT_BYTES; beat_byte_idx = beat_byte_idx + 1)
                if (beat_byte_idx + load_byte_idx < BEAT_BYTES)
                    load_data[load_byte_idx*8 +: 8] = load_data[load_byte_idx*8 +: 8] | ({8{size_byte_mask_q[load_byte_idx] & offset_byte_onehot_q[beat_byte_idx]}} & load_beat_q[(beat_byte_idx+load_byte_idx)*8 +: 8]);
        end
    end
    always @(posedge clk) begin
        if (rst) begin
            entry_state   <= ENTRY_IDLE;
            install_dirty_q  <= 1'b0;
            install_shared_q <= 1'b0;
            unique_read_q <= 1'b0;
            is_swap_q   <= 1'b0;
            no_response_q     <= 1'b0;
            is_prefetch_q     <= 1'b0;
            read_error_q    <= 1'b0;
            beat_cnt_q     <= {BEAT_IDX_WIDTH{1'b0}};
        end else begin
            case (entry_state)
                ENTRY_IDLE: begin
                  primary_byte_offset   <= allocate_byte_offset;
                  primary_store_data <= allocate_store_data;
                  swap_vc_slot_q  <= allocate_swap_vc_slot;
                  if (ENTRY_ID != 0) begin
                      line_addr_q          <= allocate_line_addr;
                      primary_seat         <= allocate_seat;
                      primary_is_write     <= allocate_is_write;
                      primary_access_size  <= allocate_access_size;
                      primary_master_id    <= allocate_master_id;
                      primary_rob_idx      <= allocate_rob_index;
                      primary_port         <= allocate_port;
                  end
                  if (allocate_valid) begin
                    if (ENTRY_ID == 0) begin
                        line_addr_q          <= allocate_line_addr;
                        primary_seat         <= allocate_seat;
                        primary_is_write     <= allocate_is_write;
                        primary_access_size  <= allocate_access_size;
                        primary_master_id    <= allocate_master_id;
                        primary_rob_idx      <= allocate_rob_index;
                        primary_port         <= allocate_port;
                    end
                    is_swap_q  <= allocate_is_swap;
                    unique_read_q <= allocate_unique_read && !allocate_is_swap;
                    read_error_q   <= 1'b0;
                    beat_cnt_q    <= {BEAT_IDX_WIDTH{1'b0}};
                    no_response_q    <= allocate_no_response;
                    is_prefetch_q    <= allocate_is_prefetch;
                    if (allocate_is_swap) begin
                        install_dirty_q  <= allocate_swap_dirty;
                        install_shared_q <= allocate_swap_shared;
                        entry_state    <= ENTRY_WAIT_TOKEN;
                    end else begin
                        install_dirty_q  <= 1'b0;
                        install_shared_q <= 1'b0;
                        entry_state    <= ENTRY_SEND_READ_ADDR;
                    end
                  end
                end
                ENTRY_SEND_READ_ADDR: if (axi_read_addr_accepted) entry_state <= ENTRY_COLLECT_BEATS;
                ENTRY_COLLECT_BEATS: if (axi_read_beat_valid) begin
                    beat_cnt_q  <= beat_cnt_q + 1'b1;
                    read_error_q <= read_error_q | axi_read_beat_error;
                    install_shared_q <= install_shared_q | (axi_read_beat_shared && !unique_read_q);
                    install_dirty_q  <= install_dirty_q | axi_read_beat_dirty;
                    if (axi_read_beat_last) entry_state <= ENTRY_MERGE_STORE;
                end
                ENTRY_MERGE_STORE: begin
                    if (primary_is_write == OPERATION_WRITE) begin
                        install_dirty_q <= 1'b1;
                    end
                    rsp_load_data_q  <= (primary_is_write == OPERATION_WRITE) ? {WRITE_DATA_WIDTH{1'b0}} : load_data;
                    entry_state <= skip_response ? ENTRY_WAIT_TOKEN : ENTRY_RESPOND;
                end
                ENTRY_RESPOND: if (response_taken) entry_state <= read_error_q ? ENTRY_IDLE : ENTRY_WAIT_TOKEN;
                ENTRY_WAIT_TOKEN: if (refill_token_granted) entry_state <= ENTRY_INSTALL;
                ENTRY_INSTALL: begin
                    if (refill_token_held_by_s1)       entry_state <= ENTRY_WAIT_TOKEN;
                    else if (install_done_by_s2) entry_state <= ENTRY_IDLE;
                end
                default: entry_state <= ENTRY_IDLE;
            endcase
        end
    end
    always @(posedge clk) begin
        if (rst) busy_q <= 1'b0;
        else     busy_q <= busy_q ? !entry_freed_pulse : allocate_valid;
    end
    assign entry_busy      = busy_q;
    reg  busy_prefetch_q;
    wire is_prefetch_next;
    wire busy_next;
    assign is_prefetch_next = ((entry_state == ENTRY_IDLE) && allocate_valid) ? allocate_is_prefetch : is_prefetch_q;
    assign busy_next        = busy_q ? !entry_freed_pulse : allocate_valid;
    always @(posedge clk) begin : busy_prefetch_proc
        if (rst) busy_prefetch_q <= 1'b0;
        else     busy_prefetch_q <= busy_next && is_prefetch_next;
    end
    assign entry_busy_prefetch = busy_prefetch_q;
    assign entry_line_addr      = line_addr_q;
    wire last_beat = in_collect_q && axi_read_beat_valid && axi_read_beat_last;
    wire in_send_addr_next = (!busy_q && allocate_valid && !allocate_is_swap) || (in_send_addr_q && !axi_read_addr_accepted);
    assign skip_response = no_response_q && !read_error_q;
    wire in_respond_next = (in_merge_q && !skip_response) || (in_respond_q && !response_taken);
    wire wait_token_enter = (!busy_q && allocate_valid && allocate_is_swap) || (in_merge_q && skip_response) ||
                     (in_install_q && refill_token_held_by_s1);
    wire in_wait_token_next = in_wait_token_q ? !refill_token_granted :
                (in_respond_q ? (response_taken && !read_error_q) : wait_token_enter);
    always @(posedge clk) begin
        if (rst) begin
            in_send_addr_q <= 1'b0;  in_respond_q <= 1'b0;  in_wait_token_q <= 1'b0;  in_collect_q <= 1'b0;  in_merge_q <= 1'b0;  in_install_q <= 1'b0;
        end else begin
            in_send_addr_q   <= in_send_addr_next;
            in_respond_q   <= in_respond_next;
            in_wait_token_q   <= in_wait_token_next;
            in_collect_q  <= (in_send_addr_q && axi_read_addr_accepted) || (in_collect_q && !last_beat);
            in_merge_q  <= last_beat;
            in_install_q <= (in_wait_token_q && refill_token_granted) || (in_install_q && !refill_token_held_by_s1 && !install_done_by_s2);
        end
    end
    always @(posedge clk) begin
        if (rst) begin
            in_send_addr_arb_q <= 1'b0;  in_respond_arb_q <= 1'b0;  in_wait_token_arb_q <= 1'b0;
        end else begin
            in_send_addr_arb_q <= in_send_addr_next;
            in_respond_arb_q <= in_respond_next;
            in_wait_token_arb_q <= in_wait_token_next;
        end
    end
    always @(posedge clk) begin
        if (rst) begin
            in_send_addr_control_q <= 1'b0;  in_respond_control_q <= 1'b0;  in_wait_token_control_q <= 1'b0;
        end else begin
            in_send_addr_control_q <= in_send_addr_next;
            in_respond_control_q <= in_respond_next;
            in_wait_token_control_q <= in_wait_token_next;
        end
    end
    always @(posedge clk) begin
        if (rst)                              beat_onehot_q <= {{(AXI_BEATS-1){1'b0}}, 1'b1};
        else if (!busy_q && allocate_valid)   beat_onehot_q <= {{(AXI_BEATS-1){1'b0}}, 1'b1};
        else if (in_collect_q && axi_read_beat_valid) beat_onehot_q <= (beat_onehot_q << 1) | (beat_onehot_q >> (AXI_BEATS - 1));
    end
    reg buffer_idle_q;
    reg merge_store_q;
    always @(posedge clk) begin : buffer_select_proc
        if (rst) begin
            buffer_idle_q <= 1'b1;
            merge_store_q <= 1'b0;
        end else begin
            buffer_idle_q <= !busy_next;
            merge_store_q <= last_beat && (primary_is_write == OPERATION_WRITE);
        end
    end
    integer buffer_beat_idx;
    always @(posedge clk) begin
        if (buffer_idle_q) begin
            line_buffer_q <= allocate_swap_line_data;
        end else if (in_collect_q && axi_read_beat_valid) begin
            for (buffer_beat_idx = 0; buffer_beat_idx < AXI_BEATS; buffer_beat_idx = buffer_beat_idx + 1)
                if (beat_onehot_q[buffer_beat_idx]) line_buffer_q[buffer_beat_idx*AXI_DATA_WIDTH +: AXI_DATA_WIDTH] <= axi_read_beat_data;
        end else if (merge_store_q) begin
            line_buffer_q <= merged_line;
        end
    end
    always @(posedge clk) begin
        if (in_collect_q && axi_read_beat_valid && (|(beat_onehot_q & offset_beat_onehot_q)))
            load_beat_q <= axi_read_beat_data;
    end
    assign axi_read_addr_request    = in_send_addr_arb_q;
    assign axi_read_is_unique   = unique_read_q;
    assign response_request  = in_respond_arb_q;
    assign refill_token_request   = in_wait_token_arb_q;
    assign axi_read_addr_request_control = in_send_addr_control_q;
    assign response_request_control      = in_respond_control_q;
    assign refill_token_request_control  = in_wait_token_control_q;
    assign line_buffer_data      = line_buffer_q;
    assign install_state = install_dirty_q  ? STATE_MODIFIED :
                        unique_read_q ? STATE_EXCLUSIVE :
                        install_shared_q ? STATE_SHARED : STATE_EXCLUSIVE;
    assign line_buffer_has_data  = in_merge_q || in_respond_q || in_wait_token_q || in_install_q;
    assign entry_is_swap      = is_swap_q;
    assign entry_swap_vc_slot = swap_vc_slot_q;
    assign entry_is_prefetch  = is_prefetch_q;
    assign response_seat = primary_seat;
    assign entry_freed_pulse     = (in_respond_q && response_taken && read_error_q) ||
                       (in_install_q && install_done_by_s2);
    assign response_packet = {primary_port, primary_is_write, primary_access_size, primary_master_id, primary_rob_idx, rsp_load_data_q};
endmodule
`default_nettype wire
