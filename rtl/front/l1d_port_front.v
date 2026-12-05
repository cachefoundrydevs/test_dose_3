`ifndef L1D_PORT_FRONT_V
`define L1D_PORT_FRONT_V
`default_nettype none
`include "l1d_defines.vh"
module l1d_port_front #(
    `L1D_PARAMS,
    parameter PORT_QUEUE_DEPTH = `L1D_PORT_QUEUE_DEPTH,
    parameter HAS_LINE_PORT     = 0
) (
    clk, rst,
    port_request_valid_0, port_request_valid_1, port_request_valid_2, port_request_valid_3,
    port_request_packet_0, port_request_packet_1, port_request_packet_2, port_request_packet_3,
    port_request_pc_0, port_request_pc_1, port_request_pc_2, port_request_pc_3,
    port_stop_0, port_stop_1, port_stop_2, port_stop_3,
    port_request_line_3,
    bank_tracker_free_count, bank_vector_slot_available,
    bank_arrival_request_0, bank_arrival_request_1, bank_arrival_request_2, bank_arrival_request_3,
    bank_drain_request, bank_drain_packet, bank_drain_pc, bank_arrival_line_data,
    bank_arrival_allocated_0, bank_arrival_allocated_1, bank_arrival_allocated_2, bank_arrival_allocated_3, bank_drain_allocated
);
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"
    localparam SKID_CNT_WIDTH  = $clog2(PORT_QUEUE_DEPTH + 1);
    localparam STOP_MARGIN = 2;
    localparam SKID_POP_LAST = 1;
    localparam SKID_WIDTH      = REQ_WIDTH + PC_WIDTH;
    localparam BANKS          = NUM_BANKS;
    localparam PORTS          = LSU_PORTS;
    localparam ALLOCATE_MAX          = (TRACKER_ALLOCATE_MAX < PORTS) ? TRACKER_ALLOCATE_MAX : PORTS;
    input  wire                         clk;
    input  wire                         rst;
    input  wire                         port_request_valid_0;
    input  wire                         port_request_valid_1;
    input  wire                         port_request_valid_2;
    input  wire                         port_request_valid_3;
    input  wire [REQ_WIDTH-1:0]             port_request_packet_0;
    input  wire [REQ_WIDTH-1:0]             port_request_packet_1;
    input  wire [REQ_WIDTH-1:0]             port_request_packet_2;
    input  wire [REQ_WIDTH-1:0]             port_request_packet_3;
    input  wire [PC_WIDTH-1:0]              port_request_pc_0;
    input  wire [PC_WIDTH-1:0]              port_request_pc_1;
    input  wire [PC_WIDTH-1:0]              port_request_pc_2;
    input  wire [PC_WIDTH-1:0]              port_request_pc_3;
    output reg                          port_stop_0;
    output reg                          port_stop_1;
    output reg                          port_stop_2;
    output reg                          port_stop_3;
    input  wire [LINE_WIDTH-1:0]            port_request_line_3;
    input  wire [BANKS*TRACKER_FREE_CNT_WIDTH-1:0]      bank_tracker_free_count;
    input  wire [BANKS-1:0]                bank_vector_slot_available;
    output wire [BANKS-1:0]                bank_arrival_request_0;
    output wire [BANKS-1:0]                bank_arrival_request_1;
    output wire [BANKS-1:0]                bank_arrival_request_2;
    output wire [BANKS-1:0]                bank_arrival_request_3;
    output wire [BANKS-1:0]                bank_drain_request;
    output wire [BANKS*REQ_WIDTH-1:0]          bank_drain_packet;
    output wire [BANKS*PC_WIDTH-1:0]           bank_drain_pc;
    output wire [BANKS*LINE_WIDTH-1:0]         bank_arrival_line_data;
    input  wire [BANKS-1:0]                bank_arrival_allocated_0;
    input  wire [BANKS-1:0]                bank_arrival_allocated_1;
    input  wire [BANKS-1:0]                bank_arrival_allocated_2;
    input  wire [BANKS-1:0]                bank_arrival_allocated_3;
    input  wire [BANKS-1:0]                bank_drain_allocated;
    wire [PORTS-1:0]       port_valid;
    wire [PORTS*REQ_WIDTH-1:0] port_packet;
    wire [PORTS*PC_WIDTH-1:0]  port_pc;
    wire [PORTS-1:0]       skid_push;
    wire [PORTS-1:0]       skid_pop;
    wire [PORTS-1:0]       skid_empty;
    wire [PORTS-1:0]       skid_full;
    wire [PORTS*SKID_WIDTH-1:0] skid_head;
    wire [PORTS*SKID_CNT_WIDTH-1:0] skid_used_cnt;
    wire [LINE_WIDTH-1:0]   skid_head_line_3;
    assign port_valid  = {port_request_valid_3, port_request_valid_2, port_request_valid_1, port_request_valid_0};
    assign port_packet = {port_request_packet_3, port_request_packet_2, port_request_packet_1, port_request_packet_0};
    assign port_pc     = {port_request_pc_3, port_request_pc_2, port_request_pc_1, port_request_pc_0};
    genvar skid_port_idx;
    generate
        for (skid_port_idx = 0; skid_port_idx < PORTS; skid_port_idx = skid_port_idx + 1) begin : g_skid
            wire [SKID_WIDTH-1:0] skid_push_data;
            assign skid_push_data = {port_pc[skid_port_idx*PC_WIDTH +: PC_WIDTH], port_packet[skid_port_idx*REQ_WIDTH +: REQ_WIDTH]};
            l1d_fifo #(.WIDTH(SKID_WIDTH), .DEPTH(PORT_QUEUE_DEPTH), .CNT_WIDTH(SKID_CNT_WIDTH), .POP_LAST(SKID_POP_LAST)) u_skid_fifo (
                .clk (clk), .rst (rst), .push (skid_push[skid_port_idx]), .push_data (skid_push_data), .data_write (skid_push[skid_port_idx]), .pop (skid_pop[skid_port_idx]),
                .front_data (skid_head[skid_port_idx*SKID_WIDTH +: SKID_WIDTH]), .empty (skid_empty[skid_port_idx]), .full (skid_full[skid_port_idx]),
                .used_slots (skid_used_cnt[skid_port_idx*SKID_CNT_WIDTH +: SKID_CNT_WIDTH]), .free_slots (), .free_slots_next ()
            );
        end
    endgenerate
    generate
        if (HAS_LINE_PORT != 0) begin : g_skid_line
            l1d_fifo #(.WIDTH(LINE_WIDTH), .DEPTH(PORT_QUEUE_DEPTH), .CNT_WIDTH(SKID_CNT_WIDTH)) u_line_skid_fifo (
                .clk (clk), .rst (rst), .push (skid_push[PORTS-1]), .push_data (port_request_line_3), .data_write (skid_push[PORTS-1]), .pop (skid_pop[PORTS-1]),
                .front_data (skid_head_line_3), .empty (), .full (), .used_slots (), .free_slots (), .free_slots_next ()
            );
        end else begin : g_no_skid_line
            assign skid_head_line_3 = {LINE_WIDTH{1'b0}};
        end
    endgenerate
    wire [PORTS*BANK_WIDTH-1:0] pin_bank;
    wire [PORTS*BANK_WIDTH-1:0] head_bank;
    wire [PORTS-1:0]        pin_line_store;
    wire [PORTS-1:0]        head_line_store;
    genvar bank_of_port_idx;
    generate
        for (bank_of_port_idx = 0; bank_of_port_idx < PORTS; bank_of_port_idx = bank_of_port_idx + 1) begin : g_bank_of
            assign pin_bank[bank_of_port_idx*BANK_WIDTH +: BANK_WIDTH]  = port_packet[bank_of_port_idx*REQ_WIDTH + REQ_ADDR_LSB + BANK_LSB +: BANK_WIDTH];
            assign head_bank[bank_of_port_idx*BANK_WIDTH +: BANK_WIDTH] = skid_head[bank_of_port_idx*SKID_WIDTH + REQ_ADDR_LSB + BANK_LSB +: BANK_WIDTH];
            assign pin_line_store[bank_of_port_idx]  = port_packet[bank_of_port_idx*REQ_WIDTH + REQ_WHOLE_LINE_BIT] & port_packet[bank_of_port_idx*REQ_WIDTH + REQ_IS_WRITE_BIT];
            assign head_line_store[bank_of_port_idx] = skid_head[bank_of_port_idx*SKID_WIDTH + REQ_WHOLE_LINE_BIT] & skid_head[bank_of_port_idx*SKID_WIDTH + REQ_IS_WRITE_BIT];
        end
    endgenerate
    wire [BANKS*PORTS-1:0] pin_for_bank;
    wire [BANKS*PORTS-1:0] arrival_request;
    wire [BANKS*PORTS-1:0] head_port_flat;
    wire [BANKS-1:0]    ring_empty;
    wire [BANKS-1:0]    drain_allocate_predicted;
    wire [BANKS*PORTS-1:0] drain_port_ready;
    wire [BANKS*PORTS-1:0] drain_allocate_port;
    wire [BANKS*PORTS-1:0] bank_free_at_least;
    function integer count_pattern_ones;
        input integer pattern_value;
        integer       pattern_bit_idx;
        begin
            count_pattern_ones = 0;
            for (pattern_bit_idx = 0; pattern_bit_idx < PORTS; pattern_bit_idx = pattern_bit_idx + 1)
                count_pattern_ones = count_pattern_ones + ((pattern_value >> pattern_bit_idx) & 1);
        end
    endfunction
    genvar bank_idx;
    generate
        for (bank_idx = 0; bank_idx < BANKS; bank_idx = bank_idx + 1) begin : g_bank
            wire [TRACKER_FREE_CNT_WIDTH-1:0] tracker_free_cnt;
            wire                 vector_slot_ok;
            wire [PORTS-1:0]        eligible_if_empty;
            wire                 free_nonzero;
            reg  [PORTS:1]          free_at_least;
            wire [PORTS-1:0]        bank_head_port_onehot;
            assign tracker_free_cnt = bank_tracker_free_count[bank_idx*TRACKER_FREE_CNT_WIDTH +: TRACKER_FREE_CNT_WIDTH];
            assign vector_slot_ok     = bank_vector_slot_available[bank_idx];
            assign free_nonzero = (tracker_free_cnt != {TRACKER_FREE_CNT_WIDTH{1'b0}});
            genvar port_idx;
            for (port_idx = 0; port_idx < PORTS; port_idx = port_idx + 1) begin : g_port
                assign pin_for_bank[bank_idx*PORTS + port_idx]    = port_valid[port_idx] && (pin_bank[port_idx*BANK_WIDTH +: BANK_WIDTH] == bank_idx);
                assign arrival_request[bank_idx*PORTS + port_idx] = pin_for_bank[bank_idx*PORTS + port_idx] && ring_empty[bank_idx];
                assign eligible_if_empty[port_idx]      = pin_for_bank[bank_idx*PORTS + port_idx] && (!pin_line_store[port_idx] || vector_slot_ok);
                assign drain_port_ready[bank_idx*PORTS + port_idx] = !skid_empty[port_idx] && (head_bank[port_idx*BANK_WIDTH +: BANK_WIDTH] == bank_idx) && free_nonzero &&
                                                    (!head_line_store[port_idx] || vector_slot_ok);
                assign head_port_flat[bank_idx*PORTS + port_idx]       = bank_head_port_onehot[port_idx];
                assign bank_free_at_least[bank_idx*PORTS + port_idx]   = free_at_least[port_idx + 1];
                assign drain_allocate_port[bank_idx*PORTS + port_idx] = head_port_flat[bank_idx*PORTS + port_idx] && drain_port_ready[bank_idx*PORTS + port_idx];
            end
            reg  [PORTS*PORTS-1:0] join_prefix_if_empty;
            reg  [PORTS*PORTS-1:0] join_prefix_if_busy;
            reg              pins_at_least;
            reg              pins_at_least_min;
            reg              eligible_at_least;
            reg              joins_if_empty;
            integer          join_prefix_len;
            integer          join_min_cnt;
            integer          join_allocate_cnt;
            integer          join_pattern;
            integer room_lower_cnt;
            always @* begin
                for (room_lower_cnt = 1; room_lower_cnt <= PORTS; room_lower_cnt = room_lower_cnt + 1)
                    free_at_least[room_lower_cnt] = (room_lower_cnt < (1 << TRACKER_FREE_CNT_WIDTH))
                                                  && (tracker_free_cnt >= room_lower_cnt[TRACKER_FREE_CNT_WIDTH-1:0]);
                join_prefix_if_empty = {(PORTS*PORTS){1'b0}};
                join_prefix_if_busy  = {(PORTS*PORTS){1'b0}};
                pins_at_least     = 1'b0;
                pins_at_least_min   = 1'b0;
                eligible_at_least = 1'b0;
                joins_if_empty    = 1'b0;
                for (join_prefix_len = 1; join_prefix_len <= PORTS; join_prefix_len = join_prefix_len + 1)
                    for (join_min_cnt = 1; join_min_cnt <= PORTS; join_min_cnt = join_min_cnt + 1)
                        if (join_min_cnt <= join_prefix_len) begin
                            pins_at_least_min = 1'b0;
                            for (join_pattern = 0; join_pattern < (1 << PORTS); join_pattern = join_pattern + 1)
                                if ((join_pattern >> join_prefix_len) == 0 && count_pattern_ones(join_pattern) == join_min_cnt)
                                    pins_at_least_min = pins_at_least_min |
                                        ((pin_for_bank[bank_idx*PORTS +: PORTS] & join_pattern[PORTS-1:0]) == join_pattern[PORTS-1:0]);
                            joins_if_empty = 1'b0;
                            for (join_allocate_cnt = 0; join_allocate_cnt <= join_prefix_len - join_min_cnt; join_allocate_cnt = join_allocate_cnt + 1) begin
                                pins_at_least     = 1'b0;
                                eligible_at_least = 1'b0;
                                for (join_pattern = 0; join_pattern < (1 << PORTS); join_pattern = join_pattern + 1)
                                    if ((join_pattern >> join_prefix_len) == 0) begin
                                        if (count_pattern_ones(join_pattern) == join_min_cnt + join_allocate_cnt)
                                            pins_at_least = pins_at_least |
                                                ((pin_for_bank[bank_idx*PORTS +: PORTS] & join_pattern[PORTS-1:0]) == join_pattern[PORTS-1:0]);
                                        if (count_pattern_ones(join_pattern) == join_allocate_cnt + 1)
                                            eligible_at_least = eligible_at_least | ((eligible_if_empty & join_pattern[PORTS-1:0]) == join_pattern[PORTS-1:0]);
                                    end
                                joins_if_empty = joins_if_empty | (pins_at_least &
                                    (!eligible_at_least | !(free_at_least[join_allocate_cnt + 1] & (join_allocate_cnt + 1 <= ALLOCATE_MAX))));
                            end
                            join_prefix_if_empty[(join_prefix_len-1)*PORTS + join_min_cnt - 1] = joins_if_empty;
                            join_prefix_if_busy[(join_prefix_len-1)*PORTS + join_min_cnt - 1]  = pins_at_least_min;
                        end
            end
            l1d_bank_order #(`L1D_PARAMS_PASS, .BANK_ID(bank_idx), .PORT_QUEUE_DEPTH(PORT_QUEUE_DEPTH)) u_bank_order (
                .clk              (clk),
                .rst              (rst),
                .join_prefix_if_empty (join_prefix_if_empty),
                .join_prefix_if_busy  (join_prefix_if_busy),
                .pop              (drain_allocate_predicted[bank_idx]),
                .drain_ready_port (drain_port_ready[bank_idx*PORTS +: PORTS]),
                .head_port_onehot (bank_head_port_onehot),
                .ring_empty_q     (ring_empty[bank_idx])
            );
            reg  [SKID_WIDTH-1:0] drain_entry;
            reg               drain_head_ok;
            integer drain_port_idx;
            always @* begin
                drain_entry      = {SKID_WIDTH{1'b0}};
                drain_head_ok    = 1'b0;
                for (drain_port_idx = 0; drain_port_idx < PORTS; drain_port_idx = drain_port_idx + 1) begin
                    drain_entry      = drain_entry | ({SKID_WIDTH{bank_head_port_onehot[drain_port_idx]}} & skid_head[drain_port_idx*SKID_WIDTH +: SKID_WIDTH]);
                    drain_head_ok    = drain_head_ok | (bank_head_port_onehot[drain_port_idx] && !skid_empty[drain_port_idx] && (head_bank[drain_port_idx*BANK_WIDTH +: BANK_WIDTH] == bank_idx));
                end
            end
            assign bank_drain_request[bank_idx] = !ring_empty[bank_idx] && drain_head_ok;
            assign drain_allocate_predicted[bank_idx]   = |drain_allocate_port[bank_idx*PORTS +: PORTS];
            assign bank_drain_packet[bank_idx*REQ_WIDTH +: REQ_WIDTH] = drain_entry[0 +: REQ_WIDTH];
            assign bank_drain_pc[bank_idx*PC_WIDTH +: PC_WIDTH]       = drain_entry[REQ_WIDTH +: PC_WIDTH];
            assign bank_arrival_line_data[bank_idx*LINE_WIDTH +: LINE_WIDTH] = ring_empty[bank_idx] ? port_request_line_3 : skid_head_line_3;
        end
    endgenerate
    genvar out_bank_idx;
    generate
        for (out_bank_idx = 0; out_bank_idx < BANKS; out_bank_idx = out_bank_idx + 1) begin : g_out
            assign bank_arrival_request_0[out_bank_idx] = arrival_request[out_bank_idx*PORTS + 0];
            assign bank_arrival_request_1[out_bank_idx] = arrival_request[out_bank_idx*PORTS + 1];
            assign bank_arrival_request_2[out_bank_idx] = arrival_request[out_bank_idx*PORTS + 2];
            assign bank_arrival_request_3[out_bank_idx] = arrival_request[out_bank_idx*PORTS + 3];
        end
    endgenerate
    reg  [PORTS-1:0] port_allocated;
    reg  [PORTS-1:0] port_drained;
    reg  [PORTS-1:0] lower_same_eligible;
    reg  [PORTS:1]   own_free_at_least;
    reg              own_vector_ok;
    reg              own_ring_empty;
    reg              own_bank_match;
    reg              lower_at_least;
    integer allocate_port_idx;
    integer allocate_bank_idx;
    integer lower_port_idx;
    integer own_lower_cnt;
    integer own_pattern;
    always @* begin
        for (allocate_port_idx = 0; allocate_port_idx < PORTS; allocate_port_idx = allocate_port_idx + 1) begin
            own_free_at_least = {PORTS{1'b0}};
            own_vector_ok     = 1'b0;
            own_ring_empty    = 1'b0;
            for (allocate_bank_idx = 0; allocate_bank_idx < BANKS; allocate_bank_idx = allocate_bank_idx + 1) begin
                own_bank_match    = (pin_bank[allocate_port_idx*BANK_WIDTH +: BANK_WIDTH] == allocate_bank_idx[BANK_WIDTH-1:0]);
                own_free_at_least = own_free_at_least | ({PORTS{own_bank_match}} & bank_free_at_least[allocate_bank_idx*PORTS +: PORTS]);
                own_vector_ok     = own_vector_ok     | (own_bank_match & bank_vector_slot_available[allocate_bank_idx]);
                own_ring_empty    = own_ring_empty    | (own_bank_match & ring_empty[allocate_bank_idx]);
            end
            lower_same_eligible = {PORTS{1'b0}};
            for (lower_port_idx = 0; lower_port_idx < PORTS; lower_port_idx = lower_port_idx + 1)
                if (lower_port_idx < allocate_port_idx)
                    lower_same_eligible[lower_port_idx] = port_valid[lower_port_idx]
                        && (pin_bank[lower_port_idx*BANK_WIDTH +: BANK_WIDTH] == pin_bank[allocate_port_idx*BANK_WIDTH +: BANK_WIDTH])
                        && (!pin_line_store[lower_port_idx] || own_vector_ok);
            port_allocated[allocate_port_idx] = port_valid[allocate_port_idx] && (!pin_line_store[allocate_port_idx] || own_vector_ok)
                                              && own_free_at_least[1] && (ALLOCATE_MAX > 0);
            for (own_lower_cnt = 1; own_lower_cnt < PORTS; own_lower_cnt = own_lower_cnt + 1)
                if (own_lower_cnt <= allocate_port_idx) begin
                    lower_at_least = 1'b0;
                    for (own_pattern = 0; own_pattern < (1 << PORTS); own_pattern = own_pattern + 1)
                        if ((own_pattern >> allocate_port_idx) == 0 && count_pattern_ones(own_pattern) == own_lower_cnt)
                            lower_at_least = lower_at_least | ((lower_same_eligible & own_pattern[PORTS-1:0]) == own_pattern[PORTS-1:0]);
                    port_allocated[allocate_port_idx] = port_allocated[allocate_port_idx]
                                                      & (!lower_at_least | (own_free_at_least[own_lower_cnt + 1] & (own_lower_cnt < ALLOCATE_MAX)));
                end
            port_allocated[allocate_port_idx] = port_allocated[allocate_port_idx] & own_ring_empty;
            port_drained[allocate_port_idx] = 1'b0;
            for (allocate_bank_idx = 0; allocate_bank_idx < BANKS; allocate_bank_idx = allocate_bank_idx + 1)
                port_drained[allocate_port_idx] = port_drained[allocate_port_idx] | drain_allocate_port[allocate_bank_idx*PORTS + allocate_port_idx];
        end
    end
    assign skid_push = port_valid & ~port_allocated;
    assign skid_pop  = port_drained;
    function predict_stop;
        input [SKID_CNT_WIDTH-1:0] used_now;
        input                  push_now;
        input                  pop_now;
        reg   [SKID_CNT_WIDTH:0]   used_next;
        reg   [SKID_CNT_WIDTH:0]   used_if_push;
        reg   [SKID_CNT_WIDTH:0]   used_if_pop;
        reg                    stop_if_hold;
        reg                    stop_if_push;
        reg                    stop_if_pop;
        begin
            used_next    = {1'b0, used_now};
            used_if_push = used_next + {{SKID_CNT_WIDTH{1'b0}}, 1'b1};
            used_if_pop  = used_next - {{SKID_CNT_WIDTH{1'b0}}, 1'b1};
            stop_if_hold = (used_next    + STOP_MARGIN > PORT_QUEUE_DEPTH);
            stop_if_push = (used_if_push + STOP_MARGIN > PORT_QUEUE_DEPTH);
            stop_if_pop  = (used_if_pop  + STOP_MARGIN > PORT_QUEUE_DEPTH);
            if (pop_now) predict_stop = push_now ? stop_if_hold : stop_if_pop;
            else         predict_stop = push_now ? stop_if_push : stop_if_hold;
        end
    endfunction
    always @(posedge clk) begin : stop_proc
        if (rst) begin
            port_stop_0 <= 1'b0;
            port_stop_1 <= 1'b0;
            port_stop_2 <= 1'b0;
            port_stop_3 <= 1'b0;
        end else begin
            port_stop_0 <= predict_stop(skid_used_cnt[0*SKID_CNT_WIDTH +: SKID_CNT_WIDTH], skid_push[0], skid_pop[0]);
            port_stop_1 <= predict_stop(skid_used_cnt[1*SKID_CNT_WIDTH +: SKID_CNT_WIDTH], skid_push[1], skid_pop[1]);
            port_stop_2 <= predict_stop(skid_used_cnt[2*SKID_CNT_WIDTH +: SKID_CNT_WIDTH], skid_push[2], skid_pop[2]);
            port_stop_3 <= predict_stop(skid_used_cnt[3*SKID_CNT_WIDTH +: SKID_CNT_WIDTH], skid_push[3], skid_pop[3]);
        end
    end
endmodule
`default_nettype wire
`endif
