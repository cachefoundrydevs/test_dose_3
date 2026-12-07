`ifndef L1D_PORT_FRONT_V
`define L1D_PORT_FRONT_V
`default_nettype none
`include "l1d_defines.vh"
module l1d_port_front #(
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
    input  wire                         clk;
    input  wire                         rst;
    input  wire                         port_request_valid_0;
    input  wire                         port_request_valid_1;
    input  wire                         port_request_valid_2;
    input  wire                         port_request_valid_3;
    input  wire [147:0]             port_request_packet_0;
    input  wire [147:0]             port_request_packet_1;
    input  wire [147:0]             port_request_packet_2;
    input  wire [147:0]             port_request_packet_3;
    input  wire [63:0]              port_request_pc_0;
    input  wire [63:0]              port_request_pc_1;
    input  wire [63:0]              port_request_pc_2;
    input  wire [63:0]              port_request_pc_3;
    output reg                          port_stop_0;
    output reg                          port_stop_1;
    output reg                          port_stop_2;
    output reg                          port_stop_3;
    input  wire [511:0]            port_request_line_3;
    input  wire [15:0]      bank_tracker_free_count;
    input  wire [3:0]                bank_vector_slot_available;
    output wire [3:0]                bank_arrival_request_0;
    output wire [3:0]                bank_arrival_request_1;
    output wire [3:0]                bank_arrival_request_2;
    output wire [3:0]                bank_arrival_request_3;
    output wire [3:0]                bank_drain_request;
    output wire [591:0]          bank_drain_packet;
    output wire [255:0]           bank_drain_pc;
    output wire [2047:0]         bank_arrival_line_data;
    input  wire [3:0]                bank_arrival_allocated_0;
    input  wire [3:0]                bank_arrival_allocated_1;
    input  wire [3:0]                bank_arrival_allocated_2;
    input  wire [3:0]                bank_arrival_allocated_3;
    input  wire [3:0]                bank_drain_allocated;
    wire [3:0]       port_valid;
    wire [591:0] port_packet;
    wire [255:0]  port_pc;
    wire [3:0]       skid_push;
    wire [3:0]       skid_pop;
    wire [3:0]       skid_empty;
    wire [3:0]       skid_full;
    wire [847:0] skid_head;
    wire [7:0] skid_used_cnt;
    wire [511:0]   skid_head_line_3;
    assign port_valid  = {port_request_valid_3, port_request_valid_2, port_request_valid_1, port_request_valid_0};
    assign port_packet = {port_request_packet_3, port_request_packet_2, port_request_packet_1, port_request_packet_0};
    assign port_pc     = {port_request_pc_3, port_request_pc_2, port_request_pc_1, port_request_pc_0};
    genvar skid_port_idx;
    generate
        for (skid_port_idx = 0; skid_port_idx < 4; skid_port_idx = skid_port_idx + 1) begin : g_skid
            wire [211:0] skid_push_data;
            assign skid_push_data = {port_pc[skid_port_idx*64 +: 64], port_packet[skid_port_idx*148 +: 148]};
            l1d_fifo #(.WIDTH(212), .DEPTH(2), .CNT_WIDTH(2), .POP_LAST(1)) u_skid_fifo (
                .clk (clk), .rst (rst), .push (skid_push[skid_port_idx]), .push_data (skid_push_data), .data_write (skid_push[skid_port_idx]), .pop (skid_pop[skid_port_idx]),
                .front_data (skid_head[skid_port_idx*212 +: 212]), .empty (skid_empty[skid_port_idx]), .full (skid_full[skid_port_idx]),
                .used_slots (skid_used_cnt[skid_port_idx*2 +: 2]), .free_slots (), .free_slots_next ()
            );
        end
    endgenerate
    generate
        if (HAS_LINE_PORT != 0) begin : g_skid_line
            l1d_fifo #(.WIDTH(512), .DEPTH(2), .CNT_WIDTH(2)) u_line_skid_fifo (
                .clk (clk), .rst (rst), .push (skid_push[3]), .push_data (port_request_line_3), .data_write (skid_push[3]), .pop (skid_pop[3]),
                .front_data (skid_head_line_3), .empty (), .full (), .used_slots (), .free_slots (), .free_slots_next ()
            );
        end else begin : g_no_skid_line
            assign skid_head_line_3 = {512{1'b0}};
        end
    endgenerate
    wire [7:0] pin_bank;
    wire [7:0] head_bank;
    wire [3:0]        pin_line_store;
    wire [3:0]        head_line_store;
    genvar bank_of_port_idx;
    generate
        for (bank_of_port_idx = 0; bank_of_port_idx < 4; bank_of_port_idx = bank_of_port_idx + 1) begin : g_bank_of
            assign pin_bank[bank_of_port_idx*2 +: 2]  = port_packet[bank_of_port_idx*148 + 64 + 6 +: 2];
            assign head_bank[bank_of_port_idx*2 +: 2] = skid_head[bank_of_port_idx*212 + 64 + 6 +: 2];
            assign pin_line_store[bank_of_port_idx]  = port_packet[bank_of_port_idx*148 + 145] & port_packet[bank_of_port_idx*148 + 136];
            assign head_line_store[bank_of_port_idx] = skid_head[bank_of_port_idx*212 + 145] & skid_head[bank_of_port_idx*212 + 136];
        end
    endgenerate
    wire [15:0] pin_for_bank;
    wire [15:0] arrival_request;
    wire [15:0] allocate_predicted;
    wire [15:0] head_port_flat;
    wire [3:0]    ring_empty;
    wire [3:0]    drain_allocate_predicted;
    wire [15:0] drain_port_ready;
    wire [15:0] drain_allocate_port;
    wire [15:0] allocate_if_ring_empty;
    function integer count_pattern_ones;
        input integer pattern_value;
        integer       pattern_bit_idx;
        begin
            count_pattern_ones = 0;
            for (pattern_bit_idx = 0; pattern_bit_idx < 4; pattern_bit_idx = pattern_bit_idx + 1)
                count_pattern_ones = count_pattern_ones + ((pattern_value >> pattern_bit_idx) & 1);
        end
    endfunction
    genvar bank_idx;
    generate
        for (bank_idx = 0; bank_idx < 4; bank_idx = bank_idx + 1) begin : g_bank
            wire [3:0] tracker_free_cnt;
            wire                 vector_slot_ok;
            wire [3:0]        eligible_if_empty;
            wire                 free_nonzero;
            reg  [4:1]          free_at_least;
            reg  [3:0]        allocate_here;
            reg  [3:0]        allocate_if_empty;
            wire [3:0]        join_here;
            wire [3:0]        bank_head_port_onehot;
            assign tracker_free_cnt = bank_tracker_free_count[bank_idx*4 +: 4];
            assign vector_slot_ok     = bank_vector_slot_available[bank_idx];
            assign free_nonzero = (tracker_free_cnt != {4{1'b0}});
            genvar port_idx;
            for (port_idx = 0; port_idx < 4; port_idx = port_idx + 1) begin : g_port
                assign pin_for_bank[bank_idx*4 + port_idx]    = port_valid[port_idx] && (pin_bank[port_idx*2 +: 2] == bank_idx);
                assign arrival_request[bank_idx*4 + port_idx] = pin_for_bank[bank_idx*4 + port_idx] && ring_empty[bank_idx];
                assign eligible_if_empty[port_idx]      = pin_for_bank[bank_idx*4 + port_idx] && (!pin_line_store[port_idx] || vector_slot_ok);
                assign drain_port_ready[bank_idx*4 + port_idx] = !skid_empty[port_idx] && (head_bank[port_idx*2 +: 2] == bank_idx) && free_nonzero &&
                                                    (!head_line_store[port_idx] || vector_slot_ok);
                assign allocate_predicted[bank_idx*4 + port_idx]      = allocate_here[port_idx];
                assign allocate_if_ring_empty[bank_idx*4 + port_idx] = allocate_if_empty[port_idx];
                assign join_here[port_idx]              = pin_for_bank[bank_idx*4 + port_idx] && !allocate_here[port_idx];
                assign head_port_flat[bank_idx*4 + port_idx]       = bank_head_port_onehot[port_idx];
                assign drain_allocate_port[bank_idx*4 + port_idx] = head_port_flat[bank_idx*4 + port_idx] && drain_port_ready[bank_idx*4 + port_idx];
            end
            reg  [15:0] join_prefix_at_least;
            reg              pins_at_least;
            reg              pins_at_least_min;
            reg              eligible_at_least;
            reg              joins_if_empty;
            integer          join_prefix_len;
            integer          join_min_cnt;
            integer          join_allocate_cnt;
            integer          join_pattern;
            integer room_port_idx;
            integer room_lower_cnt;
            integer room_pattern;
            reg     lower_at_least;
            always @* begin
                for (room_lower_cnt = 1; room_lower_cnt <= 4; room_lower_cnt = room_lower_cnt + 1)
                    free_at_least[room_lower_cnt] = (room_lower_cnt < (1 << 4))
                                                  && (tracker_free_cnt >= room_lower_cnt[3:0]);
                lower_at_least = 1'b0;
                for (room_port_idx = 0; room_port_idx < 4; room_port_idx = room_port_idx + 1) begin
                    allocate_if_empty[room_port_idx] = eligible_if_empty[room_port_idx] & free_at_least[1] & (4 > 0);
                    for (room_lower_cnt = 1; room_lower_cnt < 4; room_lower_cnt = room_lower_cnt + 1)
                        if (room_lower_cnt <= room_port_idx) begin
                            lower_at_least = 1'b0;
                            for (room_pattern = 0; room_pattern < (1 << 4); room_pattern = room_pattern + 1)
                                if ((room_pattern >> room_port_idx) == 0 && count_pattern_ones(room_pattern) == room_lower_cnt)
                                    lower_at_least = lower_at_least | ((eligible_if_empty & room_pattern[3:0]) == room_pattern[3:0]);
                            allocate_if_empty[room_port_idx] = allocate_if_empty[room_port_idx] & (!lower_at_least | (free_at_least[room_lower_cnt + 1] & (room_lower_cnt < 4)));
                        end
                    allocate_here[room_port_idx] = allocate_if_empty[room_port_idx] & ring_empty[bank_idx];
                end
                join_prefix_at_least = {16{1'b0}};
                pins_at_least     = 1'b0;
                pins_at_least_min   = 1'b0;
                eligible_at_least = 1'b0;
                joins_if_empty    = 1'b0;
                for (join_prefix_len = 1; join_prefix_len <= 4; join_prefix_len = join_prefix_len + 1)
                    for (join_min_cnt = 1; join_min_cnt <= 4; join_min_cnt = join_min_cnt + 1)
                        if (join_min_cnt <= join_prefix_len) begin
                            pins_at_least_min = 1'b0;
                            for (join_pattern = 0; join_pattern < (1 << 4); join_pattern = join_pattern + 1)
                                if ((join_pattern >> join_prefix_len) == 0 && count_pattern_ones(join_pattern) == join_min_cnt)
                                    pins_at_least_min = pins_at_least_min |
                                        ((pin_for_bank[bank_idx*4 +: 4] & join_pattern[3:0]) == join_pattern[3:0]);
                            joins_if_empty = 1'b0;
                            for (join_allocate_cnt = 0; join_allocate_cnt <= join_prefix_len - join_min_cnt; join_allocate_cnt = join_allocate_cnt + 1) begin
                                pins_at_least     = 1'b0;
                                eligible_at_least = 1'b0;
                                for (join_pattern = 0; join_pattern < (1 << 4); join_pattern = join_pattern + 1)
                                    if ((join_pattern >> join_prefix_len) == 0) begin
                                        if (count_pattern_ones(join_pattern) == join_min_cnt + join_allocate_cnt)
                                            pins_at_least = pins_at_least |
                                                ((pin_for_bank[bank_idx*4 +: 4] & join_pattern[3:0]) == join_pattern[3:0]);
                                        if (count_pattern_ones(join_pattern) == join_allocate_cnt + 1)
                                            eligible_at_least = eligible_at_least | ((eligible_if_empty & join_pattern[3:0]) == join_pattern[3:0]);
                                    end
                                joins_if_empty = joins_if_empty | (pins_at_least &
                                    (!eligible_at_least | !(free_at_least[join_allocate_cnt + 1] & (join_allocate_cnt + 1 <= 4))));
                            end
                            join_prefix_at_least[(join_prefix_len-1)*4 + join_min_cnt - 1] = ring_empty[bank_idx] ? joins_if_empty : pins_at_least_min;
                        end
            end
            l1d_bank_order #(.BANK_ID(bank_idx)) u_bank_order (
                .clk              (clk),
                .rst              (rst),
                .join_0           (join_here[0]),
                .join_1           (join_here[1]),
                .join_2           (join_here[2]),
                .join_3           (join_here[3]),
                .join_prefix_at_least (join_prefix_at_least),
                .pop              (drain_allocate_predicted[bank_idx]),
                .drain_ready_port (drain_port_ready[bank_idx*4 +: 4]),
                .head_port_onehot (bank_head_port_onehot),
                .ring_empty_q     (ring_empty[bank_idx])
            );
            reg  [211:0] drain_entry;
            reg               drain_head_ok;
            integer drain_port_idx;
            always @* begin
                drain_entry      = {212{1'b0}};
                drain_head_ok    = 1'b0;
                for (drain_port_idx = 0; drain_port_idx < 4; drain_port_idx = drain_port_idx + 1) begin
                    drain_entry      = drain_entry | ({212{bank_head_port_onehot[drain_port_idx]}} & skid_head[drain_port_idx*212 +: 212]);
                    drain_head_ok    = drain_head_ok | (bank_head_port_onehot[drain_port_idx] && !skid_empty[drain_port_idx] && (head_bank[drain_port_idx*2 +: 2] == bank_idx));
                end
            end
            assign bank_drain_request[bank_idx] = !ring_empty[bank_idx] && drain_head_ok;
            assign drain_allocate_predicted[bank_idx]   = |drain_allocate_port[bank_idx*4 +: 4];
            assign bank_drain_packet[bank_idx*148 +: 148] = drain_entry[0 +: 148];
            assign bank_drain_pc[bank_idx*64 +: 64]       = drain_entry[148 +: 64];
            assign bank_arrival_line_data[bank_idx*512 +: 512] = ring_empty[bank_idx] ? port_request_line_3 : skid_head_line_3;
        end
    endgenerate
    genvar out_bank_idx;
    generate
        for (out_bank_idx = 0; out_bank_idx < 4; out_bank_idx = out_bank_idx + 1) begin : g_out
            assign bank_arrival_request_0[out_bank_idx] = arrival_request[out_bank_idx*4 + 0];
            assign bank_arrival_request_1[out_bank_idx] = arrival_request[out_bank_idx*4 + 1];
            assign bank_arrival_request_2[out_bank_idx] = arrival_request[out_bank_idx*4 + 2];
            assign bank_arrival_request_3[out_bank_idx] = arrival_request[out_bank_idx*4 + 3];
        end
    endgenerate
    reg  [3:0] port_allocated;
    reg  [3:0] port_drained;
    integer allocate_port_idx;
    integer allocate_bank_idx;
    always @* begin
        for (allocate_port_idx = 0; allocate_port_idx < 4; allocate_port_idx = allocate_port_idx + 1) begin
            port_allocated[allocate_port_idx] = 1'b0;
            port_drained[allocate_port_idx]   = 1'b0;
            for (allocate_bank_idx = 0; allocate_bank_idx < 4; allocate_bank_idx = allocate_bank_idx + 1) begin
                port_allocated[allocate_port_idx] = port_allocated[allocate_port_idx] | allocate_if_ring_empty[allocate_bank_idx*4 + allocate_port_idx];
                port_drained[allocate_port_idx]   = port_drained[allocate_port_idx]   | drain_allocate_port[allocate_bank_idx*4 + allocate_port_idx];
            end
            port_allocated[allocate_port_idx] = port_allocated[allocate_port_idx] & ring_empty[pin_bank[allocate_port_idx*2 +: 2]];
        end
    end
    assign skid_push = port_valid & ~port_allocated;
    assign skid_pop  = port_drained;
    function predict_stop;
        input [1:0] used_now;
        input                  push_now;
        input                  pop_now;
        reg   [2:0]   used_next;
        reg   [2:0]   used_if_push;
        reg   [2:0]   used_if_pop;
        reg                    stop_if_hold;
        reg                    stop_if_push;
        reg                    stop_if_pop;
        begin
            used_next    = {1'b0, used_now};
            used_if_push = used_next + {{2{1'b0}}, 1'b1};
            used_if_pop  = used_next - {{2{1'b0}}, 1'b1};
            stop_if_hold = (used_next    + 2 > 2);
            stop_if_push = (used_if_push + 2 > 2);
            stop_if_pop  = (used_if_pop  + 2 > 2);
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
            port_stop_0 <= predict_stop(skid_used_cnt[0*2 +: 2], skid_push[0], skid_pop[0]);
            port_stop_1 <= predict_stop(skid_used_cnt[1*2 +: 2], skid_push[1], skid_pop[1]);
            port_stop_2 <= predict_stop(skid_used_cnt[2*2 +: 2], skid_push[2], skid_pop[2]);
            port_stop_3 <= predict_stop(skid_used_cnt[3*2 +: 2], skid_push[3], skid_pop[3]);
        end
    end
endmodule
`default_nettype wire
`endif
