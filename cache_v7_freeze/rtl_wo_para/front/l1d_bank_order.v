`ifndef L1D_BANK_ORDER_V
`define L1D_BANK_ORDER_V
`default_nettype none
`include "l1d_defines.vh"
module l1d_bank_order #(
    parameter BANK_ID          = 0
) (
    clk, rst,
    join_0, join_1, join_2, join_3,
    join_prefix_at_least,
    pop, drain_ready_port,
    head_port_onehot, ring_empty_q
);
    `include "l1d_encodings.vh"
    input  wire                 clk;
    input  wire                 rst;
    input  wire                 join_0;
    input  wire                 join_1;
    input  wire                 join_2;
    input  wire                 join_3;
    input  wire [15:0] join_prefix_at_least;
    input  wire                 pop;
    input  wire [3:0] drain_ready_port;
    output wire [3:0] head_port_onehot;
    output reg                  ring_empty_q;
    reg  [1:0]      order_port [0:7];
    reg  [7:0] order_read_onehot;
    reg  [7:0] order_write_onehot;
    reg  [7:0] order_write_next;
    reg  [7:0] order_read_next;
    reg  [3:0] order_count;
    wire [3:0]   join_now;
    assign join_now = {join_3, join_2, join_1, join_0};
    function automatic [7:0] rotate_left;
        input [7:0] pointer_onehot;
        input integer           step_cnt;
        integer                 bit_idx;
        begin
            for (bit_idx = 0; bit_idx < 8; bit_idx = bit_idx + 1)
                rotate_left[(bit_idx + step_cnt) % 8] = pointer_onehot[bit_idx];
        end
    endfunction
    function [7:0] rotate_by_count;
        input [7:0] pointer_onehot;
        input [2:0]  step_cnt;
        integer                 step_idx;
        begin
            rotate_by_count = pointer_onehot;
            for (step_idx = 1; step_idx <= 4; step_idx = step_idx + 1)
                if (step_cnt == step_idx[2:0]) rotate_by_count = rotate_left(pointer_onehot, step_idx);
        end
    endfunction
    reg     [1:0] oldest_port;
    integer              read_place_idx;
    always @* begin
        oldest_port = {2{1'b0}};
        for (read_place_idx = 0; read_place_idx < 8; read_place_idx = read_place_idx + 1)
            oldest_port = oldest_port | ({2{order_read_onehot[read_place_idx]}} & order_port[read_place_idx]);
    end
    wire [(1 << 2)-1:0] ready_by_index;
    wire                     pop_from_head;
    genvar ready_port_idx;
    generate
        for (ready_port_idx = 0; ready_port_idx < (1 << 2); ready_port_idx = ready_port_idx + 1) begin : g_ready_by_index
            if (ready_port_idx < 4) begin : g_ready_port
                assign ready_by_index[ready_port_idx] = drain_ready_port[ready_port_idx];
            end else begin : g_ready_pad
                assign ready_by_index[ready_port_idx] = 1'b0;
            end
        end
    endgenerate
    assign pop_from_head  = !ring_empty_q && ready_by_index[oldest_port];
    genvar head_port_idx;
    generate
        for (head_port_idx = 0; head_port_idx < 4; head_port_idx = head_port_idx + 1) begin : g_head
            assign head_port_onehot[head_port_idx] = !ring_empty_q && (oldest_port == head_port_idx);
        end
    endgenerate
    reg  [2:0]  rank_3;
    reg  [7:0] place_write_en;
    reg  [15:0] place_write_port;
    reg  [2:0]  join_cnt;
    integer                place_idx;
    reg  [4:0]     join_cnt_onehot;
    reg  [4:0]     rank_before_onehot [0:3];
    reg  [4:0]     join_run;
    reg  [3:0] count_next_sel;
    reg                    ring_empty_next;
    reg  [3:0] count_candidate;
    integer                join_port_idx;
    integer                join_count_idx;
    integer                pop_value_idx;
    reg  [24:0] next_if_no_pop;
    reg  [24:0] next_if_pop;
    reg  [4:0]      count_after_no_pop;
    reg  [4:0]      count_after_pop;
    reg                    count_matches;
    integer                count_value_idx;
    integer                count_bit_idx;
    reg  [3:0]          rank_used;
    reg  [7:0]   rank_port;
    integer                rank_idx;
    integer                place_rank_idx;
    reg  [5:0]   join_at_least;
    reg  [4:0]     joins_below_at_most;
    integer                below_idx;
    function automatic [7:0] rotate_by_onehot;
        input [7:0] pointer_onehot;
        input [4:0]     step_onehot;
        integer                 step_idx;
        begin
            rotate_by_onehot = {8{1'b0}};
            for (step_idx = 0; step_idx <= 4; step_idx = step_idx + 1)
                rotate_by_onehot = rotate_by_onehot | ({8{step_onehot[step_idx]}} & rotate_left(pointer_onehot, step_idx));
        end
    endfunction
    always @* begin
        join_run  = {{4{1'b0}}, 1'b1};
        for (join_port_idx = 0; join_port_idx < 4; join_port_idx = join_port_idx + 1) begin
            rank_before_onehot[join_port_idx] = join_run;
            if (join_now[join_port_idx])
                join_run = {join_run[3:0], 1'b0};
        end
        join_at_least = {6{1'b0}};
        join_at_least[0] = 1'b1;
        for (join_count_idx = 1; join_count_idx <= 4; join_count_idx = join_count_idx + 1)
            join_at_least[join_count_idx] = join_prefix_at_least[(4-1)*4 + join_count_idx - 1];
        joins_below_at_most = {5{1'b0}};
        rank_port = {8{1'b0}};
        for (rank_idx = 0; rank_idx < 4; rank_idx = rank_idx + 1) begin
            rank_used[rank_idx] = join_at_least[rank_idx + 1];
            joins_below_at_most[0] = 1'b1;
            for (below_idx = 1; below_idx <= 4; below_idx = below_idx + 1)
                joins_below_at_most[below_idx] = !join_prefix_at_least[(below_idx-1)*4 + rank_idx];
            for (below_idx = 0; below_idx < 4; below_idx = below_idx + 1)
                rank_port[rank_idx*2 +: 2] = rank_port[rank_idx*2 +: 2] |
                    ({2{joins_below_at_most[below_idx] & !joins_below_at_most[below_idx + 1]}} & below_idx[1:0]);
        end
        for (join_count_idx = 0; join_count_idx <= 4; join_count_idx = join_count_idx + 1)
            join_cnt_onehot[join_count_idx] = join_at_least[join_count_idx] & !join_at_least[join_count_idx + 1];
        next_if_no_pop = {25{1'b0}};
        next_if_pop    = {25{1'b0}};
        for (join_count_idx = 0; join_count_idx <= 4; join_count_idx = join_count_idx + 1) begin
            next_if_no_pop[join_count_idx*5 + 4] = rst;
            next_if_pop[join_count_idx*5 + 4]    = rst;
            for (count_value_idx = 0; count_value_idx < 16; count_value_idx = count_value_idx + 1) begin
                count_matches = (order_count == count_value_idx[3:0]);
                for (pop_value_idx = 0; pop_value_idx <= 1; pop_value_idx = pop_value_idx + 1) begin
                    count_candidate = count_value_idx[3:0] + join_count_idx[3:0] - pop_value_idx[3:0];
                    for (count_bit_idx = 0; count_bit_idx < 4; count_bit_idx = count_bit_idx + 1)
                        if (count_candidate[count_bit_idx]) begin
                            if (pop_value_idx != 0)
                                next_if_pop[join_count_idx*5 + count_bit_idx] =
                                    next_if_pop[join_count_idx*5 + count_bit_idx] | (count_matches & !rst);
                            else
                                next_if_no_pop[join_count_idx*5 + count_bit_idx] =
                                    next_if_no_pop[join_count_idx*5 + count_bit_idx] | (count_matches & !rst);
                        end
                    if (count_candidate == {4{1'b0}}) begin
                        if (pop_value_idx != 0)
                            next_if_pop[join_count_idx*5 + 4] =
                                next_if_pop[join_count_idx*5 + 4] | count_matches;
                        else
                            next_if_no_pop[join_count_idx*5 + 4] =
                                next_if_no_pop[join_count_idx*5 + 4] | count_matches;
                    end
                end
            end
        end
        count_after_no_pop = {5{1'b0}};
        count_after_pop    = {5{1'b0}};
        for (join_count_idx = 0; join_count_idx <= 4; join_count_idx = join_count_idx + 1) begin
            count_after_no_pop = count_after_no_pop |
                                 ({5{join_cnt_onehot[join_count_idx]}} & next_if_no_pop[join_count_idx*5 +: 5]);
            count_after_pop    = count_after_pop |
                                 ({5{join_cnt_onehot[join_count_idx]}} & next_if_pop[join_count_idx*5 +: 5]);
        end
        count_next_sel  = pop_from_head ? count_after_pop[3:0] : count_after_no_pop[3:0];
        ring_empty_next = pop_from_head ? count_after_pop[4]     : count_after_no_pop[4];
    end
    always @* begin
        rank_3   = {2'b00, join_now[0]} + {2'b00, join_now[1]} + {2'b00, join_now[2]};
        join_cnt = rank_3 + {2'b00, join_now[3]};
        order_write_next = rotate_by_onehot(order_write_onehot, join_cnt_onehot);
        order_read_next  = rotate_left(order_read_onehot, 1);
        place_write_en   = {8{1'b0}};
        place_write_port = {16{1'b0}};
        for (place_idx = 0; place_idx < 8; place_idx = place_idx + 1)
            for (place_rank_idx = 0; place_rank_idx < 4; place_rank_idx = place_rank_idx + 1) begin
                place_write_en[place_idx] = place_write_en[place_idx] |
                    (order_write_onehot[(place_idx + 8 - place_rank_idx) % 8] & rank_used[place_rank_idx]);
                place_write_port[place_idx*2 +: 2] = place_write_port[place_idx*2 +: 2] |
                    ({2{order_write_onehot[(place_idx + 8 - place_rank_idx) % 8]}} &
                     rank_port[place_rank_idx*2 +: 2]);
            end
    end
    wire [3:0] order_count_next;
    assign order_count_next = count_next_sel;
    integer write_place_idx;
    always @(posedge clk) begin : ring_proc
        if (rst) begin
            order_read_onehot  <= {{7{1'b0}}, 1'b1};
            order_write_onehot <= {{7{1'b0}}, 1'b1};
        end else begin
            for (write_place_idx = 0; write_place_idx < 8; write_place_idx = write_place_idx + 1)
                if (place_write_en[write_place_idx])
                    order_port[write_place_idx] <= place_write_port[write_place_idx*2 +: 2];
            order_write_onehot <= order_write_next;
            if (pop_from_head)
                order_read_onehot <= order_read_next;
        end
        order_count  <= order_count_next;
        ring_empty_q <= ring_empty_next;
    end
endmodule
`default_nettype wire
`endif
