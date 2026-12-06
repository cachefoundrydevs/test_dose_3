`ifndef L1D_BANK_ORDER_V
`define L1D_BANK_ORDER_V
`default_nettype none
`include "l1d_defines.vh"
module l1d_bank_order #(
    `L1D_PARAMS,
    parameter BANK_ID          = 0,
    parameter PORT_QUEUE_DEPTH = `L1D_PORT_QUEUE_DEPTH
) (
    clk, rst,
    join_0, join_1, join_2, join_3,
    join_prefix_at_least,
    pin_for_bank_now,
    pop, drain_ready_port,
    head_port_onehot, ring_empty_q, ring_not_empty_q
);
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"
    localparam ORDER_ENTRIES_NEEDED  = LSU_PORTS * PORT_QUEUE_DEPTH;
    localparam ORDER_DEPTH = 1 << $clog2(ORDER_ENTRIES_NEEDED);
    localparam ORDER_CNT_WIDTH = $clog2(ORDER_DEPTH + 1);
    localparam JOIN_CNT_WIDTH  = 3;
    input  wire                 clk;
    input  wire                 rst;
    input  wire                 join_0;
    input  wire                 join_1;
    input  wire                 join_2;
    input  wire                 join_3;
    input  wire [LSU_PORTS*LSU_PORTS-1:0] join_prefix_at_least;
    input  wire [LSU_PORTS-1:0] pin_for_bank_now;
    input  wire                 pop;
    input  wire [LSU_PORTS-1:0] drain_ready_port;
    output wire [LSU_PORTS-1:0] head_port_onehot;
    output reg                  ring_empty_q;
    output reg                  ring_not_empty_q;
    reg  [PORT_IDX_WIDTH-1:0]      order_port [0:ORDER_DEPTH-1];
    reg  [ORDER_DEPTH-1:0] order_read_onehot;
    reg  [ORDER_DEPTH-1:0] order_write_onehot;
    reg  [ORDER_DEPTH-1:0] order_write_next;
    reg  [ORDER_DEPTH-1:0] order_read_next;
    reg  [ORDER_CNT_WIDTH-1:0] order_count;
    wire [LSU_PORTS-1:0]   join_now;
    assign join_now = {join_3, join_2, join_1, join_0};
    function automatic [ORDER_DEPTH-1:0] rotate_left;
        input [ORDER_DEPTH-1:0] pointer_onehot;
        input integer           step_cnt;
        integer                 bit_idx;
        begin
            for (bit_idx = 0; bit_idx < ORDER_DEPTH; bit_idx = bit_idx + 1)
                rotate_left[(bit_idx + step_cnt) % ORDER_DEPTH] = pointer_onehot[bit_idx];
        end
    endfunction
    function [ORDER_DEPTH-1:0] rotate_by_count;
        input [ORDER_DEPTH-1:0] pointer_onehot;
        input [JOIN_CNT_WIDTH-1:0]  step_cnt;
        integer                 step_idx;
        begin
            rotate_by_count = pointer_onehot;
            for (step_idx = 1; step_idx <= 4; step_idx = step_idx + 1)
                if (step_cnt == step_idx[JOIN_CNT_WIDTH-1:0]) rotate_by_count = rotate_left(pointer_onehot, step_idx);
        end
    endfunction
    reg  [LSU_PORTS-1:0]   head_port_q;
    reg  [LSU_PORTS-1:0]   next_place_port_onehot;
    reg  [LSU_PORTS-1:0]   lowest_pin_onehot;
    reg  [LSU_PORTS-1:0]   lowest_join_onehot;
    reg  [LSU_PORTS-1:0]   head_if_pop;
    reg  [LSU_PORTS-1:0]   head_if_no_pop;
    reg                    one_waiting;
    reg                    lower_pin_seen;
    reg                    lower_join_seen;
    integer                read_place_idx;
    integer                head_bit_idx;
    always @* begin
        next_place_port_onehot = {LSU_PORTS{1'b0}};
        for (read_place_idx = 0; read_place_idx < ORDER_DEPTH; read_place_idx = read_place_idx + 1)
            for (head_bit_idx = 0; head_bit_idx < LSU_PORTS; head_bit_idx = head_bit_idx + 1)
                next_place_port_onehot[head_bit_idx] = next_place_port_onehot[head_bit_idx] |
                    (order_read_onehot[read_place_idx] & (order_port[(read_place_idx + 1) % ORDER_DEPTH] == head_bit_idx));
        lower_pin_seen  = 1'b0;
        lower_join_seen = 1'b0;
        for (head_bit_idx = 0; head_bit_idx < LSU_PORTS; head_bit_idx = head_bit_idx + 1) begin
            lowest_pin_onehot[head_bit_idx]  = pin_for_bank_now[head_bit_idx] & !lower_pin_seen;
            lowest_join_onehot[head_bit_idx] = join_now[head_bit_idx] & !lower_join_seen;
            lower_pin_seen  = lower_pin_seen  | pin_for_bank_now[head_bit_idx];
            lower_join_seen = lower_join_seen | join_now[head_bit_idx];
        end
        one_waiting    = (order_count == {{(ORDER_CNT_WIDTH-1){1'b0}}, 1'b1});
        head_if_pop    = one_waiting  ? lowest_pin_onehot  : next_place_port_onehot;
        head_if_no_pop = ring_empty_q ? lowest_join_onehot : head_port_q;
    end
    wire                     pop_from_head;
    assign pop_from_head    = |(head_port_q & drain_ready_port);
    assign head_port_onehot = head_port_q;
    always @(posedge clk) begin : head_proc
        if (rst)
            head_port_q <= {LSU_PORTS{1'b0}};
        else
            head_port_q <= pop_from_head ? head_if_pop : head_if_no_pop;
    end
    reg  [JOIN_CNT_WIDTH-1:0]  rank_3;
    reg  [ORDER_DEPTH-1:0] place_write_en;
    reg  [ORDER_DEPTH*PORT_IDX_WIDTH-1:0] place_write_port;
    reg  [JOIN_CNT_WIDTH-1:0]  join_cnt;
    integer                place_idx;
    reg  [LSU_PORTS:0]     join_cnt_onehot;
    reg  [LSU_PORTS:0]     rank_before_onehot [0:LSU_PORTS-1];
    reg  [LSU_PORTS:0]     join_run;
    reg  [ORDER_CNT_WIDTH-1:0] count_next_sel;
    reg                    ring_empty_next;
    reg  [ORDER_CNT_WIDTH-1:0] count_candidate;
    integer                join_port_idx;
    integer                join_count_idx;
    integer                pop_value_idx;
    localparam COUNT_VALUES = 1 << ORDER_CNT_WIDTH;
    localparam NEXT_WIDTH       = ORDER_CNT_WIDTH + 1;
    reg  [(LSU_PORTS+1)*NEXT_WIDTH-1:0] next_if_no_pop;
    reg  [(LSU_PORTS+1)*NEXT_WIDTH-1:0] next_if_pop;
    reg  [NEXT_WIDTH-1:0]      count_after_no_pop;
    reg  [NEXT_WIDTH-1:0]      count_after_pop;
    reg                    count_matches;
    integer                count_value_idx;
    integer                count_bit_idx;
    reg  [LSU_PORTS-1:0]          rank_used;
    reg  [LSU_PORTS*PORT_IDX_WIDTH-1:0]   rank_port;
    integer                rank_idx;
    integer                place_rank_idx;
    reg  [LSU_PORTS+1:0]   join_at_least;
    reg  [LSU_PORTS:0]     joins_below_at_most;
    integer                below_idx;
    function automatic [ORDER_DEPTH-1:0] rotate_by_onehot;
        input [ORDER_DEPTH-1:0] pointer_onehot;
        input [LSU_PORTS:0]     step_onehot;
        integer                 step_idx;
        begin
            rotate_by_onehot = {ORDER_DEPTH{1'b0}};
            for (step_idx = 0; step_idx <= LSU_PORTS; step_idx = step_idx + 1)
                rotate_by_onehot = rotate_by_onehot | ({ORDER_DEPTH{step_onehot[step_idx]}} & rotate_left(pointer_onehot, step_idx));
        end
    endfunction
    always @* begin
        join_run  = {{LSU_PORTS{1'b0}}, 1'b1};
        for (join_port_idx = 0; join_port_idx < LSU_PORTS; join_port_idx = join_port_idx + 1) begin
            rank_before_onehot[join_port_idx] = join_run;
            if (join_now[join_port_idx])
                join_run = {join_run[LSU_PORTS-1:0], 1'b0};
        end
        join_at_least = {(LSU_PORTS+2){1'b0}};
        join_at_least[0] = 1'b1;
        for (join_count_idx = 1; join_count_idx <= LSU_PORTS; join_count_idx = join_count_idx + 1)
            join_at_least[join_count_idx] = join_prefix_at_least[(LSU_PORTS-1)*LSU_PORTS + join_count_idx - 1];
        joins_below_at_most = {(LSU_PORTS+1){1'b0}};
        rank_port = {(LSU_PORTS*PORT_IDX_WIDTH){1'b0}};
        for (rank_idx = 0; rank_idx < LSU_PORTS; rank_idx = rank_idx + 1) begin
            rank_used[rank_idx] = join_at_least[rank_idx + 1];
            joins_below_at_most[0] = 1'b1;
            for (below_idx = 1; below_idx <= LSU_PORTS; below_idx = below_idx + 1)
                joins_below_at_most[below_idx] = !join_prefix_at_least[(below_idx-1)*LSU_PORTS + rank_idx];
            for (below_idx = 0; below_idx < LSU_PORTS; below_idx = below_idx + 1)
                rank_port[rank_idx*PORT_IDX_WIDTH +: PORT_IDX_WIDTH] = rank_port[rank_idx*PORT_IDX_WIDTH +: PORT_IDX_WIDTH] |
                    ({PORT_IDX_WIDTH{joins_below_at_most[below_idx] & !joins_below_at_most[below_idx + 1]}} & below_idx[PORT_IDX_WIDTH-1:0]);
        end
        for (join_count_idx = 0; join_count_idx <= LSU_PORTS; join_count_idx = join_count_idx + 1)
            join_cnt_onehot[join_count_idx] = join_at_least[join_count_idx] & !join_at_least[join_count_idx + 1];
        next_if_no_pop = {((LSU_PORTS+1)*NEXT_WIDTH){1'b0}};
        next_if_pop    = {((LSU_PORTS+1)*NEXT_WIDTH){1'b0}};
        for (join_count_idx = 0; join_count_idx <= LSU_PORTS; join_count_idx = join_count_idx + 1) begin
            next_if_no_pop[join_count_idx*NEXT_WIDTH + ORDER_CNT_WIDTH] = rst;
            next_if_pop[join_count_idx*NEXT_WIDTH + ORDER_CNT_WIDTH]    = rst;
            for (count_value_idx = 0; count_value_idx < COUNT_VALUES; count_value_idx = count_value_idx + 1) begin
                count_matches = (order_count == count_value_idx[ORDER_CNT_WIDTH-1:0]);
                for (pop_value_idx = 0; pop_value_idx <= 1; pop_value_idx = pop_value_idx + 1) begin
                    count_candidate = count_value_idx[ORDER_CNT_WIDTH-1:0] + join_count_idx[ORDER_CNT_WIDTH-1:0] - pop_value_idx[ORDER_CNT_WIDTH-1:0];
                    for (count_bit_idx = 0; count_bit_idx < ORDER_CNT_WIDTH; count_bit_idx = count_bit_idx + 1)
                        if (count_candidate[count_bit_idx]) begin
                            if (pop_value_idx != 0)
                                next_if_pop[join_count_idx*NEXT_WIDTH + count_bit_idx] =
                                    next_if_pop[join_count_idx*NEXT_WIDTH + count_bit_idx] | (count_matches & !rst);
                            else
                                next_if_no_pop[join_count_idx*NEXT_WIDTH + count_bit_idx] =
                                    next_if_no_pop[join_count_idx*NEXT_WIDTH + count_bit_idx] | (count_matches & !rst);
                        end
                    if (count_candidate == {ORDER_CNT_WIDTH{1'b0}}) begin
                        if (pop_value_idx != 0)
                            next_if_pop[join_count_idx*NEXT_WIDTH + ORDER_CNT_WIDTH] =
                                next_if_pop[join_count_idx*NEXT_WIDTH + ORDER_CNT_WIDTH] | count_matches;
                        else
                            next_if_no_pop[join_count_idx*NEXT_WIDTH + ORDER_CNT_WIDTH] =
                                next_if_no_pop[join_count_idx*NEXT_WIDTH + ORDER_CNT_WIDTH] | count_matches;
                    end
                end
            end
        end
        count_after_no_pop = {NEXT_WIDTH{1'b0}};
        count_after_pop    = {NEXT_WIDTH{1'b0}};
        for (join_count_idx = 0; join_count_idx <= LSU_PORTS; join_count_idx = join_count_idx + 1) begin
            count_after_no_pop = count_after_no_pop |
                                 ({NEXT_WIDTH{join_cnt_onehot[join_count_idx]}} & next_if_no_pop[join_count_idx*NEXT_WIDTH +: NEXT_WIDTH]);
            count_after_pop    = count_after_pop |
                                 ({NEXT_WIDTH{join_cnt_onehot[join_count_idx]}} & next_if_pop[join_count_idx*NEXT_WIDTH +: NEXT_WIDTH]);
        end
        count_next_sel  = pop_from_head ? count_after_pop[ORDER_CNT_WIDTH-1:0] : count_after_no_pop[ORDER_CNT_WIDTH-1:0];
        ring_empty_next = pop_from_head ? count_after_pop[ORDER_CNT_WIDTH]     : count_after_no_pop[ORDER_CNT_WIDTH];
    end
    always @* begin
        rank_3   = {2'b00, join_now[0]} + {2'b00, join_now[1]} + {2'b00, join_now[2]};
        join_cnt = rank_3 + {2'b00, join_now[3]};
        order_write_next = rotate_by_onehot(order_write_onehot, join_cnt_onehot);
        order_read_next  = rotate_left(order_read_onehot, 1);
        place_write_en   = {ORDER_DEPTH{1'b0}};
        place_write_port = {(ORDER_DEPTH*PORT_IDX_WIDTH){1'b0}};
        for (place_idx = 0; place_idx < ORDER_DEPTH; place_idx = place_idx + 1)
            for (place_rank_idx = 0; place_rank_idx < LSU_PORTS; place_rank_idx = place_rank_idx + 1) begin
                place_write_en[place_idx] = place_write_en[place_idx] |
                    (order_write_onehot[(place_idx + ORDER_DEPTH - place_rank_idx) % ORDER_DEPTH] & rank_used[place_rank_idx]);
                place_write_port[place_idx*PORT_IDX_WIDTH +: PORT_IDX_WIDTH] = place_write_port[place_idx*PORT_IDX_WIDTH +: PORT_IDX_WIDTH] |
                    ({PORT_IDX_WIDTH{order_write_onehot[(place_idx + ORDER_DEPTH - place_rank_idx) % ORDER_DEPTH]}} &
                     rank_port[place_rank_idx*PORT_IDX_WIDTH +: PORT_IDX_WIDTH]);
            end
    end
    wire [ORDER_CNT_WIDTH-1:0] order_count_next;
    assign order_count_next = count_next_sel;
    integer write_place_idx;
    always @(posedge clk) begin : ring_proc
        if (rst) begin
            order_read_onehot  <= {{(ORDER_DEPTH-1){1'b0}}, 1'b1};
            order_write_onehot <= {{(ORDER_DEPTH-1){1'b0}}, 1'b1};
        end else begin
            for (write_place_idx = 0; write_place_idx < ORDER_DEPTH; write_place_idx = write_place_idx + 1)
                if (place_write_en[write_place_idx])
                    order_port[write_place_idx] <= place_write_port[write_place_idx*PORT_IDX_WIDTH +: PORT_IDX_WIDTH];
            order_write_onehot <= order_write_next;
            if (pop_from_head)
                order_read_onehot <= order_read_next;
        end
        order_count  <= order_count_next;
        ring_empty_q <= ring_empty_next;
        ring_not_empty_q <= !ring_empty_next;
    end
endmodule
`default_nettype wire
`endif
