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
    join_prefix_if_empty, join_prefix_if_busy,
    pop, drain_ready_port,
    head_port_onehot, ring_empty_q
);
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"
    localparam ORDER_ENTRIES_NEEDED  = LSU_PORTS * PORT_QUEUE_DEPTH;
    localparam ORDER_DEPTH = 1 << $clog2(ORDER_ENTRIES_NEEDED);
    localparam ORDER_CNT_WIDTH = $clog2(ORDER_DEPTH + 1);
    localparam PREFIX_WIDTH    = LSU_PORTS * LSU_PORTS;
    localparam PLAN_WIDTH      = ORDER_DEPTH + ORDER_DEPTH * PORT_IDX_WIDTH + LSU_PORTS + 1;
    localparam COUNT_VALUES = 1 << ORDER_CNT_WIDTH;
    localparam NEXT_WIDTH   = ORDER_CNT_WIDTH + 1;
    input  wire                 clk;
    input  wire                 rst;
    input  wire [PREFIX_WIDTH-1:0] join_prefix_if_empty;
    input  wire [PREFIX_WIDTH-1:0] join_prefix_if_busy;
    input  wire                 pop;
    input  wire [LSU_PORTS-1:0] drain_ready_port;
    output wire [LSU_PORTS-1:0] head_port_onehot;
    output reg                  ring_empty_q;
    reg  [PORT_IDX_WIDTH-1:0]   order_port [0:ORDER_DEPTH-1];
    reg  [ORDER_DEPTH-1:0]      order_read_onehot;
    reg  [ORDER_DEPTH-1:0]      order_write_onehot;
    reg  [ORDER_DEPTH-1:0]      order_read_next;
    reg  [ORDER_CNT_WIDTH-1:0]  order_count;
    reg  [LSU_PORTS-1:0]        head_onehot_q;
    function automatic [ORDER_DEPTH-1:0] rotate_left;
        input [ORDER_DEPTH-1:0] pointer_onehot;
        input integer           step_cnt;
        integer                 bit_idx;
        begin
            for (bit_idx = 0; bit_idx < ORDER_DEPTH; bit_idx = bit_idx + 1)
                rotate_left[(bit_idx + step_cnt) % ORDER_DEPTH] = pointer_onehot[bit_idx];
        end
    endfunction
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
    function automatic [PLAN_WIDTH-1:0] ring_write_plan;
        input [PREFIX_WIDTH-1:0] prefix_at_least;
        input [ORDER_DEPTH-1:0]  write_onehot;
        reg   [LSU_PORTS+1:0]    join_at_least;
        reg   [LSU_PORTS:0]      joins_below_at_most;
        reg   [LSU_PORTS-1:0]    rank_used;
        reg   [LSU_PORTS*PORT_IDX_WIDTH-1:0] rank_port;
        reg   [LSU_PORTS:0]      join_cnt_onehot;
        reg   [ORDER_DEPTH-1:0]  place_write_en;
        reg   [ORDER_DEPTH*PORT_IDX_WIDTH-1:0] place_write_port;
        integer                  join_count_idx;
        integer                  rank_idx;
        integer                  below_idx;
        integer                  place_idx;
        integer                  place_rank_idx;
        begin
            join_at_least = {(LSU_PORTS+2){1'b0}};
            join_at_least[0] = 1'b1;
            for (join_count_idx = 1; join_count_idx <= LSU_PORTS; join_count_idx = join_count_idx + 1)
                join_at_least[join_count_idx] = prefix_at_least[(LSU_PORTS-1)*LSU_PORTS + join_count_idx - 1];
            joins_below_at_most = {(LSU_PORTS+1){1'b0}};
            rank_port = {(LSU_PORTS*PORT_IDX_WIDTH){1'b0}};
            for (rank_idx = 0; rank_idx < LSU_PORTS; rank_idx = rank_idx + 1) begin
                rank_used[rank_idx] = join_at_least[rank_idx + 1];
                joins_below_at_most[0] = 1'b1;
                for (below_idx = 1; below_idx <= LSU_PORTS; below_idx = below_idx + 1)
                    joins_below_at_most[below_idx] = !prefix_at_least[(below_idx-1)*LSU_PORTS + rank_idx];
                for (below_idx = 0; below_idx < LSU_PORTS; below_idx = below_idx + 1)
                    rank_port[rank_idx*PORT_IDX_WIDTH +: PORT_IDX_WIDTH] = rank_port[rank_idx*PORT_IDX_WIDTH +: PORT_IDX_WIDTH] |
                        ({PORT_IDX_WIDTH{joins_below_at_most[below_idx] & !joins_below_at_most[below_idx + 1]}} & below_idx[PORT_IDX_WIDTH-1:0]);
            end
            for (join_count_idx = 0; join_count_idx <= LSU_PORTS; join_count_idx = join_count_idx + 1)
                join_cnt_onehot[join_count_idx] = join_at_least[join_count_idx] & !join_at_least[join_count_idx + 1];
            place_write_en   = {ORDER_DEPTH{1'b0}};
            place_write_port = {(ORDER_DEPTH*PORT_IDX_WIDTH){1'b0}};
            for (place_idx = 0; place_idx < ORDER_DEPTH; place_idx = place_idx + 1)
                for (place_rank_idx = 0; place_rank_idx < LSU_PORTS; place_rank_idx = place_rank_idx + 1) begin
                    place_write_en[place_idx] = place_write_en[place_idx] |
                        (write_onehot[(place_idx + ORDER_DEPTH - place_rank_idx) % ORDER_DEPTH] & rank_used[place_rank_idx]);
                    place_write_port[place_idx*PORT_IDX_WIDTH +: PORT_IDX_WIDTH] = place_write_port[place_idx*PORT_IDX_WIDTH +: PORT_IDX_WIDTH] |
                        ({PORT_IDX_WIDTH{write_onehot[(place_idx + ORDER_DEPTH - place_rank_idx) % ORDER_DEPTH]}} &
                         rank_port[place_rank_idx*PORT_IDX_WIDTH +: PORT_IDX_WIDTH]);
                end
            ring_write_plan = {join_cnt_onehot, place_write_port, place_write_en};
        end
    endfunction
    wire                        pop_from_head;
    assign pop_from_head    = |(head_onehot_q & drain_ready_port);
    assign head_port_onehot = head_onehot_q;
    wire [PLAN_WIDTH-1:0]       plan_if_empty;
    wire [PLAN_WIDTH-1:0]       plan_if_busy;
    assign plan_if_empty = ring_write_plan(join_prefix_if_empty, order_write_onehot);
    assign plan_if_busy  = ring_write_plan(join_prefix_if_busy,  order_write_onehot);
    wire [ORDER_DEPTH-1:0]      place_write_en_if_empty;
    wire [ORDER_DEPTH-1:0]      place_write_en_if_busy;
    wire [ORDER_DEPTH*PORT_IDX_WIDTH-1:0] place_write_port_if_empty;
    wire [ORDER_DEPTH*PORT_IDX_WIDTH-1:0] place_write_port_if_busy;
    wire [LSU_PORTS:0]          join_cnt_onehot_if_empty;
    wire [LSU_PORTS:0]          join_cnt_onehot_if_busy;
    assign place_write_en_if_empty   = plan_if_empty[0 +: ORDER_DEPTH];
    assign place_write_en_if_busy    = plan_if_busy[0 +: ORDER_DEPTH];
    assign place_write_port_if_empty = plan_if_empty[ORDER_DEPTH +: ORDER_DEPTH*PORT_IDX_WIDTH];
    assign place_write_port_if_busy  = plan_if_busy[ORDER_DEPTH +: ORDER_DEPTH*PORT_IDX_WIDTH];
    assign join_cnt_onehot_if_empty  = plan_if_empty[ORDER_DEPTH + ORDER_DEPTH*PORT_IDX_WIDTH +: LSU_PORTS+1];
    assign join_cnt_onehot_if_busy   = plan_if_busy[ORDER_DEPTH + ORDER_DEPTH*PORT_IDX_WIDTH +: LSU_PORTS+1];
    reg  [(LSU_PORTS+1)*NEXT_WIDTH-1:0] next_if_no_pop;
    reg  [(LSU_PORTS+1)*NEXT_WIDTH-1:0] next_if_pop;
    reg  [NEXT_WIDTH-1:0]       after_no_pop_if_empty;
    reg  [NEXT_WIDTH-1:0]       after_no_pop_if_busy;
    reg  [NEXT_WIDTH-1:0]       after_pop_if_empty;
    reg  [NEXT_WIDTH-1:0]       after_pop_if_busy;
    reg  [NEXT_WIDTH-1:0]       count_empty_next;
    reg  [ORDER_CNT_WIDTH-1:0]  count_candidate;
    reg                         count_matches;
    integer                     join_count_idx;
    integer                     count_value_idx;
    integer                     pop_value_idx;
    integer                     count_bit_idx;
    always @* begin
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
        after_no_pop_if_empty = {NEXT_WIDTH{1'b0}};
        after_no_pop_if_busy  = {NEXT_WIDTH{1'b0}};
        after_pop_if_empty    = {NEXT_WIDTH{1'b0}};
        after_pop_if_busy     = {NEXT_WIDTH{1'b0}};
        for (join_count_idx = 0; join_count_idx <= LSU_PORTS; join_count_idx = join_count_idx + 1) begin
            after_no_pop_if_empty = after_no_pop_if_empty |
                ({NEXT_WIDTH{join_cnt_onehot_if_empty[join_count_idx]}} & next_if_no_pop[join_count_idx*NEXT_WIDTH +: NEXT_WIDTH]);
            after_no_pop_if_busy  = after_no_pop_if_busy |
                ({NEXT_WIDTH{join_cnt_onehot_if_busy[join_count_idx]}}  & next_if_no_pop[join_count_idx*NEXT_WIDTH +: NEXT_WIDTH]);
            after_pop_if_empty    = after_pop_if_empty |
                ({NEXT_WIDTH{join_cnt_onehot_if_empty[join_count_idx]}} & next_if_pop[join_count_idx*NEXT_WIDTH +: NEXT_WIDTH]);
            after_pop_if_busy     = after_pop_if_busy |
                ({NEXT_WIDTH{join_cnt_onehot_if_busy[join_count_idx]}}  & next_if_pop[join_count_idx*NEXT_WIDTH +: NEXT_WIDTH]);
        end
        if (ring_empty_q) count_empty_next = pop_from_head ? after_pop_if_empty : after_no_pop_if_empty;
        else              count_empty_next = pop_from_head ? after_pop_if_busy  : after_no_pop_if_busy;
    end
    reg  [LSU_PORTS-1:0]        first_join_if_empty;
    reg  [LSU_PORTS-1:0]        first_join_if_busy;
    reg  [PORT_IDX_WIDTH-1:0]   second_port;
    reg  [LSU_PORTS-1:0]        second_head_onehot;
    reg  [LSU_PORTS-1:0]        head_next;
    wire                        count_is_one;
    integer                     head_port_idx;
    integer                     second_place_idx;
    assign count_is_one = (order_count == {{(ORDER_CNT_WIDTH-1){1'b0}}, 1'b1});
    always @* begin
        for (head_port_idx = 0; head_port_idx < LSU_PORTS; head_port_idx = head_port_idx + 1) begin
            if (head_port_idx == 0) begin
                first_join_if_empty[head_port_idx] = join_prefix_if_empty[0];
                first_join_if_busy[head_port_idx]  = join_prefix_if_busy[0];
            end else begin
                first_join_if_empty[head_port_idx] = join_prefix_if_empty[head_port_idx*LSU_PORTS] & !join_prefix_if_empty[(head_port_idx-1)*LSU_PORTS];
                first_join_if_busy[head_port_idx]  = join_prefix_if_busy[head_port_idx*LSU_PORTS]  & !join_prefix_if_busy[(head_port_idx-1)*LSU_PORTS];
            end
        end
        second_port = {PORT_IDX_WIDTH{1'b0}};
        for (second_place_idx = 0; second_place_idx < ORDER_DEPTH; second_place_idx = second_place_idx + 1)
            second_port = second_port | ({PORT_IDX_WIDTH{order_read_onehot[second_place_idx]}} & order_port[(second_place_idx + 1) % ORDER_DEPTH]);
        for (head_port_idx = 0; head_port_idx < LSU_PORTS; head_port_idx = head_port_idx + 1)
            second_head_onehot[head_port_idx] = (second_port == head_port_idx[PORT_IDX_WIDTH-1:0]);
        if (rst)
            head_next = {LSU_PORTS{1'b0}};
        else if (ring_empty_q)
            head_next = first_join_if_empty;
        else if (pop_from_head)
            head_next = count_is_one ? first_join_if_busy : second_head_onehot;
        else
            head_next = head_onehot_q;
    end
    integer write_place_idx;
    always @(posedge clk) begin : ring_proc
        if (rst) begin
            order_read_onehot  <= {{(ORDER_DEPTH-1){1'b0}}, 1'b1};
            order_write_onehot <= {{(ORDER_DEPTH-1){1'b0}}, 1'b1};
        end else begin
            for (write_place_idx = 0; write_place_idx < ORDER_DEPTH; write_place_idx = write_place_idx + 1)
                if (ring_empty_q ? place_write_en_if_empty[write_place_idx] : place_write_en_if_busy[write_place_idx])
                    order_port[write_place_idx] <= ring_empty_q ? place_write_port_if_empty[write_place_idx*PORT_IDX_WIDTH +: PORT_IDX_WIDTH]
                                                                : place_write_port_if_busy[write_place_idx*PORT_IDX_WIDTH +: PORT_IDX_WIDTH];
            order_write_onehot <= ring_empty_q ? rotate_by_onehot(order_write_onehot, join_cnt_onehot_if_empty)
                                               : rotate_by_onehot(order_write_onehot, join_cnt_onehot_if_busy);
            if (pop_from_head)
                order_read_onehot <= order_read_next;
        end
        order_count   <= count_empty_next[ORDER_CNT_WIDTH-1:0];
        ring_empty_q  <= count_empty_next[ORDER_CNT_WIDTH];
        head_onehot_q <= head_next;
    end
    always @* order_read_next = rotate_left(order_read_onehot, 1);
endmodule
`default_nettype wire
`endif
