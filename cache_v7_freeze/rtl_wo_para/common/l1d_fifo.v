`default_nettype none
`include "l1d_defines.vh"
module l1d_fifo #(
    parameter WIDTH = 8,
    parameter DEPTH = 4,
    parameter CNT_WIDTH = $clog2(DEPTH + 1),
    parameter POP_LAST = 0
) (
    input  wire             clk,
    input  wire             rst,
    input  wire             push,
    input  wire [WIDTH-1:0] push_data,
    input  wire             data_write,
    input  wire             pop,
    output wire [WIDTH-1:0] front_data,
    output wire             empty,
    output wire             full,
    output wire [CNT_WIDTH-1:0] used_slots,
    output wire [CNT_WIDTH-1:0] free_slots,
    output wire [CNT_WIDTH-1:0] free_slots_next
);
    localparam [CNT_WIDTH-1:0] DEPTH_AT_CNT_WIDTH  = DEPTH;
    reg [WIDTH-1:0] entry_data [0:DEPTH-1];
    reg [DEPTH-1:0] wr_ptr_onehot;
    reg [DEPTH-1:0] rd_ptr_onehot;
    reg [DEPTH:0]   fill_level_onehot;
    wire            is_empty = fill_level_onehot[0];
    wire            is_full  = fill_level_onehot[DEPTH];
    reg [CNT_WIDTH-1:0] used_cnt;
    reg [CNT_WIDTH-1:0] free_cnt;
    integer write_slot_idx;
    integer read_slot_idx;
    integer level_idx;
    always @* begin
        used_cnt    = {CNT_WIDTH{1'b0}};
        free_cnt = {CNT_WIDTH{1'b0}};
        for (level_idx = 0; level_idx <= DEPTH; level_idx = level_idx + 1)
            if (fill_level_onehot[level_idx]) begin
                used_cnt    = used_cnt    | level_idx[CNT_WIDTH-1:0];
                free_cnt = free_cnt | (DEPTH_AT_CNT_WIDTH - level_idx[CNT_WIDTH-1:0]);
            end
    end
    wire push_accepted = push && !is_full;
    wire data_write_accepted = data_write && !is_full;
    wire pop_accepted  = pop  && !is_empty;
    wire [DEPTH:0] fill_level_pop_last;
    generate
        if (POP_LAST != 0) begin : g_pop_last
            wire [DEPTH:0] fill_level_if_no_pop = push_accepted ? (fill_level_onehot << 1) : fill_level_onehot;
            wire [DEPTH:0] fill_level_if_pop  = push_accepted ? fill_level_onehot : (fill_level_onehot >> 1);
            assign fill_level_pop_last = ({(DEPTH+1){pop_accepted}} & fill_level_if_pop) | ({(DEPTH+1){!pop_accepted}} & fill_level_if_no_pop);
        end else begin : g_pop_standard
            assign fill_level_pop_last = fill_level_onehot;
        end
    endgenerate
    always @(posedge clk) begin
        if (rst) begin
            wr_ptr_onehot   <= {{(DEPTH-1){1'b0}}, 1'b1};
            rd_ptr_onehot   <= {{(DEPTH-1){1'b0}}, 1'b1};
            fill_level_onehot     <= {{DEPTH{1'b0}}, 1'b1};
        end else begin
            if (push_accepted) begin
                wr_ptr_onehot <= (wr_ptr_onehot << 1) | (wr_ptr_onehot >> (DEPTH - 1));
            end
            if (pop_accepted)
                rd_ptr_onehot <= (rd_ptr_onehot << 1) | (rd_ptr_onehot >> (DEPTH - 1));
            if (POP_LAST != 0)
                fill_level_onehot <= fill_level_pop_last;
            else
                case ({push_accepted, pop_accepted})
                    2'b10:   fill_level_onehot <= fill_level_onehot << 1;
                    2'b01:   fill_level_onehot <= fill_level_onehot >> 1;
                    default: ;
                endcase
        end
    end
    always @(posedge clk) begin
        if (data_write_accepted) begin
            for (write_slot_idx = 0; write_slot_idx < DEPTH; write_slot_idx = write_slot_idx + 1)
                if (wr_ptr_onehot[write_slot_idx]) entry_data[write_slot_idx] <= push_data;
        end
    end
    wire [DEPTH*WIDTH-1:0] entry_data_flat;
    genvar slot_idx;
    generate
        for (slot_idx = 0; slot_idx < DEPTH; slot_idx = slot_idx + 1) begin : g_entry_flat
            assign entry_data_flat[slot_idx*WIDTH +: WIDTH] = entry_data[slot_idx];
        end
    endgenerate
    reg [WIDTH-1:0] front_entry;
    always @* begin
        front_entry = {WIDTH{1'b0}};
        for (read_slot_idx = 0; read_slot_idx < DEPTH; read_slot_idx = read_slot_idx + 1)
            front_entry = front_entry | (entry_data_flat[read_slot_idx*WIDTH +: WIDTH] & {WIDTH{rd_ptr_onehot[read_slot_idx]}});
    end
    assign front_data  = front_entry;
    assign empty       = is_empty;
    assign full        = is_full;
    assign used_slots  = used_cnt;
    assign free_slots  = free_cnt;
    reg [DEPTH:0]   fill_level_next;
    reg [CNT_WIDTH-1:0] free_cnt_next;
    integer         next_level_idx;
    always @* begin
        case ({push_accepted, pop_accepted})
            2'b10:   fill_level_next = fill_level_onehot << 1;
            2'b01:   fill_level_next = fill_level_onehot >> 1;
            default: fill_level_next = fill_level_onehot;
        endcase
        free_cnt_next = {CNT_WIDTH{1'b0}};
        for (next_level_idx = 0; next_level_idx <= DEPTH; next_level_idx = next_level_idx + 1)
            if (fill_level_next[next_level_idx]) free_cnt_next = free_cnt_next | (DEPTH_AT_CNT_WIDTH - next_level_idx[CNT_WIDTH-1:0]);
    end
    assign free_slots_next = free_cnt_next;
endmodule
`default_nettype wire
