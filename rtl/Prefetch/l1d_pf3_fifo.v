`ifndef L1D_PF3_FIFO_V
`define L1D_PF3_FIFO_V
`default_nettype none
module l1d_pf3_fifo #(
    parameter WIDTH = 79,
    parameter DEPTH = 4
) (
    input  wire             clk,
    input  wire             rst,
    input  wire [WIDTH-1:0] stage_data,
    input  wire             push_valid,
    input  wire             pop_en,
    output wire             head_valid,
    output wire [WIDTH-1:0] head_data
);
    localparam PTR_WIDTH = $clog2(DEPTH);
    localparam CNT_WIDTH = $clog2(DEPTH + 1);
    localparam [CNT_WIDTH-1:0] DEPTH_AT_CNT_WIDTH = DEPTH;
    localparam LOW_WIDTH  = WIDTH / 2;
    localparam HIGH_WIDTH = WIDTH - LOW_WIDTH;
    localparam [DEPTH-1:0] SLOT_ZERO = 1;
    reg  [DEPTH*LOW_WIDTH-1:0]  entry_low_q;
    reg  [DEPTH*HIGH_WIDTH-1:0] entry_high_q;
    reg  [DEPTH-1:0]       write_slot_q;
    reg  [DEPTH-1:0]       write_slot_n_q;
    reg  [DEPTH-1:0]       write_slot_next;
    reg  [PTR_WIDTH-1:0]   wr_ptr_next;
    reg  [CNT_WIDTH-1:0]   used_cnt_next;
    reg  [PTR_WIDTH-1:0]       wr_ptr_q;
    reg  [PTR_WIDTH-1:0]       rd_ptr_q;
    reg  [CNT_WIDTH-1:0]       used_cnt_q;
    wire                   full;
    wire                   push_accepted;
    wire                   pop_accepted;
    assign full       = (used_cnt_q == DEPTH_AT_CNT_WIDTH);
    assign push_accepted    = push_valid & ~full;
    assign head_valid = (used_cnt_q != {CNT_WIDTH{1'b0}});
    assign pop_accepted     = pop_en & head_valid;
    assign head_data  = {entry_high_q[rd_ptr_q*HIGH_WIDTH +: HIGH_WIDTH],
                         entry_low_q[rd_ptr_q*LOW_WIDTH +: LOW_WIDTH]};
    always @(posedge clk) begin : entry_write_proc
        integer slot_idx;
        for (slot_idx = 0; slot_idx < DEPTH; slot_idx = slot_idx + 1) begin
            if (write_slot_q[slot_idx]) begin
                entry_low_q[slot_idx*LOW_WIDTH +: LOW_WIDTH] <= stage_data[LOW_WIDTH-1:0];
            end
            if (!write_slot_n_q[slot_idx]) begin
                entry_high_q[slot_idx*HIGH_WIDTH +: HIGH_WIDTH] <= stage_data[WIDTH-1:LOW_WIDTH];
            end
        end
    end
    always @* begin : write_slot_next_proc
        integer slot_idx;
        reg [PTR_WIDTH-1:0] slot_number;
        wr_ptr_next   = wr_ptr_q + {{(PTR_WIDTH-1){1'b0}}, push_accepted};
        used_cnt_next = used_cnt_q;
        if (push_accepted && !pop_accepted) begin
            used_cnt_next = used_cnt_q + 1'b1;
        end
        else if (!push_accepted && pop_accepted) begin
            used_cnt_next = used_cnt_q - 1'b1;
        end
        for (slot_idx = 0; slot_idx < DEPTH; slot_idx = slot_idx + 1) begin
            slot_number = slot_idx[PTR_WIDTH-1:0];
            write_slot_next[slot_idx] = (wr_ptr_next == slot_number)
                                      & (used_cnt_next != DEPTH_AT_CNT_WIDTH);
        end
    end
    always @(posedge clk) begin : write_slot_proc
        if (rst) begin
            write_slot_q   <= SLOT_ZERO;
            write_slot_n_q <= ~SLOT_ZERO;
        end
        else begin
            write_slot_q   <= write_slot_next;
            write_slot_n_q <= ~write_slot_next;
        end
    end
    always @(posedge clk) begin : ptr_cnt_proc
        if (rst) begin
            wr_ptr_q <= {PTR_WIDTH{1'b0}};
            rd_ptr_q <= {PTR_WIDTH{1'b0}};
            used_cnt_q  <= {CNT_WIDTH{1'b0}};
        end
        else begin
            if (push_accepted) begin
                wr_ptr_q <= wr_ptr_q + 1'b1;
            end
            if (pop_accepted) begin
                rd_ptr_q <= rd_ptr_q + 1'b1;
            end
            if (push_accepted && !pop_accepted) begin
                used_cnt_q <= used_cnt_q + 1'b1;
            end
            else if (!push_accepted && pop_accepted) begin
                used_cnt_q <= used_cnt_q - 1'b1;
            end
        end
    end
endmodule
`default_nettype wire
`endif
