`ifndef L1D_PF3_FIFO_V
`define L1D_PF3_FIFO_V
`default_nettype none
module l1d_pf3_fifo #(
    parameter WIDTH = 79
) (
    input  wire             clk,
    input  wire             rst,
    input  wire [WIDTH-1:0] stage_data,
    input  wire             push_valid,
    input  wire             pop_en,
    output wire             head_valid,
    output wire [WIDTH-1:0] head_data
);
    reg  [4*WIDTH-1:0] entry_data_q;
    reg  [1:0]       wr_ptr_q;
    reg  [1:0]       rd_ptr_q;
    reg  [2:0]       used_cnt_q;
    wire                   full;
    wire                   push_accepted;
    wire                   pop_accepted;
    assign full       = (used_cnt_q == 3'd4);
    assign push_accepted    = push_valid & ~full;
    assign head_valid = (used_cnt_q != {3{1'b0}});
    assign pop_accepted     = pop_en & head_valid;
    assign head_data  = entry_data_q[rd_ptr_q*WIDTH +: WIDTH];
    always @(posedge clk) begin : entry_write_proc
        if (!full) begin
            entry_data_q[wr_ptr_q*WIDTH +: WIDTH] <= stage_data;
        end
    end
    always @(posedge clk) begin : ptr_cnt_proc
        if (rst) begin
            wr_ptr_q <= {2{1'b0}};
            rd_ptr_q <= {2{1'b0}};
            used_cnt_q  <= {3{1'b0}};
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
