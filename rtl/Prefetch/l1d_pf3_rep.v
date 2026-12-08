`ifndef L1D_PF3_REP_V
`define L1D_PF3_REP_V
`default_nettype none
module l1d_pf3_rep #(
    parameter WIDTH       = 8,
    parameter HAS_RESET = 0,
    parameter HAS_LOAD_EN  = 0
) (
    input  wire         clk,
    input  wire         rst,
    input  wire         load_en,
    input  wire [WIDTH-1:0] stage_value,
    output reg  [WIDTH-1:0] copy_q
);
    always @(posedge clk) begin : copy_proc
        if ((HAS_RESET != 0) && rst) begin
            copy_q <= {WIDTH{1'b0}};
        end
        else if ((HAS_LOAD_EN == 0) || load_en) begin
            copy_q <= stage_value;
        end
    end
endmodule
`default_nettype wire
`endif
