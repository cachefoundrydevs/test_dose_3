`ifndef L1D_PF3_MUX2_V
`define L1D_PF3_MUX2_V
`default_nettype none
module l1d_pf3_mux2 #(
    parameter WIDTH = 32
) (
    input  wire         sel,
    input  wire [WIDTH-1:0] value_if_sel,
    input  wire [WIDTH-1:0] value_if_not_sel,
    output wire [WIDTH-1:0] selected_value
);
    assign selected_value = sel ? value_if_sel : value_if_not_sel;
endmodule
`default_nettype wire
`endif
