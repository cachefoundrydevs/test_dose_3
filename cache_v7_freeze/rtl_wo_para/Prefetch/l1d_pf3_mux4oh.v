`ifndef L1D_PF3_MUX4OH_V
`define L1D_PF3_MUX4OH_V
`default_nettype none
module l1d_pf3_mux4oh #(
    parameter WIDTH     = 32,
    parameter NUM_INPUTS = 4
) (
    input  wire [NUM_INPUTS-1:0] sel_onehot,
    input  wire [WIDTH-1:0] value_3,
    input  wire [WIDTH-1:0] value_2,
    input  wire [WIDTH-1:0] value_1,
    input  wire [WIDTH-1:0] value_0,
    output wire [WIDTH-1:0] selected_value
);
    assign selected_value = ({WIDTH{sel_onehot[3]}} & value_3) | ({WIDTH{sel_onehot[2]}} & value_2)
               | ({WIDTH{sel_onehot[1]}} & value_1) | ({WIDTH{sel_onehot[0]}} & value_0);
endmodule
`default_nettype wire
`endif
