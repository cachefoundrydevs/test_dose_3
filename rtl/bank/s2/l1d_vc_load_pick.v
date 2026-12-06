`ifndef L1D_VC_LOAD_PICK_V
`define L1D_VC_LOAD_PICK_V
`default_nettype none
module l1d_vc_load_pick #(
    parameter BLOCK_BYTES      = 64,
    parameter WRITE_DATA_WIDTH = 64
) (
    input  wire [BLOCK_BYTES*8-1:0]                     source_block,
    input  wire [(WRITE_DATA_WIDTH/8)*BLOCK_BYTES-1:0]  byte_sel,
    output reg  [WRITE_DATA_WIDTH-1:0]                  load_data
);
    localparam LOAD_DATA_BYTES = WRITE_DATA_WIDTH / 8;
    integer out_byte_idx;
    integer line_byte_idx;
    always @* begin : pick_proc
        load_data = {WRITE_DATA_WIDTH{1'b0}};
        for (out_byte_idx = 0; out_byte_idx < LOAD_DATA_BYTES; out_byte_idx = out_byte_idx + 1)
            for (line_byte_idx = 0; line_byte_idx < BLOCK_BYTES; line_byte_idx = line_byte_idx + 1)
                load_data[out_byte_idx*8 +: 8] = load_data[out_byte_idx*8 +: 8] |
                    ({8{byte_sel[out_byte_idx*BLOCK_BYTES + line_byte_idx]}} & source_block[line_byte_idx*8 +: 8]);
    end
endmodule
`default_nettype wire
`endif
