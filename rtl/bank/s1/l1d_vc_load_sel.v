`ifndef L1D_VC_LOAD_SEL_V
`define L1D_VC_LOAD_SEL_V
`default_nettype none
module l1d_vc_load_sel #(
    parameter BLOCK_BYTES       = 64,
    parameter WRITE_DATA_WIDTH  = 64,
    parameter ACCESS_SIZE_WIDTH = 2,
    parameter OFFSET_WIDTH      = $clog2(BLOCK_BYTES)
) (
    input  wire [OFFSET_WIDTH-1:0]                      byte_offset,
    input  wire [ACCESS_SIZE_WIDTH-1:0]                 access_size,
    output reg  [(WRITE_DATA_WIDTH/8)*BLOCK_BYTES-1:0]  byte_sel
);
    localparam LOAD_DATA_BYTES = WRITE_DATA_WIDTH / 8;
    integer out_byte_idx;
    integer line_byte_idx;
    integer access_bytes;
    always @* begin : byte_sel_proc
        access_bytes = 1 << access_size;
        for (out_byte_idx = 0; out_byte_idx < LOAD_DATA_BYTES; out_byte_idx = out_byte_idx + 1)
            for (line_byte_idx = 0; line_byte_idx < BLOCK_BYTES; line_byte_idx = line_byte_idx + 1)
                byte_sel[out_byte_idx*BLOCK_BYTES + line_byte_idx] =
                    (line_byte_idx == byte_offset + out_byte_idx) && (out_byte_idx < access_bytes);
    end
endmodule
`default_nettype wire
`endif
