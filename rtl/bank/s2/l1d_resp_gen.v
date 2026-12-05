`default_nettype none
module l1d_resp_gen #(
    parameter BLOCK_BYTES         = 64,
    parameter WRITE_DATA_WIDTH = 64,
    parameter ACCESS_SIZE_WIDTH    = 2,
    parameter OFFSET_WIDTH            = $clog2(BLOCK_BYTES)
) (
    input  wire [BLOCK_BYTES*8-1:0]       source_block,
    input  wire [OFFSET_WIDTH-1:0]            byte_offset,
    input  wire [ACCESS_SIZE_WIDTH-1:0]    access_size,
    output reg  [WRITE_DATA_WIDTH-1:0] load_data
);
    localparam LOAD_DATA_BYTES = WRITE_DATA_WIDTH / 8;
    wire [BLOCK_BYTES*8-1:0] shifted_block = source_block >> {byte_offset, 3'b000};
    integer byte_idx;
    integer access_bytes;
    always @* begin
        access_bytes = 1 << access_size;
        for (byte_idx = 0; byte_idx < LOAD_DATA_BYTES; byte_idx = byte_idx + 1)
            load_data[byte_idx*8 +: 8] = (byte_idx < access_bytes) ? shifted_block[byte_idx*8 +: 8] : 8'h00;
    end
endmodule
`default_nettype wire
