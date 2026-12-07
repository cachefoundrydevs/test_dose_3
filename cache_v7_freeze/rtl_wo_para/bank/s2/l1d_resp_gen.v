`default_nettype none
module l1d_resp_gen (
    input  wire [511:0]       source_block,
    input  wire [5:0]            byte_offset,
    input  wire [1:0]    access_size,
    output reg  [63:0] load_data
);
    wire [511:0] shifted_block = source_block >> {byte_offset, 3'b000};
    integer byte_idx;
    integer access_bytes;
    always @* begin
        access_bytes = 1 << access_size;
        for (byte_idx = 0; byte_idx < 8; byte_idx = byte_idx + 1)
            load_data[byte_idx*8 +: 8] = (byte_idx < access_bytes) ? shifted_block[byte_idx*8 +: 8] : 8'h00;
    end
endmodule
`default_nettype wire
