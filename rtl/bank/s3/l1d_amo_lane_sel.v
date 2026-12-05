`ifndef L1D_AMO_LANE_SEL_V
`define L1D_AMO_LANE_SEL_V
`default_nettype none
module l1d_amo_lane_sel #(
    parameter LINE_BYTES   = 64,
    parameter WORD_BYTES   = 8,
    parameter OFFSET_WIDTH = $clog2(LINE_BYTES)
) (
    input  wire [LINE_BYTES-1:0]             byte_en,
    input  wire [OFFSET_WIDTH-1:0]           byte_offset,
    output reg  [LINE_BYTES*WORD_BYTES-1:0]  lane_sel
);
    localparam WORD_LOW_WIDTH = $clog2(WORD_BYTES);
    wire [WORD_LOW_WIDTH-1:0]              low_offset  = byte_offset[WORD_LOW_WIDTH-1:0];
    wire [OFFSET_WIDTH-WORD_LOW_WIDTH-1:0] word_index  = byte_offset[OFFSET_WIDTH-1:WORD_LOW_WIDTH];
    integer line_byte_idx;
    integer word_byte_idx;
    reg     in_low_word;
    reg     in_high_word;
    always @* begin : lane_sel_proc
        for (line_byte_idx = 0; line_byte_idx < LINE_BYTES; line_byte_idx = line_byte_idx + 1) begin
            in_low_word  = (word_index == (line_byte_idx / WORD_BYTES))
                         && ((line_byte_idx % WORD_BYTES) >= low_offset);
            in_high_word = ((line_byte_idx / WORD_BYTES) > 0)
                         && (word_index == (line_byte_idx / WORD_BYTES) - 1)
                         && ((line_byte_idx % WORD_BYTES) <  low_offset);
            for (word_byte_idx = 0; word_byte_idx < WORD_BYTES; word_byte_idx = word_byte_idx + 1)
                lane_sel[line_byte_idx*WORD_BYTES + word_byte_idx] = byte_en[line_byte_idx] && (in_low_word || in_high_word)
                    && (word_byte_idx == ((line_byte_idx % WORD_BYTES) + WORD_BYTES - low_offset) % WORD_BYTES);
        end
    end
endmodule
`default_nettype wire
`endif
