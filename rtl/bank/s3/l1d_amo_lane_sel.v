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
    localparam WORDS_PER_LINE = LINE_BYTES / WORD_BYTES;
    wire [WORD_BYTES-1:0]     low_hot  = {WORD_BYTES{1'b0}} | (8'd1 << byte_offset[WORD_LOW_WIDTH-1:0]);
    wire [WORDS_PER_LINE-1:0] word_hot = {WORDS_PER_LINE{1'b0}} | (8'd1 << byte_offset[OFFSET_WIDTH-1:WORD_LOW_WIDTH]);
    integer line_byte_idx;
    integer word_byte_idx;
    integer lane_idx;
    integer word_idx;
    always @* begin : lane_sel_proc
        for (line_byte_idx = 0; line_byte_idx < LINE_BYTES; line_byte_idx = line_byte_idx + 1) begin
            lane_idx = line_byte_idx % WORD_BYTES;
            word_idx = line_byte_idx / WORD_BYTES;
            for (word_byte_idx = 0; word_byte_idx < WORD_BYTES; word_byte_idx = word_byte_idx + 1) begin
                if (word_byte_idx <= lane_idx)
                    lane_sel[line_byte_idx*WORD_BYTES + word_byte_idx] = byte_en[line_byte_idx] && word_hot[word_idx] && low_hot[lane_idx - word_byte_idx];
                else if (word_idx > 0)
                    lane_sel[line_byte_idx*WORD_BYTES + word_byte_idx] = byte_en[line_byte_idx] && word_hot[word_idx - 1] && low_hot[lane_idx - word_byte_idx + WORD_BYTES];
                else
                    lane_sel[line_byte_idx*WORD_BYTES + word_byte_idx] = 1'b0;
            end
        end
    end
endmodule
`default_nettype wire
`endif
