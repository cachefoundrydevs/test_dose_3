`default_nettype none
`include "l1d_defines.vh"
module l1d_tag_array #(
    parameter SETS    = 64,
    parameter WAYS    = 4,
    parameter CODED_TAG_WIDTH  = 57,
    parameter INDEX_WIDTH = $clog2(SETS)
) (
    input  wire                   clk,
    input  wire                   read_enable,
    input  wire [INDEX_WIDTH-1:0]     read_set_index,
    input  wire [WAYS-1:0]        way_write_enable,
    input  wire [INDEX_WIDTH-1:0]     write_set_index,
    input  wire [CODED_TAG_WIDTH-1:0]      write_word,
    output wire [WAYS*CODED_TAG_WIDTH-1:0] read_words_flat
);
    genvar way_idx;
    generate
        for (way_idx = 0; way_idx < WAYS; way_idx = way_idx + 1) begin : g_way
            l1d_sram_tdp #(
                .DEPTH  (SETS),
                .COLUMN_WIDTH  (CODED_TAG_WIDTH),
                .NUM_COLUMNS (1),
                .ROW_ADDR_WIDTH (INDEX_WIDTH),
                .PORT_A_WRITES (0)
            ) u_way_tag_sram (
                .clk     (clk),
                .port_a_en    (read_enable),
                .port_a_wr_en    (1'b0),
                .port_a_addr  (read_set_index),
                .port_a_wr_data ({CODED_TAG_WIDTH{1'b0}}),
                .port_a_rd_data (read_words_flat[way_idx*CODED_TAG_WIDTH +: CODED_TAG_WIDTH]),
                .port_b_en    (way_write_enable[way_idx]),
                .port_b_wr_en    (way_write_enable[way_idx]),
                .port_b_addr  (write_set_index),
                .port_b_wr_data (write_word),
                .port_b_rd_data ()
            );
        end
    endgenerate
endmodule
`default_nettype wire
