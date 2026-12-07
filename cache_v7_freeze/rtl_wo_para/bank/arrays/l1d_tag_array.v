`default_nettype none
`include "l1d_defines.vh"
module l1d_tag_array (
    input  wire                   clk,
    input  wire                   read_enable,
    input  wire [5:0]     read_set_index,
    input  wire [3:0]        way_write_enable,
    input  wire [5:0]     write_set_index,
    input  wire [56:0]      write_word,
    output wire [227:0] read_words_flat
);
    genvar way_idx;
    generate
        for (way_idx = 0; way_idx < 4; way_idx = way_idx + 1) begin : g_way
            l1d_sram_tdp #(
                .DEPTH  (64),
                .COLUMN_WIDTH  (57),
                .NUM_COLUMNS (1),
                .ROW_ADDR_WIDTH (6),
                .PORT_A_WRITES (0)
            ) u_way_tag_sram (
                .clk     (clk),
                .port_a_en    (read_enable),
                .port_a_wr_en    (1'b0),
                .port_a_addr  (read_set_index),
                .port_a_wr_data ({57{1'b0}}),
                .port_a_rd_data (read_words_flat[way_idx*57 +: 57]),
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
