`default_nettype none
`include "l1d_defines.vh"
module l1d_data_array (
    input  wire                     clk,
    input  wire                     read_enable,
    input  wire [5:0]       read_set_index,
    input  wire                     write_enable,
    input  wire [1:0]         write_way,
    input  wire [3:0]          write_way_onehot,
    input  wire [5:0]       write_set_index,
    input  wire [575:0]        write_word,
    output wire [2303:0]   read_words_flat
);
    genvar way_idx;
    generate
        for (way_idx = 0; way_idx < 4; way_idx = way_idx + 1) begin : g_way
            wire way_wr;
            assign way_wr = write_enable && write_way_onehot[way_idx];
            l1d_sram_tdp #(
                .DEPTH  (64),
                .COLUMN_WIDTH  (576),
                .NUM_COLUMNS (1),
                .ROW_ADDR_WIDTH (6),
                .PORT_A_WRITES (0)
            ) u_way_line_sram (
                .clk     (clk),
                .port_a_en    (read_enable),
                .port_a_wr_en    (1'b0),
                .port_a_addr  (read_set_index),
                .port_a_wr_data ({576{1'b0}}),
                .port_a_rd_data (read_words_flat[way_idx*576 +: 576]),
                .port_b_en    (way_wr),
                .port_b_wr_en    (way_wr),
                .port_b_addr  (write_set_index),
                .port_b_wr_data (write_word),
                .port_b_rd_data ()
            );
        end
    endgenerate
endmodule
`default_nettype wire
