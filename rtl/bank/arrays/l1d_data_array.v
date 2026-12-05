`ifndef L1D_DATA_ARRAY_V
`define L1D_DATA_ARRAY_V
`default_nettype none
`include "l1d_defines.vh"
module l1d_data_array #(
    parameter SETS       = 64,
    parameter WAYS       = 4,
    parameter CODED_LINE_WIDTH     = 576,
    parameter INDEX_WIDTH    = $clog2(SETS),
    parameter WAY_WIDTH      = (WAYS > 1) ? $clog2(WAYS) : 1
) (
    input  wire                     clk,
    input  wire                     read_enable,
    input  wire [INDEX_WIDTH-1:0]       read_set_index,
    input  wire                     write_enable,
    input  wire [WAY_WIDTH-1:0]         write_way,
    input  wire [WAYS-1:0]          write_way_onehot,
    input  wire [INDEX_WIDTH-1:0]       write_set_index,
    input  wire [WAYS*CODED_LINE_WIDTH-1:0]   write_words_flat,
    output wire [WAYS*CODED_LINE_WIDTH-1:0]   read_words_flat
);
    genvar way_idx;
    generate
        for (way_idx = 0; way_idx < WAYS; way_idx = way_idx + 1) begin : g_way
            wire way_wr;
            assign way_wr = write_enable && write_way_onehot[way_idx];
            l1d_sram_tdp #(
                .DEPTH  (SETS),
                .COLUMN_WIDTH  (CODED_LINE_WIDTH),
                .NUM_COLUMNS (1),
                .ROW_ADDR_WIDTH (INDEX_WIDTH),
                .PORT_A_WRITES (0)
            ) u_way_line_sram (
                .clk     (clk),
                .port_a_en    (read_enable),
                .port_a_wr_en    (1'b0),
                .port_a_addr  (read_set_index),
                .port_a_wr_data ({CODED_LINE_WIDTH{1'b0}}),
                .port_a_rd_data (read_words_flat[way_idx*CODED_LINE_WIDTH +: CODED_LINE_WIDTH]),
                .port_b_en    (way_wr),
                .port_b_wr_en    (way_wr),
                .port_b_addr  (write_set_index),
                .port_b_wr_data (write_words_flat[way_idx*CODED_LINE_WIDTH +: CODED_LINE_WIDTH]),
                .port_b_rd_data ()
            );
        end
    endgenerate
endmodule
`default_nettype wire
`endif
