`default_nettype none
module l1d_sram_tdp #(
    parameter DEPTH  = 64,
    parameter COLUMN_WIDTH  = 8,
    parameter NUM_COLUMNS = 64,
    parameter DATA_WIDTH = COLUMN_WIDTH * NUM_COLUMNS,
    parameter ROW_ADDR_WIDTH = (DEPTH > 1) ? $clog2(DEPTH) : 1,
    parameter PORT_A_WRITES = 1
) (
    input  wire              clk,
    input  wire              port_a_en,
    input  wire [NUM_COLUMNS-1:0] port_a_wr_en,
    input  wire [ROW_ADDR_WIDTH-1:0] port_a_addr,
    input  wire [DATA_WIDTH-1:0] port_a_wr_data,
    output reg  [DATA_WIDTH-1:0] port_a_rd_data,
    input  wire              port_b_en,
    input  wire [NUM_COLUMNS-1:0] port_b_wr_en,
    input  wire [ROW_ADDR_WIDTH-1:0] port_b_addr,
    input  wire [DATA_WIDTH-1:0] port_b_wr_data,
    output reg  [DATA_WIDTH-1:0] port_b_rd_data
);
    reg [DATA_WIDTH-1:0] memory [0:DEPTH-1];
    integer column_idx;
    generate
        if (PORT_A_WRITES != 0) begin : g_port_a_read_write
            always @(posedge clk) begin
                if (port_a_en) begin
                    for (column_idx = 0; column_idx < NUM_COLUMNS; column_idx = column_idx + 1)
                        if (port_a_wr_en[column_idx]) memory[port_a_addr][column_idx*COLUMN_WIDTH +: COLUMN_WIDTH] <= port_a_wr_data[column_idx*COLUMN_WIDTH +: COLUMN_WIDTH];
                    port_a_rd_data <= memory[port_a_addr];
                end
                if (port_b_en) begin
                    for (column_idx = 0; column_idx < NUM_COLUMNS; column_idx = column_idx + 1)
                        if (port_b_wr_en[column_idx]) memory[port_b_addr][column_idx*COLUMN_WIDTH +: COLUMN_WIDTH] <= port_b_wr_data[column_idx*COLUMN_WIDTH +: COLUMN_WIDTH];
                    port_b_rd_data <= memory[port_b_addr];
                end
            end
        end
        else begin : g_port_a_read_only
            always @(posedge clk) begin
                if (port_a_en) begin
                    port_a_rd_data <= memory[port_a_addr];
                end
                if (port_b_en) begin
                    for (column_idx = 0; column_idx < NUM_COLUMNS; column_idx = column_idx + 1)
                        if (port_b_wr_en[column_idx]) memory[port_b_addr][column_idx*COLUMN_WIDTH +: COLUMN_WIDTH] <= port_b_wr_data[column_idx*COLUMN_WIDTH +: COLUMN_WIDTH];
                    port_b_rd_data <= memory[port_b_addr];
                end
            end
        end
    endgenerate
endmodule
`default_nettype wire
