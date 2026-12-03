// ============================================================================
// l1d_sram_tdp.v  -  TRUE DUAL-PORT SRAM model (two independent ports, A and B)
// ============================================================================
// cache_v2_bank_pipe (2026-11-03, user decision: "keep the memory as true dual port so we can solve simultaneous read
// and write from two stages"). Both ports can read or write in every cycle. The bank uses port A for the reads
// launched at the grant (Stage G) and port B for the writes of Stage 2 (store bytes, refill line, refill tag), so a
// read and a write happen in the same cycle.
//
// Timing of each port (as l1d_sram_sp): address / enable in cycle X, read data from the port's own output register in
// X+1. A port that writes also updates its own read register with the OLD contents (read-first).
//
// SAME ADDRESS ON BOTH PORTS IN ONE CYCLE (A reads, B writes): A returns the OLD data (read-first; a real macro may
// return undefined data). The bank never uses that data: a CPU request issued in that cycle to the line being written
// is cancelled in Stage R and retried (l1d_bank.v, last_write_hit), and line readers (snoop, refill, flush/clean) are not
// granted while a store write is pending. Two writes to one address in one cycle never happen (only port B writes).
//
// PORTS
//   port_a_en, port_a_wr_en[NUM_COLUMNS], port_a_addr, port_a_wr_data, port_a_rd_data    port A (the bank: reads only)
//   port_b_en, port_b_wr_en[NUM_COLUMNS], port_b_addr, port_b_wr_data, port_b_rd_data    port B (the bank: writes only)
//
// PARAMETER PORT_A_WRITES (Step 5, 2026-12-03, Superlint BLK_NO_RCHB #14), default 1:
//   1 = port A can write (the full true dual-port model, as before);
//   0 = port A only reads: no port A write logic is built, and port_a_wr_en / port_a_wr_data are
//       unread inputs (kept so the port list stays the same). l1d_data_array and l1d_tag_array pass 0:
//       they tie port_a_wr_en to 0, so their port A write loop could never fire. Same function.
//   Each build has ONE always block that holds both ports, so memory keeps a single writer block
//   (memory inference); port_a_rd_data / port_b_rd_data are written only in the branch that is built.
// ============================================================================

`default_nettype none

module l1d_sram_tdp #(
    parameter DEPTH  = 64,
    parameter COLUMN_WIDTH  = 8,
    parameter NUM_COLUMNS = 64,
    parameter DATA_WIDTH = COLUMN_WIDTH * NUM_COLUMNS,
    parameter ROW_ADDR_WIDTH = (DEPTH > 1) ? $clog2(DEPTH) : 1,
    parameter PORT_A_WRITES = 1 // default 1: 1 = port A can write, 0 = port A only reads (no write logic built)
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
    // cache_for_synth 2026-12-01 (Genus VLOGPT-37, SYNTH_RULES S-5): this folder is for synthesis, so the simulation-only
    // "initial" block that cleared mem, port_a_rd_data and port_b_rd_data at time 0 is removed (synthesis ignored it anyway; a real flow
    // replaces this model with the SRAM macro), together with its loop variable i. The read / write logic below is unchanged.
    integer column_idx;                                           // loop variable: byte column 0 .. NUM_COLUMNS-1

    // Step 5 (2026-12-03): PORT_A_WRITES picks one of two builds of the same clocked block.
    generate
        if (PORT_A_WRITES != 0) begin : g_port_a_read_write
            // port A reads and writes, port B reads and writes: the always block as before Step 5, unchanged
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
            end // always (read and write on port A)
        end // if (PORT_A_WRITES != 0)
        else begin : g_port_a_read_only
            // port A only reads (its write loop is not built), port B reads and writes: the same always block
            // without the port A write loop; with port_a_wr_en tied to 0 that loop never wrote anything
            always @(posedge clk) begin
                if (port_a_en) begin
                    port_a_rd_data <= memory[port_a_addr];
                end
                if (port_b_en) begin
                    for (column_idx = 0; column_idx < NUM_COLUMNS; column_idx = column_idx + 1)
                        if (port_b_wr_en[column_idx]) memory[port_b_addr][column_idx*COLUMN_WIDTH +: COLUMN_WIDTH] <= port_b_wr_data[column_idx*COLUMN_WIDTH +: COLUMN_WIDTH];
                    port_b_rd_data <= memory[port_b_addr];
                end
            end // always (read only on port A)
        end // else (PORT_A_WRITES != 0)
    endgenerate

endmodule

`default_nettype wire
