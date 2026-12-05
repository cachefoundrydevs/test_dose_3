`ifndef L2_DOC_UART_PRINT_V
`define L2_DOC_UART_PRINT_V
`default_nettype none
module l2_doc_uart_print #(
    parameter [63:0] UART_ADDR = 64'h10001000,
    parameter        PF_ON     = 1
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        valid,
    input  wire        cacheable,
    input  wire        is_write,
    input  wire [63:0] addr,
    input  wire [63:0] data
);
`ifndef SYNTHESIS
    integer     cycles_since_first;
    integer     cycles_since_last;
    integer     chars_printed;
    reg         divisor_open;
    reg         seen_first;
    wire        uart_store;
    assign uart_store = valid && !cacheable && is_write;
    always @(posedge clk) begin : print_proc
        if (rst) begin
            cycles_since_first <= 0;
            cycles_since_last  <= 0;
            chars_printed      <= 0;
            divisor_open       <= 1'b0;
            seen_first         <= 1'b0;
        end else begin
            if (seen_first) begin
                cycles_since_first <= cycles_since_first + 1;
            end
            cycles_since_last <= cycles_since_last + 1;
            if (uart_store && (addr == UART_ADDR + 64'd12)) begin
                divisor_open <= data[7];
            end
            if (uart_store && (addr == UART_ADDR) && !divisor_open) begin
                chars_printed <= chars_printed + 1;
                seen_first    <= 1'b1;
                if (data[7:0] == 8'd10) begin
                    $display("[UART pf=%0d] char %2d <LF>  cycle %0d (+%0d)", PF_ON, chars_printed + 1,
                             seen_first ? cycles_since_first + 1 : 0, seen_first ? cycles_since_last + 1 : 0);
                end else begin
                    $display("[UART pf=%0d] char %2d '%c'  cycle %0d (+%0d)", PF_ON, chars_printed + 1, data[7:0],
                             seen_first ? cycles_since_first + 1 : 0, seen_first ? cycles_since_last + 1 : 0);
                end
                cycles_since_last <= 0;
            end
        end
    end
`endif
endmodule
`default_nettype wire
`endif
