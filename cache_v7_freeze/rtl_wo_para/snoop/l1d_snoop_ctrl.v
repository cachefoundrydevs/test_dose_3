`default_nettype none
`include "l1d_defines.vh"
module l1d_snoop_ctrl #(
    parameter BANK_ID       = 0
) (
    clk, rst,
    snoop_request_valid, snoop_request_sid, snoop_request_addr, snoop_request_invalidate, snoop_request_ready,
    bank_snoop_valid, bank_snoop_line_addr, bank_snoop_invalidate, bank_snoop_ready,
    bank_snoop_response_valid, bank_snoop_response_packet, bank_snoop_response_fifo_free,
    snoop_response_valid, snoop_response_ready, snoop_response_sid, snoop_response_dirty, snoop_response_data
);
    `include "l1d_encodings.vh"
    input  wire                     clk;
    input  wire                     rst;
    input  wire                     snoop_request_valid;
    input  wire [2:0] snoop_request_sid;
    input  wire [63:0]    snoop_request_addr;
    input  wire                     snoop_request_invalidate;
    output wire                     snoop_request_ready;
    output wire                     bank_snoop_valid;
    output wire [57:0] bank_snoop_line_addr;
    output wire                     bank_snoop_invalidate;
    input  wire                     bank_snoop_ready;
    input  wire                     bank_snoop_response_valid;
    input  wire [571:0] bank_snoop_response_packet;
    output wire [1:0] bank_snoop_response_fifo_free;
    output reg                      snoop_response_valid;
    input  wire                     snoop_response_ready;
    output reg  [2:0] snoop_response_sid;
    output wire                     snoop_response_dirty;
    output wire [511:0]    snoop_response_data;
    wire                  snoop_enabled;
    wire                  bank_snoop_valid_int;
    wire                  snoop_accept;
    reg  [1:0]                   table_valid_q;
    reg  [115:0]   table_line_q;
    reg  [5:0]     table_sid_q;
    reg  [3:0] table_older_q;
    reg  [1:0]  table_free_onehot;
    reg  [1:0]  table_new_line_match;
    reg  [1:0]  table_answer_match;
    reg  [1:0]  table_retire;
    reg  [2:0]      answer_sid;
    reg                           free_seen;
    wire [57:0]    answer_line_addr;
    integer                       scan_entry_idx;
    integer                       update_entry_idx;
    wire                           answer_fifo_empty;
    wire [571:0]       answer_fifo_front;
    wire                           answer_fifo_pop;
    wire [2:0]       sid_fifo_front;
    wire                           output_load;
    wire                           answer_waiting;
    wire [1:0] answer_fifo_free_slots_next_unused;
    wire [1:0] sid_fifo_free_slots_unused;
    wire [1:0] sid_fifo_free_slots_next_unused;
    reg                      answer_dirty_q;
    reg  [511:0]    answer_data_q;
    assign snoop_enabled         = (1 != 0);
    assign bank_snoop_valid_int  = snoop_enabled && snoop_request_valid;
    assign snoop_accept          = bank_snoop_valid_int && bank_snoop_ready;
    assign bank_snoop_valid      = bank_snoop_valid_int;
    assign bank_snoop_line_addr  = snoop_request_addr[6 +: 58];
    assign bank_snoop_invalidate = snoop_request_invalidate;
    assign snoop_request_ready   = snoop_enabled && bank_snoop_ready;
    assign answer_line_addr = bank_snoop_response_packet[512 +: 58];
    always @* begin : table_scan_proc
        table_free_onehot    = {2{1'b0}};
        table_new_line_match = {2{1'b0}};
        table_answer_match   = {2{1'b0}};
        table_retire         = {2{1'b0}};
        answer_sid           = {3{1'b0}};
        free_seen            = 1'b0;
        for (scan_entry_idx = 0; scan_entry_idx < 2; scan_entry_idx = scan_entry_idx + 1) begin
            table_free_onehot[scan_entry_idx] = !table_valid_q[scan_entry_idx] && !free_seen;
            free_seen = free_seen || !table_valid_q[scan_entry_idx];
            table_new_line_match[scan_entry_idx] = table_valid_q[scan_entry_idx] &&
                (table_line_q[scan_entry_idx*58 +: 58] == bank_snoop_line_addr);
            table_answer_match[scan_entry_idx] = table_valid_q[scan_entry_idx] &&
                (table_line_q[scan_entry_idx*58 +: 58] == answer_line_addr) &&
                !(|table_older_q[scan_entry_idx*2 +: 2]);
            table_retire[scan_entry_idx] = bank_snoop_response_valid && table_answer_match[scan_entry_idx];
            answer_sid = answer_sid |
                ({3{table_answer_match[scan_entry_idx]}} & table_sid_q[scan_entry_idx*3 +: 3]);
        end
    end
    always @(posedge clk) begin : table_update_proc
        if (rst) begin
            table_valid_q <= {2{1'b0}};
            table_older_q <= {4{1'b0}};
        end else begin
            for (update_entry_idx = 0; update_entry_idx < 2; update_entry_idx = update_entry_idx + 1) begin
                if (snoop_accept && table_free_onehot[update_entry_idx]) begin
                    table_valid_q[update_entry_idx] <= 1'b1;
                    table_line_q[update_entry_idx*58 +: 58] <= bank_snoop_line_addr;
                    table_sid_q[update_entry_idx*3 +: 3]      <= snoop_request_sid;
                    table_older_q[update_entry_idx*2 +: 2]
                        <= table_new_line_match & ~table_retire;
                end else begin
                    if (table_retire[update_entry_idx]) begin
                        table_valid_q[update_entry_idx] <= 1'b0;
                    end
                    table_older_q[update_entry_idx*2 +: 2]
                        <= table_older_q[update_entry_idx*2 +: 2] & ~table_retire;
                end
            end
        end
    end
    assign output_load     = !snoop_response_valid || snoop_response_ready;
    assign answer_waiting  = !answer_fifo_empty;
    assign answer_fifo_pop = output_load && answer_waiting;
    l1d_fifo #(.WIDTH(572), .DEPTH(2), .CNT_WIDTH(2), .POP_LAST(1)) u_answer_fifo (
        .clk             (clk),
        .rst             (rst),
        .push            (bank_snoop_response_valid),
        .data_write      (bank_snoop_response_valid),
        .push_data       (bank_snoop_response_packet),
        .pop             (answer_fifo_pop),
        .front_data      (answer_fifo_front),
        .empty           (answer_fifo_empty),
        .full            (),
        .used_slots      (),
        .free_slots      (bank_snoop_response_fifo_free),
        .free_slots_next (answer_fifo_free_slots_next_unused)
    );
    l1d_fifo #(.WIDTH(3), .DEPTH(2), .CNT_WIDTH(2), .POP_LAST(1)) u_sid_fifo (
        .clk             (clk),
        .rst             (rst),
        .push            (bank_snoop_response_valid),
        .data_write      (bank_snoop_response_valid),
        .push_data       (answer_sid),
        .pop             (answer_fifo_pop),
        .front_data      (sid_fifo_front),
        .empty           (),
        .full            (),
        .used_slots      (),
        .free_slots      (sid_fifo_free_slots_unused),
        .free_slots_next (sid_fifo_free_slots_next_unused)
    );
    always @(posedge clk) begin : answer_register_proc
        if (rst) begin
            snoop_response_valid <= 1'b0;
            answer_dirty_q       <= 1'b0;
            answer_data_q        <= {512{1'b0}};
            snoop_response_sid   <= {3{1'b0}};
        end else if (output_load) begin
            snoop_response_valid <= answer_waiting;
            if (answer_waiting) begin
                answer_dirty_q     <= answer_fifo_front[570];
                answer_data_q      <= answer_fifo_front[0 +: 512];
                snoop_response_sid <= sid_fifo_front;
            end
        end
    end
    assign snoop_response_dirty = answer_dirty_q;
    assign snoop_response_data  = answer_data_q;
endmodule
`default_nettype wire
