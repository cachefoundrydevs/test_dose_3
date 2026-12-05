`default_nettype none
`include "l1d_defines.vh"
module l1d_snoop_ctrl #(
    `L1D_PARAMS,
    parameter SNP_SID_WIDTH = 3,
    parameter BANK_ID       = 0
) (
    clk, rst,
    snoop_request_valid, snoop_request_sid, snoop_request_addr, snoop_request_invalidate, snoop_request_ready,
    bank_snoop_valid, bank_snoop_line_addr, bank_snoop_invalidate, bank_snoop_ready,
    bank_snoop_response_valid, bank_snoop_response_packet, bank_snoop_response_fifo_free,
    snoop_response_valid, snoop_response_ready, snoop_response_sid, snoop_response_dirty, snoop_response_data
);
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"
    localparam ANSWER_FIFO_DEPTH = (SNP_RSP_FIFO_DEPTH < 2) ? 2 : SNP_RSP_FIFO_DEPTH;
    localparam SID_TABLE_ENTRIES = (SNP_BUF_DEPTH < 2) ? 2 : SNP_BUF_DEPTH;
    input  wire                     clk;
    input  wire                     rst;
    input  wire                     snoop_request_valid;
    input  wire [SNP_SID_WIDTH-1:0] snoop_request_sid;
    input  wire [ADDR_WIDTH-1:0]    snoop_request_addr;
    input  wire                     snoop_request_invalidate;
    output wire                     snoop_request_ready;
    output wire                     bank_snoop_valid;
    output wire [LINE_ADDR_WIDTH-1:0] bank_snoop_line_addr;
    output wire                     bank_snoop_invalidate;
    input  wire                     bank_snoop_ready;
    input  wire                     bank_snoop_response_valid;
    input  wire [SNP_RSP_WIDTH-1:0] bank_snoop_response_packet;
    output wire [SNP_RSP_FREE_CNT_WIDTH-1:0] bank_snoop_response_fifo_free;
    output reg                      snoop_response_valid;
    input  wire                     snoop_response_ready;
    output reg  [SNP_SID_WIDTH-1:0] snoop_response_sid;
    output wire                     snoop_response_dirty;
    output wire [LINE_WIDTH-1:0]    snoop_response_data;
    wire                  snoop_enabled;
    wire                  bank_snoop_valid_int;
    wire                  snoop_accept;
    reg  [SID_TABLE_ENTRIES-1:0]                   table_valid_q;
    reg  [SID_TABLE_ENTRIES*LINE_ADDR_WIDTH-1:0]   table_line_q;
    reg  [SID_TABLE_ENTRIES*SNP_SID_WIDTH-1:0]     table_sid_q;
    reg  [SID_TABLE_ENTRIES*SID_TABLE_ENTRIES-1:0] table_older_q;
    reg  [SID_TABLE_ENTRIES-1:0]  table_free_onehot;
    reg  [SID_TABLE_ENTRIES-1:0]  table_new_line_match;
    reg  [SID_TABLE_ENTRIES-1:0]  table_answer_match;
    reg  [SID_TABLE_ENTRIES-1:0]  table_retire;
    reg  [SNP_SID_WIDTH-1:0]      answer_sid;
    reg                           free_seen;
    wire [LINE_ADDR_WIDTH-1:0]    answer_line_addr;
    integer                       scan_entry_idx;
    integer                       update_entry_idx;
    wire                           answer_fifo_empty;
    wire [SNP_RSP_WIDTH-1:0]       answer_fifo_front;
    wire                           answer_fifo_pop;
    wire [SNP_SID_WIDTH-1:0]       sid_fifo_front;
    wire                           output_load;
    wire                           answer_waiting;
    wire [SNP_RSP_FREE_CNT_WIDTH-1:0] answer_fifo_free_slots_next_unused;
    wire [SNP_RSP_FREE_CNT_WIDTH-1:0] sid_fifo_free_slots_unused;
    wire [SNP_RSP_FREE_CNT_WIDTH-1:0] sid_fifo_free_slots_next_unused;
    reg                      answer_dirty_q;
    reg  [LINE_WIDTH-1:0]    answer_data_q;
    assign snoop_enabled         = (HAS_SNOOP != 0);
    assign bank_snoop_valid_int  = snoop_enabled && snoop_request_valid;
    assign snoop_accept          = bank_snoop_valid_int && bank_snoop_ready;
    assign bank_snoop_valid      = bank_snoop_valid_int;
    assign bank_snoop_line_addr  = snoop_request_addr[OFFSET_WIDTH +: LINE_ADDR_WIDTH];
    assign bank_snoop_invalidate = snoop_request_invalidate;
    assign snoop_request_ready   = snoop_enabled && bank_snoop_ready;
    assign answer_line_addr = bank_snoop_response_packet[SNP_RSP_LINE_ADDR_LSB +: LINE_ADDR_WIDTH];
    always @* begin : table_scan_proc
        table_free_onehot    = {SID_TABLE_ENTRIES{1'b0}};
        table_new_line_match = {SID_TABLE_ENTRIES{1'b0}};
        table_answer_match   = {SID_TABLE_ENTRIES{1'b0}};
        table_retire         = {SID_TABLE_ENTRIES{1'b0}};
        answer_sid           = {SNP_SID_WIDTH{1'b0}};
        free_seen            = 1'b0;
        for (scan_entry_idx = 0; scan_entry_idx < SID_TABLE_ENTRIES; scan_entry_idx = scan_entry_idx + 1) begin
            table_free_onehot[scan_entry_idx] = !table_valid_q[scan_entry_idx] && !free_seen;
            free_seen = free_seen || !table_valid_q[scan_entry_idx];
            table_new_line_match[scan_entry_idx] = table_valid_q[scan_entry_idx] &&
                (table_line_q[scan_entry_idx*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH] == bank_snoop_line_addr);
            table_answer_match[scan_entry_idx] = table_valid_q[scan_entry_idx] &&
                (table_line_q[scan_entry_idx*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH] == answer_line_addr) &&
                !(|table_older_q[scan_entry_idx*SID_TABLE_ENTRIES +: SID_TABLE_ENTRIES]);
            table_retire[scan_entry_idx] = bank_snoop_response_valid && table_answer_match[scan_entry_idx];
            answer_sid = answer_sid |
                ({SNP_SID_WIDTH{table_line_q[scan_entry_idx*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH] == answer_line_addr}}
                 & ({SNP_SID_WIDTH{table_valid_q[scan_entry_idx] && !(|table_older_q[scan_entry_idx*SID_TABLE_ENTRIES +: SID_TABLE_ENTRIES])}}
                    & table_sid_q[scan_entry_idx*SNP_SID_WIDTH +: SNP_SID_WIDTH]));
        end
    end
    always @(posedge clk) begin : table_update_proc
        if (rst) begin
            table_valid_q <= {SID_TABLE_ENTRIES{1'b0}};
            table_older_q <= {(SID_TABLE_ENTRIES*SID_TABLE_ENTRIES){1'b0}};
        end else begin
            for (update_entry_idx = 0; update_entry_idx < SID_TABLE_ENTRIES; update_entry_idx = update_entry_idx + 1) begin
                if (snoop_accept && table_free_onehot[update_entry_idx]) begin
                    table_valid_q[update_entry_idx] <= 1'b1;
                    table_line_q[update_entry_idx*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH] <= bank_snoop_line_addr;
                    table_sid_q[update_entry_idx*SNP_SID_WIDTH +: SNP_SID_WIDTH]      <= snoop_request_sid;
                    table_older_q[update_entry_idx*SID_TABLE_ENTRIES +: SID_TABLE_ENTRIES]
                        <= table_new_line_match & ~table_retire;
                end else begin
                    if (table_retire[update_entry_idx]) begin
                        table_valid_q[update_entry_idx] <= 1'b0;
                    end
                    table_older_q[update_entry_idx*SID_TABLE_ENTRIES +: SID_TABLE_ENTRIES]
                        <= table_older_q[update_entry_idx*SID_TABLE_ENTRIES +: SID_TABLE_ENTRIES] & ~table_retire;
                end
            end
        end
    end
    assign output_load     = !snoop_response_valid || snoop_response_ready;
    assign answer_waiting  = !answer_fifo_empty;
    assign answer_fifo_pop = output_load && answer_waiting;
    l1d_fifo #(.WIDTH(SNP_RSP_WIDTH), .DEPTH(ANSWER_FIFO_DEPTH), .CNT_WIDTH(SNP_RSP_FREE_CNT_WIDTH), .POP_LAST(1)) u_answer_fifo (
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
    l1d_fifo #(.WIDTH(SNP_SID_WIDTH), .DEPTH(ANSWER_FIFO_DEPTH), .CNT_WIDTH(SNP_RSP_FREE_CNT_WIDTH), .POP_LAST(1)) u_sid_fifo (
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
            answer_data_q        <= {LINE_WIDTH{1'b0}};
            snoop_response_sid   <= {SNP_SID_WIDTH{1'b0}};
        end else if (output_load) begin
            snoop_response_valid <= answer_waiting;
            if (answer_waiting) begin
                answer_dirty_q     <= answer_fifo_front[SNP_RSP_DIRTY_BIT];
                answer_data_q      <= answer_fifo_front[SNP_RSP_DATA_LSB +: LINE_WIDTH];
                snoop_response_sid <= sid_fifo_front;
            end
        end
    end
    assign snoop_response_dirty = answer_dirty_q;
    assign snoop_response_data  = answer_data_q;
endmodule
`default_nettype wire
