`default_nettype none
`include "l1d_defines.vh"
module l1d_resp_merge #(
    `L1D_PARAMS,
    parameter EXTRA_WIDTH = 0
) (
    clk, rst,
    bank_response_valid, bank_response_packet, bank_response_fifo_free, bank_response_fifo_free_next,
    merged_response_valid, merged_response_packet, lsu_read_enable
);
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"
    localparam PACKET_WIDTH = RSP_WIDTH + EXTRA_WIDTH;
    input  wire                       clk;
    input  wire                       rst;
    input  wire [NUM_BANKS-1:0]       bank_response_valid;
    input  wire [NUM_BANKS*PACKET_WIDTH-1:0] bank_response_packet;
    output wire [NUM_BANKS*RSP_FREE_CNT_WIDTH-1:0] bank_response_fifo_free;
    output wire [NUM_BANKS*RSP_FREE_CNT_WIDTH-1:0] bank_response_fifo_free_next;
    output reg                        merged_response_valid;
    output reg  [PACKET_WIDTH-1:0]           merged_response_packet;
    input  wire                       lsu_read_enable;
    wire [NUM_BANKS-1:0]        fifo_empty;
    wire [NUM_BANKS-1:0]        fifo_full;
    wire [NUM_BANKS*PACKET_WIDTH-1:0] fifo_head_packet;
    wire [NUM_BANKS-1:0]        fifo_pop;
    wire [NUM_BANKS-1:0]        fifo_push;
    wire [NUM_BANKS-1:0]        head_valid;
    wire [NUM_BANKS-1:0]        bypass;
    wire output_load = !merged_response_valid || lsu_read_enable;
    wire [NUM_BANKS-1:0] gnt_onehot;
    wire [NUM_BANKS-1:0] wins_if_asking;
    reg  [BANK_WIDTH-1:0]    gnt_bank_idx;
    wire                 gnt_any = |head_valid;
    reg  [NUM_BANKS-1:1] turn_above_q;
    wire [NUM_BANKS-1:0] turn_above = {turn_above_q, 1'b0};
    genvar bank_idx;
    genvar rival_idx;
    generate
        for (bank_idx = 0; bank_idx < NUM_BANKS; bank_idx = bank_idx + 1) begin : g_grant
            wire [NUM_BANKS-1:0] beaten_by;
            for (rival_idx = 0; rival_idx < NUM_BANKS; rival_idx = rival_idx + 1) begin : g_rival
                if (rival_idx == bank_idx) begin : g_self
                    assign beaten_by[rival_idx] = 1'b0;
                end else if (rival_idx < bank_idx) begin : g_lower
                    assign beaten_by[rival_idx] = head_valid[rival_idx] & (turn_above[rival_idx] | ~turn_above[bank_idx]);
                end else begin : g_higher
                    assign beaten_by[rival_idx] = head_valid[rival_idx] & turn_above[rival_idx] & ~turn_above[bank_idx];
                end
            end
            assign wins_if_asking[bank_idx] = ~|beaten_by;
            assign gnt_onehot[bank_idx] = head_valid[bank_idx] & wins_if_asking[bank_idx];
        end
    endgenerate
    integer encode_bank_idx;
    always @* begin
        gnt_bank_idx = {BANK_WIDTH{1'b0}};
        for (encode_bank_idx = 0; encode_bank_idx < NUM_BANKS; encode_bank_idx = encode_bank_idx + 1)
            if (gnt_onehot[encode_bank_idx]) gnt_bank_idx = gnt_bank_idx | encode_bank_idx[BANK_WIDTH-1:0];
    end
    reg [NUM_BANKS-1:1] turn_above_next;
    integer turn_bit_idx;
    always @* begin
        turn_above_next = {(NUM_BANKS-1){1'b0}};
        for (turn_bit_idx = 1; turn_bit_idx < NUM_BANKS; turn_bit_idx = turn_bit_idx + 1)
            turn_above_next[turn_bit_idx] = |(gnt_onehot & ((1 << turn_bit_idx) - 1));
    end
    always @(posedge clk) begin
        if (rst)
            turn_above_q <= {(NUM_BANKS-1){1'b0}};
        else if (output_load && gnt_any)
            turn_above_q <= turn_above_next;
    end
    generate
        for (bank_idx = 0; bank_idx < NUM_BANKS; bank_idx = bank_idx + 1) begin : g_fifo
            l1d_fifo #(.WIDTH(PACKET_WIDTH), .DEPTH(RSP_FIFO_DEPTH), .CNT_WIDTH(RSP_FREE_CNT_WIDTH), .POP_LAST(1)) u_rsp_fifo (
                .clk        (clk),
                .rst        (rst),
                .push       (fifo_push[bank_idx]),
                .data_write (1'b1),
                .push_data  (bank_response_packet[bank_idx*PACKET_WIDTH +: PACKET_WIDTH]),
                .pop        (fifo_pop[bank_idx]),
                .front_data (fifo_head_packet[bank_idx*PACKET_WIDTH +: PACKET_WIDTH]),
                .empty      (fifo_empty[bank_idx]),
                .full       (fifo_full[bank_idx]),
                .used_slots (),
                .free_slots (bank_response_fifo_free[bank_idx*RSP_FREE_CNT_WIDTH +: RSP_FREE_CNT_WIDTH]),
                .free_slots_next ()
            );
            assign fifo_pop[bank_idx]  = output_load && !fifo_empty[bank_idx] && wins_if_asking[bank_idx];
            assign head_valid[bank_idx] = !fifo_empty[bank_idx] || bank_response_valid[bank_idx];
            assign bypass[bank_idx]    = fifo_empty[bank_idx] && output_load && wins_if_asking[bank_idx];
            assign fifo_push[bank_idx] = bank_response_valid[bank_idx] && !bypass[bank_idx];
        end
    endgenerate
    genvar credit_bank_idx;
    generate
        for (credit_bank_idx = 0; credit_bank_idx < NUM_BANKS; credit_bank_idx = credit_bank_idx + 1) begin : g_credit
            wire [RSP_FREE_CNT_WIDTH-1:0] free_now  = bank_response_fifo_free[credit_bank_idx*RSP_FREE_CNT_WIDTH +: RSP_FREE_CNT_WIDTH];
            wire [RSP_FREE_CNT_WIDTH-1:0] free_less = free_now - {{(RSP_FREE_CNT_WIDTH-1){1'b0}}, 1'b1};
            wire [RSP_FREE_CNT_WIDTH-1:0] free_more = free_now + {{(RSP_FREE_CNT_WIDTH-1){1'b0}}, 1'b1};
            wire              fifo_has_answer = !fifo_empty[credit_bank_idx];
            wire              room_for_push   = !fifo_full[credit_bank_idx];
            wire [RSP_FREE_CNT_WIDTH-1:0] free_if_grant_no_new  = (output_load && fifo_has_answer) ? free_more : free_now;
            wire [RSP_FREE_CNT_WIDTH-1:0] free_if_grant_new     = !room_for_push ? free_if_grant_no_new
                                                                : (output_load ? free_now : free_less);
            wire [RSP_FREE_CNT_WIDTH-1:0] free_if_no_grant_new  = !room_for_push ? free_now : free_less;
            wire              new_answer = bank_response_valid[credit_bank_idx];
            wire              granted    = wins_if_asking[credit_bank_idx];
            wire [RSP_FREE_CNT_WIDTH-1:0] free_if_grant    = new_answer ? free_if_grant_new    : free_if_grant_no_new;
            wire [RSP_FREE_CNT_WIDTH-1:0] free_if_no_grant = new_answer ? free_if_no_grant_new : free_now;
            assign bank_response_fifo_free_next[credit_bank_idx*RSP_FREE_CNT_WIDTH +: RSP_FREE_CNT_WIDTH] =
                  ({RSP_FREE_CNT_WIDTH{ granted}} & free_if_grant)
                | ({RSP_FREE_CNT_WIDTH{!granted}} & free_if_no_grant);
        end
    endgenerate
    wire                   load_packet = !rst && output_load;
    wire                   hold_packet = !rst && !(output_load && gnt_any);
    reg [PACKET_WIDTH-1:0] next_packet;
    integer          select_bank_idx;
    reg              pick_new;
    reg              pick_old;
    always @* begin
        next_packet = {PACKET_WIDTH{hold_packet}} & merged_response_packet;
        for (select_bank_idx = 0; select_bank_idx < NUM_BANKS; select_bank_idx = select_bank_idx + 1) begin
            pick_new = load_packet && bank_response_valid[select_bank_idx] && fifo_empty[select_bank_idx] && wins_if_asking[select_bank_idx];
            pick_old = load_packet && !fifo_empty[select_bank_idx] && wins_if_asking[select_bank_idx];
            next_packet = next_packet | ({PACKET_WIDTH{pick_new}} & bank_response_packet[select_bank_idx*PACKET_WIDTH +: PACKET_WIDTH])
                                      | ({PACKET_WIDTH{pick_old}} & fifo_head_packet[select_bank_idx*PACKET_WIDTH +: PACKET_WIDTH]);
        end
    end
    always @(posedge clk) begin
        merged_response_packet <= next_packet;
        if (rst)
            merged_response_valid <= 1'b0;
        else if (output_load)
            merged_response_valid <= gnt_any;
    end
endmodule
`default_nettype wire
