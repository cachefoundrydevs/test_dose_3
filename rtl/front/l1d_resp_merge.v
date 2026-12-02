`default_nettype none
`include "l1d_defines.vh"
module l1d_resp_merge #(
    `L1D_PARAMS,
    parameter EXTRA_W = 0
) (
    clk, rst,
    bank_response_valid, bank_response_packet, bank_response_fifo_free, bank_response_fifo_free_next,
    merged_response_valid, merged_response_packet, lsu_read_enable
);
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"
    localparam PKT_W = RESP_W + EXTRA_W;
    input  wire                       clk;
    input  wire                       rst;
    input  wire [NUM_BANKS-1:0]       bank_response_valid;
    input  wire [NUM_BANKS*PKT_W-1:0] bank_response_packet;
    output wire [NUM_BANKS*RCNT_W-1:0] bank_response_fifo_free;
    output wire [NUM_BANKS*RCNT_W-1:0] bank_response_fifo_free_next;
    output reg                        merged_response_valid;
    output reg  [PKT_W-1:0]           merged_response_packet;
    input  wire                       lsu_read_enable;
    wire [NUM_BANKS-1:0]        f_empty;
    wire [NUM_BANKS-1:0]        f_full;
    wire [NUM_BANKS*PKT_W-1:0] f_dout;
    wire [NUM_BANKS-1:0]        f_pop;
    wire [NUM_BANKS-1:0]        f_push;
    wire [NUM_BANKS-1:0]        head_v;
    wire [NUM_BANKS*PKT_W-1:0] head_d;
    wire [NUM_BANKS-1:0]        byp;
    wire load = !merged_response_valid || lsu_read_enable;
    wire [NUM_BANKS-1:0] sel_gnt;
    wire [NUM_BANKS-1:0] sel_win;
    reg  [BANK_W-1:0]    sel_idx;
    wire                 sel_any = |head_v;
    reg  [NUM_BANKS-1:1] turn_above_q;
    wire [NUM_BANKS-1:0] turn_above = {turn_above_q, 1'b0};
    genvar b;
    genvar rival;
    generate
        for (b = 0; b < NUM_BANKS; b = b + 1) begin : g_grant
            wire [NUM_BANKS-1:0] beaten_by;
            for (rival = 0; rival < NUM_BANKS; rival = rival + 1) begin : g_rival
                if (rival == b) begin : g_self
                    assign beaten_by[rival] = 1'b0;
                end else if (rival < b) begin : g_lower
                    assign beaten_by[rival] = head_v[rival] & (turn_above[rival] | ~turn_above[b]);
                end else begin : g_higher
                    assign beaten_by[rival] = head_v[rival] & turn_above[rival] & ~turn_above[b];
                end
            end
            assign sel_win[b] = ~|beaten_by;
            assign sel_gnt[b] = head_v[b] & sel_win[b];
        end
    endgenerate
    integer kb;
    always @* begin
        sel_idx = {BANK_W{1'b0}};
        for (kb = 0; kb < NUM_BANKS; kb = kb + 1)
            if (sel_gnt[kb]) sel_idx = sel_idx | kb[BANK_W-1:0];
    end
    reg [NUM_BANKS-1:1] turn_above_next;
    integer kt;
    always @* begin
        turn_above_next = {(NUM_BANKS-1){1'b0}};
        for (kt = 1; kt < NUM_BANKS; kt = kt + 1)
            turn_above_next[kt] = |(sel_gnt & ((1 << kt) - 1));
    end
    always @(posedge clk) begin
        if (rst)
            turn_above_q <= {(NUM_BANKS-1){1'b0}};
        else if (load && sel_any)
            turn_above_q <= turn_above_next;
    end
    generate
        for (b = 0; b < NUM_BANKS; b = b + 1) begin : g_fifo
            l1d_fifo #(.WIDTH(PKT_W), .DEPTH(RESP_FIFO_DEPTH), .CNT_W(RCNT_W), .POP_LAST(1)) u_fifo (
                .clk        (clk),
                .rst        (rst),
                .push       (f_push[b]),
                .push_data  (bank_response_packet[b*PKT_W +: PKT_W]),
                .pop        (f_pop[b]),
                .front_data (f_dout[b*PKT_W +: PKT_W]),
                .empty      (f_empty[b]),
                .full       (f_full[b]),
                .used_slots (),
                .free_slots (bank_response_fifo_free[b*RCNT_W +: RCNT_W]),
                .free_slots_next ()
            );
            assign f_pop[b]  = load && !f_empty[b] && sel_win[b];
            assign head_v[b] = !f_empty[b] || bank_response_valid[b];
            assign head_d[b*PKT_W +: PKT_W] = f_empty[b] ? bank_response_packet[b*PKT_W +: PKT_W] : f_dout[b*PKT_W +: PKT_W];
            assign byp[b]    = f_empty[b] && load && sel_win[b];
            assign f_push[b] = bank_response_valid[b] && !byp[b];
        end
    endgenerate
    genvar c;
    generate
        for (c = 0; c < NUM_BANKS; c = c + 1) begin : g_credit
            wire [RCNT_W-1:0] free_now  = bank_response_fifo_free[c*RCNT_W +: RCNT_W];
            wire [RCNT_W-1:0] free_less = free_now - {{(RCNT_W-1){1'b0}}, 1'b1};
            wire [RCNT_W-1:0] free_more = free_now + {{(RCNT_W-1){1'b0}}, 1'b1};
            wire              store_one = f_push[c] && !f_full[c];
            wire              take_one  = f_pop[c];
            assign bank_response_fifo_free_next[c*RCNT_W +: RCNT_W] =
                  ({RCNT_W{ store_one && !take_one}} & free_less)
                | ({RCNT_W{!store_one &&  take_one}} & free_more)
                | ({RCNT_W{ store_one ==  take_one}} & free_now);
        end
    endgenerate
    reg [PKT_W-1:0] sel_resp;
    integer          k;
    reg              pick_new;
    reg              pick_old;
    always @* begin
        sel_resp = {PKT_W{1'b0}};
        for (k = 0; k < NUM_BANKS; k = k + 1) begin
            pick_new = bank_response_valid[k] && f_empty[k] && sel_win[k];
            pick_old = !f_empty[k] && sel_win[k];
            sel_resp = sel_resp | ({PKT_W{pick_new}} & bank_response_packet[k*PKT_W +: PKT_W])
                                | ({PKT_W{pick_old}} & f_dout[k*PKT_W +: PKT_W]);
        end
    end
    always @(posedge clk) begin
        if (rst) begin
            merged_response_valid <= 1'b0;
            merged_response_packet  <= {PKT_W{1'b0}};
        end else if (load) begin
            merged_response_valid <= sel_any;
            if (sel_any)
                merged_response_packet <= sel_resp;
        end
    end
`ifdef L1D_DEBUG
    integer dbg_hold;
    initial dbg_hold = 0;
    always @(posedge clk) begin
        if (!rst) begin
            if (load && sel_any)
                $display("[%0t] L1D MERGE bank %0d -> output  idx=%0d %s (visible next cycle)",
                         $time, sel_idx, head_d[sel_idx*PKT_W + RESP_IDX_LSB +: IDX_BITS],
                         head_d[sel_idx*PKT_W + RESP_RDWR_BIT] ? "ST-ack" : "LD");
            if (merged_response_valid && !lsu_read_enable) begin
                dbg_hold = dbg_hold + 1;
                if (dbg_hold % `L1D_DBG_WD == 0)
                    $display("[%0t] L1D MERGE STUCK output idx=%0d held %0d cycles: read_enable_from_lsu=%b",
                             $time, merged_response_packet[RESP_IDX_LSB +: IDX_BITS], dbg_hold, lsu_read_enable);
            end else dbg_hold = 0;
        end
    end
`endif
endmodule
`default_nettype wire
