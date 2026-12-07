`ifndef L1D_BOOK_SELECT_V
`define L1D_BOOK_SELECT_V
`default_nettype none
`include "l1d_defines.vh"
module l1d_book_select (
    input  wire                   clk,
    input  wire                   rst,
    input  wire                   snoop_offer_valid,
    input  wire                   snoop_credit_ok,
    input  wire                   refill_token_valid,
    input  wire                   maintenance_token_valid,
    input  wire                   entry_ready_valid,
    input  wire                   entry_credit_ok,
    input  wire                   arrival_ready_valid,
    input  wire                   arrival_credit_ok,
    input  wire                   prefetch_valid,
    input  wire                   amo_issued_now,
    input  wire                   store_in_flight_next,
    input  wire                   amo_write_next,
    output reg                    book_valid_q,
    output reg  [4:0] book_kind_onehot_q,
    output reg                    fresh_allowed_q,
    output wire                   book_now_snoop,
    output wire                   book_now_refill,
    output wire                   book_now_maintenance,
    output wire                   book_now_entry,
    output wire                   book_now_arrival,
    output wire                   book_now_prefetch,
    output wire                   book_now_prefetch_no_arrival,
    output wire                   book_arrival_allowed
);
    reg  [1:0]   skip_cnt_q;
    reg                 skip_open_q;
    reg  [3:0] starve_cnt_q;
    reg                 starve_reached_q;
    wire door_open_next;
    wire snoop_wants_go;
    wire snoop_ok;
    wire snoop_waits;
    wire refill_ok;
    wire maintenance_ok;
    wire cpu_go;
    assign door_open_next = skip_open_q && !amo_issued_now;
    assign snoop_wants_go  = snoop_offer_valid && snoop_credit_ok && !(starve_reached_q && refill_token_valid);
    assign snoop_ok       = snoop_wants_go && !store_in_flight_next;
    assign snoop_waits    = snoop_wants_go && store_in_flight_next;
    assign refill_ok      = refill_token_valid && !snoop_ok && !store_in_flight_next;
    assign maintenance_ok       = maintenance_token_valid && !snoop_ok && !refill_token_valid && !store_in_flight_next;
    assign cpu_go         = door_open_next && !snoop_ok && !snoop_waits && !refill_token_valid && !maintenance_token_valid &&
                            !amo_write_next;
    assign book_now_snoop    = door_open_next && snoop_ok;
    assign book_now_refill   = door_open_next && refill_ok;
    assign book_now_maintenance    = door_open_next && maintenance_ok;
    assign book_now_entry    = cpu_go && entry_ready_valid && entry_credit_ok;
    assign book_arrival_allowed = cpu_go && !book_now_entry;
    assign book_now_arrival  = book_arrival_allowed && arrival_ready_valid && arrival_credit_ok;
    assign book_now_prefetch_no_arrival = cpu_go && !book_now_entry && prefetch_valid;
    wire entry_offer_bookable;
    wire arrival_offer_bookable;
    assign entry_offer_bookable   = entry_ready_valid && entry_credit_ok;
    assign arrival_offer_bookable = arrival_ready_valid && arrival_credit_ok;
    assign book_now_prefetch = cpu_go && !entry_offer_bookable && !arrival_offer_bookable && prefetch_valid;
    wire book_now_any;
    assign book_now_any = book_now_snoop || book_now_refill || book_now_maintenance ||
                          (cpu_go && (entry_offer_bookable || arrival_offer_bookable || prefetch_valid));
    always @(posedge clk) begin : book_proc
        if (rst) begin
            book_valid_q    <= 1'b0;
            book_kind_onehot_q     <= {5{1'b0}};
            fresh_allowed_q <= 1'b1;
        end else begin
            book_valid_q                <= book_now_any;
            book_kind_onehot_q[0]   <= book_now_snoop;
            book_kind_onehot_q[1]  <= book_now_refill;
            book_kind_onehot_q[2]   <= book_now_maintenance;
            book_kind_onehot_q[3]   <= cpu_go && (entry_offer_bookable || arrival_offer_bookable);
            book_kind_onehot_q[4]      <= book_now_prefetch;
            fresh_allowed_q             <= cpu_go && !(entry_offer_bookable || arrival_offer_bookable || prefetch_valid);
        end
    end
    always @(posedge clk) begin : skip_proc
        if (rst) begin
            skip_cnt_q      <= {2{1'b0}};
            skip_open_q <= 1'b1;
        end else if (book_now_refill) begin
            skip_cnt_q      <= 2'd3;
            skip_open_q <= 1'b0;
        end else if (!skip_open_q) begin
            skip_cnt_q      <= skip_cnt_q - 1'b1;
            skip_open_q <= (skip_cnt_q == 2'b01);
        end
    end
    always @(posedge clk) begin : starve_proc
        if (rst || book_now_refill || !refill_token_valid) begin
            starve_cnt_q <= {4{1'b0}};
            starve_reached_q     <= 1'b0;
        end else if (book_now_snoop && !starve_reached_q) begin
            starve_cnt_q <= starve_cnt_q + 1'b1;
            starve_reached_q     <= (starve_cnt_q == 4'd7);
        end
    end
endmodule
`default_nettype wire
`endif
