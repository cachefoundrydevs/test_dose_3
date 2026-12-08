`default_nettype none
`include "l1d_defines.vh"
module l1d_reservation_unit #(`L1D_PARAMS) (
    clk, rst,
    sc_check_line_addr, sc_reservation_matches,
    s2_line_addr, s2_lr_completed, s2_sc_completed, s2_write_completed, s2_amo_read_completed, s2_amo_read_was_hit, s2_amo_write_completed,
    s2_install_valid, s2_install_line_addr,
    s1_clear_valid, s1_clear_line_addr, clear_line_is_s2_line, clear_line_is_reservation,
    maintenance_clear,
    other_bank_reservation_clear,
    reservation_valid, reservation_line_addr,
    amo_lock_valid, amo_lock_snoop_hold, amo_lock_line, amo_lock_timeout_pulse
);
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"
    input  wire                   clk;
    input  wire                   rst;
    input  wire [LINE_ADDR_WIDTH-1:0] sc_check_line_addr;
    output wire                   sc_reservation_matches;
    input  wire [LINE_ADDR_WIDTH-1:0] s2_line_addr;
    input  wire                   s2_lr_completed;
    input  wire                   s2_sc_completed;
    input  wire                   s2_write_completed;
    input  wire                   s2_amo_read_completed;
    input  wire                   s2_amo_read_was_hit;
    input  wire                   s2_amo_write_completed;
    input  wire                   s2_install_valid;
    input  wire [LINE_ADDR_WIDTH-1:0] s2_install_line_addr;
    input  wire                   s1_clear_valid;
    input  wire [LINE_ADDR_WIDTH-1:0] s1_clear_line_addr;
    input  wire                   clear_line_is_s2_line;
    input  wire                   clear_line_is_reservation;
    input  wire                   maintenance_clear;
    input  wire                   other_bank_reservation_clear;
    output reg                    reservation_valid;
    output reg  [LINE_ADDR_WIDTH-1:0] reservation_line_addr;
    output wire                   amo_lock_valid;
    output wire                   amo_lock_snoop_hold;
    output wire [LINE_ADDR_WIDTH-1:0] amo_lock_line;
    output wire                   amo_lock_timeout_pulse;
    assign sc_reservation_matches = reservation_valid && !other_bank_reservation_clear && (reservation_line_addr == sc_check_line_addr);
    reg                   reservation_valid_after_s2;
    reg [LINE_ADDR_WIDTH-1:0] reservation_line_after_s2;
    always @* begin
        reservation_valid_after_s2 = reservation_valid && !other_bank_reservation_clear;
        reservation_line_after_s2 = reservation_line_addr;
        if (s2_lr_completed) begin
            reservation_valid_after_s2 = 1'b1;
            reservation_line_after_s2 = s2_line_addr;
        end else if (s2_sc_completed) begin
            reservation_valid_after_s2 = 1'b0;
        end else if (s2_write_completed && reservation_valid && (reservation_line_addr == s2_line_addr)) begin
            reservation_valid_after_s2 = 1'b0;
        end
    end
    wire s1_clear_hits_reservation = s1_clear_valid && reservation_valid_after_s2 && (s2_lr_completed ? clear_line_is_s2_line : clear_line_is_reservation);
    always @(posedge clk) begin
        if (rst) begin
            reservation_valid <= 1'b0;
            reservation_line_addr  <= {LINE_ADDR_WIDTH{1'b0}};
        end else begin
            reservation_valid <= reservation_valid_after_s2 && !s1_clear_hits_reservation && !maintenance_clear;
            reservation_line_addr  <= reservation_line_after_s2;
        end
    end
    assign amo_lock_valid         = 1'b0;
    assign amo_lock_snoop_hold    = 1'b0;
    assign amo_lock_line          = {LINE_ADDR_WIDTH{1'b0}};
    assign amo_lock_timeout_pulse = 1'b0;
endmodule
`default_nettype wire
