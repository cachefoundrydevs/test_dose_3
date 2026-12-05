`default_nettype none
`include "l1d_defines.vh"
module l1d_mesi_next (
    input  wire [3:0] event_code,
    input  wire [1:0] current_state,
    input  wire [1:0] install_state,
    output reg  [1:0] next_state,
    output reg        state_write_enable,
    output reg        upgrade_needed,
    output reg        snoop_hands_over_data
);
    `include "l1d_encodings.vh"
    always @* begin
        next_state  = current_state;
        state_write_enable   = 1'b0;
        upgrade_needed  = 1'b0;
        snoop_hands_over_data = 1'b0;
        case (event_code)
            EVENT_WRITE_HIT: begin
                if (current_state == STATE_EXCLUSIVE) begin
                    next_state = STATE_MODIFIED; state_write_enable = 1'b1;
                end else if (current_state == STATE_SHARED) begin
                    next_state = STATE_INVALID; state_write_enable = 1'b1; upgrade_needed = 1'b1;
                end
            end
            EVENT_UNIQUE_HIT: begin
                if (current_state == STATE_SHARED) begin
                    next_state = STATE_INVALID; state_write_enable = 1'b1; upgrade_needed = 1'b1;
                end
            end
            EVENT_SNP_READ: begin
                if (current_state != STATE_INVALID && current_state != STATE_SHARED) begin
                    next_state  = STATE_SHARED; state_write_enable = 1'b1;
                    snoop_hands_over_data = (current_state == STATE_MODIFIED);
                end
            end
            EVENT_SNP_INV: begin
                if (current_state != STATE_INVALID) begin
                    next_state  = STATE_INVALID; state_write_enable = 1'b1;
                    snoop_hands_over_data = (current_state == STATE_MODIFIED);
                end
            end
            EVENT_CLEAN: begin
                if (current_state == STATE_MODIFIED) begin
                    next_state = STATE_EXCLUSIVE; state_write_enable = 1'b1;
                end
            end
            EVENT_FLUSH: begin
                if (current_state != STATE_INVALID) begin
                    next_state = STATE_INVALID; state_write_enable = 1'b1;
                end
            end
            default: ;
        endcase
    end
endmodule
`default_nettype wire
