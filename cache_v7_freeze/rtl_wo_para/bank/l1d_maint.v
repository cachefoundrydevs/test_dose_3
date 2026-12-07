`default_nettype none
`include "l1d_defines.vh"
module l1d_maint  (
    clk, rst,
    maintenance_start, maintenance_is_flush, bank_idle, victim_cache_empty, victim_cache_drain,
    token_valid, token_set, token_way, token_is_flush, token_granted,
    s2_result_valid, s2_result_held,
    maintenance_done, maintenance_busy
);
    `include "l1d_encodings.vh"
    input  wire               clk;
    input  wire               rst;
    input  wire               maintenance_start;
    input  wire               maintenance_is_flush;
    input  wire               bank_idle;
    input  wire               victim_cache_empty;
    output wire               victim_cache_drain;
    output wire               token_valid;
    output wire [5:0] token_set;
    output wire [1:0]   token_way;
    output wire               token_is_flush;
    input  wire               token_granted;
    input  wire               s2_result_valid;
    input  wire               s2_result_held;
    output reg                maintenance_done;
    output wire               maintenance_busy;
    reg [2:0]         walk_state;
    reg               walk_is_flush;
    reg [5:0] walk_set;
    reg [1:0]   walk_way;
    reg               way_is_last_q;
    reg               set_is_last_q;
    reg [5:0] set_plus_one_q;
    always @(posedge clk) begin
        if (rst) begin
            walk_state    <= 3'd0 ;
            walk_is_flush  <= MAINTENANCE_CLEAN;
            walk_set <= {6{1'b0}};
            walk_way <= {2{1'b0}};
            way_is_last_q   <= 1'b0;
            set_is_last_q   <= 1'b0;
            set_plus_one_q <= {6{1'b0}} + 1'b1;
            maintenance_done  <= 1'b0;
        end else begin
            maintenance_done <= 1'b0;
            case (walk_state)
                3'd0 : if (maintenance_start) begin
                    walk_is_flush  <= maintenance_is_flush;
                    walk_set <= {6{1'b0}};
                    walk_way <= {2{1'b0}};
                    way_is_last_q   <= 1'b0;
                    set_is_last_q   <= 1'b0;
                    set_plus_one_q <= {6{1'b0}} + 1'b1;
                    walk_state    <= 3'd1 ;
                end
                3'd1 :  if (bank_idle) walk_state <= 3'd2 ;
                3'd2 : if (victim_cache_empty)  walk_state <= 3'd3 ;
                3'd3 :   if (token_granted)   walk_state <= 3'd4 ;
                3'd4 : if (s2_result_valid) begin
                    if (s2_result_held) begin
                        walk_state <= 3'd3 ;
                    end else if (way_is_last_q && set_is_last_q) begin
                        walk_state <= 3'd5 ;
                    end else begin
                        if (way_is_last_q) begin
                            walk_way     <= {2{1'b0}};
                            walk_set     <= set_plus_one_q;
                            way_is_last_q   <= 1'b0;
                            set_is_last_q   <= (set_plus_one_q == 6'd63);
                            set_plus_one_q <= set_plus_one_q + 1'b1;
                        end else begin
                            walk_way     <= walk_way + 1'b1;
                            way_is_last_q   <= ((walk_way + 1'b1) == 2'd3);
                        end
                        walk_state <= 3'd3 ;
                    end
                end
                3'd5 : if (victim_cache_empty) begin
                    maintenance_done <= 1'b1;
                    walk_state   <= 3'd0 ;
                end
                default: walk_state <= 3'd0 ;
            endcase
        end
    end
    assign victim_cache_drain  = (walk_state == 3'd2 ) || (walk_state == 3'd5 );
    assign token_valid = (walk_state == 3'd3 );
    assign token_set   = walk_set;
    assign token_way   = walk_way;
    assign token_is_flush    = walk_is_flush;
    assign maintenance_busy      = (walk_state != 3'd0 );
endmodule
`default_nettype wire
