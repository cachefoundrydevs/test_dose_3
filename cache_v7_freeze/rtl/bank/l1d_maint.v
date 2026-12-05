`default_nettype none
`include "l1d_defines.vh"
module l1d_maint #(`L1D_PARAMS) (
    clk, rst,
    maintenance_start, maintenance_is_flush, bank_idle, victim_cache_empty, victim_cache_drain,
    token_valid, token_set, token_way, token_is_flush, token_granted,
    s2_result_valid, s2_result_held,
    maintenance_done, maintenance_busy
);
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"
    input  wire               clk;
    input  wire               rst;
    input  wire               maintenance_start;
    input  wire               maintenance_is_flush;
    input  wire               bank_idle;
    input  wire               victim_cache_empty;
    output wire               victim_cache_drain;
    output wire               token_valid;
    output wire [INDEX_WIDTH-1:0] token_set;
    output wire [WAY_WIDTH-1:0]   token_way;
    output wire               token_is_flush;
    input  wire               token_granted;
    input  wire               s2_result_valid;
    input  wire               s2_result_held;
    output reg                maintenance_done;
    output wire               maintenance_busy;
    localparam [2:0] WALK_IDLE  = 3'd0;
    localparam [2:0] WALK_WAIT_BANK_IDLE  = 3'd1;
    localparam [2:0] WALK_DRAIN_VC = 3'd2;
    localparam [2:0] WALK_OFFER_TOKEN   = 3'd3;
    localparam [2:0] WALK_TOKEN_RUN   = 3'd4;
    localparam [2:0] WALK_FINAL = 3'd5;
    localparam [INDEX_WIDTH-1:0] LAST_SET = {INDEX_WIDTH{1'b1}};
    localparam [WAY_WIDTH-1:0]   LAST_WAY = {WAY_WIDTH{1'b1}};
    reg [2:0]         walk_state;
    reg               walk_is_flush;
    reg [INDEX_WIDTH-1:0] walk_set;
    reg [WAY_WIDTH-1:0]   walk_way;
    reg               way_is_last_q;
    reg               set_is_last_q;
    reg [INDEX_WIDTH-1:0] set_plus_one_q;
    localparam        RESET_WAY_IS_LAST = (LAST_WAY == {WAY_WIDTH{1'b0}});
    localparam        RESET_SET_IS_LAST = (LAST_SET == {INDEX_WIDTH{1'b0}});
    always @(posedge clk) begin
        if (rst) begin
            walk_state    <= WALK_IDLE;
            walk_is_flush  <= MAINTENANCE_CLEAN;
            walk_set <= {INDEX_WIDTH{1'b0}};
            walk_way <= {WAY_WIDTH{1'b0}};
            way_is_last_q   <= RESET_WAY_IS_LAST;
            set_is_last_q   <= RESET_SET_IS_LAST;
            set_plus_one_q <= {INDEX_WIDTH{1'b0}} + 1'b1;
            maintenance_done  <= 1'b0;
        end else begin
            maintenance_done <= 1'b0;
            case (walk_state)
                WALK_IDLE: if (maintenance_start) begin
                    walk_is_flush  <= maintenance_is_flush;
                    walk_set <= {INDEX_WIDTH{1'b0}};
                    walk_way <= {WAY_WIDTH{1'b0}};
                    way_is_last_q   <= RESET_WAY_IS_LAST;
                    set_is_last_q   <= RESET_SET_IS_LAST;
                    set_plus_one_q <= {INDEX_WIDTH{1'b0}} + 1'b1;
                    walk_state    <= WALK_WAIT_BANK_IDLE;
                end
                WALK_WAIT_BANK_IDLE:  if (bank_idle) walk_state <= WALK_DRAIN_VC;
                WALK_DRAIN_VC: if (victim_cache_empty)  walk_state <= WALK_OFFER_TOKEN;
                WALK_OFFER_TOKEN:   if (token_granted)   walk_state <= WALK_TOKEN_RUN;
                WALK_TOKEN_RUN: if (s2_result_valid) begin
                    if (s2_result_held) begin
                        walk_state <= WALK_OFFER_TOKEN;
                    end else if (way_is_last_q && set_is_last_q) begin
                        walk_state <= WALK_FINAL;
                    end else begin
                        if (way_is_last_q) begin
                            walk_way     <= {WAY_WIDTH{1'b0}};
                            walk_set     <= set_plus_one_q;
                            way_is_last_q   <= RESET_WAY_IS_LAST;
                            set_is_last_q   <= (set_plus_one_q == LAST_SET);
                            set_plus_one_q <= set_plus_one_q + 1'b1;
                        end else begin
                            walk_way     <= walk_way + 1'b1;
                            way_is_last_q   <= ((walk_way + 1'b1) == LAST_WAY);
                        end
                        walk_state <= WALK_OFFER_TOKEN;
                    end
                end
                WALK_FINAL: if (victim_cache_empty) begin
                    maintenance_done <= 1'b1;
                    walk_state   <= WALK_IDLE;
                end
                default: walk_state <= WALK_IDLE;
            endcase
        end
    end
    assign victim_cache_drain  = (walk_state == WALK_DRAIN_VC) || (walk_state == WALK_FINAL);
    assign token_valid = (walk_state == WALK_OFFER_TOKEN);
    assign token_set   = walk_set;
    assign token_way   = walk_way;
    assign token_is_flush    = walk_is_flush;
    assign maintenance_busy      = (walk_state != WALK_IDLE);
endmodule
`default_nettype wire
