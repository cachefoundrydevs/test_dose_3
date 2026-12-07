`ifndef L1D_PF3_SMS_WAY_PICK_V
`define L1D_PF3_SMS_WAY_PICK_V
`default_nettype none
module l1d_pf3_sms_way_pick (
    input  wire                    set_write,
    input  wire [3:0]         tag_match,
    input  wire [3:0]         way_valid,
    input  wire [1:0] ring_way_idx,
    output wire [3:0]         way_write,
    output wire                    ring_advance
);
    reg  [3:0] first_free_onehot;
    reg  [3:0] ring_way_onehot;
    reg             lower_free_seen;
    wire            any_free;
    wire            any_match;
    wire [3:0] victim_onehot;
    always @* begin : first_free_proc
        integer way_idx;
        first_free_onehot = {4{1'b0}};
        lower_free_seen  = 1'b0;
        for (way_idx = 0; way_idx < 4; way_idx = way_idx + 1) begin
            first_free_onehot[way_idx] = ~way_valid[way_idx] & ~lower_free_seen;
            lower_free_seen           = lower_free_seen | ~way_valid[way_idx];
        end
        ring_way_onehot = {4{1'b0}};
        ring_way_onehot[ring_way_idx] = 1'b1;
    end
    assign any_free  = ~(&way_valid);
    assign any_match = |tag_match;
    assign victim_onehot    = any_free ? first_free_onehot : ring_way_onehot;
    assign way_write = (tag_match | (victim_onehot & {4{~any_match}}))
                       & {4{set_write}};
    assign ring_advance  = set_write & ~any_match & ~any_free;
endmodule
`default_nettype wire
`endif
