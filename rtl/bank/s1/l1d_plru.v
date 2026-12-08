`default_nettype none
module l1d_plru #(
    parameter WAYS  = 4,
    parameter WAY_WIDTH = $clog2(WAYS),
    parameter PLRU_NODES    = WAYS - 1
) (
    input  wire [PLRU_NODES-1:0]    plru_bits,
    input  wire [WAY_WIDTH-1:0] accessed_way,
    output reg  [WAY_WIDTH-1:0] victim_way,
    output reg  [PLRU_NODES-1:0]    plru_bits_next
);
    integer victim_level;
    integer victim_node;
    integer victim_direction;
    always @* begin
        victim_node   = 0;
        victim_way = {WAY_WIDTH{1'b0}};
        for (victim_level = 0; victim_level < WAY_WIDTH; victim_level = victim_level + 1) begin
            victim_direction    = plru_bits[victim_node] ? 1 : 0;
            victim_way = (victim_way << 1) | victim_direction[WAY_WIDTH-1:0];
            victim_node   = 2 * victim_node + 1 + victim_direction;
        end
    end
    integer update_level;
    integer update_node;
    integer update_direction;
    always @* begin
        update_node    = 0;
        plru_bits_next = plru_bits;
        for (update_level = 0; update_level < WAY_WIDTH; update_level = update_level + 1) begin
            update_direction            = accessed_way[WAY_WIDTH-1-update_level];
            plru_bits_next[update_node] = (update_direction == 0);
            update_node           = 2 * update_node + 1 + update_direction;
        end
    end
endmodule
`default_nettype wire
