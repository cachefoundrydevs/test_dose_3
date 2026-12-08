`default_nettype none
module l1d_s1_lookup #(
    parameter WAYS  = 4,
    parameter TAG_WIDTH = 50,
    parameter WAY_WIDTH = $clog2(WAYS),
    parameter PLRU_NODES    = WAYS - 1
) (
    input  wire [WAYS*TAG_WIDTH-1:0] way_tags_flat,
    input  wire [2*WAYS-1:0]     way_states_flat,
    input  wire [PLRU_NODES-1:0]         plru_bits,
    input  wire [TAG_WIDTH-1:0]      lookup_tag,
    input  wire [WAY_WIDTH-1:0]      accessed_way,
    output wire                  hit,
    output wire [WAY_WIDTH-1:0]      hit_way,
    output wire [WAY_WIDTH-1:0]      victim_way,
    output wire [PLRU_NODES-1:0]         plru_bits_next
);
    wire [WAYS-1:0] way_valid;
    wire [WAYS-1:0] way_match;
    genvar way_idx;
    generate
        for (way_idx = 0; way_idx < WAYS; way_idx = way_idx + 1) begin : g_way_compare
            assign way_valid[way_idx] = (way_states_flat[2*way_idx +: 2] != 2'b00);
            assign way_match[way_idx] = way_valid[way_idx] && (way_tags_flat[way_idx*TAG_WIDTH +: TAG_WIDTH] == lookup_tag);
        end
    endgenerate
    assign hit = |way_match;
    l1d_pri_enc #(.REQUESTERS(WAYS), .IDX_WIDTH(WAY_WIDTH)) u_hit_pri_enc (
        .request_bits     (way_match),
        .lowest_set_index (hit_way),
        .any_set          ()
    );
    wire [WAY_WIDTH-1:0] invalid_way;
    wire             any_invalid_way;
    l1d_pri_enc #(.REQUESTERS(WAYS), .IDX_WIDTH(WAY_WIDTH)) u_invalid_pri_enc (
        .request_bits     (~way_valid),
        .lowest_set_index (invalid_way),
        .any_set          (any_invalid_way)
    );
    wire [WAY_WIDTH-1:0] plru_victim;
    l1d_plru #(.WAYS(WAYS), .WAY_WIDTH(WAY_WIDTH), .PLRU_NODES(PLRU_NODES)) u_plru (
        .plru_bits      (plru_bits),
        .accessed_way   (accessed_way),
        .victim_way     (plru_victim),
        .plru_bits_next (plru_bits_next)
    );
    assign victim_way = any_invalid_way ? invalid_way : plru_victim;
endmodule
`default_nettype wire
