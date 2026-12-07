`default_nettype none
module l1d_s1_lookup (
    input  wire [199:0] way_tags_flat,
    input  wire [7:0]     way_states_flat,
    input  wire [2:0]         plru_bits,
    input  wire [49:0]      lookup_tag,
    input  wire [1:0]      accessed_way,
    output wire                  hit,
    output wire [1:0]      hit_way,
    output wire [1:0]      victim_way,
    output wire [2:0]         plru_bits_next
);
    wire [3:0] way_valid;
    wire [3:0] way_match;
    genvar way_idx;
    generate
        for (way_idx = 0; way_idx < 4; way_idx = way_idx + 1) begin : g_way_compare
            assign way_valid[way_idx] = (way_states_flat[2*way_idx +: 2] != 2'b00);
            assign way_match[way_idx] = way_valid[way_idx] && (way_tags_flat[way_idx*50 +: 50] == lookup_tag);
        end
    endgenerate
    assign hit = |way_match;
    l1d_pri_enc #(.REQUESTERS(4), .IDX_WIDTH(2)) u_hit_pri_enc (
        .request_bits     (way_match),
        .lowest_set_index (hit_way),
        .any_set          ()
    );
    wire [1:0] invalid_way;
    wire             any_invalid_way;
    l1d_pri_enc #(.REQUESTERS(4), .IDX_WIDTH(2)) u_invalid_pri_enc (
        .request_bits     (~way_valid),
        .lowest_set_index (invalid_way),
        .any_set          (any_invalid_way)
    );
    wire [1:0] plru_victim;
    l1d_plru u_plru (
        .plru_bits      (plru_bits),
        .accessed_way   (accessed_way),
        .victim_way     (plru_victim),
        .plru_bits_next (plru_bits_next)
    );
    assign victim_way = any_invalid_way ? invalid_way : plru_victim;
endmodule
`default_nettype wire
