// ============================================================================
// l1d_s1_lookup.v  -  Stage 1 lookup: is the line here, and which way would be replaced?
// ============================================================================
// IN SIMPLE WORDS
//   In Stage 1 the tag RAM has delivered the tags of ALL ways of the set, and the state flops the states of all
//   ways. This block does three things at once, all combinational:
//     1. HIT?     compares lookup_tag with the tag of every way. A way can hit only if its state is not I (a stale
//                 tag in an invalid way must be ignored). hit = any way matched, hit_way = its number.
//     2. VICTIM?  victim_way_onehot = the way to replace on a refill: the FIRST INVALID way if there is one, otherwise the
//                 way the PLRU tree points to.
//     3. PLRU     plru_bits_next = the PLRU bits after an access to accessed_way (the way the caller will use: the hit
//                 way for a CPU request, the victim for a refill).
//
//   Worked example (4 ways): states = I, E, E, M and the tags of ways 1..3 are A, B, C. lookup_tag = B ->
//   match = 0100 (bit 2), hit = 1, hit_way = 2. lookup_tag = D -> hit = 0; victim_way_onehot = 0 (the first invalid way).
//
//   Doing the tag compare, the way choice and the data RAM address in ONE cycle is a known timing risk (T-3).
//
// WHAT KIND OF LOGIC IS IT?  Combinational (no clock, no state). The comparator is one generate loop over WAYS.
//
// PORTS (new name, old name, meaning)
//   way_tags_flat                        (was tags)                     tag of every way, laid end to end
//   way_states_flat                      (was states)                   state (2 bits) of every way
//   plru_bits                            (was plru)                     PLRU bits of the set
//   lookup_tag                           (was tag)                      tag of the line being looked up
//   accessed_way                         (was accessed_way)                  way the caller will access (for the PLRU update)
//   plru_bits_next                       (was plru_wr_value)                 PLRU bits after that access
//   hit                                                                 lookup_tag matches a valid way
//   hit_way                                                             the way that matched (valid when hit = 1)
//   victim_way_onehot                                                          way to replace on a refill: the first invalid way, otherwise the PLRU way
//
// VERILOG WORDS USED IN THIS FILE
//   way_tags_flat[w*TAG_WIDTH +: TAG_WIDTH]   the tag of way w (TAG_WIDTH bits starting at bit w*TAG_WIDTH)
//   way_states_flat[2*w +: 2]         the 2-bit state of way w
//   |match                            reduction OR: 1 if any way matched
//   genvar w / generate for           builds one comparator per way
// ============================================================================

`default_nettype none

module l1d_s1_lookup #(
    parameter WAYS  = 4,
    parameter TAG_WIDTH = 50,
    parameter WAY_WIDTH = $clog2(WAYS),
    parameter PLRU_NODES    = WAYS - 1
) (
    input  wire [WAYS*TAG_WIDTH-1:0] way_tags_flat,           // tag of every way, laid end to end
    input  wire [2*WAYS-1:0]     way_states_flat,         // state (2 bits) of every way
    input  wire [PLRU_NODES-1:0]         plru_bits,               // PLRU bits of the set
    input  wire [TAG_WIDTH-1:0]      lookup_tag,              // tag of the line being looked up
    input  wire [WAY_WIDTH-1:0]      accessed_way,            // way the caller will access (for the PLRU update)
    output wire                  hit,                     // lookup_tag matches a valid way
    output wire [WAY_WIDTH-1:0]      hit_way,                 // the way that matched (valid when hit = 1)
    output wire [WAY_WIDTH-1:0]      victim_way,              // way to replace on a refill: the first invalid way, otherwise the PLRU way
    output wire [PLRU_NODES-1:0]         plru_bits_next           // PLRU bits after that access
);

    // way_valid[w] = way w holds a line (state is not I);  way_match[w] = it holds THIS line (valid and equal tag)
    wire [WAYS-1:0] way_valid;
    wire [WAYS-1:0] way_match;

    // one comparator per way (g_way_compare[0] .. g_way_compare[WAYS-1])
    genvar way_idx;
    generate
        for (way_idx = 0; way_idx < WAYS; way_idx = way_idx + 1) begin : g_way_compare
            assign way_valid[way_idx] = (way_states_flat[2*way_idx +: 2] != 2'b00);                    // not STATE_INVALID
            assign way_match[way_idx] = way_valid[way_idx] && (way_tags_flat[way_idx*TAG_WIDTH +: TAG_WIDTH] == lookup_tag);
        end
    endgenerate

    // hit = at least one way matched; l1d_pri_enc turns the one-hot match into the number hit_way
    assign hit = |way_match;

    l1d_pri_enc #(.REQUESTERS(WAYS), .IDX_WIDTH(WAY_WIDTH)) u_hit_pri_enc (
        .request_bits     (way_match),
        .lowest_set_index (hit_way),
        .any_set          ()
    );

    // first invalid way (request_bits = ~valid): preferred victim, because replacing an invalid way evicts nothing
    wire [WAY_WIDTH-1:0] invalid_way;
    wire             any_invalid_way;
    l1d_pri_enc #(.REQUESTERS(WAYS), .IDX_WIDTH(WAY_WIDTH)) u_invalid_pri_enc (
        .request_bits     (~way_valid),
        .lowest_set_index (invalid_way),
        .any_set          (any_invalid_way)
    );

    // the PLRU tree: its victim, and the PLRU bits after an access to accessed_way
    wire [WAY_WIDTH-1:0] plru_victim;
    l1d_plru #(.WAYS(WAYS), .WAY_WIDTH(WAY_WIDTH), .PLRU_NODES(PLRU_NODES)) u_plru (
        .plru_bits      (plru_bits),
        .accessed_way   (accessed_way),
        .victim_way     (plru_victim),
        .plru_bits_next (plru_bits_next)
    );

    // victim: an invalid way if there is one, otherwise the PLRU way
    assign victim_way = any_invalid_way ? invalid_way : plru_victim;

endmodule

`default_nettype wire
