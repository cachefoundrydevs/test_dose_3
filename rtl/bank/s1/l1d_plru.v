// ============================================================================
// l1d_plru.v  -  tree pseudo-LRU for ONE set (which way to throw out next?)
// ============================================================================
// IN SIMPLE WORDS
//   A set has WAYS (4) places for lines. When a new line must come in and every way is full, one line has to go.
//   True LRU (throw out the least recently used) needs a lot of bookkeeping. Tree PLRU is a cheap approximation:
//   WAYS-1 (3) bits form a small decision tree. Each bit answers "which half was used LESS recently?"
//
//                    node 0 (root)          bit = 0: left half (ways 0,1) less recent
//                   /            \          bit = 1: right half (ways 2,3) less recent
//             node 1              node 2    node 1 chooses between way 0 and 1
//             /    \              /    \    node 2 chooses between way 2 and 3
//          way 0  way 1       way 2  way 3
//
//   victim_way_onehot     : walk from the root, always following the bits -> the way to replace
//   plru_bits_next : the bits after an access to accessed_way: every node on the path to that way is set to
//                    point AWAY from it
//   Heap numbering: the children of node n are 2n+1 (left) and 2n+2 (right).
//
//   Worked example (4 ways, bits written b0 b1 b2, start 000):
//        access way 0 -> 110     access way 1 -> 100     access way 2 -> 001     access way 3 -> 000
//        access way 1 -> 100  and now victim_way_onehot = walk: b0 = 1 (go right), b2 = 0 (go left) = way 2.
//   True LRU would have chosen way 0 here (never touched again), PLRU chose way 2 - that is the price of the shortcut.
//
// WHAT KIND OF LOGIC IS IT?
//   Combinational (no clock): it is the next-state and output logic of the 64 per-set PLRU machines. The bits
//   themselves live in l1d_meta_flops. WAYS must be a power of two, at least 2 (not checked).
//
// PORTS (new name, old name, meaning)
//   plru_bits                            (was bits)                     the PLRU tree bits of the set
//   accessed_way                         (was accessed_way)                  the way that is being accessed
//   victim_way_onehot                           (was victim)                   way the PLRU tree points to
//   plru_bits_next                       (was bits_new)                 PLRU tree bits after the access
//
// VERILOG WORDS USED IN THIS FILE
//   integer l, node, dir   loop counters / the tree position; the loops are unrolled when the logic is built
//   (victim_way_onehot << 1) | d  shift the walk result left by one bit and add the new bit d at the bottom
//   victim_direction[WAY_WIDTH-1:0]         the low WAY_WIDTH bits of the integer dir
// ============================================================================

`default_nettype none

module l1d_plru #(
    parameter WAYS  = 4,
    parameter WAY_WIDTH = $clog2(WAYS),
    parameter PLRU_NODES    = WAYS - 1
) (
    input  wire [PLRU_NODES-1:0]    plru_bits,                    // the PLRU tree bits of the set
    input  wire [WAY_WIDTH-1:0] accessed_way,                 // the way that is being accessed
    output reg  [WAY_WIDTH-1:0] victim_way,                   // way the PLRU tree points to
    output reg  [PLRU_NODES-1:0]    plru_bits_next                // PLRU tree bits after the access
);

    // l = tree level, node = current tree node, dir = 0 (left) or 1 (right)
    integer victim_level;
    integer victim_node;
    integer victim_direction;

    // ---- victim walk: from the root, follow the bit of each node; the directions taken are the bits of the way number ----
    // victim walk
    always @* begin
        victim_node   = 0;
        victim_way = {WAY_WIDTH{1'b0}};
        for (victim_level = 0; victim_level < WAY_WIDTH; victim_level = victim_level + 1) begin
            victim_direction    = plru_bits[victim_node] ? 1 : 0;
            victim_way = (victim_way << 1) | victim_direction[WAY_WIDTH-1:0];
            victim_node   = 2 * victim_node + 1 + victim_direction;
        end
    end

    // update after an access to accessed_way (most significant way bit = root level)
    // ---- update after an access: along the path to accessed_way (its most significant bit is the root level) set each
    //      node to point to the OTHER half ----
    integer update_level;
    integer update_node;
    integer update_direction;
    always @* begin
        update_node    = 0;
        plru_bits_next = plru_bits;
        for (update_level = 0; update_level < WAY_WIDTH; update_level = update_level + 1) begin
            // the way bit itself (zero-extended to the integer): no "? 1 : 0" select, so a copy with a constant
            // accessed_way (l1d_bank_s1 g_hit_onehot) has no dead arm; the value is the same 0 / 1
            update_direction            = accessed_way[WAY_WIDTH-1-update_level];
            plru_bits_next[update_node] = (update_direction == 0);     // point to the other half
            update_node           = 2 * update_node + 1 + update_direction;
        end
    end

endmodule

`default_nettype wire
