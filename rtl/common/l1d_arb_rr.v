// ============================================================================
// l1d_arb_rr.v  -  round-robin arbiter ("who gets the resource this cycle?")
// ============================================================================
// IN SIMPLE WORDS 
//   Several units want to use ONE resource (a bus, a channel, an output register) but
//   only one can use it per cycle. The arbiter picks one of them. "Round robin" means
//   fair turns: after requester k was served, the search for the next winner starts at
//   k+1, so nobody can be starved by a busier neighbour.
//
//   Example, REQUESTERS = 4, everybody keeps asking (request_bits = 1111) and every grant is taken:
//        cycle:         1   2   3   4   5 ...
//        grant_index:   0   1   2   3   0 ...
//   Example, request_bits = 0101 (requesters 0 and 2), last served was 0:
//        the search order is 1,2,3,0 -> requester 2 wins; then the order is 3,0,1,2 -> requester 0 wins.
//
// WHERE IT IS USED (16 copies in the original design)
//   - l1d_mshr: 3 per bank = 12 (AXI read address, MSHR response to Stage 3, refill token to Priority Select)
//   - l1d_axi_master: 2 (AXI read channel, AXI write channel, one request per bank)
//   - l1d_resp_merge: 1 (which bank's response FIFO feeds the output register)
//   - l1d_snoop_ctrl: 1 (which bank's snoop-answer FIFO feeds the output register)
//   It is NOT used for the age order (l1d_age_matrix) nor for the Stage 0 priority (l1d_prio_select).
//
// PORTS (new name, old name, meaning)
//   request_bits                         (was req)                      one bit per requester that wants the resource
//   grant_taken                          (was advance)                  1 = the current grant was used this cycle, so the turn pointer moves on
//   grant_onehot                         (was gnt)                      one-hot grant (zero when nobody asks)
//   grant_index                          (was gnt_idx)                  number of the granted requester
//   any_request                          (was any)                      1 when at least one requester asks
//
// HOW IT WORKS
//   The only memory is `last` = the requester that was served most recently.
//   grant_onehot / grant_index are computed from request_bits and `last` in the SAME cycle (combinational).
//   `last` moves only when grant_taken = 1 and somebody was granted: "a grant that is not taken keeps its turn".
//
// WHAT KIND OF STATE MACHINE IS IT? 
//   A Mealy machine with N states (the state is `last`, binary encoded): the output grant_onehot
//   depends on the state AND on the input request_bits of the same cycle.
//
// LIMITS
//   - The users index wide multiplexers with the binary grant_index (not with the one-hot grant_onehot).
//   - In l1d_mshr + l1d_axi_master two arbiters are in series with no register between them.
//
// VERILOG WORDS USED IN THIS FILE
//   % N          remainder after division: (last + k) % N wraps the number around the ring of N requesters
//   grant_onehot[j] = 1'b1;   sets bit j only
//   integer k, j   loop counters used to build the logic (the loop is unrolled)
// ============================================================================

// TIMING OPT (O-5): same grants in every cycle, built differently.
//   Old: `last` (binary) -> (last + k) % N for every k -> a rotating priority chain (buffers on `last`, adders, 400+ ps with the muxes).
//   New: a registered mask `after_last_grant_mask_q` = the requesters ABOVE `last` (thermometer code), kept next to the grant register, so nothing is decoded
//        from a number in the grant cycle:
//          masked = request_bits & after_last_grant_mask_q
//          winner = lowest set bit of `masked` if there is one, else lowest set bit of request_bits    (both computed in parallel)
//        This is the same order as before: last+1 ... REQUESTERS-1, then 0 ... last. After reset after_last_grant_mask_q = 0, so requester 0 is served first.
//   Ports, grant_taken rule ("a grant that is not taken keeps its turn") and all outputs are unchanged.
// ============================================================================

`default_nettype none

module l1d_arb_rr #(
    parameter REQUESTERS     = 4,
    parameter IDX_WIDTH = (REQUESTERS > 1) ? $clog2(REQUESTERS) : 1
) (
    input  wire             clk,                          // clock: all registers change on its rising edge
    input  wire             rst,                          // synchronous reset, active high (control state goes to its idle value)
    input  wire [REQUESTERS-1:0]     request_bits,                 // one bit per requester that wants the resource
    input  wire             grant_taken,                  // 1 = the current grant was used this cycle, so the turn pointer moves on
    output reg  [REQUESTERS-1:0]     grant_onehot,                 // one-hot grant (zero when nobody asks)
    output reg  [IDX_WIDTH-1:0] grant_index,                  // number of the granted requester
    output wire             any_request                   // 1 when at least one requester asks
);

    reg  [REQUESTERS-1:0] after_last_grant_mask_q;                                  // requesters above the one served last (bit j = 1 when j > last), N bits; 0 after reset
    wire [REQUESTERS-1:0] masked_requests = request_bits & after_last_grant_mask_q;          // requests that come after `last` in this round
    wire         any_masked_request = |masked_requests;

    // TIMING OPT (M-4): each prefix is a reduction over the input bits,
    // not a procedural seen-bit chain. For bit j, a lower request exists iff
    // the prefix below j is nonzero. Compute both rounds in parallel.
    wire [REQUESTERS-1:0] masked_grant_onehot, unmasked_grant_onehot;                               // REQUESTERS = 4 (8 inside MSHR) bits
    wire [REQUESTERS-1:0] masked_lower_request, unmasked_lower_request;                               // lower-request prefixes, N bits
    genvar requester_idx, index_bit_idx, term_requester_idx;
    generate
        for (requester_idx = 0; requester_idx < REQUESTERS; requester_idx = requester_idx + 1) begin : g_prefix
            if (requester_idx == 0) begin : g_first
                assign masked_lower_request[requester_idx] = 1'b0;
                assign unmasked_lower_request[requester_idx] = 1'b0;
            end else begin : g_rest
                assign masked_lower_request[requester_idx] = |masked_requests[requester_idx-1:0];
                assign unmasked_lower_request[requester_idx] = |request_bits[requester_idx-1:0];
            end
            assign masked_grant_onehot[requester_idx] = masked_requests[requester_idx] & ~masked_lower_request[requester_idx];
            assign unmasked_grant_onehot[requester_idx] = request_bits[requester_idx] & ~unmasked_lower_request[requester_idx];
        end
    endgenerate
    // A lower request exists iff its lowest-set-bit grant is below j:
    // OR(masked_grant_onehot[j-1:0]) == OR(masked_requests[j-1:0]), likewise for gu. Thus mm/mu
    // are also exactly the old next-mask candidates, including no requests.
    wire [IDX_WIDTH-1:0] picked_index;                     // IDX_WIDTH = 2 (3 inside MSHR) bits
    generate
        for (index_bit_idx = 0; index_bit_idx < IDX_WIDTH; index_bit_idx = index_bit_idx + 1) begin : g_index_bit
            wire [REQUESTERS-1:0] index_terms;                        // REQUESTERS encoded grant terms per bit
            for (term_requester_idx = 0; term_requester_idx < REQUESTERS; term_requester_idx = term_requester_idx + 1) begin : g_term
                if (((term_requester_idx >> index_bit_idx) & 1) != 0) begin : g_set          // bit index_bit_idx of the requester number, 1-bit test
                    assign index_terms[term_requester_idx] = grant_onehot[term_requester_idx];
                end else begin : g_clear
                    assign index_terms[term_requester_idx] = 1'b0;
                end
            end
            assign picked_index[index_bit_idx] = |index_terms;
        end
    endgenerate
    always @* begin
        grant_onehot = any_masked_request ? masked_grant_onehot : unmasked_grant_onehot;
        grant_index = picked_index;
    end
    assign any_request = |request_bits;

    wire [REQUESTERS-1:0] after_last_grant_mask_next = any_masked_request ? masked_lower_request : unmasked_lower_request;
    always @(posedge clk) begin
        if (rst)
            after_last_grant_mask_q <= {REQUESTERS{1'b0}};
        else if (grant_taken && any_request)
            after_last_grant_mask_q <= after_last_grant_mask_next;
    end

endmodule

`default_nettype wire
