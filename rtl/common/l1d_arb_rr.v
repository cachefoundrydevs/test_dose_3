`default_nettype none
module l1d_arb_rr #(
    parameter REQUESTERS     = 4,
    parameter IDX_WIDTH = (REQUESTERS > 1) ? $clog2(REQUESTERS) : 1
) (
    input  wire             clk,
    input  wire             rst,
    input  wire [REQUESTERS-1:0]     request_bits,
    input  wire             grant_taken,
    output reg  [REQUESTERS-1:0]     grant_onehot,
    output reg  [IDX_WIDTH-1:0] grant_index,
    output wire             any_request
);
    reg  [REQUESTERS-1:0] after_last_grant_mask_q;
    wire [REQUESTERS-1:0] masked_requests = request_bits & after_last_grant_mask_q;
    wire         any_masked_request = |masked_requests;
    wire [REQUESTERS-1:0] masked_grant_onehot, unmasked_grant_onehot;
    wire [REQUESTERS-1:0] masked_lower_request, unmasked_lower_request;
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
    wire [IDX_WIDTH-1:0] picked_index;
    generate
        for (index_bit_idx = 0; index_bit_idx < IDX_WIDTH; index_bit_idx = index_bit_idx + 1) begin : g_index_bit
            wire [REQUESTERS-1:0] index_terms;
            for (term_requester_idx = 0; term_requester_idx < REQUESTERS; term_requester_idx = term_requester_idx + 1) begin : g_term
                if (((term_requester_idx >> index_bit_idx) & 1) != 0) begin : g_set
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
