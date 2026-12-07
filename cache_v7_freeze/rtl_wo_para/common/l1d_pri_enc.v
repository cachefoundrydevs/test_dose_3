`default_nettype none
module l1d_pri_enc #(
    parameter REQUESTERS     = 4,
    parameter IDX_WIDTH = (REQUESTERS > 1) ? $clog2(REQUESTERS) : 1
) (
    input  wire [REQUESTERS-1:0]     request_bits,
    output reg  [IDX_WIDTH-1:0] lowest_set_index,
    output wire             any_set
);
    integer request_idx;
    always @* begin
        lowest_set_index = {IDX_WIDTH{1'b0}};
        for (request_idx = REQUESTERS - 1; request_idx >= 0; request_idx = request_idx - 1)
            if (request_bits[request_idx]) lowest_set_index = request_idx[IDX_WIDTH-1:0];
    end
    assign any_set = |request_bits;
endmodule
`default_nettype wire
