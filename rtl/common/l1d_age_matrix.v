`default_nettype none
module l1d_age_matrix #(
    parameter ENTRIES     = 8,
    parameter IDX_WIDTH = (ENTRIES > 1) ? $clog2(ENTRIES) : 1,
    parameter ONEHOT_ALLOCATE = 0,
    parameter ONEHOT_ENCODE   = 0,
    parameter MULTI_ALLOCATE  = 0,
    parameter MULTI_GROUPS = 4
) (
    input  wire             clk,
    input  wire             rst,
    input  wire             allocate_valid,
    input  wire [IDX_WIDTH-1:0] allocate_index,
    input  wire [ENTRIES-1:0]     allocate_onehot,
    input  wire [MULTI_GROUPS*ENTRIES-1:0] allocate_group_onehot,
    input  wire [ENTRIES-1:0]     candidate_mask,
    output wire [ENTRIES*ENTRIES-1:0]   older_than_flat,
    output reg  [ENTRIES-1:0]     oldest_onehot,
    output wire [IDX_WIDTH-1:0] oldest_index,
    output wire             any_candidate
);
    reg [ENTRIES-1:0] older_than [0:ENTRIES-1];
    integer entry_idx;
    reg [ENTRIES-1:0] allocated_now_mask;
    reg [ENTRIES-1:0] later_groups_mask [0:MULTI_GROUPS-1];
    reg [ENTRIES-1:0] older_row_next [0:ENTRIES-1];
    integer     group_idx;
    integer     later_group_idx;
    integer     row_idx;
    always @* begin
        allocated_now_mask = {ENTRIES{1'b0}};
        for (group_idx = 0; group_idx < MULTI_GROUPS; group_idx = group_idx + 1) begin
            allocated_now_mask = allocated_now_mask | allocate_group_onehot[group_idx*ENTRIES +: ENTRIES];
            later_groups_mask[group_idx] = {ENTRIES{1'b0}};
            for (later_group_idx = group_idx + 1; later_group_idx < MULTI_GROUPS; later_group_idx = later_group_idx + 1)
                later_groups_mask[group_idx] = later_groups_mask[group_idx] | allocate_group_onehot[later_group_idx*ENTRIES +: ENTRIES];
        end
        for (row_idx = 0; row_idx < ENTRIES; row_idx = row_idx + 1) begin
            older_row_next[row_idx] = older_than[row_idx] | allocated_now_mask;
            for (group_idx = 0; group_idx < MULTI_GROUPS; group_idx = group_idx + 1)
                if (allocate_group_onehot[group_idx*ENTRIES + row_idx]) older_row_next[row_idx] = later_groups_mask[group_idx];
        end
    end
    always @(posedge clk) begin
        if (rst) begin
            for (entry_idx = 0; entry_idx < ENTRIES; entry_idx = entry_idx + 1)
                older_than[entry_idx] <= {ENTRIES{1'b0}};
        end else if (MULTI_ALLOCATE != 0) begin
            for (entry_idx = 0; entry_idx < ENTRIES; entry_idx = entry_idx + 1)
                older_than[entry_idx] <= older_row_next[entry_idx];
        end else if (allocate_valid) begin
            for (entry_idx = 0; entry_idx < ENTRIES; entry_idx = entry_idx + 1) begin
                if (ONEHOT_ALLOCATE != 0) begin
                    if (allocate_onehot[entry_idx]) older_than[entry_idx] <= {ENTRIES{1'b0}};
                    else                    older_than[entry_idx] <= older_than[entry_idx] | allocate_onehot;
                end else begin
                    if (entry_idx[IDX_WIDTH-1:0] == allocate_index) older_than[entry_idx] <= {ENTRIES{1'b0}};
                    else                older_than[entry_idx][allocate_index] <= 1'b1;
                end
            end
        end
    end
    genvar flat_row_idx;
    generate
        for (flat_row_idx = 0; flat_row_idx < ENTRIES; flat_row_idx = flat_row_idx + 1) begin : g_flat_row
            assign older_than_flat[flat_row_idx*ENTRIES +: ENTRIES] = older_than[flat_row_idx];
        end
    endgenerate
    integer candidate_idx;
    integer rival_idx;
    always @* begin
        for (candidate_idx = 0; candidate_idx < ENTRIES; candidate_idx = candidate_idx + 1) begin
            oldest_onehot[candidate_idx] = candidate_mask[candidate_idx];
            for (rival_idx = 0; rival_idx < ENTRIES; rival_idx = rival_idx + 1)
                if (rival_idx != candidate_idx && candidate_mask[rival_idx] && older_than[rival_idx][candidate_idx])
                    oldest_onehot[candidate_idx] = 1'b0;
        end
    end
    generate
        if (ONEHOT_ENCODE != 0) begin : g_onehot_encode
            reg [IDX_WIDTH-1:0] oldest_index_or;
            integer encode_idx;
            always @* begin
                oldest_index_or = {IDX_WIDTH{1'b0}};
                for (encode_idx = 0; encode_idx < ENTRIES; encode_idx = encode_idx + 1)
                    if (oldest_onehot[encode_idx]) oldest_index_or = oldest_index_or | encode_idx[IDX_WIDTH-1:0];
            end
            assign oldest_index  = oldest_index_or;
            assign any_candidate = |oldest_onehot;
        end else begin : g_priority_encode
            l1d_pri_enc #(.REQUESTERS(ENTRIES), .IDX_WIDTH(IDX_WIDTH)) u_oldest_priority_encoder (
                .request_bits     (oldest_onehot),
                .lowest_set_index (oldest_index),
                .any_set          (any_candidate)
            );
        end
    endgenerate
endmodule
`default_nettype wire
