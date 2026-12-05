`ifndef L2_AXI_ID_RETAG_V
`define L2_AXI_ID_RETAG_V
`default_nettype none
module l2_axi_id_retag #(
    parameter IN_ID_WIDTH  = 8,
    parameter OUT_ID_WIDTH = 6
) (
    input  wire                    clk,
    input  wire                    rst,
    input  wire                    allocate_valid,
    input  wire [IN_ID_WIDTH-1:0]  allocate_id,
    output wire                    free_tag_valid,
    output wire [OUT_ID_WIDTH-1:0] free_tag,
    input  wire [OUT_ID_WIDTH-1:0] lookup_tag,
    output wire [IN_ID_WIDTH-1:0]  lookup_id,
    input  wire                    release_valid,
    input  wire [OUT_ID_WIDTH-1:0] release_tag
);
    localparam TAGS = 1 << OUT_ID_WIDTH;
    reg  [TAGS-1:0]             tag_busy_q;
    reg  [TAGS*IN_ID_WIDTH-1:0] tag_id_q;
    wire [TAGS-1:0]             free_onehot;
    wire [TAGS-1:0]             lookup_onehot;
    wire [TAGS-1:0]             release_onehot;
    reg  [OUT_ID_WIDTH-1:0]     free_tag_number;
    reg  [IN_ID_WIDTH-1:0]      lookup_id_select;
    integer                     tag_idx;
    integer                     busy_tag_idx;
    integer                     table_tag_idx;
    genvar                      tag_gen;
    generate
        for (tag_gen = 0; tag_gen < TAGS; tag_gen = tag_gen + 1) begin : g_tag
            if (tag_gen == 0) begin : g_first
                assign free_onehot[tag_gen] = ~tag_busy_q[tag_gen];
            end else begin : g_rest
                assign free_onehot[tag_gen] = ~tag_busy_q[tag_gen] & (&tag_busy_q[tag_gen-1:0]);
            end
            assign lookup_onehot[tag_gen]  = (lookup_tag == tag_gen);
            assign release_onehot[tag_gen] = (release_tag == tag_gen);
        end
    endgenerate
    always @* begin : encode_proc
        free_tag_number  = {OUT_ID_WIDTH{1'b0}};
        lookup_id_select = {IN_ID_WIDTH{1'b0}};
        for (tag_idx = 0; tag_idx < TAGS; tag_idx = tag_idx + 1) begin
            free_tag_number  = free_tag_number
                             | ({OUT_ID_WIDTH{free_onehot[tag_idx]}} & tag_idx[OUT_ID_WIDTH-1:0]);
            lookup_id_select = lookup_id_select
                             | ({IN_ID_WIDTH{lookup_onehot[tag_idx]}} & tag_id_q[tag_idx*IN_ID_WIDTH +: IN_ID_WIDTH]);
        end
    end
    assign free_tag_valid = ~(&tag_busy_q);
    assign free_tag       = free_tag_number;
    assign lookup_id      = lookup_id_select;
    always @(posedge clk) begin : busy_proc
        if (rst) begin
            tag_busy_q <= {TAGS{1'b0}};
        end else begin
            for (busy_tag_idx = 0; busy_tag_idx < TAGS; busy_tag_idx = busy_tag_idx + 1) begin
                if (allocate_valid && free_onehot[busy_tag_idx]) begin
                    tag_busy_q[busy_tag_idx] <= 1'b1;
                end else if (release_valid && release_onehot[busy_tag_idx]) begin
                    tag_busy_q[busy_tag_idx] <= 1'b0;
                end
            end
        end
    end
    always @(posedge clk) begin : table_proc
        for (table_tag_idx = 0; table_tag_idx < TAGS; table_tag_idx = table_tag_idx + 1) begin
            if (allocate_valid && free_onehot[table_tag_idx]) begin
                tag_id_q[table_tag_idx*IN_ID_WIDTH +: IN_ID_WIDTH] <= allocate_id;
            end
        end
    end
endmodule
`default_nettype wire
`endif
