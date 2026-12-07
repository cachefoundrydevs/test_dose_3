`ifndef L1D_BANK_S3_V
`define L1D_BANK_S3_V
`default_nettype none
`include "l1d_defines.vh"
module l1d_bank_s3 #(
    parameter BANK_ID = 0
) (
    clk, rst,
    s3_old_line, s3_amo_byte_en, s3_amo_byte_offset, s3_amo_new_word, s3_merged_line,
    s2_rsp_valid, s2_rsp_packet, s2_seat,
    mshr_rsp_valid, mshr_rsp_packet, mshr_rsp_seat, mshr_rsp_taken,
    nc_rsp_valid, nc_rsp_packet, nc_rsp_seat, nc_rsp_taken,
    miss_rsp_push_ok, lsu_response_fifo_free_0, lsu_response_fifo_free_1, lsu_response_fifo_free_2, lsu_response_fifo_free_3,
    lsu_response_valid, lsu_response_packet, own_response_push_port, done_valid, done_seat,
    mshr_rd_valid, mshr_rd_ready, mshr_rd_line_addr, mshr_rd_entry_id, mshr_rd_unique,
    nc_rd_valid, nc_rd_ready, nc_rd_addr, nc_rd_size,
    vc_wr_valid, vc_wr_ready, vc_wr_line_addr, vc_wr_slot_id, vc_wr_data,
    nc_wr_valid, nc_wr_ready, nc_wr_addr, nc_wr_size, nc_wr_data, nc_wr_strobe,
    axi_read_req_valid, axi_read_req_ready, axi_read_req_addr, axi_read_req_burst_len, axi_read_req_size,
    axi_read_req_sub_id, axi_read_req_non_cacheable, axi_read_req_unique,
    axi_write_req_valid, axi_write_req_ready, axi_write_req_addr, axi_write_req_burst_len, axi_write_req_size,
    axi_write_req_sub_id, axi_write_req_non_cacheable, axi_write_req_data, axi_write_req_strobe
);
    `include "l1d_encodings.vh"
    input  wire                        clk;
    input  wire                        rst;
    input  wire [511:0]           s3_old_line;
    input  wire [63:0]       s3_amo_byte_en;
    input  wire [5:0]         s3_amo_byte_offset;
    input  wire [63:0] s3_amo_new_word;
    output reg  [511:0]           s3_merged_line;
    input  wire                        s2_rsp_valid;
    input  wire [73:0]           s2_rsp_packet;
    input  wire [2:0]           s2_seat;
    input  wire                        mshr_rsp_valid;
    input  wire [73:0]           mshr_rsp_packet;
    input  wire [2:0]           mshr_rsp_seat;
    output wire                        mshr_rsp_taken;
    input  wire                        nc_rsp_valid;
    input  wire [73:0]           nc_rsp_packet;
    input  wire [2:0]           nc_rsp_seat;
    output wire                        nc_rsp_taken;
    input  wire                        miss_rsp_push_ok;
    input  wire [2:0]           lsu_response_fifo_free_0;
    input  wire [2:0]           lsu_response_fifo_free_1;
    input  wire [2:0]           lsu_response_fifo_free_2;
    input  wire [2:0]           lsu_response_fifo_free_3;
    wire [11:0] rsp_fifo_free_all = {lsu_response_fifo_free_3, lsu_response_fifo_free_2, lsu_response_fifo_free_1, lsu_response_fifo_free_0};
    output wire                        lsu_response_valid;
    output wire [73:0]           lsu_response_packet;
    output wire [3:0]        own_response_push_port;
    output reg                         done_valid;
    output reg  [2:0]           done_seat;
    input  wire                        mshr_rd_valid;
    output wire                        mshr_rd_ready;
    input  wire [57:0]      mshr_rd_line_addr;
    input  wire [2:0]        mshr_rd_entry_id;
    input  wire                        mshr_rd_unique;
    input  wire                        nc_rd_valid;
    output wire                        nc_rd_ready;
    input  wire [63:0]           nc_rd_addr;
    input  wire [2:0]                  nc_rd_size;
    input  wire                        vc_wr_valid;
    output wire                        vc_wr_ready;
    input  wire [57:0]      vc_wr_line_addr;
    input  wire [2:0]          vc_wr_slot_id;
    input  wire [511:0]           vc_wr_data;
    input  wire                        nc_wr_valid;
    output wire                        nc_wr_ready;
    input  wire [63:0]           nc_wr_addr;
    input  wire [2:0]                  nc_wr_size;
    input  wire [127:0]       nc_wr_data;
    input  wire [15:0]       nc_wr_strobe;
    output wire                        axi_read_req_valid;
    input  wire                        axi_read_req_ready;
    output wire [63:0]       axi_read_req_addr;
    output wire [7:0]                  axi_read_req_burst_len;
    output wire [2:0]                  axi_read_req_size;
    output wire [2:0]      axi_read_req_sub_id;
    output wire                        axi_read_req_non_cacheable;
    output wire                        axi_read_req_unique;
    output wire                        axi_write_req_valid;
    input  wire                        axi_write_req_ready;
    output wire [63:0]       axi_write_req_addr;
    output wire [7:0]                  axi_write_req_burst_len;
    output wire [2:0]                  axi_write_req_size;
    output wire [2:0]      axi_write_req_sub_id;
    output wire                        axi_write_req_non_cacheable;
    output wire [511:0]           axi_write_req_data;
    output wire [15:0]       axi_write_req_strobe;
    wire [2:0] amo_low_offset  = s3_amo_byte_offset[2:0];
    wire [2:0] amo_word_index = s3_amo_byte_offset[5:3];
    wire [127:0] word_in_place = {{64{1'b0}}, s3_amo_new_word} << {amo_low_offset, 3'b000};
    wire [63:0] word_in_place_low  = word_in_place[63:0];
    wire [63:0] word_in_place_high = word_in_place[127:64];
    integer merge_byte_idx;
    reg     in_low_word;
    reg     in_high_word;
    reg [7:0] amo_byte;
    always @* begin
        for (merge_byte_idx = 0; merge_byte_idx < 64; merge_byte_idx = merge_byte_idx + 1) begin
            in_low_word  = (amo_word_index == (merge_byte_idx / 8))
                         && ((merge_byte_idx % 8) >= amo_low_offset);
            in_high_word = ((merge_byte_idx / 8) > 0)
                         && (amo_word_index == (merge_byte_idx / 8) - 1)
                         && ((merge_byte_idx % 8) <  amo_low_offset);
            amo_byte = ({8{in_low_word}}  & word_in_place_low [(merge_byte_idx % 8)*8 +: 8])
                     | ({8{in_high_word}} & word_in_place_high[(merge_byte_idx % 8)*8 +: 8]);
            s3_merged_line[merge_byte_idx*8 +: 8] = s3_amo_byte_en[merge_byte_idx] ? amo_byte : s3_old_line[merge_byte_idx*8 +: 8];
        end
    end
    wire s2_rsp_push = s2_rsp_valid;
    wire mshr_rsp_take = !s2_rsp_push && mshr_rsp_valid && miss_rsp_push_ok;
    wire nc_rsp_take = !s2_rsp_push && !mshr_rsp_valid && nc_rsp_valid && miss_rsp_push_ok;
    wire miss_rsp_push = mshr_rsp_take || nc_rsp_take;
    assign mshr_rsp_taken = mshr_rsp_take;
    assign nc_rsp_taken = nc_rsp_take;
    assign lsu_response_valid  = s2_rsp_push || miss_rsp_push;
    assign lsu_response_packet = s2_rsp_push ? s2_rsp_packet : (mshr_rsp_take ? mshr_rsp_packet : nc_rsp_packet);
    reg [3:0] s2_push_port_onehot;
    reg [3:0] miss_push_port_onehot;
    integer             push_port_idx;
    always @* begin
        for (push_port_idx = 0; push_port_idx < 4; push_port_idx = push_port_idx + 1) begin
            s2_push_port_onehot[push_port_idx]   = s2_rsp_push && (s2_rsp_packet[72 +: 2] == push_port_idx[1:0]);
            miss_push_port_onehot[push_port_idx] = !s2_rsp_push && (mshr_rsp_valid ? (mshr_rsp_packet[72 +: 2] == push_port_idx[1:0])
                                                                      : (nc_rsp_valid && (nc_rsp_packet[72 +: 2] == push_port_idx[1:0])));
        end
    end
    assign own_response_push_port = s2_push_port_onehot | (miss_push_port_onehot & {4{miss_rsp_push_ok}});
    always @* begin
        done_valid = lsu_response_valid;
        done_seat  = s2_rsp_push ? s2_seat : (mshr_rsp_take ? mshr_rsp_seat : nc_rsp_seat);
    end
    wire [63:0] mshr_rd_addr = {mshr_rd_line_addr, 6'd0};
    wire [63:0] read_req_addr = mshr_rd_valid ? mshr_rd_addr : nc_rd_addr;
    assign axi_read_req_valid   = mshr_rd_valid || nc_rd_valid;
    assign mshr_rd_ready = axi_read_req_ready && mshr_rd_valid;
    assign nc_rd_ready = axi_read_req_ready && !mshr_rd_valid;
    assign axi_read_req_addr    = read_req_addr;
    assign axi_read_req_burst_len     = mshr_rd_valid ? 8'd3 : 8'd0;
    assign axi_read_req_size    = mshr_rd_valid ? 3'd4 : nc_rd_size;
    assign axi_read_req_sub_id     = mshr_rd_valid ? mshr_rd_entry_id : {3{1'b0}};
    assign axi_read_req_non_cacheable      = !mshr_rd_valid;
    assign axi_read_req_unique  = mshr_rd_valid && mshr_rd_unique;
    wire [63:0] vc_wr_addr = {vc_wr_line_addr, 6'd0};
    wire [63:0] write_req_addr  = vc_wr_valid ? vc_wr_addr : nc_wr_addr;
    wire [511:0] nc_wr_line  = {{384{1'b0}}, nc_wr_data};
    assign axi_write_req_valid    = vc_wr_valid || nc_wr_valid;
    assign vc_wr_ready = axi_write_req_ready && vc_wr_valid;
    assign nc_wr_ready  = axi_write_req_ready && !vc_wr_valid;
    assign axi_write_req_addr     = write_req_addr;
    assign axi_write_req_burst_len      = vc_wr_valid ? 8'd3 : 8'd0;
    assign axi_write_req_size     = vc_wr_valid ? 3'd4 : nc_wr_size;
    assign axi_write_req_sub_id      = vc_wr_valid ? vc_wr_slot_id : {3{1'b0}};
    assign axi_write_req_non_cacheable       = !vc_wr_valid;
    assign axi_write_req_data     = vc_wr_valid ? vc_wr_data : nc_wr_line;
    assign axi_write_req_strobe     = vc_wr_valid ? {16{1'b1}} : nc_wr_strobe;
endmodule
`default_nettype wire
`endif
