`ifndef L1D_BANK_S3_V
`define L1D_BANK_S3_V
`default_nettype none
`include "l1d_defines.vh"
module l1d_bank_s3 #(
    `L1D_PARAMS,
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
    `include "l1d_fields.vh"
    localparam [7:0]          LINE_BURST_LEN  = AXI_BURST_LEN;
    localparam [2:0]          FULL_BEAT_SIZE = AXI_BURST_SIZE[2:0];
    localparam [OFFSET_WIDTH-1:0] ZERO_LINE_OFFSET   = {OFFSET_WIDTH{1'b0}};
    input  wire                        clk;
    input  wire                        rst;
    input  wire [LINE_WIDTH-1:0]           s3_old_line;
    input  wire [LINE_BYTES-1:0]       s3_amo_byte_en;
    input  wire [OFFSET_WIDTH-1:0]         s3_amo_byte_offset;
    input  wire [WRITE_DATA_WIDTH-1:0] s3_amo_new_word;
    output reg  [LINE_WIDTH-1:0]           s3_merged_line;
    input  wire                        s2_rsp_valid;
    input  wire [RSP_WIDTH-1:0]           s2_rsp_packet;
    input  wire [SEAT_IDX_WIDTH-1:0]           s2_seat;
    input  wire                        mshr_rsp_valid;
    input  wire [RSP_WIDTH-1:0]           mshr_rsp_packet;
    input  wire [SEAT_IDX_WIDTH-1:0]           mshr_rsp_seat;
    output wire                        mshr_rsp_taken;
    input  wire                        nc_rsp_valid;
    input  wire [RSP_WIDTH-1:0]           nc_rsp_packet;
    input  wire [SEAT_IDX_WIDTH-1:0]           nc_rsp_seat;
    output wire                        nc_rsp_taken;
    input  wire                        miss_rsp_push_ok;
    input  wire [RSP_FREE_CNT_WIDTH-1:0]           lsu_response_fifo_free_0;
    input  wire [RSP_FREE_CNT_WIDTH-1:0]           lsu_response_fifo_free_1;
    input  wire [RSP_FREE_CNT_WIDTH-1:0]           lsu_response_fifo_free_2;
    input  wire [RSP_FREE_CNT_WIDTH-1:0]           lsu_response_fifo_free_3;
    wire [4*RSP_FREE_CNT_WIDTH-1:0] rsp_fifo_free_all = {lsu_response_fifo_free_3, lsu_response_fifo_free_2, lsu_response_fifo_free_1, lsu_response_fifo_free_0};
    output wire                        lsu_response_valid;
    output wire [RSP_WIDTH-1:0]           lsu_response_packet;
    output wire [LSU_PORTS-1:0]        own_response_push_port;
    output reg                         done_valid;
    output reg  [SEAT_IDX_WIDTH-1:0]           done_seat;
    input  wire                        mshr_rd_valid;
    output wire                        mshr_rd_ready;
    input  wire [LINE_ADDR_WIDTH-1:0]      mshr_rd_line_addr;
    input  wire [MSHR_ID_WIDTH-1:0]        mshr_rd_entry_id;
    input  wire                        mshr_rd_unique;
    input  wire                        nc_rd_valid;
    output wire                        nc_rd_ready;
    input  wire [ADDR_WIDTH-1:0]           nc_rd_addr;
    input  wire [2:0]                  nc_rd_size;
    input  wire                        vc_wr_valid;
    output wire                        vc_wr_ready;
    input  wire [LINE_ADDR_WIDTH-1:0]      vc_wr_line_addr;
    input  wire [VC_ID_WIDTH-1:0]          vc_wr_slot_id;
    input  wire [LINE_WIDTH-1:0]           vc_wr_data;
    input  wire                        nc_wr_valid;
    output wire                        nc_wr_ready;
    input  wire [ADDR_WIDTH-1:0]           nc_wr_addr;
    input  wire [2:0]                  nc_wr_size;
    input  wire [AXI_DATA_WIDTH-1:0]       nc_wr_data;
    input  wire [AXI_STROBE_WIDTH-1:0]       nc_wr_strobe;
    output wire                        axi_read_req_valid;
    input  wire                        axi_read_req_ready;
    output wire [AXI_ADDR_WIDTH-1:0]       axi_read_req_addr;
    output wire [7:0]                  axi_read_req_burst_len;
    output wire [2:0]                  axi_read_req_size;
    output wire [AXI_SUB_ID_WIDTH-1:0]      axi_read_req_sub_id;
    output wire                        axi_read_req_non_cacheable;
    output wire                        axi_read_req_unique;
    output wire                        axi_write_req_valid;
    input  wire                        axi_write_req_ready;
    output wire [AXI_ADDR_WIDTH-1:0]       axi_write_req_addr;
    output wire [7:0]                  axi_write_req_burst_len;
    output wire [2:0]                  axi_write_req_size;
    output wire [AXI_SUB_ID_WIDTH-1:0]      axi_write_req_sub_id;
    output wire                        axi_write_req_non_cacheable;
    output wire [LINE_WIDTH-1:0]           axi_write_req_data;
    output wire [AXI_STROBE_WIDTH-1:0]       axi_write_req_strobe;
    localparam WORD_BYTES        = WRITE_DATA_WIDTH / 8;
    localparam WORD_LOW_WIDTH    = $clog2(WORD_BYTES);
    localparam WORDS_PER_LINE    = LINE_BYTES / WORD_BYTES;
    wire [WORD_LOW_WIDTH-1:0] amo_low_offset  = s3_amo_byte_offset[WORD_LOW_WIDTH-1:0];
    wire [OFFSET_WIDTH-WORD_LOW_WIDTH-1:0] amo_word_index = s3_amo_byte_offset[OFFSET_WIDTH-1:WORD_LOW_WIDTH];
    wire [2*WRITE_DATA_WIDTH-1:0] word_in_place = {{WRITE_DATA_WIDTH{1'b0}}, s3_amo_new_word} << {amo_low_offset, 3'b000};
    wire [WRITE_DATA_WIDTH-1:0] word_in_place_low  = word_in_place[WRITE_DATA_WIDTH-1:0];
    wire [WRITE_DATA_WIDTH-1:0] word_in_place_high = word_in_place[2*WRITE_DATA_WIDTH-1:WRITE_DATA_WIDTH];
    integer merge_byte_idx;
    reg     in_low_word;
    reg     in_high_word;
    reg [7:0] amo_byte;
    always @* begin
        for (merge_byte_idx = 0; merge_byte_idx < LINE_BYTES; merge_byte_idx = merge_byte_idx + 1) begin
            in_low_word  = (amo_word_index == (merge_byte_idx / WORD_BYTES))
                         && ((merge_byte_idx % WORD_BYTES) >= amo_low_offset);
            in_high_word = ((merge_byte_idx / WORD_BYTES) > 0)
                         && (amo_word_index == (merge_byte_idx / WORD_BYTES) - 1)
                         && ((merge_byte_idx % WORD_BYTES) <  amo_low_offset);
            amo_byte = ({8{in_low_word}}  & word_in_place_low [(merge_byte_idx % WORD_BYTES)*8 +: 8])
                     | ({8{in_high_word}} & word_in_place_high[(merge_byte_idx % WORD_BYTES)*8 +: 8]);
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
    reg [LSU_PORTS-1:0] s2_push_port_onehot;
    reg [LSU_PORTS-1:0] miss_push_port_onehot;
    integer             push_port_idx;
    always @* begin
        for (push_port_idx = 0; push_port_idx < LSU_PORTS; push_port_idx = push_port_idx + 1) begin
            s2_push_port_onehot[push_port_idx]   = s2_rsp_push && (s2_rsp_packet[RSP_PORT_LSB +: PORT_IDX_WIDTH] == push_port_idx[PORT_IDX_WIDTH-1:0]);
            miss_push_port_onehot[push_port_idx] = !s2_rsp_push && (mshr_rsp_valid ? (mshr_rsp_packet[RSP_PORT_LSB +: PORT_IDX_WIDTH] == push_port_idx[PORT_IDX_WIDTH-1:0])
                                                                      : (nc_rsp_valid && (nc_rsp_packet[RSP_PORT_LSB +: PORT_IDX_WIDTH] == push_port_idx[PORT_IDX_WIDTH-1:0])));
        end
    end
    assign own_response_push_port = s2_push_port_onehot | (miss_push_port_onehot & {LSU_PORTS{miss_rsp_push_ok}});
    always @* begin
        done_valid = lsu_response_valid;
        done_seat  = s2_rsp_push ? s2_seat : (mshr_rsp_take ? mshr_rsp_seat : nc_rsp_seat);
    end
    wire [ADDR_WIDTH-1:0] mshr_rd_addr = {mshr_rd_line_addr, ZERO_LINE_OFFSET};
    wire [ADDR_WIDTH-1:0] read_req_addr = mshr_rd_valid ? mshr_rd_addr : nc_rd_addr;
    assign axi_read_req_valid   = mshr_rd_valid || nc_rd_valid;
    assign mshr_rd_ready = axi_read_req_ready && mshr_rd_valid;
    assign nc_rd_ready = axi_read_req_ready && !mshr_rd_valid;
    assign axi_read_req_addr    = read_req_addr;
    assign axi_read_req_burst_len     = mshr_rd_valid ? LINE_BURST_LEN : 8'd0;
    assign axi_read_req_size    = mshr_rd_valid ? FULL_BEAT_SIZE : nc_rd_size;
    assign axi_read_req_sub_id     = mshr_rd_valid ? mshr_rd_entry_id : {AXI_SUB_ID_WIDTH{1'b0}};
    assign axi_read_req_non_cacheable      = !mshr_rd_valid;
    assign axi_read_req_unique  = mshr_rd_valid && mshr_rd_unique;
    wire [ADDR_WIDTH-1:0] vc_wr_addr = {vc_wr_line_addr, ZERO_LINE_OFFSET};
    wire [ADDR_WIDTH-1:0] write_req_addr  = vc_wr_valid ? vc_wr_addr : nc_wr_addr;
    wire [LINE_WIDTH-1:0] nc_wr_line  = {{(LINE_WIDTH-AXI_DATA_WIDTH){1'b0}}, nc_wr_data};
    assign axi_write_req_valid    = vc_wr_valid || nc_wr_valid;
    assign vc_wr_ready = axi_write_req_ready && vc_wr_valid;
    assign nc_wr_ready  = axi_write_req_ready && !vc_wr_valid;
    assign axi_write_req_addr     = write_req_addr;
    assign axi_write_req_burst_len      = vc_wr_valid ? LINE_BURST_LEN : 8'd0;
    assign axi_write_req_size     = vc_wr_valid ? FULL_BEAT_SIZE : nc_wr_size;
    assign axi_write_req_sub_id      = vc_wr_valid ? vc_wr_slot_id : {AXI_SUB_ID_WIDTH{1'b0}};
    assign axi_write_req_non_cacheable       = !vc_wr_valid;
    assign axi_write_req_data     = vc_wr_valid ? vc_wr_data : nc_wr_line;
    assign axi_write_req_strobe     = vc_wr_valid ? {AXI_STROBE_WIDTH{1'b1}} : nc_wr_strobe;
endmodule
`default_nettype wire
`endif
