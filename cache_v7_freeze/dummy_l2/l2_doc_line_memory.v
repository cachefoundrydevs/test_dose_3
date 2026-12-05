`ifndef L2_DOC_LINE_MEMORY_V
`define L2_DOC_LINE_MEMORY_V
`default_nettype none
module l2_doc_line_memory #(
    parameter L2_LATENCY        = 7,
    parameter ROM_BASE          = 64'h0000_0000_0001_0000,
    parameter ROM_BYTES         = 32768,
    parameter RAM_BASE          = 64'h0000_0000_0002_0000,
    parameter RAM_BYTES         = 131072,
    parameter INIT_FILE         = "rom_image.hex",
    parameter QUEUE_DEPTH       = 64,
    parameter LINE_BYTES        = 64,
    parameter PACKET_ADDR_WIDTH = 64,
    parameter MASTER_ID_WIDTH   = 2,
    parameter ID_WIDTH          = 6,
    parameter REQ_PACKET_WIDTH  = PACKET_ADDR_WIDTH + 1 + MASTER_ID_WIDTH + ID_WIDTH + LINE_BYTES*8 + 3,
    parameter RSP_PACKET_WIDTH  = MASTER_ID_WIDTH + ID_WIDTH + LINE_BYTES*8 + 2
) (
    input  wire                        clk,
    input  wire                        rst,
    input  wire [REQ_PACKET_WIDTH-1:0] request_packet,
    input  wire                        request_nc,
    input  wire [LINE_BYTES-1:0]       request_mask,
    output wire                        owns,
    input  wire                        request_valid,
    output wire                        request_ready,
    output wire                        response_valid,
    input  wire                        response_ready,
    output wire [RSP_PACKET_WIDTH-1:0] response_data
);
    localparam LINE_WIDTH     = LINE_BYTES * 8;
    localparam REQ_DATA_LSB   = 3;
    localparam REQ_TRID_LSB   = REQ_DATA_LSB + LINE_WIDTH;
    localparam REQ_MID_LSB    = REQ_TRID_LSB + ID_WIDTH;
    localparam REQ_RW_BIT     = REQ_MID_LSB + MASTER_ID_WIDTH;
    localparam REQ_ADDR_LSB   = REQ_RW_BIT + 1;
    localparam OFFSET_WIDTH   = $clog2(LINE_BYTES);
    localparam ROM_LINES      = ROM_BYTES / LINE_BYTES;
    localparam RAM_LINES      = RAM_BYTES / LINE_BYTES;
    localparam ROM_IDX_WIDTH  = $clog2(ROM_LINES);
    localparam RAM_IDX_WIDTH  = $clog2(RAM_LINES);
    localparam QUEUE_IDX_WIDTH = $clog2(QUEUE_DEPTH);
    localparam [PACKET_ADDR_WIDTH-1:0] ROM_START = ROM_BASE;
    localparam [PACKET_ADDR_WIDTH-1:0] RAM_START = RAM_BASE;
    wire [PACKET_ADDR_WIDTH-1:0] request_addr;
    wire                         request_is_write;
    wire [MASTER_ID_WIDTH-1:0]   request_master_id;
    wire [ID_WIDTH-1:0]          request_trid;
    wire [LINE_WIDTH-1:0]        request_line;
    wire                         in_rom;
    wire                         in_ram;
    wire [PACKET_ADDR_WIDTH-1:0] rom_line_index;
    wire [PACKET_ADDR_WIDTH-1:0] ram_line_index;
    wire [LINE_WIDTH-1:0]        read_line;
    wire [LINE_WIDTH-1:0]        answer_line;
    wire                         take_request;
    wire                         pop_answer;
    reg  [LINE_WIDTH-1:0]        rom_mem [0:ROM_LINES-1];
    reg  [LINE_WIDTH-1:0]        ram_mem [0:RAM_LINES-1];
    reg  [RSP_PACKET_WIDTH-1:0]  queue_packet [0:QUEUE_DEPTH-1];
    reg  [31:0]                  queue_due    [0:QUEUE_DEPTH-1];
    reg  [QUEUE_IDX_WIDTH-1:0]   head_ptr;
    reg  [QUEUE_IDX_WIDTH-1:0]   tail_ptr;
    reg  [QUEUE_IDX_WIDTH:0]     used_count;
    reg  [31:0]                  cycle_count;
    reg  [LINE_WIDTH-1:0]        merged_line;
    integer                      init_idx;
    integer                      byte_idx;
    assign request_addr      = request_packet[REQ_ADDR_LSB +: PACKET_ADDR_WIDTH];
    assign request_is_write  = request_packet[REQ_RW_BIT];
    assign request_master_id = request_packet[REQ_MID_LSB +: MASTER_ID_WIDTH];
    assign request_trid      = request_packet[REQ_TRID_LSB +: ID_WIDTH];
    assign request_line      = request_packet[REQ_DATA_LSB +: LINE_WIDTH];
    assign in_rom = (request_addr >= ROM_START) && (request_addr < ROM_START + ROM_BYTES);
    assign in_ram = (request_addr >= RAM_START) && (request_addr < RAM_START + RAM_BYTES);
    assign owns   = !request_nc && (in_rom || in_ram);
    assign rom_line_index = (request_addr - ROM_START) >> OFFSET_WIDTH;
    assign ram_line_index = (request_addr - RAM_START) >> OFFSET_WIDTH;
    initial begin : init_memory_proc
        for (init_idx = 0; init_idx < ROM_LINES; init_idx = init_idx + 1) begin
            rom_mem[init_idx] = {LINE_WIDTH{1'b0}};
        end
        for (init_idx = 0; init_idx < RAM_LINES; init_idx = init_idx + 1) begin
            ram_mem[init_idx] = {LINE_WIDTH{1'b0}};
        end
        $readmemh(INIT_FILE, rom_mem);
    end
    assign request_ready  = (used_count < QUEUE_DEPTH);
    assign response_valid = (used_count != 0) && (cycle_count >= queue_due[head_ptr]);
    assign response_data  = queue_packet[head_ptr];
    assign take_request   = request_valid && request_ready;
    assign pop_answer     = response_valid && response_ready;
    assign read_line   = in_rom ? rom_mem[rom_line_index[ROM_IDX_WIDTH-1:0]]
                                : ram_mem[ram_line_index[RAM_IDX_WIDTH-1:0]];
    assign answer_line = request_is_write ? {LINE_WIDTH{1'b0}} : read_line;
    always @(posedge clk) begin : queue_proc
        if (rst) begin
            head_ptr    <= {QUEUE_IDX_WIDTH{1'b0}};
            tail_ptr    <= {QUEUE_IDX_WIDTH{1'b0}};
            used_count  <= {(QUEUE_IDX_WIDTH+1){1'b0}};
            cycle_count <= 32'd0;
        end else begin
            cycle_count <= cycle_count + 32'd1;
            if (take_request) begin
                if (request_is_write && in_ram) begin
                    merged_line = ram_mem[ram_line_index[RAM_IDX_WIDTH-1:0]];
                    for (byte_idx = 0; byte_idx < LINE_BYTES; byte_idx = byte_idx + 1) begin
                        if (request_mask[byte_idx]) begin
                            merged_line[byte_idx*8 +: 8] = request_line[byte_idx*8 +: 8];
                        end
                    end
                    ram_mem[ram_line_index[RAM_IDX_WIDTH-1:0]] <= merged_line;
                end
                queue_packet[tail_ptr] <= {request_master_id, request_trid, answer_line, 1'b0, 1'b0};
                queue_due[tail_ptr]    <= cycle_count + L2_LATENCY;
                tail_ptr               <= tail_ptr + 1'b1;
            end
            if (pop_answer) begin
                head_ptr <= head_ptr + 1'b1;
            end
            used_count <= used_count + (take_request ? 1'b1 : 1'b0) - (pop_answer ? 1'b1 : 1'b0);
        end
    end
endmodule
`default_nettype wire
`endif
