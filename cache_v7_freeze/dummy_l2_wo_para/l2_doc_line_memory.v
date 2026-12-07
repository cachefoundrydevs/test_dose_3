`ifndef L2_DOC_LINE_MEMORY_V
`define L2_DOC_LINE_MEMORY_V
`default_nettype none
module l2_doc_line_memory #(
    parameter L2_LATENCY        = 7,
    parameter INIT_FILE         = "rom_image.hex"
) (
    input  wire                        clk,
    input  wire                        rst,
    input  wire [587:0]                request_packet,
    input  wire                        request_nc,
    input  wire [63:0]                 request_mask,
    output wire                        owns,
    input  wire                        request_valid,
    output wire                        request_ready,
    output wire                        response_valid,
    input  wire                        response_ready,
    output wire [521:0]                response_data
);
    wire [63:0]                  request_addr;
    wire                         request_is_write;
    wire [1:0]                   request_master_id;
    wire [5:0]                   request_trid;
    wire [511:0]                 request_line;
    wire                         in_rom;
    wire                         in_ram;
    wire [63:0]                  rom_line_index;
    wire [63:0]                  ram_line_index;
    wire [511:0]                 read_line;
    wire [511:0]                 answer_line;
    wire                         take_request;
    wire                         pop_answer;
    reg  [511:0]                 rom_mem [0:511];
    reg  [511:0]                 ram_mem [0:2047];
    reg  [521:0]                 queue_packet [0:63];
    reg  [31:0]                  queue_due    [0:63];
    reg  [5:0]                   head_ptr;
    reg  [5:0]                   tail_ptr;
    reg  [6:0]                   used_count;
    reg  [31:0]                  cycle_count;
    reg  [511:0]                 merged_line;
    integer                      init_idx;
    integer                      byte_idx;
    assign request_addr      = request_packet[524 +: 64];
    assign request_is_write  = request_packet[523];
    assign request_master_id = request_packet[521 +: 2];
    assign request_trid      = request_packet[515 +: 6];
    assign request_line      = request_packet[3 +: 512];
    assign in_rom = (request_addr >= 64'h0000_0000_0001_0000) && (request_addr < 64'h0000_0000_0001_0000 + 32768);
    assign in_ram = (request_addr >= 64'h0000_0000_0002_0000) && (request_addr < 64'h0000_0000_0002_0000 + 131072);
    assign owns   = !request_nc && (in_rom || in_ram);
    assign rom_line_index = (request_addr - 64'h0000_0000_0001_0000) >> 6;
    assign ram_line_index = (request_addr - 64'h0000_0000_0002_0000) >> 6;
    initial begin : init_memory_proc
        for (init_idx = 0; init_idx < 512; init_idx = init_idx + 1) begin
            rom_mem[init_idx] = {512{1'b0}};
        end
        for (init_idx = 0; init_idx < 2048; init_idx = init_idx + 1) begin
            ram_mem[init_idx] = {512{1'b0}};
        end
        $readmemh(INIT_FILE, rom_mem);
    end
    assign request_ready  = (used_count < 64);
    assign response_valid = (used_count != 0) && (cycle_count >= queue_due[head_ptr]);
    assign response_data  = queue_packet[head_ptr];
    assign take_request   = request_valid && request_ready;
    assign pop_answer     = response_valid && response_ready;
    assign read_line   = in_rom ? rom_mem[rom_line_index[8:0]]
                                : ram_mem[ram_line_index[10:0]];
    assign answer_line = request_is_write ? {512{1'b0}} : read_line;
    always @(posedge clk) begin : queue_proc
        if (rst) begin
            head_ptr    <= {6{1'b0}};
            tail_ptr    <= {6{1'b0}};
            used_count  <= {7{1'b0}};
            cycle_count <= 32'd0;
        end else begin
            cycle_count <= cycle_count + 32'd1;
            if (take_request) begin
                if (request_is_write && in_ram) begin
                    merged_line = ram_mem[ram_line_index[10:0]];
                    for (byte_idx = 0; byte_idx < 64; byte_idx = byte_idx + 1) begin
                        if (request_mask[byte_idx]) begin
                            merged_line[byte_idx*8 +: 8] = request_line[byte_idx*8 +: 8];
                        end
                    end
                    ram_mem[ram_line_index[10:0]] <= merged_line;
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
