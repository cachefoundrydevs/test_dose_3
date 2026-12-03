`timescale 1ns/1ps
`default_nettype none
`include "l1d_defines.vh"
module tb_eq_mshr_busy_pf #(`L1D_PARAMS) ();
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"
    localparam [2:0] ENTRY_IDLE    = 3'd0;
    localparam [2:0] ENTRY_SEND_READ_ADDR      = 3'd1;
    localparam [2:0] ENTRY_COLLECT_BEATS    = 3'd2;
    localparam [2:0] ENTRY_MERGE_STORE   = 3'd3;
    localparam [2:0] ENTRY_RESPOND    = 3'd4;
    localparam [2:0] ENTRY_WAIT_TOKEN   = 3'd5;
    localparam [2:0] ENTRY_INSTALL = 3'd6;
    localparam STORE_WORD_BYTES = WRITE_DATA_WIDTH / 8;           // STORE_WORD_BYTES = 8 bytes in the store data
    localparam BEAT_BYTES = AXI_DATA_WIDTH / 8;             // BEAT_BYTES = 16 bytes in one AXI beat
    localparam BEAT_OFFSET_WIDTH = $clog2(BEAT_BYTES);         // BEAT_OFFSET_WIDTH = 4 bits: byte inside a beat
    localparam BEATS_PER_LINE = LINE_BYTES / BEAT_BYTES;          // BEATS_PER_LINE = 4 beats in the line
    reg  clk;
    reg  rst;
    reg  allocate_valid;
    reg [LINE_ADDR_WIDTH-1:0] allocate_line_addr;
    reg  allocate_is_swap;
    reg [LINE_WIDTH-1:0] allocate_swap_line_data;
    reg  allocate_swap_dirty;
    reg  allocate_swap_shared;
    reg [VC_ID_WIDTH-1:0] allocate_swap_vc_slot;
    reg  allocate_unique_read;
    reg [SEAT_IDX_WIDTH-1:0] allocate_seat;
    reg  allocate_is_write;
    reg  allocate_no_response;
    reg  allocate_is_prefetch;
    reg [ACCESS_SIZE_WIDTH-1:0] allocate_access_size;
    reg [MASTER_ID_WIDTH-1:0] allocate_master_id;
    reg [ROB_IDX_WIDTH-1:0] allocate_rob_index;
    reg [PORT_IDX_WIDTH-1:0] allocate_port;
    reg [OFFSET_WIDTH-1:0] allocate_byte_offset;
    reg [WRITE_DATA_WIDTH-1:0] allocate_store_data;
    reg  axi_read_addr_accepted;
    reg  axi_read_beat_valid;
    reg [AXI_DATA_WIDTH-1:0] axi_read_beat_data;
    reg  axi_read_beat_last;
    reg  axi_read_beat_error;
    reg  axi_read_beat_shared;
    reg  axi_read_beat_dirty;
    reg  response_taken;
    reg  refill_token_granted;
    reg  refill_token_held_by_s1;
    reg  install_done_by_s2;
    wire  entry_busy;
    wire [LINE_ADDR_WIDTH-1:0] entry_line_addr;
    wire  axi_read_addr_request;
    wire  axi_read_is_unique;
    wire  response_request;
    wire [RSP_WIDTH-1:0] response_packet;
    wire [SEAT_IDX_WIDTH-1:0] response_seat;
    wire  refill_token_request;
    wire  axi_read_addr_request_control;
    wire  response_request_control;
    wire  refill_token_request_control;
    wire [LINE_WIDTH-1:0] line_buffer_data;
    wire [1:0] install_state;
    wire  line_buffer_has_data;
    wire  entry_is_swap;
    wire [VC_ID_WIDTH-1:0] entry_swap_vc_slot;
    wire  entry_freed_pulse;
    wire  entry_is_prefetch;
    wire  entry_busy_prefetch;
    l1d_mshr_entry #(`L1D_PARAMS_PASS) u_dut (.*);
    integer cyc, errors;
    initial begin errors = 0; clk = 0; rst = 1;
        for (cyc = 0; cyc < 200000; cyc = cyc + 1) begin
            allocate_valid = {32{$random}};
            allocate_line_addr = {32{$random}};
            allocate_is_swap = {32{$random}};
            allocate_swap_line_data = {32{$random}};
            allocate_swap_dirty = {32{$random}};
            allocate_swap_shared = {32{$random}};
            allocate_swap_vc_slot = {32{$random}};
            allocate_unique_read = {32{$random}};
            allocate_seat = {32{$random}};
            allocate_is_write = {32{$random}};
            allocate_no_response = {32{$random}};
            allocate_is_prefetch = {32{$random}};
            allocate_access_size = {32{$random}};
            allocate_master_id = {32{$random}};
            allocate_rob_index = {32{$random}};
            allocate_port = {32{$random}};
            allocate_byte_offset = {32{$random}};
            allocate_store_data = {32{$random}};
            axi_read_addr_accepted = {32{$random}};
            axi_read_beat_valid = {32{$random}};
            axi_read_beat_data = {32{$random}};
            axi_read_beat_last = {32{$random}};
            axi_read_beat_error = {32{$random}};
            axi_read_beat_shared = {32{$random}};
            axi_read_beat_dirty = {32{$random}};
            response_taken = {32{$random}};
            refill_token_granted = {32{$random}};
            refill_token_held_by_s1 = {32{$random}};
            install_done_by_s2 = {32{$random}};
            rst = (cyc < 3) || (({$random} % 5000) == 0);
            #1 clk = 1; #1 clk = 0;
            if (!rst && cyc > 3 && (entry_busy_prefetch !== (entry_busy & entry_is_prefetch))) begin errors = errors + 1; if (errors < 5) $display("mismatch cyc %0d busy %b pf %b bpf %b state %0d alloc %b", cyc, entry_busy, entry_is_prefetch, entry_busy_prefetch, u_dut.entry_state, allocate_valid); end
        end
        $display("cycles 200000, mismatches %0d", errors);
        if (errors == 0) $display("TEST PASSED"); else $display("TEST FAILED");
        $finish;
    end
endmodule
