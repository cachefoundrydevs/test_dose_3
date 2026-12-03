// ============================================================================
// tb_smoke_wo_wrapper_L2.v  -  directed smoke test of l1d_top (cache_v7/rtl_wo_wrapper_L2) with the document L2 packets
// ============================================================================
// IN SIMPLE WORDS
//   l1d_top at its DEFAULT parameters (4 banks x 64 sets x 4 ways, 8 victim slots per bank, HAS_VPU = 1) talks to the
//   behavioural L2 l2_pkt_model. The CPU side is driven by tasks on port 0 (load), port 1 (load) and port 2 (store);
//   port 3 (VPU) is tied off (valid 0, read enable 1). Every check prints "PASS: ..." or "ERROR FAIL: ..."; the run ends
//   with "TEST PASSED" only when neither the testbench nor the L2 model printed an ERROR. NEVER RUN (no simulator on the
//   machine where it was written, 2026-12-03): expect first-run fixes.
//
// ADDRESS MAP (default cache): PA[5:0] byte in line, PA[7:6] bank, PA[13:8] set, PA[63:14] tag.
//   Same bank and set, next tag = + TAG_STRIDE = 16 KiB. Every address below is under 1 MiB (the model memory).
//   A  0x0_1008  bank 0 set 0x10   (a) load miss / hit, (d) clean invalidate
//   B  0x0_2050  bank 1 set 0x20   (b) store miss (ReadUnique), (d) dirty invalidate
//   D  0x0_05A0  bank 2 set 0x05   (c) dirty line evicted by WAYS + VC_SLOTS + 4 loads of the same set -> write-back
//   E  0x0_3088  bank 2 set 0x30   (d) dirty downgrade, then a hit
//   N  0x9_0000  bank 0 set 0x00   (d) snoop on a line never cached
//   X  0x0_5000  bank 0 set 0x50   (d) two snoops in flight (with Y, bank 3)
//   Y  0x0_50C0  bank 3 set 0x50
//   NC 0x8_0014 / 0x8_0108         (e) non-cacheable load / store / load
//   F  0x0_06C0  bank 3 set 0x06   (f) UD grant, then eviction -> write-back PD 1
//   G  0x0_7000  bank 0 set 0x70   (g) response with l1d_rsp_err
//
// CPU PIN TIMING USED (from the l1d_top header PORT RULES; an assumption where the header is silent)
//   - inputs change only at the falling edge (blocking assignments in the tasks), so the cache samples them at the
//     next rising edge without a race;
//   - a request is valid for exactly one cycle (one rising edge); it is sent only when cpu_request_stop_N = 0 at that
//     falling edge;
//   - lsu_response_read_enable_N is held 1, so an answer is taken at the first rising edge where
//     lsu_response_valid_N = 1 (the monitor below records it at that edge).
// ============================================================================
`timescale 1ns/1ps
`include "l1d_defines.vh"

module tb_smoke_wo_wrapper_L2;
    // ---- sizes from the defines (the DUT runs with its defaults, no override) ----
    localparam LINE_BYTES  = `L1D_LINE_BYTES;              // 64
    localparam NUM_BANKS   = `L1D_NUM_BANKS;               // 4
    localparam SETS        = `L1D_SETS;                    // 64
    localparam WAYS        = `L1D_WAYS;                    // 4
    localparam VC_SLOTS    = `L1D_VC_SLOTS;                // 8
    localparam TAG_STRIDE  = NUM_BANKS * SETS * LINE_BYTES;   // 16384: same bank and set, next tag
    localparam NUM_FILL    = WAYS + VC_SLOTS + 4;          // 16 loads to the same set: evicts and fills the victim cache
    localparam WAIT_LIMIT  = 3000;                         // cycles a task waits for an answer
    localparam WATCHDOG_NS = 400000;                       // whole-test watchdog (100000 cycles of 4 ns)

    localparam [63:0] ADDR_A  = 64'h0000_1008;
    localparam [63:0] ADDR_B  = 64'h0000_2050;
    localparam [63:0] ADDR_D  = 64'h0000_05A0;
    localparam [63:0] ADDR_E  = 64'h0000_3088;
    localparam [63:0] ADDR_N  = 64'h0009_0000;
    localparam [63:0] ADDR_X  = 64'h0000_5000;
    localparam [63:0] ADDR_Y  = 64'h0000_50C0;
    localparam [63:0] ADDR_NCL = 64'h0008_0014;            // NC load, 4 bytes
    localparam [63:0] ADDR_NCS = 64'h0008_0108;            // NC store / load, 8 bytes
    localparam [63:0] ADDR_F  = 64'h0000_06C0;
    localparam [63:0] ADDR_G  = 64'h0000_7000;
    localparam [63:0] VAL_B   = 64'hDEAD_BEEF_CAFE_F00D;
    localparam [63:0] VAL_D   = 64'h0123_4567_89AB_CDEF;
    localparam [63:0] VAL_E   = 64'h5555_AAAA_1234_8765;
    localparam [63:0] VAL_NC  = 64'hFEED_FACE_0BAD_C0DE;

    // ---- clock (4 ns) and reset ----
    reg clk = 1'b0;
    reg rst = 1'b1;
    always #2 clk = ~clk;

    // ---- CPU port 0 (load / LR) ----
    reg         p0_valid = 1'b0, p0_cacheable = 1'b1, p0_is_lr = 1'b0;
    reg  [1:0]  p0_size = 2'd0, p0_master_id = 2'd0;
    reg  [2:0]  p0_rob = 3'd0;
    reg  [63:0] p0_addr = 64'd0, p0_pc = 64'd0;
    wire        p0_stop;
    // ---- CPU port 1 (load / LR) ----
    reg         p1_valid = 1'b0, p1_cacheable = 1'b1, p1_is_lr = 1'b0;
    reg  [1:0]  p1_size = 2'd0, p1_master_id = 2'd0;
    reg  [2:0]  p1_rob = 3'd0;
    reg  [63:0] p1_addr = 64'd0, p1_pc = 64'd0;
    wire        p1_stop;
    // ---- CPU port 2 (store / SC / AMO) ----
    reg         p2_valid = 1'b0, p2_cacheable = 1'b1, p2_is_sc = 1'b0, p2_is_amo = 1'b0;
    reg  [3:0]  p2_amo_op = 4'd0;
    reg  [1:0]  p2_size = 2'd0, p2_master_id = 2'd0;
    reg  [2:0]  p2_rob = 3'd0;
    reg  [63:0] p2_addr = 64'd0, p2_data = 64'd0, p2_pc = 64'd0;
    wire        p2_stop;
    // ---- CPU port 3 (VPU): tied off ----
    wire        p3_stop;
    // ---- response ports ----
    wire        r0_valid, r1_valid, r2_valid, r3_valid, r2_is_ack, r3_is_ack;
    wire [1:0]  r0_size, r1_size, r2_size, r0_mid, r1_mid, r2_mid, r3_mid;
    wire [2:0]  r0_rob, r1_rob, r2_rob, r3_rob;
    wire [63:0] r0_data, r1_data, r2_data;
    wire [511:0] r3_data;
    // ---- status pins ----
    wire        flush_complete, clean_complete, l2_error_sticky, amo_lock_timeout_sticky;
    wire        ecc_correctable_pulse, ecc_uncorrectable_sticky;
    // ---- L2 channels ----
    wire         l1_dcache_req_valid, s0_dcache_req_ready, l1_dcache_req_nc;
    wire [587:0] l1_dcache_req;
    wire [63:0]  l1_dcache_req_mask;
    wire         l1d_rsp_valid, l1d_rsp_ready, l1d_rsp_err;
    wire [521:0] l1d_rsp_data;
    wire         l1d_snp_valid, l1d_snp_ready;
    wire [64:0]  l1d_snp_data;
    wire         l1d_ans_valid, l1d_ans_ready;
    wire [515:0] l1d_ans_data;

    // ======================================================================
    // device under test: default parameters
    // ======================================================================
    l1d_top dut (
        .clk                          (clk),
        .rst                          (rst),
        .flush_request                (1'b0),
        .clean_request                (1'b0),
        .flush_complete               (flush_complete),
        .clean_complete               (clean_complete),
        // port 0
        .cpu_request_valid_0          (p0_valid),
        .cpu_request_cacheable_0      (p0_cacheable),
        .cpu_request_size_0           (p0_size),
        .cpu_request_master_id_0      (p0_master_id),
        .cpu_request_rob_index_0      (p0_rob),
        .cpu_request_addr_0           (p0_addr),
        .cpu_request_is_lr_0          (p0_is_lr),
        .cpu_request_stop_0           (p0_stop),
        // port 1
        .cpu_request_valid_1          (p1_valid),
        .cpu_request_cacheable_1      (p1_cacheable),
        .cpu_request_size_1           (p1_size),
        .cpu_request_master_id_1      (p1_master_id),
        .cpu_request_rob_index_1      (p1_rob),
        .cpu_request_addr_1           (p1_addr),
        .cpu_request_is_lr_1          (p1_is_lr),
        .cpu_request_stop_1           (p1_stop),
        // port 2
        .cpu_request_valid_2          (p2_valid),
        .cpu_request_cacheable_2      (p2_cacheable),
        .cpu_request_size_2           (p2_size),
        .cpu_request_master_id_2      (p2_master_id),
        .cpu_request_rob_index_2      (p2_rob),
        .cpu_request_addr_2           (p2_addr),
        .cpu_request_store_data_2     (p2_data),
        .cpu_request_is_sc_2          (p2_is_sc),
        .cpu_request_is_amo_2         (p2_is_amo),
        .cpu_request_amo_operation_2  (p2_amo_op),
        .cpu_request_stop_2           (p2_stop),
        // port 3 (VPU) tied off
        .cpu_request_valid_3          (1'b0),
        .cpu_request_is_write_3       (1'b0),
        .cpu_request_cacheable_3      (1'b1),
        .cpu_request_master_id_3      (2'd0),
        .cpu_request_rob_index_3      (3'd0),
        .cpu_request_addr_3           (64'd0),
        .cpu_request_line_data_3      (512'd0),
        .cpu_request_stop_3           (p3_stop),
        // PCs and prefetch (off: the L2 request counts must not see prefetches)
        .cpu_request_pc_0             (p0_pc),
        .cpu_request_pc_1             (p1_pc),
        .cpu_request_pc_2             (p2_pc),
        .pf_enable                    (1'b0),
        // response port 0
        .lsu_response_read_enable_0   (1'b1),
        .lsu_response_valid_0         (r0_valid),
        .lsu_response_size_0          (r0_size),
        .lsu_response_master_id_0     (r0_mid),
        .lsu_response_rob_index_0     (r0_rob),
        .lsu_response_data_0          (r0_data),
        // response port 1
        .lsu_response_read_enable_1   (1'b1),
        .lsu_response_valid_1         (r1_valid),
        .lsu_response_size_1          (r1_size),
        .lsu_response_master_id_1     (r1_mid),
        .lsu_response_rob_index_1     (r1_rob),
        .lsu_response_data_1          (r1_data),
        // response port 2
        .lsu_response_read_enable_2   (1'b1),
        .lsu_response_valid_2         (r2_valid),
        .lsu_response_is_write_ack_2  (r2_is_ack),
        .lsu_response_size_2          (r2_size),
        .lsu_response_master_id_2     (r2_mid),
        .lsu_response_rob_index_2     (r2_rob),
        .lsu_response_data_2          (r2_data),
        // response port 3
        .lsu_response_read_enable_3   (1'b1),
        .lsu_response_valid_3         (r3_valid),
        .lsu_response_is_write_ack_3  (r3_is_ack),
        .lsu_response_master_id_3     (r3_mid),
        .lsu_response_rob_index_3     (r3_rob),
        .lsu_response_data_3          (r3_data),
        // snoop request / answer
        .l1d_snp_valid                (l1d_snp_valid),
        .l1d_snp_data                 (l1d_snp_data),
        .l1d_snp_ready                (l1d_snp_ready),
        .l1d_ans_valid                (l1d_ans_valid),
        .l1d_ans_data                 (l1d_ans_data),
        .l1d_ans_ready                (l1d_ans_ready),
        // status
        .l2_error_sticky              (l2_error_sticky),
        .amo_lock_timeout_sticky      (amo_lock_timeout_sticky),
        .ecc_correctable_pulse        (ecc_correctable_pulse),
        .ecc_uncorrectable_sticky     (ecc_uncorrectable_sticky),
        // L1 request / response
        .l1_dcache_req_valid          (l1_dcache_req_valid),
        .l1_dcache_req                (l1_dcache_req),
        .l1_dcache_req_nc             (l1_dcache_req_nc),
        .l1_dcache_req_mask           (l1_dcache_req_mask),
        .s0_dcache_req_ready          (s0_dcache_req_ready),
        .l1d_rsp_valid                (l1d_rsp_valid),
        .l1d_rsp_data                 (l1d_rsp_data),
        .l1d_rsp_err                  (l1d_rsp_err),
        .l1d_rsp_ready                (l1d_rsp_ready)
    );

    // ======================================================================
    // behavioural L2
    // ======================================================================
    l2_pkt_model #(
        .RSP_LATENCY          (10),
        .MEM_ADDR_BITS        (20),
        .GRANT_SHARED_ON_READ (0),
        .OUT_OF_ORDER         (0)
    ) u_l2 (
        .clk                 (clk),
        .rst                 (rst),
        .l1_dcache_req_valid (l1_dcache_req_valid),
        .l1_dcache_req       (l1_dcache_req),
        .l1_dcache_req_nc    (l1_dcache_req_nc),
        .l1_dcache_req_mask  (l1_dcache_req_mask),
        .s0_dcache_req_ready (s0_dcache_req_ready),
        .l1d_rsp_valid       (l1d_rsp_valid),
        .l1d_rsp_data        (l1d_rsp_data),
        .l1d_rsp_err         (l1d_rsp_err),
        .l1d_rsp_ready       (l1d_rsp_ready),
        .l1d_snp_valid       (l1d_snp_valid),
        .l1d_snp_data        (l1d_snp_data),
        .l1d_snp_ready       (l1d_snp_ready),
        .l1d_ans_valid       (l1d_ans_valid),
        .l1d_ans_data        (l1d_ans_data),
        .l1d_ans_ready       (l1d_ans_ready)
    );

    // ======================================================================
    // answer monitor: one slot per (port, ROB index), slot = port * 8 + rob
    // ======================================================================
    reg          got_flag [0:23];
    reg  [63:0]  got_data [0:23];
    reg  [1:0]   got_size [0:23];
    reg          got_ack  [0:23];
    integer      errors = 0;
    integer      init_slot;
    initial for (init_slot = 0; init_slot < 24; init_slot = init_slot + 1) got_flag[init_slot] = 1'b0;

    always @(posedge clk) begin : answer_monitor
        if (!rst) begin
            if (r0_valid) begin                                   // read enable is 1: taken at this edge
                if (got_flag[0*8 + r0_rob]) begin
                    errors = errors + 1;
                    $display("ERROR %0t: port 0 answer for ROB %0d that was already answered", $time, r0_rob);
                end
                got_flag[0*8 + r0_rob] <= 1'b1; got_data[0*8 + r0_rob] <= r0_data;
                got_size[0*8 + r0_rob] <= r0_size; got_ack[0*8 + r0_rob] <= 1'b0;
            end
            if (r1_valid) begin
                if (got_flag[1*8 + r1_rob]) begin
                    errors = errors + 1;
                    $display("ERROR %0t: port 1 answer for ROB %0d that was already answered", $time, r1_rob);
                end
                got_flag[1*8 + r1_rob] <= 1'b1; got_data[1*8 + r1_rob] <= r1_data;
                got_size[1*8 + r1_rob] <= r1_size; got_ack[1*8 + r1_rob] <= 1'b0;
            end
            if (r2_valid) begin
                if (got_flag[2*8 + r2_rob]) begin
                    errors = errors + 1;
                    $display("ERROR %0t: port 2 answer for ROB %0d that was already answered", $time, r2_rob);
                end
                got_flag[2*8 + r2_rob] <= 1'b1; got_data[2*8 + r2_rob] <= r2_data;
                got_size[2*8 + r2_rob] <= r2_size; got_ack[2*8 + r2_rob] <= r2_is_ack;
            end
            if (r3_valid) begin
                errors = errors + 1;
                $display("ERROR %0t: port 3 (VPU, tied off) gave an answer", $time);
            end
        end
    end

    // ======================================================================
    // watchdog
    // ======================================================================
    initial begin
        #(WATCHDOG_NS);
        $display("ERROR %0t: watchdog: the test did not finish in %0d ns", $time, WATCHDOG_NS);
        $display("TEST FAILED");
        $finish;
    end

    // ======================================================================
    // helpers
    // ======================================================================
    // pattern word of the model memory at an 8-byte aligned address (same as l2_pkt_model pattern_line)
    function [63:0] pattern_word;
        input [63:0] addr;
        begin
            pattern_word = {8'hA5, addr[55:6], addr[5:3], 3'b000};
        end
    endfunction

    function [511:0] pattern_line;
        input [63:0] addr;                        // any address in the line
        integer w;
        begin
            for (w = 0; w < 8; w = w + 1)
                pattern_line[w*64 +: 64] = {8'hA5, addr[55:6], w[2:0], 3'b000};
        end
    endfunction

    // the 1 << size bytes at addr from a line image, returned from bit 0 (load answer format)
    function [63:0] bytes_of_line;
        input [511:0] line;
        input [63:0]  addr;
        input [1:0]   size;
        integer k;
        begin
            bytes_of_line = 64'd0;
            for (k = 0; k < (1 << size); k = k + 1)
                bytes_of_line[k*8 +: 8] = line[(addr[5:0] + k)*8 +: 8];
        end
    endfunction

    // put the 1 << size low bytes of data into a line image at addr
    function [511:0] put_bytes;
        input [511:0] line;
        input [63:0]  addr;
        input [1:0]   size;
        input [63:0]  data;
        integer k;
        begin
            put_bytes = line;
            for (k = 0; k < (1 << size); k = k + 1)
                put_bytes[(addr[5:0] + k)*8 +: 8] = data[k*8 +: 8];
        end
    endfunction

    // byte mask of an access
    function [63:0] access_mask;
        input [63:0] addr;
        input [1:0]  size;
        begin
            access_mask = (((64'd1 << (1 << size)) - 64'd1) << addr[5:0]);
        end
    endfunction

    // first log entry >= start with this RW on this line, -1 if none
    function integer find_req;
        input integer start;
        input         rw;
        input [63:0]  addr;
        integer k;
        begin
            find_req = -1;
            for (k = u_l2.log_count - 1; k >= start; k = k - 1)
                if (u_l2.log_rw[k] == rw && u_l2.log_addr[k][55:6] == addr[55:6]) find_req = k;
        end
    endfunction

    // number of log entries >= start for this line (any kind)
    function integer count_req_line;
        input integer start;
        input [63:0]  addr;
        integer k;
        begin
            count_req_line = 0;
            for (k = start; k < u_l2.log_count; k = k + 1)
                if (u_l2.log_addr[k][55:6] == addr[55:6]) count_req_line = count_req_line + 1;
        end
    endfunction

    task check;
        input              ok;
        input [8*100-1:0]  name;
        begin
            if (ok === 1'b1) $display("PASS: %0s", name);
            else begin
                errors = errors + 1;
                $display("ERROR FAIL: %0s (time %0t)", name, $time);
            end
        end
    endtask

    task idle_cycles;
        input integer n;
        integer k;
        begin
            for (k = 0; k < n; k = k + 1) @(negedge clk);
        end
    endtask

    // ---- CPU load on port 0 or 1 ----
    reg [2:0] next_rob0 = 3'd0, next_rob1 = 3'd0, next_rob2 = 3'd0;
    task cpu_load;
        input integer port;                       // 0 or 1
        input [63:0]  addr;
        input [1:0]   size;                       // 0 = 1 byte .. 3 = 8 bytes (address aligned to the size)
        input         cacheable;
        output [63:0] data;
        integer       waited, slot;
        reg   [2:0]   rob;
        begin
            @(negedge clk);
            waited = 0;
            while (((port == 0) ? p0_stop : p1_stop) && waited < WAIT_LIMIT) begin
                @(negedge clk); waited = waited + 1;
            end
            if (waited >= WAIT_LIMIT) begin
                errors = errors + 1;
                $display("ERROR %0t: port %0d stop stayed 1 for %0d cycles", $time, port, WAIT_LIMIT);
            end
            if (port == 0) begin rob = next_rob0; next_rob0 = next_rob0 + 3'd1; end
            else           begin rob = next_rob1; next_rob1 = next_rob1 + 3'd1; end
            slot = port * 8 + rob;
            got_flag[slot] = 1'b0;
            if (port == 0) begin
                p0_valid = 1'b1; p0_cacheable = cacheable; p0_size = size; p0_rob = rob; p0_addr = addr; p0_is_lr = 1'b0;
            end else begin
                p1_valid = 1'b1; p1_cacheable = cacheable; p1_size = size; p1_rob = rob; p1_addr = addr; p1_is_lr = 1'b0;
            end
            @(negedge clk);                       // exactly one rising edge with valid = 1
            p0_valid = 1'b0; p1_valid = 1'b0;
            waited = 0;
            while (!got_flag[slot] && waited < WAIT_LIMIT) begin
                @(negedge clk); waited = waited + 1;
            end
            if (!got_flag[slot]) begin
                errors = errors + 1;
                $display("ERROR %0t: load port %0d addr %h ROB %0d: no answer in %0d cycles", $time, port, addr, rob, WAIT_LIMIT);
                data = {64{1'bx}};
            end else begin
                data = got_data[slot];
                if (got_size[slot] !== size) begin
                    errors = errors + 1;
                    $display("ERROR %0t: load port %0d answer size %0d, expected %0d", $time, port, got_size[slot], size);
                end
            end
        end
    endtask

    // ---- CPU store on port 2 ----
    task cpu_store;
        input [63:0]  addr;
        input [1:0]   size;
        input [63:0]  data;
        input         cacheable;
        integer       waited, slot;
        reg   [2:0]   rob;
        begin
            @(negedge clk);
            waited = 0;
            while (p2_stop && waited < WAIT_LIMIT) begin
                @(negedge clk); waited = waited + 1;
            end
            if (waited >= WAIT_LIMIT) begin
                errors = errors + 1;
                $display("ERROR %0t: port 2 stop stayed 1 for %0d cycles", $time, WAIT_LIMIT);
            end
            rob = next_rob2; next_rob2 = next_rob2 + 3'd1;
            slot = 2 * 8 + rob;
            got_flag[slot] = 1'b0;
            p2_valid = 1'b1; p2_cacheable = cacheable; p2_size = size; p2_rob = rob; p2_addr = addr; p2_data = data;
            p2_is_sc = 1'b0; p2_is_amo = 1'b0; p2_amo_op = 4'd0;
            @(negedge clk);
            p2_valid = 1'b0;
            waited = 0;
            while (!got_flag[slot] && waited < WAIT_LIMIT) begin
                @(negedge clk); waited = waited + 1;
            end
            if (!got_flag[slot]) begin
                errors = errors + 1;
                $display("ERROR %0t: store addr %h ROB %0d: no answer in %0d cycles", $time, addr, rob, WAIT_LIMIT);
            end else if (got_ack[slot] !== 1'b1) begin
                errors = errors + 1;
                $display("ERROR %0t: store addr %h answered without lsu_response_is_write_ack_2", $time, addr);
            end
        end
    endtask

    // wait until a log entry (RW, line) appears from start and is answered; returns its index or -1
    task wait_req_answered;
        input integer  start;
        input          rw;
        input [63:0]   addr;
        input integer  limit;
        output integer index;
        integer waited;
        begin
            waited = 0;
            index  = find_req(start, rw, addr);
            while ((index < 0 || !u_l2.log_answered[index]) && waited < limit) begin
                @(negedge clk); waited = waited + 1;
                index = find_req(start, rw, addr);
            end
            if (index >= 0 && !u_l2.log_answered[index]) begin
                errors = errors + 1;
                $display("ERROR %0t: L2 request #%0d for %h was never answered", $time, index, addr);
            end
        end
    endtask

    // ======================================================================
    // the test
    // ======================================================================
    reg  [63:0]  data_read;
    reg  [511:0] line_expected, snoop_data, snoop_data2;
    reg          snoop_dirty, snoop_dirty2;
    reg  [2:0]   snoop_sid, snoop_sid2;
    integer      log_start, index, k, count_before, answers_before;

    initial begin
        $display("tb_smoke_wo_wrapper_L2: l1d_top (defaults: %0d banks x %0d sets x %0d ways, VC %0d) + l2_pkt_model",
                 NUM_BANKS, SETS, WAYS, VC_SLOTS);
        rst = 1'b1;
        idle_cycles(10);
        rst = 1'b0;                               // released at a falling edge
        idle_cycles(20);
        check(l2_error_sticky === 1'b0, "after reset: l2_error_sticky = 0");

        // ------------------------------------------------------------------
        // (a) load miss on port 0, then hits on port 0 and port 1
        // ------------------------------------------------------------------
        $display("---- (a) load miss / hit ----");
        log_start = u_l2.log_count;
        cpu_load(0, ADDR_A, 2'd3, 1'b1, data_read);
        idle_cycles(20);
        check(data_read === pattern_word(ADDR_A), "(a) load miss port 0 returns the pattern word");
        check(u_l2.log_count - log_start == 1, "(a) exactly one L2 request for the miss");
        index = find_req(log_start, 1'b0, ADDR_A);
        check(index >= 0, "(a) the L2 request is a read (RW 0) of the line");
        if (index >= 0) begin
            check(u_l2.log_ru[index] === 1'b0 && u_l2.log_pd[index] === 1'b0 && u_l2.log_is[index] === 1'b0,
                  "(a) read has RU 0, PD 0, IS 0");
            check(u_l2.log_nc[index] === 1'b0 && u_l2.log_mask[index] === {64{1'b1}}, "(a) read nc 0, mask all ones");
            check(u_l2.log_mid[index] === 2'b01, "(a) read MID = 01");
        end
        log_start = u_l2.log_count;
        cpu_load(0, ADDR_A, 2'd3, 1'b1, data_read);
        check(data_read === pattern_word(ADDR_A), "(a) second load port 0 (hit) returns the same data");
        cpu_load(1, ADDR_A - 64'd8, 2'd2, 1'b1, data_read);   // 4 bytes at 0x1000 on port 1
        check(data_read === bytes_of_line(pattern_line(ADDR_A), ADDR_A - 64'd8, 2'd2),
              "(a) 4-byte load port 1 (hit): the 4 bytes from bit 0, upper bits 0");
        idle_cycles(20);
        check(u_l2.log_count == log_start, "(a) hits made no L2 request");

        // ------------------------------------------------------------------
        // (b) store miss on port 2 -> ReadUnique; then load of the same bytes
        // ------------------------------------------------------------------
        $display("---- (b) store miss -> ReadUnique ----");
        log_start = u_l2.log_count;
        cpu_store(ADDR_B, 2'd3, VAL_B, 1'b1);
        idle_cycles(20);
        check(u_l2.log_count - log_start == 1, "(b) exactly one L2 request for the store miss");
        index = find_req(log_start, 1'b0, ADDR_B);
        check(index >= 0 && u_l2.log_ru[index] === 1'b1, "(b) the request is a ReadUnique (RW 0, RU 1)");
        if (index >= 0)
            check(u_l2.log_rsp_is[index] === 1'b0 && u_l2.log_rsp_pd[index] === 1'b0, "(b) model granted UC");
        log_start = u_l2.log_count;
        cpu_load(0, ADDR_B, 2'd3, 1'b1, data_read);
        check(data_read === VAL_B, "(b) load port 0 after the store returns the stored value");
        cpu_load(0, ADDR_B + 64'd8, 2'd3, 1'b1, data_read);
        check(data_read === pattern_word(ADDR_B + 64'd8), "(b) neighbour word keeps the memory pattern");
        idle_cycles(10);
        check(u_l2.log_count == log_start, "(b) loads after the store hit (no L2 request)");

        // ------------------------------------------------------------------
        // (c) dirty line evicted -> write-back RW 1, PD 1, IS 0, nc 0
        // ------------------------------------------------------------------
        $display("---- (c) eviction of a dirty line: %0d loads to bank %0d set %0d ----", NUM_FILL, ADDR_D[7:6], ADDR_D[13:8]);
        cpu_store(ADDR_D, 2'd3, VAL_D, 1'b1);
        line_expected = put_bytes(pattern_line(ADDR_D), ADDR_D, 2'd3, VAL_D);
        log_start = u_l2.log_count;
        for (k = 1; k <= NUM_FILL; k = k + 1) begin
            cpu_load(k % 2, (ADDR_D & ~64'h3F) + k * TAG_STRIDE, 2'd3, 1'b1, data_read);
            if (data_read !== pattern_word((ADDR_D & ~64'h3F) + k * TAG_STRIDE)) begin
                errors = errors + 1;
                $display("ERROR %0t: (c) fill load %0d data %h, expected %h", $time, k, data_read,
                         pattern_word((ADDR_D & ~64'h3F) + k * TAG_STRIDE));
            end
        end
        wait_req_answered(log_start, 1'b1, ADDR_D, 1000, index);
        check(index >= 0, "(c) a write-back (RW 1) of the dirty line reached the L2");
        if (index >= 0) begin
            check(u_l2.log_pd[index] === 1'b1 && u_l2.log_is[index] === 1'b0 && u_l2.log_ru[index] === 1'b0,
                  "(c) write-back has PD 1, IS 0, RU 0");
            check(u_l2.log_nc[index] === 1'b0 && u_l2.log_mask[index] === {64{1'b1}}, "(c) write-back nc 0, mask all ones");
            check(u_l2.log_data[index] === line_expected, "(c) write-back data = the dirty line");
            check(u_l2.log_answered[index] === 1'b1 && u_l2.log_rsp_data[index] === 512'd0 &&
                  u_l2.log_rsp_is[index] === 1'b0 && u_l2.log_rsp_pd[index] === 1'b0,
                  "(c) model acked the write-back (data 0, IS 0, PD 0)");
            check(u_l2.mem[ADDR_D[19:6]] === line_expected, "(c) model memory holds the stored value");
            check(count_req_line(log_start, ADDR_D) == 1, "(c) exactly one request for the dirty line (its write-back)");
        end

        // ------------------------------------------------------------------
        // (d) snoops
        // ------------------------------------------------------------------
        $display("---- (d) snoops ----");
        // d1: invalidate a clean line (A, state E)
        u_l2.snoop_invalidate(ADDR_A, 3'd3, snoop_dirty, snoop_data, snoop_sid);
        check(snoop_dirty === 1'b0 && snoop_sid === 3'd3, "(d1) invalidate clean line: Dirty 0, SID 3 copied");
        log_start = u_l2.log_count;
        cpu_load(0, ADDR_A, 2'd3, 1'b1, data_read);
        check(data_read === pattern_word(ADDR_A), "(d1) load after invalidate returns the data");
        check(find_req(log_start, 1'b0, ADDR_A) >= 0, "(d1) load after invalidate misses (new L2 read)");
        // d2: invalidate a dirty line (B, stored in (b))
        line_expected = put_bytes(pattern_line(ADDR_B), ADDR_B, 2'd3, VAL_B);
        u_l2.snoop_invalidate(ADDR_B, 3'd4, snoop_dirty, snoop_data, snoop_sid);
        check(snoop_dirty === 1'b1 && snoop_sid === 3'd4, "(d2) invalidate dirty line: Dirty 1, SID 4 copied");
        check(snoop_data === line_expected, "(d2) snoop answer data = the dirty line");
        log_start = u_l2.log_count;
        cpu_load(0, ADDR_B, 2'd3, 1'b1, data_read);
        check(find_req(log_start, 1'b0, ADDR_B) >= 0, "(d2) load after invalidate misses (new L2 read)");
        check(data_read === VAL_B, "(d2) load after invalidate gets the value back from the L2");
        // d3: downgrade a dirty line (E)
        cpu_store(ADDR_E, 2'd3, VAL_E, 1'b1);
        line_expected = put_bytes(pattern_line(ADDR_E), ADDR_E, 2'd3, VAL_E);
        u_l2.snoop_downgrade(ADDR_E, 3'd6, snoop_dirty, snoop_data, snoop_sid);
        check(snoop_dirty === 1'b1 && snoop_sid === 3'd6, "(d3) downgrade dirty line: Dirty 1, SID 6 copied");
        check(snoop_data === line_expected, "(d3) downgrade answer data = the dirty line");
        log_start = u_l2.log_count;
        cpu_load(1, ADDR_E, 2'd3, 1'b1, data_read);
        idle_cycles(10);
        check(data_read === VAL_E, "(d3) load port 1 after downgrade returns the stored value");
        check(u_l2.log_count == log_start, "(d3) load after downgrade hits (line kept, no L2 request)");
        // d4: snoop on a line that was never cached
        u_l2.snoop_invalidate(ADDR_N, 3'd1, snoop_dirty, snoop_data, snoop_sid);
        check(snoop_dirty === 1'b0 && snoop_sid === 3'd1, "(d4) snoop to a line not present: Dirty 0, SID 1 copied");
        // d5: two snoops in flight, different banks, different SIDs
        cpu_load(0, ADDR_X, 2'd3, 1'b1, data_read);
        cpu_load(1, ADDR_Y, 2'd3, 1'b1, data_read);
        answers_before = u_l2.ans_count;
        u_l2.snoop_send(ADDR_X, 3'd5, 2'b00);
        if (u_l2.ans_count != answers_before)
            $display("NOTE %0t: (d5) the first snoop was answered before the second was sent (not both in flight)", $time);
        u_l2.snoop_send(ADDR_Y, 3'd2, 2'b00);
        u_l2.snoop_wait_next(snoop_sid, snoop_dirty, snoop_data);
        u_l2.snoop_wait_next(snoop_sid2, snoop_dirty2, snoop_data2);
        check((snoop_sid === 3'd5 && snoop_sid2 === 3'd2) || (snoop_sid === 3'd2 && snoop_sid2 === 3'd5),
              "(d5) two snoops in flight: one answer each with its own SID (5 and 2)");
        check(snoop_dirty === 1'b0 && snoop_dirty2 === 1'b0, "(d5) both clean lines answer Dirty 0");
        idle_cycles(20);
        check(u_l2.ans_count == u_l2.snp_sent_count, "(d) exactly one answer per snoop so far");

        // ------------------------------------------------------------------
        // (e) non-cacheable load and store
        // ------------------------------------------------------------------
        $display("---- (e) non-cacheable ----");
        log_start = u_l2.log_count;
        cpu_load(0, ADDR_NCL, 2'd2, 1'b0, data_read);
        check(data_read === bytes_of_line(pattern_line(ADDR_NCL), ADDR_NCL, 2'd2), "(e) NC load 4 bytes returns the memory bytes");
        index = find_req(log_start, 1'b0, ADDR_NCL);
        check(index >= 0, "(e) NC load made an L2 read");
        if (index >= 0) begin
            check(u_l2.log_nc[index] === 1'b1 && u_l2.log_ru[index] === 1'b0 && u_l2.log_pd[index] === 1'b0,
                  "(e) NC read: nc 1, RU 0, PD 0");
            check(u_l2.log_mask[index] === access_mask(ADDR_NCL, 2'd2), "(e) NC read mask = the 4 bytes of the access");
            $display("INFO: (e) NC read packet address %h (access %h)", u_l2.log_addr[index], ADDR_NCL);
        end
        log_start = u_l2.log_count;
        cpu_store(ADDR_NCS, 2'd3, VAL_NC, 1'b0);
        wait_req_answered(log_start, 1'b1, ADDR_NCS, 500, index);   // the CPU ack may come before the L2 write
        check(index >= 0, "(e) NC store made an L2 write (RW 1)");
        if (index >= 0) begin
            check(u_l2.log_nc[index] === 1'b1 && u_l2.log_pd[index] === 1'b0 && u_l2.log_is[index] === 1'b0 &&
                  u_l2.log_ru[index] === 1'b0, "(e) NC write: nc 1, PD 0, IS 0, RU 0");
            check(u_l2.log_mask[index] === access_mask(ADDR_NCS, 2'd3), "(e) NC write mask = the 8 bytes of the access");
            check(bytes_of_line(u_l2.log_data[index], ADDR_NCS, 2'd3) === VAL_NC, "(e) NC write data at its place in the line");
            $display("INFO: (e) NC write packet address %h (access %h)", u_l2.log_addr[index], ADDR_NCS);
        end
        check(u_l2.mem[ADDR_NCS[19:6]] === put_bytes(pattern_line(ADDR_NCS), ADDR_NCS, 2'd3, VAL_NC),
              "(e) model memory: only the 8 masked bytes changed");
        cpu_load(1, ADDR_NCS, 2'd3, 1'b0, data_read);
        check(data_read === VAL_NC, "(e) NC load port 1 after the NC store returns the stored value");

        // ------------------------------------------------------------------
        // (f) UD grant -> installed Modified -> evicted with a write-back PD 1
        // ------------------------------------------------------------------
        $display("---- (f) UD grant ----");
        log_start = u_l2.log_count;
        u_l2.force_grant_dirty;
        cpu_load(0, ADDR_F, 2'd3, 1'b1, data_read);
        check(data_read === pattern_word(ADDR_F), "(f) load with UD grant returns the data");
        index = find_req(log_start, 1'b0, ADDR_F);
        check(index >= 0 && u_l2.log_rsp_pd[index] === 1'b1 && u_l2.log_rsp_is[index] === 1'b0,
              "(f) model granted UD (IS 0, PD 1) for the read");
        log_start = u_l2.log_count;
        for (k = 1; k <= NUM_FILL; k = k + 1) begin
            cpu_load(k % 2, (ADDR_F & ~64'h3F) + k * TAG_STRIDE, 2'd3, 1'b1, data_read);
            if (data_read !== pattern_word((ADDR_F & ~64'h3F) + k * TAG_STRIDE)) begin
                errors = errors + 1;
                $display("ERROR %0t: (f) fill load %0d data %h", $time, k, data_read);
            end
        end
        wait_req_answered(log_start, 1'b1, ADDR_F, 1000, index);
        check(index >= 0, "(f) the UD line was written back when evicted (installed as Modified)");
        if (index >= 0) begin
            check(u_l2.log_pd[index] === 1'b1 && u_l2.log_is[index] === 1'b0 && u_l2.log_nc[index] === 1'b0,
                  "(f) write-back has PD 1, IS 0, nc 0");
            check(u_l2.log_data[index] === pattern_line(ADDR_F), "(f) write-back data = the granted line");
        end

        // ------------------------------------------------------------------
        // (g) response with l1d_rsp_err -> l2_error_sticky
        // ------------------------------------------------------------------
        $display("---- (g) error response ----");
        check(l2_error_sticky === 1'b0, "(g) l2_error_sticky = 0 before the error");
        u_l2.force_error_once;
        cpu_load(1, ADDR_G, 2'd3, 1'b1, data_read);
        idle_cycles(5);
        check(l2_error_sticky === 1'b1, "(g) l2_error_sticky = 1 after a response with l1d_rsp_err");

        // ------------------------------------------------------------------
        // end checks
        // ------------------------------------------------------------------
        idle_cycles(50);
        check(u_l2.pend_count == 0 && !l1d_rsp_valid, "(end) no L2 response left pending");
        check(u_l2.rsp_count == u_l2.log_count, "(end) every L2 request got exactly one response taken by the cache");
        check(u_l2.ans_count == u_l2.snp_sent_count && u_l2.ans_read == u_l2.ans_count, "(end) one snoop answer per snoop");
        check(ecc_uncorrectable_sticky === 1'b0, "(end) no uncorrectable ECC error");
        check(amo_lock_timeout_sticky === 1'b0, "(end) amo_lock_timeout_sticky = 0");
        errors = errors + u_l2.model_errors;
        $display("tb_smoke_wo_wrapper_L2: %0d L2 requests, %0d snoops, %0d errors (model %0d)",
                 u_l2.log_count, u_l2.snp_sent_count, errors, u_l2.model_errors);
        if (errors == 0) $display("TEST PASSED");
        else             $display("ERROR: TEST FAILED with %0d errors", errors);
        $finish;
    end
endmodule
