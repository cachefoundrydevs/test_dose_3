// ============================================================================
// l1d_prefetch_unit.v - the prefetch system of the L1D (3-cycle version):
//                       stride, stream and SMS beside the banks; training
//                       in, at most one hint per bank per cycle out
// ============================================================================
// IN SIMPLE WORDS
//   Three "guessers" watch what the program loads and stores and guess
//   which cache lines it will want next:
//     stride  needs the instruction PC: "this load walks the array 128
//             bytes at a time"                        (l1d_pf3_stride)
//     stream  needs no PC: "the program walks this page line after line"
//                                                     (l1d_pf3_stream)
//     SMS     remembers which lines of a 2 KB region a piece of code
//             touches and replays it                  (l1d_pf3_sms_core,
//                                                      l1d_pf3_sms_expand)
//   The rank stage (l1d_pf3_rank) takes their guesses, keeps the best one
//   per bank (stride > stream > SMS, rule SH-1), drops duplicates and
//   registers the hints for the banks.
//
// THE 3-CYCLE PROMISE (user decision, 2026-11-11; GOD RULE GR-1)
//   A training record on the pins in cycle t (from the banks' S2 flops)
//   gives its first hint in pf_req_* in cycle t + 3, when the prefetcher
//   and the bank are idle:
//     S1 (t)    pick, hashes, compares       -> registers of S1
//     S2 (t+1)  table check and update,      -> candidate registers
//               candidate
//     S3 (t+2)  rank per bank                -> pf_req_* (output register)
//   Every stage must complete in under 240 ps after place and route.
//
// INSTANTIATED BY
//   l1d_top, instance u_prefetch_unit (one copy, generate on HAS_PF).
//   This module only connects the blocks (V-3.7).
//
// PARAMETERS (defaults from l1d_defines.vh)
//   `L1D_PARAMS   all cache parameters; used here: NUM_BANKS (4), PC_WIDTH (64),
//                 ADDR_WIDTH (64), LINE_BYTES (64)
//   PF_HOLD_MAX   default 2: decision cycles of a request in the rank stage
//   PF_PHYSICAL_ADDR_WIDTH       default 56: physical address bits the prefetchers use
//   PF_REGION_BYTES default 2048: SMS region (32 lines of 64 bytes)
//
// PORTS (same as the 5-stage l1d_prefetch_unit; b = bank, [b*W +: W])
//   clk, rst                     in   1          clock; synchronous reset
//   pf_enable                    in   1          1 = prefetching on
//   train_valid/_pc/_addr/_is_store/_miss/_pf_hit/_no_train
//                                in   4 / 4x64 / 4x64 / 4 / 4 / 4 / 4
//   evict_valid, evict_line_addr in   4 / 4x58   the banks' eviction events
//   pf_feedback_valid/_line_addr/_result in 4 / 4x58 / 4x2  feedback (credits)
//   pf_req_ready                 in   4          bank b takes a hint (flop)
//   pf_req_valid/_line_addr/_unique out 4 / 4x58 / 4  hints (registered)
//
// WORKED EXAMPLE: see l1d_pf3_stride (stride 0x80 at PC X: the third
//   access in cycle t gives the hint for line 0x1200 in cycle t + 3).
//
// LOGIC LEVELS (T-9): none of its own (wiring of the blocks; the stages
//   and their levels are in each block header: S1 / S2 in the prefetchers,
//   S3 in l1d_pf3_rank).
// ASSUMPTIONS AND LIMITS (V-9.2; all are "hints are lossy")
//   A1 stride and stream take one record per cycle (lowest bank lane);
//      SMS takes one (rotating lane) and queues the rest in its FIFO.
//   A2 the feedback of bank b returns one SMS credit of bank b; its line
//      address and result are not needed (the bank is the lane).
//   A3 a hint registered here reaches the bank one cycle after
//      pf_req_ready was read: the bank drops it if its register was
//      booked meanwhile (as the 5-stage unit).
// ============================================================================
`ifndef L1D_PREFETCH_UNIT_V
`define L1D_PREFETCH_UNIT_V
`default_nettype none
`include "l1d_defines.vh"

module l1d_prefetch_unit #(
    `L1D_PARAMS,                                    // all cache parameters
    parameter PF_HOLD_MAX = `L1D_PF_HOLD_MAX,       // default 2: decision cycles
    parameter PF_PHYSICAL_ADDR_WIDTH     = 56,                     // default 56 bits: PA width
    parameter PF_REGION_BYTES = 2048                // default 2048 bytes: SMS region
) (
    clk, rst, pf_enable,
    train_valid, train_pc, train_addr, train_triple_offset, train_is_store, train_miss,
    train_pf_hit, train_no_train,
    evict_valid, evict_line_addr,
    pf_feedback_valid, pf_feedback_line_addr, pf_feedback_result,
    pf_req_ready, pf_req_valid, pf_req_line_addr, pf_req_unique
);
    `include "l1d_fields.vh"

    // ---- local constants (value at the defaults) ----
    localparam BANKS = NUM_BANKS;                     // banks, 4
    localparam TRAIN_TRIPLE_WIDTH = $clog2(`L1D_PF_PAGE_BYTES) + 2;   // 2g5-5: 3 x the stride prefetcher's page offset, 12 + 2 = 14 bits
    localparam SMS_LINE_IN_REGION_WIDTH = $clog2(PF_REGION_BYTES / LINE_BYTES); // 5 bits:
                                                   //   line in region
    localparam SMS_PATTERN_WIDTH = (1 << SMS_LINE_IN_REGION_WIDTH);       // 32 bits: footprint

    // ---- ports ----
    input  wire                      clk;               // clock
    input  wire                      rst;               // sync reset, high
    input  wire                      pf_enable;         // 1 = on
    input  wire [BANKS-1:0]             train_valid;       // 4
    input  wire [BANKS*PC_WIDTH-1:0]        train_pc;          // 4 x 64
    input  wire [BANKS*ADDR_WIDTH-1:0]      train_addr;        // 4 x 64
    input  wire [BANKS*TRAIN_TRIPLE_WIDTH-1:0] train_triple_offset; // 2g5-5: 3 x page offset per bank, 4 x 14
    input  wire [BANKS-1:0]             train_is_store;    // 4
    input  wire [BANKS-1:0]             train_miss;        // 4
    input  wire [BANKS-1:0]             train_pf_hit;      // 4
    input  wire [BANKS-1:0]             train_no_train;    // 4
    input  wire [BANKS-1:0]             evict_valid;       // 4
    input  wire [BANKS*LINE_ADDR_WIDTH-1:0] evict_line_addr;   // 4 x 58
    input  wire [BANKS-1:0]             pf_feedback_valid;       // 4
    input  wire [BANKS*LINE_ADDR_WIDTH-1:0] pf_feedback_line_addr;   // 4 x 58 (A2: unused)
    input  wire [BANKS*2-1:0]           pf_feedback_result;      // 4 x 2 (A2: unused)
    input  wire [BANKS-1:0]             pf_req_ready;      // 4
    output wire [BANKS-1:0]             pf_req_valid;      // 4, registered
    output wire [BANKS*LINE_ADDR_WIDTH-1:0] pf_req_line_addr;  // 4 x 58, registered
    output wire [BANKS-1:0]             pf_req_unique;     // 4, registered

    // ---- wires between the blocks ----
    wire                   stride_clear;   // satp write (not wired: 0)
    wire                   stride_valid;        // stride candidate (S3, comb.)
    wire [BANKS:0]            stride_valid_copies;     // BANKS+1 = 5: same, copies for
                                           //   the rank data
    wire [LINE_ADDR_WIDTH-1:0] stride_line_addr;         // 58 bits
    wire [BANKS-1:0]          stride_bank_onehot;         // 4
    wire                   stride_unique;       // ask unique
    wire                   stream_valid;        // stream candidate (flops)
    wire [BANKS:0]            stream_valid_copies;     // BANKS+1 = 5: same, copies for
                                           //   the rank data
    wire [LINE_ADDR_WIDTH-1:0] stream_line_addr;         // 58 bits
    wire [LINE_ADDR_WIDTH-1:0] stream_scan_line_addr;    // 58 bits: stream scan line
    wire [LINE_ADDR_WIDTH-1:0] stream_direct_line_addr;  // 58 bits: stream direct line
    wire                   stream_pick_scan;    // stream_line_addr is the scan line
    wire [BANKS-1:0]          stream_bank_onehot;         // 4
    wire                   stream_unique;       // ask unique
    wire                   stream_held;         // stream offer still held
    wire                   sms_valid;        // SMS candidate (flops)
    wire                   sms_valid_copy;     // the same, data copy
    wire [LINE_ADDR_WIDTH-1:0] sms_line_addr;         // 58 bits
    wire [LINE_ADDR_WIDTH-1:0] sms_scan_line_addr;    // 58 bits: SMS scan line
    wire [LINE_ADDR_WIDTH-1:0] sms_direct_line_addr;  // 58 bits: SMS direct line
    wire                   sms_pick_scan;    // sms_line_addr is the scan line
    wire [BANKS-1:0]          sms_bank_onehot;         // 4
    wire                   sms_held;         // SMS offer still held
    wire                   load_valid;     // SMS footprint (S3, from flops)
    wire [PF_PHYSICAL_ADDR_WIDTH-OFFSET_WIDTH-SMS_LINE_IN_REGION_WIDTH-1:0] load_region; // 45 bits
    wire [SMS_LINE_IN_REGION_WIDTH-1:0]   load_trigger_line;      // SMS_LINE_IN_REGION_WIDTH = 5 bits, line in region
    wire [SMS_LINE_IN_REGION_WIDTH-1:0]   load_first_line;     // 5 bits
    wire [BANKS-1:0]          load_first_bank_onehot;// 4
    wire [SMS_LINE_IN_REGION_WIDTH-1:0]   load_second_line;    // 5 bits, line after the first
    wire [SMS_PATTERN_WIDTH-1:0]   load_rest_mask;      // SMS_PATTERN_WIDTH = 32 bits
    wire                   feedback_unused;      // keeps lint quiet (A2)

    assign stride_clear = 1'b0;
    assign feedback_unused    = &{1'b0, pf_feedback_line_addr, pf_feedback_result};

    l1d_pf3_stride #(
        .BANKS         (BANKS),
        .PC_WIDTH       (PC_WIDTH),
        .ADDR_WIDTH     (ADDR_WIDTH),
        .PHYSICAL_ADDR_WIDTH       (PF_PHYSICAL_ADDR_WIDTH),
        .LINE_BYTES (LINE_BYTES),
        .PAGE_BYTES (`L1D_PF_PAGE_BYTES)   // 2g5-5: same page as the banks' train_triple_offset
    ) u_stride (
        .clk            (clk),
        .rst            (rst),
        .pf_enable      (pf_enable),
        .clear          (stride_clear),
        .train_valid    (train_valid),
        .train_no_train (train_no_train),
        .train_is_store (train_is_store),
        .train_pc       (train_pc),
        .train_addr     (train_addr),
        .train_triple_offset (train_triple_offset),   // 2g5-5
        .candidate_valid     (stride_valid),
        .candidate_valid_copies  (stride_valid_copies),
        .candidate_line_addr      (stride_line_addr),
        .candidate_bank_onehot      (stride_bank_onehot),
        .candidate_unique    (stride_unique)
    );

    l1d_pf3_stream #(
        .BANKS         (BANKS),
        .ADDR_WIDTH     (ADDR_WIDTH),
        .PHYSICAL_ADDR_WIDTH       (PF_PHYSICAL_ADDR_WIDTH),
        .LINE_BYTES (LINE_BYTES)
    ) u_stream (
        .clk            (clk),
        .rst            (rst),
        .pf_enable      (pf_enable),
        .train_valid    (train_valid),
        .train_no_train (train_no_train),
        .train_addr     (train_addr),
        .train_is_store (train_is_store),
        .train_miss     (train_miss),
        .train_pf_hit   (train_pf_hit),
        .offer_held           (stream_held),
        .candidate_valid     (stream_valid),
        .candidate_valid_data  (stream_valid_copies),
        .candidate_line      (stream_line_addr),
        .candidate_line_scan   (stream_scan_line_addr),
        .candidate_line_direct (stream_direct_line_addr),
        .candidate_pick_scan   (stream_pick_scan),
        .candidate_bank      (stream_bank_onehot),
        .candidate_unique    (stream_unique)
    );

    l1d_pf3_sms_core #(
        .BANKS         (BANKS),
        .PC_WIDTH       (PC_WIDTH),
        .ADDR_WIDTH     (ADDR_WIDTH),
        .PHYSICAL_ADDR_WIDTH       (PF_PHYSICAL_ADDR_WIDTH),
        .LINE_BYTES (LINE_BYTES),
        .REGION_BYTES (PF_REGION_BYTES),
        .LINE_ADDR_WIDTH     (LINE_ADDR_WIDTH)
    ) u_sms_core (
        .clk             (clk),
        .rst             (rst),
        .pf_enable       (pf_enable),
        .train_valid     (train_valid),
        .train_no_train  (train_no_train),
        .train_pc        (train_pc),
        .train_addr      (train_addr),
        .evict_valid     (evict_valid),
        .evict_line_addr (evict_line_addr),
        .load_valid      (load_valid),
        .load_region     (load_region),
        .load_trigger_line       (load_trigger_line),
        .load_first_line      (load_first_line),
        .load_first_bank_onehot (load_first_bank_onehot),
        .load_second_line     (load_second_line),
        .load_rest_mask       (load_rest_mask)
    );

    l1d_pf3_sms_expand #(
        .BANKS           (BANKS),
        .LINE_ADDR_WIDTH       (LINE_ADDR_WIDTH),
        .REGION_NUMBER_WIDTH (PF_PHYSICAL_ADDR_WIDTH - OFFSET_WIDTH - SMS_LINE_IN_REGION_WIDTH),
        .LINE_IN_REGION_WIDTH        (SMS_LINE_IN_REGION_WIDTH)
    ) u_sms_expand (
        .clk             (clk),
        .rst             (rst),
        .pf_enable       (pf_enable),
        .load_valid      (load_valid),
        .load_region     (load_region),
        .load_trigger_line       (load_trigger_line),
        .load_first_line      (load_first_line),
        .load_first_bank_onehot (load_first_bank_onehot),
        .load_second_line     (load_second_line),
        .load_rest_mask       (load_rest_mask),
        .offer_held            (sms_held),
        .candidate_valid      (sms_valid),
        .candidate_line       (sms_line_addr),
        .candidate_bank       (sms_bank_onehot),
        .candidate_valid_data   (sms_valid_copy),
        .candidate_line_scan  (sms_scan_line_addr),
        .candidate_line_direct(sms_direct_line_addr),
        .candidate_pick_scan  (sms_pick_scan)
    );

    l1d_pf3_rank #(
        .BANKS       (BANKS),
        .LINE_ADDR_WIDTH   (LINE_ADDR_WIDTH),
        .HOLD_MAX (PF_HOLD_MAX)
    ) u_rank (
        .clk           (clk),
        .rst           (rst),
        .pf_enable     (pf_enable),
        .pf_req_ready  (pf_req_ready),
        .stride_valid       (stride_valid),
        .stride_valid_copies    (stride_valid_copies),
        .stride_line_addr        (stride_line_addr),
        .stride_bank_onehot        (stride_bank_onehot),
        .stride_unique      (stride_unique),
        .stream_valid       (stream_valid),
        .stream_valid_copies    (stream_valid_copies),
        .stream_line_addr        (stream_line_addr),
        .stream_scan_line_addr   (stream_scan_line_addr),
        .stream_direct_line_addr (stream_direct_line_addr),
        .stream_pick_scan   (stream_pick_scan),
        .stream_bank_onehot        (stream_bank_onehot),
        .stream_unique      (stream_unique),
        .sms_valid       (sms_valid),
        .sms_valid_copy    (sms_valid_copy),
        .sms_line_addr        (sms_line_addr),
        .sms_scan_line_addr   (sms_scan_line_addr),
        .sms_direct_line_addr (sms_direct_line_addr),
        .sms_pick_scan   (sms_pick_scan),
        .sms_bank_onehot        (sms_bank_onehot),
        .pf_feedback_valid      (pf_feedback_valid),
        .stream_held        (stream_held),
        .sms_held        (sms_held),
        .pf_req_valid  (pf_req_valid),
        .pf_req_line_addr   (pf_req_line_addr),
        .pf_req_unique (pf_req_unique)
    );

endmodule

`default_nettype wire
`endif // L1D_PREFETCH_UNIT_V
