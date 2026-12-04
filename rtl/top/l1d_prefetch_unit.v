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
//   TRAINING SOURCE (L1D_PF_TRAIN_FRONT, 2026-12-03):
//     0  the banks' S2 records (default): 4 lanes in c0+4, the lowest
//        lane wins in stride / stream, so records of other banks are
//        lost and the order of the program is lost across banks.
//     1  the port front: every load / store the LSU hands to the cache
//        (ports 0..2) goes through l1d_pf3_train_queue in program order,
//        one per cycle, on lane 0 of every engine (c0+2). The cache side
//        still gives what only it knows: misses and first uses of
//        prefetched lines go to the stream as push events (all 4 lanes,
//        none dropped), evictions still go to SMS. The stride's 3 x page
//        offset (2g5-5) then comes from the queue (out_triple_offset),
//        bit for bit the bank's value for the same address.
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
//   PF_TRAIN_FRONT  default `L1D_PF_TRAIN_FRONT (0): the training source
//                   (see above); 1 = port front
//   PF_FRONT_DEPTH  default 8: places of the front training queue
//   SIMULATION TEST KNOBS (macros set by the test run script only; the
//   defaults are the normal design):
//     VISHWA_PF_ENGINES      default 3'b111: engine mask, bit 0 stride,
//                            bit 1 stream, bit 2 SMS (0 = its candidate
//                            valid is forced to 0)
//     VISHWA_PF_STREAM_DEPTH default 4: the stream's LEAD_DEPTH (lines)
//
// PORTS (same as the 5-stage l1d_prefetch_unit; b = bank, [b*W +: W])
//   clk, rst                     in   1          clock; synchronous reset
//   pf_enable                    in   1          1 = prefetching on
//   train_valid/_pc/_addr/_is_store/_miss/_pf_hit/_no_train
//                                in   4 / 4x64 / 4x64 / 4 / 4 / 4 / 4
//                                the banks' S2 records (c0+4)
//   train_triple_offset          in   4x14       2g5-5: 3 x page offset
//   front_valid/_pc/_addr/_store in   3 / 3x64 / 3x64 / 3
//                                the port front (pins, c0): a trainable
//                                request of port p (used only if
//                                PF_TRAIN_FRONT = 1)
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
//   A1 PF_TRAIN_FRONT = 0: stride and stream take one record per cycle
//      (lowest bank lane) and lose the others; SMS takes one (rotating
//      lane) and queues the rest in its FIFO.
//      PF_TRAIN_FRONT = 1: one record per cycle from the front queue,
//      nothing lost unless more than PF_FRONT_DEPTH records wait (not
//      counted in this version; never with the single-port core).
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
    parameter PF_REGION_BYTES = 2048,               // default 2048 bytes: SMS region
    parameter PF_TRAIN_FRONT = `L1D_PF_TRAIN_FRONT, // default 0: bank training (1 = port front)
    parameter PF_FRONT_DEPTH = 8                    // default 8 records: front queue places
) (
    clk, rst, pf_enable,
    train_valid, train_pc, train_addr, train_triple_offset, train_is_store, train_miss,
    train_pf_hit, train_no_train,
    front_valid, front_pc, front_addr, front_store,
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
    localparam FRONT_PORTS = 3;                       // 3: front request ports 0..2 with a PC
                                                      //   (the VPU port has none)

    // ---- simulation test knobs (defaults = the normal design) ----
`ifdef VISHWA_PF_ENGINES
    localparam [2:0] PF_ENGINE_ENABLE = `VISHWA_PF_ENGINES; // 3 bits: engine mask
`else
    localparam [2:0] PF_ENGINE_ENABLE = 3'b111;   // default 3'b111: stride, stream, SMS on
`endif
`ifdef VISHWA_PF_STREAM_DEPTH
    localparam PF_STREAM_LEAD_DEPTH = `VISHWA_PF_STREAM_DEPTH; // stream lead in lines
`else
    localparam PF_STREAM_LEAD_DEPTH = 4;          // default 4 lines: the stream's LEAD_DEPTH
`endif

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
    input  wire [FRONT_PORTS-1:0]            front_valid;  // FRONT_PORTS = 3: port p trainable (pins, c0)
    input  wire [FRONT_PORTS*PC_WIDTH-1:0]   front_pc;     // 3 x 64: its instruction PC
    input  wire [FRONT_PORTS*ADDR_WIDTH-1:0] front_addr;   // 3 x 64: its byte address
    input  wire [FRONT_PORTS-1:0]            front_store;  // 3: 1 = store (port 2)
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
    // the engines' candidate valids before the test-knob engine mask
    wire                   stride_valid_raw;         // stride candidate, unmasked
    wire [BANKS:0]         stride_valid_copies_raw;  // BANKS+1 = 5: its copies, unmasked
    wire                   stream_valid_raw;         // stream candidate, unmasked
    wire [BANKS:0]         stream_valid_copies_raw;  // BANKS+1 = 5: its copies, unmasked
    wire                   sms_valid_raw;            // SMS candidate, unmasked
    wire                   sms_valid_copy_raw;       // its data copy, unmasked
    // the records the engines train on (front queue or bank lanes)
    wire [BANKS-1:0]                    engine_train_valid;    // BANKS = 4
    wire [BANKS*PC_WIDTH-1:0]           engine_train_pc;       // 4 x 64
    wire [BANKS*ADDR_WIDTH-1:0]         engine_train_addr;     // 4 x 64
    wire [BANKS*TRAIN_TRIPLE_WIDTH-1:0] engine_triple_offset;  // 4 x 14: 3 x page offset
    wire [BANKS-1:0]                    engine_train_is_store; // 4
    wire [BANKS-1:0]                    engine_train_miss;     // 4
    wire [BANKS-1:0]                    engine_train_pf_hit;   // 4
    wire [BANKS-1:0]                    engine_train_no_train; // 4
    wire [BANKS-1:0]                    stream_push_valid;     // BANKS = 4: stream push lanes
    wire [BANKS*ADDR_WIDTH-1:0]         stream_push_addr;      // 4 x 64: their addresses

    assign stride_clear = 1'b0;
    assign feedback_unused    = &{1'b0, pf_feedback_line_addr, pf_feedback_result};

    // ---- test knobs: an engine switched off offers nothing ----
    assign stride_valid        = stride_valid_raw & PF_ENGINE_ENABLE[0];
    assign stride_valid_copies = stride_valid_copies_raw & {(BANKS+1){PF_ENGINE_ENABLE[0]}};
    assign stream_valid        = stream_valid_raw & PF_ENGINE_ENABLE[1];
    assign stream_valid_copies = stream_valid_copies_raw & {(BANKS+1){PF_ENGINE_ENABLE[1]}};
    assign sms_valid           = sms_valid_raw & PF_ENGINE_ENABLE[2];
    assign sms_valid_copy      = sms_valid_copy_raw & PF_ENGINE_ENABLE[2];

    // ---- training source (PF_TRAIN_FRONT) ----
    generate
        if (PF_TRAIN_FRONT != 0) begin : g_front
            wire                          queue_valid;  // queue record valid
            wire [PC_WIDTH-1:0]           queue_pc;     // PC_WIDTH = 64 bits
            wire [ADDR_WIDTH-1:0]         queue_addr;   // ADDR_WIDTH = 64 bits
            wire [TRAIN_TRIPLE_WIDTH-1:0] queue_triple_offset; // 14 bits: 3 x page offset
            wire                          queue_store;  // store bit
            l1d_pf3_train_queue #(
                .PORTS      (FRONT_PORTS),
                .PC_WIDTH   (PC_WIDTH),
                .ADDR_WIDTH (ADDR_WIDTH),
                .DEPTH      (PF_FRONT_DEPTH),
                .PAGE_BYTES (`L1D_PF_PAGE_BYTES)   // same page as the stride (2g5-5)
            ) u_train_queue (
                .clk               (clk),
                .rst               (rst),
                .pf_enable         (pf_enable),
                .in_valid          (front_valid),
                .in_pc             (front_pc),
                .in_addr           (front_addr),
                .in_store          (front_store),
                .out_valid         (queue_valid),
                .out_pc            (queue_pc),
                .out_addr          (queue_addr),
                .out_triple_offset (queue_triple_offset),
                .out_store         (queue_store)
            );
            // the queue record on lane 0; lanes 1..3 idle (the hint
            // bank of every engine comes from the address, not the lane)
            assign engine_train_valid    = {{(BANKS-1){1'b0}}, queue_valid};
            assign engine_train_pc       = {{((BANKS-1)*PC_WIDTH){1'b0}}, queue_pc};
            assign engine_train_addr     = {{((BANKS-1)*ADDR_WIDTH){1'b0}}, queue_addr};
            // the stride's 3 x page offset of the queue record (2g5-5)
            assign engine_triple_offset  = {{((BANKS-1)*TRAIN_TRIPLE_WIDTH){1'b0}},
                                            queue_triple_offset};
            assign engine_train_is_store = {{(BANKS-1){1'b0}}, queue_store};
            // hit / miss unknown at the front: the stream takes them
            // from the push lanes (FRONT_TRAIN), the others never use them
            assign engine_train_miss     = {BANKS{1'b0}};
            assign engine_train_pf_hit   = {BANKS{1'b0}};
            // the front already left out untrainable requests
            assign engine_train_no_train = {BANKS{1'b0}};
            // push: a trainable bank record that missed or used a
            // prefetched line for the first time; all 4 lanes kept
            assign stream_push_valid     = train_valid & ~train_no_train
                                           & (train_miss | train_pf_hit);
            assign stream_push_addr      = train_addr;
        end
        else begin : g_bank
            // bank training (default): the banks' records, no push events
            assign engine_train_valid    = train_valid;
            assign engine_train_pc       = train_pc;
            assign engine_train_addr     = train_addr;
            assign engine_triple_offset  = train_triple_offset;
            assign engine_train_is_store = train_is_store;
            assign engine_train_miss     = train_miss;
            assign engine_train_pf_hit   = train_pf_hit;
            assign engine_train_no_train = train_no_train;
            assign stream_push_valid     = {BANKS{1'b0}};
            assign stream_push_addr      = {(BANKS*ADDR_WIDTH){1'b0}};
        end // else (bank training)
    endgenerate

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
        .train_valid    (engine_train_valid),
        .train_no_train (engine_train_no_train),
        .train_is_store (engine_train_is_store),
        .train_pc       (engine_train_pc),
        .train_addr     (engine_train_addr),
        .train_triple_offset (engine_triple_offset),   // 2g5-5 (bank or queue)
        .candidate_valid     (stride_valid_raw),
        .candidate_valid_copies  (stride_valid_copies_raw),
        .candidate_line_addr      (stride_line_addr),
        .candidate_bank_onehot      (stride_bank_onehot),
        .candidate_unique    (stride_unique)
    );

    l1d_pf3_stream #(
        .BANKS         (BANKS),
        .ADDR_WIDTH     (ADDR_WIDTH),
        .PHYSICAL_ADDR_WIDTH       (PF_PHYSICAL_ADDR_WIDTH),
        .LINE_BYTES (LINE_BYTES),
        .LEAD_DEPTH (PF_STREAM_LEAD_DEPTH),   // test knob, default 4 (= its default)
        .FRONT_TRAIN (PF_TRAIN_FRONT)
    ) u_stream (
        .clk            (clk),
        .rst            (rst),
        .pf_enable      (pf_enable),
        .train_valid    (engine_train_valid),
        .train_no_train (engine_train_no_train),
        .train_addr     (engine_train_addr),
        .train_is_store (engine_train_is_store),
        .train_miss     (engine_train_miss),
        .train_pf_hit   (engine_train_pf_hit),
        .push_valid     (stream_push_valid),
        .push_addr      (stream_push_addr),
        .offer_held           (stream_held),
        .candidate_valid     (stream_valid_raw),
        .candidate_valid_data  (stream_valid_copies_raw),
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
        .train_valid     (engine_train_valid),
        .train_no_train  (engine_train_no_train),
        .train_pc        (engine_train_pc),
        .train_addr      (engine_train_addr),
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
        .candidate_valid      (sms_valid_raw),
        .candidate_line       (sms_line_addr),
        .candidate_bank       (sms_bank_onehot),
        .candidate_valid_data   (sms_valid_copy_raw),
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
