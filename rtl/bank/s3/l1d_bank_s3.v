// ============================================================================
// l1d_bank_s3.v  -  bank stage S3: the AMO line merge, the response arbiter (pipeline / MSHR / NC), the memory channels
// ============================================================================
// IN SIMPLE WORDS
//   Three small jobs at the exit of the bank:
//   1. S3 of an AMO hit: the AMO unit's new value (computed in S2) is put at its byte position into the old line, and the
//      merged line goes to the data SRAM write port (l1d_bank_r) in this cycle.
//   2. The response arbiter: in each cycle at most one answer leaves the bank into its port's FIFO in l1d_resp_merge. The
//      pipeline's own answer (decided in S2, "s2_rsp_valid") goes first; otherwise an MSHR answer, then a non-cacheable answer,
//      but only when every port's FIFO has a place beyond the ones promised to R and S1 (miss_rsp_push_ok). The seat of the answer
//      that leaves is freed (done_*). NOTE: this push happens in the S2 cycle of the pipeline's answer (no S3 register for
//      answers); the name "s2_rsp_valid" is kept from cache_v2.
//   3. The memory channels: refills of the MSHR go out before non-cacheable reads; victim-cache writebacks before
//      non-cacheable writes.
//
//   s3_* registers (AMO) ---> merge ---> s3_merged_line (to the data SRAM write port)
//   s2_rsp_valid / s2_rsp_packet (S2), MSHR answer, NC answer ---> one push ---> lsu_response_* , done_*
//   MSHR read, NC read ---> axi_read_req_*;   VC writeback, NC write ---> axi_write_req_*
//
// STAGE / CYCLE
//   No registers. The AMO merge works on the S3 registers (cycle after S2); the response arbiter and the memory channels
//   are combinational in the cycle of their inputs.
//
// INSTANTIATED BY
//   l1d_bank, instance u_s3 (one per bank).
//
// PARAMETERS
//   `L1D_PARAMS   all cache parameters (l1d_defines.vh); used here: LINE_BYTES (64), WRITE_DATA_WIDTH (64),
//                 AXI_DATA_WIDTH (128) and the widths of l1d_fields.vh
//   BANK_ID       default 0: number of this bank (debug messages only)
//
// PORTS (name, direction, width at the defaults, meaning)
//   clk, rst                           in   1      clock and reset (debug counters only: this module has no registers)
//   s3_old_line, s3_amo_byte_en, s3_amo_byte_offset, s3_amo_new_word      in   512/64/6/64  the S3 registers of an AMO hit (from l1d_bank_s2)
//   s3_merged_line                          out  512    the old line with the AMO result in place
//   s2_rsp_valid, s2_rsp_packet, s2_seat           in   1/74/3 the pipeline answers now: its packet and seat
//   mshr_rsp_valid/_pkt/_seat            in   1/74/3 an MSHR answer waits;   mshr_rsp_taken out 1: it is taken
//   nc_rsp_valid/_pkt/_seat            in   1/74/3 a non-cacheable answer waits;   nc_rsp_taken out 1: it is taken
//   miss_rsp_push_ok                            in   1      an MSHR / NC answer may be pushed (credit, from l1d_bank_s0)
//   lsu_response_fifo_free_N           in   3      free places of port N's FIFO (debug messages only)
//   lsu_response_valid/_packet         out  1/74   the push into this bank's response FIFO
//   done_valid, done_seat              out  1/3    a response left: free this seat
//   m_rd_* / n_rd_* (in), mshr_rd_ready / nc_rd_ready (out)   the MSHR and NC read requests
//   vc_wr_* / n_wr_* (in), vc_wr_ready / nc_wr_ready (out) the victim-cache and NC write requests
//   axi_read_req_* , axi_write_req_*   out / in    the memory channels of the bank (to l1d_l2_port)
//
// WORKED EXAMPLE (the pipeline answers a hit while an MSHR answer waits)
//   s2_rsp_valid = 1, mshr_rsp_valid = 1, miss_rsp_push_ok = 1 -> lsu_response_packet = s2_rsp_packet, mshr_rsp_take = 0 (the MSHR answer waits one
//   more cycle), done_seat = s2_seat. Next cycle, with no pipeline answer: mshr_rsp_take = 1, packet = mshr_rsp_packet.
//
// VERILOG WORDS USED IN THIS FILE
//   {a, b}               glue a and b side by side;  {N{1'b0}} = N zero bits
//   x << {off, 3'b000}   shift x left by off bytes (off * 8 bits)
// ============================================================================
`ifndef L1D_BANK_S3_V
`define L1D_BANK_S3_V
`default_nettype none
`include "l1d_defines.vh"

module l1d_bank_s3 #(
    `L1D_PARAMS,                                       // all cache parameters (l1d_defines.vh)
    parameter BANK_ID = 0                              // default 0: number of this bank (debug messages only)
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

    // ---- local constants ----
    localparam [7:0]          LINE_BURST_LEN  = AXI_BURST_LEN;                  // AXI burst length of a whole line (beats minus one), 3 at 128-bit beats
    localparam [2:0]          FULL_BEAT_SIZE = AXI_BURST_SIZE[2:0];            // AXI size of a full beat, 4 (16 bytes) at 128-bit beats; low 3 bits of the 32-bit $clog2 value (the AXI size field is 3 bits)
    localparam [OFFSET_WIDTH-1:0] ZERO_LINE_OFFSET   = {OFFSET_WIDTH{1'b0}};         // zero line offset appended to a line address, OFFSET_WIDTH = 6 bits

    // ======================================================================
    // Ports
    // ======================================================================
    input  wire                        clk;                      // clock (debug counters only)
    input  wire                        rst;                      // synchronous reset, active high (debug counters only)
    // ---- S3 of an AMO hit (registers of l1d_bank_s2) ----
    input  wire [LINE_WIDTH-1:0]           s3_old_line;                   // the old line, LINE_WIDTH = 512 bits
    input  wire [LINE_BYTES-1:0]       s3_amo_byte_en;                    // bytes of the AMO word, LINE_BYTES = 64 bits
    input  wire [OFFSET_WIDTH-1:0]         s3_amo_byte_offset;                   // byte offset of the AMO word, 6 bits
    input  wire [WRITE_DATA_WIDTH-1:0] s3_amo_new_word;                   // the AMO unit's result, aligned to bit 0, 64 bits
    output reg  [LINE_WIDTH-1:0]           s3_merged_line;                // the old line with the result in place, 512 bits
    // ---- answers that want to leave the bank ----
    input  wire                        s2_rsp_valid;                  // the pipeline answers now (decided in S2)
    input  wire [RSP_WIDTH-1:0]           s2_rsp_packet;                   // its response packet, RSP_WIDTH = 74 bits
    input  wire [SEAT_IDX_WIDTH-1:0]           s2_seat;                  // its seat, SEAT_IDX_WIDTH = 3 bits
    input  wire                        mshr_rsp_valid;             // an MSHR answer waits
    input  wire [RSP_WIDTH-1:0]           mshr_rsp_packet;               // its packet, 74 bits
    input  wire [SEAT_IDX_WIDTH-1:0]           mshr_rsp_seat;              // its seat, 3 bits
    output wire                        mshr_rsp_taken;               // the MSHR answer is taken this cycle
    input  wire                        nc_rsp_valid;             // a non-cacheable answer waits
    input  wire [RSP_WIDTH-1:0]           nc_rsp_packet;               // its packet, 74 bits
    input  wire [SEAT_IDX_WIDTH-1:0]           nc_rsp_seat;              // its seat, 3 bits
    output wire                        nc_rsp_taken;               // the NC answer is taken this cycle
    input  wire                        miss_rsp_push_ok;                  // an MSHR / NC answer may be pushed (credit)
    input  wire [RSP_FREE_CNT_WIDTH-1:0]           lsu_response_fifo_free_0; // free places of port 0 FIFO (debug messages only), 3 bits
    input  wire [RSP_FREE_CNT_WIDTH-1:0]           lsu_response_fifo_free_1; // ... port 1, 3 bits
    input  wire [RSP_FREE_CNT_WIDTH-1:0]           lsu_response_fifo_free_2; // ... port 2, 3 bits
    input  wire [RSP_FREE_CNT_WIDTH-1:0]           lsu_response_fifo_free_3; // ... port 3, 3 bits
    wire [4*RSP_FREE_CNT_WIDTH-1:0] rsp_fifo_free_all = {lsu_response_fifo_free_3, lsu_response_fifo_free_2, lsu_response_fifo_free_1, lsu_response_fifo_free_0};  // debug print only, ports 3..0
    // ---- the push into this bank's response FIFO ----
    output wire                        lsu_response_valid;       // a response leaves the bank this cycle
    output wire [RSP_WIDTH-1:0]           lsu_response_packet;      // its packet, 74 bits
    output wire [LSU_PORTS-1:0]        own_response_push_port;   // bit p: the push of this cycle is an answer for port p, LSU_PORTS = 4 bits
    output reg                         done_valid;               // a response left: its seat is freed
    output reg  [SEAT_IDX_WIDTH-1:0]           done_seat;                // that seat, 3 bits
    // ---- read requests of the MSHR and the NC queue ----
    input  wire                        mshr_rd_valid;               // the MSHR offers a line read
    output wire                        mshr_rd_ready;               // ... it is taken
    input  wire [LINE_ADDR_WIDTH-1:0]      mshr_rd_line_addr;                // ... line address, LINE_ADDR_WIDTH = 58 bits
    input  wire [MSHR_ID_WIDTH-1:0]        mshr_rd_entry_id;                 // ... MSHR entry (part of the AXI id), 3 bits
    input  wire                        mshr_rd_unique;              // ... the line is wanted unique
    input  wire                        nc_rd_valid;               // the NC queue offers a read
    output wire                        nc_rd_ready;               // ... it is taken
    input  wire [ADDR_WIDTH-1:0]           nc_rd_addr;                // ... byte address, ADDR_WIDTH = 64 bits
    input  wire [2:0]                  nc_rd_size;                // ... AXI size
    // ---- write requests of the victim cache and the NC queue ----
    input  wire                        vc_wr_valid;              // the victim cache offers a line writeback
    output wire                        vc_wr_ready;              // ... it is taken
    input  wire [LINE_ADDR_WIDTH-1:0]      vc_wr_line_addr;               // ... line address, 58 bits
    input  wire [VC_ID_WIDTH-1:0]          vc_wr_slot_id;                // ... slot number (part of the AXI id), VC_ID_WIDTH = 3 bits
    input  wire [LINE_WIDTH-1:0]           vc_wr_data;               // ... the line, 512 bits
    input  wire                        nc_wr_valid;               // the NC queue offers a write
    output wire                        nc_wr_ready;               // ... it is taken
    input  wire [ADDR_WIDTH-1:0]           nc_wr_addr;                // ... byte address, 64 bits
    input  wire [2:0]                  nc_wr_size;                // ... AXI size
    input  wire [AXI_DATA_WIDTH-1:0]       nc_wr_data;                // ... one beat, AXI_DATA_WIDTH = 128 bits
    input  wire [AXI_STROBE_WIDTH-1:0]       nc_wr_strobe;                // ... its byte strobes, AXI_STROBE_WIDTH = 16 bits
    // ---- memory channels of the bank (to l1d_l2_port) ----
    output wire                        axi_read_req_valid;       // the bank offers a read request
    input  wire                        axi_read_req_ready;       // the L2 port took it
    output wire [AXI_ADDR_WIDTH-1:0]       axi_read_req_addr;        // read address, AXI_ADDR_WIDTH = 64 bits
    output wire [7:0]                  axi_read_req_burst_len;   // beats minus one
    output wire [2:0]                  axi_read_req_size;        // AXI size
    output wire [AXI_SUB_ID_WIDTH-1:0]      axi_read_req_sub_id;      // MSHR entry (0 for non-cacheable), AXI_SUB_ID_WIDTH = 3 bits
    output wire                        axi_read_req_non_cacheable;  // 1 = non-cacheable access
    output wire                        axi_read_req_unique;      // the line is wanted unique
    output wire                        axi_write_req_valid;      // the bank offers a write request
    input  wire                        axi_write_req_ready;      // the L2 port took it
    output wire [AXI_ADDR_WIDTH-1:0]       axi_write_req_addr;       // write address, 64 bits
    output wire [7:0]                  axi_write_req_burst_len;  // beats minus one
    output wire [2:0]                  axi_write_req_size;       // AXI size
    output wire [AXI_SUB_ID_WIDTH-1:0]      axi_write_req_sub_id;     // victim-cache slot (0 for non-cacheable), 3 bits
    output wire                        axi_write_req_non_cacheable; // 1 = non-cacheable access
    output wire [LINE_WIDTH-1:0]           axi_write_req_data;       // whole line (beat k at [k*AXI_DATA_WIDTH +: AXI_DATA_WIDTH]), 512 bits
    output wire [AXI_STROBE_WIDTH-1:0]       axi_write_req_strobe;     // strobes of a single-beat (non-cacheable) write, 16 bits

    // ======================================================================
    // S3 of an AMO hit: the new value merged into the old line
    // ======================================================================
    // S3: the new value at its byte position, merged byte by byte into the old line
    // 2g5-5 (GR-1): the same value as {word} << {offset, 3'b000} over the whole line, built from a shift inside one
    // WRITE_DATA_WIDTH word (3 mux levels on 64 bits instead of 6 on 512) and a byte mask from the offset flop alone:
    //   line byte b holds word byte (b - offset) when 0 <= b - offset < WORD_BYTES, else 0 (the line shift's zero fill).
    //   For such b, b - offset = (b mod WORD_BYTES) - offset[low], with b / WORD_BYTES = offset / WORD_BYTES, or
    //   b / WORD_BYTES = offset / WORD_BYTES + 1 when (b mod WORD_BYTES) < offset[low]; the word shift below keeps the
    //   bytes shifted past the word top (word_in_place_high) for that second case.
    // Example: offset 12 (word 1, low 4), 4-byte AMO: bytes 12..15 take word bytes 0..3 from word_in_place_low, all others 0.
    localparam WORD_BYTES        = WRITE_DATA_WIDTH / 8;                            // 8 bytes per word
    localparam WORD_LOW_WIDTH    = $clog2(WORD_BYTES);                              // 3 bits: byte in word
    localparam WORDS_PER_LINE    = LINE_BYTES / WORD_BYTES;                         // 8 words per line
    wire [WORD_LOW_WIDTH-1:0] amo_low_offset  = s3_amo_byte_offset[WORD_LOW_WIDTH-1:0];                     // 3 bits
    wire [OFFSET_WIDTH-WORD_LOW_WIDTH-1:0] amo_word_index = s3_amo_byte_offset[OFFSET_WIDTH-1:WORD_LOW_WIDTH]; // 3 bits
    wire [2*WRITE_DATA_WIDTH-1:0] word_in_place = {{WRITE_DATA_WIDTH{1'b0}}, s3_amo_new_word} << {amo_low_offset, 3'b000}; // 128 bits
    wire [WRITE_DATA_WIDTH-1:0] word_in_place_low  = word_in_place[WRITE_DATA_WIDTH-1:0];                    // bytes in the offset's word, 64 bits
    wire [WRITE_DATA_WIDTH-1:0] word_in_place_high = word_in_place[2*WRITE_DATA_WIDTH-1:WRITE_DATA_WIDTH];   // bytes in the next word, 64 bits
    integer merge_byte_idx;
    reg     in_low_word;                                         // line byte b is in the offset's word, at or above the offset
    reg     in_high_word;                                        // line byte b is in the next word, below offset + WORD_BYTES
    reg [7:0] amo_byte;                                          // the shifted value's byte b (0 outside the word), 8 bits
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

    // ======================================================================
    // Response arbiter (the pipeline answers in S2, then MSHR, then NC)
    // ======================================================================
    // ---- The pipeline's own answer (s2_rsp_push, decided in S2) goes first; otherwise an MSHR response, then an NC response, when a place
    //      in the response FIFO is free beyond the ones promised to R / S1 (miss_rsp_push_ok). The push goes into this bank's FIFO in
    //      l1d_resp_merge in this cycle; when that FIFO is empty the merger takes it straight into its output register. ----
    wire s2_rsp_push = s2_rsp_valid;                               // (s2_rsp_valid keeps its cache_v2 name: "this request answers now")
    wire mshr_rsp_take = !s2_rsp_push && mshr_rsp_valid && miss_rsp_push_ok;
    wire nc_rsp_take = !s2_rsp_push && !mshr_rsp_valid && nc_rsp_valid && miss_rsp_push_ok;
    wire miss_rsp_push = mshr_rsp_take || nc_rsp_take;                    // an MSHR or NC answer is pushed this cycle
    assign mshr_rsp_taken = mshr_rsp_take;
    assign nc_rsp_taken = nc_rsp_take;

    // the response push of this bank: the S2 answer, or an MSHR / NC response
    assign lsu_response_valid  = s2_rsp_push || miss_rsp_push;
    assign lsu_response_packet = s2_rsp_push ? s2_rsp_packet : (mshr_rsp_take ? mshr_rsp_packet : nc_rsp_packet);

    // TIMING OPT (crossbank iteration CB-1, 2026-11-26): the one-hot port of this cycle's push, built WITHOUT the packet mux.
    //   Before: own_response_push_port[p] = lsu_response_valid && (lsu_response_packet[port field] == p), i.e. the decision (s2_rsp_push,
    //   mshr_rsp_take, nc_rsp_take, with the late credit miss_rsp_push_ok) selected a 74-bit packet and the port field of that packet was decoded again.
    //   Now: the port field of each source is decoded from flops of that source (early), and the late signals only gate it:
    //     s2_push_port_onehot[p]   = s2_rsp_push && (port field of s2_rsp_packet == p)                       (no miss_rsp_push_ok in it)
    //     miss_push_port_onehot[p] = the port p answer that WOULD be taken if miss_rsp_push_ok = 1: !s2_rsp_push && (MSHR answer of port p, or
    //                        no MSHR answer and an NC answer of port p)                    (no miss_rsp_push_ok in it)
    //     own_response_push_port = s2_push_port_onehot | (miss_push_port_onehot & miss_rsp_push_ok)                 (miss_rsp_push_ok enters at the last AND-OR)
    //   Exact: mshr_rsp_take = !s2_rsp_push && mshr_rsp_valid && miss_rsp_push_ok and nc_rsp_take = !s2_rsp_push && !mshr_rsp_valid && nc_rsp_valid && miss_rsp_push_ok exclude
    //   each other, and the packet select has the same priority (s2_rsp_push, then mshr_rsp_take, then nc_rsp_take), so the value is bit-for-bit the same.
    // Example: s2_rsp_push = 0, MSHR answer for port 2 waiting, miss_rsp_push_ok = 1 -> s2_push_port_onehot = 0000, miss_push_port_onehot = 0100, result 0100.
    reg [LSU_PORTS-1:0] s2_push_port_onehot;                      // the S2 answer of this cycle, one-hot by port (early), 4 bits
    reg [LSU_PORTS-1:0] miss_push_port_onehot;                    // the MSHR / NC answer that miss_rsp_push_ok would let through, one-hot by port (early), 4 bits
    integer             push_port_idx;                    // loop variable: port
    always @* begin
        for (push_port_idx = 0; push_port_idx < LSU_PORTS; push_port_idx = push_port_idx + 1) begin
            s2_push_port_onehot[push_port_idx]   = s2_rsp_push && (s2_rsp_packet[RSP_PORT_LSB +: PORT_IDX_WIDTH] == push_port_idx[PORT_IDX_WIDTH-1:0]);   // push_port_idx = 0 .. 3 fits PORT_IDX_WIDTH = 2 bits
            miss_push_port_onehot[push_port_idx] = !s2_rsp_push && (mshr_rsp_valid ? (mshr_rsp_packet[RSP_PORT_LSB +: PORT_IDX_WIDTH] == push_port_idx[PORT_IDX_WIDTH-1:0])
                                                                      : (nc_rsp_valid && (nc_rsp_packet[RSP_PORT_LSB +: PORT_IDX_WIDTH] == push_port_idx[PORT_IDX_WIDTH-1:0])));
        end
    end
    assign own_response_push_port = s2_push_port_onehot | (miss_push_port_onehot & {LSU_PORTS{miss_rsp_push_ok}});

    // the seat to free is that of the response that leaves: S2's, or the MSHR's, or the NC's
    always @* begin
        done_valid = lsu_response_valid;
        done_seat  = s2_rsp_push ? s2_seat : (mshr_rsp_take ? mshr_rsp_seat : nc_rsp_seat);
    end

    // ======================================================================
    // Memory channels: MSHR / NC reads, victim-cache / NC writes
    // ======================================================================
    // ---- MEMORY CHANNELS. READ: cacheable line refills (MSHR) first, then the NC access. ----
    wire [ADDR_WIDTH-1:0] mshr_rd_addr = {mshr_rd_line_addr, ZERO_LINE_OFFSET};
    wire [ADDR_WIDTH-1:0] read_req_addr = mshr_rd_valid ? mshr_rd_addr : nc_rd_addr;
    assign axi_read_req_valid   = mshr_rd_valid || nc_rd_valid;
    assign mshr_rd_ready = axi_read_req_ready && mshr_rd_valid;
    assign nc_rd_ready = axi_read_req_ready && !mshr_rd_valid;
    assign axi_read_req_addr    = read_req_addr;                        // zero-extended / truncated to AXI_ADDR_WIDTH
    assign axi_read_req_burst_len     = mshr_rd_valid ? LINE_BURST_LEN : 8'd0;
    assign axi_read_req_size    = mshr_rd_valid ? FULL_BEAT_SIZE : nc_rd_size;
    assign axi_read_req_sub_id     = mshr_rd_valid ? mshr_rd_entry_id : {AXI_SUB_ID_WIDTH{1'b0}};
    assign axi_read_req_non_cacheable      = !mshr_rd_valid;
    assign axi_read_req_unique  = mshr_rd_valid && mshr_rd_unique;

    // write: victim-cache writebacks first, then the NC store
    // ---- WRITE: victim-cache writebacks first, then the NC store. A line is written as a burst (LINE_BURST_LEN), an NC store as one beat. ----
    wire [ADDR_WIDTH-1:0] vc_wr_addr = {vc_wr_line_addr, ZERO_LINE_OFFSET};
    wire [ADDR_WIDTH-1:0] write_req_addr  = vc_wr_valid ? vc_wr_addr : nc_wr_addr;
    wire [LINE_WIDTH-1:0] nc_wr_line  = {{(LINE_WIDTH-AXI_DATA_WIDTH){1'b0}}, nc_wr_data};   // NC beat in the low bits; LINE_WIDTH-AXI_DATA_WIDTH = 512-128 = 384 zero bits above the 128-bit beat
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

// ---- simulation-only trace (compiled only when L1D_DEBUG is defined): responses that leave and answers that cannot leave ----

endmodule

`default_nettype wire
`endif // L1D_BANK_S3_V
