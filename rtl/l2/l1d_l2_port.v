// ============================================================================
// l1d_l2_port.v  -  ONE cache bank's connection to its own L2 bank port (cache_v7_freeze, four L2 bank ports)
// ============================================================================
// FOUR L2 BANK PORTS (cache_v7_freeze, PLAN_4BANK_L2.md, user decisions D2 / D3 of 2026-12-04):
//   The L2 is four independent banks with one data port each. Cache bank b talks ONLY to L2 bank port b, so this
//   module now serves ONE cache bank; l1d_top builds NUM_BANKS = 4 copies in a generate loop (instance
//   g_l2_port[b].u_l2_port, parameter BANK_ID = b). Each copy has its own request register, its own 6-bit TRID pool
//   (64 tids per bank port, D2) and its own answer register. A response on port b always belongs to bank b, so:
//     - the bank round robins (two l1d_arb_rr_flat, read and write) are removed: one bank offers at most one read and
//       one write, and the read / write turn (last_was_write_q) alone picks between them, as before;
//     - the bank field of the route table and of the answer register is removed (route 8 -> 6 bits);
//     - the answer steering compares no bank number: the answer register drives this bank's valids directly.
//   Unchanged per bank: packet packing (address, RW, MID, TRID, data, IS, PD, RU, side pins nc / mask), the NC read
//   mask decode and NC write beat placement (L2-1), the lowest-free tid search with the registered quad flags (L2-2,
//   L2-3, L2-5, L2-9), the one-hot route read (L2-2), UD grant (answer_dirty_q), error handling, the
//   l1d_rsp_ready rule (answer register only) and the refill hand-over snoop hold.
//   Also removed (dead before this change: no output or flop read them, synthesis already removed them): the
//   reference forms sel_read_size / sel_write_line / sel_write_strobe / sel_offset / nc_write_line / nc_write_mask /
//   nc_read_mask (+ nc_read_bytes, nc_read_end_byte), the priority encoder u_free_l2_id_encoder (l2_id_lowest_free,
//   l2_id_any_free), l2_id_free_below, l2_id_lowest_free_onehot and l2_id_index_terms.
//
// TIMING OPT history (kept, per bank port):
//   L2-1  candidate fields are built from the bank's own inputs before the pick; the NC read mask is a decode with no
//         adder: bit i = (offset <= i) and (offset >= i + 1 - 2**size); the NC write beat and strobes are placed by
//         a beat decode instead of a shift. With one bank the pick is a 2:1 choice (read or write candidate).
//   L2-2  route table read by a one-hot decode of the answer tid and a flat AND-OR; first beat, last beat and "line
//         read" are formed per entry before the AND-OR. Route write and busy set use take_if_l2_id_free.
//   L2-3  lowest free tid from radix-4 any-free levels (quad of 4 tids, block of 4 quads, all 4 blocks).
//   L2-5  tid number from the radix-4 "first" flags (3 digits of 2 bits).
//   L2-9  quad flags are the register l2_id_quad_free_q (16 flops, reset all ones); invariant l2_id_quad_free_q[q] =
//         OR of the free bits of quad q in every cycle. Next value: clear in quad q | two or more tids of quad q
//         free | (l2_id_quad_free_q[q] & ~take in quad q).
//   (L2-5 named (* keep *) nets; the attribute is not in this folder (SYNTH_RULES S-1); the tool may merge them.)
//   Note: ASAP7 has no enable flop; every enable register is a plain flop with a 2-level mux at D.
// ============================================================================
// IN SIMPLE WORDS
//   Bank b wants to read lines from the L2 (refills, prefetches), write dirty lines back (victim write-backs) and do
//   single non-cacheable (NC) accesses. It has its OWN counter at the L2 (L2 bank port b), like a private post-office
//   window:
//     - REQUEST : the bank offers at most one read and one write. Reads and writes take turns when both wait. The
//                 chosen request gets a free transaction number (tid) of this port, is packed into one packet and
//                 held in the request register until L2 bank b takes it (s0_dcache_req_ready).
//     - RESPONSE: L2 bank b answers each request once, with the same tid. The tid tells which MSHR entry / victim
//                 slot / NC place the answer belongs to (route table). A line read is handed to the bank as
//                 AXI_BEATS beats (one per cycle, the bank's MSHR collects them); a write answer is one cycle.
//   No AXI here (D3: rtl/ ends at the four L2 bank ports; the AXI merge lives in ../../wrapper/).
//
// WHERE IT SITS
//   Parent: l1d_top, instance g_l2_port[b].u_l2_port, NUM_BANKS = 4 copies, one per cache bank (BANK_ID = b).
//   Not a pipeline stage: a miss already left the bank pipeline when it asks here.
//   Bank side keeps cache_v2_bank_pipe's names (the bank connects unchanged).
//
// PACKETS (document "L2 <-> L1 Interface Packets", MSB first; the same on each of the four L2 bank ports)
//   Handshake on both channels: transfer when valid && ready; once valid is 1 it stays 1 and the data stays stable
//   until the transfer (the request register below holds packet, nc and mask until s0_dcache_req_ready).
//   L1 REQUEST l1_dcache_req, L1_REQ_PKT_WIDTH = 588 bits:
//     [587:524] address 64 (PA; the 56-bit L2_ADDR_WIDTH address zero-extended, PA[63:56] = 0 assumed)
//     [523] RW (0 read, 1 write)  [522:521] MID (L2_MASTER_ID, 01 = L1D; the same MID on all four ports)
//     [520:515] TRID 6 (the tid, from THIS port's pool)  [514:3] data 512 (write: line / NC beat in place; read: 0)
//     [2] IS  [1] PD  [0] RU
//   Request kinds (IS is always 0 in a request):
//     Read             RW 0, RU 0              line read without unique (load, prefetch), or an NC read
//     ReadUnique       RW 0, RU 1              store miss / LR / SC / AMO (the bank's `unique` bit)
//     dirty write-back RW 1, IS 0, PD 1, RU 0  a victim / flush / clean line (always dirty, see CHECK 1)
//     NC write         RW 1, IS 0, PD 0, RU 0  (with l1_dcache_req_nc = 1)
//   SIDE PINS beside the request (user decision: NC stays outside the document packet), valid and stable with it:
//     l1_dcache_req_nc   1 bit   1 = non-cacheable access
//     l1_dcache_req_mask 64 bits byte mask: line read / write-back all ones,
//                        NC read = the 1 / 2 / 4 / 8 bytes, NC write = the strobes at their place in the line
//   L1 RESPONSE l1d_rsp_data, L1_RSP_PKT_WIDTH = 522 bits:
//     [521:520] MID (not checked)  [519:514] TRID 6  [513:2] data 512  [1] IS  [0] PD
//     Line read granted state: IS 0 PD 0 = UC (install E), IS 1 PD 0 = SC (install S), IS 0 PD 1 = UD (install M).
//     IS 1 PD 1 is not defined by the document: it is taken as SHARED (IS wins, PD ignored), the safe choice.
//     Write ack: data 0, IS 0, PD 0. IS / PD of a write ack and of an NC answer are ignored (bank sees 0).
//   SIDE PIN beside the response: l1d_rsp_err 1 bit, the answer is an error.
//
// CHECK 1 (why PD = 1, IS = 0 is a constant for every non-NC write)
//   The only non-NC writer of the bank write channel is the victim cache (l1d_bank_s3: nc = !vc_wr_valid). It sends
//   only WBPEND slots or dirty VALID slots. A WBPEND slot is either a VALID dirty slot that started a write-back, or
//   a flush / clean insert, which carries only M lines. A clean victim is dropped; a snoop read on a VALID slot
//   clears its dirty bit and the snooped slot is out of the write-back pick in that cycle; a dirty line is always
//   unique (M). So every line write is dirty and unique.
//
// WHY bank_refill_handover_busy
//   The L2 sends a whole line in one packet, but the bank's MSHR takes it as AXI_BEATS beats over AXI_BEATS cycles. A
//   snoop to that line, handled in the bank while the beats are still coming, would see the MSHR entry "without data"
//   and answer "not present" although the line is about to be installed. The L2 rule (no response for a line while a
//   snoop on it is open, README section 6) cannot cover this, because the beats are inside the cache. So while this
//   block hands a line to its bank, bank_refill_handover_busy = 1 and the bank starts no snoop (same hold as an AMO
//   read in flight). The hold lasts at most AXI_BEATS cycles (the bank always takes a beat), so it is bounded (S-1).
//   With four ports the hold is still per bank and still comes from the port of the same bank: same as before.
//
// PARAMETERS (defaults in brackets)
//   the cache parameters `L1D_PARAMS (NUM_BANKS 4, LINE_BYTES 64, AXI_DATA_WIDTH 128 = beat width inside the cache, ...)
//   L2_ADDR_WIDTH        [56] address bits the cache uses (Rev K physical address); zero-extended into the packet
//   L2_PACKET_ADDR_WIDTH [64] address field of the document request packet (must be > L2_ADDR_WIDTH)
//   L2_MASTER_ID_WIDTH   [2]  MID field bits (document: 2)
//   L2_ID_WIDTH          [6]  TRID field bits (document: 6, 64 tids per L2 bank port)
//   L2_MASTER_ID         [1]  MID this cache puts in every request (2'b01 = L1D, document), same on every port
//   BANK_ID              [0]  the cache bank / L2 bank port this copy serves (set by l1d_top's generate loop; names
//                             the copy only: every copy is identical logic)
//
// PORTS (direction, width at the defaults, meaning)
//   clk, rst                          in  1     clock; synchronous reset, active high
//   bank_read_req_valid               in  1     the bank offers a read
//   bank_read_req_ready               out 1     its read was taken this cycle
//   bank_read_req_addr                in  64    read address
//   bank_read_req_burst_len           in  8     beats - 1 (not used, see EXCEPTIONS)
//   bank_read_req_size                in  3     bytes of an NC read as a power of two
//   bank_read_req_sub_id              in  2     MSHR entry / NC queue place
//   bank_read_req_non_cacheable       in  1     NC read
//   bank_read_req_unique              in  1     the read wants the line unique
//   bank_read_data_valid              out 1     a read beat this cycle
//   bank_read_data_sub_id (2), _non_cacheable, bank_read_data (128), _last, _error, _shared, _dirty   out  the beat
//                                                                                    and its route (_dirty: install M)
//   bank_write_req_valid / _ready / _addr (64) / _burst_len (8) / _size (3) / _sub_id (2) / _non_cacheable /
//                          _data (512) / _strobe (16)                                in/out  the write request
//   bank_write_rsp_valid / _sub_id (2) / _non_cacheable / _error                      out  the write answer
//   bank_refill_handover_busy         out 1     a line is being handed to the bank (hold its snoops)
//   l2_error_pulse                    out 1     an answer of this port came with l1d_rsp_err = 1 (registered)
//   l1_dcache_req_valid               out 1     a request packet is offered on L2 bank port b (registered)
//   s0_dcache_req_ready               in  1     L2 bank b takes it
//   l1_dcache_req                     out 588   the document request packet (registered)
//   l1_dcache_req_nc                  out 1     side pin: the request is non-cacheable (registered)
//   l1_dcache_req_mask                out 64    side pin: byte mask of the request (registered)
//   l1d_rsp_valid                     in  1     a response packet is offered by L2 bank b
//   l1d_rsp_ready                     out 1     this block takes it (from the answer register only)
//   l1d_rsp_data                      in  522   the document response packet
//   l1d_rsp_err                       in  1     side pin: the response is an error
//
// WORKED EXAMPLE
//   Bank 2 (copy g_l2_port[2]), MSHR entry 1, misses on line 0x...1080 for a store. Cycle t: bank_read_req_valid = 1,
//   unique = 1, no write waits; tid 0 of port 2 is free, so l1_dcache_req = {addr 0x00..1080, RW 0, MID 01, TRID 0,
//   data 0, IS 0, PD 0, RU 1} (ReadUnique), nc 0, mask all ones, go into the request register and route[0] = {read,
//   line, sub 1, beat 0}. L2 bank 2 answers TRID 0 on port 2 with the line, IS 0, PD 0 (UC) at cycle u. Cycles
//   u+1 .. u+4: bank_read_data_valid = 1 with beats 0..3, last on beat 3, sub id 1, shared 0, dirty 0;
//   bank_refill_handover_busy = 1. Bank 0 may at the same time use tid 0 of ITS port: the pools are separate.
//   A write-back of slot 3 is {addr, RW 1, MID 01, TRID n, line, IS 0, PD 1, RU 0}, nc 0, mask all ones; its ack
//   (data 0, IS 0, PD 0) gives bank_write_rsp_valid = 1, sub id 3.
//
// WAIT BOUNDS (DESIGN_RULES S-1)
//   a read waits at most 1 write grant and a write 1 read grant (turns); a request without a free tid waits until an
//   answer comes back (at the defaults one bank has at most MSHR_ENTRIES + VC_SLOTS + MSHR_NC_ENTRIES = 18 requests
//   out, fewer than the 64 tids of its port, so this wait does not happen at the defaults); the request register
//   waits for s0_dcache_req_ready (the L2 bank's bound). l1d_rsp_ready depends ONLY on the answer register
//   (rsp_ready = ~answer_valid_q | answer_last), never on the cache's outstanding requests or the request channel:
//   it is 0 for at most AXI_BEATS - 1 = 3 cycles after a line answer is taken and never after a write ack or NC answer.
//
// ASSUMPTIONS (V-9.2; no watch-dog in this folder: no debug code)
//   - The bank holds its read / write request until it sees *_ready.
//   - L2 bank b answers every request of port b exactly once, on port b, with the request's TRID, and keeps the snoop
//     rule (README section 6) per line.
//   - At most 2**L2_ID_WIDTH requests of this port are out at once; with no free tid a request waits (no loss).
//   - PA[AXI_ADDR_WIDTH-1:L2_ADDR_WIDTH] of every request is 0: the packet address field is the low L2_ADDR_WIDTH
//     bits zero-extended to L2_PACKET_ADDR_WIDTH = 64 bits.
//   - L2_PACKET_ADDR_WIDTH > L2_ADDR_WIDTH (a zero replication count is not Verilog-2005).
//   - The response MID field is not checked. IS = 1 with PD = 1 is not sent (if it comes it installs S).
//   - The bank always takes a beat (the old RREADY = 1).
//
// EXCEPTIONS (written reason, CODING_RULES V-5.23)
//   bank_read_req_burst_len, bank_write_req_burst_len and bank_write_req_size are not used for the packet (a line is
//   always AXI_BEATS beats, an NC write is described by its strobes). They are kept so the bank side is the same as
//   cache_v2_bank_pipe's and the bank connects unchanged. BANK_ID only names the copy (see PARAMETERS).
//
// TIMING (GR-1) [Estimate, not timed; ~17-21 ps per level]: request: bank request flops -> pick_write (1 AOI level)
//   -> 2:1 candidate mux with the select buffered to 645 loads (about 3-4 levels) -> request register: about 5-6
//   levels with the NC mask decode (about 4 levels from the bank's address flops) in parallel; was round robin (2-3)
//   + AND-OR4 + turn AND-OR3 (about 7-8 levels). Free tid / take / route write: unchanged (L2-9). Response: unchanged
//   (route table one-hot read, about 7 levels). Answer steering: one AND fewer (no bank compare).
//   Off every promised-cycle path (rule GR-1 applies to the hit path).
// ============================================================================

`ifndef L1D_L2_PORT_V
`define L1D_L2_PORT_V

`default_nettype none
`include "l1d_defines.vh"

module l1d_l2_port #(
    `L1D_PARAMS,                           // the cache parameters (l1d_defines.vh), defaults: 4 banks, 64 B lines, 128-bit beats
    parameter L2_ADDR_WIDTH        = 56,   // default 56: address bits used (Rev K PA), zero-extended
    parameter L2_PACKET_ADDR_WIDTH = 64,   // default 64: address field of the request packet (document)
    parameter L2_MASTER_ID_WIDTH   = 2,    // default 2:  MID field bits (document)
    parameter L2_ID_WIDTH          = 6,    // default 6:  TRID field bits (document, 64 tids per L2 bank port)
    parameter L2_MASTER_ID         = 1,    // default 1 (2'b01): MID of the L1D in every request (document), all ports
    parameter BANK_ID              = 0     // default 0: cache bank / L2 bank port served by this copy (names it only)
) (
    clk, rst,
    bank_read_req_valid, bank_read_req_ready, bank_read_req_addr, bank_read_req_burst_len, bank_read_req_size,
    bank_read_req_sub_id, bank_read_req_non_cacheable, bank_read_req_unique,
    bank_read_data_valid, bank_read_data_sub_id, bank_read_data_non_cacheable, bank_read_data, bank_read_data_last,
    bank_read_data_error, bank_read_data_shared, bank_read_data_dirty,
    bank_write_req_valid, bank_write_req_ready, bank_write_req_addr, bank_write_req_burst_len, bank_write_req_size,
    bank_write_req_sub_id, bank_write_req_non_cacheable, bank_write_req_data, bank_write_req_strobe,
    bank_write_rsp_valid, bank_write_rsp_sub_id, bank_write_rsp_non_cacheable, bank_write_rsp_error,
    bank_refill_handover_busy,
    l2_error_pulse,
    l1_dcache_req_valid, s0_dcache_req_ready, l1_dcache_req, l1_dcache_req_nc, l1_dcache_req_mask,
    l1d_rsp_valid, l1d_rsp_ready, l1d_rsp_data, l1d_rsp_err
);
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"

    // ---------------- sizes and packet field positions ----------------
    localparam MASK_WIDTH      = LINE_BYTES;                                     // 64 bits, one per byte of the line
    localparam BURST_LEN_WIDTH = 8;                                              // 8 bits: bank burst length field (unused)
    localparam NC_SIZE_WIDTH   = 3;                                              // 3 bits: NC read size code (bytes = 2**code)
    localparam NC_SIZE_CODES   = 1 << NC_SIZE_WIDTH;                             // 8 size codes (0..7)
    // L1 request packet (document), field LSBs low to high; default values in the comments
    localparam L1_REQ_PKT_RU_BIT    = 0;                                         // 0: RU, read unique
    localparam L1_REQ_PKT_PD_BIT    = L1_REQ_PKT_RU_BIT + 1;                     // 1: PD, line is dirty
    localparam L1_REQ_PKT_IS_BIT    = L1_REQ_PKT_PD_BIT + 1;                     // 2: IS, always 0 in a request
    localparam L1_REQ_PKT_DATA_LSB  = L1_REQ_PKT_IS_BIT + 1;                     // 3: data, LINE_WIDTH = 512 bits
    localparam L1_REQ_PKT_TRID_LSB  = L1_REQ_PKT_DATA_LSB + LINE_WIDTH;          // 515: TRID, 6 bits
    localparam L1_REQ_PKT_MID_LSB   = L1_REQ_PKT_TRID_LSB + L2_ID_WIDTH;         // 521: MID, 2 bits
    localparam L1_REQ_PKT_RW_BIT    = L1_REQ_PKT_MID_LSB + L2_MASTER_ID_WIDTH;   // 523: RW, 1 = write
    localparam L1_REQ_PKT_ADDR_LSB  = L1_REQ_PKT_RW_BIT + 1;                     // 524: address, 64 bits
    localparam L1_REQ_PKT_WIDTH     = L1_REQ_PKT_ADDR_LSB + L2_PACKET_ADDR_WIDTH;   // 588 bits in all
    localparam REQ_ADDR_PAD_WIDTH   = L2_PACKET_ADDR_WIDTH - L2_ADDR_WIDTH;      // 8: zero bits PA[63:56]
    // L1 response packet (document), field LSBs low to high
    localparam L1_RSP_PKT_PD_BIT    = 0;                                         // 0: PD, granted dirty (UD)
    localparam L1_RSP_PKT_IS_BIT    = L1_RSP_PKT_PD_BIT + 1;                     // 1: IS, granted shared (SC)
    localparam L1_RSP_PKT_DATA_LSB  = L1_RSP_PKT_IS_BIT + 1;                     // 2: data, 512 bits
    localparam L1_RSP_PKT_TRID_LSB  = L1_RSP_PKT_DATA_LSB + LINE_WIDTH;          // 514: TRID, 6 bits
    localparam L1_RSP_PKT_MID_LSB   = L1_RSP_PKT_TRID_LSB + L2_ID_WIDTH;         // 520: MID, 2 bits (unused)
    localparam L1_RSP_PKT_WIDTH     = L1_RSP_PKT_MID_LSB + L2_MASTER_ID_WIDTH;   // 522 bits in all
    localparam NUM_L2_IDS           = 1 << L2_ID_WIDTH;                          // 64 tids of this port
    localparam [BEAT_IDX_WIDTH-1:0] LAST_BEAT = {BEAT_IDX_WIDTH{1'b1}};          // 3: last beat of a line (AXI_BEATS = 4, a power of two), 2 bits
    localparam [L2_MASTER_ID_WIDTH-1:0] MASTER_ID_VALUE = L2_MASTER_ID;          // master id, 2 bits
    // route of a request, written at its tid: {is_write, is_nc, sub id, beat} (four ports: no bank field any more)
    localparam ROUTE_WIDTH          = 2 + AXI_SUB_ID_WIDTH + BEAT_IDX_WIDTH;     // 2+2+2 = 6 bits
    localparam ROUTE_WRITE_BIT      = ROUTE_WIDTH - 1;                           // 5: route bit "write"
    localparam ROUTE_NC_BIT         = ROUTE_WIDTH - 2;                           // 4: route bit "NC"
    // TIMING OPT L2-1: fields of one candidate request (low to high)
    localparam CANDIDATE_ADDR_LSB   = 0;                                         // 0: address, AXI_ADDR_WIDTH = 64 bits
    localparam CANDIDATE_SUB_ID_LSB = CANDIDATE_ADDR_LSB + AXI_ADDR_WIDTH;       // 64: sub id, AXI_SUB_ID_WIDTH = 2 bits
    localparam CANDIDATE_NC_BIT     = CANDIDATE_SUB_ID_LSB + AXI_SUB_ID_WIDTH;   // 66: nc bit
    localparam CANDIDATE_UNIQUE_BIT = CANDIDATE_NC_BIT + 1;                      // 67: packet bit RU
    localparam CANDIDATE_DIRTY_BIT  = CANDIDATE_UNIQUE_BIT + 1;                  // 68: packet bit PD (line write, not NC)
    localparam CANDIDATE_MASK_LSB   = CANDIDATE_DIRTY_BIT + 1;                   // 69: packet mask, MASK_WIDTH = 64 bits
    localparam CANDIDATE_DATA_LSB   = CANDIDATE_MASK_LSB + MASK_WIDTH;           // 133: packet data, LINE_WIDTH = 512 bits
    localparam CANDIDATE_WIDTH      = CANDIDATE_DATA_LSB + LINE_WIDTH;           // 645 bits per candidate
    // TIMING OPT L2-3: radix-4 levels for the lowest-free one-hot (quad = 4 tids, block = 4 quads)
    localparam L2_ID_DIGIT_WIDTH    = L2_ID_WIDTH / 3;                           // 2 bits: one radix level of the tid number
    localparam L2_ID_QUAD_SIZE      = 1 << L2_ID_DIGIT_WIDTH;                    // 4 tids per quad
    localparam L2_ID_QUADS          = NUM_L2_IDS / L2_ID_QUAD_SIZE;              // 16 quads
    localparam L2_ID_BLOCK_SIZE     = L2_ID_QUAD_SIZE * L2_ID_QUAD_SIZE;         // 16 tids per block
    localparam L2_ID_BLOCKS         = NUM_L2_IDS / L2_ID_BLOCK_SIZE;             // 4 blocks
    // TIMING OPT L2-5: the three digits of the tid number (place in the quad, quad in the block, block), low to high
    localparam L2_ID_QUAD_DIGIT_LSB  = L2_ID_DIGIT_WIDTH;                        // 2: tid bits [3:2] = quad in the block
    localparam L2_ID_BLOCK_DIGIT_LSB = 2 * L2_ID_DIGIT_WIDTH;                    // 4: tid bits [5:4] = block

    // ---------------- ports ----------------
    input  wire                          clk;                           // clock: all registers change on its rising edge
    input  wire                          rst;                           // synchronous reset, active high
    // bank: read request
    input  wire                          bank_read_req_valid;           // the bank offers a read
    output wire                          bank_read_req_ready;           // its read was taken this cycle (comb.)
    input  wire [AXI_ADDR_WIDTH-1:0]     bank_read_req_addr;            // AXI_ADDR_WIDTH = 64 bits: read address
    input  wire [BURST_LEN_WIDTH-1:0]    bank_read_req_burst_len;       // BURST_LEN_WIDTH = 8 bits: beats - 1 (unused)
    input  wire [NC_SIZE_WIDTH-1:0]      bank_read_req_size;            // NC_SIZE_WIDTH = 3 bits: NC read size (2**code bytes)
    input  wire [AXI_SUB_ID_WIDTH-1:0]   bank_read_req_sub_id;          // AXI_SUB_ID_WIDTH = 2 bits: MSHR entry / NC place
    input  wire                          bank_read_req_non_cacheable;   // NC read
    input  wire                          bank_read_req_unique;          // read the line unique (packet bit RU)
    // bank: read data
    output wire                          bank_read_data_valid;          // a beat for the bank this cycle (registered)
    output wire [AXI_SUB_ID_WIDTH-1:0]   bank_read_data_sub_id;         // 2 bits: MSHR entry / NC place
    output wire                          bank_read_data_non_cacheable;  // the beat answers an NC read
    output wire [AXI_DATA_WIDTH-1:0]     bank_read_data;                // AXI_DATA_WIDTH = 128 bits: the beat
    output wire                          bank_read_data_last;           // last beat of the answer
    output wire                          bank_read_data_error;          // the answer came with an error
    output wire                          bank_read_data_shared;         // another cache keeps the line (install S), registered
    output wire                          bank_read_data_dirty;          // granted UD, install M (PD = 1, IS = 0), registered
    // bank: write request
    input  wire                          bank_write_req_valid;          // the bank offers a write
    output wire                          bank_write_req_ready;          // its write was taken this cycle (comb.)
    input  wire [AXI_ADDR_WIDTH-1:0]     bank_write_req_addr;           // 64 bits: write address
    input  wire [BURST_LEN_WIDTH-1:0]    bank_write_req_burst_len;      // 8 bits: not used
    input  wire [NC_SIZE_WIDTH-1:0]      bank_write_req_size;           // 3 bits: not used
    input  wire [AXI_SUB_ID_WIDTH-1:0]   bank_write_req_sub_id;         // 2 bits: victim slot / NC place
    input  wire                          bank_write_req_non_cacheable;  // NC write
    input  wire [LINE_WIDTH-1:0]         bank_write_req_data;           // LINE_WIDTH = 512 bits: the line (NC: beat in the low bits)
    input  wire [AXI_STROBE_WIDTH-1:0]   bank_write_req_strobe;         // AXI_STROBE_WIDTH = 16 bits: NC write byte strobes
    // bank: write answer
    output wire                          bank_write_rsp_valid;          // a write answer for the bank (registered)
    output wire [AXI_SUB_ID_WIDTH-1:0]   bank_write_rsp_sub_id;         // 2 bits: victim slot / NC place
    output wire                          bank_write_rsp_non_cacheable;  // the answer is for an NC write
    output wire                          bank_write_rsp_error;          // the answer came with an error
    // bank: snoop hold while a line is handed over (see header)
    output wire                          bank_refill_handover_busy;     // a line is being handed to the bank (registered)
    // status
    output wire                          l2_error_pulse;                // one cycle: an answer came with l1d_rsp_err = 1
    // L1 request channel to L2 bank port BANK_ID (document names); all outputs registered, stable while valid
    output wire                          l1_dcache_req_valid;           // active high: a request packet is offered
    input  wire                          s0_dcache_req_ready;           // active high: the L2 bank takes it this cycle
    output wire [L1_REQ_PKT_WIDTH-1:0]   l1_dcache_req;                 // L1_REQ_PKT_WIDTH = 588 bits: request packet
    output wire                          l1_dcache_req_nc;              // side pin: 1 = non-cacheable request
    output wire [MASK_WIDTH-1:0]         l1_dcache_req_mask;            // side pin: MASK_WIDTH = 64 bits, byte mask
    // L1 response channel from L2 bank port BANK_ID (document names)
    input  wire                          l1d_rsp_valid;                 // active high: a response packet is offered
    output wire                          l1d_rsp_ready;                 // active high: this block takes it (comb., flops only)
    input  wire [L1_RSP_PKT_WIDTH-1:0]   l1d_rsp_data;                  // L1_RSP_PKT_WIDTH = 522 bits: response packet
    input  wire                          l1d_rsp_err;                   // side pin: 1 = the response is an error

    // ======================================================================
    // Declarations
    // ======================================================================
    // read / write choice of this bank
    wire                          any_req;                  // the bank offers a read or a write
    wire                          pick_write;               // this cycle's request is the write
    wire                          req_take;                 // a request is taken into the request register this cycle
    reg                           last_was_write_q;         // the last request taken was a write (reads and writes take turns)
    wire                          take_if_requested;        // request register empty and a tid free (flops only)
    wire                          take_if_l2_id_free;       // request register empty and a request waits (= req_take when a tid is free)
    wire                          read_turn;                // the read wins the read / write turn
    wire                          write_turn;               // the write wins the read / write turn
    // transaction ids of this port
    reg  [NUM_L2_IDS-1:0]         l2_id_busy_q;             // NUM_L2_IDS = 64 bits: tid in use
    wire [NUM_L2_IDS-1:0]         l2_id_free;               // 64 bits: tid free
    // candidate requests and the fields of the chosen one
    wire [MASK_WIDTH-1:0]         read_nc_mask;             // MASK_WIDTH = 64 bits: NC read mask (own offset and size)
    wire [MASK_WIDTH-1:0]         write_nc_mask;            // 64 bits: NC write strobes at their beat
    wire [LINE_WIDTH-1:0]         write_nc_line;            // 512 bits: NC write beat at its place in the line
    wire [OFFSET_WIDTH-1:0]       read_offset;              // OFFSET_WIDTH = 6 bits: byte offset of the read
    wire [BEAT_IDX_WIDTH-1:0]     write_beat;               // BEAT_IDX_WIDTH = 2 bits: beat of the write address
    wire [CANDIDATE_WIDTH-1:0]    read_candidate;           // CANDIDATE_WIDTH = 645 bits: fields of the read
    wire [CANDIDATE_WIDTH-1:0]    write_candidate;          // 645 bits: fields of the write
    wire [CANDIDATE_WIDTH-1:0]    sel_candidate;            // 645 bits: fields of the chosen request
    wire [AXI_ADDR_WIDTH-1:0]     sel_addr;                 // 64 bits
    wire                          sel_nc;                   // non-cacheable
    wire                          sel_unique;               // line read wanted unique (packet RU)
    wire                          sel_dirty;                // line write-back, not NC (packet PD)
    wire [AXI_SUB_ID_WIDTH-1:0]   sel_sub_id;               // 2 bits: MSHR entry / victim slot / NC place
    wire [BEAT_IDX_WIDTH-1:0]     sel_beat;                 // 2 bits: beat of the address
    wire [MASK_WIDTH-1:0]         sel_mask;                 // 64 bits: packet mask
    wire [LINE_WIDTH-1:0]         sel_data;                 // 512 bits: packet data
    wire [L1_REQ_PKT_WIDTH-1:0]   sel_packet;               // L1_REQ_PKT_WIDTH = 588 bits: document request packet
    wire [L2_PACKET_ADDR_WIDTH-1:0] sel_packet_addr;        // 64 bits: sel_addr[55:0] zero-extended (PA[63:56] = 0)
    wire [ROUTE_WIDTH-1:0]        sel_route;                // ROUTE_WIDTH = 6 bits: route of the new request
    // request register
    reg                           req_valid_q;              // the request register holds a packet
    reg  [L1_REQ_PKT_WIDTH-1:0]   req_packet_q;             // 588 bits: the document packet
    reg                           req_nc_q;                 // side register: nc of the held request
    reg  [MASK_WIDTH-1:0]         req_mask_q;               // side register: 64 bits, mask of the held request
    // route table: written at the request, read at the answer
    reg  [ROUTE_WIDTH-1:0]        route_table [0:NUM_L2_IDS-1]; // 64 x 6 bits
    wire [L2_ID_WIDTH-1:0]        rsp_l2_id;                // 6 bits: tid of the answer
    wire [ROUTE_WIDTH-1:0]        rsp_route;                // 6 bits: its route
    wire                          rsp_take;                 // an answer is taken this cycle
    // answer register (hands the answer to the bank)
    reg                           answer_valid_q;           // an answer is being given to the bank
    reg                           answer_is_write_q;        // 1 = write answer (one cycle)
    reg                           answer_nc_q;              // NC answer
    reg                           answer_shared_q;          // line read: another cache keeps the line (IS = 1)
    reg                           answer_dirty_q;           // line read granted UD (PD = 1, IS = 0): install M
    wire                          rsp_granted_dirty;        // pins only, PD = 1 and IS = 0 (IS wins over PD)
    reg  [AXI_SUB_ID_WIDTH-1:0]   answer_sub_id_q;          // 2 bits
    reg                           answer_err_q;             // error flag
    reg  [LINE_WIDTH-1:0]         answer_line_q;            // 512 bits: answer data
    reg  [BEAT_IDX_WIDTH-1:0]     answer_beat_q;            // 2 bits: beat given now
    reg  [BEAT_IDX_WIDTH-1:0]     answer_end_beat_q;        // 2 bits: last beat
    wire                          answer_last;              // this cycle ends the answer
    wire                          rsp_ready;                // internal copy of l1d_rsp_ready
    reg                           error_pulse_q;            // error pulse register
    // TIMING OPT L2-2: one-hot route read
    wire [NUM_L2_IDS-1:0]         rsp_l2_id_onehot;         // 64 bits: decode of the answer tid
    wire [ROUTE_WIDTH*NUM_L2_IDS-1:0] route_columns;        // ROUTE_WIDTH*NUM_L2_IDS = 384 bits: route table bit-major
    wire [BEAT_IDX_WIDTH*NUM_L2_IDS-1:0] route_start_columns; // BEAT_IDX_WIDTH*NUM_L2_IDS = 128 bits: first beat per entry, bit-major
    wire [BEAT_IDX_WIDTH*NUM_L2_IDS-1:0] route_end_columns;   // 128 bits: last beat per entry, bit-major
    wire [NUM_L2_IDS-1:0]         route_line_read_column;   // 64 bits: entry is a line read (not a write, not NC)
    wire [BEAT_IDX_WIDTH-1:0]     rsp_start_beat;           // 2 bits: first beat of the answer (NC: its own beat)
    wire [BEAT_IDX_WIDTH-1:0]     rsp_end_beat;             // 2 bits: last beat of the answer
    wire                          rsp_line_read;            // the answer is for a line read (may install shared)
    // TIMING OPT L2-3 / L2-9: radix-4 free-tid levels; the quad flags are the register l2_id_quad_free_q (level 0)
    wire [L2_ID_QUADS-1:0]        l2_id_quads_below_free;   // L2_ID_QUADS = 16 bits: a lower quad of the same block has a free tid (level 1)
    wire [L2_ID_BLOCKS-1:0]       l2_id_block_free;         // L2_ID_BLOCKS = 4 bits: the block has a free tid (level 1)
    wire [L2_ID_BLOCKS-1:0]       l2_id_blocks_below_free;  // 4 bits: a lower block has a free tid (level 2)
    wire [NUM_L2_IDS-1:0]         l2_id_bits_below_free;    // 64 bits: a lower tid of the same quad is free (level 1 from l2_id_busy_q)
    wire [NUM_L2_IDS-1:0]         l2_id_take_onehot;        // 64 bits: the tid taken this cycle, one-hot (route write, busy set)
    reg  [L2_ID_QUADS-1:0]        l2_id_quad_free_q;        // 16 bits: the quad has a free tid (register, reset all ones)
    wire [L2_ID_QUADS-1:0]        l2_id_quad_take;          // 16 bits: take_if_l2_id_free and this is the lowest quad with a free tid
    wire [L2_ID_QUADS-1:0]        l2_id_quad_two_free;      // 16 bits: two or more tids of the quad are free
    wire [L2_ID_QUADS-1:0]        l2_id_quad_clear;         // 16 bits: the answer taken this cycle frees a tid of this quad
    wire [L2_ID_QUADS-1:0]        l2_id_quad_free_next;     // 16 bits: next value of l2_id_quad_free_q
    // TIMING OPT L2-5: tid number from the radix-4 flags
    wire [NUM_L2_IDS-1:0]         l2_id_in_quad_first;      // 64 bits: free and no lower free tid in its quad
    wire [L2_ID_QUADS*L2_ID_DIGIT_WIDTH-1:0]  l2_id_quad_place;   // L2_ID_QUADS*L2_ID_DIGIT_WIDTH = 32 bits: place of the quad's first free tid
    wire [L2_ID_QUADS-1:0]        l2_id_quad_first_in_block; // 16 bits: lowest quad with a free tid in its block
    wire [L2_ID_BLOCKS*L2_ID_DIGIT_WIDTH-1:0] l2_id_block_place;  // L2_ID_BLOCKS*L2_ID_DIGIT_WIDTH = 8 bits: place of the block's first free tid
    wire [L2_ID_BLOCKS*L2_ID_DIGIT_WIDTH-1:0] l2_id_block_quad;   // 8 bits: quad (in the block) of the block's first free tid
    wire [L2_ID_BLOCKS-1:0]       l2_id_block_first;        // 4 bits: lowest block with a free tid, one-hot (zero when none)
    wire [L2_ID_WIDTH-1:0]        l2_id_new;                // L2_ID_WIDTH = 6 bits: number of the lowest free tid
    integer                       route_entry_idx;          // loop index over the tids (route table write)
    genvar                        mask_idx;                 // mask bit / byte of the line
    genvar                        size_idx;                 // NC read size code
    genvar                        beat_idx;                 // beat of the line
    genvar                        l2_id_idx;                // tid
    genvar                        place_idx;                // place of a tid in its quad / of a quad in its block
    genvar                        route_bit_idx;            // bit of a route
    genvar                        beat_bit_idx;             // bit of a beat number
    genvar                        quad_idx;                 // tid quad
    genvar                        block_idx;                // tid block
    genvar                        digit_bit_idx;            // bit of one tid digit

    // ======================================================================
    // Request: read / write turn, free tid
    // ======================================================================
    assign l2_id_free = ~l2_id_busy_q;

    // TIMING OPT L2-3 / L2-5 / L2-9: lowest free tid as a one-hot from three radix-4 any-free levels (quad of 4 tids,
    // block of 4 quads, all 4 blocks): tid i is the lowest free tid when it is free and no tid is free lower in its
    // quad, in a lower quad of its block or in a lower block. The quad level is the register l2_id_quad_free_q, so the
    // quad search (lower quads, block, lower blocks, l2_id_quad_take) is 3 levels from flops, and the in-quad search
    // (2 levels from l2_id_busy_q) runs beside it.
    generate
        // level 0 (quad flag register) and level 1 (lower quads of the same block)
        for (quad_idx = 0; quad_idx < L2_ID_QUADS; quad_idx = quad_idx + 1) begin : g_l2_id_quad
            if ((quad_idx % L2_ID_QUAD_SIZE) == 0) begin : g_block_first
                assign l2_id_quads_below_free[quad_idx] = 1'b0;                              // first quad of its block
            end else begin : g_block_rest
                assign l2_id_quads_below_free[quad_idx] =                                    // a lower quad of the same block has a free tid
                    |l2_id_quad_free_q[quad_idx - (quad_idx % L2_ID_QUAD_SIZE) +: (quad_idx % L2_ID_QUAD_SIZE)];
            end
            // L2-5: lowest quad with a free tid inside its block (one AND-NOT of two flags)
            assign l2_id_quad_first_in_block[quad_idx] = l2_id_quad_free_q[quad_idx] & ~l2_id_quads_below_free[quad_idx];
            // L2-9: a take goes to this quad: request waiting, register empty, lowest quad with a free tid (level 3;
            // zero for every quad when no tid is free)
            assign l2_id_quad_take[quad_idx] = take_if_l2_id_free & l2_id_quad_first_in_block[quad_idx]
                                             & ~l2_id_blocks_below_free[quad_idx / L2_ID_QUAD_SIZE];
            // L2-9: two or more free tids in the quad = some free tid has a lower free tid in the same quad
            assign l2_id_quad_two_free[quad_idx] = |(l2_id_free[quad_idx*L2_ID_QUAD_SIZE +: L2_ID_QUAD_SIZE]          // L2_ID_QUAD_SIZE = 4 tids
                                                 & l2_id_bits_below_free[quad_idx*L2_ID_QUAD_SIZE +: L2_ID_QUAD_SIZE]);
            // L2-9: the answer taken this cycle frees a tid of this quad (quad number = rsp_l2_id bits above the place digit)
            assign l2_id_quad_clear[quad_idx] = rsp_take & (rsp_l2_id[L2_ID_WIDTH-1:L2_ID_DIGIT_WIDTH] == quad_idx);   // 4-bit quad number
            // L2-9: next flag = OR of the next free bits, free'[k] = (free[k] & ~set[k]) | clear[k]
            assign l2_id_quad_free_next[quad_idx] = l2_id_quad_clear[quad_idx]                  // late: rsp_take (last gate)
                                                  | l2_id_quad_two_free[quad_idx]                // early: l2_id_busy_q only
                                                  | (l2_id_quad_free_q[quad_idx] & ~l2_id_quad_take[quad_idx]);   // late: take
        end
        // level 1 (block) and level 2 (lower blocks)
        for (block_idx = 0; block_idx < L2_ID_BLOCKS; block_idx = block_idx + 1) begin : g_l2_id_block
            assign l2_id_block_free[block_idx] = |l2_id_quad_free_q[block_idx*L2_ID_QUAD_SIZE +: L2_ID_QUAD_SIZE];   // 4 quad flags = 16 tids
            if (block_idx == 0) begin : g_lowest_block
                assign l2_id_blocks_below_free[block_idx] = 1'b0;                            // no block below block 0
            end else begin : g_upper_block
                assign l2_id_blocks_below_free[block_idx] = |l2_id_block_free[block_idx-1:0];  // a lower block has a free tid
            end
            // L2-5: lowest block with a free tid, one-hot (zero when no tid is free)
            assign l2_id_block_first[block_idx] = l2_id_block_free[block_idx] & ~l2_id_blocks_below_free[block_idx];
        end
        // per tid: lower-in-quad flag (level 1), first free of its quad (level 2), take one-hot (level 4)
        for (l2_id_idx = 0; l2_id_idx < NUM_L2_IDS; l2_id_idx = l2_id_idx + 1) begin : g_l2_id_onehot
            if ((l2_id_idx % L2_ID_QUAD_SIZE) == 0) begin : g_quad_first
                assign l2_id_bits_below_free[l2_id_idx] = 1'b0;                              // first tid of its quad
            end else begin : g_quad_rest
                assign l2_id_bits_below_free[l2_id_idx] =                                    // a lower tid of the same quad is free
                    |l2_id_free[l2_id_idx - (l2_id_idx % L2_ID_QUAD_SIZE) +: (l2_id_idx % L2_ID_QUAD_SIZE)];
            end
            assign l2_id_in_quad_first[l2_id_idx] = l2_id_free[l2_id_idx] & ~l2_id_bits_below_free[l2_id_idx];   // L2-5: first free of its quad
            // L2-9: the take quad (from the flag flops) AND the first free tid of that quad (from its 4 busy flops)
            assign l2_id_take_onehot[l2_id_idx] = l2_id_quad_take[l2_id_idx / L2_ID_QUAD_SIZE] & l2_id_in_quad_first[l2_id_idx];
        end
        // TIMING OPT L2-5: tid number = {block, quad in the block, place in the quad}, three digits of 2 bits.
        // Place of the first free tid of every quad (from the in-quad one-hot, level 2):
        for (quad_idx = 0; quad_idx < L2_ID_QUADS; quad_idx = quad_idx + 1) begin : g_quad_place
            for (digit_bit_idx = 0; digit_bit_idx < L2_ID_DIGIT_WIDTH; digit_bit_idx = digit_bit_idx + 1) begin : g_quad_place_bit
                wire [L2_ID_QUAD_SIZE-1:0] place_terms;          // L2_ID_QUAD_SIZE = 4 bits: in-quad one-hot bits with this place bit set
                for (place_idx = 0; place_idx < L2_ID_QUAD_SIZE; place_idx = place_idx + 1) begin : g_quad_place_term
                    if (((place_idx >> digit_bit_idx) & 1) != 0) begin : g_place_set         // bit digit_bit_idx of the place number, 1-bit test
                        assign place_terms[place_idx] = l2_id_in_quad_first[quad_idx*L2_ID_QUAD_SIZE + place_idx];   // place has the bit
                    end else begin : g_place_clear
                        assign place_terms[place_idx] = 1'b0;                                                    // place lacks the bit
                    end
                end
                assign l2_id_quad_place[quad_idx*L2_ID_DIGIT_WIDTH + digit_bit_idx] = |place_terms;   // OR of the matching places
            end
        end
        // per block: place and quad number of the block's first free tid (AND-OR with the in-block quad one-hot)
        for (block_idx = 0; block_idx < L2_ID_BLOCKS; block_idx = block_idx + 1) begin : g_block_digits
            for (digit_bit_idx = 0; digit_bit_idx < L2_ID_DIGIT_WIDTH; digit_bit_idx = digit_bit_idx + 1) begin : g_block_digit_bit
                wire [L2_ID_QUAD_SIZE-1:0] place_terms;          // 4 bits: first quad of the block AND its place bit
                wire [L2_ID_QUAD_SIZE-1:0] quad_terms;           // 4 bits: first quad of the block, if its number has the bit
                for (place_idx = 0; place_idx < L2_ID_QUAD_SIZE; place_idx = place_idx + 1) begin : g_block_digit_term
                    assign place_terms[place_idx] = l2_id_quad_first_in_block[block_idx*L2_ID_QUAD_SIZE + place_idx]
                                                  & l2_id_quad_place[(block_idx*L2_ID_QUAD_SIZE + place_idx)*L2_ID_DIGIT_WIDTH + digit_bit_idx];
                    if (((place_idx >> digit_bit_idx) & 1) != 0) begin : g_quad_set          // bit digit_bit_idx of the quad number, 1-bit test
                        assign quad_terms[place_idx] = l2_id_quad_first_in_block[block_idx*L2_ID_QUAD_SIZE + place_idx];   // number has the bit
                    end else begin : g_quad_clear
                        assign quad_terms[place_idx] = 1'b0;                                                         // number lacks the bit
                    end
                end
                assign l2_id_block_place[block_idx*L2_ID_DIGIT_WIDTH + digit_bit_idx] = |place_terms;   // place digit of the block
                assign l2_id_block_quad[block_idx*L2_ID_DIGIT_WIDTH + digit_bit_idx]  = |quad_terms;    // quad digit of the block
            end
        end
        // the three digits: AND-OR of the block one-hot with the per-block digits; zero when no tid is free
        for (digit_bit_idx = 0; digit_bit_idx < L2_ID_DIGIT_WIDTH; digit_bit_idx = digit_bit_idx + 1) begin : g_l2_id_digit
            wire [L2_ID_BLOCKS-1:0] place_terms;                 // L2_ID_BLOCKS = 4 bits: first block AND its place digit bit
            wire [L2_ID_BLOCKS-1:0] quad_terms;                  // 4 bits: first block AND its quad digit bit
            wire [L2_ID_BLOCKS-1:0] block_terms;                 // 4 bits: first block, if its number has the bit
            for (block_idx = 0; block_idx < L2_ID_BLOCKS; block_idx = block_idx + 1) begin : g_l2_id_digit_term
                assign place_terms[block_idx] = l2_id_block_first[block_idx] & l2_id_block_place[block_idx*L2_ID_DIGIT_WIDTH + digit_bit_idx];
                assign quad_terms[block_idx]  = l2_id_block_first[block_idx] & l2_id_block_quad[block_idx*L2_ID_DIGIT_WIDTH + digit_bit_idx];
                if (((block_idx >> digit_bit_idx) & 1) != 0) begin : g_block_set           // bit digit_bit_idx of the block number, 1-bit test
                    assign block_terms[block_idx] = l2_id_block_first[block_idx];          // block number has the bit
                end else begin : g_block_clear
                    assign block_terms[block_idx] = 1'b0;                                // block number lacks the bit
                end
            end
            assign l2_id_new[digit_bit_idx]                         = |place_terms;   // tid bits [1:0]: place in the quad
            assign l2_id_new[L2_ID_QUAD_DIGIT_LSB + digit_bit_idx]  = |quad_terms;    // tid bits [3:2]: quad in the block
            assign l2_id_new[L2_ID_BLOCK_DIGIT_LSB + digit_bit_idx] = |block_terms;   // tid bits [5:4]: block
        end
    endgenerate

    // The bank's read and write take turns when both wait; one request per cycle at most, only into an empty request
    // register. (Was: two round robins over the banks, then this turn; with one bank the round robin grant is the
    // bank's own valid, so the turn alone decides.)
    assign any_req    = bank_read_req_valid | bank_write_req_valid;                          // a request waits
    assign pick_write = bank_write_req_valid & (~bank_read_req_valid | ~last_was_write_q);   // the write goes now
    // L2-5: = ~req_valid_q & l2_id_any_free & any_req, with the 2-level any-free from the quad flag flops
    assign req_take   = take_if_requested & any_req;

    assign take_if_requested  = ~req_valid_q & (|l2_id_block_free);          // flops only; |l2_id_block_free = some tid free
    assign take_if_l2_id_free = ~req_valid_q & any_req;                      // no tid term (the take one-hot carries it)
    assign read_turn          = ~bank_write_req_valid | last_was_write_q;    // = ~pick_write when a read waits
    assign write_turn         = ~bank_read_req_valid | ~last_was_write_q;    // = pick_write when a write waits

    assign bank_read_req_ready  = bank_read_req_valid  & take_if_requested & read_turn;    // = req_take & ~pick_write
    assign bank_write_req_ready = bank_write_req_valid & take_if_requested & write_turn;   // = req_take &  pick_write

    always @(posedge clk) begin : read_write_turn_proc
        if (rst) begin
            last_was_write_q <= 1'b0;
        end else if (req_take) begin
            last_was_write_q <= pick_write;
        end
    end // always read_write_turn_proc

    // ======================================================================
    // Request: fields and packet
    // ======================================================================
    // TIMING OPT L2-1: the two candidates are built from the bank's own inputs (no pick in this cone)
    assign read_offset = bank_read_req_addr[OFFSET_WIDTH-1:0];                                  // low address bits
    assign write_beat  = (AXI_BEATS > 1) ? bank_write_req_addr[AXI_BYTE_OFFSET_WIDTH +: BEAT_IDX_WIDTH]
                                         : {BEAT_IDX_WIDTH{1'b0}};                              // beat of the write address
    generate
        // NC read mask, bit i = (i >= offset) and (i < offset + 2**size), without an adder: the second test is
        // offset >= i + 1 - 2**k for each size code k (a compare with a constant, always true when i + 1 <= 2**k)
        for (mask_idx = 0; mask_idx < MASK_WIDTH; mask_idx = mask_idx + 1) begin : g_read_nc_mask
            wire [NC_SIZE_CODES-1:0] ends_after;   // NC_SIZE_CODES = 8 bits: byte i is before the end, per size code
            for (size_idx = 0; size_idx < NC_SIZE_CODES; size_idx = size_idx + 1) begin : g_size_code
                if (mask_idx + 1 <= (1 << size_idx)) begin : g_always_inside
                    assign ends_after[size_idx] = 1'b1;                                   // offset + 2**k > i for every offset
                end else begin : g_compare
                    assign ends_after[size_idx] = (read_offset >= mask_idx + 1 - (1 << size_idx));   // constant compare
                end
            end
            assign read_nc_mask[mask_idx] = (read_offset <= mask_idx) & ends_after[bank_read_req_size];   // from the offset, up to the end
        end
        // NC write: the beat (low AXI_DATA_WIDTH bits) and its strobes go to the address's beat, zero elsewhere
        for (beat_idx = 0; beat_idx < AXI_BEATS; beat_idx = beat_idx + 1) begin : g_write_beat
            assign write_nc_line[beat_idx*AXI_DATA_WIDTH +: AXI_DATA_WIDTH] =                       // AXI_DATA_WIDTH = 128 bits
                (write_beat == beat_idx) ? bank_write_req_data[AXI_DATA_WIDTH-1:0] : {AXI_DATA_WIDTH{1'b0}};
            assign write_nc_mask[beat_idx*AXI_STROBE_WIDTH +: AXI_STROBE_WIDTH] =                   // AXI_STROBE_WIDTH = 16 bits
                (write_beat == beat_idx) ? bank_write_req_strobe : {AXI_STROBE_WIDTH{1'b0}};
        end
    endgenerate

    // read candidate: line read mask all ones and data 0; RU only for a line read; PD 0
    assign read_candidate[CANDIDATE_ADDR_LSB +: AXI_ADDR_WIDTH]     = bank_read_req_addr;          // 64 bits: address
    assign read_candidate[CANDIDATE_SUB_ID_LSB +: AXI_SUB_ID_WIDTH] = bank_read_req_sub_id;        // 2 bits: sub id
    assign read_candidate[CANDIDATE_NC_BIT]                         = bank_read_req_non_cacheable; // nc
    assign read_candidate[CANDIDATE_UNIQUE_BIT]                     = ~bank_read_req_non_cacheable & bank_read_req_unique;   // RU
    assign read_candidate[CANDIDATE_DIRTY_BIT]                      = 1'b0;                        // PD: a read is never dirty
    assign read_candidate[CANDIDATE_MASK_LSB +: MASK_WIDTH]         =                              // 64 bits: NC bytes or all
        bank_read_req_non_cacheable ? read_nc_mask : {MASK_WIDTH{1'b1}};
    assign read_candidate[CANDIDATE_DATA_LSB +: LINE_WIDTH]         = {LINE_WIDTH{1'b0}};          // 512 bits: a read has no data

    // write candidate: never RU; PD = line write (always a dirty write-back, CHECK 1), NC: placed beat and strobes
    assign write_candidate[CANDIDATE_ADDR_LSB +: AXI_ADDR_WIDTH]     = bank_write_req_addr;          // 64 bits: address
    assign write_candidate[CANDIDATE_SUB_ID_LSB +: AXI_SUB_ID_WIDTH] = bank_write_req_sub_id;        // 2 bits: sub id
    assign write_candidate[CANDIDATE_NC_BIT]                         = bank_write_req_non_cacheable; // nc
    assign write_candidate[CANDIDATE_UNIQUE_BIT]                     = 1'b0;                         // a write never sets RU
    assign write_candidate[CANDIDATE_DIRTY_BIT]                      = ~bank_write_req_non_cacheable;   // PD
    assign write_candidate[CANDIDATE_MASK_LSB +: MASK_WIDTH]         =                               // 64 bits: NC strobes or all
        bank_write_req_non_cacheable ? write_nc_mask : {MASK_WIDTH{1'b1}};
    assign write_candidate[CANDIDATE_DATA_LSB +: LINE_WIDTH]         =                               // 512 bits: NC beat or line
        bank_write_req_non_cacheable ? write_nc_line : bank_write_req_data;

    // one 2:1 choice per field bit. Same value as the old grant AND-OR for this bank in every cycle: both wait ->
    // the turn (pick_write = ~last_was_write_q); one waits -> that one; none waits -> the read candidate (as the old
    // "no request: bank 0's read" term; the register does not load then anyway).
    assign sel_candidate = pick_write ? write_candidate : read_candidate;

    assign sel_addr   = sel_candidate[CANDIDATE_ADDR_LSB +: AXI_ADDR_WIDTH];      // 64 bits: address
    assign sel_nc     = sel_candidate[CANDIDATE_NC_BIT];                          // nc
    assign sel_unique = sel_candidate[CANDIDATE_UNIQUE_BIT];                      // = ~pick_write & ~sel_nc & unique (RU)
    assign sel_dirty  = sel_candidate[CANDIDATE_DIRTY_BIT];                       // = pick_write & ~sel_nc (PD)
    assign sel_sub_id = sel_candidate[CANDIDATE_SUB_ID_LSB +: AXI_SUB_ID_WIDTH];  // 2 bits: sub id
    assign sel_beat   = (AXI_BEATS > 1) ? sel_addr[AXI_BYTE_OFFSET_WIDTH +: BEAT_IDX_WIDTH] : {BEAT_IDX_WIDTH{1'b0}};   // route beat
    assign sel_mask   = sel_candidate[CANDIDATE_MASK_LSB +: MASK_WIDTH];          // 64 bits: packet mask
    assign sel_data   = sel_candidate[CANDIDATE_DATA_LSB +: LINE_WIDTH];          // 512 bits: packet data
    // the document request packet, MSB first (field positions: L1_REQ_PKT_* localparams); address zero-extended
    assign sel_packet_addr = {{REQ_ADDR_PAD_WIDTH{1'b0}}, sel_addr[L2_ADDR_WIDTH-1:0]};   // 8 zeros + 56 bits = 64 bits
    assign sel_packet = {sel_packet_addr,     // [587:524] address 64
                         pick_write,          // [523]     RW: 1 = write (write-back or NC write)
                         MASTER_ID_VALUE,     // [522:521] MID: 2'b01 = L1D at the default (same on every port)
                         l2_id_new,           // [520:515] TRID: the lowest free tid of this port, 6 bits
                         sel_data,            // [514:3]   data 512: line / NC beat in place, 0 for a read
                         1'b0,                // [2]       IS: never set in a request
                         sel_dirty,           // [1]       PD: line write-back (always dirty)
                         sel_unique};         // [0]       RU: line read wanted unique
    assign sel_route = {pick_write, sel_nc, sel_sub_id, sel_beat};   // 6 bits: no bank field (port = bank)

    // request register: holds the packet until the L2 bank takes it
    always @(posedge clk) begin : req_valid_proc
        if (rst) begin
            req_valid_q <= 1'b0;                   // reset: nothing offered
        end else if (req_take) begin
            req_valid_q <= 1'b1;                   // a request was picked into the empty register
        end else if (req_valid_q && s0_dcache_req_ready) begin
            req_valid_q <= 1'b0;                   // the L2 bank took it (valid && ready)
        end
    end // always req_valid_proc

    // packet and its two side pins: loaded together, so they stay stable together while valid (document handshake)
    always @(posedge clk) begin : req_packet_proc     // no reset: read only while req_valid_q = 1
        if (req_take) begin
            req_packet_q <= sel_packet;            // the 588-bit document packet
            req_nc_q     <= sel_nc;                // side pin nc
            req_mask_q   <= sel_mask;              // side pin mask
        end
    end // always req_packet_proc

    // route table (no reset: written at allocation, read only while the tid is busy), through the take one-hot
    always @(posedge clk) begin : route_write_proc
        for (route_entry_idx = 0; route_entry_idx < NUM_L2_IDS; route_entry_idx = route_entry_idx + 1) begin
            if (l2_id_take_onehot[route_entry_idx]) begin                            // L2-3: one shared take one-hot
                route_table[route_entry_idx] <= sel_route;
            end
        end
    end // always route_write_proc

    // tid busy bits: set at allocation, cleared when the answer is taken (the clear wins)
    always @(posedge clk) begin : l2_id_busy_proc
        if (rst) begin
            l2_id_busy_q <= {NUM_L2_IDS{1'b0}};
        end else begin
            l2_id_busy_q <= (l2_id_busy_q | l2_id_take_onehot)                       // set the new tid (zero without a take)
                          & ~({NUM_L2_IDS{rsp_take}} & rsp_l2_id_onehot);            // clear the answered tid
        end
    end // always l2_id_busy_proc

    // TIMING OPT L2-9: quad flags, kept equal to the OR of each quad's free bits (reset: all tids free, all flags 1)
    always @(posedge clk) begin : l2_id_quad_free_proc
        if (rst) begin
            l2_id_quad_free_q <= {L2_ID_QUADS{1'b1}};                                // L2_ID_QUADS = 16 flags: every quad free
        end else begin
            l2_id_quad_free_q <= l2_id_quad_free_next;                               // set / clear of this cycle applied
        end
    end // always l2_id_quad_free_proc

    assign l1_dcache_req_valid = req_valid_q;      // registered valid
    assign l1_dcache_req       = req_packet_q;     // registered packet
    assign l1_dcache_req_nc    = req_nc_q;         // registered side pin
    assign l1_dcache_req_mask  = req_mask_q;       // registered side pin

    // ======================================================================
    // Response: route lookup, then hand the answer to the bank
    // ======================================================================
    assign rsp_l2_id = l1d_rsp_data[L1_RSP_PKT_TRID_LSB +: L2_ID_WIDTH];   // TRID [519:514], 6 bits
    // granted UD: PD = 1 and IS = 0 (IS = 1 with PD = 1 is undefined and taken as SC). Pins only, ready early.
    assign rsp_granted_dirty = l1d_rsp_data[L1_RSP_PKT_PD_BIT] & ~l1d_rsp_data[L1_RSP_PKT_IS_BIT];

    // TIMING OPT L2-2: route table read = one-hot decode of the answer tid and one flat AND-OR per bit; the
    // route-only answer values (first beat, last beat, line read) are formed per entry before the AND-OR
    generate
        for (l2_id_idx = 0; l2_id_idx < NUM_L2_IDS; l2_id_idx = l2_id_idx + 1) begin : g_route_entry
            assign rsp_l2_id_onehot[l2_id_idx] = (rsp_l2_id == l2_id_idx);                       // decode of the answer tid
            for (route_bit_idx = 0; route_bit_idx < ROUTE_WIDTH; route_bit_idx = route_bit_idx + 1) begin : g_route_column
                assign route_columns[route_bit_idx*NUM_L2_IDS + l2_id_idx] = route_table[l2_id_idx][route_bit_idx];   // regroup bit-major
            end
            for (beat_bit_idx = 0; beat_bit_idx < BEAT_IDX_WIDTH; beat_bit_idx = beat_bit_idx + 1) begin : g_beat_column
                assign route_start_columns[beat_bit_idx*NUM_L2_IDS + l2_id_idx] =                     // NC: its own beat, line: beat 0
                    route_table[l2_id_idx][ROUTE_NC_BIT] & route_table[l2_id_idx][beat_bit_idx];
                assign route_end_columns[beat_bit_idx*NUM_L2_IDS + l2_id_idx] =                       // NC: its own beat, line: LAST_BEAT
                    route_table[l2_id_idx][ROUTE_NC_BIT] ? route_table[l2_id_idx][beat_bit_idx] : LAST_BEAT[beat_bit_idx];
            end
            assign route_line_read_column[l2_id_idx] =                                      // not a write and not NC
                ~route_table[l2_id_idx][ROUTE_WRITE_BIT] & ~route_table[l2_id_idx][ROUTE_NC_BIT];
        end
        for (route_bit_idx = 0; route_bit_idx < ROUTE_WIDTH; route_bit_idx = route_bit_idx + 1) begin : g_route_read
            assign rsp_route[route_bit_idx] = |(rsp_l2_id_onehot & route_columns[route_bit_idx*NUM_L2_IDS +: NUM_L2_IDS]);   // = route_table[rsp_l2_id]
        end
        for (beat_bit_idx = 0; beat_bit_idx < BEAT_IDX_WIDTH; beat_bit_idx = beat_bit_idx + 1) begin : g_beat_read
            assign rsp_start_beat[beat_bit_idx] = |(rsp_l2_id_onehot & route_start_columns[beat_bit_idx*NUM_L2_IDS +: NUM_L2_IDS]);   // AND-OR
            assign rsp_end_beat[beat_bit_idx]   = |(rsp_l2_id_onehot & route_end_columns[beat_bit_idx*NUM_L2_IDS +: NUM_L2_IDS]);     // AND-OR
        end
    endgenerate
    assign rsp_line_read = |(rsp_l2_id_onehot & route_line_read_column);   // AND-OR

    assign answer_last = answer_valid_q & (answer_is_write_q | (answer_beat_q == answer_end_beat_q));
    assign rsp_ready   = ~answer_valid_q | answer_last;          // the next answer is taken in the cycle the current one ends
    assign rsp_take    = l1d_rsp_valid & rsp_ready;              // the document handshake: valid && ready

    always @(posedge clk) begin : answer_control_proc
        if (rst) begin
            answer_valid_q <= 1'b0;
            error_pulse_q  <= 1'b0;
        end else begin
            error_pulse_q <= rsp_take & l1d_rsp_err;          // one-cycle pulse per error answer
            if (rsp_take) begin
                answer_valid_q <= 1'b1;
            end else if (answer_last) begin
                answer_valid_q <= 1'b0;
            end
        end
    end // always answer_control_proc

    always @(posedge clk) begin : answer_data_proc      // no reset: read only while answer_valid_q = 1
        if (rsp_take) begin
            answer_is_write_q <= rsp_route[ROUTE_WRITE_BIT];
            answer_nc_q       <= rsp_route[ROUTE_NC_BIT];
            answer_shared_q   <= rsp_line_read & l1d_rsp_data[L1_RSP_PKT_IS_BIT];   // = ~is_write & ~nc & IS
            answer_dirty_q    <= rsp_line_read & rsp_granted_dirty;                 // = ~is_write & ~nc & PD & ~IS
            answer_sub_id_q   <= rsp_route[BEAT_IDX_WIDTH +: AXI_SUB_ID_WIDTH];
            answer_err_q      <= l1d_rsp_err;
            answer_line_q     <= l1d_rsp_data[L1_RSP_PKT_DATA_LSB +: LINE_WIDTH];   // data [513:2], 512 bits
            answer_beat_q     <= rsp_start_beat;     // = nc ? route beat : 0
            answer_end_beat_q <= rsp_end_beat;       // = nc ? route beat : LAST_BEAT
        end else if (answer_valid_q && !answer_last) begin
            answer_beat_q <= answer_beat_q + 1'b1;
        end
    end // always answer_data_proc

    // the answer is always for this port's bank; the line hand-over holds the bank's snoops (header)
    assign bank_read_data_valid         = answer_valid_q & ~answer_is_write_q;
    assign bank_write_rsp_valid         = answer_valid_q &  answer_is_write_q;
    assign bank_refill_handover_busy    = answer_valid_q & ~answer_is_write_q & ~answer_nc_q;
    assign bank_read_data_sub_id        = answer_sub_id_q;
    assign bank_read_data_non_cacheable = answer_nc_q;
    assign bank_read_data               = answer_line_q[answer_beat_q*AXI_DATA_WIDTH +: AXI_DATA_WIDTH];
    assign bank_read_data_last          = (answer_beat_q == answer_end_beat_q);
    assign bank_read_data_error         = answer_err_q;
    assign bank_read_data_shared        = answer_shared_q;
    assign bank_read_data_dirty         = answer_dirty_q;
    assign bank_write_rsp_sub_id        = answer_sub_id_q;
    assign bank_write_rsp_non_cacheable = answer_nc_q;
    assign bank_write_rsp_error         = answer_err_q;
    assign l1d_rsp_ready                = rsp_ready;          // answer register only (header WAIT BOUNDS)
    assign l2_error_pulse               = error_pulse_q;

endmodule

`default_nettype wire

`endif // L1D_L2_PORT_V
