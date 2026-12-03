// ============================================================================
// l1d_l2_port.v  -  the cache's one connection to the L2 (packet port, cache_v5)
// ============================================================================
// TIMING OPT L2-1 (same values on every output and flop in every cycle, built differently):
//   Old: round robin -> BINARY bank number -> 4:1 field muxes -> NC mask (adder + compare) / NC beat shift -> packet
//        register (about 25 levels, 547 ps).
//   New: (1) every bank's candidate packet fields (address, sub id, nc, unique, mask, data) are built per bank from that
//        bank's own inputs, in parallel with the round robin; (2) the NC read mask is a decode with no adder: bit i =
//        (offset <= i) and (offset >= i + 1 - 2**size), the second compare against a constant per size code, then picked
//        by the size; the NC write beat and strobes are placed by a beat decode instead of a shift; (3) one AND-OR with
//        the ONE-HOT grants, read / write class folded into the picks, chooses the candidate: the grant is one AND-OR
//        level from the packet register; (4) the lowest free tid is also built as a one-hot (prefix OR), which writes the
//        route table and the busy bit directly (no 6-bit decode) and is encoded for the packet tid field.
//   The binary grant is still used for sel_bank_idx (route only). With no request in a class the binary grant is bank 0, so
//   bank 0's pick also covers "no request" (read_any_req / write_any_req = 0): every sel_* keeps its old value in every cycle.
//   The old binary-mux forms of sel_read_size / sel_write_line / sel_write_strobe / nc_* stay as the reference (and for
//   the L1D_DEBUG view); they no longer feed the packet, so synthesis removes them.
// TIMING OPT L2-2 (same values on every output and flop in every cycle, built differently):
//   (1) Lowest free tid in two flat levels: the 64 tids are 8 groups of 8; per group "all busy" and, per tid, "all lower
//       tids of my group busy" are computed in parallel, the group prefix runs over 8 flags only, one final AND gives the
//       one-hot (was a serial prefix-OR chain of 6 gates, 170 ps). The tid number is {lowest free group, place in it},
//       both from the group flags. (2) The route table write enable and the busy set use take_if_l2_id_free (= req_take
//       without the tid term: a one-hot bit already says a tid is free), so the free-tid one-hot is the last AND.
//   (3) The route table is read by a one-hot decode of the answer tid and a flat AND-OR; the answer-register values that
//       depend only on the route (first beat, last beat, line read) are formed per entry before that AND-OR.
//   (4) The bank ready outputs and the picks use the turn terms read_turn / write_turn directly (a grant bit implies its
//       class has a request), so read_any_req / write_any_req / pick_write are no longer in series before the grant AND.
// TIMING OPT L2-3 (same values, built differently):
//   (1) The lowest-free one-hot is built from three radix-4 any-free levels on the free bits (quad of 4, block of 4
//       quads, all): tid i = free and no free tid lower in its quad, its block or below its block; each "lower" term is
//       an OR of at most 3 terms. l2_id_take_onehot = take_if_l2_id_free & that one-hot, with the take folded into the
//       early quad term; the route table write and the busy set share it (one net, no extra AND after the prefix).
//       The tid number keeps the L2-2 group form. take_if_requested uses |l2_id_block_free (= l2_id_any_free, 3 levels).
//   (2) The candidate select uses the raw one-hot grants per class (4-term AND-OR each), then the class turn:
//       read_turn & read value | write_turn & write value | no_req & bank 0 read. The turn and no-request terms
//       leave the grant fan-out path. candidate_pick / read_pick_onehot / write_pick_onehot stay as reference names.
//   Note: ASAP7 has no enable flop; every enable register is a plain flop with a 2-level mux (NAND2 + OA21) at D, and
//   that mux cannot be removed by the RTL style.
// TIMING OPT L2-5 (same values, serial chains made parallel):
//   (1) The two round robins are l1d_arb_rr_flat (same ports, same register after_last_grant_mask_q, same grant and next mask for EVERY
//       after_last_grant_mask_q value): requester j wins when it asks and no asking requester beats it, all pairs compared at once
//       (2 to 3 gates from after_last_grant_mask_q / the requests to the grant; was masked -> prefix OR -> any_masked_request -> 2:1 mux).
//   (2) The radix-4 free-tid flags (quad, block, lower-in-quad, lower quads, lower blocks, early take term) carry
//       (* keep *): synthesis re-shaped the tree into 6 chained OR gates; kept, the take one-hot is 4 levels from
//       l2_id_busy_q (OR4 quad, OR4 block, OR3 lower blocks, one 3-input AND-NOT).
//   (3) The tid number is built from the same radix-4 flags (3 digits: place in the quad, quad in the block, block),
//       each digit an AND-OR of the "first" flags of one level (was the 8 x 8 group form, about 7 levels; now about 5).
//       The group form and its names are removed.
//   (4) req_take uses take_if_requested (= ~req_valid_q & |l2_id_block_free, the kept 3-level any-free), same value
//       as ~req_valid_q & l2_id_any_free.
// TIMING OPT L2-9 (one new register, no new cycle, same value on every output and old flop in every cycle):
//   (1) The quad flags ("this group of L2_ID_QUAD_SIZE = 4 tids has a free tid") are the register l2_id_quad_free_q
//       (16 flops, reset all ones = every tid free) instead of an OR of the 64 l2_id_busy_q flops, so the lowest-free
//       search starts from flop outputs: block flags, "lower quads" and "lower blocks" are ORs of flag flops.
//   (2) Invariant (kept by construction, proven by the equivalence induction step): l2_id_quad_free_q[q] = OR of the free
//       bits of quad q, in every cycle. Next value, with free'[k] = (free[k] & ~set[k]) | clear[k] (the clear wins):
//         next[q] = clear in quad q | two or more tids of quad q free | (l2_id_quad_free_q[q] & ~take in quad q)
//       "take in quad q" (l2_id_quad_take) = take_if_l2_id_free & quad q is the lowest quad with a free tid (from the flag
//       flops); a take there takes the one first free tid, so the quad stays free only if a second one was free.
//       "two or more free" = some free tid of the quad has a lower free tid in the quad (l2_id_bits_below_free).
//   (3) The take one-hot is l2_id_quad_take (take term and quad search, one kept net per quad) AND the first free tid of
//       its quad (from the 4 busy flops of the quad), so the route table write / busy set enable is one AND after it.
//       The old level-1 wire tid_quad_free and the early term tid_take_early are removed.
// ============================================================================
// IN SIMPLE WORDS
//   Every bank wants to read lines from the L2 (refills), write lines back (victim write-backs) and do single
//   non-cacheable (NC) accesses. There is ONE request wire bundle and ONE response wire bundle to the L2. This block
//   shares them, like a post office with one counter:
//     - REQUEST : each bank offers at most one read and one write. A round-robin picks a bank; reads and writes take
//                 turns when both wait. The chosen request gets a free transaction number (tid), is packed into one
//                 packet and held in the request register until the L2 takes it (s0_dcache_req_ready).
//     - RESPONSE: the L2 answers each request once, with the same tid. The tid tells which bank and which MSHR entry or
//                 victim slot the answer belongs to (route table). A line read is handed to the bank as AXI_BEATS beats
//                 (one per cycle, the bank's MSHR collects them); a write answer is one cycle.
//   No AXI here (user decision 2026-11-05: no AXI signals inside the D-cache). AXI exists only in the dummy L2
//   (../../dummy_l2/l2_pkt_axi_bridge.v); NOTE: that bridge still speaks the old 643-bit packet and must be
//   updated to the cache_v7 document packets before it can drive this port.
//
// WHERE IT SITS
//   Parent: l1d_top (instance u_l2_port). Not a pipeline stage: a miss already left the bank pipeline when it asks here.
//   Built from cache_v1_4's l1d_l2_port (same request / response logic); the bank side keeps cache_v2_bank_pipe's names so
//   the banks connect unchanged; v5 added the unique / shared bit `us` and the replay-busy output below;
//   cache_v7 splits `us` into the document bits RU (request), IS and PD (response) and adds bank_read_data_dirty.
//
// PACKETS (document "L2 <-> L1 Interface Packets", MSB first; cache_v7 rtl_wo_wrapper_L2, replaces the 643-bit packet)
//   Handshake on both channels: transfer when valid && ready; once valid is 1 it stays 1 and the data stays stable
//   until the transfer (the request register below holds packet, nc and mask until s0_dcache_req_ready).
//   L1 REQUEST l1_dcache_req, L1_REQ_PKT_WIDTH = 588 bits:
//     [587:524] address 64 (PA; the 56-bit L2_ADDR_WIDTH address zero-extended, PA[63:56] = 0 assumed)
//     [523] RW (0 read, 1 write)  [522:521] MID (L2_MASTER_ID, 01 = L1D)  [520:515] TRID 6 (the tid)
//     [514:3] data 512 (write: the line / NC beat at its place; read: 0)  [2] IS  [1] PD  [0] RU
//   Request kinds (IS is always 0 in a request):
//     Read            RW 0, RU 0              line read without unique (load, prefetch), or an NC read
//     ReadUnique      RW 0, RU 1              store miss / LR / SC / AMO (the bank's `unique` bit)
//     dirty write-back RW 1, IS 0, PD 1, RU 0  a victim / flush / clean line (always dirty, see CHECK 1)
//     NC write        RW 1, IS 0, PD 0, RU 0  (with l1_dcache_req_nc = 1)
//   SIDE PINS beside the request (user decision: NC stays outside the document packet), valid and stable with it:
//     l1_dcache_req_nc   1 bit   1 = non-cacheable access (the old packet nc bit)
//     l1_dcache_req_mask 64 bits byte mask (the old packet mask): line read / write-back all ones,
//                        NC read = the 1 / 2 / 4 / 8 bytes, NC write = the strobes at their place in the line
//   L1 RESPONSE l1d_rsp_data, L1_RSP_PKT_WIDTH = 522 bits:
//     [521:520] MID (not checked)  [519:514] TRID 6  [513:2] data 512  [1] IS  [0] PD
//     Line read granted state: IS 0 PD 0 = UC (install E), IS 1 PD 0 = SC (install S), IS 0 PD 1 = UD (install M).
//     IS 1 PD 1 is not defined by the document: it is taken as SHARED (IS wins, PD ignored), the safe choice.
//     Write ack: data 0, IS 0, PD 0. IS / PD of a write ack and of an NC answer are ignored (bank sees 0).
//   SIDE PIN beside the response: l1d_rsp_err 1 bit, the answer is an error (old l2_rsp_err, kept by user decision).
//
// CHECK 1 (why PD = 1, IS = 0 is a constant for every non-NC write; read in the code, cache_v7 rtl_wo_wrapper_L2)
//   The only non-NC writer of the bank write channel is the victim cache (l1d_bank_s3: nc = !vc_wr_valid). It sends
//   only WBPEND slots or dirty VALID slots (l1d_victim_cache dirty_candidate / wb_pend_candidate). A WBPEND slot is
//   either a VALID dirty slot that started a write-back, or a flush / clean insert, which carries only M lines
//   (l1d_bank_s1: s2_victim_valid = walk_dirty = state M, dirty = 1). A clean victim is dropped (oldest clean slot is
//   reused); a snoop read on a VALID slot clears its dirty bit and the snooped slot is out of the write-back pick
//   in that cycle; a dirty line is always unique (M), so it is never shared. So every line write is dirty and unique.
//
// WHY refill_replay_busy (new in v5, README section 5)
//   The L2 sends a whole line in one packet, but the bank's MSHR takes it as AXI_BEATS beats over AXI_BEATS cycles. A snoop
//   to that line, handled in the bank while the beats are still coming, would see the MSHR entry "without data" and answer
//   "not present" although the line is about to be installed (a stale copy). The L2 rule (no response for a line while
//   a snoop on it is open; kept from v5, README section 6, not in the document) cannot cover this, because the beats are inside the cache. So while this block is handing a
//   line to bank b, refill_replay_busy[b] = 1 and bank b does not start a snoop (same hold as an AMO read in flight).
//   The hold lasts at most AXI_BEATS cycles (the bank always takes a beat), so it is bounded (rule S-1).
//
// PARAMETERS (defaults in brackets)
//   the cache parameters `L1D_PARAMS (NUM_BANKS 4, LINE_BYTES 64, AXI_DATA_WIDTH 128 = beat width inside the cache, ...)
//   L2_ADDR_WIDTH        [56] address bits the cache uses (Rev K physical address); zero-extended into the packet
//   L2_PACKET_ADDR_WIDTH [64] address field of the document request packet (must be > L2_ADDR_WIDTH)
//   L2_MASTER_ID_WIDTH   [2]  MID field bits (document: 2)
//   L2_ID_WIDTH          [6]  TRID field bits (document: 6, 64 tids)
//   L2_MASTER_ID         [1]  MID this cache puts in every request (2'b01 = L1D, document)
//
// PORTS (direction, width at the defaults, meaning)
//   clk, rst                          in  1     clock; synchronous reset, active high
//   bank_read_req_valid               in  4     one bit per bank: it offers a read
//   bank_read_req_ready               out 4     one bit per bank: its read was taken this cycle
//   bank_read_req_addr                in  4x64  read address of each bank
//   bank_read_req_burst_len           in  4x8   beats - 1 of each read (checked only, see EXCEPTIONS)
//   bank_read_req_size                in  4x3   bytes of an NC read as a power of two
//   bank_read_req_sub_id              in  4x2   MSHR entry / NC queue place of each read
//   bank_read_req_non_cacheable       in  4     NC flag of each read
//   bank_read_req_unique              in  4     the read wants the line unique
//   bank_read_data_valid              out 4     one bit per bank: a read beat for it this cycle
//   bank_read_data_sub_id, _non_cacheable, bank_read_data (128), _last, _error, _shared, _dirty   out  the beat and
//                                                                                     its route (_dirty: install M)
//   bank_write_req_valid / _ready / _addr / _burst_len / _size / _sub_id / _non_cacheable / _data (4x512) / _strobe (4x16)
//   bank_write_rsp_valid (4) / _sub_id / _non_cacheable / _error                          out  the write answer
//   bank_refill_handover_busy           out 4     a line is being handed to the bank (hold snoops)
//   l2_error_pulse                    out 1     an answer came with l1d_rsp_err = 1
//   l1_dcache_req_valid               out 1     a request packet is offered (registered)
//   s0_dcache_req_ready               in  1     the L2 takes it
//   l1_dcache_req                     out 588   the document request packet (registered)
//   l1_dcache_req_nc                  out 1     side pin: the request is non-cacheable (registered)
//   l1_dcache_req_mask                out 64    side pin: byte mask of the request (registered)
//   l1d_rsp_valid                     in  1     a response packet is offered
//   l1d_rsp_ready                     out 1     this block takes it (from the answer register only)
//   l1d_rsp_data                      in  522   the document response packet
//   l1d_rsp_err                       in  1     side pin: the response is an error
//
// WORKED EXAMPLE
//   Bank 2, MSHR entry 1, misses on line 0x...1080 for a store. Cycle t: bank_read_req_valid[2] = 1, unique = 1; tid 0 is
//   free, so l1_dcache_req = {addr 0x00..1080, RW 0, MID 01, TRID 0, data 0, IS 0, PD 0, RU 1} (ReadUnique), nc 0,
//   mask all ones, go into the request register and route[0] = {read, line, bank 2, sub 1, beat 0}. The L2 answers
//   TRID 0 with the line, IS 0, PD 0 (UC) at cycle u. Cycles u+1 .. u+4: bank_read_data_valid[2] = 1 with beats 0..3,
//   last on beat 3, sub id 1, shared 0, dirty 0 (the bank installs E, then the store makes it M);
//   bank_refill_handover_busy[2] = 1. A write-back of slot 3 of bank 0 is {addr, RW 1, MID 01, TRID n, line, IS 0,
//   PD 1, RU 0}, nc 0, mask all ones; its ack (data 0, IS 0, PD 0) gives bank_write_rsp_valid[0] = 1, sub id 3.
//
// WAIT BOUNDS (DESIGN_RULES S-1)
//   a bank waits at most NUM_BANKS - 1 grants of the same class (round robin); a read waits at most 1 write grant and a
//   write 1 read grant (turns); a request without a free tid waits until one answer comes back (the L2 always answers;
//   at the defaults up to NUM_BANKS * (MSHR_ENTRIES + VC_SLOTS + MSHR_NC_ENTRIES) = 4 * 18 = 72 requests could be out, more
//   than the 64 tids, so this wait can happen but is bounded); the request register waits for s0_dcache_req_ready (the
//   L2's bound). l1d_rsp_ready depends ONLY on the answer register (rsp_ready = ~answer_valid_q | answer_last), never on
//   the cache's own outstanding requests or on the request channel: it is 0 for at most AXI_BEATS - 1 = 3 cycles after
//   a line answer is taken (the beats go to a bank that always takes them) and never after a write ack or NC answer.
//
// ASSUMPTIONS (V-9.2)
//   - A bank holds its read / write request until it sees *_ready (as for cache_v2_bank_pipe's AXI master).
//   - The L2 answers every request exactly once, with the request's TRID, and keeps the snoop rule (README section 6).
//   - At most 2**L2_ID_WIDTH requests are out at once; with fewer free tids a request simply waits for one (no loss).
//   - PA[AXI_ADDR_WIDTH-1:L2_ADDR_WIDTH] of every request is 0 (Rev K PA is 56 bits): the packet address field is the
//     low L2_ADDR_WIDTH bits zero-extended to L2_PACKET_ADDR_WIDTH = 64 bits (not checked in this folder: no debug code).
//   - L2_PACKET_ADDR_WIDTH > L2_ADDR_WIDTH (a zero replication count is not Verilog-2005).
//   - The response MID field is not checked (every response on this channel is for this L1D).
//   - IS = 1 together with PD = 1 is not sent by the L2 (undefined in the document); if it comes it installs S.
//   - A bank always takes a beat (the old RREADY = 1).
//
// EXCEPTIONS (written reason, CODING_RULES V-5.23)
//   bank_read_req_burst_len, bank_write_req_burst_len and bank_write_req_size are not used for the packet (a line is always
//   AXI_BEATS beats, an NC write is described by its strobes). They are kept so the bank side is the same as
//   cache_v2_bank_pipe's and the banks connect unchanged; they are checked under L1D_DEBUG.
//
// TIMING [Estimate, not timed]: request: bank request -> round robin (4) -> 4:1 field mux -> NC mask / beat shift ->
//   request register: about 10 to 12 levels. Response: route table read (64:1 of 8 bits) -> answer register: about 7.
//   Free tid: 64-bit lowest-free encoder, about 6 levels. Off every promised-cycle path (rule GR-1 applies to the hit path).
//   cache_v7 document packets (2026-12-03): pure re-wiring of the request / response fields, no new logic level:
//   PD is one more candidate field (built per bank beside the old us bit, through the same AND-OR), IS = 0 and the
//   zero address bits are constants, nc and mask are the same flops as before with their own output pins. Response:
//   answer_dirty_q = rsp_line_read & (PD & ~IS), the pin-only term PD & ~IS is ready early, so the late tid-decode
//   AND-OR meets one AND2, the same depth as answer_shared_q [estimate, not timed].
// ============================================================================

`ifndef L1D_L2_PORT_V
`define L1D_L2_PORT_V

`default_nettype none
`include "l1d_defines.vh"

module l1d_l2_port #(
    `L1D_PARAMS,                       // the cache parameters (l1d_defines.vh), defaults: 4 banks, 64 B lines, 128-bit beats
    parameter L2_ADDR_WIDTH        = 56,   // default 56: address bits used (Rev K PA), zero-extended
    parameter L2_PACKET_ADDR_WIDTH = 64,   // default 64: address field of the request packet (document)
    parameter L2_MASTER_ID_WIDTH   = 2,    // default 2:  MID field bits (document)
    parameter L2_ID_WIDTH          = 6,    // default 6:  TRID field bits (document, 64 tids)
    parameter L2_MASTER_ID         = 1     // default 1 (2'b01): MID of the L1D in every request (document)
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
    localparam BANKS        = NUM_BANKS;                                                       // 4 banks
    localparam MASK_WIDTH    = LINE_BYTES;                                                      // 64 bits, one per byte of the line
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
    localparam NUM_L2_IDS      = 1 << L2_ID_WIDTH;                                                 // 64 tids
    localparam [BEAT_IDX_WIDTH-1:0]   LAST_BEAT = {BEAT_IDX_WIDTH{1'b1}};                           // 3: last beat of a line = AXI_BEATS - 1 = all ones (AXI_BEATS = 4 is a power of two), BEAT_IDX_WIDTH = 2 bits
    localparam [L2_MASTER_ID_WIDTH-1:0] MASTER_ID_VALUE = L2_MASTER_ID;                                   // master id, 2 bits
    // route of a request, written at its tid: {is_write, is_nc, bank, sub id, beat}
    localparam ROUTE_WIDTH   = 2 + BANK_WIDTH + AXI_SUB_ID_WIDTH + BEAT_IDX_WIDTH;                               // 2+2+2+2 = 8 bits
    // TIMING OPT L2-1: candidate requests and the fields of one candidate (low to high)
    localparam NC_SIZE_WIDTH       = 3;                                                         // 3 bits: NC read size code (bytes = 2**code)
    localparam NC_SIZE_CODES   = 1 << NC_SIZE_WIDTH;                                            // 8 size codes (0..7)
    localparam CANDIDATES      = 2 * BANKS;                                                    // 8 candidates: BANKS reads (low), BANKS writes (high)
    localparam CANDIDATE_ADDR_LSB    = 0;                                                         // 0: address, AXI_ADDR_WIDTH = 64 bits
    localparam CANDIDATE_SUB_ID_LSB     = CANDIDATE_ADDR_LSB + AXI_ADDR_WIDTH;                                 // 64: sub id, AXI_SUB_ID_WIDTH = 2 bits
    localparam CANDIDATE_NC_BIT     = CANDIDATE_SUB_ID_LSB + AXI_SUB_ID_WIDTH;                                 // 66: nc bit
    localparam CANDIDATE_UNIQUE_BIT = CANDIDATE_NC_BIT + 1;                                           // 67: packet bit RU (was us)
    localparam CANDIDATE_DIRTY_BIT  = CANDIDATE_UNIQUE_BIT + 1;                                       // 68: packet bit PD (cache_v7: line write, not NC)
    localparam CANDIDATE_MASK_LSB    = CANDIDATE_DIRTY_BIT + 1;                                       // 69: packet mask, MASK_WIDTH = 64 bits
    localparam CANDIDATE_DATA_LSB    = CANDIDATE_MASK_LSB + MASK_WIDTH;                                     // 133: packet data, LINE_WIDTH = 512 bits
    localparam CANDIDATE_WIDTH          = CANDIDATE_DATA_LSB + LINE_WIDTH;                                     // 645 bits per candidate
    // TIMING OPT L2-3: radix-4 levels for the lowest-free one-hot (quad = 4 tids, block = 4 quads)
    localparam L2_ID_DIGIT_WIDTH     = L2_ID_WIDTH / 3;                                              // 2 bits: one radix level of the tid number
    localparam L2_ID_QUAD_SIZE   = 1 << L2_ID_DIGIT_WIDTH;                                          // 4 tids per quad
    localparam L2_ID_QUADS       = NUM_L2_IDS / L2_ID_QUAD_SIZE;                                      // 16 quads
    localparam L2_ID_BLOCK_SIZE  = L2_ID_QUAD_SIZE * L2_ID_QUAD_SIZE;                             // 16 tids per block
    localparam L2_ID_BLOCKS      = NUM_L2_IDS / L2_ID_BLOCK_SIZE;                                     // 4 blocks
    // TIMING OPT L2-5: the three digits of the tid number (place in the quad, quad in the block, block), low to high
    localparam L2_ID_QUAD_DIGIT_LSB  = L2_ID_DIGIT_WIDTH;                                            // 2: tid bits [3:2] = quad in the block
    localparam L2_ID_BLOCK_DIGIT_LSB = 2 * L2_ID_DIGIT_WIDTH;                                        // 4: tid bits [5:4] = block

    // ---------------- ports ----------------
    input  wire                        clk;                            // clock: all registers change on its rising edge
    input  wire                        rst;                            // synchronous reset, active high
    // banks: read requests
    input  wire [BANKS-1:0]               bank_read_req_valid;            // BANKS = 4 bits: bank offers a read
    output wire [BANKS-1:0]               bank_read_req_ready;            // 4 bits: its read was taken this cycle
    input  wire [BANKS*AXI_ADDR_WIDTH-1:0]    bank_read_req_addr;             // BANKS*AXI_ADDR_WIDTH = 256 bits: read address per bank
    input  wire [BANKS*8-1:0]             bank_read_req_burst_len;        // 32 bits: beats - 1 per bank (debug check only)
    input  wire [BANKS*3-1:0]             bank_read_req_size;             // 12 bits: NC read size (power of two bytes)
    input  wire [BANKS*AXI_SUB_ID_WIDTH-1:0]   bank_read_req_sub_id;           // BANKS*AXI_SUB_ID_WIDTH = 8 bits: MSHR entry / NC place
    input  wire [BANKS-1:0]               bank_read_req_non_cacheable;    // 4 bits: NC read
    input  wire [BANKS-1:0]               bank_read_req_unique;           // 4 bits: read the line unique (packet bit RU)
    // banks: read data (shared beat bus, one valid per bank)
    output wire [BANKS-1:0]               bank_read_data_valid;           // 4 bits: a beat for this bank
    output wire [AXI_SUB_ID_WIDTH-1:0]      bank_read_data_sub_id;          // AXI_SUB_ID_WIDTH = 2 bits: MSHR entry / NC place
    output wire                        bank_read_data_non_cacheable;   // the beat answers an NC read
    output wire [AXI_DATA_WIDTH-1:0]       bank_read_data;                 // AXI_DATA_WIDTH = 128 bits: the beat
    output wire                        bank_read_data_last;            // last beat of the answer
    output wire                        bank_read_data_error;           // the answer came with an error
    output wire                        bank_read_data_shared;          // another cache keeps the line (install S), registered
    output wire                        bank_read_data_dirty;           // cache_v7: granted UD, install M (PD = 1, IS = 0), registered, valid with the beats
    // banks: write requests
    input  wire [BANKS-1:0]               bank_write_req_valid;           // 4 bits: bank offers a write
    output wire [BANKS-1:0]               bank_write_req_ready;           // 4 bits: its write was taken this cycle
    input  wire [BANKS*AXI_ADDR_WIDTH-1:0]    bank_write_req_addr;            // 256 bits: write address per bank
    input  wire [BANKS*8-1:0]             bank_write_req_burst_len;       // 32 bits: not used (debug check only)
    input  wire [BANKS*3-1:0]             bank_write_req_size;            // 12 bits: not used (debug check only)
    input  wire [BANKS*AXI_SUB_ID_WIDTH-1:0]   bank_write_req_sub_id;          // 8 bits: victim slot / NC place
    input  wire [BANKS-1:0]               bank_write_req_non_cacheable;   // 4 bits: NC write
    input  wire [BANKS*LINE_WIDTH-1:0]        bank_write_req_data;            // BANKS*LINE_WIDTH = 2048 bits: the line (NC: beat in the low bits)
    input  wire [BANKS*AXI_STROBE_WIDTH-1:0]    bank_write_req_strobe;          // BANKS*AXI_STROBE_WIDTH = 64 bits: NC write byte strobes
    // banks: write answers
    output wire [BANKS-1:0]               bank_write_rsp_valid;          // 4 bits: a write answer for this bank
    output wire [AXI_SUB_ID_WIDTH-1:0]      bank_write_rsp_sub_id;         // 2 bits: victim slot / NC place
    output wire                        bank_write_rsp_non_cacheable;  // the answer is for an NC write
    output wire                        bank_write_rsp_error;          // the answer came with an error
    // banks: snoop hold while a line is handed over (see header)
    output wire [BANKS-1:0]               bank_refill_handover_busy;        // 4 bits: a line is being handed to this bank
    // status
    output wire                        l2_error_pulse;                 // one cycle: an answer came with l1d_rsp_err = 1
    // L1 request channel to the L2 (document names); all outputs registered, stable while valid
    output wire                        l1_dcache_req_valid;            // active high: a request packet is offered
    input  wire                        s0_dcache_req_ready;            // active high: the L2 takes it this cycle
    output wire [L1_REQ_PKT_WIDTH-1:0] l1_dcache_req;                  // L1_REQ_PKT_WIDTH = 588 bits: request packet
    output wire                        l1_dcache_req_nc;               // side pin: 1 = non-cacheable request
    output wire [MASK_WIDTH-1:0]       l1_dcache_req_mask;             // side pin: MASK_WIDTH = 64 bits, byte mask
    // L1 response channel from the L2 (document names)
    input  wire                        l1d_rsp_valid;                  // active high: a response packet is offered
    output wire                        l1d_rsp_ready;                  // active high: this block takes it (comb., flops only)
    input  wire [L1_RSP_PKT_WIDTH-1:0] l1d_rsp_data;                   // L1_RSP_PKT_WIDTH = 522 bits: response packet
    input  wire                        l1d_rsp_err;                    // side pin: 1 = the response is an error

    // ======================================================================
    // Declarations
    // ======================================================================
    // round-robin choice among the banks
    wire [BANKS-1:0]           read_grant_onehot;     // 4 bits: bank whose read is next
    wire [BANK_WIDTH-1:0]       read_grant_bank_idx;       // BANK_WIDTH = 2 bits: its number
    wire                    read_any_req;              // some bank offers a read
    wire [BANKS-1:0]           write_grant_onehot;    // 4 bits: bank whose write is next
    wire [BANK_WIDTH-1:0]       write_grant_bank_idx;      // 2 bits: its number
    wire                    write_any_req;             // some bank offers a write
    wire                    pick_write;            // this cycle's request is a write
    wire                    req_take;              // a request is taken into the request register this cycle
    wire                    read_take;             // ... and it is a read
    wire                    write_take;            // ... and it is a write
    reg                     last_was_write_q;        // the last request taken was a write (reads and writes take turns)
    // transaction ids
    reg  [NUM_L2_IDS-1:0]         l2_id_busy_q;              // NUM_L2_IDS = 64 bits: tid in use
    wire [NUM_L2_IDS-1:0]         l2_id_free;              // 64 bits: tid free
    wire [L2_ID_WIDTH-1:0]     l2_id_lowest_free;               // 6 bits: lowest free tid
    wire                    l2_id_any_free;          // a tid is free
    // fields of the chosen request
    wire [BANK_WIDTH-1:0]       sel_bank_idx;              // 2 bits
    wire [AXI_ADDR_WIDTH-1:0]   sel_addr;              // 64 bits
    wire                    sel_nc;                // non-cacheable
    wire                    sel_unique;            // line read wanted unique (packet RU)
    wire                    sel_dirty;             // cache_v7: line write-back, not NC (packet PD)
    wire [AXI_SUB_ID_WIDTH-1:0]  sel_sub_id;               // 2 bits: MSHR entry / victim slot / NC place
    wire [2:0]              sel_read_size;         // NC read size
    wire [LINE_WIDTH-1:0]       sel_write_line;        // 512 bits: write line (NC: beat in the low bits)
    wire [AXI_STROBE_WIDTH-1:0]   sel_write_strobe;      // 16 bits: NC write strobes
    wire [OFFSET_WIDTH-1:0]     sel_offset;            // 6 bits: byte offset in the line
    wire [BEAT_IDX_WIDTH-1:0]       sel_beat;              // 2 bits: beat of the address
    wire [LINE_WIDTH-1:0]       nc_write_line;         // 512 bits: NC write beat at its place in the line
    wire [MASK_WIDTH-1:0]       nc_write_mask;         // 64 bits: NC write mask
    reg  [MASK_WIDTH-1:0]       nc_read_mask;          // 64 bits: NC read mask
    wire [MASK_WIDTH-1:0]       sel_mask;              // 64 bits: packet mask
    wire [LINE_WIDTH-1:0]       sel_data;              // 512 bits: packet data
    wire [L1_REQ_PKT_WIDTH-1:0]    sel_packet;               // L1_REQ_PKT_WIDTH = 588 bits: document request packet
    wire [L2_PACKET_ADDR_WIDTH-1:0] sel_packet_addr;         // 64 bits: sel_addr[55:0] zero-extended (PA[63:56] = 0)
    wire [ROUTE_WIDTH-1:0]      sel_route;             // 8 bits: route of the new request
    reg  [OFFSET_WIDTH+1:0] nc_read_bytes;         // NC read size in bytes, 1 .. 128 for the 3-bit size code, OFFSET_WIDTH+2 = 8 bits
    reg  [OFFSET_WIDTH+1:0] nc_read_end_byte;      // first byte after the NC read = offset + bytes, 1 .. 191, OFFSET_WIDTH+2 = 8 bits (never wraps)
    integer                 mask_bit_idx;              // loop index over the mask bits
    // request register
    reg                     req_valid_q;         // the request register holds a packet
    reg  [L1_REQ_PKT_WIDTH-1:0]    req_packet_q;           // 588 bits: the document packet (the old 643-bit register
                                                           // minus nc and mask, plus PD and IS)
    reg                     req_nc_q;              // side register: nc of the held request (old packet nc bit)
    reg  [MASK_WIDTH-1:0]   req_mask_q;            // side register: MASK_WIDTH = 64 bits, mask of the held request
    // route table: written at the request, read at the answer
    reg  [ROUTE_WIDTH-1:0]      route_table [0:NUM_L2_IDS-1]; // 64 x 8 bits
    wire [L2_ID_WIDTH-1:0]     rsp_l2_id;              // 6 bits: tid of the answer
    wire [ROUTE_WIDTH-1:0]      rsp_route;            // 8 bits: its route
    wire                    rsp_take;             // an answer is taken this cycle
    // answer register (hands the answer to the bank)
    reg                     answer_valid_q;             // an answer is being given to a bank
    reg                     answer_is_write_q;          // 1 = write answer (one cycle)
    reg                     answer_nc_q;                // NC answer
    reg                     answer_shared_q;            // line read: another cache keeps the line (IS = 1)
    reg                     answer_dirty_q;             // cache_v7: line read granted UD (PD = 1, IS = 0): install M
    wire                    rsp_granted_dirty;          // cache_v7: pins only, PD = 1 and IS = 0 (IS wins over PD)
    reg  [BANK_WIDTH-1:0]       answer_bank_idx_q;              // 2 bits
    reg  [AXI_SUB_ID_WIDTH-1:0]  answer_sub_id_q;               // 2 bits
    reg                     answer_err_q;               // error flag
    reg  [LINE_WIDTH-1:0]       answer_line_q;              // 512 bits: answer data
    reg  [BEAT_IDX_WIDTH-1:0]       answer_beat_q;              // 2 bits: beat given now
    reg  [BEAT_IDX_WIDTH-1:0]       answer_end_beat_q;          // 2 bits: last beat
    wire                    answer_last;              // this cycle ends the answer
    wire                    rsp_ready;        // internal copy of l1d_rsp_ready
    reg                     error_pulse_q;           // error pulse register
    genvar                  bank_idx;
    // TIMING OPT L2-1: per-bank candidates, one-hot pick, one-hot free tid
    wire [BANKS-1:0]                read_pick_onehot;     // 4 bits: this bank's read is the request of this cycle (bank 0 also when no read waits)
    wire [BANKS-1:0]                write_pick_onehot;    // 4 bits: this bank's write is the request of this cycle (bank 0 also when no write waits)
    wire [CANDIDATES-1:0]        candidate_pick;            // CANDIDATES = 8 bits: {write picks, read picks}, exactly one is 1
    wire [BANKS*MASK_WIDTH-1:0]         read_nc_mask_per_bank;     // BANKS*MASK_WIDTH = 256 bits: NC read mask of every bank (own offset and size)
    wire [BANKS*MASK_WIDTH-1:0]         write_nc_mask_per_bank;    // 256 bits: NC write strobes of every bank at its own beat
    wire [BANKS*LINE_WIDTH-1:0]         write_nc_line_per_bank;    // BANKS*LINE_WIDTH = 2048 bits: NC write beat of every bank at its own beat
    wire [CANDIDATES*CANDIDATE_WIDTH-1:0] candidate_fields;          // CANDIDATES*CANDIDATE_WIDTH = 5160 bits: fields of every candidate
    wire [CANDIDATE_WIDTH*CANDIDATES-1:0] candidate_columns;         // 5160 bits: the same, bit-major (the CANDIDATES copies of each field bit together)
    wire [CANDIDATE_WIDTH-1:0]            sel_candidate;             // CANDIDATE_WIDTH = 645 bits: fields of the picked candidate
    wire [NUM_L2_IDS-1:0]              l2_id_free_below;       // NUM_L2_IDS = 64 bits: some lower tid is free
    wire [NUM_L2_IDS-1:0]              l2_id_lowest_free_onehot;       // 64 bits: lowest free tid, one-hot (zero when none is free)
    wire [L2_ID_WIDTH*NUM_L2_IDS-1:0]     l2_id_index_terms;      // L2_ID_WIDTH*NUM_L2_IDS = 384 bits: one-hot bits whose tid has this index bit set
    wire [L2_ID_WIDTH-1:0]          l2_id_new;      // L2_ID_WIDTH = 6 bits: number of the lowest free tid (= l2_id_lowest_free)
    integer                      route_entry_idx;             // loop index over the tids (route table write)
    genvar                       mask_idx;             // mask bit / byte of the line
    genvar                       size_idx;             // NC read size code
    genvar                       beat_idx;             // beat of the line
    genvar                       candidate_idx;             // candidate request
    genvar                       field_bit_idx;            // bit of the candidate fields
    genvar                       l2_id_idx;              // tid
    genvar                       l2_id_bit_idx;              // bit of a tid number
    // TIMING OPT L2-2: early take terms, one-hot route read (L2-5: the group form of the free tid is removed)
    wire                           take_if_requested;      // request register empty and a tid free (flops only)
    wire                           take_if_l2_id_free;       // request register empty and a request waits (= req_take when a tid is free)
    wire                           read_turn;              // a granted read wins the read / write turn
    wire                           write_turn;             // a granted write wins the read / write turn
    wire [NUM_L2_IDS-1:0]                rsp_l2_id_onehot;        // 64 bits: decode of the answer tid
    wire [ROUTE_WIDTH*NUM_L2_IDS-1:0]        route_columns;          // ROUTE_WIDTH*NUM_L2_IDS = 512 bits: route table bit-major (the 64 copies of a route bit together)
    wire [BEAT_IDX_WIDTH*NUM_L2_IDS-1:0]         route_start_columns;    // BEAT_IDX_WIDTH*NUM_L2_IDS = 128 bits: first beat to hand over, per entry, bit-major
    wire [BEAT_IDX_WIDTH*NUM_L2_IDS-1:0]         route_end_columns;      // 128 bits: last beat to hand over, per entry, bit-major
    wire [NUM_L2_IDS-1:0]                route_line_read_column; // 64 bits: entry is a line read (not a write, not NC)
    wire [BEAT_IDX_WIDTH-1:0]              rsp_start_beat;        // BEAT_IDX_WIDTH = 2 bits: first beat of the answer (NC: its own beat)
    wire [BEAT_IDX_WIDTH-1:0]              rsp_end_beat;          // 2 bits: last beat of the answer
    wire                           rsp_line_read;         // the answer is for a line read (may install shared)
    genvar                         place_idx;              // place of a tid in its quad / of a quad in its block (L2-5)
    genvar                         route_bit_idx;              // bit of a route
    genvar                         beat_bit_idx;               // bit of a beat number
    // TIMING OPT L2-3: radix-4 free-tid levels, shared take one-hot, grant-first candidate select
    // TIMING OPT L2-5: (* keep *) fixes each level as its own net, so synthesis keeps the 4-level tree (it re-shaped
    // the unkept tree into 6 chained OR gates, 286 ps in iteration 3)
    // TIMING OPT L2-9: the quad flags are the register l2_id_quad_free_q (level 0); the levels below count from it
    wire [L2_ID_QUADS-1:0]  l2_id_quads_below_free; // L2_ID_QUADS = 16 bits: a lower quad of the same block has a free tid (level 1)
    wire [L2_ID_BLOCKS-1:0] l2_id_block_free;       // L2_ID_BLOCKS = 4 bits: the block has a free tid (level 1)
    wire [L2_ID_BLOCKS-1:0] l2_id_blocks_below_free; // 4 bits: a lower block has a free tid (level 2)
    wire [NUM_L2_IDS-1:0]       l2_id_bits_below_free;  // NUM_L2_IDS = 64 bits: a lower tid of the same quad is free (level 1 from l2_id_busy_q)
    wire [NUM_L2_IDS-1:0]                l2_id_take_onehot;        // 64 bits: = take_if_l2_id_free & l2_id_lowest_free_onehot (route write, busy set; level 4)
    // TIMING OPT L2-9: registered quad flags and their next value (invariant: flag = OR of the quad's free bits)
    reg  [L2_ID_QUADS-1:0]           l2_id_quad_free_q;        // L2_ID_QUADS = 16 bits: the quad has a free tid (register, reset all ones)
    wire [L2_ID_QUADS-1:0]  l2_id_quad_take;        // 16 bits: take_if_l2_id_free and this is the lowest quad with a free tid (level 3)
    wire [L2_ID_QUADS-1:0]           l2_id_quad_two_free;      // 16 bits: two or more tids of the quad are free (from l2_id_busy_q)
    wire [L2_ID_QUADS-1:0]           l2_id_quad_clear;         // 16 bits: the answer taken this cycle frees a tid of this quad
    wire [L2_ID_QUADS-1:0]           l2_id_quad_free_next;     // 16 bits: next value of l2_id_quad_free_q (= OR of the next free bits)
    wire                           no_req;             // no bank offers a read or a write
    wire [CANDIDATE_WIDTH-1:0]              read_grant_value;       // CANDIDATE_WIDTH = 645 bits: fields of the granted read (zero without a read)
    wire [CANDIDATE_WIDTH-1:0]              write_grant_value;      // 645 bits: fields of the granted write (zero without a write)
    genvar                         quad_idx;               // tid quad
    genvar                         block_idx;              // tid block
    // TIMING OPT L2-5: tid number from the radix-4 flags (three digits, each one AND-OR of "first" flags)
    wire [NUM_L2_IDS-1:0]                l2_id_in_quad_first;      // NUM_L2_IDS = 64 bits: free and no lower free tid in its quad
    wire [L2_ID_QUADS*L2_ID_DIGIT_WIDTH-1:0]  l2_id_quad_place;      // L2_ID_QUADS*L2_ID_DIGIT_WIDTH = 32 bits: place of the quad's first free tid
    wire [L2_ID_QUADS-1:0]           l2_id_quad_first_in_block; // L2_ID_QUADS = 16 bits: lowest quad with a free tid in its block
    wire [L2_ID_BLOCKS*L2_ID_DIGIT_WIDTH-1:0] l2_id_block_place;     // L2_ID_BLOCKS*L2_ID_DIGIT_WIDTH = 8 bits: place in its quad of the block's first free tid
    wire [L2_ID_BLOCKS*L2_ID_DIGIT_WIDTH-1:0] l2_id_block_quad;      // 8 bits: quad (in the block) of the block's first free tid
    wire [L2_ID_BLOCKS-1:0]          l2_id_block_first;        // L2_ID_BLOCKS = 4 bits: lowest block with a free tid, one-hot (zero when none)
    genvar                         digit_bit_idx;              // bit of one tid digit

    // ======================================================================
    // Request: round robin per class, read / write turn, free tid
    // ======================================================================
    l1d_arb_rr_flat #(.REQUESTERS(BANKS), .IDX_WIDTH(BANK_WIDTH)) u_read_round_robin (   // which bank's read goes next (L2-5: flat grant)
        .clk          (clk),
        .rst          (rst),
        .request_bits (bank_read_req_valid),
        .grant_taken  (read_take),
        .grant_onehot (read_grant_onehot),
        .grant_index  (read_grant_bank_idx),
        .any_request  (read_any_req)
    );

    l1d_arb_rr_flat #(.REQUESTERS(BANKS), .IDX_WIDTH(BANK_WIDTH)) u_write_round_robin (  // which bank's write goes next (L2-5: flat grant)
        .clk          (clk),
        .rst          (rst),
        .request_bits (bank_write_req_valid),
        .grant_taken  (write_take),
        .grant_onehot (write_grant_onehot),
        .grant_index  (write_grant_bank_idx),
        .any_request  (write_any_req)
    );

    assign l2_id_free = ~l2_id_busy_q;

    l1d_pri_enc #(.REQUESTERS(NUM_L2_IDS), .IDX_WIDTH(L2_ID_WIDTH)) u_free_l2_id_encoder (   // lowest free tid (many may be free: priority is needed)
        .request_bits     (l2_id_free),
        .lowest_set_index (l2_id_lowest_free),
        .any_set          (l2_id_any_free)
    );

    // TIMING OPT L2-1: the same lowest free tid as a one-hot; with no free tid it is zero, and its encoded number is then 0
    // like l2_id_lowest_free.
    // TIMING OPT L2-3 / L2-5: built from three radix-4 any-free levels on the free bits (quad of 4 tids, block of 4
    // quads, all 4 blocks), each level a kept net (* keep *): tid i is the lowest free tid when it is free and no tid is
    // free lower in its quad, in a lower quad of its block or in a lower block. Every "lower" term is an OR of at most
    // L2_ID_QUAD_SIZE - 1 = 3 flags of one level, so l2_id_busy_q -> take one-hot is 4 gate levels.
    // TIMING OPT L2-9: the quad level is the register l2_id_quad_free_q, so the quad search (lower quads, block, lower
    // blocks, l2_id_quad_take) is 3 levels from flops, and the in-quad search (2 levels from l2_id_busy_q) runs beside it.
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
            // L2-9: a take goes to this quad: request waiting, register empty, lowest quad with a free tid (kept, level 3;
            // zero for every quad when no tid is free, so no l2_id_any_free term is needed)
            assign l2_id_quad_take[quad_idx] = take_if_l2_id_free & l2_id_quad_first_in_block[quad_idx]
                                           & ~l2_id_blocks_below_free[quad_idx / L2_ID_QUAD_SIZE];
            // L2-9: two or more free tids in the quad = some free tid has a lower free tid in the same quad
            assign l2_id_quad_two_free[quad_idx] = |(l2_id_free[quad_idx*L2_ID_QUAD_SIZE +: L2_ID_QUAD_SIZE]          // L2_ID_QUAD_SIZE = 4 tids
                                                 & l2_id_bits_below_free[quad_idx*L2_ID_QUAD_SIZE +: L2_ID_QUAD_SIZE]);
            // L2-9: the answer taken this cycle frees a tid of this quad (quad number = rsp_l2_id bits above the place digit)
            assign l2_id_quad_clear[quad_idx] = rsp_take & (rsp_l2_id[L2_ID_WIDTH-1:L2_ID_DIGIT_WIDTH] == quad_idx);   // 4-bit quad number
            // L2-9: next flag = OR of the next free bits, free'[k] = (free[k] & ~set[k]) | clear[k]: a clear in the quad
            // makes it free; else a take in the quad leaves it free only with a second free tid; else it stays as it is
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
                assign l2_id_bits_below_free[l2_id_idx] = 1'b0;                                // first tid of its quad
            end else begin : g_quad_rest
                assign l2_id_bits_below_free[l2_id_idx] =                                      // a lower tid of the same quad is free
                    |l2_id_free[l2_id_idx - (l2_id_idx % L2_ID_QUAD_SIZE) +: (l2_id_idx % L2_ID_QUAD_SIZE)];
            end
            assign l2_id_in_quad_first[l2_id_idx] = l2_id_free[l2_id_idx] & ~l2_id_bits_below_free[l2_id_idx];   // L2-5: first free of its quad
            assign l2_id_free_below[l2_id_idx]  = l2_id_bits_below_free[l2_id_idx]                 // some lower tid is free
                                            | l2_id_quads_below_free[l2_id_idx / L2_ID_QUAD_SIZE]
                                            | l2_id_blocks_below_free[l2_id_idx / L2_ID_BLOCK_SIZE];
            assign l2_id_lowest_free_onehot[l2_id_idx]  = l2_id_free[l2_id_idx] & ~l2_id_free_below[l2_id_idx];   // free and lowest free (reference)
            // L2-9: = take_if_l2_id_free & l2_id_lowest_free_onehot: the take quad (kept, from the flag flops) AND the first free tid
            // of that quad (from its 4 busy flops); one AND2 before the route table / busy fan-out
            assign l2_id_take_onehot[l2_id_idx] = l2_id_quad_take[l2_id_idx / L2_ID_QUAD_SIZE] & l2_id_in_quad_first[l2_id_idx];
            // reference terms of L2-1 (one-hot bits whose tid has this index bit set); no longer used, synthesis removes them
            for (l2_id_bit_idx = 0; l2_id_bit_idx < L2_ID_WIDTH; l2_id_bit_idx = l2_id_bit_idx + 1) begin : g_l2_id_term
                if (((l2_id_idx >> l2_id_bit_idx) & 1) != 0) begin : g_index_bit_set        // bit l2_id_bit_idx of the tid number, 1-bit test
                    assign l2_id_index_terms[l2_id_bit_idx*NUM_L2_IDS + l2_id_idx] = l2_id_lowest_free_onehot[l2_id_idx];   // tid number has this bit set
                end else begin : g_index_bit_clear
                    assign l2_id_index_terms[l2_id_bit_idx*NUM_L2_IDS + l2_id_idx] = 1'b0;                      // tid number has this bit clear
                end
            end
        end
        // TIMING OPT L2-5: tid number = {block, quad in the block, place in the quad} of the lowest free tid, three digits
        // of L2_ID_DIGIT_WIDTH = 2 bits. Place of the first free tid of every quad (from the in-quad one-hot, level 2):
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
        // the three digits: AND-OR of the block one-hot with the per-block digits; zero when no tid is free (= l2_id_lowest_free)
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
            assign l2_id_new[digit_bit_idx]                      = |place_terms;   // tid bits [1:0]: place in the quad
            assign l2_id_new[L2_ID_QUAD_DIGIT_LSB + digit_bit_idx]  = |quad_terms;    // tid bits [3:2]: quad in the block
            assign l2_id_new[L2_ID_BLOCK_DIGIT_LSB + digit_bit_idx] = |block_terms;   // tid bits [5:4]: block
        end
    endgenerate

    // reads and writes take turns when both wait; one request per cycle at most, only into an empty request register
    assign pick_write = write_any_req & (~read_any_req | ~last_was_write_q);
    // L2-5: = ~req_valid_q & l2_id_any_free & (read_any_req | write_any_req), with the kept 3-level any-free (take_if_requested)
    assign req_take   = take_if_requested & (read_any_req | write_any_req);
    assign read_take  = req_take & ~pick_write;
    assign write_take = req_take &  pick_write;

    // TIMING OPT L2-2: the same values from early terms, the late grant last. A grant bit implies that its class has a
    // request (read_any_req / write_any_req = 1), so: read_take & grant = grant & take_if_requested & read_turn, and the same for
    // writes; and a one-hot free tid implies l2_id_any_free, so req_take & one-hot = take_if_l2_id_free & one-hot.
    assign take_if_requested = ~req_valid_q & (|l2_id_block_free);         // flops only; |l2_id_block_free = l2_id_any_free (L2-9: 2 levels from the flag flops)
    assign take_if_l2_id_free  = ~req_valid_q & (read_any_req | write_any_req);    // no tid term
    assign read_turn         = ~write_any_req | last_was_write_q;                // = ~pick_write when read_any_req = 1
    assign write_turn        = ~read_any_req | ~last_was_write_q;                // = pick_write when write_any_req = 1

    assign bank_read_req_ready  = read_grant_onehot  & {BANKS{take_if_requested & read_turn}};    // = read_take ? read grant : 0
    assign bank_write_req_ready = write_grant_onehot & {BANKS{take_if_requested & write_turn}};   // = write_take ? write grant : 0

    always @(posedge clk) begin : read_write_turn_proc
        if (rst)
            last_was_write_q <= 1'b0;
        else if (req_take)
            last_was_write_q <= pick_write;
    end

    // ======================================================================
    // Request: fields and packet
    // ======================================================================
    // TIMING OPT L2-1: candidate fields per bank, built from the bank's own inputs (no grant in this cone)
    generate
        for (bank_idx = 0; bank_idx < BANKS; bank_idx = bank_idx + 1) begin : g_candidate
            wire [OFFSET_WIDTH-1:0]  read_offset;     // OFFSET_WIDTH = 6 bits: byte offset of this bank's read
            wire [NC_SIZE_WIDTH-1:0] read_size;       // NC_SIZE_WIDTH = 3 bits: NC read size code of this bank
            wire [BEAT_IDX_WIDTH-1:0]    write_beat;      // BEAT_IDX_WIDTH = 2 bits: beat of this bank's write address
            assign read_offset = bank_read_req_addr[bank_idx*AXI_ADDR_WIDTH +: OFFSET_WIDTH];       // low address bits
            assign read_size   = bank_read_req_size[bank_idx*NC_SIZE_WIDTH +: NC_SIZE_WIDTH];       // size code
            assign write_beat  = (AXI_BEATS > 1) ? bank_write_req_addr[bank_idx*AXI_ADDR_WIDTH + AXI_BYTE_OFFSET_WIDTH +: BEAT_IDX_WIDTH]
                                                 : {BEAT_IDX_WIDTH{1'b0}};                          // same rule as sel_beat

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
                assign read_nc_mask_per_bank[bank_idx*MASK_WIDTH + mask_idx] =
                    (read_offset <= mask_idx) & ends_after[read_size];                        // from the offset, up to the end
            end

            // NC write: the beat (low AXI_DATA_WIDTH bits) and its strobes go to the address's beat, zero elsewhere
            for (beat_idx = 0; beat_idx < AXI_BEATS; beat_idx = beat_idx + 1) begin : g_write_beat
                assign write_nc_line_per_bank[bank_idx*LINE_WIDTH + beat_idx*AXI_DATA_WIDTH +: AXI_DATA_WIDTH] =      // AXI_DATA_WIDTH = 128 bits
                    (write_beat == beat_idx) ? bank_write_req_data[bank_idx*LINE_WIDTH +: AXI_DATA_WIDTH] : {AXI_DATA_WIDTH{1'b0}};
                assign write_nc_mask_per_bank[bank_idx*MASK_WIDTH + beat_idx*AXI_STROBE_WIDTH +: AXI_STROBE_WIDTH] =      // AXI_STROBE_WIDTH = 16 bits
                    (write_beat == beat_idx) ? bank_write_req_strobe[bank_idx*AXI_STROBE_WIDTH +: AXI_STROBE_WIDTH] : {AXI_STROBE_WIDTH{1'b0}};
            end

            // read candidate (candidate bank_idx): line read mask all ones and data 0; RU only for a line read
            assign candidate_fields[bank_idx*CANDIDATE_WIDTH + CANDIDATE_ADDR_LSB +: AXI_ADDR_WIDTH] =                    // 64 bits: address
                bank_read_req_addr[bank_idx*AXI_ADDR_WIDTH +: AXI_ADDR_WIDTH];
            assign candidate_fields[bank_idx*CANDIDATE_WIDTH + CANDIDATE_SUB_ID_LSB +: AXI_SUB_ID_WIDTH] =                   // 2 bits: sub id
                bank_read_req_sub_id[bank_idx*AXI_SUB_ID_WIDTH +: AXI_SUB_ID_WIDTH];
            assign candidate_fields[bank_idx*CANDIDATE_WIDTH + CANDIDATE_NC_BIT] = bank_read_req_non_cacheable[bank_idx];   // nc
            assign candidate_fields[bank_idx*CANDIDATE_WIDTH + CANDIDATE_UNIQUE_BIT] =                              // RU: line read wanted unique
                ~bank_read_req_non_cacheable[bank_idx] & bank_read_req_unique[bank_idx];
            assign candidate_fields[bank_idx*CANDIDATE_WIDTH + CANDIDATE_DIRTY_BIT] = 1'b0;          // PD: a read is never dirty
            assign candidate_fields[bank_idx*CANDIDATE_WIDTH + CANDIDATE_MASK_LSB +: MASK_WIDTH] =                       // 64 bits: NC bytes or all
                bank_read_req_non_cacheable[bank_idx] ? read_nc_mask_per_bank[bank_idx*MASK_WIDTH +: MASK_WIDTH] : {MASK_WIDTH{1'b1}};
            assign candidate_fields[bank_idx*CANDIDATE_WIDTH + CANDIDATE_DATA_LSB +: LINE_WIDTH] = {LINE_WIDTH{1'b0}};       // 512 bits: a read has no data

            // write candidate (candidate BANKS + bank_idx): never RU; NC: placed beat and strobes, line: the line, mask all
            assign candidate_fields[(BANKS+bank_idx)*CANDIDATE_WIDTH + CANDIDATE_ADDR_LSB +: AXI_ADDR_WIDTH] =               // 64 bits: address
                bank_write_req_addr[bank_idx*AXI_ADDR_WIDTH +: AXI_ADDR_WIDTH];
            assign candidate_fields[(BANKS+bank_idx)*CANDIDATE_WIDTH + CANDIDATE_SUB_ID_LSB +: AXI_SUB_ID_WIDTH] =              // 2 bits: sub id
                bank_write_req_sub_id[bank_idx*AXI_SUB_ID_WIDTH +: AXI_SUB_ID_WIDTH];
            assign candidate_fields[(BANKS+bank_idx)*CANDIDATE_WIDTH + CANDIDATE_NC_BIT] = bank_write_req_non_cacheable[bank_idx];   // nc
            assign candidate_fields[(BANKS+bank_idx)*CANDIDATE_WIDTH + CANDIDATE_UNIQUE_BIT] = 1'b0;                   // a write never sets RU
            // cache_v7 PD: a line write is always a dirty write-back (header CHECK 1), an NC write is not; built
            // here per bank so it leaves the same AND-OR as the other fields (no gate after the select)
            assign candidate_fields[(BANKS+bank_idx)*CANDIDATE_WIDTH + CANDIDATE_DIRTY_BIT] =
                ~bank_write_req_non_cacheable[bank_idx];
            assign candidate_fields[(BANKS+bank_idx)*CANDIDATE_WIDTH + CANDIDATE_MASK_LSB +: MASK_WIDTH] =                  // 64 bits: NC strobes or all
                bank_write_req_non_cacheable[bank_idx] ? write_nc_mask_per_bank[bank_idx*MASK_WIDTH +: MASK_WIDTH] : {MASK_WIDTH{1'b1}};
            assign candidate_fields[(BANKS+bank_idx)*CANDIDATE_WIDTH + CANDIDATE_DATA_LSB +: LINE_WIDTH] =                  // 512 bits: NC beat or line
                bank_write_req_non_cacheable[bank_idx] ? write_nc_line_per_bank[bank_idx*LINE_WIDTH +: LINE_WIDTH]
                                                       : bank_write_req_data[bank_idx*LINE_WIDTH +: LINE_WIDTH];

            // picks: the one-hot grant, gated by the class; bank 0 also stands for "no request" (the binary grant is 0
            // then), so exactly one candidate is picked in every cycle, as the old binary muxes did
            // TIMING OPT L2-2: same values with the turn terms (a grant bit implies its class has a request):
            //   ~pick_write & read grant = read grant & read_turn;  pick_write & write grant = write grant & write_turn;
            //   ~pick_write & ~read_any_req = ~read_any_req & ~write_any_req;   pick_write & ~write_any_req = 0
            if (bank_idx == 0) begin : g_pick_first
                assign read_pick_onehot[bank_idx]  = (read_grant_onehot[bank_idx] & read_turn) | (~read_any_req & ~write_any_req);
                assign write_pick_onehot[bank_idx] =  write_grant_onehot[bank_idx] & write_turn;
            end else begin : g_pick_rest
                assign read_pick_onehot[bank_idx]  = read_grant_onehot[bank_idx]  & read_turn;     // read of this bank
                assign write_pick_onehot[bank_idx] = write_grant_onehot[bank_idx] & write_turn;    // write of this bank
            end
        end
    endgenerate

    assign candidate_pick = {write_pick_onehot, read_pick_onehot};   // candidate order: reads 0..BANKS-1, writes BANKS..2*BANKS-1 (L2-3: reference only)

    // one AND-OR per field bit: the picked candidate's value (bit-major copy first, so each bit is one reduction)
    // TIMING OPT L2-3: the raw one-hot grants (straight from the round robins) select within each class, and the class
    // turn is applied after that select, so the turn / no-request terms are no longer in front of the grant fan-out:
    //   sel_candidate = read_turn & (read grant AND-OR) | write_turn & (write grant AND-OR) | no_req & (bank 0 read).
    // Same value as the candidate_pick AND-OR in every cycle: a grant bit implies its class has a request, read_turn and
    // write_turn are both 1 only when at most one class has a request (then the other class's AND-OR is 0), and with no
    // request both grant AND-ORs are 0 and bank 0's read candidate is chosen, as before.
    assign no_req = ~read_any_req & ~write_any_req;                           // no bank offers a read or a write
    generate
        for (field_bit_idx = 0; field_bit_idx < CANDIDATE_WIDTH; field_bit_idx = field_bit_idx + 1) begin : g_pick_bit
            for (candidate_idx = 0; candidate_idx < CANDIDATES; candidate_idx = candidate_idx + 1) begin : g_candidate_column
                assign candidate_columns[field_bit_idx*CANDIDATES + candidate_idx] = candidate_fields[candidate_idx*CANDIDATE_WIDTH + field_bit_idx];   // regroup
            end
            assign read_grant_value[field_bit_idx]  = |(read_grant_onehot  & candidate_columns[field_bit_idx*CANDIDATES      +: BANKS]);   // BANKS = 4 read candidates
            assign write_grant_value[field_bit_idx] = |(write_grant_onehot & candidate_columns[field_bit_idx*CANDIDATES + BANKS +: BANKS]);   // 4 write candidates
            assign sel_candidate[field_bit_idx] = (read_turn  & read_grant_value[field_bit_idx])           // granted read, if reads have the turn
                                       | (write_turn & write_grant_value[field_bit_idx])          // granted write, if writes have the turn
                                       | (no_req & candidate_columns[field_bit_idx*CANDIDATES]);   // no request: bank 0's read
        end
    endgenerate

    assign sel_bank_idx         = pick_write ? write_grant_bank_idx : read_grant_bank_idx;
    assign sel_addr         = sel_candidate[CANDIDATE_ADDR_LSB +: AXI_ADDR_WIDTH];      // = old 4:1 mux of the class's granted bank
    assign sel_nc           = sel_candidate[CANDIDATE_NC_BIT];                      // = old mux of the nc bits
    assign sel_unique       = sel_candidate[CANDIDATE_UNIQUE_BIT];                  // = ~pick_write & ~sel_nc & unique of the read bank
    assign sel_dirty        = sel_candidate[CANDIDATE_DIRTY_BIT];                   // cache_v7: = pick_write & ~sel_nc (PD)
    assign sel_sub_id          = sel_candidate[CANDIDATE_SUB_ID_LSB +: AXI_SUB_ID_WIDTH];      // = old mux of the sub ids
    assign sel_beat         = (AXI_BEATS > 1) ? sel_addr[AXI_BYTE_OFFSET_WIDTH +: BEAT_IDX_WIDTH] : {BEAT_IDX_WIDTH{1'b0}};   // route beat
    // TIMING OPT L2-1: reference forms below (binary muxes, old NC mask and shifts): same values as before, but no longer
    // in the packet cone (sel_mask / sel_data come from sel_candidate), so synthesis removes them; kept for the names
    assign sel_read_size    = bank_read_req_size[read_grant_bank_idx*NC_SIZE_WIDTH +: NC_SIZE_WIDTH];
    assign sel_write_line   = bank_write_req_data[write_grant_bank_idx*LINE_WIDTH +: LINE_WIDTH];
    assign sel_write_strobe = bank_write_req_strobe[write_grant_bank_idx*AXI_STROBE_WIDTH +: AXI_STROBE_WIDTH];
    assign sel_offset       = sel_addr[OFFSET_WIDTH-1:0];

    // NC write: the bank gives the beat in the low AXI_DATA_WIDTH bits and its strobes (already on the byte lanes of the
    // address); put both at the address's beat of the line
    assign nc_write_line = {{(LINE_WIDTH - AXI_DATA_WIDTH){1'b0}}, sel_write_line[AXI_DATA_WIDTH-1:0]} << (sel_beat * AXI_DATA_WIDTH);
    assign nc_write_mask = {{(MASK_WIDTH - AXI_STROBE_WIDTH){1'b0}}, sel_write_strobe} << (sel_beat * AXI_STROBE_WIDTH);

    // NC read: the 1 / 2 / 4 / 8 bytes from the offset
    always @* begin : nc_read_mask_proc
        nc_read_bytes    = {{(OFFSET_WIDTH+1){1'b0}}, 1'b1} << sel_read_size;   // 1 << code in 8 bits (code 0 .. 7)
        nc_read_end_byte = {2'b00, sel_offset} + nc_read_bytes;                 // 8-bit sum, at most 63 + 128 = 191 < 256
        for (mask_bit_idx = 0; mask_bit_idx < MASK_WIDTH; mask_bit_idx = mask_bit_idx + 1)
            nc_read_mask[mask_bit_idx] = (mask_bit_idx >= sel_offset) && (mask_bit_idx[OFFSET_WIDTH+1:0] < nc_read_end_byte);   // mask_bit_idx = 0 .. 63 fits 8 bits
    end

    // TIMING OPT L2-1: mask and data come from the picked candidate; same values as
    //   sel_mask = ~sel_nc ? all ones : (pick_write ? nc_write_mask : nc_read_mask)
    //   sel_data = ~pick_write ? 0 : (sel_nc ? nc_write_line : sel_write_line)
    assign sel_mask  = sel_candidate[CANDIDATE_MASK_LSB +: MASK_WIDTH];                  // 64 bits: packet mask
    assign sel_data  = sel_candidate[CANDIDATE_DATA_LSB +: LINE_WIDTH];                  // 512 bits: packet data
    // cache_v7: the document request packet, MSB first (field positions: L1_REQ_PKT_* localparams). Pure wiring of
    // the same signals as the old packet; the address is zero-extended (PA[63:56] = 0 assumed, header)
    assign sel_packet_addr = {{REQ_ADDR_PAD_WIDTH{1'b0}}, sel_addr[L2_ADDR_WIDTH-1:0]};   // 8 zeros + 56 bits = 64 bits
    assign sel_packet = {sel_packet_addr,     // [587:524] address 64
                         pick_write,          // [523]     RW: 1 = write (write-back or NC write)
                         MASTER_ID_VALUE,     // [522:521] MID: 2'b01 = L1D at the default
                         l2_id_new,           // [520:515] TRID: the lowest free tid, 6 bits
                         sel_data,            // [514:3]   data 512: line / NC beat in place, 0 for a read
                         1'b0,                // [2]       IS: never set in a request
                         sel_dirty,           // [1]       PD: line write-back (always dirty)
                         sel_unique};         // [0]       RU: line read wanted unique
    assign sel_route = {pick_write, sel_nc, sel_bank_idx, sel_sub_id, sel_beat};

    // request register: holds the packet until the L2 takes it
    always @(posedge clk) begin : req_valid_proc
        if (rst)
            req_valid_q <= 1'b0;                   // reset: nothing offered
        else if (req_take)
            req_valid_q <= 1'b1;                   // a request was picked into the empty register
        else if (req_valid_q && s0_dcache_req_ready)
            req_valid_q <= 1'b0;                   // the L2 took it (valid && ready)
    end

    // packet and its two side pins: loaded together, so they stay stable together while valid (document handshake)
    always @(posedge clk) begin : req_packet_proc     // no reset: read only while req_valid_q = 1
        if (req_take) begin
            req_packet_q <= sel_packet;            // the 588-bit document packet
            req_nc_q     <= sel_nc;                // side pin nc (old packet nc bit)
            req_mask_q   <= sel_mask;              // side pin mask (old packet mask)
        end
    end

    // route table (no reset: written at allocation, read only while the tid is busy)
    // TIMING OPT L2-1: written through the one-hot free tid (req_take implies a free tid, so it is the decode of l2_id_lowest_free)
    // TIMING OPT L2-2: take_if_l2_id_free instead of req_take (a one-hot bit implies l2_id_any_free); the one-hot is last
    always @(posedge clk) begin : route_write_proc
        for (route_entry_idx = 0; route_entry_idx < NUM_L2_IDS; route_entry_idx = route_entry_idx + 1)
            if (l2_id_take_onehot[route_entry_idx])                                  // L2-3: one shared take one-hot
                route_table[route_entry_idx] <= sel_route;
    end

    // tid busy bits: set at allocation, cleared when the answer is taken (the clear wins, as before)
    // TIMING OPT L2-2: the clear is the one-hot decode of the answer tid, gated by rsp_take
    always @(posedge clk) begin : l2_id_busy_proc
        if (rst)
            l2_id_busy_q <= {NUM_L2_IDS{1'b0}};
        else
            l2_id_busy_q <= (l2_id_busy_q | l2_id_take_onehot)                              // set the new tid (zero without a take)
                      & ~({NUM_L2_IDS{rsp_take}} & rsp_l2_id_onehot);                   // clear the answered tid
    end

    // TIMING OPT L2-9: quad flags, kept equal to the OR of each quad's free bits (reset: all tids free, all flags 1)
    always @(posedge clk) begin : l2_id_quad_free_proc
        if (rst)
            l2_id_quad_free_q <= {L2_ID_QUADS{1'b1}};                                // L2_ID_QUADS = 16 flags: every quad free
        else
            l2_id_quad_free_q <= l2_id_quad_free_next;                               // set / clear of this cycle applied
    end

    assign l1_dcache_req_valid = req_valid_q;      // registered valid
    assign l1_dcache_req       = req_packet_q;     // registered packet
    assign l1_dcache_req_nc    = req_nc_q;         // registered side pin
    assign l1_dcache_req_mask  = req_mask_q;       // registered side pin

    // ======================================================================
    // Response: route lookup, then hand the answer to the bank
    // ======================================================================
    assign rsp_l2_id       = l1d_rsp_data[L1_RSP_PKT_TRID_LSB +: L2_ID_WIDTH];   // TRID [519:514], 6 bits
    // granted UD: PD = 1 and IS = 0. IS = 1 with PD = 1 is not defined by the document and is taken as SC (IS wins):
    // installing S is the safe side. Pins only, ready early: the late tid-decode AND-OR meets one AND2 (same as shared)
    assign rsp_granted_dirty = l1d_rsp_data[L1_RSP_PKT_PD_BIT] & ~l1d_rsp_data[L1_RSP_PKT_IS_BIT];

    // TIMING OPT L2-2: route table read = one-hot decode of the answer tid and one flat AND-OR per bit (was a 64:1 mux);
    // the route-only answer values (first beat, last beat, line read) are formed per entry before the AND-OR, so they
    // come out of it at the same time as the route bits
    generate
        for (l2_id_idx = 0; l2_id_idx < NUM_L2_IDS; l2_id_idx = l2_id_idx + 1) begin : g_route_entry
            assign rsp_l2_id_onehot[l2_id_idx] = (rsp_l2_id == l2_id_idx);                       // decode of the answer tid
            for (route_bit_idx = 0; route_bit_idx < ROUTE_WIDTH; route_bit_idx = route_bit_idx + 1) begin : g_route_column
                assign route_columns[route_bit_idx*NUM_L2_IDS + l2_id_idx] = route_table[l2_id_idx][route_bit_idx];   // regroup bit-major
            end
            for (beat_bit_idx = 0; beat_bit_idx < BEAT_IDX_WIDTH; beat_bit_idx = beat_bit_idx + 1) begin : g_beat_column
                assign route_start_columns[beat_bit_idx*NUM_L2_IDS + l2_id_idx] =                     // NC: its own beat, line: beat 0
                    route_table[l2_id_idx][ROUTE_WIDTH-2] & route_table[l2_id_idx][beat_bit_idx];
                assign route_end_columns[beat_bit_idx*NUM_L2_IDS + l2_id_idx] =                       // NC: its own beat, line: LAST_BEAT
                    route_table[l2_id_idx][ROUTE_WIDTH-2] ? route_table[l2_id_idx][beat_bit_idx] : LAST_BEAT[beat_bit_idx];
            end
            assign route_line_read_column[l2_id_idx] =                                      // not a write and not NC
                ~route_table[l2_id_idx][ROUTE_WIDTH-1] & ~route_table[l2_id_idx][ROUTE_WIDTH-2];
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

    assign answer_last      = answer_valid_q & (answer_is_write_q | (answer_beat_q == answer_end_beat_q));
    assign rsp_ready = ~answer_valid_q | answer_last;          // the next answer is taken in the cycle the current one ends
    assign rsp_take      = l1d_rsp_valid & rsp_ready;                // the document handshake: valid && ready

    always @(posedge clk) begin : answer_control_proc
        if (rst) begin
            answer_valid_q   <= 1'b0;
            error_pulse_q <= 1'b0;
        end else begin
            error_pulse_q <= rsp_take & l1d_rsp_err;          // one-cycle pulse per error answer
            if (rsp_take)
                answer_valid_q <= 1'b1;
            else if (answer_last)
                answer_valid_q <= 1'b0;
        end
    end

    always @(posedge clk) begin : answer_data_proc      // no reset: read only while answer_valid_q = 1
        if (rsp_take) begin
            answer_is_write_q <= rsp_route[ROUTE_WIDTH-1];
            answer_nc_q       <= rsp_route[ROUTE_WIDTH-2];
            answer_shared_q   <= rsp_line_read & l1d_rsp_data[L1_RSP_PKT_IS_BIT];   // = ~is_write & ~nc & IS (L2-2: per entry)
            answer_dirty_q    <= rsp_line_read & rsp_granted_dirty;               // cache_v7: = ~is_write & ~nc & PD & ~IS
            answer_bank_idx_q     <= rsp_route[AXI_SUB_ID_WIDTH + BEAT_IDX_WIDTH +: BANK_WIDTH];
            answer_sub_id_q      <= rsp_route[BEAT_IDX_WIDTH +: AXI_SUB_ID_WIDTH];
            answer_err_q      <= l1d_rsp_err;
            answer_line_q     <= l1d_rsp_data[L1_RSP_PKT_DATA_LSB +: LINE_WIDTH];   // data [513:2], 512 bits
            answer_beat_q     <= rsp_start_beat;     // = nc ? route beat : 0, NC: only its own beat (L2-2: per entry)
            answer_end_beat_q <= rsp_end_beat;       // = nc ? route beat : LAST_BEAT (L2-2: per entry)
        end else if (answer_valid_q && !answer_last) begin
            answer_beat_q <= answer_beat_q + 1'b1;
        end
    end

    // steer the answer to its bank; the line hand-over holds that bank's snoops (header)
    generate
        for (bank_idx = 0; bank_idx < BANKS; bank_idx = bank_idx + 1) begin : g_steer_answer
            assign bank_read_data_valid[bank_idx]    = answer_valid_q & ~answer_is_write_q & (answer_bank_idx_q == bank_idx);
            assign bank_write_rsp_valid[bank_idx]   = answer_valid_q &  answer_is_write_q & (answer_bank_idx_q == bank_idx);
            assign bank_refill_handover_busy[bank_idx] = answer_valid_q & ~answer_is_write_q & ~answer_nc_q & (answer_bank_idx_q == bank_idx);
        end
    endgenerate

    assign bank_read_data_sub_id         = answer_sub_id_q;
    assign bank_read_data_non_cacheable  = answer_nc_q;
    assign bank_read_data                = answer_line_q[answer_beat_q*AXI_DATA_WIDTH +: AXI_DATA_WIDTH];
    assign bank_read_data_last           = (answer_beat_q == answer_end_beat_q);
    assign bank_read_data_error          = answer_err_q;
    assign bank_read_data_shared         = answer_shared_q;
    assign bank_read_data_dirty          = answer_dirty_q;     // cache_v7: same timing and route as _shared
    assign bank_write_rsp_sub_id        = answer_sub_id_q;
    assign bank_write_rsp_non_cacheable = answer_nc_q;
    assign bank_write_rsp_error         = answer_err_q;
    assign l1d_rsp_ready                = rsp_ready;          // answer register only (header WAIT BOUNDS)
    assign l2_error_pulse                = error_pulse_q;


endmodule

`default_nettype wire

`endif // L1D_L2_PORT_V
