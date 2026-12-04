// ============================================================================
// l1d_top.v  -  L1 DATA CACHE cache_v6 (tracker S0, ECC, prefetch): the top level
// ============================================================================
// IN SIMPLE WORDS
//   This is the whole cache. The CPU side has FOUR request ports and four response ports, one per request port. The pin
//   names follow the tested single-port cache_v1_4 (valid_cpu, PC_from_cpu, stop, read_enable_from_lsu,
//   final_r_*_from_scheduler ...), with the port number at the end:
//      _0  port 0: loads and LR (load-reserved)
//      _1  port 1: loads and LR
//      _2  port 2: stores, SC (store-conditional) and AMO (atomic read-modify-write)
//      _3  port 3: VPU, whole-line (64-byte) vector load and vector store
//   On the other side the L1 <-> L2 interface of the document "L2 <-> L1 Interface Packets" (cache_v7, no AXI).
//   cache_v7_freeze FOUR L2 BANK PORTS (PLAN_4BANK_L2.md, user decisions D2-D4, 2026-12-04): the L2 is four
//   independent banks, and EVERY L2-side channel exists four times, one per bank: L1 request, L1 response, snoop
//   request, snoop response, each valid / data / ready, plus the side pins. Cache bank b talks only to L2 bank port b.
//   4 banks inside. Any CPU port can reach any bank.
//
//      port 0..3 pins --> l1d_port_front (bank decode, port skids, one l1d_bank_order per bank) --> l1d_bank x NUM_BANKS (4)
//      l1d_bank x 4 --(answer carries its port)--> l1d_resp_merge u_rsp_merge_0 .. u_rsp_merge_3 --> final_r_*_from_scheduler_0 .. _3
//      l1d_bank[b] <--> g_l2_port[b].u_l2_port <--> L2 bank port b: L1 request (l1_dcache_req_*_bN) / L1 response (l1d_rsp_*_bN)
//      snoop port b (l1d_snp_*_bN) --> decode --> g_snoop_control[b].u_snoop_control --> the snoop buffer of bank b
//      l1d_bank[b] --> g_snoop_control[b].u_snoop_control --> snoop answer port b (l1d_ans_*_bN)
//      (_bN = the pin suffix _b0 .. _b3 of bank b; inside, the pins are packed into the flat l2_*_bus wires)
//      l1d_bank x 4 --(training records, evictions, feedback)--> l1d_prefetch_unit --(one hint per bank)--> l1d_bank x 4
//      flush / clean --> l1d_maint in every bank --> flush_complete / clean_complete
//
// NEW IN cache_v6 (PLAN_v6.md)
//   - every bank has a REQUEST TRACKER (8 entries) that takes up to 4 arrivals per cycle: the port front sends a port's
//     request straight to its bank (bank_arrival_request_N) and keeps a skid only when the bank has no room;
//   - cpu_request_pc_0 / _1 / _2: the instruction PC of the request on ports 0..2 (the stride and SMS prefetchers train on it; the
//     VPU port has no PC, open item O-8); pf_enable turns the prefetchers on;
//   - SECDED ECC on the data and tag arrays (HAS_ECC): ecc_correctable_pulse = a scrub was written (one cycle),
//     ecc_uncorrectable_sticky = an uncorrectable error was seen (cleared only by reset);
//   - the three prefetchers (HAS_PF) in l1d_prefetch_unit, fed by the banks' training records.
//
// PORT RULES
//   A request is taken in EVERY cycle valid_cpu_N = 1 (exactly one cycle per request). stop_N is a registered stop: when it
//   is 1, port N must not send. It is 1 while port N's skid (2 places, l1d_port_front) holds a request, so the one request
//   sent while the LSU still sees 0 (BUG-7) still fits. The answer comes back on the SAME port number with its idx (ROB
//   index) so the CPU can match it; it is held until read_enable_from_lsu_N = 1. Answers can return OUT OF ORDER across
//   different lines; requests to the SAME line are answered in order. Load data: the requested bytes from bit 0, upper bits
//   zero, no sign extension.
//
// PORT 3: THE VPU PORT (cache_v5 C-20, parameter HAS_VPU, default 1)
//   A vector load answers the whole 64-byte line (lsu_response_data_3, 512 bits); a vector store
//   (cpu_request_is_write_3 = 1) writes the whole line from cpu_request_line_data_3 (no byte mask) and answers a write acknowledge
//   (lsu_response_is_write_ack_3 = 1). cpu_request_addr_3 must be 64-byte aligned. No atomics on port 3. With
//   HAS_VPU = 0 the port 3 pins are unused (cpu_request_stop_3 = 1, no answers).
//
// ATOMICS
//   LR = cpu_request_is_lr_0 / cpu_request_is_lr_1 on ports 0 / 1; SC = cpu_request_is_sc_2 and AMO = cpu_request_is_amo_2 (operation cpu_request_amo_operation_2) on
//   port 2. An SC answers in the data word: 0 = success, 1 = fail. There is ONE LR/SC reservation for the whole cache: each
//   bank keeps its reservation unit, and an LR or SC in one bank clears the reservation in the others (other_bank_reservation_event_q).
//   amo_lock_timeout_sticky is reserved and always 0: the AMO lock is retired (cache_v2_bank_pipe; its registers were
//   removed in cache_v7 step 4). AMO atomicity does not need it (one-request AMO, store-class booking).
// L2 INTERFACE (cache_v7, document "L2 <-> L1 Interface Packets"; packets MSB first; no AXI in the cache)
//   cache_v7_freeze: FOUR L2 BANK PORTS. Every channel below exists once per bank b = 0..3 as its own named pins with
//   the suffix _bN = _b0 .. _b3 (for example l1_dcache_req_b2 = bank 2, address[7:6] = 2). Bank b sends
//   only on port b and receives only on port b. Packet formats are the same on every port.
//   Every channel: transfer when valid && ready; once valid is 1 it stays 1 and the data stays stable until then.
//   L1 request  (L1 -> L2) l1_dcache_req_valid_bN / l1_dcache_req_bN / s0_dcache_req_ready_bN
//     [587:524] address 64 | [523] RW | [522:521] MID (01 = L1D) | [520:515] TRID 6 | [514:3] data 512 | [2] IS |
//     [1] PD | [0] RU. Read = RW 0 RU 0; ReadUnique = RW 0 RU 1; dirty write-back = RW 1 IS 0 PD 1 RU 0.
//     TRID: each port has its OWN pool of 64 tids (D2); the same TRID may be open on two ports at once.
//     MID: L2_MASTER_ID (01) on every port (one L1D; no per-port MID is needed).
//     Side pins (user decision, NC kept outside the packet), valid and stable with the request:
//     l1_dcache_req_nc_bN (1 = non-cacheable) and l1_dcache_req_mask_bN (byte mask; all ones for a line).
//     NC read = RW 0 RU 0 + nc + mask; NC write = RW 1 IS 0 PD 0 RU 0 + nc + mask, data at its place in the line.
//     Packing and the field table: l1d_l2_port.v header.
//   L1 response (L2 -> L1) l1d_rsp_valid_bN / l1d_rsp_data_bN / l1d_rsp_ready_bN, side pin l1d_rsp_err_bN
//     [521:520] MID | [519:514] TRID | [513:2] data 512 | [1] IS | [0] PD. IS 0 PD 0 = UC (install E),
//     IS 1 PD 0 = SC (install S), IS 0 PD 1 = UD (install M); IS 1 PD 1 (undefined) installs S. Write ack: data 0.
//     A response on port b answers a request of port b (TRID of port b's pool).
//     l1d_rsp_ready_bN depends only on port b's answer register (at most 3 cycles low after a line), never on the
//     cache's own outstanding requests.
//   Snoop request (L2 -> L1) l1d_snp_valid_bN / l1d_snp_data_bN / l1d_snp_ready_bN
//     [64:5] address 60 | [4:2] SID 3 | [1:0] action (00 invalidate, 01 downgrade, 10 / 11 reserved).
//     Decoded here: snoop_request_addr = {0, address field} zero-extended to ADDR_WIDTH (ASSUMPTION SNP-ADDR: the
//     field is PA[59:0]; the document says PA[5:0] = 0, the cache ignores the low 6 bits anyway);
//     snoop_request_invalidate = (action == 00); 01, 10 and 11 are taken as downgrade (invalidate = 0).
//     Snoop port b goes straight to bank b (no address decode across banks, D4).
//   Snoop response (L1 -> L2) l1d_ans_valid_bN / l1d_ans_data_bN / l1d_ans_ready_bN
//     [515:4] data 512 | [3] dirty | [2:0] SID. One answer per snoop, on the port the snoop came in on.
//   REQUIREMENTS ON THE L2 beyond the document (README section 6), per L2 bank port:
//   (1) no response packet for a line is sent while a snoop on that line is unanswered (rule kept from cache_v5, NOT in the
//       document; the cache relies on it: a snoop that finds the MSHR entry without data answers "not present", so a response
//       sent after it would install a line the L2 thinks is gone);
//   (2) the L2 acks every write-back without waiting for this cache to accept a snoop: a snoop that hits a victim-cache slot
//       being written back waits for that ack (l1d_bank_s2 SNP_ACTION_WAIT_VC; the document rule "a write-back in flight goes
//       first") and fills the bank snoop buffer, so l1d_snp_ready_bN and the answer depend on the cache own write-back;
//   (3) the L2 accepts the side pins l1_dcache_req_nc_bN / l1_dcache_req_mask_bN and drives l1d_rsp_err_bN (not in the document);
//   (4) NEW (D4): a snoop on port b has address bits [7:6] (the cache bank field) = b. Every request on port b has
//       address bits [7:6] = b too (bank b only asks for its own lines), so L2 bank b owns exactly those lines.
//       Not checked in the cache (no debug code in this folder).
// MESI
//   Request bit RU = 1 asks for the line UNIQUE (store, LR, SC, AMO). Response IS = 1 on a line read means another
//   cache keeps a copy, so the line is installed as S; PD = 1 (IS = 0) installs it as M (bank_read_data_dirty).
//
// THE BANKS
//   l1d_bank.v is ONE file, instantiated NUM_BANKS times by a generate loop; BANK_ID is the loop index. The bank for an
//   address is address[7:6] (the bits above the 6 line-offset bits). The per-BANK buses (bk_*) keep one field per bank.
//
// PIN NAMES: this version, cache_v5, meaning                                      (N = port number)
//   flush / clean                        flush_request / clean_request      write back all dirty lines (flush also invalidates)
//   valid_cpu_N                          ld0/ld1/st/vpu_req_valid           a request on port N this cycle
//   cacheable_N                          *_req_cacheable                    1 = cacheable, 0 = non-cacheable
//   cpu_request_is_write_3                          vpu_req_is_write                   port 3: 1 = vector store, 0 = vector load
//   mem_size_cpu_N (N = 0, 1, 2)         *_req_size                         0 = 8, 1 = 16, 2 = 32, 3 = 64 bits
//   master_id_from_cpu_N                 *_req_master_id                    0 = LSU, 1 = MMU
//   idx_from_cpu_N                       *_req_rob_index                    ROB index, returned with the answer
//   PC_from_cpu_N                        *_req_addr                         byte address (port 3: line address)
//   cpu_request_store_data_2 / cpu_request_line_data_3    st_req_data / vpu_req_wdata        store, SC, AMO operand (64 bits) / vector line (512)
//   cpu_request_is_lr_0 / cpu_request_is_lr_1            ld0_req_is_lr / ld1_req_is_lr      the load is an LR
//   cpu_request_is_sc_2 / cpu_request_is_amo_2           st_req_is_sc / st_req_is_amo       the store is an SC / an AMO
//   cpu_request_amo_operation_2                         st_req_amo_op                      which AMO (AMO_SWAP .. AMO_MAX_UNSIGNED)
//   stop_N                               *_req_stop                         port N must not send (registered)
//   read_enable_from_lsu_N               *_resp_read_enable                 the LSU takes the current answer of port N
//   final_r_cache_hit_from_scheduler_N   *_resp_valid                       an answer is shown on port N
//   final_r_hit_rd_wr_from_scheduler_N   st/vpu_resp_is_write_ack           (N = 2, 3) 1 = write acknowledge
//   final_r_mem_size_from_scheduler_N    *_resp_size                        (N = 0, 1, 2) copy of the request size
//   final_r_master_id_from_scheduler_N   *_resp_master_id                   copy of the request master id
//   final_r_idx_from_scheduler_N         *_resp_rob_index                   copy of the request idx
//   final_r_data_from_scheduler_N        *_resp_data                        load / LR data, SC result, AMO old value, 0 for a
//                                                                           store; port 3: the 512-bit line
//   l2_error_sticky                              l2_error_sticky                    sticky: an L2 answer came with l1d_rsp_err_bN = 1
//   amo_lock_timeout_sticky                              amo_lock_timeout_sticky            reserved, always 0 (the AMO lock is retired)
//   pc_cpu_N (N = 0, 1, 2)               (cache_v6)                         instruction PC of the request on port N (training)
//   pf_enable                            (cache_v6)                         1 = the prefetchers train and send hints
//   ecc_correctable_pulse                (cache_v6)                         one cycle per ECC scrub written in some bank
//   ecc_uncorrectable_sticky             (cache_v6)                         sticky: an uncorrectable ECC error was seen
//   flush_complete , clean_complete                                         unchanged
//
// L2 INTERFACE PINS (cache_v7_freeze, four L2 bank ports; widths at the defaults)
//   THE PIN LIST IS WRITTEN FOR NUM_BANKS = 4: every channel pin exists four times, named with the suffix _bN,
//   N = 0..3 = cache bank N = address bits [7:6] (the named per-bank pins cannot follow a parameter; a different
//   NUM_BANKS needs a new pin list). Port order: all of _b0, then _b1, _b2, _b3; inside a bank the order below.
//   name (_bN = _b0 .. _b3)  dir  width per bank   meaning
//   l1_dcache_req_valid_bN   out  1                port N offers a request packet (registered)
//   l1_dcache_req_bN         out  588              L1 request packet (registered, stable while valid); L2_REQ_PACKET_WIDTH
//   l1_dcache_req_nc_bN      out  1                side pin: the request is non-cacheable (registered)
//   l1_dcache_req_mask_bN    out  64               side pin: byte mask of the request (registered); LINE_BYTES
//   s0_dcache_req_ready_bN   in   1                L2 bank N takes the request
//   l1d_rsp_valid_bN         in   1                L2 bank N offers a response packet
//   l1d_rsp_data_bN          in   522              L1 response packet; L2_RSP_PACKET_WIDTH
//   l1d_rsp_err_bN           in   1                side pin: the response is an error (sets l2_error_sticky)
//   l1d_rsp_ready_bN         out  1                bank N's port takes the response (comb. from flops)
//   l1d_snp_valid_bN         in   1                L2 bank N offers a snoop request
//   l1d_snp_data_bN          in   65               snoop request packet (address bits [7:6] = N); L2_SNP_PACKET_WIDTH
//   l1d_snp_ready_bN         out  1                bank N's snoop buffer is not full (comb.)
//   l1d_ans_valid_bN         out  1                port N offers a snoop answer (registered)
//   l1d_ans_data_bN          out  516              snoop answer packet (registered); L2_ANS_PACKET_WIDTH
//   l1d_ans_ready_bN         in   1                L2 bank N takes the answer
//   l2_error_sticky          out  1  (one pin)     CPU / SoC status: OR of the four ports' error answers
//   Worked example: a load miss to address 0x1080 (bits [7:6] = 2'b10) is handled by cache bank 2, so its read
//   request leaves on l1_dcache_req_valid_b2 / l1_dcache_req_b2 (with l1_dcache_req_nc_b2 = 0, l1_dcache_req_mask_b2
//   all ones) and waits for s0_dcache_req_ready_b2; L2 bank 2 answers on l1d_rsp_valid_b2 / l1d_rsp_data_b2 with the
//   same TRID. A snoop of that line comes in on l1d_snp_valid_b2 / l1d_snp_data_b2 and its answer leaves on
//   l1d_ans_valid_b2 / l1d_ans_data_b2. Inside, l1_dcache_req_b2 = l2_req_packet_bus[2*588 +: 588].
// ============================================================================

`default_nettype none
`include "l1d_defines.vh"

module l1d_top #(
    // Address and organisation
    parameter ADDR_WIDTH           = `L1D_ADDR_W,
    parameter LINE_BYTES       = `L1D_LINE_BYTES,
    parameter NUM_BANKS        = `L1D_NUM_BANKS,
    parameter SETS             = `L1D_SETS,
    parameter WAYS             = `L1D_WAYS,
    // LSU port
    parameter WRITE_DATA_WIDTH = `L1D_WRITE_DATA_WIDTH,
    parameter ACCESS_SIZE_WIDTH    = `L1D_MEM_SIZE_BITS,
    parameter MASTER_ID_WIDTH   = `L1D_MASTER_ID_BITS,
    parameter ROB_IDX_WIDTH         = `L1D_IDX_BITS,
    parameter PORT_QUEUE_DEPTH = `L1D_PORT_QUEUE_DEPTH,   // default 2: skid places per request port (lean S0, l1d_port_front)
    // Per-bank resources
    parameter LSU_BUF_DEPTH    = `L1D_LSU_BUF_DEPTH,
    parameter TRACKER_ENTRIES      = `L1D_TRK_ENTRIES,      // reserved (v1: the request buffer seats are the tracker)
    parameter TRACKER_REFILL_RESERVED   = `L1D_TRK_REFILL_RSV,   // reserved
    parameter MSHR_ENTRIES     = `L1D_MSHR_ENTRIES,
    parameter MSHR_NC_ENTRIES  = `L1D_MSHR_NC_ENTRIES,
    parameter VC_SLOTS         = `L1D_VC_SLOTS,
    parameter RSP_FIFO_DEPTH  = `L1D_RESP_FIFO_DEPTH,
    parameter REFILL_SKIP_CYCLES      = `L1D_REFILL_SKIP,
    // FIFO stage, snoops and atomics (v2)
    parameter SNP_BUF_DEPTH    = `L1D_SNP_BUF_DEPTH,
    parameter SNP_RSP_FIFO_DEPTH   = `L1D_SNP_RESP_DEPTH,
    parameter PF_FIFO_DEPTH    = `L1D_PF_FIFO_DEPTH,
    parameter REFILL_SNP_LOSS_MAX       = `L1D_SNP_STARVE,
    parameter AMO_LOCK_TIMEOUT     = `L1D_LOCK_TIMEOUT,
    parameter RESERVATION_CLEAR_ON_EVICT = `L1D_RSV_CLR_ON_EVICT,
    parameter HAS_SNOOP        = `L1D_HAS_SNOOP,
    parameter HAS_AMO          = `L1D_HAS_AMO,
    // Beat width and address width inside the cache (the banks' MSHRs take a line as AXI_DATA_WIDTH-bit beats; the names stay
    // from cache_v2_bank_pipe, there is no AXI bus in cache_v5)
    parameter AXI_DATA_WIDTH       = `L1D_AXI_DATA_W,   // default 128: beat width between the L2 port and the banks
    parameter AXI_ADDR_WIDTH       = `L1D_AXI_ADDR_W,   // default 64: address width of the bank requests
    // L2 interface (cache_v7, document "L2 <-> L1 Interface Packets"): named field widths
    parameter L2_ADDR_WIDTH        = 56,   // default 56: address bits used (Rev K PA), zero-extended in the request
    parameter L2_PACKET_ADDR_WIDTH = 64,   // default 64: address field of the L1 request packet (document)
    parameter L2_MASTER_ID_WIDTH   = 2,    // default 2: MID field bits (document)
    parameter L2_ID_WIDTH          = 6,    // default 6: TRID field bits (document, 64 tids)
    parameter L2_MASTER_ID         = 1,    // default 1 (2'b01): MID of the L1D in every request (document)
    parameter L2_SNP_ADDR_WIDTH    = 60,   // default 60: address field of the snoop request (document)
    parameter L2_SNP_ID_WIDTH      = 3,    // default 3: SID field (document); passed to l1d_snoop_ctrl SNP_SID_WIDTH
    parameter L2_SNP_ACTION_WIDTH  = 2,    // default 2: action field of the snoop request (document)
    // The four document packet widths. DERIVED, DO NOT OVERRIDE. They are parameters, not localparams, because the
    // ANSI port list below uses them and Verilog-2005 allows neither a localparam in #( ) nor a body localparam in a
    // port width (declare before use). 1 = RW bit, 3 = IS + PD + RU bits, 2 = IS + PD bits, 1 = dirty bit.
    parameter L2_REQ_PACKET_WIDTH  = L2_PACKET_ADDR_WIDTH + 1 + L2_MASTER_ID_WIDTH + L2_ID_WIDTH
                                     + LINE_BYTES*8 + 3,                  // default 64+1+2+6+512+3 = 588 bits
    parameter L2_RSP_PACKET_WIDTH  = L2_MASTER_ID_WIDTH + L2_ID_WIDTH + LINE_BYTES*8 + 2,   // default 2+6+512+2 = 522
    parameter L2_SNP_PACKET_WIDTH  = L2_SNP_ADDR_WIDTH + L2_SNP_ID_WIDTH + L2_SNP_ACTION_WIDTH,   // default 60+3+2 = 65
    parameter L2_ANS_PACKET_WIDTH  = LINE_BYTES*8 + 1 + L2_SNP_ID_WIDTH,   // default 512+1+3 = 516 bits
    // Front end and feature switches (A2: LSU_PORTS request ports, default 4; the feature switches are kept for later versions)
    parameter LSU_PORTS        = `L1D_LSU_PORTS,          // default 4: request ports, each with its own response port
    parameter HAS_MISS         = `L1D_HAS_MISS,
    parameter HAS_VC           = `L1D_HAS_VC,
    parameter HAS_NC           = `L1D_HAS_NC,
    // cache_v5 C-20: 1 = request port 3 is the 512-bit VPU port (cpu_request_valid_3 .. lsu_response_data_3, all the
    // _3 pins); 0 = no VPU (port 3 pins unused, cpu_request_stop_3 = 1)
    parameter HAS_VPU          = `L1D_HAS_VPU,            // default 1
    // cache_v6: tracker, prefetch and ECC settings (l1d_defines.vh)
    parameter PC_WIDTH             = `L1D_PC_W,               // default 64: instruction PC bits (pc_cpu_N pins, tracker entries)
    parameter TRACKER_ALLOCATE_MAX    = `L1D_TRK_ALLOC_MAX,      // default 4: arrivals a bank tracker allocates in one cycle
    parameter PF_MSHR_MAX      = `L1D_PF_MSHR_MAX,        // default 2: MSHR entries per bank a prefetch may hold
    parameter HAS_ECC          = `L1D_HAS_ECC,            // default 1: SECDED on the data and tag arrays
    parameter HAS_PF           = `L1D_HAS_PF              // default 1: the prefetch unit is built
) (
    input  wire                         clk,              // clock: all registers change on its rising edge
    input  wire                         rst,              // synchronous reset, active high (control state goes to its idle value)

    // Cache maintenance (cache_v1_4 names)
    input  wire                         flush_request,            // write back all dirty lines, then invalidate all
    input  wire                         clean_request,            // write back all dirty lines, keep them valid
    output reg                          flush_complete,   // one-cycle pulse: a flush has finished in every bank
    output reg                          clean_complete,   // one-cycle pulse: a clean has finished in every bank

    // ---- request port 0: load, LR ----
    input  wire                         cpu_request_valid_0,            // a load / LR this cycle
    input  wire                         cpu_request_cacheable_0,            // 1 = cacheable, 0 = non-cacheable
    input  wire [ACCESS_SIZE_WIDTH-1:0]     cpu_request_size_0,         // 0 = 8, 1 = 16, 2 = 32, 3 = 64 bits; ACCESS_SIZE_WIDTH = 2 bits
    input  wire [MASTER_ID_WIDTH-1:0]    cpu_request_master_id_0,   // 0 = LSU, 1 = MMU; MASTER_ID_WIDTH = 2 bits
    input  wire [ROB_IDX_WIDTH-1:0]          cpu_request_rob_index_0,         // ROB index, returned with the answer; ROB_IDX_WIDTH = 3 bits
    input  wire [ADDR_WIDTH-1:0]            cpu_request_addr_0,          // byte address; ADDR_WIDTH = 64 bits
    input  wire                         cpu_request_is_lr_0,            // 1 = LR (load-reserved); at most one LR in flight on ports 0 + 1
    output wire                         cpu_request_stop_0,                 // do not send (registered)
    // ---- request port 1: load, LR (same pins as port 0) ----
    input  wire                         cpu_request_valid_1,            // a load / LR this cycle
    input  wire                         cpu_request_cacheable_1,            // 1 = cacheable
    input  wire [ACCESS_SIZE_WIDTH-1:0]     cpu_request_size_1,         // access size, 2 bits
    input  wire [MASTER_ID_WIDTH-1:0]    cpu_request_master_id_1,   // master id, 2 bits
    input  wire [ROB_IDX_WIDTH-1:0]          cpu_request_rob_index_1,         // ROB index, 3 bits
    input  wire [ADDR_WIDTH-1:0]            cpu_request_addr_1,          // byte address, 64 bits
    input  wire                         cpu_request_is_lr_1,            // 1 = LR
    output wire                         cpu_request_stop_1,                 // do not send (registered)
    // ---- request port 2: store, SC, AMO ----
    input  wire                         cpu_request_valid_2,            // a store / SC / AMO this cycle
    input  wire                         cpu_request_cacheable_2,            // 1 = cacheable
    input  wire [ACCESS_SIZE_WIDTH-1:0]     cpu_request_size_2,         // access size, 2 bits
    input  wire [MASTER_ID_WIDTH-1:0]    cpu_request_master_id_2,   // master id, 2 bits
    input  wire [ROB_IDX_WIDTH-1:0]          cpu_request_rob_index_2,         // ROB index, 3 bits
    input  wire [ADDR_WIDTH-1:0]            cpu_request_addr_2,          // byte address, 64 bits
    input  wire [WRITE_DATA_WIDTH-1:0]  cpu_request_store_data_2,        // store data, SC data, AMO operand (low bits); 64 bits
    input  wire                         cpu_request_is_sc_2,            // 1 = SC (sent only after its LR was answered)
    input  wire                         cpu_request_is_amo_2,           // 1 = AMO (one request, computed in the cache)
    input  wire [3:0]                   cpu_request_amo_operation_2,           // which AMO (AMO_SWAP .. AMO_MAX_UNSIGNED, l1d_encodings.vh)
    output wire                         cpu_request_stop_2,                 // do not send (registered)
    // ---- request port 3: VPU, whole line (used when HAS_VPU = 1) ----
    input  wire                         cpu_request_valid_3,            // a vector request this cycle
    input  wire                         cpu_request_is_write_3,            // 1 = vector store, 0 = vector load
    input  wire                         cpu_request_cacheable_3,            // must be 1 in this version (non-cacheable vector access: open item PO-6)
    input  wire [MASTER_ID_WIDTH-1:0]    cpu_request_master_id_3,   // master id, 2 bits
    input  wire [ROB_IDX_WIDTH-1:0]          cpu_request_rob_index_3,         // ROB index, 3 bits
    input  wire [ADDR_WIDTH-1:0]            cpu_request_addr_3,          // line address (bits [5:0] = 0), 64 bits
    input  wire [LINE_BYTES*8-1:0]      cpu_request_line_data_3,        // vector store data, byte k at bits [8k +: 8]; 512 bits
    output wire                         cpu_request_stop_3,                 // do not send (registered; always 1 when HAS_VPU = 0)
    // ---- cache_v6: the instruction PC of the request on ports 0..2 (prefetch training) and the prefetch switch ----
    input  wire [PC_WIDTH-1:0]              cpu_request_pc_0,               // PC of the port 0 request, PC_WIDTH = 64 bits (valid with cpu_request_valid_0)
    input  wire [PC_WIDTH-1:0]              cpu_request_pc_1,               // PC of the port 1 request, 64 bits
    input  wire [PC_WIDTH-1:0]              cpu_request_pc_2,               // PC of the port 2 request, 64 bits
    input  wire                         pf_enable,              // 1 = the prefetchers train and send hints

    // ---- response port 0 (an answer is held until lsu_response_read_enable_0 = 1) ----
    input  wire                         lsu_response_read_enable_0,               // the LSU takes the current port 0 answer
    output wire                         lsu_response_valid_0,   // a port 0 answer is shown
    output wire [ACCESS_SIZE_WIDTH-1:0]     lsu_response_size_0,    // copy of the request size, 2 bits
    output wire [MASTER_ID_WIDTH-1:0]    lsu_response_master_id_0,   // copy of the request master id, 2 bits
    output wire [ROB_IDX_WIDTH-1:0]          lsu_response_rob_index_0,         // copy of the request idx, 3 bits
    output wire [WRITE_DATA_WIDTH-1:0]  lsu_response_data_0,        // load / LR data from bit 0, no sign extension, 64 bits
    // ---- response port 1 ----
    input  wire                         lsu_response_read_enable_1,               // the LSU takes the current port 1 answer
    output wire                         lsu_response_valid_1,   // a port 1 answer is shown
    output wire [ACCESS_SIZE_WIDTH-1:0]     lsu_response_size_1,    // 2 bits
    output wire [MASTER_ID_WIDTH-1:0]    lsu_response_master_id_1,   // 2 bits
    output wire [ROB_IDX_WIDTH-1:0]          lsu_response_rob_index_1,         // 3 bits
    output wire [WRITE_DATA_WIDTH-1:0]  lsu_response_data_1,        // 64 bits
    // ---- response port 2 ----
    input  wire                         lsu_response_read_enable_2,               // the LSU takes the current port 2 answer
    output wire                         lsu_response_valid_2,   // a port 2 answer is shown
    output wire                         lsu_response_is_write_ack_2,   // 1 = store / SC acknowledge, 0 = AMO old value
    output wire [ACCESS_SIZE_WIDTH-1:0]     lsu_response_size_2,    // 2 bits
    output wire [MASTER_ID_WIDTH-1:0]    lsu_response_master_id_2,   // 2 bits
    output wire [ROB_IDX_WIDTH-1:0]          lsu_response_rob_index_2,         // 3 bits
    output wire [WRITE_DATA_WIDTH-1:0]  lsu_response_data_2,        // SC result (0 = success, 1 = fail), AMO old value, else 0
    // ---- response port 3 (VPU) ----
    input  wire                         lsu_response_read_enable_3,               // the VPU takes the current port 3 answer
    output wire                         lsu_response_valid_3,   // a port 3 answer is shown
    output wire                         lsu_response_is_write_ack_3,   // 1 = vector store acknowledge, 0 = vector load data
    output wire [MASTER_ID_WIDTH-1:0]    lsu_response_master_id_3,   // 2 bits
    output wire [ROB_IDX_WIDTH-1:0]          lsu_response_rob_index_3,         // 3 bits
    output wire [LINE_BYTES*8-1:0]      lsu_response_data_3,        // vector load data (the whole line), 512 bits

    // Status (cache_v1_4 names)
    output reg                          l2_error_sticky,          // sticky: an answer on ANY L2 bank port came with l1d_rsp_err_bN = 1
    output wire                         amo_lock_timeout_sticky,          // reserved, always 0: the AMO lock is retired (cache_v2_bank_pipe)
    output reg                          ecc_correctable_pulse,    // cache_v6: one cycle per ECC scrub written (some bank)
    output reg                          ecc_uncorrectable_sticky, // cache_v6: sticky: an uncorrectable ECC error was seen

    // ==== L2 SIDE: FOUR L2 BANK PORTS (cache_v7_freeze, PLAN_4BANK_L2.md). Every L2-side pin exists once per
    //      bank, as a separately named pin with the suffix _b0 .. _b3 = cache bank 0..3 = address bits [7:6].
    //      Bank b talks only to L2 bank port b. THE PIN LIST IS WRITTEN FOR NUM_BANKS = 4 (the named per-bank pins
    //      cannot follow a parameter); inside they are packed into the flat l2_*_bus wires (bank b at [b] or
    //      [b*W +: W]). Per bank, in this order: L1 request, L1 response, snoop request, snoop response. ====
    // ---- L2 BANK PORT 0 (cache bank 0, address[7:6] = 0) ----
    // L1 request channel, L1 bank 0 -> L2 bank 0 (document; packing in l1d_l2_port.v), all outputs registered
    output wire                             l1_dcache_req_valid_b0,  // 1 bit: port 0 offers a request packet
    output wire [L2_REQ_PACKET_WIDTH-1:0]   l1_dcache_req_b0,        // L2_REQ_PACKET_WIDTH = 588 bits: addr 64 | RW | MID 2 | TRID 6 | data 512 | IS | PD | RU
    output wire                             l1_dcache_req_nc_b0,     // 1 bit, side pin: the request is non-cacheable
    output wire [LINE_BYTES-1:0]            l1_dcache_req_mask_b0,   // LINE_BYTES = 64 bits, side pin: byte mask of the request
    input  wire                             s0_dcache_req_ready_b0,  // 1 bit: L2 bank 0 takes the request
    // L1 response channel, L2 bank 0 -> L1 bank 0 (document)
    input  wire                             l1d_rsp_valid_b0,        // 1 bit: L2 bank 0 offers a response packet
    input  wire [L2_RSP_PACKET_WIDTH-1:0]   l1d_rsp_data_b0,         // L2_RSP_PACKET_WIDTH = 522 bits: MID 2 | TRID 6 | data 512 | IS | PD
    input  wire                             l1d_rsp_err_b0,          // 1 bit, side pin: the response is an error (sets l2_error_sticky)
    output wire                             l1d_rsp_ready_b0,        // 1 bit, comb. from flops: bank 0's port takes the response
    // snoop request channel, L2 bank 0 -> L1 bank 0 (document)
    input  wire                             l1d_snp_valid_b0,        // 1 bit: L2 bank 0 offers a snoop request
    input  wire [L2_SNP_PACKET_WIDTH-1:0]   l1d_snp_data_b0,         // L2_SNP_PACKET_WIDTH = 65 bits: address 60 | SID 3 | action 2
    output wire                             l1d_snp_ready_b0,        // 1 bit, comb.: bank 0's snoop buffer has room
    // snoop response channel, L1 bank 0 -> L2 bank 0 (document), one answer per snoop
    output wire                             l1d_ans_valid_b0,        // 1 bit: port 0 offers a snoop answer (held until taken)
    output wire [L2_ANS_PACKET_WIDTH-1:0]   l1d_ans_data_b0,         // L2_ANS_PACKET_WIDTH = 516 bits: data 512 | dirty | SID 3
    input  wire                             l1d_ans_ready_b0,        // 1 bit: L2 bank 0 takes the answer
    // ---- L2 BANK PORT 1 (cache bank 1, address[7:6] = 1): the same pins as port 0 ----
    output wire                             l1_dcache_req_valid_b1,  // 1 bit: port 1 offers a request packet
    output wire [L2_REQ_PACKET_WIDTH-1:0]   l1_dcache_req_b1,        // 588 bits: L1 request packet (registered)
    output wire                             l1_dcache_req_nc_b1,     // 1 bit, side pin: non-cacheable
    output wire [LINE_BYTES-1:0]            l1_dcache_req_mask_b1,   // 64 bits, side pin: byte mask
    input  wire                             s0_dcache_req_ready_b1,  // 1 bit: L2 bank 1 takes the request
    input  wire                             l1d_rsp_valid_b1,        // 1 bit: L2 bank 1 offers a response packet
    input  wire [L2_RSP_PACKET_WIDTH-1:0]   l1d_rsp_data_b1,         // 522 bits: L1 response packet
    input  wire                             l1d_rsp_err_b1,          // 1 bit, side pin: the response is an error
    output wire                             l1d_rsp_ready_b1,        // 1 bit, comb. from flops: bank 1's port takes the response
    input  wire                             l1d_snp_valid_b1,        // 1 bit: L2 bank 1 offers a snoop request
    input  wire [L2_SNP_PACKET_WIDTH-1:0]   l1d_snp_data_b1,         // 65 bits: snoop request packet
    output wire                             l1d_snp_ready_b1,        // 1 bit, comb.: bank 1's snoop buffer has room
    output wire                             l1d_ans_valid_b1,        // 1 bit: port 1 offers a snoop answer
    output wire [L2_ANS_PACKET_WIDTH-1:0]   l1d_ans_data_b1,         // 516 bits: snoop answer packet
    input  wire                             l1d_ans_ready_b1,        // 1 bit: L2 bank 1 takes the answer
    // ---- L2 BANK PORT 2 (cache bank 2, address[7:6] = 2): the same pins as port 0 ----
    output wire                             l1_dcache_req_valid_b2,  // 1 bit: port 2 offers a request packet
    output wire [L2_REQ_PACKET_WIDTH-1:0]   l1_dcache_req_b2,        // 588 bits: L1 request packet (registered)
    output wire                             l1_dcache_req_nc_b2,     // 1 bit, side pin: non-cacheable
    output wire [LINE_BYTES-1:0]            l1_dcache_req_mask_b2,   // 64 bits, side pin: byte mask
    input  wire                             s0_dcache_req_ready_b2,  // 1 bit: L2 bank 2 takes the request
    input  wire                             l1d_rsp_valid_b2,        // 1 bit: L2 bank 2 offers a response packet
    input  wire [L2_RSP_PACKET_WIDTH-1:0]   l1d_rsp_data_b2,         // 522 bits: L1 response packet
    input  wire                             l1d_rsp_err_b2,          // 1 bit, side pin: the response is an error
    output wire                             l1d_rsp_ready_b2,        // 1 bit, comb. from flops: bank 2's port takes the response
    input  wire                             l1d_snp_valid_b2,        // 1 bit: L2 bank 2 offers a snoop request
    input  wire [L2_SNP_PACKET_WIDTH-1:0]   l1d_snp_data_b2,         // 65 bits: snoop request packet
    output wire                             l1d_snp_ready_b2,        // 1 bit, comb.: bank 2's snoop buffer has room
    output wire                             l1d_ans_valid_b2,        // 1 bit: port 2 offers a snoop answer
    output wire [L2_ANS_PACKET_WIDTH-1:0]   l1d_ans_data_b2,         // 516 bits: snoop answer packet
    input  wire                             l1d_ans_ready_b2,        // 1 bit: L2 bank 2 takes the answer
    // ---- L2 BANK PORT 3 (cache bank 3, address[7:6] = 3): the same pins as port 0 ----
    output wire                             l1_dcache_req_valid_b3,  // 1 bit: port 3 offers a request packet
    output wire [L2_REQ_PACKET_WIDTH-1:0]   l1_dcache_req_b3,        // 588 bits: L1 request packet (registered)
    output wire                             l1_dcache_req_nc_b3,     // 1 bit, side pin: non-cacheable
    output wire [LINE_BYTES-1:0]            l1_dcache_req_mask_b3,   // 64 bits, side pin: byte mask
    input  wire                             s0_dcache_req_ready_b3,  // 1 bit: L2 bank 3 takes the request
    input  wire                             l1d_rsp_valid_b3,        // 1 bit: L2 bank 3 offers a response packet
    input  wire [L2_RSP_PACKET_WIDTH-1:0]   l1d_rsp_data_b3,         // 522 bits: L1 response packet
    input  wire                             l1d_rsp_err_b3,          // 1 bit, side pin: the response is an error
    output wire                             l1d_rsp_ready_b3,        // 1 bit, comb. from flops: bank 3's port takes the response
    input  wire                             l1d_snp_valid_b3,        // 1 bit: L2 bank 3 offers a snoop request
    input  wire [L2_SNP_PACKET_WIDTH-1:0]   l1d_snp_data_b3,         // 65 bits: snoop request packet
    output wire                             l1d_snp_ready_b3,        // 1 bit, comb.: bank 3's snoop buffer has room
    output wire                             l1d_ans_valid_b3,        // 1 bit: port 3 offers a snoop answer
    output wire [L2_ANS_PACKET_WIDTH-1:0]   l1d_ans_data_b3,         // 516 bits: snoop answer packet
    input  wire                             l1d_ans_ready_b3         // 1 bit: L2 bank 3 takes the answer
);

    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"

    // BANKS = number of banks
    localparam BANKS = NUM_BANKS;
    localparam TRAIN_TRIPLE_WIDTH = $clog2(`L1D_PF_PAGE_BYTES) + 2;   // 2g5-5: 3 x the stride prefetcher's page offset, 12 + 2 = 14 bits

    // ======================================================================
    // L2 BANK PORT PINS <-> FLAT BUSES (pure wiring, no gate). The named per-bank pins (_b0 .. _b3) are packed into
    // flat buses with bank b at bit [b] (1-bit channel) or bits [b*W +: W] (W-bit packet): concatenation {b3, b2, b1, b0}
    // puts _b0 in the lowest slice. The generate loops below (g_snoop_control, g_l2_port) index these buses by bank
    // exactly as they indexed the old flat pins, so bank b's named pin carries the same bits as the old slice.
    // Written for NUM_BANKS = BANKS = 4 (four named pins per channel).
    // Example: l1_dcache_req_b2 = l2_req_packet_bus[2*588 +: 588] = bits [1763:1176].
    // ======================================================================
    // L1 request channel (L1 -> L2)
    wire [BANKS-1:0]                     l2_req_valid_bus;    // BANKS = 4 bits: port b offers a request (from g_l2_port[b])
    wire [BANKS*L2_REQ_PACKET_WIDTH-1:0] l2_req_packet_bus;   // 4*588 = 2352 bits: port b's request packet at [b*588 +: 588]
    wire [BANKS-1:0]                     l2_req_nc_bus;       // 4 bits: port b's request is non-cacheable
    wire [BANKS*LINE_BYTES-1:0]          l2_req_mask_bus;     // 4*64 = 256 bits: port b's byte mask at [b*64 +: 64]
    wire [BANKS-1:0]                     l2_req_ready_bus;    // 4 bits: L2 bank b takes port b's request
    // L1 response channel (L2 -> L1)
    wire [BANKS-1:0]                     l2_rsp_valid_bus;    // 4 bits: L2 bank b offers a response
    wire [BANKS*L2_RSP_PACKET_WIDTH-1:0] l2_rsp_packet_bus;   // 4*522 = 2088 bits: port b's response packet at [b*522 +: 522]
    wire [BANKS-1:0]                     l2_rsp_err_bus;      // 4 bits: port b's response is an error
    wire [BANKS-1:0]                     l2_rsp_ready_bus;    // 4 bits: bank b's port takes the response (from g_l2_port[b])
    // snoop request channel (L2 -> L1)
    wire [BANKS-1:0]                     l2_snp_valid_bus;    // 4 bits: L2 bank b offers a snoop
    wire [BANKS*L2_SNP_PACKET_WIDTH-1:0] l2_snp_packet_bus;   // 4*65 = 260 bits: port b's snoop packet at [b*65 +: 65]
    wire [BANKS-1:0]                     l2_snp_ready_bus;    // 4 bits: bank b's snoop buffer has room (from g_snoop_control[b])
    // snoop response channel (L1 -> L2)
    wire [BANKS-1:0]                     l2_ans_valid_bus;    // 4 bits: port b offers a snoop answer (from g_snoop_control[b])
    wire [BANKS*L2_ANS_PACKET_WIDTH-1:0] l2_ans_packet_bus;   // 4*516 = 2064 bits: port b's answer packet at [b*516 +: 516]
    wire [BANKS-1:0]                     l2_ans_ready_bus;    // 4 bits: L2 bank b takes the answer

    // inputs: pack the named pins, bank 0 in the lowest slice
    assign l2_req_ready_bus  = {s0_dcache_req_ready_b3, s0_dcache_req_ready_b2, s0_dcache_req_ready_b1, s0_dcache_req_ready_b0};
    assign l2_rsp_valid_bus  = {l1d_rsp_valid_b3, l1d_rsp_valid_b2, l1d_rsp_valid_b1, l1d_rsp_valid_b0};
    assign l2_rsp_packet_bus = {l1d_rsp_data_b3, l1d_rsp_data_b2, l1d_rsp_data_b1, l1d_rsp_data_b0};   // 4 x 522 bits
    assign l2_rsp_err_bus    = {l1d_rsp_err_b3, l1d_rsp_err_b2, l1d_rsp_err_b1, l1d_rsp_err_b0};
    assign l2_snp_valid_bus  = {l1d_snp_valid_b3, l1d_snp_valid_b2, l1d_snp_valid_b1, l1d_snp_valid_b0};
    assign l2_snp_packet_bus = {l1d_snp_data_b3, l1d_snp_data_b2, l1d_snp_data_b1, l1d_snp_data_b0};   // 4 x 65 bits
    assign l2_ans_ready_bus  = {l1d_ans_ready_b3, l1d_ans_ready_b2, l1d_ans_ready_b1, l1d_ans_ready_b0};
    // outputs: unpack the buses, bank 0 = the lowest slice
    assign {l1_dcache_req_valid_b3, l1_dcache_req_valid_b2, l1_dcache_req_valid_b1, l1_dcache_req_valid_b0} = l2_req_valid_bus;
    assign {l1_dcache_req_b3, l1_dcache_req_b2, l1_dcache_req_b1, l1_dcache_req_b0}                         = l2_req_packet_bus;   // 4 x 588 bits
    assign {l1_dcache_req_nc_b3, l1_dcache_req_nc_b2, l1_dcache_req_nc_b1, l1_dcache_req_nc_b0}             = l2_req_nc_bus;
    assign {l1_dcache_req_mask_b3, l1_dcache_req_mask_b2, l1_dcache_req_mask_b1, l1_dcache_req_mask_b0}     = l2_req_mask_bus;     // 4 x 64 bits
    assign {l1d_rsp_ready_b3, l1d_rsp_ready_b2, l1d_rsp_ready_b1, l1d_rsp_ready_b0}                         = l2_rsp_ready_bus;
    assign {l1d_snp_ready_b3, l1d_snp_ready_b2, l1d_snp_ready_b1, l1d_snp_ready_b0}                         = l2_snp_ready_bus;
    assign {l1d_ans_valid_b3, l1d_ans_valid_b2, l1d_ans_valid_b1, l1d_ans_valid_b0}                         = l2_ans_valid_bus;
    assign {l1d_ans_data_b3, l1d_ans_data_b2, l1d_ans_data_b1, l1d_ans_data_b0}                             = l2_ans_packet_bus;   // 4 x 516 bits

    // ======================================================================
    // REQUEST PACKETS: every port builds its own request packet from its pins:
    //   | line | port | amo_operation | seq | amo | rd_wr | cacheable | size | master_id | idx | addr | data |   (field positions: l1d_fields.vh)
    // The port number is put into the packet, travels through the bank / MSHR / NC queue with the request and comes back in
    // the answer, where it picks the response port (u_rsp_merge_0 .. u_rsp_merge_3 below).
    //   ports 0 / 1: amo = is_lr (an LR), never a write, never an AMO;
    //   port 2: always a write (store, SC, AMO: rd_wr = 1), amo = is_sc | is_amo, seq = is_amo (the atomic is an AMO);
    //   port 3: line = 1 (whole line), rd_wr = cpu_request_is_write_3, never atomic, cacheable forced to 1 (PO-6), size field all ones,
    //           data field 0 (the bank puts the number of the vector data place there); its 512-bit line goes beside the packet.
    // amo / seq / amo_operation are 0 when atomics are not built (HAS_AMO = 0).
    // Example: port 2 AMO_ADD on 0x1C0 -> req_packet_2 = {1'b0, 2'd2, AMO_ADD, 1, 1, 1, cpu_request_cacheable_2, size, mid, idx, 0x1C0, data}
    // cache_v6: the two top bits (REQ_PF_UNIQUE_BIT, REQ_PF_BIT) are 0 for every pins request (a prefetch op is made inside the bank).
    // ======================================================================
    wire [1:0]        no_pf_bits   = 2'b00;                                             // {REQ_PF_UNIQUE_BIT, REQ_PF_BIT} of a pins request
    wire              is_lr_0         = (HAS_AMO != 0) && cpu_request_is_lr_0;                    // port 0 request is an LR (built)
    wire              is_lr_1         = (HAS_AMO != 0) && cpu_request_is_lr_1;                    // port 1 request is an LR (built)
    wire              is_atomic_2     = (HAS_AMO != 0) && (cpu_request_is_sc_2 || cpu_request_is_amo_2);  // port 2 request is an SC or AMO (built)
    wire              is_amo_2        = is_atomic_2 && cpu_request_is_amo_2;                         // port 2 request is an AMO
    wire [AMO_OPERATION_WIDTH-1:0] amo_operation_2    = is_amo_2 ? cpu_request_amo_operation_2[AMO_OPERATION_WIDTH-1:0] : {AMO_OPERATION_WIDTH{1'b0}};   // its operation, AMO_OPERATION_WIDTH = 4 bits
    wire              req_valid_0  = cpu_request_valid_0;                                      // port 0 request this cycle
    wire              req_valid_1  = cpu_request_valid_1;                                      // port 1 request this cycle
    wire              req_valid_2  = cpu_request_valid_2;                                      // port 2 request this cycle
    wire              req_valid_3  = (HAS_VPU != 0) && cpu_request_valid_3;                    // port 3 request this cycle (only with a VPU)
    wire [REQ_WIDTH-1:0]  req_packet_0 = {no_pf_bits, 1'b0, 2'd0, {AMO_OPERATION_WIDTH{1'b0}}, 1'b0, is_lr_0, 1'b0, cpu_request_cacheable_0,   // port 0 packet, REQ_WIDTH = 148 bits
                                      cpu_request_size_0, cpu_request_master_id_0, cpu_request_rob_index_0, cpu_request_addr_0,
                                      {WRITE_DATA_WIDTH{1'b0}}};
    wire [REQ_WIDTH-1:0]  req_packet_1 = {no_pf_bits, 1'b0, 2'd1, {AMO_OPERATION_WIDTH{1'b0}}, 1'b0, is_lr_1, 1'b0, cpu_request_cacheable_1,   // port 1 packet, 148 bits
                                      cpu_request_size_1, cpu_request_master_id_1, cpu_request_rob_index_1, cpu_request_addr_1,
                                      {WRITE_DATA_WIDTH{1'b0}}};
    wire [REQ_WIDTH-1:0]  req_packet_2 = {no_pf_bits, 1'b0, 2'd2, amo_operation_2, is_amo_2, is_atomic_2, 1'b1, cpu_request_cacheable_2,      // port 2 packet, 148 bits
                                      cpu_request_size_2, cpu_request_master_id_2, cpu_request_rob_index_2, cpu_request_addr_2,
                                      cpu_request_store_data_2};
    wire [REQ_WIDTH-1:0]  req_packet_3 = {no_pf_bits, 1'b1, 2'd3, {AMO_OPERATION_WIDTH{1'b0}}, 1'b0, 1'b0, cpu_request_is_write_3, 1'b1,     // port 3 packet, 148 bits
                                      {ACCESS_SIZE_WIDTH{1'b1}}, cpu_request_master_id_3, cpu_request_rob_index_3, cpu_request_addr_3,
                                      {WRITE_DATA_WIDTH{1'b0}}};

    // ---- simulation checks: exactly 4 ports; the port 3 request rules (address aligned; non-cacheable vector not built) ----

    // ======================================================================
    // PORT FRONT (l1d_port_front, cache_v6, PLAN_v6.md 4.5): decodes the bank of every port's request and sends it to that
    // bank's tracker in the arrival cycle (bank_arrival_request_N: port N's pins request is for bank b and nothing older
    // waits for b). A request the tracker cannot take (no free entry) waits in its port's skid (2 places per port); one
    // l1d_bank_order per bank keeps the arrival order and DRAINS the oldest waiting request into the bank (bank_drain_*)
    // one per cycle. The room rule is computed from the banks' flops (tracker free count, vector data place) on both sides:
    // no grant comes back from a bank to the front (rule T-1).
    // ======================================================================
    wire [BANKS-1:0]           bank_arrival_request_0;        // per bank: port 0's pins request is for it (ring empty), 4 bits
    wire [BANKS-1:0]           bank_arrival_request_1;        // ... port 1
    wire [BANKS-1:0]           bank_arrival_request_2;        // ... port 2
    wire [BANKS-1:0]           bank_arrival_request_3;        // ... port 3
    wire [BANKS-1:0]           bank_drain_request;            // per bank: the oldest skidded request for it asks for an entry, 4 bits
    wire [BANKS*REQ_WIDTH-1:0]     bank_drain_packet;            // per bank: its packet, 4*148 = 592 bits
    wire [BANKS*PC_WIDTH-1:0]      bank_drain_pc;             // per bank: its PC, 4*64 bits
    wire [BANKS*LINE_WIDTH-1:0]    bank_arrival_line_data;         // per bank: the line of an arriving vector store, 4*512 bits
    wire [BANKS-1:0]           bank_arrival_allocated_0;      // per bank: the tracker took port 0's arrival (front check), 4 bits
    wire [BANKS-1:0]           bank_arrival_allocated_1;      // ... port 1
    wire [BANKS-1:0]           bank_arrival_allocated_2;      // ... port 2
    wire [BANKS-1:0]           bank_arrival_allocated_3;      // ... port 3
    wire [BANKS-1:0]           bank_drain_allocated;          // per bank: the tracker took the drained request (front check), 4 bits
    wire [BANKS*TRACKER_FREE_CNT_WIDTH-1:0] bank_tracker_free_count;         // per bank: free tracker entries (flops), 4*4 = 16 bits
    wire [BANKS-1:0]           bank_vector_slot_available;          // per bank: a vector store data place is free, 4 bits
    wire                    port_stop_3;             // port 3 stop from the front (used only with a VPU)
    wire [PC_WIDTH-1:0]         vpu_pc_zero;                 // the VPU port has no PC pin: its PC is 0 (open item O-8), 64 bits
    assign vpu_pc_zero = {PC_WIDTH{1'b0}};

    l1d_port_front #(`L1D_PARAMS_PASS, .PORT_QUEUE_DEPTH(PORT_QUEUE_DEPTH), .HAS_LINE_PORT(HAS_VPU)) u_port_front (
        .clk                      (clk),
        .rst                      (rst),
        .port_request_valid_0     (req_valid_0),
        .port_request_valid_1     (req_valid_1),
        .port_request_valid_2     (req_valid_2),
        .port_request_valid_3     (req_valid_3),
        .port_request_packet_0    (req_packet_0),
        .port_request_packet_1    (req_packet_1),
        .port_request_packet_2    (req_packet_2),
        .port_request_packet_3    (req_packet_3),
        .port_request_pc_0        (cpu_request_pc_0),
        .port_request_pc_1        (cpu_request_pc_1),
        .port_request_pc_2        (cpu_request_pc_2),
        .port_request_pc_3        (vpu_pc_zero),
        .port_stop_0              (cpu_request_stop_0),
        .port_stop_1              (cpu_request_stop_1),
        .port_stop_2              (cpu_request_stop_2),
        .port_stop_3              (port_stop_3),
        .port_request_line_3      (cpu_request_line_data_3),    // the VPU line (ignored when HAS_VPU = 0)
        .bank_tracker_free_count  (bank_tracker_free_count),
        .bank_vector_slot_available  (bank_vector_slot_available),
        .bank_arrival_request_0   (bank_arrival_request_0),
        .bank_arrival_request_1   (bank_arrival_request_1),
        .bank_arrival_request_2   (bank_arrival_request_2),
        .bank_arrival_request_3   (bank_arrival_request_3),
        .bank_drain_request       (bank_drain_request),
        .bank_drain_packet        (bank_drain_packet),
        .bank_drain_pc            (bank_drain_pc),
        .bank_arrival_line_data   (bank_arrival_line_data),
        .bank_arrival_allocated_0 (bank_arrival_allocated_0),
        .bank_arrival_allocated_1 (bank_arrival_allocated_1),
        .bank_arrival_allocated_2 (bank_arrival_allocated_2),
        .bank_arrival_allocated_3 (bank_arrival_allocated_3),
        .bank_drain_allocated     (bank_drain_allocated)
    );
    // port 3 never sends without a VPU: its stop is then always 1
    assign cpu_request_stop_3 = (HAS_VPU != 0) ? port_stop_3 : 1'b1;

    // ======================================================================
    // Banks (one file, NUM_BANKS instances)
    // ======================================================================
    // ======================================================================
    // BANKS (one file, NUM_BANKS instances). The signals below are the buses between the banks and the shared units:
    //   bk_resp_*   each bank's response (carries its port number) and the credit of the bank's FIFO in every port's merger
    //   bank_reservation_event / other_bank_reservation_event_q   A2 global LR/SC reservation: LR/SC done in a bank, and 'done in another bank' back
    //   bk_rd_* bk_r_*   read requests to the AXI master and the read data / id coming back
    //   bk_wr_* bk_b_*   write requests to the AXI master and the write response coming back
    //   mt_*        flush/clean start (to all banks), the operation, and the done pulse of each bank
    //   bk_snp_* bk_snpr_*  snoops to the banks and their answers to the snoop controller
    // ======================================================================
    wire [BANKS-1:0]               bank_rsp_valid;
    wire [BANKS*RSP_WIDTH-1:0]        bank_rsp_packet;
    wire [BANKS*LINE_WIDTH-1:0]        bank_rsp_line_data;       // C-20: per bank: the line a vector load answers with, 4*512 = 2048 bits
    wire [BANKS*RSP_FREE_CNT_WIDTH-1:0]        rsp_free_by_bank_0;   // port 0 merger: free places of each bank's FIFO (bank b = bits [b*3 +: 3]), 12 bits
    wire [BANKS*RSP_FREE_CNT_WIDTH-1:0]        rsp_free_by_bank_1;   // port 1 merger, 12 bits
    wire [BANKS*RSP_FREE_CNT_WIDTH-1:0]        rsp_free_by_bank_2;   // port 2 merger, 12 bits
    wire [BANKS*RSP_FREE_CNT_WIDTH-1:0]        rsp_free_by_bank_3;   // port 3 (VPU) merger, 12 bits
    wire [BANKS*RSP_FREE_CNT_WIDTH-1:0]        rsp_free_next_by_bank_0;  // cache_v6: port 0 merger: free places after this cycle (next credit), 12 bits
    wire [BANKS*RSP_FREE_CNT_WIDTH-1:0]        rsp_free_next_by_bank_1;  // port 1, 12 bits
    wire [BANKS*RSP_FREE_CNT_WIDTH-1:0]        rsp_free_next_by_bank_2;  // port 2, 12 bits
    wire [BANKS*RSP_FREE_CNT_WIDTH-1:0]        rsp_free_next_by_bank_3;  // port 3, 12 bits
    wire [BANKS-1:0]               bank_reservation_event;       // per bank: an LR or SC completed in Stage 2 this cycle
    reg  [BANKS-1:0]               other_bank_reservation_event_q;  // per bank: an LR or SC completed in ANOTHER bank last cycle (flops)
    // cache_v6: prefetch hints to the banks, and the banks' records for the prefetch unit
    wire [BANKS-1:0]               pf_hint_valid;      // per bank: a prefetch hint, 4 bits
    wire [BANKS*LINE_ADDR_WIDTH-1:0]   pf_hint_line_addr;       // per bank: its line address, 4*58 bits
    wire [BANKS-1:0]               pf_hint_unique;     // per bank: it wants the line unique, 4 bits
    wire [BANKS-1:0]               pf_hint_ready;      // per bank: the bank's prefetch register may take a hint, 4 bits
    wire [BANKS-1:0]               bank_train_valid;     // per bank: a training record, 4 bits
    wire [BANKS*PORT_IDX_WIDTH-1:0]        bank_train_port;      // per bank: its port (unused by the unit: SMS uses bank lanes), 4*2 bits
    wire [BANKS*PC_WIDTH-1:0]          bank_train_pc;        // per bank: its PC, 4*64 bits
    wire [BANKS*ADDR_WIDTH-1:0]        bank_train_addr;      // per bank: its byte address, 4*64 bits
    wire [BANKS*TRAIN_TRIPLE_WIDTH-1:0] bank_train_triple_offset; // 2g5-5: per bank: 3 x its page offset, 4*14 bits
    wire [BANKS-1:0]               bank_train_is_store;  // per bank: store class, 4 bits
    wire [BANKS-1:0]               bank_train_miss;      // per bank: it missed, 4 bits
    wire [BANKS-1:0]               bank_train_pf_hit;    // per bank: it hit a prefetched line, 4 bits
    wire [BANKS-1:0]               bank_train_no_train;  // per bank: ignore the record, 4 bits
    wire [BANKS-1:0]               bank_evict_valid;     // per bank: a line left the array, 4 bits
    wire [BANKS*LINE_ADDR_WIDTH-1:0]   bank_evict_line_addr;      // per bank: its line address, 4*58 bits
    wire [BANKS-1:0]               bank_pf_feedback_valid;     // per bank: feedback for a hint, 4 bits
    wire [BANKS*LINE_ADDR_WIDTH-1:0]   bank_pf_feedback_line_addr;      // per bank: its line address, 4*58 bits
    wire [BANKS*2-1:0]             bank_pf_feedback_result;    // per bank: PF_FB_*, 4*2 bits
    wire [BANKS-1:0]               bank_ecc_correctable;          // per bank: a scrub was written (pulse), 4 bits
    wire [BANKS-1:0]               bank_ecc_uncorrectable;          // per bank: an uncorrectable error was seen (pulse), 4 bits

    // ======================================================================
    // FRONT TRAINING RECORDS (L1D_PF_TRAIN_FRONT, 2026-12-03): what the LSU hands to the cache on ports 0..2, straight from
    // the pins (the prefetch unit registers them first). A request trains when it is cacheable, from the LSU (master id
    // MASTER_ID_LSU) and not an LR / SC / AMO: the same rule as the bank's train_no_train. Port 2 is the store port. The VPU
    // port has no PC and does not train (as before). Read by the prefetch unit only when L1D_PF_TRAIN_FRONT = 1; with the
    // default 0, or HAS_PF = 0, nothing reads them.
    // ======================================================================
    localparam FRONT_TRAIN_PORTS = 3;                                       // 3: ports 0..2 carry a PC
    wire [FRONT_TRAIN_PORTS-1:0]            front_train_valid;  // per port 0..2: a trainable request this cycle, 3 bits
    wire [FRONT_TRAIN_PORTS*PC_WIDTH-1:0]   front_train_pc;     // per port: its instruction PC, 3*64 bits
    wire [FRONT_TRAIN_PORTS*ADDR_WIDTH-1:0] front_train_addr;   // per port: its byte address, 3*64 bits
    wire [FRONT_TRAIN_PORTS-1:0]            front_train_store;  // per port: store (port 2 only), 3 bits
    assign front_train_valid[0] = cpu_request_valid_0 && cpu_request_cacheable_0 && !is_lr_0
                                  && (cpu_request_master_id_0 == MASTER_ID_LSU);       // port 0 load trains
    assign front_train_valid[1] = cpu_request_valid_1 && cpu_request_cacheable_1 && !is_lr_1
                                  && (cpu_request_master_id_1 == MASTER_ID_LSU);       // port 1 load trains
    assign front_train_valid[2] = cpu_request_valid_2 && cpu_request_cacheable_2 && !is_atomic_2
                                  && (cpu_request_master_id_2 == MASTER_ID_LSU);       // port 2 store trains
    assign front_train_pc    = {cpu_request_pc_2, cpu_request_pc_1, cpu_request_pc_0};       // port p at [p*64 +: 64]
    assign front_train_addr  = {cpu_request_addr_2, cpu_request_addr_1, cpu_request_addr_0}; // port p at [p*64 +: 64]
    assign front_train_store = 3'b100;                                                       // only port 2 stores

    wire [BANKS-1:0]               bank_read_req_valid, bank_read_req_ready, bank_read_req_non_cacheable, bank_read_req_unique;
    wire [BANKS*AXI_ADDR_WIDTH-1:0]    bank_read_req_addr;
    wire [BANKS*8-1:0]             bank_read_req_burst_len;
    wire [BANKS*3-1:0]             bank_read_req_size;
    wire [BANKS*AXI_SUB_ID_WIDTH-1:0]   bank_read_req_sub_id;
    // four L2 bank ports: the answer side is per bank too (was one shared beat bus with one valid per bank)
    wire [BANKS-1:0]               bank_read_data_valid;          // per bank: a read beat for it, 4 bits
    wire [BANKS*AXI_SUB_ID_WIDTH-1:0] bank_read_data_sub_id;      // per bank: MSHR entry / NC place, 4*2 bits
    wire [BANKS-1:0]               bank_read_data_non_cacheable;  // per bank: the beat answers an NC read, 4 bits
    wire [BANKS-1:0]               bank_read_data_last;           // per bank: last beat, 4 bits
    wire [BANKS-1:0]               bank_read_data_error;          // per bank: the answer came with an error, 4 bits
    wire [BANKS-1:0]               bank_read_data_shared;         // per bank: install S, 4 bits
    wire [BANKS-1:0]               bank_read_data_dirty;          // per bank: granted UD (PD = 1): install M, 4 bits
    wire [BANKS*AXI_DATA_WIDTH-1:0] bank_read_data;               // per bank: the beat, 4*128 bits

    wire [BANKS-1:0]               bank_write_req_valid, bank_write_req_ready, bank_write_req_non_cacheable;
    wire [BANKS*AXI_ADDR_WIDTH-1:0]    bank_write_req_addr;
    wire [BANKS*8-1:0]             bank_write_req_burst_len;
    wire [BANKS*3-1:0]             bank_write_req_size;
    wire [BANKS*AXI_SUB_ID_WIDTH-1:0]   bank_write_req_sub_id;
    wire [BANKS*LINE_WIDTH-1:0]        bank_write_req_data;
    wire [BANKS*AXI_STROBE_WIDTH-1:0]    bank_write_req_strobe;
    wire [BANKS-1:0]               bank_write_rsp_valid;          // per bank: a write answer, 4 bits
    wire [BANKS*AXI_SUB_ID_WIDTH-1:0] bank_write_rsp_sub_id;      // per bank: victim slot / NC place, 4*2 bits
    wire [BANKS-1:0]               bank_write_rsp_non_cacheable;  // per bank: answer of an NC write, 4 bits
    wire [BANKS-1:0]               bank_write_rsp_error;          // per bank: the answer came with an error, 4 bits

    reg                         maintenance_start_q;      // pulse to every bank
    reg                         maintenance_operation_q;         // MAINTENANCE_CLEAN / MAINTENANCE_FLUSH
    wire [BANKS-1:0]               bank_maintenance_done;       // pulse from each bank
    wire [BANKS-1:0]               bank_amo_lock_timeout;   // AMO lock time-out pulse from each bank (reserved, always 0; unread since step 4)
    wire [BANKS-1:0]               l2_error_pulse;        // per L2 bank port: one-cycle pulse, an answer came with l1d_rsp_err_bN = 1, 4 bits
    wire [BANKS-1:0]               bank_refill_handover_busy;   // cache_v5: BANKS = 4 bits: bank b's L2 port copy is handing a line to it (hold its snoops)

    wire [BANKS-1:0]               bank_snoop_valid, bank_snoop_ready;   // per bank: snoop for it / its snoop buffer has room
    wire [BANKS*LINE_ADDR_WIDTH-1:0] bank_snoop_line_addr;    // per bank: line address of its snoop, 4*58 bits
    wire [BANKS-1:0]               bank_snoop_invalidate;     // per bank: 1 = invalidate, 0 = downgrade
    wire [BANKS-1:0]               bank_snoop_response_valid;
    wire [BANKS*SNP_RSP_WIDTH-1:0]        bank_snoop_response_packet;
    wire [BANKS*SNP_RSP_FREE_CNT_WIDTH-1:0]    bank_snoop_response_fifo_free;

    // bank b: all its buses are slices of the wide signals (bk_xxx[b*W +: W]); with four L2 bank ports the snoop and
    // L2 answer buses are per bank too (bank_snoop_line_addr, bank_read_data ...); only the request packets of the
    // CPU ports, the maintenance start and the PCs are shared
    genvar bank_idx;
    generate
        for (bank_idx = 0; bank_idx < BANKS; bank_idx = bank_idx + 1) begin : g_bank
            l1d_bank #(`L1D_PARAMS_PASS, .BANK_ID(bank_idx)) u_bank (
                .clk                          (clk),
                .rst                          (rst),
                // cache_v6: the arrivals of the four ports (pins packets, bank selected by the front) and the drained request
                .arrival_request_0            (bank_arrival_request_0[bank_idx]),
                .arrival_request_1            (bank_arrival_request_1[bank_idx]),
                .arrival_request_2            (bank_arrival_request_2[bank_idx]),
                .arrival_request_3            (bank_arrival_request_3[bank_idx]),
                .arrival_packet_0             (req_packet_0),
                .arrival_packet_1             (req_packet_1),
                .arrival_packet_2             (req_packet_2),
                .arrival_packet_3             (req_packet_3),
                .arrival_pc_0                 (cpu_request_pc_0),
                .arrival_pc_1                 (cpu_request_pc_1),
                .arrival_pc_2                 (cpu_request_pc_2),
                .arrival_pc_3                 (vpu_pc_zero),
                .drain_request                (bank_drain_request[bank_idx]),
                .drain_packet                 (bank_drain_packet[bank_idx*REQ_WIDTH +: REQ_WIDTH]),
                .drain_pc                     (bank_drain_pc[bank_idx*PC_WIDTH +: PC_WIDTH]),
                .arrival_allocated_0          (bank_arrival_allocated_0[bank_idx]),
                .arrival_allocated_1          (bank_arrival_allocated_1[bank_idx]),
                .arrival_allocated_2          (bank_arrival_allocated_2[bank_idx]),
                .arrival_allocated_3          (bank_arrival_allocated_3[bank_idx]),
                .drain_allocated              (bank_drain_allocated[bank_idx]),
                .tracker_free_cnt         (bank_tracker_free_count[bank_idx*TRACKER_FREE_CNT_WIDTH +: TRACKER_FREE_CNT_WIDTH]),
                .vector_slot_available           (bank_vector_slot_available[bank_idx]),
                .lsu_request_line_data        (bank_arrival_line_data[bank_idx*LINE_WIDTH +: LINE_WIDTH]),      // C-20: vector store line at the bank door
                .lsu_response_valid           (bank_rsp_valid[bank_idx]),
                .lsu_response_packet          (bank_rsp_packet[bank_idx*RSP_WIDTH +: RSP_WIDTH]),
                .lsu_response_line_data       (bank_rsp_line_data[bank_idx*LINE_WIDTH +: LINE_WIDTH]),        // C-20: vector load line beside the answer
                .lsu_response_fifo_free_0     (rsp_free_by_bank_0[bank_idx*RSP_FREE_CNT_WIDTH +: RSP_FREE_CNT_WIDTH]),   // this bank's credit in the port 0 merger
                .lsu_response_fifo_free_1     (rsp_free_by_bank_1[bank_idx*RSP_FREE_CNT_WIDTH +: RSP_FREE_CNT_WIDTH]),   // ... port 1
                .lsu_response_fifo_free_2     (rsp_free_by_bank_2[bank_idx*RSP_FREE_CNT_WIDTH +: RSP_FREE_CNT_WIDTH]),   // ... port 2
                .lsu_response_fifo_free_3     (rsp_free_by_bank_3[bank_idx*RSP_FREE_CNT_WIDTH +: RSP_FREE_CNT_WIDTH]),   // ... port 3
                .lsu_response_fifo_free_next_0 (rsp_free_next_by_bank_0[bank_idx*RSP_FREE_CNT_WIDTH +: RSP_FREE_CNT_WIDTH]),   // the same after this cycle
                .lsu_response_fifo_free_next_1 (rsp_free_next_by_bank_1[bank_idx*RSP_FREE_CNT_WIDTH +: RSP_FREE_CNT_WIDTH]),
                .lsu_response_fifo_free_next_2 (rsp_free_next_by_bank_2[bank_idx*RSP_FREE_CNT_WIDTH +: RSP_FREE_CNT_WIDTH]),
                .lsu_response_fifo_free_next_3 (rsp_free_next_by_bank_3[bank_idx*RSP_FREE_CNT_WIDTH +: RSP_FREE_CNT_WIDTH]),
                .snoop_request_valid          (bank_snoop_valid[bank_idx]),
                .snoop_request_line_addr      (bank_snoop_line_addr[bank_idx*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH]),
                .snoop_request_invalidate     (bank_snoop_invalidate[bank_idx]),
                .snoop_request_ready          (bank_snoop_ready[bank_idx]),
                .snoop_response_valid         (bank_snoop_response_valid[bank_idx]),
                .snoop_response_packet        (bank_snoop_response_packet[bank_idx*SNP_RSP_WIDTH +: SNP_RSP_WIDTH]),
                .snoop_response_fifo_free     (bank_snoop_response_fifo_free[bank_idx*SNP_RSP_FREE_CNT_WIDTH +: SNP_RSP_FREE_CNT_WIDTH]),
                .prefetch_request_valid       (pf_hint_valid[bank_idx]),
                .prefetch_request_line_addr   (pf_hint_line_addr[bank_idx*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH]),
                .prefetch_request_unique      (pf_hint_unique[bank_idx]),
                .prefetch_request_ready       (pf_hint_ready[bank_idx]),
                .axi_read_req_valid           (bank_read_req_valid[bank_idx]),
                .axi_read_req_ready           (bank_read_req_ready[bank_idx]),
                .axi_read_req_addr            (bank_read_req_addr[bank_idx*AXI_ADDR_WIDTH +: AXI_ADDR_WIDTH]),
                .axi_read_req_burst_len       (bank_read_req_burst_len[bank_idx*8 +: 8]),
                .axi_read_req_size            (bank_read_req_size[bank_idx*3 +: 3]),
                .axi_read_req_sub_id          (bank_read_req_sub_id[bank_idx*AXI_SUB_ID_WIDTH +: AXI_SUB_ID_WIDTH]),
                .axi_read_req_non_cacheable   (bank_read_req_non_cacheable[bank_idx]),
                .axi_read_req_unique          (bank_read_req_unique[bank_idx]),
                .axi_read_data_valid          (bank_read_data_valid[bank_idx]),
                .axi_read_data_sub_id         (bank_read_data_sub_id[bank_idx*AXI_SUB_ID_WIDTH +: AXI_SUB_ID_WIDTH]),
                .axi_read_data_non_cacheable  (bank_read_data_non_cacheable[bank_idx]),
                .axi_read_data                (bank_read_data[bank_idx*AXI_DATA_WIDTH +: AXI_DATA_WIDTH]),
                .axi_read_data_last           (bank_read_data_last[bank_idx]),
                .axi_read_data_error          (bank_read_data_error[bank_idx]),
                .axi_read_data_shared         (bank_read_data_shared[bank_idx]),
                .axi_read_data_dirty          (bank_read_data_dirty[bank_idx]),          // cache_v7: install M (UD granted)
                .axi_write_req_valid          (bank_write_req_valid[bank_idx]),
                .axi_write_req_ready          (bank_write_req_ready[bank_idx]),
                .axi_write_req_addr           (bank_write_req_addr[bank_idx*AXI_ADDR_WIDTH +: AXI_ADDR_WIDTH]),
                .axi_write_req_burst_len      (bank_write_req_burst_len[bank_idx*8 +: 8]),
                .axi_write_req_size           (bank_write_req_size[bank_idx*3 +: 3]),
                .axi_write_req_sub_id         (bank_write_req_sub_id[bank_idx*AXI_SUB_ID_WIDTH +: AXI_SUB_ID_WIDTH]),
                .axi_write_req_non_cacheable  (bank_write_req_non_cacheable[bank_idx]),
                .axi_write_req_data           (bank_write_req_data[bank_idx*LINE_WIDTH +: LINE_WIDTH]),
                .axi_write_req_strobe         (bank_write_req_strobe[bank_idx*AXI_STROBE_WIDTH +: AXI_STROBE_WIDTH]),
                .axi_write_rsp_valid         (bank_write_rsp_valid[bank_idx]),
                .axi_write_rsp_sub_id        (bank_write_rsp_sub_id[bank_idx*AXI_SUB_ID_WIDTH +: AXI_SUB_ID_WIDTH]),
                .axi_write_rsp_non_cacheable (bank_write_rsp_non_cacheable[bank_idx]),
                .axi_write_rsp_error         (bank_write_rsp_error[bank_idx]),
                .refill_handover_busy         (bank_refill_handover_busy[bank_idx]),
                .maintenance_start                  (maintenance_start_q),
                .maintenance_is_flush            (maintenance_operation_q),
                .maintenance_done                   (bank_maintenance_done[bank_idx]),
                .amo_lock_timeout_pulse       (bank_amo_lock_timeout[bank_idx]),
                .reservation_event_pulse              (bank_reservation_event[bank_idx]),            // A2: LR/SC done in this bank
                .other_bank_reservation_event         (other_bank_reservation_event_q[bank_idx]),       // A2: LR/SC done in another bank last cycle
                // cache_v6: records for the prefetch unit and the ECC pulses
                .train_valid                  (bank_train_valid[bank_idx]),
                .train_port                   (bank_train_port[bank_idx*PORT_IDX_WIDTH +: PORT_IDX_WIDTH]),
                .train_pc                     (bank_train_pc[bank_idx*PC_WIDTH +: PC_WIDTH]),
                .train_addr                   (bank_train_addr[bank_idx*ADDR_WIDTH +: ADDR_WIDTH]),
                .train_triple_offset          (bank_train_triple_offset[bank_idx*TRAIN_TRIPLE_WIDTH +: TRAIN_TRIPLE_WIDTH]),
                .train_is_store               (bank_train_is_store[bank_idx]),
                .train_miss                   (bank_train_miss[bank_idx]),
                .train_pf_hit                 (bank_train_pf_hit[bank_idx]),
                .train_no_train               (bank_train_no_train[bank_idx]),
                .evict_valid                  (bank_evict_valid[bank_idx]),
                .evict_line_addr              (bank_evict_line_addr[bank_idx*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH]),
                .pf_feedback_valid                  (bank_pf_feedback_valid[bank_idx]),
                .pf_feedback_line_addr              (bank_pf_feedback_line_addr[bank_idx*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH]),
                .pf_feedback_result                 (bank_pf_feedback_result[bank_idx*2 +: 2]),
                .ecc_correctable              (bank_ecc_correctable[bank_idx]),
                .ecc_uncorrectable            (bank_ecc_uncorrectable[bank_idx])
            );
        end
    endgenerate

    // ======================================================================
    // PREFETCH UNIT (cache_v6, l1d_prefetch_unit): the stride, stream and SMS prefetchers beside the banks. Trained by the
    // banks' records, it sends at most one hint per bank per cycle into the bank's prefetch register. Without HAS_PF the
    // banks see no hints (their prefetch path stays built but idle).
    // ======================================================================
    generate
        if (HAS_PF != 0) begin : g_prefetch
            l1d_prefetch_unit #(`L1D_PARAMS_PASS) u_prefetch_unit (
                .clk              (clk),
                .rst              (rst),
                .pf_enable        (pf_enable),
                .train_valid      (bank_train_valid),
                .train_pc         (bank_train_pc),
                .train_addr       (bank_train_addr),
                .train_triple_offset (bank_train_triple_offset),
                .train_is_store   (bank_train_is_store),
                .train_miss       (bank_train_miss),
                .train_pf_hit     (bank_train_pf_hit),
                .train_no_train   (bank_train_no_train),
                .front_valid      (front_train_valid),
                .front_pc         (front_train_pc),
                .front_addr       (front_train_addr),
                .front_store      (front_train_store),
                .evict_valid      (bank_evict_valid),
                .evict_line_addr  (bank_evict_line_addr),
                .pf_feedback_valid      (bank_pf_feedback_valid),
                .pf_feedback_line_addr  (bank_pf_feedback_line_addr),
                .pf_feedback_result     (bank_pf_feedback_result),
                .pf_req_ready     (pf_hint_ready),
                .pf_req_valid     (pf_hint_valid),
                .pf_req_line_addr (pf_hint_line_addr),
                .pf_req_unique    (pf_hint_unique)
            );
        end else begin : g_no_prefetch
            assign pf_hint_valid  = {BANKS{1'b0}};
            assign pf_hint_line_addr   = {(BANKS*LINE_ADDR_WIDTH){1'b0}};
            assign pf_hint_unique = {BANKS{1'b0}};
        end
    endgenerate

    // ======================================================================
    // ECC STATUS (cache_v6): one pulse per cycle in which some bank wrote a scrub; a sticky flag for an uncorrectable error
    // ======================================================================
    always @(posedge clk) begin : ecc_status_proc
        if (rst) begin
            ecc_correctable_pulse    <= 1'b0;
            ecc_uncorrectable_sticky <= 1'b0;
        end else begin
            ecc_correctable_pulse <= |bank_ecc_correctable;
            if (|bank_ecc_uncorrectable) ecc_uncorrectable_sticky <= 1'b1;
        end
    end // always ecc_status_proc

    // ======================================================================
    // SNOOP CONTROL (four L2 bank snoop ports, D4): snoop port b goes straight to bank b. One l1d_snoop_ctrl per bank
    // (g_snoop_control[b].u_snoop_control, BANK_ID = b) keeps bank b's SID table, answer FIFO + SID FIFO and output
    // register. There is no address decode across banks and no answer merge any more.
    // L2 REQUIREMENT: a snoop on port b carries a line with address bits [7:6] (the bank field) = b (not checked).
    // Reservation / AMO / write-back interplay is inside each bank and unchanged (l1d_snoop_ctrl header).
    // ======================================================================
    // ---- cache_v7: the document snoop channels, per port. Pure wiring except the action decode (one NOR2 level). ----
    // Snoop request packet l1d_snp_data_bN (bank b = l2_snp_packet_bus[b*65 +: 65]) (MSB first): [64:5] address 60 | [4:2] SID 3 | [1:0] action 2.
    // ASSUMPTION SNP-ADDR: the 60-bit address field is PA[59:0] (the document says PA[5:0] = 0); it is zero-extended
    // to ADDR_WIDTH = 64 bits. The snoop controller and the banks use only the line address (bits above the 6 offset
    // bits), so the low 6 bits are ignored whatever they hold.
    // Action: 00 = invalidate -> snoop_request_invalidate = 1 (NOTE the polarity: code 00 means invalidate);
    //         01 = downgrade, 10 / 11 = reserved -> all taken as downgrade, snoop_request_invalidate = 0.
    // Snoop answer packet l1d_ans_data_bN (bank b = l2_ans_packet_bus[b*516 +: 516]) (MSB first): [515:4] data 512 | [3] dirty | [2:0] SID.
    // Example: L2 bank 2 snoops line 0x...0080 (bits [7:6] = 2) with SID 4, action 00 on port 2 -> bank 2 invalidates
    //          it -> l1d_ans_valid_b2 = 1, l1d_ans_data_b2 = {line or 0, dirty, 3'd4}.
    localparam L2_SNP_ACTION_LSB    = 0;                                        // 0: action field
    localparam L2_SNP_ID_LSB        = L2_SNP_ACTION_LSB + L2_SNP_ACTION_WIDTH;  // 2: SID field, 3 bits
    localparam L2_SNP_ADDR_LSB      = L2_SNP_ID_LSB + L2_SNP_ID_WIDTH;          // 5: address field, 60 bits
    localparam SNP_ADDR_PAD_WIDTH   = ADDR_WIDTH - L2_SNP_ADDR_WIDTH;           // 4: zero bits PA[63:60]
    localparam [L2_SNP_ACTION_WIDTH-1:0] L2_SNP_ACTION_INVALIDATE = 0;          // 2'b00: the invalidate action
    genvar snoop_bank_idx;                                                      // loop variable: bank / snoop port
    generate
        for (snoop_bank_idx = 0; snoop_bank_idx < BANKS; snoop_bank_idx = snoop_bank_idx + 1) begin : g_snoop_control
            wire [L2_SNP_PACKET_WIDTH-1:0] snoop_packet;               // L2_SNP_PACKET_WIDTH = 65 bits: port b's snoop packet
            wire [L2_SNP_ADDR_WIDTH-1:0]   snoop_packet_addr;          // L2_SNP_ADDR_WIDTH = 60 bits: address field (PA[59:0])
            wire [L2_SNP_ACTION_WIDTH-1:0] snoop_packet_action;        // 2 bits: action field (00 invalidate, else downgrade)
            wire [ADDR_WIDTH-1:0]          snoop_request_addr;         // ADDR_WIDTH = 64 bits: snoop address, zero-extended
            wire [L2_SNP_ID_WIDTH-1:0]     snoop_request_sid;          // L2_SNP_ID_WIDTH = 3 bits: SID, returned in the answer
            wire                           snoop_request_invalidate;   // 1 = invalidate (action 00), 0 = downgrade
            wire [L2_SNP_ID_WIDTH-1:0]     snoop_response_sid;         // 3 bits: SID of the answered snoop
            wire                           snoop_response_dirty;       // the answer carries a dirty line
            wire [LINE_WIDTH-1:0]          snoop_response_data;        // LINE_WIDTH = 512 bits: the line of the answer
            // request decode: field slices, zero-extended address, action compare (the only gate: NOR2 of 2 bits)
            assign snoop_packet             = l2_snp_packet_bus[snoop_bank_idx*L2_SNP_PACKET_WIDTH +: L2_SNP_PACKET_WIDTH];
            assign snoop_packet_addr        = snoop_packet[L2_SNP_ADDR_LSB +: L2_SNP_ADDR_WIDTH];       // [64:5]
            assign snoop_packet_action      = snoop_packet[L2_SNP_ACTION_LSB +: L2_SNP_ACTION_WIDTH];   // [1:0]
            assign snoop_request_sid        = snoop_packet[L2_SNP_ID_LSB +: L2_SNP_ID_WIDTH];           // [4:2]
            assign snoop_request_addr       = {{SNP_ADDR_PAD_WIDTH{1'b0}}, snoop_packet_addr};          // 4 zeros + 60 bits
            assign snoop_request_invalidate = (snoop_packet_action == L2_SNP_ACTION_INVALIDATE);        // 00 -> 1, else 0
            // answer pack: {data, dirty, SID}, wiring only
            assign l2_ans_packet_bus[snoop_bank_idx*L2_ANS_PACKET_WIDTH +: L2_ANS_PACKET_WIDTH] =
                {snoop_response_data,    // [515:4] data 512
                 snoop_response_dirty,   // [3]     dirty
                 snoop_response_sid};    // [2:0]   SID

            l1d_snoop_ctrl #(`L1D_PARAMS_PASS, .SNP_SID_WIDTH(L2_SNP_ID_WIDTH), .BANK_ID(snoop_bank_idx)) u_snoop_control (   // SID 3 bits
                .clk                           (clk),
                .rst                           (rst),
                .snoop_request_valid           (l2_snp_valid_bus[snoop_bank_idx]),          // valid straight in
                .snoop_request_ready           (l2_snp_ready_bus[snoop_bank_idx]),          // ready straight back
                .snoop_request_sid             (snoop_request_sid),
                .snoop_request_addr            (snoop_request_addr),
                .snoop_request_invalidate      (snoop_request_invalidate),
                .bank_snoop_valid              (bank_snoop_valid[snoop_bank_idx]),
                .bank_snoop_line_addr          (bank_snoop_line_addr[snoop_bank_idx*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH]),
                .bank_snoop_invalidate         (bank_snoop_invalidate[snoop_bank_idx]),
                .bank_snoop_ready              (bank_snoop_ready[snoop_bank_idx]),
                .bank_snoop_response_valid     (bank_snoop_response_valid[snoop_bank_idx]),
                .bank_snoop_response_packet    (bank_snoop_response_packet[snoop_bank_idx*SNP_RSP_WIDTH +: SNP_RSP_WIDTH]),
                .bank_snoop_response_fifo_free (bank_snoop_response_fifo_free[snoop_bank_idx*SNP_RSP_FREE_CNT_WIDTH +: SNP_RSP_FREE_CNT_WIDTH]),
                .snoop_response_valid          (l2_ans_valid_bus[snoop_bank_idx]),          // valid straight out
                .snoop_response_ready          (l2_ans_ready_bus[snoop_bank_idx]),          // ready straight in
                .snoop_response_sid            (snoop_response_sid),
                .snoop_response_dirty          (snoop_response_dirty),
                .snoop_response_data           (snoop_response_data)
            );
        end
    endgenerate

    // ======================================================================
    // RESPONSE PORTS: every bank answer carries the number of the port that asked (RSP_PORT_LSB field). Each port has its own
    // l1d_resp_merge (u_rsp_merge_0 .. u_rsp_merge_3) with one FIFO per bank; a bank answer is pushed only into the merger of its port
    // (resp_for_port_N, one bit per bank). Each merger's free counts go back to the banks (resp_free_by_bank_N), so a bank
    // issues a request only when its port's FIFO has room (credit_q in l1d_bank_s0, from the free_next counts).
    // Example: bank 1 answers a load of port 0 -> rsp_for_port_0 = 4'b0010; the answer appears on final_r_*_0 while the
    //          other ports keep showing their own answers.
    // Port 3 (VPU, HAS_VPU = 1): its merger is 586 bits wide (EXTRA_WIDTH = LINE_WIDTH) and stores {line, answer packet with its 64-bit
    // data field set to 0}.
    // ======================================================================
    localparam VPU_ANSWER_WIDTH = RSP_WIDTH + LINE_WIDTH;             // VPU answer stored in its merger: 74 + 512 = 586 bits
    localparam [RSP_WIDTH-1:0] RSP_DATA_MASK = {{(RSP_WIDTH-WRITE_DATA_WIDTH){1'b0}}, {WRITE_DATA_WIDTH{1'b1}}} << RSP_DATA_LSB;  // the 64-bit data field
    localparam [RSP_FREE_CNT_WIDTH-1:0] RSP_FIFO_ALL_FREE = RSP_FIFO_DEPTH;   // free count of an empty response FIFO, 3 bits
    wire [BANKS-1:0]        rsp_for_port_0;            // per bank: its answer is valid and is for port 0, 4 bits
    wire [BANKS-1:0]        rsp_for_port_1;            // ... for port 1
    wire [BANKS-1:0]        rsp_for_port_2;            // ... for port 2
    wire [BANKS-1:0]        rsp_for_port_3;            // ... for port 3
    wire [BANKS*VPU_ANSWER_WIDTH-1:0] vpu_bank_rsp_packet;              // per bank: {line, packet without data} for the VPU merger, 4*586 = 2344 bits
    genvar route_bank_idx;                               // loop variable: the bank whose answer is routed
    generate
        for (route_bank_idx = 0; route_bank_idx < BANKS; route_bank_idx = route_bank_idx + 1) begin : g_rsp_route
            wire [PORT_IDX_WIDTH-1:0] answer_port = bank_rsp_packet[route_bank_idx*RSP_WIDTH + RSP_PORT_LSB +: PORT_IDX_WIDTH];   // port field of the answer, 2 bits
            assign rsp_for_port_0[route_bank_idx] = bank_rsp_valid[route_bank_idx] && (answer_port == 2'd0);
            assign rsp_for_port_1[route_bank_idx] = bank_rsp_valid[route_bank_idx] && (answer_port == 2'd1);
            assign rsp_for_port_2[route_bank_idx] = bank_rsp_valid[route_bank_idx] && (answer_port == 2'd2);
            assign rsp_for_port_3[route_bank_idx] = bank_rsp_valid[route_bank_idx] && (answer_port == 2'd3);
            assign vpu_bank_rsp_packet[route_bank_idx*VPU_ANSWER_WIDTH +: VPU_ANSWER_WIDTH] =
                {bank_rsp_line_data[route_bank_idx*LINE_WIDTH +: LINE_WIDTH], (bank_rsp_packet[route_bank_idx*RSP_WIDTH +: RSP_WIDTH] & ~RSP_DATA_MASK)};
        end
    endgenerate

    wire              merged_valid_0, merged_valid_1, merged_valid_2;   // ports 0..2: an answer is shown
    wire [RSP_WIDTH-1:0] merged_packet_0;               // port 0 answer packet, RSP_WIDTH = 74 bits
    wire [RSP_WIDTH-1:0] merged_packet_1;               // port 1 answer packet, 74 bits
    wire [RSP_WIDTH-1:0] merged_packet_2;               // port 2 answer packet, 74 bits
    l1d_resp_merge #(`L1D_PARAMS_PASS) u_rsp_merge_0 (
        .clk (clk), .rst (rst),
        .bank_response_valid (rsp_for_port_0), .bank_response_packet (bank_rsp_packet), .bank_response_fifo_free (rsp_free_by_bank_0),
        .bank_response_fifo_free_next (rsp_free_next_by_bank_0),
        .merged_response_valid (merged_valid_0), .merged_response_packet (merged_packet_0), .lsu_read_enable (lsu_response_read_enable_0)
    );
    l1d_resp_merge #(`L1D_PARAMS_PASS) u_rsp_merge_1 (
        .clk (clk), .rst (rst),
        .bank_response_valid (rsp_for_port_1), .bank_response_packet (bank_rsp_packet), .bank_response_fifo_free (rsp_free_by_bank_1),
        .bank_response_fifo_free_next (rsp_free_next_by_bank_1),
        .merged_response_valid (merged_valid_1), .merged_response_packet (merged_packet_1), .lsu_read_enable (lsu_response_read_enable_1)
    );
    l1d_resp_merge #(`L1D_PARAMS_PASS) u_rsp_merge_2 (
        .clk (clk), .rst (rst),
        .bank_response_valid (rsp_for_port_2), .bank_response_packet (bank_rsp_packet), .bank_response_fifo_free (rsp_free_by_bank_2),
        .bank_response_fifo_free_next (rsp_free_next_by_bank_2),
        .merged_response_valid (merged_valid_2), .merged_response_packet (merged_packet_2), .lsu_read_enable (lsu_response_read_enable_2)
    );
    // the port pins are fields of the merged packets (field positions: RESP_* in l1d_fields.vh)
    assign lsu_response_valid_0 = merged_valid_0;
    assign lsu_response_size_0  = merged_packet_0[RSP_SIZE_LSB +: ACCESS_SIZE_WIDTH];
    assign lsu_response_master_id_0 = merged_packet_0[RSP_MASTER_ID_LSB  +: MASTER_ID_WIDTH];
    assign lsu_response_rob_index_0       = merged_packet_0[RSP_ROB_IDX_LSB  +: ROB_IDX_WIDTH];
    assign lsu_response_data_0      = merged_packet_0[RSP_DATA_LSB +: WRITE_DATA_WIDTH];
    assign lsu_response_valid_1 = merged_valid_1;
    assign lsu_response_size_1  = merged_packet_1[RSP_SIZE_LSB +: ACCESS_SIZE_WIDTH];
    assign lsu_response_master_id_1 = merged_packet_1[RSP_MASTER_ID_LSB  +: MASTER_ID_WIDTH];
    assign lsu_response_rob_index_1       = merged_packet_1[RSP_ROB_IDX_LSB  +: ROB_IDX_WIDTH];
    assign lsu_response_data_1      = merged_packet_1[RSP_DATA_LSB +: WRITE_DATA_WIDTH];
    assign lsu_response_valid_2 = merged_valid_2;
    assign lsu_response_is_write_ack_2 = merged_packet_2[RSP_IS_WRITE_BIT];
    assign lsu_response_size_2  = merged_packet_2[RSP_SIZE_LSB +: ACCESS_SIZE_WIDTH];
    assign lsu_response_master_id_2 = merged_packet_2[RSP_MASTER_ID_LSB  +: MASTER_ID_WIDTH];
    assign lsu_response_rob_index_2       = merged_packet_2[RSP_ROB_IDX_LSB  +: ROB_IDX_WIDTH];
    assign lsu_response_data_2      = merged_packet_2[RSP_DATA_LSB +: WRITE_DATA_WIDTH];

    // port 3 (VPU): the same merger with the line on top of each answer; without a VPU there are no port 3 answers
    generate
        if (HAS_VPU != 0) begin : g_vpu_out
            wire              merged_valid_3;        // a port 3 answer is shown
            wire [VPU_ANSWER_WIDTH-1:0] merged_packet_3;       // the merged VPU answer {line, packet}, 586 bits
            l1d_resp_merge #(`L1D_PARAMS_PASS, .EXTRA_WIDTH(LINE_WIDTH)) u_rsp_merge_3 (
                .clk (clk), .rst (rst),
                .bank_response_valid (rsp_for_port_3), .bank_response_packet (vpu_bank_rsp_packet),
                .bank_response_fifo_free (rsp_free_by_bank_3),
                .bank_response_fifo_free_next (rsp_free_next_by_bank_3),
                .merged_response_valid (merged_valid_3), .merged_response_packet (merged_packet_3),
                .lsu_read_enable (lsu_response_read_enable_3)
            );
            assign lsu_response_valid_3 = merged_valid_3;
            assign lsu_response_is_write_ack_3 = merged_packet_3[RSP_IS_WRITE_BIT];
            assign lsu_response_master_id_3 = merged_packet_3[RSP_MASTER_ID_LSB +: MASTER_ID_WIDTH];
            assign lsu_response_rob_index_3       = merged_packet_3[RSP_ROB_IDX_LSB +: ROB_IDX_WIDTH];
            assign lsu_response_data_3      = merged_packet_3[RSP_WIDTH +: LINE_WIDTH];
        end else begin : g_no_vpu
            // no port 3 requests are ever sent: its answer pins are 0 and every bank sees a free port 3 FIFO
            assign rsp_free_by_bank_3                = {BANKS{RSP_FIFO_ALL_FREE}};
            assign rsp_free_next_by_bank_3           = {BANKS{RSP_FIFO_ALL_FREE}};
            assign lsu_response_valid_3 = 1'b0;
            assign lsu_response_is_write_ack_3 = 1'b0;
            assign lsu_response_master_id_3 = {MASTER_ID_WIDTH{1'b0}};
            assign lsu_response_rob_index_3       = {ROB_IDX_WIDTH{1'b0}};
            assign lsu_response_data_3      = {LINE_WIDTH{1'b0}};
        end
    endgenerate

    // ======================================================================
    // GLOBAL LR/SC RESERVATION (A2). RISC-V allows one reservation per hart. Each bank keeps its own reservation unit, so when
    // an LR or SC completes in one bank, every OTHER bank must drop its reservation. The OR of the other banks' events is
    // registered (one flop per bank) to keep this path short (GR-1); the receiving bank also blocks an SC match in that
    // cycle (l1d_reservation_unit).
    // Example: LR in bank 0 (cycle t)  ->  other_bank_reservation_event_q = 4'b1110 at t+1  ->  banks 1..3 clear their reservation.
    // ======================================================================
    integer reservation_bank_idx;                                 // loop variable: the bank whose "other bank" flag is computed
    always @(posedge clk) begin
        if (rst) other_bank_reservation_event_q <= {BANKS{1'b0}};
        else
            for (reservation_bank_idx = 0; reservation_bank_idx < BANKS; reservation_bank_idx = reservation_bank_idx + 1)
                // OR of all banks' events except bank reservation_bank_idx itself (mask out bit reservation_bank_idx)
                other_bank_reservation_event_q[reservation_bank_idx] <= |(bank_reservation_event & ~({{(BANKS-1){1'b0}}, 1'b1} << reservation_bank_idx));
    end

    // ======================================================================
    // L2 BANK PORTS (four L2 bank ports, D2 / D3): one l1d_l2_port per bank (g_l2_port[b].u_l2_port, BANK_ID = b).
    // Bank b's read / write requests go only to L2 bank port b, with port b's own 64-tid TRID pool; a response on port
    // b is always for bank b (no bank arbiter, no route bank field). No AXI in the cache. bank_refill_handover_busy[b]
    // holds bank b's snoops while its own port copy hands a line to it beat by beat (unchanged per bank).
    // Pins of port b (suffix _bN, N = b): l1_dcache_req_valid_bN, l1_dcache_req_bN, l1_dcache_req_nc_bN,
    // l1_dcache_req_mask_bN, s0_dcache_req_ready_bN, l1d_rsp_valid_bN, l1d_rsp_data_bN, l1d_rsp_err_bN,
    // l1d_rsp_ready_bN, reached through the l2_*_bus wires at slice [b] / [b*W +: W]. The MID field is L2_MASTER_ID on every port (one L1D, no per-port MID).
    // ======================================================================
    genvar l2_bank_idx;                                                         // loop variable: bank / L2 bank port
    generate
        for (l2_bank_idx = 0; l2_bank_idx < BANKS; l2_bank_idx = l2_bank_idx + 1) begin : g_l2_port
            l1d_l2_port #(`L1D_PARAMS_PASS, .L2_ADDR_WIDTH(L2_ADDR_WIDTH), .L2_PACKET_ADDR_WIDTH(L2_PACKET_ADDR_WIDTH),
                          .L2_MASTER_ID_WIDTH(L2_MASTER_ID_WIDTH), .L2_ID_WIDTH(L2_ID_WIDTH),
                          .L2_MASTER_ID(L2_MASTER_ID), .BANK_ID(l2_bank_idx)) u_l2_port (   // L2_ADDR_WIDTH = 56, packet address 64, L2_ID_WIDTH = 6, MID 01
                .clk                           (clk),
                .rst                           (rst),
                .bank_read_req_valid           (bank_read_req_valid[l2_bank_idx]),
                .bank_read_req_ready           (bank_read_req_ready[l2_bank_idx]),
                .bank_read_req_addr            (bank_read_req_addr[l2_bank_idx*AXI_ADDR_WIDTH +: AXI_ADDR_WIDTH]),
                .bank_read_req_burst_len       (bank_read_req_burst_len[l2_bank_idx*8 +: 8]),
                .bank_read_req_size            (bank_read_req_size[l2_bank_idx*3 +: 3]),
                .bank_read_req_sub_id          (bank_read_req_sub_id[l2_bank_idx*AXI_SUB_ID_WIDTH +: AXI_SUB_ID_WIDTH]),
                .bank_read_req_non_cacheable   (bank_read_req_non_cacheable[l2_bank_idx]),
                .bank_read_req_unique          (bank_read_req_unique[l2_bank_idx]),
                .bank_read_data_valid          (bank_read_data_valid[l2_bank_idx]),
                .bank_read_data_sub_id         (bank_read_data_sub_id[l2_bank_idx*AXI_SUB_ID_WIDTH +: AXI_SUB_ID_WIDTH]),
                .bank_read_data_non_cacheable  (bank_read_data_non_cacheable[l2_bank_idx]),
                .bank_read_data                (bank_read_data[l2_bank_idx*AXI_DATA_WIDTH +: AXI_DATA_WIDTH]),
                .bank_read_data_last           (bank_read_data_last[l2_bank_idx]),
                .bank_read_data_error          (bank_read_data_error[l2_bank_idx]),
                .bank_read_data_shared         (bank_read_data_shared[l2_bank_idx]),
                .bank_read_data_dirty          (bank_read_data_dirty[l2_bank_idx]),         // cache_v7: PD = 1, install M
                .bank_write_req_valid          (bank_write_req_valid[l2_bank_idx]),
                .bank_write_req_ready          (bank_write_req_ready[l2_bank_idx]),
                .bank_write_req_addr           (bank_write_req_addr[l2_bank_idx*AXI_ADDR_WIDTH +: AXI_ADDR_WIDTH]),
                .bank_write_req_burst_len      (bank_write_req_burst_len[l2_bank_idx*8 +: 8]),
                .bank_write_req_size           (bank_write_req_size[l2_bank_idx*3 +: 3]),
                .bank_write_req_sub_id         (bank_write_req_sub_id[l2_bank_idx*AXI_SUB_ID_WIDTH +: AXI_SUB_ID_WIDTH]),
                .bank_write_req_non_cacheable  (bank_write_req_non_cacheable[l2_bank_idx]),
                .bank_write_req_data           (bank_write_req_data[l2_bank_idx*LINE_WIDTH +: LINE_WIDTH]),
                .bank_write_req_strobe         (bank_write_req_strobe[l2_bank_idx*AXI_STROBE_WIDTH +: AXI_STROBE_WIDTH]),
                .bank_write_rsp_valid          (bank_write_rsp_valid[l2_bank_idx]),
                .bank_write_rsp_sub_id         (bank_write_rsp_sub_id[l2_bank_idx*AXI_SUB_ID_WIDTH +: AXI_SUB_ID_WIDTH]),
                .bank_write_rsp_non_cacheable  (bank_write_rsp_non_cacheable[l2_bank_idx]),
                .bank_write_rsp_error          (bank_write_rsp_error[l2_bank_idx]),
                .bank_refill_handover_busy     (bank_refill_handover_busy[l2_bank_idx]),
                .l2_error_pulse                (l2_error_pulse[l2_bank_idx]),
                .l1_dcache_req_valid           (l2_req_valid_bus[l2_bank_idx]),
                .s0_dcache_req_ready           (l2_req_ready_bus[l2_bank_idx]),
                .l1_dcache_req                 (l2_req_packet_bus[l2_bank_idx*L2_REQ_PACKET_WIDTH +: L2_REQ_PACKET_WIDTH]),
                .l1_dcache_req_nc              (l2_req_nc_bus[l2_bank_idx]),
                .l1_dcache_req_mask            (l2_req_mask_bus[l2_bank_idx*LINE_BYTES +: LINE_BYTES]),
                .l1d_rsp_valid                 (l2_rsp_valid_bus[l2_bank_idx]),
                .l1d_rsp_ready                 (l2_rsp_ready_bus[l2_bank_idx]),
                .l1d_rsp_data                  (l2_rsp_packet_bus[l2_bank_idx*L2_RSP_PACKET_WIDTH +: L2_RSP_PACKET_WIDTH]),
                .l1d_rsp_err                   (l2_rsp_err_bus[l2_bank_idx])
            );
        end
    endgenerate

    // sticky error flag: set by the first error answer on ANY of the four L2 bank ports (OR of the 4 port pulses,
    // one OR4 level before the flop); cleared only by reset
    always @(posedge clk) begin
        if (rst)         l2_error_sticky <= 1'b0;
        else if (|l2_error_pulse) l2_error_sticky <= 1'b1;
    end

    // Step 4 (2026-12-03, option B): the AMO lock time-out sticky register is removed. Same value as before in every cycle:
    // it was set only by |bank_amo_lock_timeout, and every bank drives that pulse as the constant 0 (l1d_reservation_unit).
    assign amo_lock_timeout_sticky = 1'b0;   // reserved: the AMO lock is retired (cache_v2_bank_pipe), never 1

    // ======================================================================
    // Flush / clean control: start every bank, pulse the completion output
    // when all banks have finished. A request while one is running is ignored;
    // flush wins if both arrive together.
    // ======================================================================
    // ======================================================================
    // FLUSH / CLEAN CONTROL: start every bank, and pulse the completion output when ALL banks have finished. A request while one
    // is running is ignored; flush wins if both arrive together.
    //   maintenance_busy_q a walk is running   maintenance_banks_done_q banks that have finished   maintenance_banks_done_now = maintenance_banks_done_q | the banks finishing this cycle
    // ======================================================================
    reg          maintenance_busy_q;
    reg [BANKS-1:0] maintenance_banks_done_q;              // banks that have finished
    wire [BANKS-1:0] maintenance_banks_done_now = maintenance_banks_done_q | bank_maintenance_done;

    always @(posedge clk) begin
        if (rst) begin
            maintenance_busy_q        <= 1'b0;
            maintenance_start_q       <= 1'b0;
            maintenance_operation_q          <= MAINTENANCE_CLEAN;
            maintenance_banks_done_q         <= {BANKS{1'b0}};
            flush_complete <= 1'b0;
            clean_complete <= 1'b0;
        end else begin
            maintenance_start_q       <= 1'b0;
            flush_complete <= 1'b0;
            clean_complete <= 1'b0;
            if (!maintenance_busy_q) begin
                if (flush_request || clean_request) begin
                    maintenance_busy_q  <= 1'b1;
                    maintenance_start_q <= 1'b1;
                    maintenance_operation_q    <= flush_request ? MAINTENANCE_FLUSH : MAINTENANCE_CLEAN;
                    maintenance_banks_done_q   <= {BANKS{1'b0}};
                end
            end else if (&maintenance_banks_done_now) begin
                maintenance_busy_q        <= 1'b0;
                maintenance_banks_done_q         <= {BANKS{1'b0}};
                flush_complete <= (maintenance_operation_q == MAINTENANCE_FLUSH);
                clean_complete <= (maintenance_operation_q == MAINTENANCE_CLEAN);
            end else begin
                maintenance_banks_done_q <= maintenance_banks_done_now;
            end
        end
    end

// ---- simulation-only trace: one entry per ROB index. Checks that an index is not reused before its response (a valid_cpu_N held for
//      more than one cycle shows up like this), reports the latency of every response, and reports any request that waits
//      L1D_DBG_WD cycles or more. ----

endmodule

`default_nettype wire
