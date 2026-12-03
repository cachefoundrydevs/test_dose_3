// ============================================================================
// l1d_mshr_entry.v  -  ONE MSHR entry: brings one line into the cache
// ============================================================================
// IN SIMPLE WORDS
//   MSHR = Miss Status Holding Register. When a request misses, somebody has to fetch the line while the pipeline
//   keeps working on other requests. One entry does that job for one line. l1d_mshr places MSHR_ENTRIES (8) of these.
//   An entry brings one line in, either as
//     - a FETCH: the line is read from memory over AXI (one INCR burst of AXI_BEATS beats), or
//     - a SWAP:  the line comes from a victim-cache slot (no memory trip) - a hit in the victim cache is swapped
//                back into the cache THROUGH an MSHR entry.
//
// THE THREE USES OF `line`  (the port is now entry_line_addr)
//   1. the MSHR LOOKUP KEY: l1d_mshr compares every busy entry's line with a missing line ("is it already coming?")
//   2. the AXI READ ADDRESS of the fetch (the line address followed by zero offset bits)
//   3. the address of the REFILL TOKEN: Priority Select grants the token and the pipeline installs this line.
//   The way is never sent to the entry: the pipeline carries it from Stage 1 (s1_way) to Stage 2 (s2_write_way) and writes
//   the line itself with the entry's line_buffer_data. The entry only learns "token held" or "install done".
//
// THE STATES   (the state machine, named E_*)
//   ENTRY_IDLE     free                                                     --allocate_valid--> ENTRY_SEND_READ_ADDR (fetch) or ENTRY_WAIT_TOKEN (swap)
//   ENTRY_SEND_READ_ADDR       fetch: send the AXI read address                         --axi_read_addr_accepted--> ENTRY_COLLECT_BEATS
//   ENTRY_COLLECT_BEATS     fetch: collect the AXI_BEATS read beats into the line buffer line_buffer_q   --last beat--> ENTRY_MERGE_STORE
//   ENTRY_MERGE_STORE    fetch: one cycle to merge the PRIMARY store's bytes into the line (the line becomes dirty)  --> ENTRY_RESPOND
//   ENTRY_RESPOND     fetch: answer the primary request (load data or store ack) = "MSHR response (2)";
//              --response_taken--> ENTRY_WAIT_TOKEN   (if a read error occurred: the entry is freed without installing; l2_error_sticky is raised at the top)
//   ENTRY_WAIT_TOKEN    ask Priority Select for a refill slot (refill_token_request = 1)    --refill_token_granted--> ENTRY_INSTALL
//   ENTRY_INSTALL  the pipeline installs the line (S1 chooses the victim, S2 writes the line)
//              S1 may HOLD the token (no victim-cache room)  --refill_token_held_by_s1--> back to ENTRY_WAIT_TOKEN
//              S2 reports the install done                    --install_done_by_s2--> ENTRY_IDLE  (entry freed, waiting requests woken)
//
//   The entry stays busy until the line is installed. A request that misses before the install therefore finds
//   the entry ("MSHR hit") and WAITS (seat state WMSHR) instead of fetching the line twice.
//   A STORE that hits an MSHR entry is NOT merged into it: its seat waits for
//   this entry's entry_freed_pulse and is retried, and then hits the installed line. Only the PRIMARY request that
//   caused the miss is merged (state ENTRY_MERGE_STORE for a store, the load data for a load).
//
// MESI (v2): the install state
//   A fetch is a UNIQUE read (ARUSER[0] = 1) when its primary request needs E / M (store, LR, SC, AMO read, AMO write).
//     fetch : M if the primary store's bytes were merged, or if any R beat carried dirty = 1 (the L2 granted UD:
//             IS0 PD1, the line arrives dirty and this cache now owns the only up-to-date copy); else E for a unique
//             read; else S if any R beat carried RUSER[0] = shared, else E. Dirty wins over shared.
//     swap  : M if the victim-cache slot was dirty, S if it was shared, else E
//   line_buffer_has_data = 1 once the line is in the buffer: a snoop on the line then waits for the install; before that
//   the snoop answers "not present" (the data has not arrived, so this cache does not own the line yet).
//
// WHAT KIND OF STATE MACHINE IS IT?
//   A Moore machine (outputs depend on the state), except ONE Mealy output: entry_freed_pulse also depends on
//   response_taken and install_done_by_s2 of the same cycle (CB-4b-2: no longer on refill_token_held_by_s1).
//
// PORTS (new name, old name, meaning)
//   allocate_valid                       (was alloc)                    take this entry for a new miss or swap
//   allocate_line_addr                   (was a_line)                   line address of the miss
//   allocate_is_swap                     (was a_swap)                   1 = swap from the victim cache, 0 = fetch from memory
//   allocate_swap_line_data              (was a_swap_data)              line data coming from the victim-cache slot
//   allocate_swap_dirty                  (was a_swap_dirty)             the victim-cache line was dirty
//   allocate_swap_shared                 (was a_swap_shared)            the victim-cache line was shared
//   allocate_swap_vc_slot                (was a_swap_slot)              victim-cache slot the line comes from
//   allocate_unique_read                 (was a_unique)                 the fetch needs the line unique (store class)
//   allocate_seat                        (was a_seat)                   LSU seat of the primary request
//   allocate_is_write                    (was a_rd_wr)                  primary request is a store
//   allocate_access_size                 (was a_size)                   primary request size
//   allocate_master_id                   (was a_mid)                    primary request master id
//   allocate_rob_index                   (was a_idx)                    primary request ROB index
//   allocate_port                        (new in A2)                    request port of the primary request (kept in primary_port, sent back in the response)
//   allocate_byte_offset                 (was a_off)                    primary request byte offset in the line
//   allocate_store_data                  (was port_a_wr_data)                  primary request store data
//   axi_read_addr_accepted               (was ar_gnt)                   the AXI read address of this entry was accepted
//   axi_read_beat_valid                  (was r_valid)                  an AXI read beat for this entry
//   axi_read_beat_data                   (was r_data)                   data of that beat
//   axi_read_beat_last                   (was r_last)                   that beat is the last of the burst
//   axi_read_beat_error                  (was r_err)                    that beat has an error response
//   axi_read_beat_shared                 (was r_shared)                 RUSER: another cache keeps a copy
//   axi_read_beat_dirty                  (new, L1<->L2 doc)             the L2 hands the line over DIRTY (PD = 1): install M
//   response_taken                     (was resp_gnt)                 Stage 3 took the entry's response
//   refill_token_granted                 (was tok_gnt)                  Priority Select granted the refill token
//   refill_token_held_by_s1              (was tok_held)                 Stage 1 held the token (no victim-cache room), retry later
//   install_done_by_s2                   (was inst_done)                Stage 2 installed the line
//   entry_busy                           (was busy)                     the entry is in use
//   entry_line_addr                      (was line)                     line address the entry works on
//   axi_read_addr_request                (was ar_req)                   the entry wants to send its AXI read address
//   axi_read_is_unique                   (was uniq_rd)                  its AXI read is a unique read (ARUSER)
//   response_request                     (was resp_req)                 the entry has a response for Stage 3
//   response_packet                      (was resp_pkt)                 that response packet
//   response_seat                        (was resp_seat)                LSU seat the response belongs to
//   refill_token_request                 (was tok_req)                  the entry asks for a refill slot
//   line_buffer_data                     (was data)                     the line buffer (written to the data array at install)
//   install_state                        (was inst_state)               MESI state the line will be installed in
//   line_buffer_has_data                 (was has_data)                 the line is in the buffer
//   entry_is_swap                        (was swap)                     the entry is a swap
//   entry_swap_vc_slot                   (was swap_slot)                victim-cache slot of the swap
//   entry_freed_pulse                    (was freed)                    one-cycle pulse: the entry became free
//
// VERILOG WORDS USED IN THIS FILE
//   case (state) ... endcase     choose what to do for the current state
//   line_buffer_q[beat*AXI_DATA_WIDTH +: AXI_DATA_WIDTH] <= data;   write beat number `beat` into its place in the line buffer
//   integer b, m                 loop counters used to build the byte-mask logic (unrolled)
// ============================================================================

`define L1D_CHECK_M11
`default_nettype none
`include "l1d_defines.vh"

module l1d_mshr_entry #(`L1D_PARAMS) (
    clk, rst,
    allocate_valid, allocate_line_addr, allocate_is_swap, allocate_swap_line_data, allocate_swap_dirty, allocate_swap_shared, allocate_swap_vc_slot,
    allocate_unique_read, allocate_seat, allocate_is_write, allocate_no_response, allocate_is_prefetch, allocate_access_size, allocate_master_id, allocate_rob_index, allocate_port, allocate_byte_offset, allocate_store_data,
    axi_read_addr_accepted, axi_read_beat_valid, axi_read_beat_data, axi_read_beat_last, axi_read_beat_error, axi_read_beat_shared, axi_read_beat_dirty,
    response_taken, refill_token_granted, refill_token_held_by_s1, install_done_by_s2,
    entry_busy, entry_line_addr, axi_read_addr_request, axi_read_is_unique, response_request, response_packet, response_seat, refill_token_request,
    axi_read_addr_request_control, response_request_control, refill_token_request_control,
    line_buffer_data, install_state, line_buffer_has_data, entry_is_swap, entry_swap_vc_slot, entry_freed_pulse, entry_is_prefetch,
    entry_busy_prefetch
);
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"

    input  wire                        clk;               // clock: all registers change on its rising edge
    input  wire                        rst;               // synchronous reset, active high (control state goes to its idle value)
    // allocation (from Stage 2)
    input  wire                        allocate_valid;    // take this entry for a new miss or swap
    input  wire [LINE_ADDR_WIDTH-1:0]      allocate_line_addr;  // line address of the miss
    input  wire                        allocate_is_swap;  // 1 = swap from the victim cache, 0 = fetch from memory
    input  wire [LINE_WIDTH-1:0]           allocate_swap_line_data;  // line data coming from the victim-cache slot
    input  wire                        allocate_swap_dirty;  // the victim-cache line was dirty
    input  wire                        allocate_swap_shared;  // the victim-cache line was shared
    input  wire [VC_ID_WIDTH-1:0]          allocate_swap_vc_slot;  // victim-cache slot the line comes from
    input  wire                        allocate_unique_read;  // the fetch needs the line unique (store class)
    input  wire [SEAT_IDX_WIDTH-1:0]           allocate_seat;     // LSU seat of the primary request
    input  wire                        allocate_is_write; // primary request is a store
    input  wire                        allocate_no_response;  // cache_v2_bank_pipe: fetch only: after the beats go straight to ENTRY_WAIT_TOKEN (no answer)
    input  wire                        allocate_is_prefetch;  // cache_v6: the fetch is a PREFETCH (no answer, counted against PF_MSHR_MAX, sets the line pf_bit at install)
    input  wire [ACCESS_SIZE_WIDTH-1:0]    allocate_access_size;  // primary request size
    input  wire [MASTER_ID_WIDTH-1:0]   allocate_master_id;  // primary request master id
    input  wire [ROB_IDX_WIDTH-1:0]         allocate_rob_index;  // primary request ROB index
    input  wire [PORT_IDX_WIDTH-1:0]           allocate_port;  // request port of the primary request, PORT_IDX_WIDTH = 2 bits (4 ports)
    input  wire [OFFSET_WIDTH-1:0]         allocate_byte_offset;  // primary request byte offset in the line
    input  wire [WRITE_DATA_WIDTH-1:0] allocate_store_data;  // primary request store data
    // AXI read
    input  wire                        axi_read_addr_accepted;  // the AXI read address of this entry was accepted
    input  wire                        axi_read_beat_valid;  // an AXI read beat for this entry
    input  wire [AXI_DATA_WIDTH-1:0]       axi_read_beat_data;  // data of that beat
    input  wire                        axi_read_beat_last;  // that beat is the last of the burst
    input  wire                        axi_read_beat_error;  // that beat has an error response
    input  wire                        axi_read_beat_shared;  // RUSER: another cache keeps a copy
    input  wire                        axi_read_beat_dirty;   // the L2 hands the line over dirty (PD = 1, state UD): install M; valid with the beat, 1 bit
    // handshakes from the bank
    input  wire                        response_taken;    // Stage 3 took the entry's response
    input  wire                        refill_token_granted;  // Priority Select granted the refill token
    input  wire                        refill_token_held_by_s1;  // Stage 1 held the token (no victim-cache room), retry later
    input  wire                        install_done_by_s2;  // Stage 2 installed the line
    // status
    output wire                        entry_busy;        // the entry is in use
    output wire [LINE_ADDR_WIDTH-1:0]      entry_line_addr;   // line address the entry works on
    output wire                        axi_read_addr_request;  // the entry wants to send its AXI read address
    output wire                        axi_read_is_unique;  // its AXI read is a unique read (ARUSER)
    output wire                        response_request;  // the entry has a response for Stage 3
    output wire [RSP_WIDTH-1:0]           response_packet;   // that response packet
    output wire [SEAT_IDX_WIDTH-1:0]           response_seat;     // LSU seat the response belongs to
    output wire                        refill_token_request;  // the entry asks for a refill slot
    // TIMING OPT (N-1): the same three requests from a third flop copy, for the control arbiters of l1d_mshr
    output wire                        axi_read_addr_request_control;  // = axi_read_addr_request
    output wire                        response_request_control;       // = response_request
    output wire                        refill_token_request_control;   // = refill_token_request
    output wire [LINE_WIDTH-1:0]           line_buffer_data;  // the line buffer (written to the data array at install)
    output wire [1:0]                  install_state;     // MESI state the line will be installed in
    output wire                        line_buffer_has_data;  // the line is in the buffer
    output wire                        entry_is_swap;     // the entry is a swap
    output wire [VC_ID_WIDTH-1:0]          entry_swap_vc_slot;  // victim-cache slot of the swap
    output wire                        entry_freed_pulse; // one-cycle pulse: the entry became free
    output wire                        entry_is_prefetch; // cache_v6: the entry fetches a prefetch (flop)
    output wire                        entry_busy_prefetch; // 2g5-3: = entry_busy && entry_is_prefetch, a flop of its own

    // state numbers of the entry (see the header)
    localparam [2:0] ENTRY_IDLE    = 3'd0;
    localparam [2:0] ENTRY_SEND_READ_ADDR      = 3'd1;
    localparam [2:0] ENTRY_COLLECT_BEATS    = 3'd2;
    localparam [2:0] ENTRY_MERGE_STORE   = 3'd3;
    localparam [2:0] ENTRY_RESPOND    = 3'd4;
    localparam [2:0] ENTRY_WAIT_TOKEN   = 3'd5;
    localparam [2:0] ENTRY_INSTALL = 3'd6;

    // ---- the memory of the entry ----
    reg [2:0]                  entry_state;                     // E_* state
    reg [LINE_ADDR_WIDTH-1:0]      line_addr_q;                    // line address the entry works on
    reg [LINE_WIDTH-1:0]           line_buffer_q;                     // line buffer: the line being collected (fetch) or copied (swap); written to the data array at install
    reg                        install_dirty_q;                   // the line will be installed dirty (M): a swap of a dirty slot, a merged primary store, or an R beat with dirty = 1 (L2 grant UD)
    reg                        install_shared_q;                  // the line will be installed shared (S): a swap of a shared slot, or an R beat with RUSER = 1
    reg                        unique_read_q;                  // the fetch is a unique read
    reg                        is_swap_q;                    // the entry is a swap from the victim cache
    reg                        no_response_q;                      // cache_v2_bank_pipe: no-response fetch (an AMO miss): install only, the AMO retries
    reg                        is_prefetch_q;                      // cache_v6: the fetch is a prefetch (set at allocation)
    wire                       skip_response;                     // = no_response_q && !read_error_q (assigned below)
    reg [VC_ID_WIDTH-1:0]          swap_vc_slot_q;                    // victim-cache slot of the swap
    reg                        read_error_q;                     // an R beat had an error response
    reg [BEAT_IDX_WIDTH-1:0]           beat_cnt_q;                      // number of the next read beat to arrive
    // TIMING OPT (P7, P8, P9): one-hot copies of the state and of the beat counter (flops that always equal the decode they replace)
    reg                        busy_q;                    // = (state != ENTRY_IDLE)
    reg                        in_send_addr_q;                      // = (state == ENTRY_SEND_READ_ADDR)      request for the AXI read address (primary copy: state logic)
    reg                        in_collect_q;                     // = (state == ENTRY_COLLECT_BEATS)
    reg                        in_merge_q;                     // = (state == ENTRY_MERGE_STORE)
    reg                        in_respond_q;                      // = (state == ENTRY_RESPOND)    response request (primary copy)
    reg                        in_wait_token_q;                      // = (state == ENTRY_WAIT_TOKEN)   refill token request (primary copy)
    reg                        in_install_q;                    // = (state == ENTRY_INSTALL)
    reg                        in_send_addr_arb_q;                  // = in_send_addr_q   second copy: drives only the arbiter (axi_read_addr_request)
    reg                        in_respond_arb_q;                  // = in_respond_q   second copy: drives only the arbiter (response_request)
    reg                        in_wait_token_arb_q;                  // = in_wait_token_q   second copy: drives only the arbiter (refill_token_request)
    reg                        in_send_addr_control_q, in_respond_control_q, in_wait_token_control_q;    // = in_send_addr_q / in_respond_q / in_wait_token_q   third copies (N-1): drive only the control arbiters
    reg [AXI_BEATS-1:0]        beat_onehot_q;                   // one-hot of `beat`: bit j = 1 when the next beat to arrive is beat j, AXI_BEATS = 4 bits
    // the PRIMARY request (the one that caused the miss), copied at allocation: seat, direction, size, master id, ROB index,
    // byte offset in the line, and store data
    reg [SEAT_IDX_WIDTH-1:0]           primary_seat;
    reg                        primary_is_write;
    reg [ACCESS_SIZE_WIDTH-1:0]    primary_access_size;
    reg [MASTER_ID_WIDTH-1:0]   primary_master_id;
    reg [ROB_IDX_WIDTH-1:0]         primary_rob_idx;
    reg [PORT_IDX_WIDTH-1:0]           primary_port;                    // request port of the primary request, PORT_IDX_WIDTH = 2 bits; the response goes back to this port
    reg [OFFSET_WIDTH-1:0]         primary_byte_offset;
    reg [WRITE_DATA_WIDTH-1:0] primary_store_data;

    // ---------- primary store merge: byte mask and shifted data over the line ----------
    // ---- primary store merge: byte mask (which bytes of the line the store writes) and the store data shifted to its place ----
    // TIMING OPT (O-1): the mask and the shifted data are no longer
    // computed from primary_byte_offset / primary_access_size in the merge cycle. They are built in two register stages while the line is fetched.
    // The result in ENTRY_MERGE_STORE is bit-identical to the old adder / shifter logic, with no change in cycles:
    //   t+0  ENTRY_IDLE   allocation: primary_byte_offset, primary_access_size, primary_store_data are written
    //   t+1  ENTRY_SEND_READ_ADDR     stage A0 reads primary_byte_offset, primary_access_size  ->  offset_beat_onehot_q, offset_byte_onehot_q, size_byte_mask_q       (registers, valid from t+2)
    //   t+2           stage A1 reads offset_beat_onehot_q, offset_byte_onehot_q  ->  offset_onehot_q                   (register, valid from t+3)     [TIMING OPT P3]
    //   t+3           stage B reads offset_onehot_q, size_byte_mask_q, primary_store_data  ->  store_byte_mask_q, store_line_data_q      (registers, valid from t+4)
    //   t+4  earliest ENTRY_MERGE_STORE (ENTRY_SEND_READ_ADDR >= 1 cycle, ENTRY_COLLECT_BEATS >= AXI_BEATS >= 2 cycles), so the registers are always ready.
    // The stages run every cycle (no enable); p_* do not change while the entry is busy.
    // REQUIREMENT: the store-merge pipeline needs AXI_BEATS >= 2 (AXI_BEATS = LINE_WIDTH / AXI_DATA_WIDTH = 512 / 128 = 4 at the
    // defaults). The simulation-time check of it (an initial block with a message, between translate_off / translate_on pragma
    // comments) is removed in this cache_for_synth copy (2026-12-01, Genus VLOGPT-37 / SYNTH_RULES S-5, S-7); the simulated tree keeps it.
    localparam STORE_WORD_BYTES = WRITE_DATA_WIDTH / 8;           // STORE_WORD_BYTES = 8 bytes in the store data
    localparam BEAT_BYTES = AXI_DATA_WIDTH / 8;             // BEAT_BYTES = 16 bytes in one AXI beat
    localparam BEAT_OFFSET_WIDTH = $clog2(BEAT_BYTES);         // BEAT_OFFSET_WIDTH = 4 bits: byte inside a beat
    localparam BEATS_PER_LINE = LINE_BYTES / BEAT_BYTES;          // BEATS_PER_LINE = 4 beats in the line
    reg  [BEATS_PER_LINE-1:0]       offset_beat_onehot_q;                     // stage A0: one-hot of primary_byte_offset[OFFSET_WIDTH-1:BEAT_OFFSET_WIDTH] (which beat), 4 bits
    reg  [BEAT_BYTES-1:0] offset_byte_onehot_q;                     // stage A0: one-hot of primary_byte_offset[BEAT_OFFSET_WIDTH-1:0] (which byte of the beat), 16 bits
    reg  [LINE_BYTES-1:0] offset_onehot_q;                     // stage A1: one-hot of primary_byte_offset (bit primary_byte_offset set) = offset_beat_onehot_q AND offset_byte_onehot_q, 64 bits
    reg  [STORE_WORD_BYTES-1:0]     size_byte_mask_q;                        // stage A0: size_byte_mask_q[k] = 1 when byte k is inside the access (k < 2**primary_access_size), 8 bits
    reg  [LINE_BYTES-1:0] store_byte_mask_q;                      // stage B: which bytes of the line the store writes, 64 bits
    reg  [LINE_WIDTH-1:0]     store_line_data_q;                      // stage B: the store data shifted to its place in the line, 512 bits
    reg  [LINE_BYTES-1:0] store_byte_mask_next;                       // stage B input (combinational)
    reg  [LINE_WIDTH-1:0]     store_line_data_next;                       // stage B input (combinational)
    integer offset_idx, store_byte_idx, line_byte_idx;
    always @(posedge clk) begin                         // stages A0 and A1
        for (offset_idx = 0; offset_idx < BEATS_PER_LINE; offset_idx = offset_idx + 1)
            offset_beat_onehot_q[offset_idx] <= (primary_byte_offset[OFFSET_WIDTH-1:BEAT_OFFSET_WIDTH] == offset_idx[OFFSET_WIDTH-BEAT_OFFSET_WIDTH-1:0]);   // offset_idx = 0 .. BEATS_PER_LINE-1 = 0 .. 3, OFFSET_WIDTH-BEAT_OFFSET_WIDTH = 2 bits
        for (offset_idx = 0; offset_idx < BEAT_BYTES; offset_idx = offset_idx + 1)
            offset_byte_onehot_q[offset_idx] <= (primary_byte_offset[BEAT_OFFSET_WIDTH-1:0] == offset_idx[BEAT_OFFSET_WIDTH-1:0]);                         // offset_idx = 0 .. BEAT_BYTES-1 = 0 .. 15, BEAT_OFFSET_WIDTH = 4 bits
        for (offset_idx = 0; offset_idx < LINE_BYTES; offset_idx = offset_idx + 1)
            offset_onehot_q[offset_idx] <= offset_beat_onehot_q[offset_idx / BEAT_BYTES] & offset_byte_onehot_q[offset_idx % BEAT_BYTES];
        for (store_byte_idx = 0; store_byte_idx < STORE_WORD_BYTES; store_byte_idx = store_byte_idx + 1)
            size_byte_mask_q[store_byte_idx] <= (store_byte_idx < (1 << primary_access_size));
    end
    // byte b of the line is written by store byte k when the offset is b-k and k is inside the access: a small AND-OR, no adder
    always @* begin                                     // stage B input
        for (line_byte_idx = 0; line_byte_idx < LINE_BYTES; line_byte_idx = line_byte_idx + 1) begin
            store_byte_mask_next[line_byte_idx]        = 1'b0;
            store_line_data_next[line_byte_idx*8 +: 8] = 8'h00;
            for (store_byte_idx = 0; store_byte_idx < STORE_WORD_BYTES; store_byte_idx = store_byte_idx + 1)
                if (line_byte_idx - store_byte_idx >= 0) begin
                    store_byte_mask_next[line_byte_idx]        = store_byte_mask_next[line_byte_idx] | (offset_onehot_q[line_byte_idx-store_byte_idx] & size_byte_mask_q[store_byte_idx]);
                    store_line_data_next[line_byte_idx*8 +: 8] = store_line_data_next[line_byte_idx*8 +: 8] | ({8{offset_onehot_q[line_byte_idx-store_byte_idx]}} & primary_store_data[store_byte_idx*8 +: 8]);
                end
        end
    end
    always @(posedge clk) begin                         // stage B
        store_byte_mask_q <= store_byte_mask_next;
        store_line_data_q <= store_line_data_next;
    end

    // the answer data of the primary request, registered in ENTRY_MERGE_STORE (TIMING OPT O-2): response_packet reads a register
    reg [WRITE_DATA_WIDTH-1:0] rsp_load_data_q;

    // TIMING OPT (O-9): the load data is picked out of ONE AXI BEAT, not out of the whole 64-byte line. Accesses are naturally aligned
    // (l1d_resp_gen header), so an access of 1..8 bytes never crosses a beat. The beat that holds the access (number primary_byte_offset[OFFSET_WIDTH-1:BEAT_OFFSET_WIDTH])
    // is copied into load_beat_q while it arrives in ENTRY_COLLECT_BEATS; in ENTRY_MERGE_STORE a 16-byte select (4 bits of primary_byte_offset) fills rsp_load_data_q. The old select looked at all
    // 512 bits with 6 select bits (primary_byte_offset fan-out chain of 4 buffers, -52 ps). For an unaligned access the result would differ from the old
    // (already wrong) one; the tests use aligned accesses only.
    // (BEAT_BYTES and BEAT_OFFSET_WIDTH are declared with the store-merge pipeline above)
    reg [AXI_DATA_WIDTH-1:0] load_beat_q;                    // the beat that holds the primary access, AXI_DATA_WIDTH = 128 bits

    // merged = the fetched line with the store's bytes replacing the old ones (used in state ENTRY_MERGE_STORE)
    reg [LINE_WIDTH-1:0] merged_line;
    integer merge_byte_idx;
    always @* begin
        for (merge_byte_idx = 0; merge_byte_idx < LINE_BYTES; merge_byte_idx = merge_byte_idx + 1)
            merged_line[merge_byte_idx*8 +: 8] = store_byte_mask_q[merge_byte_idx] ? store_line_data_q[merge_byte_idx*8 +: 8] : line_buffer_q[merge_byte_idx*8 +: 8];
    end

    // ---------- primary load data ----------
    // ---- primary load data: pick the requested bytes out of the fetched line (l1d_resp_gen) ----
    // TIMING OPT (P10): the same function as l1d_resp_gen on the captured beat (shift right by the byte offset, keep access_size bytes, zero the
    // rest, zero-fill beyond the beat) written as an AND-OR with the ONE-HOT byte offset offset_byte_onehot_q and the one-hot-style size mask size_byte_mask_q (both
    // registers since P3/O-1), so there is no binary shifter and no fan-out chain of primary_byte_offset.
    //   load byte k = size_byte_mask_q[k] ? load_beat_q byte (offset + k) : 0       (0 when offset + k is beyond the beat)
    reg [WRITE_DATA_WIDTH-1:0] load_data;
    integer load_byte_idx, beat_byte_idx;
    always @* begin
        for (load_byte_idx = 0; load_byte_idx < STORE_WORD_BYTES; load_byte_idx = load_byte_idx + 1) begin
            load_data[load_byte_idx*8 +: 8] = 8'h00;
            for (beat_byte_idx = 0; beat_byte_idx < BEAT_BYTES; beat_byte_idx = beat_byte_idx + 1)
                if (beat_byte_idx + load_byte_idx < BEAT_BYTES)
                    load_data[load_byte_idx*8 +: 8] = load_data[load_byte_idx*8 +: 8] | ({8{size_byte_mask_q[load_byte_idx] & offset_byte_onehot_q[beat_byte_idx]}} & load_beat_q[(beat_byte_idx+load_byte_idx)*8 +: 8]);
        end
    end

    // ---------- state machine ----------
    // ---- the state machine (clocked) ----
    always @(posedge clk) begin
        if (rst) begin
            entry_state   <= ENTRY_IDLE;
            install_dirty_q  <= 1'b0;
            install_shared_q <= 1'b0;
            unique_read_q <= 1'b0;
            is_swap_q   <= 1'b0;
            no_response_q     <= 1'b0;
            is_prefetch_q     <= 1'b0;
            read_error_q    <= 1'b0;
            beat_cnt_q     <= {BEAT_IDX_WIDTH{1'b0}};
        end else begin
            case (entry_state)
                ENTRY_IDLE: begin
                  // TIMING OPT (O-7a): the wide registers that nobody reads while the entry is free load the allocate inputs in EVERY idle
                  // cycle, not only on allocate_valid (that enable came through the free-entry chain of l1d_mshr and fanned out to ~600 flops).
                  // The value of the allocation cycle is the last one loaded before the entry leaves ENTRY_IDLE, so primary_byte_offset, primary_store_data and line_buffer_q hold
                  // what the old code held once busy. (line_buffer_q gets the swap data also for a fetch; the beats overwrite it before it is read.)
                  primary_byte_offset   <= allocate_byte_offset;
                  primary_store_data <= allocate_store_data;
                  // (line_buffer_q is loaded in every idle cycle too, in its own always block below: TIMING OPT P7)
                  swap_vc_slot_q  <= allocate_swap_vc_slot;          // TIMING OPT (P4): read only for an installing swap entry, so it loads in every idle cycle too
                  if (allocate_valid) begin
                    line_addr_q  <= allocate_line_addr;
                    is_swap_q  <= allocate_is_swap;
                    unique_read_q <= allocate_unique_read && !allocate_is_swap;
                    read_error_q   <= 1'b0;
                    beat_cnt_q    <= {BEAT_IDX_WIDTH{1'b0}};
                    primary_seat  <= allocate_seat;
                    primary_is_write <= allocate_is_write;
                    no_response_q    <= allocate_no_response;
                    is_prefetch_q    <= allocate_is_prefetch;               // cache_v6
                    primary_access_size  <= allocate_access_size;
                    primary_master_id   <= allocate_master_id;
                    primary_rob_idx   <= allocate_rob_index;
                    primary_port  <= allocate_port;                           // remember which port asked, so the answer goes back there
                    if (allocate_is_swap) begin                         // the line comes from the victim cache: line_buffer_q was loaded above
                        install_dirty_q  <= allocate_swap_dirty;
                        install_shared_q <= allocate_swap_shared;
                        entry_state    <= ENTRY_WAIT_TOKEN;
                    end else begin
                        install_dirty_q  <= 1'b0;
                        install_shared_q <= 1'b0;
                        entry_state    <= ENTRY_SEND_READ_ADDR;
                    end
                  end
                end
                ENTRY_SEND_READ_ADDR: if (axi_read_addr_accepted) entry_state <= ENTRY_COLLECT_BEATS;
                ENTRY_COLLECT_BEATS: if (axi_read_beat_valid) begin
                    // (the beat goes into line_buffer_q and, for the beat with the primary access, into load_beat_q in their own always blocks below: P7)
                    beat_cnt_q  <= beat_cnt_q + 1'b1;
                    read_error_q <= read_error_q | axi_read_beat_error;
                    install_shared_q <= install_shared_q | (axi_read_beat_shared && !unique_read_q);
                    // L2 grant UD (IS0 PD1): the line arrives dirty, so it must be installed M (else its data would be lost at
                    // eviction). Sticky over the burst like the shared bit; NOT gated by unique_read_q (a unique read may also
                    // receive a dirty line). install_dirty_q was cleared at the fetch allocation, so with dirty = 0 nothing changes.
                    install_dirty_q  <= install_dirty_q | axi_read_beat_dirty;
                    if (axi_read_beat_last) entry_state <= ENTRY_MERGE_STORE;
                end
                ENTRY_MERGE_STORE: begin
                    if (primary_is_write == OPERATION_WRITE) begin       // store miss: its bytes go into the line (line_buffer_q <= merged in the line_buffer_q always block)
                        install_dirty_q <= 1'b1;
                    end
                    rsp_load_data_q  <= (primary_is_write == OPERATION_WRITE) ? {WRITE_DATA_WIDTH{1'b0}} : load_data;   // line_buffer_q is final here for a load
                    entry_state <= skip_response ? ENTRY_WAIT_TOKEN : ENTRY_RESPOND;   // cache_v2_bank_pipe: no-response fetch goes straight to the install
                end
                ENTRY_RESPOND: if (response_taken) entry_state <= read_error_q ? ENTRY_IDLE : ENTRY_WAIT_TOKEN;
                ENTRY_WAIT_TOKEN: if (refill_token_granted) entry_state <= ENTRY_INSTALL;
                ENTRY_INSTALL: begin
                    if (refill_token_held_by_s1)       entry_state <= ENTRY_WAIT_TOKEN;
                    else if (install_done_by_s2) entry_state <= ENTRY_IDLE;
                end
                default: entry_state <= ENTRY_IDLE;
            endcase
        end
    end

    // ---- outputs, mostly read straight from the state ----
    // TIMING OPT (O-7b): entry_busy is a flop of its own (was a decode of the 3 state bits, on the path of the free-entry chain in l1d_mshr).
    // It is 1 exactly when state != ENTRY_IDLE: set by the allocation, cleared by the cycle of entry_freed_pulse.
    // (P9: written with busy_q itself instead of a decode of state: free -> allocate_valid, busy -> cleared by the free pulse)
    always @(posedge clk) begin
        if (rst) busy_q <= 1'b0;
        else     busy_q <= busy_q ? !entry_freed_pulse : allocate_valid;
    end
    assign entry_busy      = busy_q;
    // TIMING OPT (2g5-3, 2026-12-03): busy and prefetch as one flop of its own, for the prefetch-room count of l1d_mshr.
    // test_dose_3 iteration 2 (l1d_mshr, 400 ps): busy_q -> 5 BUFx2 levels (busy_q drives the whole free-entry logic,
    // 120 ps) -> popcount -> pf_room_q: -30.7 ps. This flop has another D (no tool merges it with busy_q), one load.
    // Exact, every cycle and for any input: the D is the AND of the two D inputs (busy_q: busy_q ? !entry_freed_pulse :
    // allocate_valid; is_prefetch_q: loads allocate_is_prefetch in ENTRY_IDLE with allocate_valid, else holds); reset: 0, as both.
    // Worked example: a prefetch allocation: next cycle busy_q = 1, is_prefetch_q = 1, busy_prefetch_q = 1; the free
    //   pulse: next cycle busy_q = 0 and busy_prefetch_q = 0.
    reg  busy_prefetch_q;                                        // 2g5-3: = busy_q && is_prefetch_q
    wire is_prefetch_next;                                       // 2g5-3: the D of is_prefetch_q (outside reset)
    wire busy_next;                                              // 2g5-3: the D of busy_q (outside reset)
    assign is_prefetch_next = ((entry_state == ENTRY_IDLE) && allocate_valid) ? allocate_is_prefetch : is_prefetch_q;
    assign busy_next        = busy_q ? !entry_freed_pulse : allocate_valid;
    always @(posedge clk) begin : busy_prefetch_proc
        if (rst) busy_prefetch_q <= 1'b0;
        else     busy_prefetch_q <= busy_next && is_prefetch_next;
    end // always busy_prefetch_proc
    assign entry_busy_prefetch = busy_prefetch_q;
    assign entry_line_addr      = line_addr_q;
    // TIMING OPT (O-8): the three request outputs come straight from flops (a one-hot copy of the state) and not from a decode of the 3 state
    // bits (INV, OR4, AND5 = about 100 ps before the arbiters in l1d_mshr). Each flop equals (state == E_x) in every cycle:
    //   in_send_addr_q = (state == ENTRY_SEND_READ_ADDR)    set by a fetch allocation, cleared by axi_read_addr_accepted
    //   in_respond_q = (state == ENTRY_RESPOND)  set from ENTRY_MERGE_STORE (which always goes to ENTRY_RESPOND), cleared by response_taken
    //   in_wait_token_q = (state == ENTRY_WAIT_TOKEN) set by a swap allocation, by the end of ENTRY_RESPOND without error, and by a held token in ENTRY_INSTALL; cleared by refill_token_granted
    // TIMING OPT (P9): the next value of every flag is built from the other flags, never from a decode of `state`:
    //   in_collect_q  = (state == ENTRY_COLLECT_BEATS)    set when the AXI read address is accepted, cleared by the last beat
    //   in_merge_q  = (state == ENTRY_MERGE_STORE)   one cycle after the last beat (ENTRY_MERGE_STORE always goes to ENTRY_RESPOND)
    //   in_install_q = (state == ENTRY_INSTALL) set when the token is granted, cleared when the install ends (done) or the token is held (P2)
    // and !busy_q stands for (state == ENTRY_IDLE).
    wire last_beat = in_collect_q && axi_read_beat_valid && axi_read_beat_last;
    wire in_send_addr_next = (!busy_q && allocate_valid && !allocate_is_swap) || (in_send_addr_q && !axi_read_addr_accepted);
    // cache_v2_bank_pipe: a no-response fetch (skip_response) leaves ENTRY_MERGE_STORE for ENTRY_WAIT_TOKEN, not ENTRY_RESPOND (a read error still answers)
    assign skip_response = no_response_q && !read_error_q;
    wire in_respond_next = (in_merge_q && !skip_response) || (in_respond_q && !response_taken);
    // TIMING OPT (M-11): the current-state flags are exclusive. Compute
    // each state's token outcome in parallel; only its state's leaf matters.
    // TOKEN holds unless granted, RESP enters only on a non-error response,
    // and IDLE/INSTALL use the same allocation/held conditions as before.
    wire wait_token_enter = (!busy_q && allocate_valid && allocate_is_swap) || (in_merge_q && skip_response) ||
                     (in_install_q && refill_token_held_by_s1);
    wire in_wait_token_next = in_wait_token_q ? !refill_token_granted :
                (in_respond_q ? (response_taken && !read_error_q) : wait_token_enter);
    // (* keep *) on both blocks: the second copies (..._arb_q) have the same inputs as the primary ones, and a plain synthesis would merge
    // them again. The primary copies feed the state logic of the entry, the _arb_ copies feed only the three arbiters of l1d_mshr (P8:
    // the worst path of l1d_mshr started at in_wait_token_q with 47 ps clock-to-q because of its fan-out of 7).
    always @(posedge clk) begin
        if (rst) begin
            in_send_addr_q <= 1'b0;  in_respond_q <= 1'b0;  in_wait_token_q <= 1'b0;  in_collect_q <= 1'b0;  in_merge_q <= 1'b0;  in_install_q <= 1'b0;
        end else begin
            in_send_addr_q   <= in_send_addr_next;
            in_respond_q   <= in_respond_next;
            in_wait_token_q   <= in_wait_token_next;
            in_collect_q  <= (in_send_addr_q && axi_read_addr_accepted) || (in_collect_q && !last_beat);
            in_merge_q  <= last_beat;
            in_install_q <= (in_wait_token_q && refill_token_granted) || (in_install_q && !refill_token_held_by_s1 && !install_done_by_s2);
        end
    end
    always @(posedge clk) begin
        if (rst) begin
            in_send_addr_arb_q <= 1'b0;  in_respond_arb_q <= 1'b0;  in_wait_token_arb_q <= 1'b0;
        end else begin
            in_send_addr_arb_q <= in_send_addr_next;
            in_respond_arb_q <= in_respond_next;
            in_wait_token_arb_q <= in_wait_token_next;
        end
    end
    // TIMING OPT (N-1): a third copy of the three request flops, for the CONTROL arbiters of l1d_mshr (their grants drive only
    // the entries' handshakes; the _arb_ copies feed the DATA arbiters, whose grants drive the output muxes). Same values as in_send_addr_q / in_respond_q /
    // in_wait_token_q in every cycle; (* keep *) so that synthesis does not merge the copies.
    always @(posedge clk) begin
        if (rst) begin
            in_send_addr_control_q <= 1'b0;  in_respond_control_q <= 1'b0;  in_wait_token_control_q <= 1'b0;
        end else begin
            in_send_addr_control_q <= in_send_addr_next;
            in_respond_control_q <= in_respond_next;
            in_wait_token_control_q <= in_wait_token_next;
        end
    end
    // one-hot beat counter: the same count as `beat`, as a rotating one-hot (reset and allocation: beat 0)
    always @(posedge clk) begin
        if (rst)                              beat_onehot_q <= {{(AXI_BEATS-1){1'b0}}, 1'b1};
        else if (!busy_q && allocate_valid)   beat_onehot_q <= {{(AXI_BEATS-1){1'b0}}, 1'b1};
        else if (in_collect_q && axi_read_beat_valid) beat_onehot_q <= (beat_onehot_q << 1) | (beat_onehot_q >> (AXI_BEATS - 1));
    end

    // TIMING OPT (P7): the line buffer has its own always block, selected by flops instead of the state decode, the beat compare and the binary
    // index: idle cycles load the swap data (O-7a), a beat goes to the chunk marked by beat_onehot_q, ENTRY_MERGE_STORE of a store writes the merged line.
    // The three cases are exclusive (busy_q = 0, in_collect_q, in_merge_q), as the states were.
    integer buffer_beat_idx;
    always @(posedge clk) begin
        if (!busy_q) begin
            line_buffer_q <= allocate_swap_line_data;
        end else if (in_collect_q && axi_read_beat_valid) begin
            for (buffer_beat_idx = 0; buffer_beat_idx < AXI_BEATS; buffer_beat_idx = buffer_beat_idx + 1)
                if (beat_onehot_q[buffer_beat_idx]) line_buffer_q[buffer_beat_idx*AXI_DATA_WIDTH +: AXI_DATA_WIDTH] <= axi_read_beat_data;
        end else if (in_merge_q && (primary_is_write == OPERATION_WRITE)) begin
            line_buffer_q <= merged_line;
        end
    end
    // the beat that holds the primary access (O-9) is also copied to load_beat_q; offset_beat_onehot_q is the one-hot of primary_byte_offset's beat number (valid from t+2,
    // the first beat can arrive at t+2)
    always @(posedge clk) begin
        if (in_collect_q && axi_read_beat_valid && (|(beat_onehot_q & offset_beat_onehot_q)))
            load_beat_q <= axi_read_beat_data;
    end

    assign axi_read_addr_request    = in_send_addr_arb_q;
    assign axi_read_is_unique   = unique_read_q;
    assign response_request  = in_respond_arb_q;
    assign refill_token_request   = in_wait_token_arb_q;
    assign axi_read_addr_request_control = in_send_addr_control_q;          // N-1
    assign response_request_control      = in_respond_control_q;          // N-1
    assign refill_token_request_control  = in_wait_token_control_q;          // N-1
    assign line_buffer_data      = line_buffer_q;
    // install state: M if dirty (swap of a dirty slot, merged store, or L2 refill with dirty = 1), else E if unique, else S if shared, else E
    // (the refill-dirty case reuses install_dirty_q, so this mux is unchanged: dirty already wins over shared)
    assign install_state = install_dirty_q  ? STATE_MODIFIED :
                        unique_read_q ? STATE_EXCLUSIVE :
                        install_shared_q ? STATE_SHARED : STATE_EXCLUSIVE;
    // the line is in the buffer from ENTRY_MERGE_STORE on (this decides how a snoop on the line is answered)
    assign line_buffer_has_data  = in_merge_q || in_respond_q || in_wait_token_q || in_install_q;       // (P9: the flops of ENTRY_MERGE_STORE, ENTRY_RESPOND, ENTRY_WAIT_TOKEN, ENTRY_INSTALL)
    assign entry_is_swap      = is_swap_q;
    assign entry_swap_vc_slot = swap_vc_slot_q;
    assign entry_is_prefetch  = is_prefetch_q;                       // cache_v6
    assign response_seat = primary_seat;
    // the entry becomes free in the cycle when (a) it answers a read-error request, or (b) the install is done
    // (CB-4b-2: "and was not held" is implied, see below)
    assign entry_freed_pulse     = (in_respond_q && response_taken && read_error_q) ||                       // in_respond_q = (state == ENTRY_RESPOND)
                       (in_install_q && install_done_by_s2);                                        // in_install_q = (state == ENTRY_INSTALL)
    // TIMING OPT (CB-4b-2, 2026-11-26, OPTIONAL; equal in every REACHABLE cycle, NOT Boolean-equal):
    // "&& !refill_token_held_by_s1" is dropped from the install term, so mshr_freed no longer waits for
    // S1 refill_held (vc_has_free_slot -> refill_held -> freed -> tracker, the CB-2 Vivado chain). Invariant I-1: an entry
    // has at most one refill token between its grant and S2 (in_wait_token_q -> in_install_q on the grant; a new request
    // only after a hold in S1). A token held in S1 at t is in S2 at t+1 with s2_token_held = 1, so s2_refill_install = 0
    // there, and the entry's next token is granted only after the hold, so it reaches S1 after the old
    // token has left S2. Hence install_done_by_s2 and refill_token_held_by_s1 are never 1 together for one
    // entry, and both forms give the same pulse. Checked below ("ERROR CB-4b").
    // Worked example: entry 2's token reaches S1, which finds a victim slot (not held); next cycle S2
    //   installs it: install_done_by_s2 = 1, refill_token_held_by_s1 = 0 -> pulse 1, as before.

    // response packet: | port | rd_wr | size | master_id | idx | data |   (port added in A2: the top sends the answer to that port)
    // (data is valid while response_request = 1, that is from ENTRY_RESPOND on; it was rsp_load_data_q = load_data of line_buffer_q, zero for a store)
    assign response_packet = {primary_port, primary_is_write, primary_access_size, primary_master_id, primary_rob_idx, rsp_load_data_q};

// ---- simulation-only trace: state changes, every R beat, protocol checks, STUCK reports ----

endmodule

`default_nettype wire
