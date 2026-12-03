// ============================================================================
// l1d_resp_merge.v  -  response merger (four banks -> one LSU response port)
// ============================================================================
// IN SIMPLE WORDS
//   Each bank can finish one request per cycle, but the CPU has ONE response port. So every bank
//   puts its response into its own little FIFO (a queue). A round-robin arbiter (written flat inside this module since RM-3, same order as l1d_arb_rr) picks
//   one non-empty FIFO and moves its oldest response into a single OUTPUT REGISTER, which drives the
//   lsu_response_* pins of l1d_top. The register holds the response until the CPU says
//   lsu_read_enable = 1 ("I took it"). Only then can the next response be loaded.
//
//   (v1/v2 only: with one LSU port per bank this block disappears.)
//
// THE CREDIT RULE (why a bank never overflows its FIFO)
//   bank_response_fifo_free tells each bank how many places its FIFO still has. A bank grants a new
//   CPU request in its Stage 0 only when a place for the response is reserved, so a bank never
//   pushes into a full FIFO. (The check is in l1d_bank, signals miss_rsp_push_ok / lsu_credit.)
//
// TIMING (cache_v2_bank_pipe)
//   A response pushed into an EMPTY FIFO can be on the pins ONE cycle after the push (bypass: it goes straight from the
//   bank into the output register). Otherwise it waits in its FIFO for its round-robin turn, as before.
//   Example: banks 1 and 3 push in the same cycle t into empty FIFOs. At t+1 one of them is on the pins, at t+2 the other.
//
// PORTS (new name, old name, meaning)
//   bank_response_valid                  (was bank_resp_valid)          one bit per bank: the bank pushes a response this cycle
//   bank_response_packet                 (was bank_resp)                the banks' response packets side by side
//   bank_response_fifo_free              (was bank_free)                free places in each bank's response FIFO (the bank's credit)
//   bank_response_fifo_free_next         (cache_v6)                     the same after this cycle's push / pop (l1d_bank_s0 credit_q)
//   merged_response_valid                (was out_valid)                the output register holds a response for the LSU
//   merged_response_packet               (was out_resp)                 the response packet shown to the LSU
//   lsu_read_enable                      (was read_enable)              the LSU takes the current response this cycle
//
// OLD NAMES OF THE OUTPUT PINS
//   merged_response_valid / merged_response_packet become, in l1d_top, the pins that used to be called
//   final_r_cache_hit_from_scheduler, final_r_hit_rd_wr_from_scheduler, final_r_mem_size_from_scheduler,
//   final_r_master_id_from_scheduler, final_r_idx_from_scheduler and final_r_data_from_scheduler
//   (now lsu_response_valid, ..._is_write_ack, ..._size, ..._master_id, ..._rob_index, ..._data).
//
// THE VPU PORT (cache_v5 C-20)
//   The merger of the VPU port is the same block with EXTRA_WIDTH = LINE_WIDTH: each stored answer is {line data, response packet},
//   so its FIFOs and its output register are 586 bits wide; the scalar ports keep 74 bits (EXTRA_WIDTH = 0).
//
// VERILOG WORDS USED IN THIS FILE
//   bank_response_packet[b*RSP_WIDTH +: RSP_WIDTH]   the response of bank b: the RSP_WIDTH bits starting at bit b*RSP_WIDTH
//   output reg merged_response_valid           a register (flip-flop): it keeps its value until the next load
// TIMING OPT: RM-1 POP_LAST FIFOs (session 42); RM-2 one-hot response select (session 45); RM-3 (session 80, GR-1 rework): flat round-robin
//   grant inside this module (no l1d_arb_rr, no any_masked_request mux), push / pop / bypass / data select from `wins_if_asking` (no head_valid of the bank in
//   the cone), the empty-FIFO mux folded into the AND-OR, `free_next` picked by push / pop from free - 1 / free / free + 1. Same pins in every cycle.
// ============================================================================

`default_nettype none
`include "l1d_defines.vh"

module l1d_resp_merge #(
    `L1D_PARAMS,                                     // all cache parameters (l1d_defines.vh)
    parameter EXTRA_WIDTH = 0                            // default 0: bits added on top of each response packet (C-20: LINE_WIDTH = 512 for the VPU port)
) (
    clk, rst,
    bank_response_valid, bank_response_packet, bank_response_fifo_free, bank_response_fifo_free_next,
    merged_response_valid, merged_response_packet, lsu_read_enable
);
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"

    localparam PACKET_WIDTH = RSP_WIDTH + EXTRA_WIDTH;             // stored packet width: RSP_WIDTH = 74 bits (scalar port), 74 + 512 = 586 bits (VPU port)

    input  wire                       clk;                // clock: all registers change on its rising edge
    input  wire                       rst;                // synchronous reset, active high (control state goes to its idle value)
    input  wire [NUM_BANKS-1:0]       bank_response_valid;  // one bit per bank: the bank pushes a response this cycle
    input  wire [NUM_BANKS*PACKET_WIDTH-1:0] bank_response_packet;  // the banks' response packets side by side, 4*74 = 296 bits (VPU: 4*586 = 2344)
    output wire [NUM_BANKS*RSP_FREE_CNT_WIDTH-1:0] bank_response_fifo_free;  // free places in each bank's response FIFO (the bank's credit), 4*3 = 12 bits
    output wire [NUM_BANKS*RSP_FREE_CNT_WIDTH-1:0] bank_response_fifo_free_next;  // cache_v6: the same after this cycle's push / pop (the credit of the next issue), 12 bits
    output reg                        merged_response_valid;  // the output register holds a response for the LSU
    output reg  [PACKET_WIDTH-1:0]           merged_response_packet;  // the response packet shown to the LSU, 74 bits (VPU: 586)
    input  wire                       lsu_read_enable;    // the LSU takes the current response this cycle

    // signals of the per-bank FIFOs: fifo_empty = FIFO is empty, fifo_full = FIFO is full, fifo_head_packet = its oldest response, fifo_pop = take it out
    wire [NUM_BANKS-1:0]        fifo_empty;
    wire [NUM_BANKS-1:0]        fifo_full;                // NUM_BANKS = 4 bits
    wire [NUM_BANKS*PACKET_WIDTH-1:0] fifo_head_packet;
    wire [NUM_BANKS-1:0]        fifo_pop;
    wire [NUM_BANKS-1:0]        fifo_push;               // RM-3: the push the FIFO sees (an answer that is not taken directly)
    wire [NUM_BANKS-1:0]        head_valid;               // cache_v2_bank_pipe: the bank has an answer at its head (stored, or pushed now into an empty FIFO)
    wire [NUM_BANKS-1:0]        bypass;                  // the answer pushed now is taken directly (FIFO empty, granted, register loads)

    // The output register can take a new response when it is empty or when the
    // LSU is reading the current one this cycle.
    // load = the output register can take a new response now: it is empty, or the CPU is reading the current one this cycle
    wire output_load = !merged_response_valid || lsu_read_enable;

    // the arbiter's answer: gnt_onehot = one-hot choice, gnt_bank_idx = its number, gnt_any = at least one FIFO has a response
    wire [NUM_BANKS-1:0] gnt_onehot;
    wire [NUM_BANKS-1:0] wins_if_asking;                         // RM-3: bank b would win if it asks (nobody who asks beats it); needs no head_valid[b]
    reg  [BANK_WIDTH-1:0]    gnt_bank_idx;
    wire                 gnt_any = |head_valid;

    // ---- RM-3 (GR-1 rework): the round-robin arbiter written flat, inside this module ----
    // Old: l1d_arb_rr = masked requests -> OR4 (any_masked_request) -> mux of two lowest-set-bit chains; every consumer waited for that.
    // New: `turn_above` is the registered thermometer "bank j is after the one served last" (bit 0 is always 0, so it has no flop).
    //      Bank i beats bank j when        i < j :  turn_above[i] | ~turn_above[j]      (the lower bank wins, unless only j is after `last`)
    //                                      i > j :  turn_above[i] & ~turn_above[j]      (the higher bank wins only when only i is after `last`)
    //      Both are flop-only terms (early). Bank j is granted when it asks and no asking bank beats it: one AND-OR, no mux, no any_masked_request.
    //      This is exactly the order last+1 .. N-1, 0 .. last of l1d_arb_rr (checked over every request pattern and mask, N = 2 to 6).
    reg  [NUM_BANKS-1:1] turn_above_q;                    // bank j (j >= 1) is after the bank served last; 0 after reset; NUM_BANKS-1 = 3 flops
    wire [NUM_BANKS-1:0] turn_above = {turn_above_q, 1'b0};  // NUM_BANKS = 4 bits, bit 0 constant 0

    genvar bank_idx;
    genvar rival_idx;
    generate
        for (bank_idx = 0; bank_idx < NUM_BANKS; bank_idx = bank_idx + 1) begin : g_grant
            wire [NUM_BANKS-1:0] beaten_by;               // bit i = bank i asks and beats bank b, NUM_BANKS = 4 bits
            for (rival_idx = 0; rival_idx < NUM_BANKS; rival_idx = rival_idx + 1) begin : g_rival
                if (rival_idx == bank_idx) begin : g_self
                    assign beaten_by[rival_idx] = 1'b0;
                end else if (rival_idx < bank_idx) begin : g_lower
                    assign beaten_by[rival_idx] = head_valid[rival_idx] & (turn_above[rival_idx] | ~turn_above[bank_idx]);
                end else begin : g_higher
                    assign beaten_by[rival_idx] = head_valid[rival_idx] & turn_above[rival_idx] & ~turn_above[bank_idx];
                end
            end
            assign wins_if_asking[bank_idx] = ~|beaten_by;
            assign gnt_onehot[bank_idx] = head_valid[bank_idx] & wins_if_asking[bank_idx];
        end
    endgenerate

    // the number of the granted bank (debug trace only; the datapath uses the one-hot gnt_onehot)
    integer encode_bank_idx;
    always @* begin
        gnt_bank_idx = {BANK_WIDTH{1'b0}};
        for (encode_bank_idx = 0; encode_bank_idx < NUM_BANKS; encode_bank_idx = encode_bank_idx + 1)
            if (gnt_onehot[encode_bank_idx]) gnt_bank_idx = gnt_bank_idx | encode_bank_idx[BANK_WIDTH-1:0];
    end

    // the turn moves on when the output register really loads an answer (advance = load, as l1d_arb_rr): the banks after the winner
    reg [NUM_BANKS-1:1] turn_above_next;                  // NUM_BANKS-1 = 3 bits: bit j = some granted bank is below j
    integer turn_bit_idx;
    always @* begin
        turn_above_next = {(NUM_BANKS-1){1'b0}};
        for (turn_bit_idx = 1; turn_bit_idx < NUM_BANKS; turn_bit_idx = turn_bit_idx + 1)
            turn_above_next[turn_bit_idx] = |(gnt_onehot & ((1 << turn_bit_idx) - 1));
    end
    always @(posedge clk) begin
        if (rst)
            turn_above_q <= {(NUM_BANKS-1){1'b0}};
        else if (output_load && gnt_any)
            turn_above_q <= turn_above_next;
    end

    // one response FIFO per bank; a FIFO is popped when the arbiter chose it and the output register loads
    generate
        for (bank_idx = 0; bank_idx < NUM_BANKS; bank_idx = bank_idx + 1) begin : g_fifo
            // TIMING OPT (RM-1, session 42): POP_LAST = 1, because the pop of these FIFOs comes late (FIFO not empty -> arbiter grant ->
            // output register loads -> pop); the level update then keeps the pop out of its arithmetic. Same FIFO behaviour in every cycle.
            // RM-3: free_slots_next is made here (see g_credit) from values that are ready early, so the FIFO's own output is left open.
            l1d_fifo #(.WIDTH(PACKET_WIDTH), .DEPTH(RSP_FIFO_DEPTH), .CNT_WIDTH(RSP_FREE_CNT_WIDTH), .POP_LAST(1)) u_rsp_fifo (
                .clk        (clk),
                .rst        (rst),
                .push       (fifo_push[bank_idx]),
                .data_write (bank_response_valid[bank_idx]),      // 2g5-1: the data slot is written on every bank answer; the bypass
                                                                    //   decision (late: other banks' answers) only moves the pointers
                .push_data  (bank_response_packet[bank_idx*PACKET_WIDTH +: PACKET_WIDTH]),
                .pop        (fifo_pop[bank_idx]),
                .front_data (fifo_head_packet[bank_idx*PACKET_WIDTH +: PACKET_WIDTH]),
                .empty      (fifo_empty[bank_idx]),
                .full       (fifo_full[bank_idx]),
                .used_slots (),
                .free_slots (bank_response_fifo_free[bank_idx*RSP_FREE_CNT_WIDTH +: RSP_FREE_CNT_WIDTH]),
                .free_slots_next ()
            );
            // RM-3: head_valid / byp / fifo_pop / fifo_push use wins_if_asking (no head_valid[b] in the cone): when the FIFO is not empty head_valid[b] is 1 anyway,
            // and a push means bank_response_valid[b] = 1 (so head_valid[b] = 1). Same values as the old gnt_onehot based terms.
            assign fifo_pop[bank_idx]  = output_load && !fifo_empty[bank_idx] && wins_if_asking[bank_idx];
            // cache_v2_bank_pipe: BYPASS. An answer pushed into an EMPTY FIFO is visible at the head in the same cycle (head_valid; its packet is taken by pick_new in the output-register AND-OR below);
            // if the arbiter takes it, it goes straight into the output register and is not stored. Per-bank order is kept
            // (only an empty FIFO is bypassed) and the round-robin stays fair. Load / store hit: 4 cycles at the pins.
            assign head_valid[bank_idx] = !fifo_empty[bank_idx] || bank_response_valid[bank_idx];
            assign bypass[bank_idx]    = fifo_empty[bank_idx] && output_load && wins_if_asking[bank_idx];       // only meaningful with bank_response_valid[b] = 1
            assign fifo_push[bank_idx] = bank_response_valid[bank_idx] && !bypass[bank_idx];      // a bypassed answer is not stored
        end
    endgenerate

    // ---- RM-3: the credit after this cycle (bank_response_fifo_free_next), picked by the late push / pop from early values ----
    // The FIFO takes a push when it is not full and a pop only when it is not empty (fifo_pop already has that). Free places after the cycle:
    // push only -> free - 1, pop only -> free + 1, else free. free is registered state, free - 1 and free + 1 are ready before push / pop.
    genvar credit_bank_idx;
    generate
        for (credit_bank_idx = 0; credit_bank_idx < NUM_BANKS; credit_bank_idx = credit_bank_idx + 1) begin : g_credit
            wire [RSP_FREE_CNT_WIDTH-1:0] free_now  = bank_response_fifo_free[credit_bank_idx*RSP_FREE_CNT_WIDTH +: RSP_FREE_CNT_WIDTH];  // RSP_FREE_CNT_WIDTH = 3 bits
            wire [RSP_FREE_CNT_WIDTH-1:0] free_less = free_now - {{(RSP_FREE_CNT_WIDTH-1){1'b0}}, 1'b1};      // one more answer stored
            wire [RSP_FREE_CNT_WIDTH-1:0] free_more = free_now + {{(RSP_FREE_CNT_WIDTH-1){1'b0}}, 1'b1};      // one answer taken out
            wire              store_one = fifo_push[credit_bank_idx] && !fifo_full[credit_bank_idx];                    // the FIFO really stores an answer
            wire              take_one  = fifo_pop[credit_bank_idx];                                  // the FIFO really gives one out
            assign bank_response_fifo_free_next[credit_bank_idx*RSP_FREE_CNT_WIDTH +: RSP_FREE_CNT_WIDTH] =
                  ({RSP_FREE_CNT_WIDTH{ store_one && !take_one}} & free_less)
                | ({RSP_FREE_CNT_WIDTH{!store_one &&  take_one}} & free_more)
                | ({RSP_FREE_CNT_WIDTH{ store_one ==  take_one}} & free_now);
        end
    endgenerate

    // ---- the output register: loads the chosen FIFO's oldest response when `load` is 1 (rising edge) ----
    // TIMING OPT (RM-2, session 45): the granted FIFO's response by AND-OR with the one-hot grant instead of the binary index (a shift
    // by gnt_bank_idx fans out to every bit). The register loads only with gnt_any, and then gnt_onehot is one-hot at gnt_bank_idx: same value.
    // RM-3: the "FIFO empty -> take the pushed answer, else the stored one" mux is folded into the AND-OR: two selects per bank,
    // pick_new = granted and the FIFO is empty (the answer comes straight from the bank), pick_old = granted and the FIFO has it stored.
    reg [PACKET_WIDTH-1:0] gnt_packet;                            // the response of the granted FIFO, PACKET_WIDTH = 74 bits (scalar), 586 bits (VPU)
    integer          select_bank_idx;
    reg              pick_new;                           // bank k: take the answer pushed this cycle (FIFO empty)
    reg              pick_old;                           // bank k: take the oldest stored answer
    always @* begin
        gnt_packet = {PACKET_WIDTH{1'b0}};
        for (select_bank_idx = 0; select_bank_idx < NUM_BANKS; select_bank_idx = select_bank_idx + 1) begin
            pick_new = bank_response_valid[select_bank_idx] && fifo_empty[select_bank_idx] && wins_if_asking[select_bank_idx];
            pick_old = !fifo_empty[select_bank_idx] && wins_if_asking[select_bank_idx];
            gnt_packet = gnt_packet | ({PACKET_WIDTH{pick_new}} & bank_response_packet[select_bank_idx*PACKET_WIDTH +: PACKET_WIDTH])
                                | ({PACKET_WIDTH{pick_old}} & fifo_head_packet[select_bank_idx*PACKET_WIDTH +: PACKET_WIDTH]);
        end
    end
    always @(posedge clk) begin
        if (rst) begin
            merged_response_valid <= 1'b0;
            merged_response_packet  <= {PACKET_WIDTH{1'b0}};
        end else if (output_load) begin
            merged_response_valid <= gnt_any;
            if (gnt_any)
                merged_response_packet <= gnt_packet;
        end
    end

// ---- simulation-only trace: every response moved to the output register, and a STUCK message when the CPU does not read ----

endmodule

`default_nettype wire
