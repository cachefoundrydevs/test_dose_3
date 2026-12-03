// ============================================================================
// l1d_maint.v  -  flush / clean sequencer of one bank
// ============================================================================
// IN SIMPLE WORDS
//   The CPU can ask for a CLEAN ("write every dirty line to memory, but keep the lines") or a FLUSH ("write every
//   dirty line to memory, then throw ALL lines away"). l1d_top starts every bank (maintenance_start) and waits until all
//   banks have pulsed maintenance_done. This file is the walking robot of ONE bank: it visits every {set, way} in turn
//   and asks the pipeline to examine that line.
//
//   clean: every dirty line is written to memory; lines stay valid (now clean, state E)
//   flush: every dirty line is written to memory; then every line is invalid (state I)
//
// THE SEQUENCE   (a state machine with named states; the walker's position is walk_set / walk_way)
//   WALK_IDLE   nothing to do                                       --maintenance_start--> WALK_WAIT_BANK_IDLE
//   WALK_WAIT_BANK_IDLE   wait until the bank has no request, MSHR or non-cacheable work left (bank_idle).
//            The CPU sends no requests during a flush / clean.   --bank_idle--> WALK_DRAIN_VC
//   WALK_DRAIN_VC  empty the victim cache: clean lines are dropped, dirty lines written back; wait until every slot is free
//            (victim_cache_drain = 1)                            --victim_cache_empty--> WALK_OFFER_TOKEN
//   WALK_OFFER_TOKEN    offer a MAINTENANCE TOKEN for (walk_set, walk_way) to Priority Select (token_valid = 1)   --token_granted--> WALK_TOKEN_RUN
//   WALK_TOKEN_RUN    the token is in the pipeline:
//              Stage 1 reads the way's state; a dirty line is read from the data array; the state becomes
//                      clean (E) or invalid (I)
//              Stage 2 puts a dirty line into a free victim-cache slot as WBPEND, so the victim cache writes it to memory
//            when Stage 2 reports (s2_result_valid):
//              s2_result_held = 1 (no free victim slot)  --> back to WALK_OFFER_TOKEN for the SAME set and way (retry)
//              otherwise next way (then next set); after the last way of the last set --> WALK_FINAL
//   WALK_FINAL  wait until every writeback has its B response (victim cache empty) --> maintenance_done pulse --> WALK_IDLE
//   It takes about 3 cycles per way plus the writebacks.
//
// WHAT KIND OF STATE MACHINE IS IT?   A Moore machine with 6 named states (outputs depend on the state only).
// TIMING OPT (M-1): the last-way / last-set compares and walk_set + 1 are kept in flops (way_is_last_q, set_is_last_q, set_plus_one_q); same cycles, same pins.
//
// PORTS (new name, old name, meaning)
//   maintenance_start                          (was start)                    start a flush or clean walk
//   maintenance_is_flush                    (was op)                       0 = clean, 1 = flush
//   victim_cache_empty                   (was vc_empty)                 every victim-cache slot is free
//   victim_cache_drain                   (was vc_drain)                 ask the victim cache to empty itself
//   token_valid                          (was refill_token_valid)                a maintenance token is offered to Priority Select
//   token_set                            (was tok_set)                  set of the token
//   token_way                            (was tok_way)                  way of the token
//   token_is_flush                    (was tok_op)                   0 = clean, 1 = flush
//   token_granted                        (was tok_gnt)                  Priority Select granted the token
//   s2_result_valid                      (was res_valid)                the token's Stage 2 result is available
//   s2_result_held                       (was res_held)                 no free victim slot: retry this way
//   maintenance_done                           (was done)                     one-cycle pulse: the walk is finished
//   maintenance_busy                           (was busy)                     a walk is running
//   bank_idle                                                           the bank has no request, MSHR or non-cacheable work left
//
// VERILOG WORDS USED IN THIS FILE
//   localparam [2:0] WALK_IDLE = 3'd0;   a named constant: the state numbers
//   case (ms) ... endcase             choose the action for the current state ms
// ============================================================================

`default_nettype none
`include "l1d_defines.vh"

module l1d_maint #(`L1D_PARAMS) (
    clk, rst,
    maintenance_start, maintenance_is_flush, bank_idle, victim_cache_empty, victim_cache_drain,
    token_valid, token_set, token_way, token_is_flush, token_granted,
    s2_result_valid, s2_result_held,
    maintenance_done, maintenance_busy
);
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"

    input  wire               clk;                        // clock: all registers change on its rising edge
    input  wire               rst;                        // synchronous reset, active high (control state goes to its idle value)
    input  wire               maintenance_start;                // start a flush or clean walk
    input  wire               maintenance_is_flush;          // 0 = clean, 1 = flush
    input  wire               bank_idle;                  // the bank has no request, MSHR or non-cacheable work left
    input  wire               victim_cache_empty;         // every victim-cache slot is free
    output wire               victim_cache_drain;         // ask the victim cache to empty itself
    // maintenance token
    output wire               token_valid;                // a maintenance token is offered to Priority Select
    output wire [INDEX_WIDTH-1:0] token_set;                  // set of the token
    output wire [WAY_WIDTH-1:0]   token_way;                  // way of the token
    output wire               token_is_flush;          // 0 = clean, 1 = flush
    input  wire               token_granted;              // Priority Select granted the token
    // result of the token (Stage 2)
    input  wire               s2_result_valid;            // the token's Stage 2 result is available
    input  wire               s2_result_held;             // no free victim slot: retry this way
    output reg                maintenance_done;                 // one-cycle pulse: the walk is finished
    output wire               maintenance_busy;                 // a walk is running

    // state numbers (see the header for what each state does)
    localparam [2:0] WALK_IDLE  = 3'd0;
    localparam [2:0] WALK_WAIT_BANK_IDLE  = 3'd1;
    localparam [2:0] WALK_DRAIN_VC = 3'd2;
    localparam [2:0] WALK_OFFER_TOKEN   = 3'd3;   // token offered
    localparam [2:0] WALK_TOKEN_RUN   = 3'd4;   // token in the pipeline
    localparam [2:0] WALK_FINAL = 3'd5;

    // the last set and way: when the walker is there, the walk is finished
    localparam [INDEX_WIDTH-1:0] LAST_SET = {INDEX_WIDTH{1'b1}};   // SETS - 1 = 63: all ones because SETS is a power of two, INDEX_WIDTH = 6 bits
    localparam [WAY_WIDTH-1:0]   LAST_WAY = {WAY_WIDTH{1'b1}};     // WAYS - 1 = 3: all ones because WAYS is a power of two, WAY_WIDTH = 2 bits

    reg [2:0]         walk_state;                                 // state of the sequencer (M_*)
    reg               walk_is_flush;                               // the requested operation, remembered at the start (clean or flush)
    reg [INDEX_WIDTH-1:0] walk_set;                              // set the walker is at
    reg [WAY_WIDTH-1:0]   walk_way;                              // way the walker is at, WAY_WIDTH = 2 bits
    // TIMING OPT (M-1, 5 GHz): the compares "walk_way == LAST_WAY", "walk_set == LAST_SET" and the incremented set "walk_set + 1" are kept in flops,
    // loaded wherever walk_set / walk_way are loaded, so the enable of walk_set (from s2_result_valid / s2_result_held) no longer waits for the
    // compares and the incrementer. Each flop equals its expression in every cycle (proof: formal check "maint" against the original).
    reg               way_is_last_q;                            // = (walk_way == LAST_WAY)
    reg               set_is_last_q;                            // = (walk_set == LAST_SET)
    reg [INDEX_WIDTH-1:0] set_plus_one_q;                          // = walk_set + 1 (wraps like walk_set), INDEX_WIDTH = 6 bits
    localparam        RESET_WAY_IS_LAST = (LAST_WAY == {WAY_WIDTH{1'b0}});   // way 0 is the last way (WAYS = 1)
    localparam        RESET_SET_IS_LAST = (LAST_SET == {INDEX_WIDTH{1'b0}}); // set 0 is the last set (SETS = 1)

    // ---- the state machine (clocked) ----
    always @(posedge clk) begin
        if (rst) begin
            walk_state    <= WALK_IDLE;
            walk_is_flush  <= MAINTENANCE_CLEAN;
            walk_set <= {INDEX_WIDTH{1'b0}};
            walk_way <= {WAY_WIDTH{1'b0}};
            way_is_last_q   <= RESET_WAY_IS_LAST;
            set_is_last_q   <= RESET_SET_IS_LAST;
            set_plus_one_q <= {INDEX_WIDTH{1'b0}} + 1'b1;
            maintenance_done  <= 1'b0;
        end else begin
            maintenance_done <= 1'b0;
            case (walk_state)
                WALK_IDLE: if (maintenance_start) begin
                    walk_is_flush  <= maintenance_is_flush;
                    walk_set <= {INDEX_WIDTH{1'b0}};
                    walk_way <= {WAY_WIDTH{1'b0}};
                    way_is_last_q   <= RESET_WAY_IS_LAST;
                    set_is_last_q   <= RESET_SET_IS_LAST;
                    set_plus_one_q <= {INDEX_WIDTH{1'b0}} + 1'b1;
                    walk_state    <= WALK_WAIT_BANK_IDLE;
                end
                WALK_WAIT_BANK_IDLE:  if (bank_idle) walk_state <= WALK_DRAIN_VC;
                WALK_DRAIN_VC: if (victim_cache_empty)  walk_state <= WALK_OFFER_TOKEN;
                WALK_OFFER_TOKEN:   if (token_granted)   walk_state <= WALK_TOKEN_RUN;
                WALK_TOKEN_RUN: if (s2_result_valid) begin
                    if (s2_result_held) begin
                        walk_state <= WALK_OFFER_TOKEN;                         // same set / way again
                    end else if (way_is_last_q && set_is_last_q) begin
                        walk_state <= WALK_FINAL;
                    end else begin
                        if (way_is_last_q) begin
                            walk_way     <= {WAY_WIDTH{1'b0}};
                            walk_set     <= set_plus_one_q;
                            way_is_last_q   <= RESET_WAY_IS_LAST;
                            set_is_last_q   <= (set_plus_one_q == LAST_SET);
                            set_plus_one_q <= set_plus_one_q + 1'b1;
                        end else begin
                            walk_way     <= walk_way + 1'b1;
                            way_is_last_q   <= ((walk_way + 1'b1) == LAST_WAY);
                        end
                        walk_state <= WALK_OFFER_TOKEN;
                    end
                end
                WALK_FINAL: if (victim_cache_empty) begin
                    maintenance_done <= 1'b1;
                    walk_state   <= WALK_IDLE;
                end
                default: walk_state <= WALK_IDLE;
            endcase
        end
    end

    // ---- outputs, read straight from the state ----
    assign victim_cache_drain  = (walk_state == WALK_DRAIN_VC) || (walk_state == WALK_FINAL);
    assign token_valid = (walk_state == WALK_OFFER_TOKEN);
    assign token_set   = walk_set;
    assign token_way   = walk_way;
    assign token_is_flush    = walk_is_flush;
    assign maintenance_busy      = (walk_state != WALK_IDLE);

// ---- simulation-only trace: state changes, held tokens, progress (every 16 sets), STUCK reports ----

endmodule

`default_nettype wire
