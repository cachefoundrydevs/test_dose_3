// ============================================================================
// l1d_reservation_unit.v  -  LR/SC reservation of one bank (new in v2; its AMO line lock is retired, outputs reserved)
// ============================================================================
// IN SIMPLE WORDS
//   LR / SC needs one small memory of "what I am in the middle of". One per bank, no wire between banks.
//   (v2 also had an AMO line lock here. It is retired, see part 2 below: its outputs are kept as reserved pins, always 0.)
//
//   1. THE RESERVATION (for LR / SC, "load-reserved / store-conditional")
//        LR  reads a word and RESERVES its line:  "I want to write this soon, tell me if anybody touches it".
//        SC  writes only if the reservation is still intact; the answer tells the CPU whether it worked
//            (0 = success, 1 = fail, delivered in the response data word).
//      The reservation = {valid, line address}:
//        set by    an LR that completes (answered by a hit, or handed to an MSHR entry)
//        cleared by every SC that completes (success or fail); a store or AMO write that completes on the reserved
//                  line; a snoop on the reserved line (hit or not); evicting the reserved line (when
//                  RESERVATION_CLEAR_ON_EVICT = 1; both in Stage 1); and when a flush / clean starts.
//      Stage 2 events are OLDER than the Stage 1 event of the same cycle, so they are applied first; a Stage 1 clear
//      therefore wins over a same-cycle set.
//
//   2. THE AMO LOCK: RETIRED (reserved outputs, always 0)
//        v2 did an AMO in two halves (AMO read, then AMO write) and locked the line between them. Since
//        cache_v2_bank_pipe an AMO is ONE request computed in the cache, and l1d_bank_s2 ties s2_amo_read_completed and
//        s2_amo_write_completed to 0, so the lock could never be set. cache_v7 (step 4, 2026-12-03, user decision
//        "option B") removed the dead lock registers and the time-out counter:
//        amo_lock_valid, amo_lock_snoop_hold, amo_lock_timeout_pulse   reserved, always 0
//        amo_lock_line                                                 reserved, always 0 (LINE_ADDR_WIDTH = 58 bits)
//        The inputs s2_amo_read_completed, s2_amo_read_was_hit, s2_amo_write_completed, s2_install_valid and
//        s2_install_line_addr were read only by the lock; they stay in the port list and are unread.
//        AMO atomicity does not need the lock: the AMO is store class in l1d_book_select (no snoop, refill or maintenance
//        books while it is in R / S1 / S2 / S3), and amo_write_next / the R-stage kill keep CPU requests out.
//
//   sc_reservation_matches compares the reservation with the line of the SC that is in Stage 1 (the SC check);
//   l1d_bank ANDs it with its own Stage 2 term.
//
// WHAT KIND OF STATE MACHINE IS IT?
//   One 2-state reservation machine (none / reserved). Outputs are Moore (register outputs) except
//   sc_reservation_matches, which also depends on the Stage 1 line. 59 flip-flops per bank (1 valid + 58 line bits;
//   it was 132 with the retired lock).
//
// PORTS (new name, old name, meaning)
//   sc_check_line_addr                   (was chk_line)                 line of the SC in Stage 1 (for the reservation check)
//   sc_reservation_matches               (was sc_match)                 a reservation is valid on sc_check_line_addr
//   s2_line_addr                         (was s2_line_addr)                  line address of the request completing in Stage 2
//   s2_lr_completed                      (was s2_lr_completed)                    an LR completed in Stage 2
//   s2_sc_completed                      (was s2_sc_completed)                    an SC completed in Stage 2 (success or fail)
//   s2_write_completed                   (was s2_write_completed)                    a store completed in Stage 2
//   s2_amo_read_completed                (was s2_amo_read_completed)                  an AMO read completed in Stage 2 (unread: lock retired; always 0)
//   s2_amo_read_was_hit                  (was ev_amor_hit)              ... and it was answered by a cache hit (unread: lock retired)
//   s2_amo_write_completed               (was s2_amo_write_completed)                  an AMO write completed in Stage 2 (unread: lock retired; always 0)
//   s2_install_valid                     (was inst_valid)               a refill installs a line in Stage 2 (unread: lock retired)
//   s2_install_line_addr                 (was inst_line)                line address of that install (unread: lock retired)
//   s1_clear_valid                       (was s1_clr)                   Stage 1 snoop or eviction: clear a reservation on s1_clear_line_addr
//   s1_clear_line_addr                   (was s1_clr_line)              line of that snoop or eviction (CB-3: debug print and check only)
//   clear_line_is_s2_line                     (new in CB-3)                  s1_clear_line_addr == s2_line_addr, made in l1d_bank_s1 from flops
//   clear_line_is_reservation                    (new in CB-3)                  s1_clear_line_addr == reservation_line_addr, made in l1d_bank_s1
//   maintenance_clear                          (was maint_clr)                a flush/clean starts: clear the reservation
//   other_bank_reservation_clear                 (new in A2)                    an LR or SC completed in ANOTHER bank (one cycle late): drop this reservation
//   reservation_valid                    (was rsv_valid)                an LR reservation is held
//   reservation_line_addr                (was rsv_line)                 line address of the reservation
//   amo_lock_valid                       (was amo_lock_valid)               reserved, always 0 (was: an AMO lock is held)
//   amo_lock_snoop_hold                  (was amo_lock_snoop_hold)                 reserved, always 0 (was: snoops to the locked line are held)
//   amo_lock_line                        (was amo_lock_line)                reserved, always 0 (was: line address of the AMO lock)
//   amo_lock_timeout_pulse               (was to_err)                   reserved, always 0 (was: the lock timed out)
//
// VERILOG WORDS USED IN THIS FILE
//   output reg x    a register that holds its value until it is written (flip-flop)
//   always @*       the "next value" logic (reservation_valid_after_s2, reservation_line_after_s2) written like a program, no clock
//   assign x = 1'b0 a constant output (the reserved lock pins)
// ============================================================================

`default_nettype none
`include "l1d_defines.vh"

module l1d_reservation_unit #(`L1D_PARAMS) (
    clk, rst,
    sc_check_line_addr, sc_reservation_matches,
    s2_line_addr, s2_lr_completed, s2_sc_completed, s2_write_completed, s2_amo_read_completed, s2_amo_read_was_hit, s2_amo_write_completed,
    s2_install_valid, s2_install_line_addr,
    s1_clear_valid, s1_clear_line_addr, clear_line_is_s2_line, clear_line_is_reservation,
    maintenance_clear,
    other_bank_reservation_clear,
    reservation_valid, reservation_line_addr,
    amo_lock_valid, amo_lock_snoop_hold, amo_lock_line, amo_lock_timeout_pulse
);
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"

    input  wire                   clk;                    // clock: all registers change on its rising edge
    input  wire                   rst;                    // synchronous reset, active high (control state goes to its idle value)
    // Stage 1: SC check
    input  wire [LINE_ADDR_WIDTH-1:0] sc_check_line_addr;     // line of the SC in Stage 1 (for the reservation check)
    output wire                   sc_reservation_matches; // a reservation is valid on sc_check_line_addr
    // Stage 2: completions of the LSU request in Stage 2 (all on s2_line_addr)
    input  wire [LINE_ADDR_WIDTH-1:0] s2_line_addr;           // line address of the request completing in Stage 2
    input  wire                   s2_lr_completed;        // an LR completed in Stage 2
    input  wire                   s2_sc_completed;        // an SC completed in Stage 2 (success or fail)
    input  wire                   s2_write_completed;     // a store completed in Stage 2
    // the next five inputs fed only the retired AMO lock: kept in the port list, unread (reserved)
    input  wire                   s2_amo_read_completed;  // an AMO read completed in Stage 2 (unread; tied to 0 in l1d_bank_s2)
    input  wire                   s2_amo_read_was_hit;    // ... and it was answered by a cache hit (unread)
    input  wire                   s2_amo_write_completed; // an AMO write completed in Stage 2 (unread; tied to 0 in l1d_bank_s2)
    // Stage 2: a refill / swap installed inst_line
    input  wire                   s2_install_valid;       // a refill installs a line in Stage 2 (unread)
    input  wire [LINE_ADDR_WIDTH-1:0] s2_install_line_addr;   // line address of that install (unread), LINE_ADDR_WIDTH = 58 bits
    // Stage 1: snoop on a line, or eviction of a line
    input  wire                   s1_clear_valid;         // Stage 1 snoop or eviction: clear a reservation on s1_clear_line_addr
    input  wire [LINE_ADDR_WIDTH-1:0] s1_clear_line_addr;     // line of that snoop or eviction (CB-3: debug print and check only)
    // TIMING OPT (CB-3, 2026-11-26), part b: the two compares of the clear line, made in l1d_bank_s1 from flops
    input  wire                   clear_line_is_s2_line;       // s1_clear_line_addr == s2_line_addr, combinational (u_s1)
    input  wire                   clear_line_is_reservation;      // s1_clear_line_addr == reservation_line_addr, combinational (u_s1)
    // flush / clean start
    input  wire                   maintenance_clear;            // a flush/clean starts: clear the reservation
    // A2: one reservation for the whole cache (RISC-V: one reservation per hart), so an LR or SC in another bank ends it here
    input  wire                   other_bank_reservation_clear;   // registered in l1d_top: an LR or SC completed in another bank last cycle
    // state
    output reg                    reservation_valid;      // an LR reservation is held
    output reg  [LINE_ADDR_WIDTH-1:0] reservation_line_addr;  // line address of the reservation
    // retired AMO lock: reserved outputs, constant 0 (kept so the port list and the parents stay the same)
    output wire                   amo_lock_valid;         // reserved, always 0 (was: an AMO lock is held)
    output wire                   amo_lock_snoop_hold;    // reserved, always 0 (was: snoops to the locked line are held)
    output wire [LINE_ADDR_WIDTH-1:0] amo_lock_line;          // reserved, always 0 (was: line address of the AMO lock), LINE_ADDR_WIDTH = 58 bits
    output wire                   amo_lock_timeout_pulse; // reserved, always 0 (was: one-cycle pulse, the lock timed out)

    // SC check: a reservation exists and it is on the line of the SC in Stage 1
    // An SC matches only when the reservation is still valid, was not just taken over by another bank (other_bank_reservation_clear),
    // and is on the same line.
    assign sc_reservation_matches = reservation_valid && !other_bank_reservation_clear && (reservation_line_addr == sc_check_line_addr);

    // ---- reservation: first the next value caused by the request completing in Stage 2 (reservation_valid_after_s2, reservation_line_after_s2 = "valid" and "line"),
    //      then the Stage 1 clear (snoop / eviction) is applied on top ----
    reg                   reservation_valid_after_s2;
    reg [LINE_ADDR_WIDTH-1:0] reservation_line_after_s2;
    // Stage 2 events: an LR sets the reservation; an SC always clears it (success or fail); a store to the reserved line clears it
    always @* begin
        reservation_valid_after_s2 = reservation_valid && !other_bank_reservation_clear;   // keep it, unless an LR/SC in another bank ended it
        reservation_line_after_s2 = reservation_line_addr;
        if (s2_lr_completed) begin
            reservation_valid_after_s2 = 1'b1;
            reservation_line_after_s2 = s2_line_addr;
        end else if (s2_sc_completed) begin
            reservation_valid_after_s2 = 1'b0;
        end else if (s2_write_completed && reservation_valid && (reservation_line_addr == s2_line_addr)) begin
            reservation_valid_after_s2 = 1'b0;
        end
    end
    // a snoop or eviction in Stage 1 hits the (new) reservation line: clear it
    // TIMING OPT (CB-3, 2026-11-26), part b: no 58-bit compare behind a late select.
    // Before: s1_clear_hits_reservation = s1_clear_valid && reservation_valid_after_s2 && (reservation_line_after_s2 == s1_clear_line_addr). reservation_line_after_s2 is
    // s2_lr_completed ? s2_line_addr : reservation_line_addr (block above: only the LR branch writes
    // reservation_line_after_s2). The late LR bit (S2 decision, about 356 ps) selected 58 bits and a 58-bit compare came
    // after it (F1, -345.2 ps); the clear line itself is the late S1 victim (F3, -343.7 ps). Now u_s1
    // compares the clear line with s2_line_addr and with the reservation line from flops (an eviction's
    // per-way compares picked by the victim one-hot last) and the LR bit picks one result bit:
    //   (reservation_line_after_s2 == clear) = s2_lr_completed ? (s2_line_addr == clear) : (reservation_line_addr == clear)
    // Worked example: reservation on line A; an LR on line B completes in S2 (reservation_line_after_s2 = B); S1 evicts
    //   line B: clear_line_is_s2_line = 1, clear_line_is_reservation = 0 -> s1_clear_hits_reservation = 1 (old: B == B).
    //   Same cycle without the LR: reservation_line_after_s2 = A -> clear_line_is_reservation = 0 -> 0 (old: A == B is 0).
    wire s1_clear_hits_reservation = s1_clear_valid && reservation_valid_after_s2 && (s2_lr_completed ? clear_line_is_s2_line : clear_line_is_reservation);

    // the reservation registers (also cleared when a flush / clean starts)
    always @(posedge clk) begin
        if (rst) begin
            reservation_valid <= 1'b0;
            reservation_line_addr  <= {LINE_ADDR_WIDTH{1'b0}};
        end else begin
            reservation_valid <= reservation_valid_after_s2 && !s1_clear_hits_reservation && !maintenance_clear;
            reservation_line_addr  <= reservation_line_after_s2;
        end
    end

    // ---------------- retired AMO lock: reserved outputs ----------------
    // Step 4 (2026-12-03, option B): the lock registers, the time-out counter and the TIMEOUT_* localparams are removed.
    // Same value as before in every cycle: the lock was set only by s2_amo_read_completed, which l1d_bank_s2 ties to 0, so
    // after reset every lock register stayed 0 (the time-out pulse needs a held lock, so it stayed 0 too). No path changes.
    assign amo_lock_valid         = 1'b0;                        // reserved, always 0
    assign amo_lock_snoop_hold    = 1'b0;                        // reserved, always 0
    assign amo_lock_line          = {LINE_ADDR_WIDTH{1'b0}};     // reserved, always 0, LINE_ADDR_WIDTH = 58 bits
    assign amo_lock_timeout_pulse = 1'b0;                        // reserved, always 0

// ---- simulation-only trace: reservation changes ----

endmodule

`default_nettype wire
