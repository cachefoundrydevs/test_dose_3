// ============================================================================
// tb_spec_atomic.v  -  spec test cases TC41 .. TC60: AMO operations, LR / SC
//                      reservation rules, non-cacheable accesses
// ============================================================================
// IN SIMPLE WORDS
//   An atomic (AMO) reads a number, changes it and writes it back in one
//   go, and answers the OLD value. LR "reserves" a line; the SC that
//   follows writes only if nothing touched the reservation in between and
//   answers 0 (written) or 1 (not written). Non-cacheable (NC) data is
//   never kept in the cache: every access goes to memory. These twenty
//   cases check each operation at its number edges and each reservation
//   rule the documents state. Written from the documents only (WORKING_v6
//   section 5, SIMPLE_GUIDE section 8, PSEUDO_v5 CC-9 .. CC-12, CC-24,
//   CC-25, CONFLICT_CORNER_CASES C-2, C-10, C-14), never from the RTL.
//
// THE CASES
//   TC41  AMOSWAP.D: old value back, new value stored
//   TC42  AMOADD.D wraps around at 64 bits
//   TC43  AMOADD.W on both words of a dword: the other word untouched
//   TC44  AMOXOR / AMOAND / AMOOR.D with 0, all-ones and mixed patterns
//   TC45  AMOMIN / AMOMAX.D at the signed edges
//   TC46  AMOMINU / AMOMAXU.D at the unsigned edges
//   TC47  32-bit MIN / MAX (signed and unsigned): only the low 32 bits of
//         word and operand count
//   TC48  AMO to a cold line: fetched, then changed
//   TC49  AMO to a line held shared (C-2): upgrade, then changed
//   TC50  64 AMOADDs with loads of the counter in between (CC-12)
//   TC51  loads of an AMO's set right after the AMO see its result
//   TC52  LR, then SC with nothing between: SC succeeds
//   TC53  SC without an LR fails
//   TC54  LR, a store to the reserved line, SC: SC fails (C-14)
//   TC55  LR A, LR B (another bank), SC B succeeds, SC A fails (C-10)
//   TC56  32-bit LR / SC: success writes only its 4 bytes
//   TC57  flush while a reservation is held: SC fails (CC-24)
//   TC58  NC load: every access goes to memory, nothing is cached
//   TC59  NC store: memory holds the value without any flush
//   TC60  NC loads and stores of every size mixed with cached hits (CC-25)
//
// PASSES WHEN
//   every check holds, every answer matches the reference model, and the
//   run prints TEST PASSED.
// DEFINES   TC=n (one case, default all), SEED=n, TINY (small cache)
// RUN TIME  +TC=n chooses the case without a new compile
// ============================================================================
`timescale 1ns/1ps
`include "l1d_defines.vh"
module tb_spec_atomic;
`ifdef TINY
    localparam SETS = 4, WAYS = 2, LSU_BUF = 4, MSHR = 2, NCE = 1,
               VCS = 2, RFIFO = 2;
`else
    localparam SETS    = `L1D_SETS;            // default 64 sets per bank
    localparam WAYS    = `L1D_WAYS;            // default 4 ways per set
    localparam LSU_BUF = `L1D_LSU_BUF_DEPTH;   // port buffer places
    localparam MSHR    = `L1D_MSHR_ENTRIES;    // default 8 per bank
    localparam NCE     = `L1D_MSHR_NC_ENTRIES; // default 2 per bank
    localparam VCS     = `L1D_VC_SLOTS;        // default 8 per bank
    localparam RFIFO   = `L1D_RESP_FIFO_DEPTH; // answer FIFO places
`endif
`ifdef SEED
    localparam SEED0 = `SEED;                  // random seed
`else
    localparam SEED0 = 1;                      // default 1
`endif
`include "tb_ports_common.vh"
`include "tb_spec_common.vh"

    // ---- rows, values and addresses used by the cases ----
    integer entry_amo;                // row of an AMO
    integer entry_load;               // row of a load
    integer entry_load_b;             // row of a second load
    integer entry_store;              // row of a store
    integer entry_lr;                 // row of an LR
    integer entry_lr_b;               // row of a second LR
    integer request_idx;              // loop variable over requests
    integer gap_idx;                  // cycles between AMO and loads
    integer reads_before;             // axi_read_count before a step
    reg              sc_ok;           // 1 = the last SC succeeded
    reg [ADDR_W-1:0] line_a;          // ADDR_W = 64 bits: a line address
    reg [ADDR_W-1:0] line_b;          // a second line
    reg [ADDR_W-1:0] word_a;          // address of one dword
    reg [WDW-1:0]    old_value;       // WDW = 64 bits: value before
    reg [WDW-1:0]    new_value;       // value after

    // one 8-byte store on the store port, waited for
    task store_dword;
        input [ADDR_W-1:0] a;
        input [WDW-1:0]    value;
        begin
            send_and_wait(ST_PORT, K_ST, 1'b0, 2'd3, a, value, OP_ADD,
                          entry_store);
        end
    endtask

    // one AMO on the store port, waited for; its answer is the old value
    task amo_wait;
        input [ADDR_W-1:0] a;
        input [1:0]        size;
        input [WDW-1:0]    operand;
        input [3:0]        op;
        begin
            send_and_wait(ST_PORT, K_AMO, 1'b0, size, a, operand, op,
                          entry_amo);
        end
    endtask

    // load a dword on P0 and compare it with the value the spec expects
    task load_expect;
        input [ADDR_W-1:0] a;
        input [WDW-1:0]    expected;
        input [8*64-1:0]   what;
        begin
            send_and_wait(0, K_LD, 1'b0, 2'd3, a, 0, OP_ADD, entry_load);
            if (got_d[entry_load] !== expected)
                $display("  got %h, expected %h", got_d[entry_load],
                         expected);
            check(got_d[entry_load] === expected, what);
        end
    endtask

    // store old_v, run one AMO with operand, check the answer (old_v) and
    // the value left in memory (expected_after)
    task amo_case_step;
        input [ADDR_W-1:0] a;
        input [WDW-1:0]    old_v;
        input [WDW-1:0]    operand;
        input [3:0]        op;
        input [WDW-1:0]    expected_after;
        input [8*64-1:0]   what;
        begin
            store_dword(a, old_v);
            amo_wait(a, 2'd3, operand, op);
            check(got_d[entry_amo] === old_v, "AMO answers the old value");
            load_expect(a, expected_after, what);
        end
    endtask

    // ---- TC41: AMOSWAP.D ----
    task case_41;
        begin
            case_begin(41, "AMOSWAP.D: old value back, new value kept");
            line_a = line_addr(1, case_set(0), 0);
            warm_line(line_a);
            amo_case_step(line_a + 8, 64'h1111_2222_3333_4444,
                          64'h5555_6666_7777_8888, OP_SWAP,
                          64'h5555_6666_7777_8888, "TC41: swap stored");
            case_end;
        end
    endtask

    // ---- TC42: AMOADD.D wraps around ----
    task case_42;
        begin
            case_begin(42, "AMOADD.D wraps around at 64 bits");
            line_a = line_addr(2, case_set(0), 1);
            warm_line(line_a);
            amo_case_step(line_a + 16, 64'hFFFF_FFFF_FFFF_FFFF, 64'd1,
                          OP_ADD, 64'd0, "TC42: all-ones + 1 = 0");
            amo_case_step(line_a + 16, 64'h8000_0000_0000_0000,
                          64'h8000_0000_0000_0000, OP_ADD, 64'd0,
                          "TC42: 2^63 + 2^63 = 0");
            amo_case_step(line_a + 16, 64'h0000_0000_FFFF_FFFF, 64'd1,
                          OP_ADD, 64'h0000_0001_0000_0000,
                          "TC42: carry from bit 31 into bit 32");
            case_end;
        end
    endtask

    // ---- TC43: AMOADD.W on each word of a dword ----
    task case_43;
        begin
            case_begin(43, "AMOADD.W on both words: other word untouched");
            line_a = line_addr(3, case_set(0), 2);
            word_a = line_a + 24;
            warm_line(line_a);
            store_dword(word_a, 64'h7FFF_FFFF_FFFF_FFFF);
            amo_wait(word_a, 2'd2, 64'd1, OP_ADD);       // low word
            check(got_d[entry_amo] === 64'h0000_0000_FFFF_FFFF,
                  "TC43: AMOADD.W answers the old low word");
            load_expect(word_a, 64'h7FFF_FFFF_0000_0000,
                        "TC43: low word wrapped, no carry upward");
            amo_wait(word_a + 4, 2'd2, 64'hDEAD_BEEF_0000_0001, OP_ADD);
            check(got_d[entry_amo] === 64'h0000_0000_7FFF_FFFF,
                  "TC43: AMOADD.W answers the old high word");
            load_expect(word_a, 64'h8000_0000_0000_0000,
                        "TC43: high word + 1, operand upper half ignored");
            case_end;
        end
    endtask

    // ---- TC44: AMOXOR / AMOAND / AMOOR.D ----
    task case_44;
        begin
            case_begin(44, "AMOXOR / AMOAND / AMOOR.D patterns");
            line_a = line_addr(4, case_set(0), 3);
            warm_line(line_a);
            amo_case_step(line_a, 64'hF0F0_F0F0_0F0F_0F0F,
                          64'hFFFF_FFFF_FFFF_FFFF, OP_XOR,
                          64'h0F0F_0F0F_F0F0_F0F0, "TC44: XOR all-ones");
            amo_case_step(line_a, 64'hF0F0_F0F0_0F0F_0F0F,
                          64'h00FF_00FF_00FF_00FF, OP_AND,
                          64'h00F0_00F0_000F_000F, "TC44: AND mask");
            amo_case_step(line_a, 64'h0000_0000_0000_0000,
                          64'h8000_0000_0000_0001, OP_OR,
                          64'h8000_0000_0000_0001, "TC44: OR edge bits");
            amo_case_step(line_a, 64'hAAAA_AAAA_AAAA_AAAA, 64'd0, OP_AND,
                          64'd0, "TC44: AND with 0");
            case_end;
        end
    endtask

    // ---- TC45: AMOMIN / AMOMAX.D signed ----
    task case_45;
        begin
            case_begin(45, "AMOMIN / AMOMAX.D at the signed edges");
            line_a = line_addr(5, case_set(0), 0);
            warm_line(line_a);
            amo_case_step(line_a + 32, 64'h8000_0000_0000_0000,
                          64'h7FFF_FFFF_FFFF_FFFF, OP_MIN,
                          64'h8000_0000_0000_0000, "TC45: MIN(-2^63, max)");
            amo_case_step(line_a + 32, 64'h8000_0000_0000_0000,
                          64'h7FFF_FFFF_FFFF_FFFF, OP_MAX,
                          64'h7FFF_FFFF_FFFF_FFFF, "TC45: MAX(-2^63, max)");
            amo_case_step(line_a + 32, 64'hFFFF_FFFF_FFFF_FFFF, 64'd0,
                          OP_MIN, 64'hFFFF_FFFF_FFFF_FFFF,
                          "TC45: MIN(-1, 0) = -1");
            amo_case_step(line_a + 32, 64'hFFFF_FFFF_FFFF_FFFF, 64'd0,
                          OP_MAX, 64'd0, "TC45: MAX(-1, 0) = 0");
            case_end;
        end
    endtask

    // ---- TC46: AMOMINU / AMOMAXU.D unsigned ----
    task case_46;
        begin
            case_begin(46, "AMOMINU / AMOMAXU.D at the unsigned edges");
            line_a = line_addr(6, case_set(0), 1);
            warm_line(line_a);
            amo_case_step(line_a + 40, 64'h8000_0000_0000_0000,
                          64'h7FFF_FFFF_FFFF_FFFF, OP_MINU,
                          64'h7FFF_FFFF_FFFF_FFFF, "TC46: MINU(2^63, ..)");
            amo_case_step(line_a + 40, 64'h8000_0000_0000_0000,
                          64'h7FFF_FFFF_FFFF_FFFF, OP_MAXU,
                          64'h8000_0000_0000_0000, "TC46: MAXU(2^63, ..)");
            amo_case_step(line_a + 40, 64'hFFFF_FFFF_FFFF_FFFF, 64'd0,
                          OP_MINU, 64'd0, "TC46: MINU(all-ones, 0) = 0");
            amo_case_step(line_a + 40, 64'hFFFF_FFFF_FFFF_FFFF, 64'd0,
                          OP_MAXU, 64'hFFFF_FFFF_FFFF_FFFF,
                          "TC46: MAXU(all-ones, 0) = all-ones");
            case_end;
        end
    endtask

    // ---- TC47: 32-bit MIN / MAX: only the low 32 bits count ----
    task case_47;
        begin
            case_begin(47, "32-bit MIN / MAX use only their own word");
            line_a = line_addr(7, case_set(0), 2);
            word_a = line_a + 48;
            warm_line(line_a);
            // high word 7FFFFFFF (positive), low word 80000000 (negative)
            store_dword(word_a, 64'h7FFF_FFFF_8000_0000);
            amo_wait(word_a, 2'd2, 64'hDEAD_BEEF_0000_0001, OP_MIN);
            load_expect(word_a, 64'h7FFF_FFFF_8000_0000,
                        "TC47: MIN.W keeps the negative low word");
            amo_wait(word_a, 2'd2, 64'hDEAD_BEEF_0000_0001, OP_MAX);
            load_expect(word_a, 64'h7FFF_FFFF_0000_0001,
                        "TC47: MAX.W takes 1 over the negative word");
            amo_wait(word_a + 4, 2'd2, 64'h0000_0001_8000_0000, OP_MINU);
            load_expect(word_a, 64'h7FFF_FFFF_0000_0001,
                        "TC47: MINU.W keeps 7FFFFFFF under 80000000");
            amo_wait(word_a + 4, 2'd2, 64'h1234_5678_FFFF_FFFF, OP_MAXU);
            load_expect(word_a, 64'hFFFF_FFFF_0000_0001,
                        "TC47: MAXU.W takes FFFFFFFF, low word kept");
            case_end;
        end
    endtask

    // ---- TC48: AMO to a cold line ----
    task case_48;
        begin
            case_begin(48, "AMO to a cold line: fetched, then changed");
            empty_cache;
            line_a = line_addr(8, case_set(0), 3);
            old_value = ref_read(line_a + 8, 2'd3);
            amo_wait(line_a + 8, 2'd3, 64'd5, OP_ADD);
            check(got_d[entry_amo] === old_value,
                  "TC48: the AMO answers the memory value");
            check_latency_above(entry_amo, MISS_ABOVE,
                                "TC48: the AMO to a cold line is a miss");
            load_expect(line_a + 8, old_value + 64'd5,
                        "TC48: memory value + 5 is kept");
            case_end;
        end
    endtask

    // ---- TC49 (C-2): AMO to a line held shared: upgrade first ----
    task case_49;
        begin
            case_begin(49, "AMO to a shared line: upgrade, then change");
            empty_cache;
            line_a = line_addr(9, case_set(0), 0);
            mem_sh_mode = 2'd2;                 // the L2 answers "shared"
            warm_line(line_a);
            mem_sh_mode = 2'd0;
            quiesce(QUIET_CYCLES);
            old_value = ref_read(line_a + 16, 2'd3);
            amo_wait(line_a + 16, 2'd3, 64'h0000_0100_0000_0001, OP_ADD);
            check(got_d[entry_amo] === old_value,
                  "TC49: the AMO answers the old value");
            check_latency_above(entry_amo, LAT1_LIMIT,
                                "TC49: the AMO waited for the upgrade");
            load_expect(line_a + 16, old_value + 64'h0000_0100_0000_0001,
                        "TC49: the changed value is kept");
            flush_and_compare("TC49: after the flush");
            case_end;
        end
    endtask

    // ---- TC50 (CC-12): 64 AMOADDs with loads in between ----
    task case_50;
        integer adds_sent;            // AMOADDs sent so far
        begin
            case_begin(50, "64 AMOADDs with loads of the counter between");
            line_a = line_addr(10, case_set(0), 1);
            word_a = line_a + 56;
            warm_line(line_a);
            store_dword(word_a, 64'd0);
            adds_sent = 0;
            while (adds_sent < 64) begin
                if (can_send(ST_PORT) && !rule_r3_clash(word_a, 1'b1)) begin
                    send(ST_PORT, K_AMO, 1'b0, 2'd3, word_a, 64'd1, OP_ADD,
                         entry_amo);
                    adds_sent = adds_sent + 1;
                end else begin
                    // loads only in cycles without an AMO (rule R3)
                    if (can_send(0))
                        send(0, K_LD, 1'b0, 2'd3, word_a, 0, OP_ADD,
                             entry_load);
                    if (can_send(1))
                        send(1, K_LD, 1'b0, 2'd3, word_a, 0, OP_ADD,
                             entry_load_b);
                end // else (load cycle)
                tick;
            end // while (adds)
            quiesce(0);
            load_expect(word_a, 64'd64, "TC50: the counter reached 64");
            case_end;
        end
    endtask

    // ---- TC51: loads of an AMO's set right after the AMO ----
    task case_51;
        begin
            case_begin(51, "loads right after an AMO see its result");
            line_a = line_addr(11, case_set(0), 2);
            line_b = line_addr(12, case_set(0), 2);     // same set
            warm_line(line_a);
            warm_line(line_b);
            quiesce(50);
            for (gap_idx = 1; gap_idx <= 4; gap_idx = gap_idx + 1) begin
                send(ST_PORT, K_AMO, 1'b0, 2'd3, line_a + 8, gap_idx,
                     OP_ADD, entry_amo);
                // same cycle: a load of another line of the same set
                send(1, K_LD, 1'b0, 2'd3, line_b + 8, 0, OP_ADD,
                     entry_load_b);
                repeat (gap_idx) tick;
                send(0, K_LD, 1'b0, 2'd3, line_a + 8, 0, OP_ADD,
                     entry_load);
                tick;
                wait_entry(entry_amo);
                wait_entry(entry_load);
                wait_entry(entry_load_b);
                check(got_t[entry_load] >= got_t[entry_amo],
                      "TC51: the load answered after the AMO");
                quiesce(20);
            end // for (gaps)
            case_end;
        end
    endtask

    // ---- TC52: LR then SC with nothing between: success ----
    task case_52;
        begin
            case_begin(52, "LR, then SC with nothing between: success");
            line_a = line_addr(13, case_set(0), 3);
            warm_line(line_a);
            send_and_wait(0, K_LR, 1'b0, 2'd3, line_a + 8, 0, OP_ADD,
                          entry_lr);
            sc_check(line_a + 8, 2'd3, got_d[entry_lr] + 64'd1, 1,
                     "TC52: SC right after its LR succeeds", sc_ok);
            load_expect(line_a + 8, ref_read(line_a + 8, 2'd3),
                        "TC52: the SC value is in the cache");
            case_end;
        end
    endtask

    // ---- TC53: SC without an LR fails ----
    task case_53;
        begin
            case_begin(53, "SC without an LR fails");
            line_a = line_addr(14, case_set(0), 0);
            line_b = line_addr(15, case_set(0), 0);
            warm_line(line_a);
            warm_line(line_b);
            // any old reservation ends with an SC (on another line)
            sc_check(line_b, 2'd3, 64'h5353, 0, "TC53: clearing SC", sc_ok);
            old_value = ref_read(line_a + 8, 2'd3);
            sc_check(line_a + 8, 2'd3, ~old_value, 2,
                     "TC53: SC with no reservation fails", sc_ok);
            load_expect(line_a + 8, old_value,
                        "TC53: the failed SC wrote nothing");
            case_end;
        end
    endtask

    // ---- TC54 (C-14): a store to the reserved line breaks the LR ----
    task case_54;
        begin
            case_begin(54, "LR, store to the reserved line, SC fails");
            line_a = line_addr(16, case_set(0), 1);
            warm_line(line_a);
            send(0, K_LR, 1'b0, 2'd3, line_a + 8, 0, OP_ADD, entry_lr);
            tick;
            send(ST_PORT, K_ST, 1'b0, 2'd3, line_a + 32,
                 64'h5454_5454_5454_5454, OP_ADD, entry_store);
            tick;
            wait_entry(entry_lr);
            wait_entry(entry_store);
            old_value = ref_read(line_a + 8, 2'd3);
            sc_check(line_a + 8, 2'd3, ~old_value, 2,
                     "TC54: SC after a store to the line fails", sc_ok);
            load_expect(line_a + 8, old_value,
                        "TC54: the failed SC wrote nothing");
            case_end;
        end
    endtask

    // ---- TC55 (C-10, CC-9): one reservation: LR B moves it from A ----
    task case_55;
        begin
            case_begin(55, "LR A, LR B: SC B succeeds, SC A fails");
            line_a = line_addr(17, case_set(0), 1);   // bank 1
            line_b = line_addr(17, case_set(0), 2);   // bank 2
            warm_line(line_a);
            warm_line(line_b);
            send_and_wait(0, K_LR, 1'b0, 2'd3, line_a, 0, OP_ADD, entry_lr);
            send_and_wait(1, K_LR, 1'b0, 2'd3, line_b, 0, OP_ADD,
                          entry_lr_b);
            sc_check(line_b, 2'd3, got_d[entry_lr_b] + 64'd7, 1,
                     "TC55: SC B (the newest LR) succeeds", sc_ok);
            sc_check(line_a, 2'd3, got_d[entry_lr] + 64'd7, 2,
                     "TC55: SC A (reservation moved) fails", sc_ok);
            case_end;
        end
    endtask

    // ---- TC56: 32-bit LR / SC writes only its word ----
    task case_56;
        begin
            case_begin(56, "LR.W / SC.W: success writes only 4 bytes");
            line_a = line_addr(18, case_set(0), 3);
            word_a = line_a + 16;
            warm_line(line_a);
            store_dword(word_a, 64'h0102_0304_0506_0708);
            send_and_wait(1, K_LR, 1'b0, 2'd2, word_a + 4, 0, OP_ADD,
                          entry_lr);
            check(got_d[entry_lr] === 64'h0000_0000_0102_0304,
                  "TC56: LR.W returns the high word");
            sc_check(word_a + 4, 2'd2, 64'hFFFF_FFFF_A5A5_5A5A, 1,
                     "TC56: SC.W succeeds", sc_ok);
            load_expect(word_a, 64'hA5A5_5A5A_0506_0708,
                        "TC56: only the 4 bytes of the SC changed");
            case_end;
        end
    endtask

    // ---- TC57 (CC-24): a flush ends the reservation ----
    task case_57;
        begin
            case_begin(57, "flush while a reservation is held: SC fails");
            line_a = line_addr(19, case_set(0), 0);
            warm_line(line_a);
            send_and_wait(0, K_LR, 1'b0, 2'd3, line_a + 24, 0, OP_ADD,
                          entry_lr);
            quiesce(10);
            pulse_and_wait(1'b1);
            old_value = ref_read(line_a + 24, 2'd3);
            sc_check(line_a + 24, 2'd3, ~old_value, 2,
                     "TC57: SC after a flush fails", sc_ok);
            load_expect(line_a + 24, old_value,
                        "TC57: the failed SC wrote nothing");
            case_end;
        end
    endtask

    // ---- TC58: NC loads always go to memory ----
    task case_58;
        begin
            case_begin(58, "NC load: every access goes to memory");
            word_a = NC_BASE + 16;
            reads_before = axi_read_count;
            send_and_wait(0, K_LD, 1'b1, 2'd3, word_a, 0, OP_ADD,
                          entry_load);
            check_latency_above(entry_load, LAT1_LIMIT,
                                "TC58: first NC load goes to memory");
            quiesce(20);
            send_and_wait(1, K_LD, 1'b1, 2'd3, word_a, 0, OP_ADD,
                          entry_load_b);
            check_latency_above(entry_load_b, LAT1_LIMIT,
                                "TC58: the same NC load again: not cached");
            check(axi_read_count >= reads_before + 2,
                  "TC58: two NC loads made two memory reads");
            case_end;
        end
    endtask

    // ---- TC59: an NC store reaches memory without a flush ----
    task case_59;
        integer byte_idx;             // loop variable over 8 bytes
        reg     memory_ok;            // 1 = the 8 bytes are in memory
        begin
            case_begin(59, "NC store: memory holds it without a flush");
            word_a = NC_BASE + LINE + 8;
            new_value = 64'h5959_ABCD_0123_9595;
            send_and_wait(ST_PORT, K_ST, 1'b1, 2'd3, word_a, new_value,
                          OP_ADD, entry_store);
            repeat (50) tick;
            memory_ok = 1'b1;
            for (byte_idx = 0; byte_idx < 8; byte_idx = byte_idx + 1)
                if (u_mem.mem[word_a[MEM_BITS-1:0] + byte_idx] !==
                    new_value[byte_idx*8 +: 8])
                    memory_ok = 1'b0;
            check(memory_ok, "TC59: the NC store is in memory, no flush");
            send_and_wait(0, K_LD, 1'b1, 2'd3, word_a, 0, OP_ADD,
                          entry_load);
            check(got_d[entry_load] === new_value,
                  "TC59: an NC load returns the stored value");
            case_end;
        end
    endtask

    // ---- TC60 (CC-25): NC of every size mixed with cached hits ----
    task case_60;
        integer port_pick;            // port chosen for a request
        integer byte_idx;             // loop variable over NC bytes
        integer bad_bytes;            // NC bytes that differ
        reg [1:0] size_pick;          // random access size 0..3
        begin
            case_begin(60, "NC of every size mixed with cached hits");
            line_a = line_addr(20, case_set(0), 1);
            warm_line(line_a);
            for (request_idx = 0; request_idx < 60;
                 request_idx = request_idx + 1) begin
                size_pick = {$random(seed)} % 4;
                word_a = NC_BASE + ({$random(seed)} % NC_LINES) * LINE +
                         (({$random(seed)} % LINE) &
                          ~((1 << size_pick) - 1));
                port_pick = {$random(seed)} % 3;
                if (port_pick == ST_PORT)
                    send_when_free(ST_PORT, K_ST, 1'b1, size_pick, word_a,
                                   {$random(seed), $random(seed)}, OP_ADD,
                                   entry_store);
                else
                    send_when_free(port_pick, K_LD, 1'b1, size_pick, word_a,
                                   0, OP_ADD, entry_load);
                // a cached hit on the other load port in the same cycle
                if (can_send(1 - (port_pick % 2)))
                    send(1 - (port_pick % 2), K_LD, 1'b0, 2'd3,
                         line_a + 8 * (request_idx % 8), 0, OP_ADD,
                         entry_load_b);
            end // for (requests)
            quiesce(50);
            bad_bytes = 0;
            for (byte_idx = 0; byte_idx < NC_LINES * LINE;
                 byte_idx = byte_idx + 1)
                if (u_mem.mem[NC_BASE + byte_idx] !==
                    ref_mem[NC_BASE + byte_idx])
                    bad_bytes = bad_bytes + 1;
            check(bad_bytes == 0, "TC60: NC memory equals the reference");
            case_end;
        end
    endtask

    // ---- the test program ----
    initial begin : test_program_proc
        init_tb;
        if (case_wanted(41)) case_41;
        if (case_wanted(42)) case_42;
        if (case_wanted(43)) case_43;
        if (case_wanted(44)) case_44;
        if (case_wanted(45)) case_45;
        if (case_wanted(46)) case_46;
        if (case_wanted(47)) case_47;
        if (case_wanted(48)) case_48;
        if (case_wanted(49)) case_49;
        if (case_wanted(50)) case_50;
        if (case_wanted(51)) case_51;
        if (case_wanted(52)) case_52;
        if (case_wanted(53)) case_53;
        if (case_wanted(54)) case_54;
        if (case_wanted(55)) case_55;
        if (case_wanted(56)) case_56;
        if (case_wanted(57)) case_57;
        if (case_wanted(58)) case_58;
        if (case_wanted(59)) case_59;
        if (case_wanted(60)) case_60;
        spec_finish("tb_spec_atomic");
    end // initial test_program_proc
endmodule
