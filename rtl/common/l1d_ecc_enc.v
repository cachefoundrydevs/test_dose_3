// ============================================================================
// l1d_ecc_enc.v  -  SECDED encoder: the check bits of one data word (Hamming + overall parity)
// ============================================================================
// IN SIMPLE WORDS  (cache_v6, PLAN_v6.md section 5)
//   A stored word can lose a bit (a soft error). SECDED = Single Error Correction, Double Error Detection: HAMMING_WIDTH Hamming
//   check bits locate ONE flipped bit so it can be put back, and one more parity bit over everything tells a single error
//   (odd parity) from a double error (even parity, syndrome not zero). This module makes those HAMMING_WIDTH + 1 check bits for a
//   data word on its way INTO the array. l1d_ecc_syn and l1d_ecc_fix read them on the way out.
//
//   HOW THE HAMMING BITS ARE BUILT. Every bit of the code word has a position number 1, 2, 3 ... Check bit i sits at position
//   2**i; the data bits fill the other positions in order (3, 5, 6, 7, 9, ...). Check bit i = XOR of all data bits whose
//   position number has bit i set. l1d_ecc_syn recomputes them: the XOR of stored and recomputed check bits (the syndrome)
//   is the position number of the flipped bit, or 0.
//   Example (DATA_WIDTH = 4, HAMMING_WIDTH = 3): data d0..d3 at positions 3, 5, 6, 7. c0 = d0^d1^d3 (positions 3, 5, 7 have bit 0 set),
//   c1 = d0^d2^d3 (3, 6, 7), c2 = d1^d2^d3 (5, 6, 7). Flip d2 (position 6 = 110b): syndrome = 110b = 6.
//
// STAGE / CYCLE
//   Combinational: used on the write data path of the data array (S2 store / refill, S3 AMO) and the tag array (S2 refill),
//   8 copies per line (one per 64-bit granule) and one per tag write. A 64-input XOR tree is 6 XOR2 levels (about 9 gate
//   equivalents; estimate, PLAN_v6 O-6).
//
// INSTANTIATED BY
//   l1d_bank_r (data write path, GRANULES = 8 copies per bank; tag write path, 1 copy).
//
// PARAMETERS
//   DATA_WIDTH   default 64: data bits of the word
//   HAMMING_WIDTH    default 7: Hamming check bits (2**HAMMING_WIDTH must be >= DATA_WIDTH + HAMMING_WIDTH + 1; 64 -> 7, 50 -> 6)
//
// PORTS
//   data        in   DATA_WIDTH      the data word
//   check       out  HAMMING_WIDTH + 1   {overall parity, Hamming bits}: the check bits stored beside the word
// ============================================================================
`ifndef L1D_ECC_ENC_V
`define L1D_ECC_ENC_V
`default_nettype none

module l1d_ecc_enc #(
    parameter DATA_WIDTH = 64,                                 // default 64: data bits of the word
    parameter HAMMING_WIDTH  = 7                                   // default 7: Hamming check bits
) (
    input  wire [DATA_WIDTH-1:0] data,                         // the data word, DATA_WIDTH = 64 bits
    output wire [HAMMING_WIDTH:0]    check_bits                         // {overall parity, Hamming bits}, HAMMING_WIDTH + 1 = 8 bits
);
    // ---- position number of data bit d in the code word: the d-th position that is not a power of two (constant function) ----
    function integer find_code_position;
        input integer wanted_data_bit;                             // data bit number 0 .. DATA_WIDTH-1
        integer code_position;                                       // candidate position
        integer data_positions_seen;                                      // data positions passed
        integer is_power_of_two;                                   // candidate is a power of two (a check bit position)
        integer check_bit_idx;                                         // loop variable: bit of the candidate
        begin
            find_code_position = 0;
            data_positions_seen     = 0;
            for (code_position = 1; code_position <= DATA_WIDTH + HAMMING_WIDTH; code_position = code_position + 1) begin
                is_power_of_two = 0;
                for (check_bit_idx = 0; check_bit_idx <= HAMMING_WIDTH; check_bit_idx = check_bit_idx + 1)
                    if (code_position == (1 << check_bit_idx)) is_power_of_two = 1;
                if (is_power_of_two == 0) begin                              // integer flag: 0 = a data position (32-bit compare, 1-bit result)
                    if (data_positions_seen == wanted_data_bit) find_code_position = code_position;
                    data_positions_seen = data_positions_seen + 1;
                end
            end
        end
    endfunction
    // ---- the mask of Hamming bit i: data bits whose position has bit i set (constant function) ----
    function [DATA_WIDTH-1:0] build_hamming_mask;
        input integer hamming_bit;                             // Hamming bit number 0 .. HAMMING_WIDTH-1
        integer data_bit_idx;                                         // loop variable: data bit
        begin
            for (data_bit_idx = 0; data_bit_idx < DATA_WIDTH; data_bit_idx = data_bit_idx + 1)
                build_hamming_mask[data_bit_idx] = (((find_code_position(data_bit_idx) >> hamming_bit) & 1) != 0) ? 1'b1 : 1'b0;   // 1-bit test of position bit hamming_bit
        end
    endfunction

    // ---- the Hamming bits: one XOR tree per bit over the masked data ----
    // cache_for_synth 2026-12-01 (Genus VLOGPT-9, SYNTH_RULES S-2): the old "localparam [DATA_WIDTH-1:0] HAMMING_MASK = build_hamming_mask(hb);"
    // inside g_hamming_bit is not allowed in plain Verilog-2005 (no parameter inside a generate block). The constant function call
    // build_hamming_mask(hb) now stands in the XOR tree itself: same DATA_WIDTH-bit constant mask (DATA_WIDTH = 64 bits), same XOR tree, same value.
    wire [HAMMING_WIDTH-1:0] hamming_bits;                                  // HAMMING_WIDTH = 7 bits
    genvar hamming_bit_idx;                                             // loop variable: Hamming bit
    generate
        for (hamming_bit_idx = 0; hamming_bit_idx < HAMMING_WIDTH; hamming_bit_idx = hamming_bit_idx + 1) begin : g_hamming_bit
            // build_hamming_mask(hb) = the data bits that take part in Hamming bit hb (was HAMMING_MASK), a constant of DATA_WIDTH = 64 bits
            assign hamming_bits[hamming_bit_idx] = ^(data & build_hamming_mask(hamming_bit_idx));
        end
    endgenerate
    // ---- the overall parity: even parity over data and Hamming bits ----
    // tm_opt iter 1 (2026-11-19, new constant function build_parity_mask, no new signal): same value as (^data) ^ (^ham), built
    // straight from the data in ONE tree. Data bit d enters (^data) once and (^ham) once per Hamming bit that uses it, so it
    // counts in the parity when 1 + (number of those Hamming bits) is odd. The old form waited for the Hamming trees
    // (6 XOR2 levels) and then XORed their results (3 more levels); now one DATA_WIDTH = 64-input tree, 6 XOR2 levels.
    function [DATA_WIDTH-1:0] build_parity_mask;
        input integer unused_input;                               // unused: Verilog-2005 functions need an input
        integer data_bit_idx;                                         // loop variable: data bit
        integer check_bit_idx;                                         // loop variable: Hamming bit
        reg     odd_count;                                       // data bit d counts an odd number of times
        begin
            for (data_bit_idx = 0; data_bit_idx < DATA_WIDTH; data_bit_idx = data_bit_idx + 1) begin
                odd_count = 1'b1;                                // once in ^data
                for (check_bit_idx = 0; check_bit_idx < HAMMING_WIDTH; check_bit_idx = check_bit_idx + 1)
                    odd_count = odd_count ^ ((((find_code_position(data_bit_idx) >> check_bit_idx) & 1) != 0) ? 1'b1 : 1'b0);   // once in each Hamming bit that uses it
                build_parity_mask[data_bit_idx] = odd_count;
            end
        end
    endfunction
    localparam [DATA_WIDTH-1:0] PARITY_MASK = build_parity_mask(0); // the data bits of the overall parity, DATA_WIDTH = 64 bits
    assign check_bits = {^(data & PARITY_MASK), hamming_bits};

endmodule

`default_nettype wire
`endif // L1D_ECC_ENC_V
