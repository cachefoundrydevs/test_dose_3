// ============================================================================
// l1d_ecc_fix.v  -  SECDED correction: put the flipped data bit back, given the syndrome
// ============================================================================
// IN SIMPLE WORDS  (cache_v6, PLAN_v6.md section 5)
//   l1d_ecc_syn said "one bit flipped, at code word position = syndrome". This module turns that position into a one-hot
//   flip vector over the DATA bits (a position that is a power of two names a check bit: nothing to flip in the data) and
//   XORs it into the word. The caller applies it only on a correctable error (fix_enable).
//
// STAGE / CYCLE
//   Combinational, on the S2 write path of the ECC scrub (l1d_bank_s2): the corrected line is written through the store
//   write port. Depth: a HAMMING_WIDTH-bit decode per data bit (AND of 7 literals = 2 to 3 levels) and one XOR.
//
// INSTANTIATED BY
//   l1d_bank_s2 (GRANULES = 8 copies for the hit line; 1 copy for the tag).
//
// PARAMETERS
//   DATA_WIDTH   default 64: data bits of the word;   HAMMING_WIDTH   default 7: Hamming check bits
//
// PORTS
//   data        in   DATA_WIDTH   the stored data
//   syndrome    in   HAMMING_WIDTH    position of the flipped bit (from l1d_ecc_syn)
//   fix_enable  in   1        1 = apply the correction (a correctable error)
//   fixed       out  DATA_WIDTH   the corrected data (= data when fix_enable = 0 or the error is in a check bit)
// ============================================================================
`ifndef L1D_ECC_FIX_V
`define L1D_ECC_FIX_V
`default_nettype none

module l1d_ecc_fix #(
    parameter DATA_WIDTH = 64,                                 // default 64: data bits of the word
    parameter HAMMING_WIDTH  = 7                                   // default 7: Hamming check bits
) (
    input  wire [DATA_WIDTH-1:0] data,                         // the stored data, DATA_WIDTH = 64 bits
    input  wire [HAMMING_WIDTH-1:0]  syndrome,                     // position of the flipped bit, HAMMING_WIDTH = 7 bits
    input  wire              fix_enable,                   // apply the correction
    output wire [DATA_WIDTH-1:0] fixed_data                         // the corrected data, 64 bits
);
    // ---- position number of data bit d in the code word (the same constant function as l1d_ecc_enc) ----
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

    // tm_opt iter 3 (new signals): the syndrome is decoded in two halves in parallel (SYNDROME_LOW_WIDTH low bits, HAMMING_WIDTH - SYNDROME_LOW_WIDTH high bits) into
    // one-hot vectors; each data bit then needs one AND of one bit of each (same value as fix_enable & (syndrome == DATA_BIT_POSITION)).
    localparam SYNDROME_LOW_WIDTH = HAMMING_WIDTH / 2;                           // low half of the syndrome, SYNDROME_LOW_WIDTH = 3 bits
    wire [(1 << SYNDROME_LOW_WIDTH)-1:0]           syndrome_low_onehot;               // low half decoded, 2**SYNDROME_LOW_WIDTH = 8 bits
    wire [(1 << (HAMMING_WIDTH - SYNDROME_LOW_WIDTH))-1:0] syndrome_high_onehot;               // high half decoded, 2**(HAMMING_WIDTH-SYNDROME_LOW_WIDTH) = 16 bits
    genvar low_value, high_value;                                         // loop variables: decoded values
    generate
        for (low_value = 0; low_value < (1 << SYNDROME_LOW_WIDTH); low_value = low_value + 1) begin : g_syndrome_low
            assign syndrome_low_onehot[low_value] = (syndrome[SYNDROME_LOW_WIDTH-1:0] == low_value);
        end
        for (high_value = 0; high_value < (1 << (HAMMING_WIDTH - SYNDROME_LOW_WIDTH)); high_value = high_value + 1) begin : g_syndrome_high
            assign syndrome_high_onehot[high_value] = (syndrome[HAMMING_WIDTH-1:SYNDROME_LOW_WIDTH] == high_value);
        end
    endgenerate
    wire [DATA_WIDTH-1:0] flip_mask;                                // one-hot (or zero): the data bit to put back, 64 bits
    // cache_for_synth 2026-12-01 (Genus VLOGPT-9, SYNTH_RULES S-2): the old "localparam [HAMMING_WIDTH-1:0] DATA_BIT_POSITION = find_code_position(d);" inside
    // g_flip_bit is not allowed in plain Verilog-2005 (no parameter inside a generate block), and Verilog-2005 cannot slice a
    // function result. The two slices of DATA_BIT_POSITION are now written as arithmetic on the constant function call, so both indices
    // stay constants (each data bit still picks one fixed bit of syndrome_low_onehot and one of syndrome_high_onehot, as before):
    //   DATA_BIT_POSITION[SYNDROME_LOW_WIDTH-1:0]       = find_code_position(d) % 2**SYNDROME_LOW_WIDTH                         (low SYNDROME_LOW_WIDTH = 3 bits of the position)
    //   DATA_BIT_POSITION[HAMMING_WIDTH-1:SYNDROME_LOW_WIDTH]   = (find_code_position(d) >> SYNDROME_LOW_WIDTH) % 2**(HAMMING_WIDTH - SYNDROME_LOW_WIDTH)     (the next HAMMING_WIDTH - SYNDROME_LOW_WIDTH = 4 bits)
    // equal for every position (find_code_position is never negative); checked for the real instances (64/7 and 50/6) with a script.
    genvar data_bit_idx;                                              // loop variable: data bit
    generate
        for (data_bit_idx = 0; data_bit_idx < DATA_WIDTH; data_bit_idx = data_bit_idx + 1) begin : g_flip_bit
            // find_code_position(d) = the code word position of data bit d (was DATA_BIT_POSITION, HAMMING_WIDTH = 7 bits)
            assign flip_mask[data_bit_idx] = fix_enable & syndrome_low_onehot[find_code_position(data_bit_idx) % (1 << SYNDROME_LOW_WIDTH)]
                                        & syndrome_high_onehot[(find_code_position(data_bit_idx) >> SYNDROME_LOW_WIDTH) % (1 << (HAMMING_WIDTH - SYNDROME_LOW_WIDTH))];
        end
    endgenerate
    assign fixed_data = data ^ flip_mask;

endmodule

`default_nettype wire
`endif // L1D_ECC_FIX_V
