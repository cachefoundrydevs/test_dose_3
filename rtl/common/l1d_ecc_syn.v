`ifndef L1D_ECC_SYN_V
`define L1D_ECC_SYN_V
`default_nettype none
module l1d_ecc_syn #(
    parameter DATA_WIDTH = 64,
    parameter HAMMING_WIDTH  = 7
) (
    input  wire [DATA_WIDTH-1:0] data,
    input  wire [HAMMING_WIDTH:0]    check_bits,
    output wire [HAMMING_WIDTH-1:0]  syndrome,
    output wire              parity_odd,
    output wire              correctable,
    output wire              uncorrectable
);
    wire [HAMMING_WIDTH:0] recomputed_check_bits;
    l1d_ecc_enc #(.DATA_WIDTH(DATA_WIDTH), .HAMMING_WIDTH(HAMMING_WIDTH)) u_ecc_encoder (
        .data  (data),
        .check_bits (recomputed_check_bits)
    );
    wire syndrome_nonzero;
    assign syndrome         = recomputed_check_bits[HAMMING_WIDTH-1:0] ^ check_bits[HAMMING_WIDTH-1:0];
    assign syndrome_nonzero = |syndrome;
    assign parity_odd    = (^data) ^ (^check_bits);
    assign correctable   = parity_odd;
    assign uncorrectable = syndrome_nonzero & ~parity_odd;
endmodule
`default_nettype wire
`endif
