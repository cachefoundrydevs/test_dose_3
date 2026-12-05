`ifndef L2_DOC_PERF_PRINT_V
`define L2_DOC_PERF_PRINT_V
`default_nettype none
module l2_doc_perf_print #(
    parameter PRINT_PERIOD = 100000,
    parameter CYC_WIDTH    = 32,
    parameter COUNT_WIDTH  = 32
) (
    input  wire                   clk,
    input  wire                   rst,
    input  wire [CYC_WIDTH-1:0]   run_cycles,
    input  wire [COUNT_WIDTH-1:0] loads_sent,
    input  wire [COUNT_WIDTH-1:0] stores_sent,
    input  wire [COUNT_WIDTH-1:0] loads_done,
    input  wire [COUNT_WIDTH-1:0] stores_done,
    input  wire [COUNT_WIDTH-1:0] loads_fast,
    input  wire [COUNT_WIDTH-1:0] loads_slow,
    input  wire [CYC_WIDTH-1:0]   load_latency_sum,
    input  wire [CYC_WIDTH-1:0]   load_latency_max,
    input  wire [COUNT_WIDTH-1:0] l2_reads,
    input  wire [COUNT_WIDTH-1:0] l2_writes,
    input  wire [COUNT_WIDTH-1:0] l2_nc_reads,
    input  wire [COUNT_WIDTH-1:0] l2_lat_count,
    input  wire [CYC_WIDTH-1:0]   l2_lat_min,
    input  wire [CYC_WIDTH-1:0]   l2_lat_max,
    input  wire [CYC_WIDTH-1:0]   l2_lat_sum,
    input  wire [COUNT_WIDTH-1:0] pf_train_records,
    input  wire [COUNT_WIDTH-1:0] pf_hints_taken,
    input  wire                   frozen
);
`ifndef SYNTHESIS
    reg [CYC_WIDTH-1:0] print_count;
    always @(posedge clk) begin : print_proc
        if (rst) begin
            print_count <= {CYC_WIDTH{1'b0}};
        end else begin
            print_count <= print_count + 1'b1;
            if ((PRINT_PERIOD != 0) && (print_count != 0) && ((print_count % PRINT_PERIOD) == 0)) begin
                $display("PERF t=%0t run_cycles=%0d loads=%0d/%0d fast=%0d slow=%0d lat_sum=%0d lat_max=%0d stores=%0d/%0d l2_reads=%0d l2_writes=%0d l2_nc=%0d l2_lat=%0d/%0d/%0d/%0d pf_train=%0d pf_hints=%0d frozen=%0d",
                         $time, run_cycles, loads_done, loads_sent, loads_fast, loads_slow, load_latency_sum,
                         load_latency_max, stores_done, stores_sent, l2_reads, l2_writes, l2_nc_reads,
                         l2_lat_count, l2_lat_min, l2_lat_max, l2_lat_sum, pf_train_records, pf_hints_taken, frozen);
            end
        end
    end
`endif
endmodule
`default_nettype wire
`endif
