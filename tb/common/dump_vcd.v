`timescale 1ns/1ps
module dump_vcd;
    reg [1023:0] dump_file;
    integer      dump_start_ns;
    integer      dump_limit_mb;
    initial begin
        if (!$value$plusargs("DUMP_FILE=%s", dump_file)) dump_file = "waves.vcd";
        if (!$value$plusargs("DUMP_START=%d", dump_start_ns)) dump_start_ns = 0;
        if (!$value$plusargs("DUMP_LIMIT_MB=%d", dump_limit_mb)) dump_limit_mb = 1000;
        $dumpfile(dump_file);
        $dumplimit(dump_limit_mb * 1024 * 1024);
        if (dump_start_ns > 0) #(dump_start_ns);
        $dumpvars(0);
    end
endmodule
