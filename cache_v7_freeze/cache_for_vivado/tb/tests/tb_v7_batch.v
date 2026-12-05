`timescale 1ns/1ps
`include "l1d_defines.vh"
module tb_v7_batch;
`ifdef TINY
    localparam SETS = 4, WAYS = 2, LSU_BUF = 4, MSHR = 2, NCE = 1, VCS = 2, RFIFO = 2;
`else
    localparam SETS    = `L1D_SETS;
    localparam WAYS    = `L1D_WAYS;
    localparam LSU_BUF = `L1D_LSU_BUF_DEPTH;
    localparam MSHR    = `L1D_MSHR_ENTRIES;
    localparam NCE     = `L1D_MSHR_NC_ENTRIES;
    localparam VCS     = `L1D_VC_SLOTS;
    localparam RFIFO   = `L1D_RESP_FIFO_DEPTH;
`endif
`ifdef SEED
    localparam SEED0 = `SEED;
`else
    localparam SEED0 = 1;
`endif
`define TBP_SNOOP_DIRECT
`include "tb_ports_common.vh"
`include "tb_spec_common.vh"
`include "tb_v7_batch_common.vh"
`include "tb_v7_ecc_access.vh"
`include "batch/tb_v7_b01_loads.vh"
`include "batch/tb_v7_b02_stores.vh"
`include "batch/tb_v7_b03_hit_latency.vh"
`include "batch/tb_v7_b04_ways_replacement.vh"
`include "batch/tb_v7_b05_victim_cache.vh"
`include "batch/tb_v7_b06_writeback_flush_clean.vh"
`include "batch/tb_v7_b07_line_states.vh"
`include "batch/tb_v7_b08_snoop_read.vh"
`include "batch/tb_v7_b09_snoop_invalidate.vh"
`include "batch/tb_v7_b10_snoop_races.vh"
`include "batch/tb_v7_b11_ecc_data.vh"
`include "batch/tb_v7_b12_ecc_tag_scrub.vh"
`include "batch/tb_v7_b13_mshr_miss.vh"
`include "batch/tb_v7_b14_noncacheable.vh"
`include "batch/tb_v7_b15_amo.vh"
`include "batch/tb_v7_b16_lr_sc.vh"
`include "batch/tb_v7_b17_prefetch.vh"
`include "batch/tb_v7_b18_ports_banks.vh"
`include "batch/tb_v7_b19_vpu.vh"
`include "batch/tb_v7_b20_random_stress.vh"
    task run_batch_case;
        input integer b;
        input integer s;
        begin
            case (b)
                1: scen_b01(s);
                2: scen_b02(s);
                3: scen_b03(s);
                4: scen_b04(s);
                5: scen_b05(s);
                6: scen_b06(s);
                7: scen_b07(s);
                8: scen_b08(s);
                9: scen_b09(s);
                10: scen_b10(s);
                11: scen_b11(s);
                12: scen_b12(s);
                13: scen_b13(s);
                14: scen_b14(s);
                15: scen_b15(s);
                16: scen_b16(s);
                17: scen_b17(s);
                18: scen_b18(s);
                19: scen_b19(s);
                20: scen_b20(s);
                default: begin
                    errors = errors + 1;
                    $display("ERROR: batch %0d has no recipe file", b);
                end
            endcase
        end
    endtask
    initial begin : main_proc
        batch_no = 0;
        only_id  = 0;
        first_id = 0;
        if (!$value$plusargs("BATCH=%d", batch_no)) begin
            $display("ERROR: give +BATCH=n (1..20)");
            batch_no = 1;
        end
        if ($value$plusargs("ONLY=%d", only_id)) ;
        if ($value$plusargs("FIRST=%d", first_id)) ;
        init_tb;
        tc_load;
        run_batch;
        wait_drained(0);
        finish_tb("tb_v7_batch");
    end
endmodule
