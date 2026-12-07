`ifndef DCACHE_V7_V14_COMPAT_V
`define DCACHE_V7_V14_COMPAT_V
`default_nettype none
`include "l1d_defines.vh"
module dcache_v7_v14_compat #(
    parameter L2_MODEL                        = 1,
    parameter L2_MODEL_INIT_FILE              = "rom_image.hex",
    parameter L2_LATENCY                      = 7,
    parameter PERF_PRINT_PERIOD               = 100000,
    parameter PERF_STOP_AFTER_LOADS           = 0,
    parameter ENABLE_PF                       = 1
) (
    input  wire                              clk,
    input  wire                              rst,
    input  wire                              flush,
    input  wire                              clean,
    input  wire                              valid_cpu,
    input  wire                              cachable,
    input  wire                              rd_wr_cpu,
    input  wire [1:0]        mem_size_cpu,
    input  wire [1:0]       master_id_from_cpu,
    input  wire [2:0]             idx_from_cpu,
    input  wire [63:0]           PC_from_cpu,
    input  wire [63:0]             inst_pc_from_cpu,
    input  wire [63:0]     data_from_cpu,
    output wire                              axi_arvalid,
    output wire [63:0]           axi_araddr,
    output wire [5:0]   axi_arid,
    output wire [2:0]                axi_arlen,
    output wire [2:0]                        axi_arsize,
    output wire [1:0]                        axi_arburst,
    output wire                              axi_arlock,
    output wire [3:0]                        axi_arcache,
    output wire [2:0]                        axi_arprot,
    output wire [3:0]                        axi_arqos,
    input  wire                              axi_arready,
    input  wire                              axi_rvalid,
    input  wire [127:0]     axi_rdata,
    input  wire [5:0]   axi_rid,
    input  wire [1:0]                        axi_rres,
    input  wire                              axi_rlast,
    output wire                              axi_rready,
    output wire                              axi_wr_arvalid,
    output wire [63:0]           axi_wr_araddr,
    output wire [8:0]  axi_wr_arid,
    output wire [2:0]                axi_wr_arlen,
    output wire [2:0]                        axi_wr_arsize,
    output wire [1:0]                        axi_wr_arburst,
    output wire                              axi_wr_arlock,
    output wire [3:0]                        axi_wr_arcache,
    output wire [2:0]                        axi_wr_arprot,
    output wire [3:0]                        axi_wr_arqos,
    input  wire                              axi_wr_arready,
    output wire                              axi_wr_d_valid,
    output wire                              axi_wr_d_last,
    output wire [127:0]     axi_wr_d_data,
    output wire [8:0]  axi_wr_d_id,
    output wire [15:0]          axi_wr_strobe,
    input  wire                              axi_wr_d_ready,
    input  wire                              axi_wr_res_valid,
    input  wire [1:0]                        axi_wr_res_error_info,
    input  wire [8:0]  axi_wr_res_addr_id,
    output wire                              axi_wr_res_ready,
    output wire                              stop,
    input  wire                              read_enable_from_lsu,
    output wire                              clean_complete,
    output wire                              flush_complete,
    output wire                              mem_err,
    output wire                              final_r_cache_hit_from_sheduler,
    output wire                              final_r_hit_rd_wr_from_sheduler,
    output wire [1:0]        final_r_mem_size_from_sheduler,
    output wire [1:0]       final_r_master_id_from_sheduler,
    output wire [2:0]             final_r_idx_from_sheduler,
    output wire [63:0]     final_r_data_from_sheduler
);
    wire [3:0]                    l2_request_valid;
    wire [3:0]                    l2_request_ready;
    wire [2351:0]   l2_request_packet;
    wire [3:0]                    l2_request_nc;
    wire [255:0]       l2_request_mask;
    wire [3:0]                    l2_response_valid;
    wire [3:0]                    l2_response_ready;
    wire [2087:0]   l2_response_packet;
    wire [3:0]                    l2_response_error;
    wire                                    snoop_valid_off;
    wire [64:0]             snoop_packet_off;
    wire [3:0]                    snoop_ready_nc;
    wire [3:0]                    snoop_answer_valid_nc;
    wire [2063:0]   snoop_answer_packet_nc;
    wire                                    snoop_answer_ready_on;
    wire                                    atomic_off;
    wire [3:0]                              amo_operation_off;
    wire                                    prefetch_on;
    wire                                    amo_lock_timeout_nc;
    wire                                    ecc_correctable_nc;
    wire                                    ecc_uncorrectable_nc;
    wire [23:0]        bank_axi_arid;
    wire [255:0]       bank_axi_araddr;
    wire [31:0]      bank_axi_arlen;
    wire [11:0]                  bank_axi_arsize;
    wire [7:0]                  bank_axi_arburst;
    wire [15:0]                  bank_axi_arcache;
    wire [11:0]                  bank_axi_arprot;
    wire [3:0]                    bank_axi_arvalid;
    wire [3:0]                    bank_axi_arready;
    wire [5:0]                  bank_axi_rid;
    wire [127:0]           bank_axi_rdata;
    wire [1:0]                              bank_axi_rresp;
    wire                                    bank_axi_rlast;
    wire [3:0]                    bank_axi_rvalid;
    wire [3:0]                    bank_axi_rready;
    wire [23:0]        bank_axi_awid;
    wire [255:0]       bank_axi_awaddr;
    wire [31:0]      bank_axi_awlen;
    wire [11:0]                  bank_axi_awsize;
    wire [7:0]                  bank_axi_awburst;
    wire [15:0]                  bank_axi_awcache;
    wire [11:0]                  bank_axi_awprot;
    wire [3:0]                    bank_axi_awvalid;
    wire [3:0]                    bank_axi_awready;
    wire [511:0] bank_axi_wdata;
    wire [63:0]       bank_axi_wstrb;
    wire [3:0]                    bank_axi_wlast;
    wire [3:0]                    bank_axi_wvalid;
    wire [3:0]                    bank_axi_wready;
    wire [5:0]                  bank_axi_bid;
    wire [1:0]                              bank_axi_bresp;
    wire [3:0]                    bank_axi_bvalid;
    wire [3:0]                    bank_axi_bready;
    wire [7:0]                axi_read_len;
    wire [7:0]                axi_write_len;
    wire [3:0]                    pf_train_probe;
    wire [3:0]                    pf_hint_probe;
    wire [31:0]               perf_run_cycles;
    wire [31:0]             perf_loads_sent;
    wire [31:0]             perf_stores_sent;
    wire [31:0]             perf_loads_done;
    wire [31:0]             perf_stores_done;
    wire [31:0]             perf_loads_fast;
    wire [31:0]             perf_loads_slow;
    wire [31:0]               perf_load_latency_sum;
    wire [31:0]               perf_load_latency_max;
    wire [31:0]             perf_l2_reads;
    wire [31:0]             perf_l2_writes;
    wire [31:0]             perf_l2_nc_reads;
    wire [31:0]             perf_l2_lat_count;
    wire [31:0]               perf_l2_lat_min;
    wire [31:0]               perf_l2_lat_max;
    wire [31:0]               perf_l2_lat_sum;
    wire [31:0]             perf_pf_train_records;
    wire [31:0]             perf_pf_hints_taken;
    wire                                    perf_frozen;
    genvar                                  bank_gen;
    assign snoop_valid_off       = 1'b0;
    assign snoop_packet_off      = {65{1'b0}};
    assign snoop_answer_ready_on = 1'b1;
    assign atomic_off            = 1'b0;
    assign amo_operation_off     = 4'd0;
    assign prefetch_on           = 1'b1;
    l1d_top_single_port u_cache (
        .clk                       (clk),
        .rst                       (rst),
        .flush_request             (flush),
        .clean_request             (clean),
        .flush_complete            (flush_complete),
        .clean_complete            (clean_complete),
        .cpu_request_valid         (valid_cpu),
        .cpu_request_cacheable     (cachable),
        .cpu_request_is_write      (rd_wr_cpu),
        .cpu_request_size          (mem_size_cpu),
        .cpu_request_master_id     (master_id_from_cpu),
        .cpu_request_rob_index     (idx_from_cpu),
        .cpu_request_addr          (PC_from_cpu),
        .cpu_request_pc            (inst_pc_from_cpu),
        .cpu_request_store_data    (data_from_cpu),
        .cpu_request_is_atomic     (atomic_off),
        .cpu_request_atomic_is_amo (atomic_off),
        .cpu_request_amo_operation (amo_operation_off),
        .input_queue_full          (stop),
        .pf_enable                 (prefetch_on),
        .lsu_response_read_enable  (read_enable_from_lsu),
        .lsu_response_valid        (final_r_cache_hit_from_sheduler),
        .lsu_response_is_write_ack (final_r_hit_rd_wr_from_sheduler),
        .lsu_response_size         (final_r_mem_size_from_sheduler),
        .lsu_response_master_id    (final_r_master_id_from_sheduler),
        .lsu_response_rob_index    (final_r_idx_from_sheduler),
        .lsu_response_data         (final_r_data_from_sheduler),
        .l2_error_sticky           (mem_err),
        .amo_lock_timeout_sticky   (amo_lock_timeout_nc),
        .ecc_correctable_pulse     (ecc_correctable_nc),
        .ecc_uncorrectable_sticky  (ecc_uncorrectable_nc),
        .l1_dcache_req_valid_b0       (l2_request_valid[0]),
        .l1_dcache_req_b0             (l2_request_packet[0*588 +: 588]),
        .l1_dcache_req_nc_b0          (l2_request_nc[0]),
        .l1_dcache_req_mask_b0        (l2_request_mask[0*64 +: 64]),
        .s0_dcache_req_ready_b0       (l2_request_ready[0]),
        .l1d_rsp_valid_b0             (l2_response_valid[0]),
        .l1d_rsp_data_b0              (l2_response_packet[0*522 +: 522]),
        .l1d_rsp_err_b0               (l2_response_error[0]),
        .l1d_rsp_ready_b0             (l2_response_ready[0]),
        .l1d_snp_valid_b0             (snoop_valid_off),
        .l1d_snp_data_b0              (snoop_packet_off),
        .l1d_snp_ready_b0             (snoop_ready_nc[0]),
        .l1d_ans_valid_b0             (snoop_answer_valid_nc[0]),
        .l1d_ans_data_b0              (snoop_answer_packet_nc[0*516 +: 516]),
        .l1d_ans_ready_b0             (snoop_answer_ready_on),
        .l1_dcache_req_valid_b1       (l2_request_valid[1]),
        .l1_dcache_req_b1             (l2_request_packet[1*588 +: 588]),
        .l1_dcache_req_nc_b1          (l2_request_nc[1]),
        .l1_dcache_req_mask_b1        (l2_request_mask[1*64 +: 64]),
        .s0_dcache_req_ready_b1       (l2_request_ready[1]),
        .l1d_rsp_valid_b1             (l2_response_valid[1]),
        .l1d_rsp_data_b1              (l2_response_packet[1*522 +: 522]),
        .l1d_rsp_err_b1               (l2_response_error[1]),
        .l1d_rsp_ready_b1             (l2_response_ready[1]),
        .l1d_snp_valid_b1             (snoop_valid_off),
        .l1d_snp_data_b1              (snoop_packet_off),
        .l1d_snp_ready_b1             (snoop_ready_nc[1]),
        .l1d_ans_valid_b1             (snoop_answer_valid_nc[1]),
        .l1d_ans_data_b1              (snoop_answer_packet_nc[1*516 +: 516]),
        .l1d_ans_ready_b1             (snoop_answer_ready_on),
        .l1_dcache_req_valid_b2       (l2_request_valid[2]),
        .l1_dcache_req_b2             (l2_request_packet[2*588 +: 588]),
        .l1_dcache_req_nc_b2          (l2_request_nc[2]),
        .l1_dcache_req_mask_b2        (l2_request_mask[2*64 +: 64]),
        .s0_dcache_req_ready_b2       (l2_request_ready[2]),
        .l1d_rsp_valid_b2             (l2_response_valid[2]),
        .l1d_rsp_data_b2              (l2_response_packet[2*522 +: 522]),
        .l1d_rsp_err_b2               (l2_response_error[2]),
        .l1d_rsp_ready_b2             (l2_response_ready[2]),
        .l1d_snp_valid_b2             (snoop_valid_off),
        .l1d_snp_data_b2              (snoop_packet_off),
        .l1d_snp_ready_b2             (snoop_ready_nc[2]),
        .l1d_ans_valid_b2             (snoop_answer_valid_nc[2]),
        .l1d_ans_data_b2              (snoop_answer_packet_nc[2*516 +: 516]),
        .l1d_ans_ready_b2             (snoop_answer_ready_on),
        .l1_dcache_req_valid_b3       (l2_request_valid[3]),
        .l1_dcache_req_b3             (l2_request_packet[3*588 +: 588]),
        .l1_dcache_req_nc_b3          (l2_request_nc[3]),
        .l1_dcache_req_mask_b3        (l2_request_mask[3*64 +: 64]),
        .s0_dcache_req_ready_b3       (l2_request_ready[3]),
        .l1d_rsp_valid_b3             (l2_response_valid[3]),
        .l1d_rsp_data_b3              (l2_response_packet[3*522 +: 522]),
        .l1d_rsp_err_b3               (l2_response_error[3]),
        .l1d_rsp_ready_b3             (l2_response_ready[3]),
        .l1d_snp_valid_b3             (snoop_valid_off),
        .l1d_snp_data_b3              (snoop_packet_off),
        .l1d_snp_ready_b3             (snoop_ready_nc[3]),
        .l1d_ans_valid_b3             (snoop_answer_valid_nc[3]),
        .l1d_ans_data_b3              (snoop_answer_packet_nc[3*516 +: 516]),
        .l1d_ans_ready_b3             (snoop_answer_ready_on)
    );
    generate
        for (bank_gen = 0; bank_gen < 4; bank_gen = bank_gen + 1) begin : g_l2_bank
            l2_doc_bank #(
                .L2_MODEL           (L2_MODEL),
                .L2_MODEL_INIT_FILE (L2_MODEL_INIT_FILE),
                .L2_LATENCY         (L2_LATENCY)
            ) u_l2_bank (
                .clk                 (clk),
                .rst                 (rst),
                .l1_dcache_req_valid (l2_request_valid[bank_gen]),
                .l1_dcache_req       (l2_request_packet[bank_gen*588 +: 588]),
                .l1_dcache_req_nc    (l2_request_nc[bank_gen]),
                .l1_dcache_req_mask  (l2_request_mask[bank_gen*64 +: 64]),
                .s0_dcache_req_ready (l2_request_ready[bank_gen]),
                .l1d_rsp_ready       (l2_response_ready[bank_gen]),
                .l1d_rsp_valid       (l2_response_valid[bank_gen]),
                .l1d_rsp_data        (l2_response_packet[bank_gen*522 +: 522]),
                .l1d_rsp_err         (l2_response_error[bank_gen]),
                .m_axi_arready       (bank_axi_arready[bank_gen]),
                .m_axi_arid          (bank_axi_arid[bank_gen*6 +: 6]),
                .m_axi_araddr        (bank_axi_araddr[bank_gen*64 +: 64]),
                .m_axi_arlen         (bank_axi_arlen[bank_gen*8 +: 8]),
                .m_axi_arsize        (bank_axi_arsize[bank_gen*3 +: 3]),
                .m_axi_arburst       (bank_axi_arburst[bank_gen*2 +: 2]),
                .m_axi_arcache       (bank_axi_arcache[bank_gen*4 +: 4]),
                .m_axi_arprot        (bank_axi_arprot[bank_gen*3 +: 3]),
                .m_axi_arvalid       (bank_axi_arvalid[bank_gen]),
                .m_axi_rid           (bank_axi_rid),
                .m_axi_rdata         (bank_axi_rdata),
                .m_axi_rresp         (bank_axi_rresp),
                .m_axi_rlast         (bank_axi_rlast),
                .m_axi_rvalid        (bank_axi_rvalid[bank_gen]),
                .m_axi_rready        (bank_axi_rready[bank_gen]),
                .m_axi_awready       (bank_axi_awready[bank_gen]),
                .m_axi_awid          (bank_axi_awid[bank_gen*6 +: 6]),
                .m_axi_awaddr        (bank_axi_awaddr[bank_gen*64 +: 64]),
                .m_axi_awlen         (bank_axi_awlen[bank_gen*8 +: 8]),
                .m_axi_awsize        (bank_axi_awsize[bank_gen*3 +: 3]),
                .m_axi_awburst       (bank_axi_awburst[bank_gen*2 +: 2]),
                .m_axi_awcache       (bank_axi_awcache[bank_gen*4 +: 4]),
                .m_axi_awprot        (bank_axi_awprot[bank_gen*3 +: 3]),
                .m_axi_awvalid       (bank_axi_awvalid[bank_gen]),
                .m_axi_wready        (bank_axi_wready[bank_gen]),
                .m_axi_wdata         (bank_axi_wdata[bank_gen*128 +: 128]),
                .m_axi_wstrb         (bank_axi_wstrb[bank_gen*16 +: 16]),
                .m_axi_wlast         (bank_axi_wlast[bank_gen]),
                .m_axi_wvalid        (bank_axi_wvalid[bank_gen]),
                .m_axi_bid           (bank_axi_bid),
                .m_axi_bresp         (bank_axi_bresp),
                .m_axi_bvalid        (bank_axi_bvalid[bank_gen]),
                .m_axi_bready        (bank_axi_bready[bank_gen])
            );
        end
    endgenerate
    l2_bank_axi_merge u_axi_merge (
        .clk           (clk),
        .rst           (rst),
        .bank_arid     (bank_axi_arid),
        .bank_araddr   (bank_axi_araddr),
        .bank_arlen    (bank_axi_arlen),
        .bank_arsize   (bank_axi_arsize),
        .bank_arburst  (bank_axi_arburst),
        .bank_arcache  (bank_axi_arcache),
        .bank_arprot   (bank_axi_arprot),
        .bank_arvalid  (bank_axi_arvalid),
        .bank_arready  (bank_axi_arready),
        .bank_rid      (bank_axi_rid),
        .bank_rdata    (bank_axi_rdata),
        .bank_rresp    (bank_axi_rresp),
        .bank_rlast    (bank_axi_rlast),
        .bank_rvalid   (bank_axi_rvalid),
        .bank_rready   (bank_axi_rready),
        .bank_awid     (bank_axi_awid),
        .bank_awaddr   (bank_axi_awaddr),
        .bank_awlen    (bank_axi_awlen),
        .bank_awsize   (bank_axi_awsize),
        .bank_awburst  (bank_axi_awburst),
        .bank_awcache  (bank_axi_awcache),
        .bank_awprot   (bank_axi_awprot),
        .bank_awvalid  (bank_axi_awvalid),
        .bank_awready  (bank_axi_awready),
        .bank_wdata    (bank_axi_wdata),
        .bank_wstrb    (bank_axi_wstrb),
        .bank_wlast    (bank_axi_wlast),
        .bank_wvalid   (bank_axi_wvalid),
        .bank_wready   (bank_axi_wready),
        .bank_bid      (bank_axi_bid),
        .bank_bresp    (bank_axi_bresp),
        .bank_bvalid   (bank_axi_bvalid),
        .bank_bready   (bank_axi_bready),
        .m_axi_arready (axi_arready),
        .m_axi_arid    (axi_arid),
        .m_axi_araddr  (axi_araddr),
        .m_axi_arlen   (axi_read_len),
        .m_axi_arsize  (axi_arsize),
        .m_axi_arburst (axi_arburst),
        .m_axi_arcache (axi_arcache),
        .m_axi_arprot  (axi_arprot),
        .m_axi_arvalid (axi_arvalid),
        .m_axi_rid     (axi_rid),
        .m_axi_rdata   (axi_rdata),
        .m_axi_rresp   (axi_rres),
        .m_axi_rlast   (axi_rlast),
        .m_axi_rvalid  (axi_rvalid),
        .m_axi_rready  (axi_rready),
        .m_axi_awready (axi_wr_arready),
        .m_axi_awid    (axi_wr_arid),
        .m_axi_awaddr  (axi_wr_araddr),
        .m_axi_awlen   (axi_write_len),
        .m_axi_awsize  (axi_wr_arsize),
        .m_axi_awburst (axi_wr_arburst),
        .m_axi_awcache (axi_wr_arcache),
        .m_axi_awprot  (axi_wr_arprot),
        .m_axi_awvalid (axi_wr_arvalid),
        .m_axi_wready  (axi_wr_d_ready),
        .m_axi_wid     (axi_wr_d_id),
        .m_axi_wdata   (axi_wr_d_data),
        .m_axi_wstrb   (axi_wr_strobe),
        .m_axi_wlast   (axi_wr_d_last),
        .m_axi_wvalid  (axi_wr_d_valid),
        .m_axi_bid     (axi_wr_res_addr_id),
        .m_axi_bresp   (axi_wr_res_error_info),
        .m_axi_bvalid  (axi_wr_res_valid),
        .m_axi_bready  (axi_wr_res_ready)
    );
    assign axi_arlen     = axi_read_len[2:0];
    assign axi_wr_arlen  = axi_write_len[2:0];
    assign axi_arlock    = 1'b0;
    assign axi_arqos     = 4'd0;
    assign axi_wr_arlock = 1'b0;
    assign axi_wr_arqos  = 4'd0;
`ifndef SYNTHESIS
    assign pf_train_probe = u_cache.u_dcache.bank_train_valid;
    assign pf_hint_probe  = u_cache.u_dcache.pf_hint_valid & u_cache.u_dcache.pf_hint_ready;
`else
    assign pf_train_probe = {4{1'b0}};
    assign pf_hint_probe  = {4{1'b0}};
`endif
    l2_doc_perf_counters #(
        .STOP_AFTER_LOADS  (PERF_STOP_AFTER_LOADS)
    ) u_perf (
        .clk                 (clk),
        .rst                 (rst),
        .valid_cpu           (valid_cpu),
        .rd_wr_cpu           (rd_wr_cpu),
        .idx_from_cpu        (idx_from_cpu),
        .answer_valid        (final_r_cache_hit_from_sheduler),
        .answer_is_write_ack (final_r_hit_rd_wr_from_sheduler),
        .answer_idx          (final_r_idx_from_sheduler),
        .request_valid       (l2_request_valid),
        .request_ready       (l2_request_ready),
        .request_packet      (l2_request_packet),
        .request_nc          (l2_request_nc),
        .response_valid      (l2_response_valid),
        .response_ready      (l2_response_ready),
        .response_data       (l2_response_packet),
        .pf_train_valid      (pf_train_probe),
        .pf_hint_taken       (pf_hint_probe),
        .run_cycles          (perf_run_cycles),
        .loads_sent          (perf_loads_sent),
        .stores_sent         (perf_stores_sent),
        .loads_done          (perf_loads_done),
        .stores_done         (perf_stores_done),
        .loads_fast          (perf_loads_fast),
        .loads_slow          (perf_loads_slow),
        .load_latency_sum    (perf_load_latency_sum),
        .load_latency_max    (perf_load_latency_max),
        .l2_reads            (perf_l2_reads),
        .l2_writes           (perf_l2_writes),
        .l2_nc_reads         (perf_l2_nc_reads),
        .l2_lat_count        (perf_l2_lat_count),
        .l2_lat_min          (perf_l2_lat_min),
        .l2_lat_max          (perf_l2_lat_max),
        .l2_lat_sum          (perf_l2_lat_sum),
        .pf_train_records    (perf_pf_train_records),
        .pf_hints_taken      (perf_pf_hints_taken),
        .frozen              (perf_frozen)
    );
`ifndef SYNTHESIS
    l2_doc_perf_print #(
        .PRINT_PERIOD (PERF_PRINT_PERIOD)
    ) u_perf_print (
        .clk              (clk),
        .rst              (rst),
        .run_cycles       (perf_run_cycles),
        .loads_sent       (perf_loads_sent),
        .stores_sent      (perf_stores_sent),
        .loads_done       (perf_loads_done),
        .stores_done      (perf_stores_done),
        .loads_fast       (perf_loads_fast),
        .loads_slow       (perf_loads_slow),
        .load_latency_sum (perf_load_latency_sum),
        .load_latency_max (perf_load_latency_max),
        .l2_reads         (perf_l2_reads),
        .l2_writes        (perf_l2_writes),
        .l2_nc_reads      (perf_l2_nc_reads),
        .l2_lat_count     (perf_l2_lat_count),
        .l2_lat_min       (perf_l2_lat_min),
        .l2_lat_max       (perf_l2_lat_max),
        .l2_lat_sum       (perf_l2_lat_sum),
        .pf_train_records (perf_pf_train_records),
        .pf_hints_taken   (perf_pf_hints_taken),
        .frozen           (perf_frozen)
    );
`ifdef VISHWA_UART_PRINT
    l2_doc_uart_print #(
        .PF_ON     (ENABLE_PF)
    ) u_uart_print (
        .clk       (clk),
        .rst       (rst),
        .valid     (valid_cpu),
        .cacheable (cachable),
        .is_write  (rd_wr_cpu),
        .addr      (PC_from_cpu),
        .data      (data_from_cpu)
    );
`endif
`endif
endmodule
`default_nettype wire
`endif
