`default_nettype none
`include "l1d_defines.vh"
module l1d_top_axi_ports #(
    parameter ADDR_WIDTH           = `L1D_ADDR_W,
    parameter LINE_BYTES       = `L1D_LINE_BYTES,
    parameter NUM_BANKS        = `L1D_NUM_BANKS,
    parameter SETS             = `L1D_SETS,
    parameter WAYS             = `L1D_WAYS,
    parameter WRITE_DATA_WIDTH = `L1D_WRITE_DATA_WIDTH,
    parameter ACCESS_SIZE_WIDTH    = `L1D_MEM_SIZE_BITS,
    parameter MASTER_ID_WIDTH   = `L1D_MASTER_ID_BITS,
    parameter ROB_IDX_WIDTH         = `L1D_IDX_BITS,
    parameter PORT_QUEUE_DEPTH = `L1D_PORT_QUEUE_DEPTH,
    parameter LSU_BUF_DEPTH    = `L1D_LSU_BUF_DEPTH,
    parameter TRACKER_ENTRIES      = `L1D_TRK_ENTRIES,
    parameter TRACKER_REFILL_RESERVED   = `L1D_TRK_REFILL_RSV,
    parameter MSHR_ENTRIES     = `L1D_MSHR_ENTRIES,
    parameter MSHR_NC_ENTRIES  = `L1D_MSHR_NC_ENTRIES,
    parameter VC_SLOTS         = `L1D_VC_SLOTS,
    parameter RSP_FIFO_DEPTH  = `L1D_RESP_FIFO_DEPTH,
    parameter REFILL_SKIP_CYCLES      = `L1D_REFILL_SKIP,
    parameter SNP_BUF_DEPTH    = `L1D_SNP_BUF_DEPTH,
    parameter SNP_RSP_FIFO_DEPTH   = `L1D_SNP_RESP_DEPTH,
    parameter PF_FIFO_DEPTH    = `L1D_PF_FIFO_DEPTH,
    parameter REFILL_SNP_LOSS_MAX       = `L1D_SNP_STARVE,
    parameter AMO_LOCK_TIMEOUT     = `L1D_LOCK_TIMEOUT,
    parameter RESERVATION_CLEAR_ON_EVICT = `L1D_RSV_CLR_ON_EVICT,
    parameter HAS_SNOOP        = `L1D_HAS_SNOOP,
    parameter HAS_AMO          = `L1D_HAS_AMO,
    parameter AXI_DATA_WIDTH       = `L1D_AXI_DATA_W,
    parameter AXI_ADDR_WIDTH       = `L1D_AXI_ADDR_W,
    parameter AXI_ID_W         = 8,
    parameter LSU_PORTS        = `L1D_LSU_PORTS,
    parameter HAS_MISS         = `L1D_HAS_MISS,
    parameter HAS_VC           = `L1D_HAS_VC,
    parameter HAS_NC           = `L1D_HAS_NC,
    parameter HAS_VPU          = 0,
    parameter BRIDGE_SLOTS     = 16,
    parameter PEND_SLOTS       = 256
) (
    input  wire                         clk,
    input  wire                         rst,
    input  wire                         flush_request,
    input  wire                         clean_request,
    output wire                         flush_complete,
    output wire                         clean_complete,
    input  wire [LSU_PORTS-1:0]                  cpu_request_valid,
    input  wire [LSU_PORTS-1:0]                  cpu_request_cacheable,
    input  wire [LSU_PORTS-1:0]                  cpu_request_is_write,
    input  wire [LSU_PORTS*ACCESS_SIZE_WIDTH-1:0]    cpu_request_size,
    input  wire [LSU_PORTS*MASTER_ID_WIDTH-1:0]   cpu_request_master_id,
    input  wire [LSU_PORTS*ROB_IDX_WIDTH-1:0]         cpu_request_rob_index,
    input  wire [LSU_PORTS*ADDR_WIDTH-1:0]           cpu_request_addr,
    input  wire [LSU_PORTS*WRITE_DATA_WIDTH-1:0] cpu_request_store_data,
    input  wire [LSU_PORTS-1:0]                  cpu_request_is_atomic,
    input  wire [LSU_PORTS-1:0]                  cpu_request_atomic_is_amo,
    input  wire [LSU_PORTS*4-1:0]                cpu_request_amo_op,
    output wire [LSU_PORTS-1:0]                  input_queue_full,
    input  wire [LSU_PORTS-1:0]                  lsu_response_read_enable,
    output wire [LSU_PORTS-1:0]                  lsu_response_valid,
    output wire [LSU_PORTS-1:0]                  lsu_response_is_write_ack,
    output wire [LSU_PORTS*ACCESS_SIZE_WIDTH-1:0]    lsu_response_size,
    output wire [LSU_PORTS*MASTER_ID_WIDTH-1:0]   lsu_response_master_id,
    output wire [LSU_PORTS*ROB_IDX_WIDTH-1:0]         lsu_response_rob_index,
    output wire [LSU_PORTS*WRITE_DATA_WIDTH-1:0] lsu_response_data,
    input  wire                         vpu_req_valid,
    input  wire                         vpu_req_is_write,
    input  wire                         vpu_req_cacheable,
    input  wire [MASTER_ID_WIDTH-1:0]    vpu_req_master_id,
    input  wire [ROB_IDX_WIDTH-1:0]          vpu_req_rob_index,
    input  wire [ADDR_WIDTH-1:0]            vpu_req_addr,
    input  wire [LINE_BYTES*8-1:0]      vpu_req_wdata,
    output wire                         vpu_req_stop,
    input  wire                         vpu_resp_read_enable,
    output wire                         vpu_resp_valid,
    output wire                         vpu_resp_is_write_ack,
    output wire [MASTER_ID_WIDTH-1:0]    vpu_resp_master_id,
    output wire [ROB_IDX_WIDTH-1:0]          vpu_resp_rob_index,
    output wire [LINE_BYTES*8-1:0]      vpu_resp_data,
    input  wire                         snoop_request_valid,
    output wire                         snoop_request_ready,
    input  wire [ADDR_WIDTH-1:0]            snoop_request_addr,
    input  wire                         snoop_request_invalidate,
    output wire                         snoop_response_valid,
    input  wire                         snoop_response_ready,
    output wire [ADDR_WIDTH-1:0]            snoop_response_addr,
    output wire                         snoop_response_present,
    output wire                         snoop_response_dirty,
    output wire [LINE_BYTES*8-1:0]      snoop_response_data,
    output wire                         axi_error_sticky,
    output wire                         amo_lock_timeout_sticky,
    output wire [AXI_ID_W-1:0]          m_axi_awid,
    output wire [AXI_ADDR_WIDTH-1:0]        m_axi_awaddr,
    output wire [7:0]                   m_axi_awlen,
    output wire [2:0]                   m_axi_awsize,
    output wire [1:0]                   m_axi_awburst,
    output wire [3:0]                   m_axi_awcache,
    output wire [2:0]                   m_axi_awprot,
    output wire                         m_axi_awvalid,
    input  wire                         m_axi_awready,
    output wire [AXI_DATA_WIDTH-1:0]        m_axi_wdata,
    output wire [AXI_DATA_WIDTH/8-1:0]      m_axi_wstrb,
    output wire                         m_axi_wlast,
    output wire                         m_axi_wvalid,
    input  wire                         m_axi_wready,
    input  wire [AXI_ID_W-1:0]          m_axi_bid,
    input  wire [1:0]                   m_axi_bresp,
    input  wire                         m_axi_bvalid,
    output wire                         m_axi_bready,
    output wire [AXI_ID_W-1:0]          m_axi_arid,
    output wire [AXI_ADDR_WIDTH-1:0]        m_axi_araddr,
    output wire [7:0]                   m_axi_arlen,
    output wire [2:0]                   m_axi_arsize,
    output wire [1:0]                   m_axi_arburst,
    output wire [3:0]                   m_axi_arcache,
    output wire [2:0]                   m_axi_arprot,
    output wire                         m_axi_aruser,
    output wire                         m_axi_arvalid,
    input  wire                         m_axi_arready,
    input  wire [AXI_ID_W-1:0]          m_axi_rid,
    input  wire [AXI_DATA_WIDTH-1:0]        m_axi_rdata,
    input  wire [1:0]                   m_axi_rresp,
    input  wire                         m_axi_rlast,
    input  wire                         m_axi_ruser,
    input  wire                         m_axi_rvalid,
    output wire                         m_axi_rready,
    output wire [PEND_SLOTS-1:0]            rd_pend_valid,
    output wire [PEND_SLOTS*AXI_ADDR_WIDTH-1:0] rd_pend_addr
);
    localparam MERGE_ID_W  = 8;
    localparam SNP_RSP_W   = LINE_BYTES*8 + (ADDR_WIDTH - $clog2(LINE_BYTES)) + 2;
    initial if (AXI_ID_W < MERGE_ID_W)
        $display("L1D-TB ERROR l1d_top_axi_ports: AXI_ID_W = %0d, needs at least %0d ({bank, TRID} of the four L2 bank ports)", AXI_ID_W, MERGE_ID_W);
    wire [3:0]        l1_dcache_req_valid_bus, l1_dcache_req_nc_bus, s0_dcache_req_ready_bus;
    wire [4*588-1:0]  l1_dcache_req_bus;
    wire [4*64-1:0]   l1_dcache_req_mask_bus;
    wire [3:0]        l1d_rsp_valid_bus, l1d_rsp_err_bus, l1d_rsp_ready_bus;
    wire [4*522-1:0]  l1d_rsp_data_bus;
    wire [3:0]        l1d_snp_valid_bus, l1d_snp_ready_bus, l1d_ans_valid_bus, l1d_ans_ready_bus;
    wire [4*65-1:0]   l1d_snp_data_bus;
    wire [4*516-1:0]  l1d_ans_data_bus;
    reg  [3:0] answer_present_q;
    genvar probe_bank;
    generate
        for (probe_bank = 0; probe_bank < 4; probe_bank = probe_bank + 1) begin : g_present_probe
            wire [SNP_RSP_W-1:0] probe_answer_packet = u_dcache.g_snoop_control[probe_bank].u_snoop_control.answer_fifo_front;
            wire                 probe_answer_load   = u_dcache.g_snoop_control[probe_bank].u_snoop_control.output_load
                                                    && u_dcache.g_snoop_control[probe_bank].u_snoop_control.answer_waiting;
            always @(posedge clk) begin
                if (rst)                    answer_present_q[probe_bank] <= 1'b0;
                else if (probe_answer_load) answer_present_q[probe_bank] <= probe_answer_packet[SNP_RSP_W-1];
            end
        end
    endgenerate
    wire                        ld0_stop, ld1_stop, st_stop;
    wire                        ld0_rsp_valid, ld1_rsp_valid, st_rsp_valid;
    wire                        st_rsp_ack;
    wire [ACCESS_SIZE_WIDTH-1:0]    ld0_rsp_size, ld1_rsp_size, st_rsp_size;
    wire [MASTER_ID_WIDTH-1:0]   ld0_rsp_mid,  ld1_rsp_mid,  st_rsp_mid;
    wire [ROB_IDX_WIDTH-1:0]         ld0_rsp_idx,  ld1_rsp_idx,  st_rsp_idx;
    wire [WRITE_DATA_WIDTH-1:0] ld0_rsp_data, ld1_rsp_data, st_rsp_data;
    assign input_queue_full          = {vpu_req_stop, st_stop, ld1_stop, ld0_stop};
    assign lsu_response_valid        = {1'b0, st_rsp_valid, ld1_rsp_valid, ld0_rsp_valid};
    assign lsu_response_is_write_ack = {1'b0, st_rsp_ack, 1'b0, 1'b0};
    assign lsu_response_size         = {{ACCESS_SIZE_WIDTH{1'b0}}, st_rsp_size, ld1_rsp_size, ld0_rsp_size};
    assign lsu_response_master_id    = {{MASTER_ID_WIDTH{1'b0}}, st_rsp_mid, ld1_rsp_mid, ld0_rsp_mid};
    assign lsu_response_rob_index    = {{ROB_IDX_WIDTH{1'b0}}, st_rsp_idx, ld1_rsp_idx, ld0_rsp_idx};
    assign lsu_response_data         = {{WRITE_DATA_WIDTH{1'b0}}, st_rsp_data, ld1_rsp_data, ld0_rsp_data};
    initial if (LSU_PORTS != 4)
        $display("ERROR l1d_top_axi_ports: LSU_PORTS = %0d, the typed ports need 4", LSU_PORTS);
    always @(posedge clk) begin
        if (!rst) begin
            if (cpu_request_valid[0] && (cpu_request_is_write[0] || (cpu_request_is_atomic[0] && cpu_request_atomic_is_amo[0])))
                $display("[%0t] ERROR l1d_top_axi_ports: port 0 (ld0) carries only loads and LR, a store / SC / AMO was sent", $time);
            if (cpu_request_valid[1] && (cpu_request_is_write[1] || (cpu_request_is_atomic[1] && cpu_request_atomic_is_amo[1])))
                $display("[%0t] ERROR l1d_top_axi_ports: port 1 (ld1) carries only loads and LR, a store / SC / AMO was sent", $time);
            if (cpu_request_valid[2] && !cpu_request_is_write[2] && !(cpu_request_is_atomic[2] && cpu_request_atomic_is_amo[2]))
                $display("[%0t] ERROR l1d_top_axi_ports: port 2 (st) carries only stores, SC and AMO, a load / LR was sent", $time);
            if (cpu_request_valid[3])
                $display("[%0t] ERROR l1d_top_axi_ports: port 3 is the VPU port, a scalar request was sent on it", $time);
        end
    end
    wire [`L1D_PC_W-1:0] pc_none;
    wire                 prefetch_on;
    assign pc_none     = {`L1D_PC_W{1'b0}};
    assign prefetch_on = 1'b1;
    l1d_top #(
        .ADDR_WIDTH(ADDR_WIDTH), .LINE_BYTES(LINE_BYTES), .NUM_BANKS(NUM_BANKS), .SETS(SETS), .WAYS(WAYS),
        .WRITE_DATA_WIDTH(WRITE_DATA_WIDTH), .ACCESS_SIZE_WIDTH(ACCESS_SIZE_WIDTH), .MASTER_ID_WIDTH(MASTER_ID_WIDTH),
        .ROB_IDX_WIDTH(ROB_IDX_WIDTH), .PORT_QUEUE_DEPTH(PORT_QUEUE_DEPTH), .LSU_BUF_DEPTH(LSU_BUF_DEPTH), .TRACKER_ENTRIES(TRACKER_ENTRIES),
        .TRACKER_REFILL_RESERVED(TRACKER_REFILL_RESERVED), .MSHR_ENTRIES(MSHR_ENTRIES), .MSHR_NC_ENTRIES(MSHR_NC_ENTRIES),
        .VC_SLOTS(VC_SLOTS), .RSP_FIFO_DEPTH(RSP_FIFO_DEPTH), .REFILL_SKIP_CYCLES(REFILL_SKIP_CYCLES),
        .SNP_BUF_DEPTH(SNP_BUF_DEPTH), .SNP_RSP_FIFO_DEPTH(SNP_RSP_FIFO_DEPTH), .PF_FIFO_DEPTH(PF_FIFO_DEPTH),
        .REFILL_SNP_LOSS_MAX(REFILL_SNP_LOSS_MAX), .AMO_LOCK_TIMEOUT(AMO_LOCK_TIMEOUT), .RESERVATION_CLEAR_ON_EVICT(RESERVATION_CLEAR_ON_EVICT),
        .HAS_SNOOP(HAS_SNOOP), .HAS_AMO(HAS_AMO), .AXI_DATA_WIDTH(AXI_DATA_WIDTH), .AXI_ADDR_WIDTH(AXI_ADDR_WIDTH),
        .LSU_PORTS(LSU_PORTS), .HAS_MISS(HAS_MISS), .HAS_VC(HAS_VC), .HAS_NC(HAS_NC), .HAS_VPU(HAS_VPU)
    ) u_dcache (
        .clk(clk), .rst(rst),
        .flush_request(flush_request), .clean_request(clean_request), .flush_complete(flush_complete), .clean_complete(clean_complete),
        .cpu_request_valid_0(cpu_request_valid[0]), .cpu_request_cacheable_0(cpu_request_cacheable[0]),
        .cpu_request_size_0(cpu_request_size[0*ACCESS_SIZE_WIDTH +: ACCESS_SIZE_WIDTH]), .cpu_request_master_id_0(cpu_request_master_id[0*MASTER_ID_WIDTH +: MASTER_ID_WIDTH]),
        .cpu_request_rob_index_0(cpu_request_rob_index[0*ROB_IDX_WIDTH +: ROB_IDX_WIDTH]), .cpu_request_addr_0(cpu_request_addr[0*ADDR_WIDTH +: ADDR_WIDTH]),
        .cpu_request_is_lr_0(cpu_request_is_atomic[0]), .cpu_request_stop_0(ld0_stop),
        .cpu_request_valid_1(cpu_request_valid[1]), .cpu_request_cacheable_1(cpu_request_cacheable[1]),
        .cpu_request_size_1(cpu_request_size[1*ACCESS_SIZE_WIDTH +: ACCESS_SIZE_WIDTH]), .cpu_request_master_id_1(cpu_request_master_id[1*MASTER_ID_WIDTH +: MASTER_ID_WIDTH]),
        .cpu_request_rob_index_1(cpu_request_rob_index[1*ROB_IDX_WIDTH +: ROB_IDX_WIDTH]), .cpu_request_addr_1(cpu_request_addr[1*ADDR_WIDTH +: ADDR_WIDTH]),
        .cpu_request_is_lr_1(cpu_request_is_atomic[1]), .cpu_request_stop_1(ld1_stop),
        .cpu_request_valid_2(cpu_request_valid[2]), .cpu_request_cacheable_2(cpu_request_cacheable[2]),
        .cpu_request_size_2(cpu_request_size[2*ACCESS_SIZE_WIDTH +: ACCESS_SIZE_WIDTH]), .cpu_request_master_id_2(cpu_request_master_id[2*MASTER_ID_WIDTH +: MASTER_ID_WIDTH]),
        .cpu_request_rob_index_2(cpu_request_rob_index[2*ROB_IDX_WIDTH +: ROB_IDX_WIDTH]), .cpu_request_addr_2(cpu_request_addr[2*ADDR_WIDTH +: ADDR_WIDTH]),
        .cpu_request_store_data_2(cpu_request_store_data[2*WRITE_DATA_WIDTH +: WRITE_DATA_WIDTH]),
        .cpu_request_is_sc_2(cpu_request_is_atomic[2] && !cpu_request_atomic_is_amo[2]),
        .cpu_request_is_amo_2(cpu_request_is_atomic[2] && cpu_request_atomic_is_amo[2]),
        .cpu_request_amo_operation_2(cpu_request_amo_op[2*4 +: 4]), .cpu_request_stop_2(st_stop),
        .cpu_request_valid_3(vpu_req_valid), .cpu_request_is_write_3(vpu_req_is_write), .cpu_request_cacheable_3(vpu_req_cacheable),
        .cpu_request_master_id_3(vpu_req_master_id), .cpu_request_rob_index_3(vpu_req_rob_index), .cpu_request_addr_3(vpu_req_addr),
        .cpu_request_line_data_3(vpu_req_wdata), .cpu_request_stop_3(vpu_req_stop),
        .cpu_request_pc_0(pc_none), .cpu_request_pc_1(pc_none), .cpu_request_pc_2(pc_none), .pf_enable(prefetch_on),
        .ecc_correctable_pulse(), .ecc_uncorrectable_sticky(),
        .lsu_response_read_enable_0(lsu_response_read_enable[0]), .lsu_response_valid_0(ld0_rsp_valid),
        .lsu_response_size_0(ld0_rsp_size), .lsu_response_master_id_0(ld0_rsp_mid),
        .lsu_response_rob_index_0(ld0_rsp_idx), .lsu_response_data_0(ld0_rsp_data),
        .lsu_response_read_enable_1(lsu_response_read_enable[1]), .lsu_response_valid_1(ld1_rsp_valid),
        .lsu_response_size_1(ld1_rsp_size), .lsu_response_master_id_1(ld1_rsp_mid),
        .lsu_response_rob_index_1(ld1_rsp_idx), .lsu_response_data_1(ld1_rsp_data),
        .lsu_response_read_enable_2(lsu_response_read_enable[2]), .lsu_response_valid_2(st_rsp_valid),
        .lsu_response_is_write_ack_2(st_rsp_ack), .lsu_response_size_2(st_rsp_size),
        .lsu_response_master_id_2(st_rsp_mid), .lsu_response_rob_index_2(st_rsp_idx),
        .lsu_response_data_2(st_rsp_data),
        .lsu_response_read_enable_3(vpu_resp_read_enable), .lsu_response_valid_3(vpu_resp_valid),
        .lsu_response_is_write_ack_3(vpu_resp_is_write_ack), .lsu_response_master_id_3(vpu_resp_master_id),
        .lsu_response_rob_index_3(vpu_resp_rob_index), .lsu_response_data_3(vpu_resp_data),
        .l2_error_sticky(axi_error_sticky), .amo_lock_timeout_sticky(amo_lock_timeout_sticky),
        .l1_dcache_req_valid_b0(l1_dcache_req_valid_bus[0]), .l1_dcache_req_b0(l1_dcache_req_bus[0*588 +: 588]),
        .l1_dcache_req_nc_b0(l1_dcache_req_nc_bus[0]), .l1_dcache_req_mask_b0(l1_dcache_req_mask_bus[0*64 +: 64]),
        .s0_dcache_req_ready_b0(s0_dcache_req_ready_bus[0]), .l1d_rsp_valid_b0(l1d_rsp_valid_bus[0]),
        .l1d_rsp_data_b0(l1d_rsp_data_bus[0*522 +: 522]), .l1d_rsp_err_b0(l1d_rsp_err_bus[0]), .l1d_rsp_ready_b0(l1d_rsp_ready_bus[0]),
        .l1d_snp_valid_b0(l1d_snp_valid_bus[0]), .l1d_snp_data_b0(l1d_snp_data_bus[0*65 +: 65]), .l1d_snp_ready_b0(l1d_snp_ready_bus[0]),
        .l1d_ans_valid_b0(l1d_ans_valid_bus[0]), .l1d_ans_data_b0(l1d_ans_data_bus[0*516 +: 516]), .l1d_ans_ready_b0(l1d_ans_ready_bus[0]),
        .l1_dcache_req_valid_b1(l1_dcache_req_valid_bus[1]), .l1_dcache_req_b1(l1_dcache_req_bus[1*588 +: 588]),
        .l1_dcache_req_nc_b1(l1_dcache_req_nc_bus[1]), .l1_dcache_req_mask_b1(l1_dcache_req_mask_bus[1*64 +: 64]),
        .s0_dcache_req_ready_b1(s0_dcache_req_ready_bus[1]), .l1d_rsp_valid_b1(l1d_rsp_valid_bus[1]),
        .l1d_rsp_data_b1(l1d_rsp_data_bus[1*522 +: 522]), .l1d_rsp_err_b1(l1d_rsp_err_bus[1]), .l1d_rsp_ready_b1(l1d_rsp_ready_bus[1]),
        .l1d_snp_valid_b1(l1d_snp_valid_bus[1]), .l1d_snp_data_b1(l1d_snp_data_bus[1*65 +: 65]), .l1d_snp_ready_b1(l1d_snp_ready_bus[1]),
        .l1d_ans_valid_b1(l1d_ans_valid_bus[1]), .l1d_ans_data_b1(l1d_ans_data_bus[1*516 +: 516]), .l1d_ans_ready_b1(l1d_ans_ready_bus[1]),
        .l1_dcache_req_valid_b2(l1_dcache_req_valid_bus[2]), .l1_dcache_req_b2(l1_dcache_req_bus[2*588 +: 588]),
        .l1_dcache_req_nc_b2(l1_dcache_req_nc_bus[2]), .l1_dcache_req_mask_b2(l1_dcache_req_mask_bus[2*64 +: 64]),
        .s0_dcache_req_ready_b2(s0_dcache_req_ready_bus[2]), .l1d_rsp_valid_b2(l1d_rsp_valid_bus[2]),
        .l1d_rsp_data_b2(l1d_rsp_data_bus[2*522 +: 522]), .l1d_rsp_err_b2(l1d_rsp_err_bus[2]), .l1d_rsp_ready_b2(l1d_rsp_ready_bus[2]),
        .l1d_snp_valid_b2(l1d_snp_valid_bus[2]), .l1d_snp_data_b2(l1d_snp_data_bus[2*65 +: 65]), .l1d_snp_ready_b2(l1d_snp_ready_bus[2]),
        .l1d_ans_valid_b2(l1d_ans_valid_bus[2]), .l1d_ans_data_b2(l1d_ans_data_bus[2*516 +: 516]), .l1d_ans_ready_b2(l1d_ans_ready_bus[2]),
        .l1_dcache_req_valid_b3(l1_dcache_req_valid_bus[3]), .l1_dcache_req_b3(l1_dcache_req_bus[3*588 +: 588]),
        .l1_dcache_req_nc_b3(l1_dcache_req_nc_bus[3]), .l1_dcache_req_mask_b3(l1_dcache_req_mask_bus[3*64 +: 64]),
        .s0_dcache_req_ready_b3(s0_dcache_req_ready_bus[3]), .l1d_rsp_valid_b3(l1d_rsp_valid_bus[3]),
        .l1d_rsp_data_b3(l1d_rsp_data_bus[3*522 +: 522]), .l1d_rsp_err_b3(l1d_rsp_err_bus[3]), .l1d_rsp_ready_b3(l1d_rsp_ready_bus[3]),
        .l1d_snp_valid_b3(l1d_snp_valid_bus[3]), .l1d_snp_data_b3(l1d_snp_data_bus[3*65 +: 65]), .l1d_snp_ready_b3(l1d_snp_ready_bus[3]),
        .l1d_ans_valid_b3(l1d_ans_valid_bus[3]), .l1d_ans_data_b3(l1d_ans_data_bus[3*516 +: 516]), .l1d_ans_ready_b3(l1d_ans_ready_bus[3])
    );
    tb_l2_doc_hub #(.ADDR_WIDTH(ADDR_WIDTH), .LINE_BYTES(LINE_BYTES), .AXI_ADDR_WIDTH(AXI_ADDR_WIDTH), .AXI_DATA_WIDTH(AXI_DATA_WIDTH),
                    .AXI_ID_W(AXI_ID_W), .BRIDGE_SLOTS(BRIDGE_SLOTS)) u_l2_hub (
        .clk(clk), .rst(rst),
        .l1_dcache_req_valid_b0(l1_dcache_req_valid_bus[0]), .l1_dcache_req_b0(l1_dcache_req_bus[0*588 +: 588]),
        .l1_dcache_req_nc_b0(l1_dcache_req_nc_bus[0]), .l1_dcache_req_mask_b0(l1_dcache_req_mask_bus[0*64 +: 64]),
        .s0_dcache_req_ready_b0(s0_dcache_req_ready_bus[0]), .l1d_rsp_valid_b0(l1d_rsp_valid_bus[0]),
        .l1d_rsp_data_b0(l1d_rsp_data_bus[0*522 +: 522]), .l1d_rsp_err_b0(l1d_rsp_err_bus[0]), .l1d_rsp_ready_b0(l1d_rsp_ready_bus[0]),
        .l1d_snp_valid_b0(l1d_snp_valid_bus[0]), .l1d_snp_data_b0(l1d_snp_data_bus[0*65 +: 65]), .l1d_snp_ready_b0(l1d_snp_ready_bus[0]),
        .l1d_ans_valid_b0(l1d_ans_valid_bus[0]), .l1d_ans_data_b0(l1d_ans_data_bus[0*516 +: 516]), .l1d_ans_ready_b0(l1d_ans_ready_bus[0]),
        .l1_dcache_req_valid_b1(l1_dcache_req_valid_bus[1]), .l1_dcache_req_b1(l1_dcache_req_bus[1*588 +: 588]),
        .l1_dcache_req_nc_b1(l1_dcache_req_nc_bus[1]), .l1_dcache_req_mask_b1(l1_dcache_req_mask_bus[1*64 +: 64]),
        .s0_dcache_req_ready_b1(s0_dcache_req_ready_bus[1]), .l1d_rsp_valid_b1(l1d_rsp_valid_bus[1]),
        .l1d_rsp_data_b1(l1d_rsp_data_bus[1*522 +: 522]), .l1d_rsp_err_b1(l1d_rsp_err_bus[1]), .l1d_rsp_ready_b1(l1d_rsp_ready_bus[1]),
        .l1d_snp_valid_b1(l1d_snp_valid_bus[1]), .l1d_snp_data_b1(l1d_snp_data_bus[1*65 +: 65]), .l1d_snp_ready_b1(l1d_snp_ready_bus[1]),
        .l1d_ans_valid_b1(l1d_ans_valid_bus[1]), .l1d_ans_data_b1(l1d_ans_data_bus[1*516 +: 516]), .l1d_ans_ready_b1(l1d_ans_ready_bus[1]),
        .l1_dcache_req_valid_b2(l1_dcache_req_valid_bus[2]), .l1_dcache_req_b2(l1_dcache_req_bus[2*588 +: 588]),
        .l1_dcache_req_nc_b2(l1_dcache_req_nc_bus[2]), .l1_dcache_req_mask_b2(l1_dcache_req_mask_bus[2*64 +: 64]),
        .s0_dcache_req_ready_b2(s0_dcache_req_ready_bus[2]), .l1d_rsp_valid_b2(l1d_rsp_valid_bus[2]),
        .l1d_rsp_data_b2(l1d_rsp_data_bus[2*522 +: 522]), .l1d_rsp_err_b2(l1d_rsp_err_bus[2]), .l1d_rsp_ready_b2(l1d_rsp_ready_bus[2]),
        .l1d_snp_valid_b2(l1d_snp_valid_bus[2]), .l1d_snp_data_b2(l1d_snp_data_bus[2*65 +: 65]), .l1d_snp_ready_b2(l1d_snp_ready_bus[2]),
        .l1d_ans_valid_b2(l1d_ans_valid_bus[2]), .l1d_ans_data_b2(l1d_ans_data_bus[2*516 +: 516]), .l1d_ans_ready_b2(l1d_ans_ready_bus[2]),
        .l1_dcache_req_valid_b3(l1_dcache_req_valid_bus[3]), .l1_dcache_req_b3(l1_dcache_req_bus[3*588 +: 588]),
        .l1_dcache_req_nc_b3(l1_dcache_req_nc_bus[3]), .l1_dcache_req_mask_b3(l1_dcache_req_mask_bus[3*64 +: 64]),
        .s0_dcache_req_ready_b3(s0_dcache_req_ready_bus[3]), .l1d_rsp_valid_b3(l1d_rsp_valid_bus[3]),
        .l1d_rsp_data_b3(l1d_rsp_data_bus[3*522 +: 522]), .l1d_rsp_err_b3(l1d_rsp_err_bus[3]), .l1d_rsp_ready_b3(l1d_rsp_ready_bus[3]),
        .l1d_snp_valid_b3(l1d_snp_valid_bus[3]), .l1d_snp_data_b3(l1d_snp_data_bus[3*65 +: 65]), .l1d_snp_ready_b3(l1d_snp_ready_bus[3]),
        .l1d_ans_valid_b3(l1d_ans_valid_bus[3]), .l1d_ans_data_b3(l1d_ans_data_bus[3*516 +: 516]), .l1d_ans_ready_b3(l1d_ans_ready_bus[3]),
        .snoop_request_valid(snoop_request_valid), .snoop_request_ready(snoop_request_ready), .snoop_request_addr(snoop_request_addr),
        .snoop_request_invalidate(snoop_request_invalidate),
        .snoop_response_valid(snoop_response_valid), .snoop_response_ready(snoop_response_ready), .snoop_response_addr(snoop_response_addr),
        .snoop_response_present(snoop_response_present), .snoop_response_dirty(snoop_response_dirty), .snoop_response_data(snoop_response_data),
        .answer_present(answer_present_q),
        .m_axi_awid(m_axi_awid), .m_axi_awaddr(m_axi_awaddr), .m_axi_awlen(m_axi_awlen), .m_axi_awsize(m_axi_awsize),
        .m_axi_awburst(m_axi_awburst), .m_axi_awcache(m_axi_awcache), .m_axi_awprot(m_axi_awprot), .m_axi_awvalid(m_axi_awvalid),
        .m_axi_awready(m_axi_awready),
        .m_axi_wdata(m_axi_wdata), .m_axi_wstrb(m_axi_wstrb), .m_axi_wlast(m_axi_wlast), .m_axi_wvalid(m_axi_wvalid),
        .m_axi_wready(m_axi_wready),
        .m_axi_bid(m_axi_bid), .m_axi_bresp(m_axi_bresp), .m_axi_bvalid(m_axi_bvalid), .m_axi_bready(m_axi_bready),
        .m_axi_arid(m_axi_arid), .m_axi_araddr(m_axi_araddr), .m_axi_arlen(m_axi_arlen), .m_axi_arsize(m_axi_arsize),
        .m_axi_arburst(m_axi_arburst), .m_axi_arcache(m_axi_arcache), .m_axi_arprot(m_axi_arprot), .m_axi_aruser(m_axi_aruser),
        .m_axi_arvalid(m_axi_arvalid), .m_axi_arready(m_axi_arready),
        .m_axi_rid(m_axi_rid), .m_axi_rdata(m_axi_rdata), .m_axi_rresp(m_axi_rresp), .m_axi_rlast(m_axi_rlast),
        .m_axi_ruser(m_axi_ruser), .m_axi_rvalid(m_axi_rvalid), .m_axi_rready(m_axi_rready),
        .rd_pend_valid(rd_pend_valid), .rd_pend_addr(rd_pend_addr)
    );
endmodule
`default_nettype wire
