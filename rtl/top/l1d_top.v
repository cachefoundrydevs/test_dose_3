`default_nettype none
`include "l1d_defines.vh"
module l1d_top #(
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
    parameter L2_ADDR_WIDTH        = 56,
    parameter L2_PACKET_ADDR_WIDTH = 64,
    parameter L2_MASTER_ID_WIDTH   = 2,
    parameter L2_ID_WIDTH          = 6,
    parameter L2_MASTER_ID         = 1,
    parameter L2_SNP_ADDR_WIDTH    = 60,
    parameter L2_SNP_ID_WIDTH      = 3,
    parameter L2_SNP_ACTION_WIDTH  = 2,
    parameter L2_REQ_PACKET_WIDTH  = L2_PACKET_ADDR_WIDTH + 1 + L2_MASTER_ID_WIDTH + L2_ID_WIDTH
                                     + LINE_BYTES*8 + 3,
    parameter L2_RSP_PACKET_WIDTH  = L2_MASTER_ID_WIDTH + L2_ID_WIDTH + LINE_BYTES*8 + 2,
    parameter L2_SNP_PACKET_WIDTH  = L2_SNP_ADDR_WIDTH + L2_SNP_ID_WIDTH + L2_SNP_ACTION_WIDTH,
    parameter L2_ANS_PACKET_WIDTH  = LINE_BYTES*8 + 1 + L2_SNP_ID_WIDTH,
    parameter LSU_PORTS        = `L1D_LSU_PORTS,
    parameter HAS_MISS         = `L1D_HAS_MISS,
    parameter HAS_VC           = `L1D_HAS_VC,
    parameter HAS_NC           = `L1D_HAS_NC,
    parameter HAS_VPU          = `L1D_HAS_VPU,
    parameter PC_WIDTH             = `L1D_PC_W,
    parameter TRACKER_ALLOCATE_MAX    = `L1D_TRK_ALLOC_MAX,
    parameter PF_MSHR_MAX      = `L1D_PF_MSHR_MAX,
    parameter HAS_ECC          = `L1D_HAS_ECC,
    parameter HAS_PF           = `L1D_HAS_PF
) (
    input  wire                         clk,
    input  wire                         rst,
    input  wire                         flush_request,
    input  wire                         clean_request,
    output reg                          flush_complete,
    output reg                          clean_complete,
    input  wire                         cpu_request_valid_0,
    input  wire                         cpu_request_cacheable_0,
    input  wire [ACCESS_SIZE_WIDTH-1:0]     cpu_request_size_0,
    input  wire [MASTER_ID_WIDTH-1:0]    cpu_request_master_id_0,
    input  wire [ROB_IDX_WIDTH-1:0]          cpu_request_rob_index_0,
    input  wire [ADDR_WIDTH-1:0]            cpu_request_addr_0,
    input  wire                         cpu_request_is_lr_0,
    output wire                         cpu_request_stop_0,
    input  wire                         cpu_request_valid_1,
    input  wire                         cpu_request_cacheable_1,
    input  wire [ACCESS_SIZE_WIDTH-1:0]     cpu_request_size_1,
    input  wire [MASTER_ID_WIDTH-1:0]    cpu_request_master_id_1,
    input  wire [ROB_IDX_WIDTH-1:0]          cpu_request_rob_index_1,
    input  wire [ADDR_WIDTH-1:0]            cpu_request_addr_1,
    input  wire                         cpu_request_is_lr_1,
    output wire                         cpu_request_stop_1,
    input  wire                         cpu_request_valid_2,
    input  wire                         cpu_request_cacheable_2,
    input  wire [ACCESS_SIZE_WIDTH-1:0]     cpu_request_size_2,
    input  wire [MASTER_ID_WIDTH-1:0]    cpu_request_master_id_2,
    input  wire [ROB_IDX_WIDTH-1:0]          cpu_request_rob_index_2,
    input  wire [ADDR_WIDTH-1:0]            cpu_request_addr_2,
    input  wire [WRITE_DATA_WIDTH-1:0]  cpu_request_store_data_2,
    input  wire                         cpu_request_is_sc_2,
    input  wire                         cpu_request_is_amo_2,
    input  wire [3:0]                   cpu_request_amo_operation_2,
    output wire                         cpu_request_stop_2,
    input  wire                         cpu_request_valid_3,
    input  wire                         cpu_request_is_write_3,
    input  wire                         cpu_request_cacheable_3,
    input  wire [MASTER_ID_WIDTH-1:0]    cpu_request_master_id_3,
    input  wire [ROB_IDX_WIDTH-1:0]          cpu_request_rob_index_3,
    input  wire [ADDR_WIDTH-1:0]            cpu_request_addr_3,
    input  wire [LINE_BYTES*8-1:0]      cpu_request_line_data_3,
    output wire                         cpu_request_stop_3,
    input  wire [PC_WIDTH-1:0]              cpu_request_pc_0,
    input  wire [PC_WIDTH-1:0]              cpu_request_pc_1,
    input  wire [PC_WIDTH-1:0]              cpu_request_pc_2,
    input  wire                         pf_enable,
    input  wire                         lsu_response_read_enable_0,
    output wire                         lsu_response_valid_0,
    output wire [ACCESS_SIZE_WIDTH-1:0]     lsu_response_size_0,
    output wire [MASTER_ID_WIDTH-1:0]    lsu_response_master_id_0,
    output wire [ROB_IDX_WIDTH-1:0]          lsu_response_rob_index_0,
    output wire [WRITE_DATA_WIDTH-1:0]  lsu_response_data_0,
    input  wire                         lsu_response_read_enable_1,
    output wire                         lsu_response_valid_1,
    output wire [ACCESS_SIZE_WIDTH-1:0]     lsu_response_size_1,
    output wire [MASTER_ID_WIDTH-1:0]    lsu_response_master_id_1,
    output wire [ROB_IDX_WIDTH-1:0]          lsu_response_rob_index_1,
    output wire [WRITE_DATA_WIDTH-1:0]  lsu_response_data_1,
    input  wire                         lsu_response_read_enable_2,
    output wire                         lsu_response_valid_2,
    output wire                         lsu_response_is_write_ack_2,
    output wire [ACCESS_SIZE_WIDTH-1:0]     lsu_response_size_2,
    output wire [MASTER_ID_WIDTH-1:0]    lsu_response_master_id_2,
    output wire [ROB_IDX_WIDTH-1:0]          lsu_response_rob_index_2,
    output wire [WRITE_DATA_WIDTH-1:0]  lsu_response_data_2,
    input  wire                         lsu_response_read_enable_3,
    output wire                         lsu_response_valid_3,
    output wire                         lsu_response_is_write_ack_3,
    output wire [MASTER_ID_WIDTH-1:0]    lsu_response_master_id_3,
    output wire [ROB_IDX_WIDTH-1:0]          lsu_response_rob_index_3,
    output wire [LINE_BYTES*8-1:0]      lsu_response_data_3,
    output reg                          l2_error_sticky,
    output wire                         amo_lock_timeout_sticky,
    output reg                          ecc_correctable_pulse,
    output reg                          ecc_uncorrectable_sticky,
    output wire                             l1_dcache_req_valid_b0,
    output wire [L2_REQ_PACKET_WIDTH-1:0]   l1_dcache_req_b0,
    output wire                             l1_dcache_req_nc_b0,
    output wire [LINE_BYTES-1:0]            l1_dcache_req_mask_b0,
    input  wire                             s0_dcache_req_ready_b0,
    input  wire                             l1d_rsp_valid_b0,
    input  wire [L2_RSP_PACKET_WIDTH-1:0]   l1d_rsp_data_b0,
    input  wire                             l1d_rsp_err_b0,
    output wire                             l1d_rsp_ready_b0,
    input  wire                             l1d_snp_valid_b0,
    input  wire [L2_SNP_PACKET_WIDTH-1:0]   l1d_snp_data_b0,
    output wire                             l1d_snp_ready_b0,
    output wire                             l1d_ans_valid_b0,
    output wire [L2_ANS_PACKET_WIDTH-1:0]   l1d_ans_data_b0,
    input  wire                             l1d_ans_ready_b0,
    output wire                             l1_dcache_req_valid_b1,
    output wire [L2_REQ_PACKET_WIDTH-1:0]   l1_dcache_req_b1,
    output wire                             l1_dcache_req_nc_b1,
    output wire [LINE_BYTES-1:0]            l1_dcache_req_mask_b1,
    input  wire                             s0_dcache_req_ready_b1,
    input  wire                             l1d_rsp_valid_b1,
    input  wire [L2_RSP_PACKET_WIDTH-1:0]   l1d_rsp_data_b1,
    input  wire                             l1d_rsp_err_b1,
    output wire                             l1d_rsp_ready_b1,
    input  wire                             l1d_snp_valid_b1,
    input  wire [L2_SNP_PACKET_WIDTH-1:0]   l1d_snp_data_b1,
    output wire                             l1d_snp_ready_b1,
    output wire                             l1d_ans_valid_b1,
    output wire [L2_ANS_PACKET_WIDTH-1:0]   l1d_ans_data_b1,
    input  wire                             l1d_ans_ready_b1,
    output wire                             l1_dcache_req_valid_b2,
    output wire [L2_REQ_PACKET_WIDTH-1:0]   l1_dcache_req_b2,
    output wire                             l1_dcache_req_nc_b2,
    output wire [LINE_BYTES-1:0]            l1_dcache_req_mask_b2,
    input  wire                             s0_dcache_req_ready_b2,
    input  wire                             l1d_rsp_valid_b2,
    input  wire [L2_RSP_PACKET_WIDTH-1:0]   l1d_rsp_data_b2,
    input  wire                             l1d_rsp_err_b2,
    output wire                             l1d_rsp_ready_b2,
    input  wire                             l1d_snp_valid_b2,
    input  wire [L2_SNP_PACKET_WIDTH-1:0]   l1d_snp_data_b2,
    output wire                             l1d_snp_ready_b2,
    output wire                             l1d_ans_valid_b2,
    output wire [L2_ANS_PACKET_WIDTH-1:0]   l1d_ans_data_b2,
    input  wire                             l1d_ans_ready_b2,
    output wire                             l1_dcache_req_valid_b3,
    output wire [L2_REQ_PACKET_WIDTH-1:0]   l1_dcache_req_b3,
    output wire                             l1_dcache_req_nc_b3,
    output wire [LINE_BYTES-1:0]            l1_dcache_req_mask_b3,
    input  wire                             s0_dcache_req_ready_b3,
    input  wire                             l1d_rsp_valid_b3,
    input  wire [L2_RSP_PACKET_WIDTH-1:0]   l1d_rsp_data_b3,
    input  wire                             l1d_rsp_err_b3,
    output wire                             l1d_rsp_ready_b3,
    input  wire                             l1d_snp_valid_b3,
    input  wire [L2_SNP_PACKET_WIDTH-1:0]   l1d_snp_data_b3,
    output wire                             l1d_snp_ready_b3,
    output wire                             l1d_ans_valid_b3,
    output wire [L2_ANS_PACKET_WIDTH-1:0]   l1d_ans_data_b3,
    input  wire                             l1d_ans_ready_b3
);
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"
    localparam BANKS = NUM_BANKS;
    localparam TRAIN_TRIPLE_WIDTH = $clog2(`L1D_PF_PAGE_BYTES) + 2;
    wire [BANKS-1:0]                     l2_req_valid_bus;
    wire [BANKS*L2_REQ_PACKET_WIDTH-1:0] l2_req_packet_bus;
    wire [BANKS-1:0]                     l2_req_nc_bus;
    wire [BANKS*LINE_BYTES-1:0]          l2_req_mask_bus;
    wire [BANKS-1:0]                     l2_req_ready_bus;
    wire [BANKS-1:0]                     l2_rsp_valid_bus;
    wire [BANKS*L2_RSP_PACKET_WIDTH-1:0] l2_rsp_packet_bus;
    wire [BANKS-1:0]                     l2_rsp_err_bus;
    wire [BANKS-1:0]                     l2_rsp_ready_bus;
    wire [BANKS-1:0]                     l2_snp_valid_bus;
    wire [BANKS*L2_SNP_PACKET_WIDTH-1:0] l2_snp_packet_bus;
    wire [BANKS-1:0]                     l2_snp_ready_bus;
    wire [BANKS-1:0]                     l2_ans_valid_bus;
    wire [BANKS*L2_ANS_PACKET_WIDTH-1:0] l2_ans_packet_bus;
    wire [BANKS-1:0]                     l2_ans_ready_bus;
    assign l2_req_ready_bus  = {s0_dcache_req_ready_b3, s0_dcache_req_ready_b2, s0_dcache_req_ready_b1, s0_dcache_req_ready_b0};
    assign l2_rsp_valid_bus  = {l1d_rsp_valid_b3, l1d_rsp_valid_b2, l1d_rsp_valid_b1, l1d_rsp_valid_b0};
    assign l2_rsp_packet_bus = {l1d_rsp_data_b3, l1d_rsp_data_b2, l1d_rsp_data_b1, l1d_rsp_data_b0};
    assign l2_rsp_err_bus    = {l1d_rsp_err_b3, l1d_rsp_err_b2, l1d_rsp_err_b1, l1d_rsp_err_b0};
    assign l2_snp_valid_bus  = {l1d_snp_valid_b3, l1d_snp_valid_b2, l1d_snp_valid_b1, l1d_snp_valid_b0};
    assign l2_snp_packet_bus = {l1d_snp_data_b3, l1d_snp_data_b2, l1d_snp_data_b1, l1d_snp_data_b0};
    assign l2_ans_ready_bus  = {l1d_ans_ready_b3, l1d_ans_ready_b2, l1d_ans_ready_b1, l1d_ans_ready_b0};
    assign {l1_dcache_req_valid_b3, l1_dcache_req_valid_b2, l1_dcache_req_valid_b1, l1_dcache_req_valid_b0} = l2_req_valid_bus;
    assign {l1_dcache_req_b3, l1_dcache_req_b2, l1_dcache_req_b1, l1_dcache_req_b0}                         = l2_req_packet_bus;
    assign {l1_dcache_req_nc_b3, l1_dcache_req_nc_b2, l1_dcache_req_nc_b1, l1_dcache_req_nc_b0}             = l2_req_nc_bus;
    assign {l1_dcache_req_mask_b3, l1_dcache_req_mask_b2, l1_dcache_req_mask_b1, l1_dcache_req_mask_b0}     = l2_req_mask_bus;
    assign {l1d_rsp_ready_b3, l1d_rsp_ready_b2, l1d_rsp_ready_b1, l1d_rsp_ready_b0}                         = l2_rsp_ready_bus;
    assign {l1d_snp_ready_b3, l1d_snp_ready_b2, l1d_snp_ready_b1, l1d_snp_ready_b0}                         = l2_snp_ready_bus;
    assign {l1d_ans_valid_b3, l1d_ans_valid_b2, l1d_ans_valid_b1, l1d_ans_valid_b0}                         = l2_ans_valid_bus;
    assign {l1d_ans_data_b3, l1d_ans_data_b2, l1d_ans_data_b1, l1d_ans_data_b0}                             = l2_ans_packet_bus;
    wire [1:0]        no_pf_bits   = 2'b00;
    wire              is_lr_0         = (HAS_AMO != 0) && cpu_request_is_lr_0;
    wire              is_lr_1         = (HAS_AMO != 0) && cpu_request_is_lr_1;
    wire              is_atomic_2     = (HAS_AMO != 0) && (cpu_request_is_sc_2 || cpu_request_is_amo_2);
    wire              is_amo_2        = is_atomic_2 && cpu_request_is_amo_2;
    wire [AMO_OPERATION_WIDTH-1:0] amo_operation_2    = is_amo_2 ? cpu_request_amo_operation_2[AMO_OPERATION_WIDTH-1:0] : {AMO_OPERATION_WIDTH{1'b0}};
    wire              req_valid_0  = cpu_request_valid_0;
    wire              req_valid_1  = cpu_request_valid_1;
    wire              req_valid_2  = cpu_request_valid_2;
    wire              req_valid_3  = (HAS_VPU != 0) && cpu_request_valid_3;
    wire [REQ_WIDTH-1:0]  req_packet_0 = {no_pf_bits, 1'b0, 2'd0, {AMO_OPERATION_WIDTH{1'b0}}, 1'b0, is_lr_0, 1'b0, cpu_request_cacheable_0,
                                      cpu_request_size_0, cpu_request_master_id_0, cpu_request_rob_index_0, cpu_request_addr_0,
                                      {WRITE_DATA_WIDTH{1'b0}}};
    wire [REQ_WIDTH-1:0]  req_packet_1 = {no_pf_bits, 1'b0, 2'd1, {AMO_OPERATION_WIDTH{1'b0}}, 1'b0, is_lr_1, 1'b0, cpu_request_cacheable_1,
                                      cpu_request_size_1, cpu_request_master_id_1, cpu_request_rob_index_1, cpu_request_addr_1,
                                      {WRITE_DATA_WIDTH{1'b0}}};
    wire [REQ_WIDTH-1:0]  req_packet_2 = {no_pf_bits, 1'b0, 2'd2, amo_operation_2, is_amo_2, is_atomic_2, 1'b1, cpu_request_cacheable_2,
                                      cpu_request_size_2, cpu_request_master_id_2, cpu_request_rob_index_2, cpu_request_addr_2,
                                      cpu_request_store_data_2};
    wire [REQ_WIDTH-1:0]  req_packet_3 = {no_pf_bits, 1'b1, 2'd3, {AMO_OPERATION_WIDTH{1'b0}}, 1'b0, 1'b0, cpu_request_is_write_3, 1'b1,
                                      {ACCESS_SIZE_WIDTH{1'b1}}, cpu_request_master_id_3, cpu_request_rob_index_3, cpu_request_addr_3,
                                      {WRITE_DATA_WIDTH{1'b0}}};
    wire [BANKS-1:0]           bank_arrival_request_0;
    wire [BANKS-1:0]           bank_arrival_request_1;
    wire [BANKS-1:0]           bank_arrival_request_2;
    wire [BANKS-1:0]           bank_arrival_request_3;
    wire [BANKS-1:0]           bank_drain_request;
    wire [BANKS*REQ_WIDTH-1:0]     bank_drain_packet;
    wire [BANKS*PC_WIDTH-1:0]      bank_drain_pc;
    wire [BANKS*LINE_WIDTH-1:0]    bank_arrival_line_data;
    wire [BANKS-1:0]           bank_arrival_allocated_0;
    wire [BANKS-1:0]           bank_arrival_allocated_1;
    wire [BANKS-1:0]           bank_arrival_allocated_2;
    wire [BANKS-1:0]           bank_arrival_allocated_3;
    wire [BANKS-1:0]           bank_drain_allocated;
    wire [BANKS*TRACKER_FREE_CNT_WIDTH-1:0] bank_tracker_free_count;
    wire [BANKS-1:0]           bank_vector_slot_available;
    wire                    port_stop_3;
    wire [PC_WIDTH-1:0]         vpu_pc_zero;
    assign vpu_pc_zero = {PC_WIDTH{1'b0}};
    l1d_port_front #(`L1D_PARAMS_PASS, .PORT_QUEUE_DEPTH(PORT_QUEUE_DEPTH), .HAS_LINE_PORT(HAS_VPU)) u_port_front (
        .clk                      (clk),
        .rst                      (rst),
        .port_request_valid_0     (req_valid_0),
        .port_request_valid_1     (req_valid_1),
        .port_request_valid_2     (req_valid_2),
        .port_request_valid_3     (req_valid_3),
        .port_request_packet_0    (req_packet_0),
        .port_request_packet_1    (req_packet_1),
        .port_request_packet_2    (req_packet_2),
        .port_request_packet_3    (req_packet_3),
        .port_request_pc_0        (cpu_request_pc_0),
        .port_request_pc_1        (cpu_request_pc_1),
        .port_request_pc_2        (cpu_request_pc_2),
        .port_request_pc_3        (vpu_pc_zero),
        .port_stop_0              (cpu_request_stop_0),
        .port_stop_1              (cpu_request_stop_1),
        .port_stop_2              (cpu_request_stop_2),
        .port_stop_3              (port_stop_3),
        .port_request_line_3      (cpu_request_line_data_3),
        .bank_tracker_free_count  (bank_tracker_free_count),
        .bank_vector_slot_available  (bank_vector_slot_available),
        .bank_arrival_request_0   (bank_arrival_request_0),
        .bank_arrival_request_1   (bank_arrival_request_1),
        .bank_arrival_request_2   (bank_arrival_request_2),
        .bank_arrival_request_3   (bank_arrival_request_3),
        .bank_drain_request       (bank_drain_request),
        .bank_drain_packet        (bank_drain_packet),
        .bank_drain_pc            (bank_drain_pc),
        .bank_arrival_line_data   (bank_arrival_line_data),
        .bank_arrival_allocated_0 (bank_arrival_allocated_0),
        .bank_arrival_allocated_1 (bank_arrival_allocated_1),
        .bank_arrival_allocated_2 (bank_arrival_allocated_2),
        .bank_arrival_allocated_3 (bank_arrival_allocated_3),
        .bank_drain_allocated     (bank_drain_allocated)
    );
    assign cpu_request_stop_3 = (HAS_VPU != 0) ? port_stop_3 : 1'b1;
    wire [BANKS-1:0]               bank_rsp_valid;
    wire [BANKS*RSP_WIDTH-1:0]        bank_rsp_packet;
    wire [BANKS*LINE_WIDTH-1:0]        bank_rsp_line_data;
    wire [BANKS*RSP_FREE_CNT_WIDTH-1:0]        rsp_free_by_bank_0;
    wire [BANKS*RSP_FREE_CNT_WIDTH-1:0]        rsp_free_by_bank_1;
    wire [BANKS*RSP_FREE_CNT_WIDTH-1:0]        rsp_free_by_bank_2;
    wire [BANKS*RSP_FREE_CNT_WIDTH-1:0]        rsp_free_by_bank_3;
    wire [BANKS*RSP_FREE_CNT_WIDTH-1:0]        rsp_free_next_by_bank_0;
    wire [BANKS*RSP_FREE_CNT_WIDTH-1:0]        rsp_free_next_by_bank_1;
    wire [BANKS*RSP_FREE_CNT_WIDTH-1:0]        rsp_free_next_by_bank_2;
    wire [BANKS*RSP_FREE_CNT_WIDTH-1:0]        rsp_free_next_by_bank_3;
    wire [BANKS-1:0]               bank_reservation_event;
    reg  [BANKS-1:0]               other_bank_reservation_event_q;
    wire [BANKS-1:0]               pf_hint_valid;
    wire [BANKS*LINE_ADDR_WIDTH-1:0]   pf_hint_line_addr;
    wire [BANKS-1:0]               pf_hint_unique;
    wire [BANKS-1:0]               pf_hint_ready;
    wire [BANKS-1:0]               bank_train_valid;
    wire [BANKS*PORT_IDX_WIDTH-1:0]        bank_train_port;
    wire [BANKS*PC_WIDTH-1:0]          bank_train_pc;
    wire [BANKS*ADDR_WIDTH-1:0]        bank_train_addr;
    wire [BANKS*TRAIN_TRIPLE_WIDTH-1:0] bank_train_triple_offset;
    wire [BANKS-1:0]               bank_train_is_store;
    wire [BANKS-1:0]               bank_train_miss;
    wire [BANKS-1:0]               bank_train_pf_hit;
    wire [BANKS-1:0]               bank_train_no_train;
    wire [BANKS-1:0]               bank_evict_valid;
    wire [BANKS*LINE_ADDR_WIDTH-1:0]   bank_evict_line_addr;
    wire [BANKS-1:0]               bank_pf_feedback_valid;
    wire [BANKS*LINE_ADDR_WIDTH-1:0]   bank_pf_feedback_line_addr;
    wire [BANKS*2-1:0]             bank_pf_feedback_result;
    wire [BANKS-1:0]               bank_ecc_correctable;
    wire [BANKS-1:0]               bank_ecc_uncorrectable;
    localparam FRONT_TRAIN_PORTS = 3;
    wire [FRONT_TRAIN_PORTS-1:0]            front_train_valid;
    wire [FRONT_TRAIN_PORTS*PC_WIDTH-1:0]   front_train_pc;
    wire [FRONT_TRAIN_PORTS*ADDR_WIDTH-1:0] front_train_addr;
    wire [FRONT_TRAIN_PORTS-1:0]            front_train_store;
    assign front_train_valid[0] = cpu_request_valid_0 && cpu_request_cacheable_0 && !is_lr_0
                                  && (cpu_request_master_id_0 == MASTER_ID_LSU);
    assign front_train_valid[1] = cpu_request_valid_1 && cpu_request_cacheable_1 && !is_lr_1
                                  && (cpu_request_master_id_1 == MASTER_ID_LSU);
    assign front_train_valid[2] = cpu_request_valid_2 && cpu_request_cacheable_2 && !is_atomic_2
                                  && (cpu_request_master_id_2 == MASTER_ID_LSU);
    assign front_train_pc    = {cpu_request_pc_2, cpu_request_pc_1, cpu_request_pc_0};
    assign front_train_addr  = {cpu_request_addr_2, cpu_request_addr_1, cpu_request_addr_0};
    assign front_train_store = 3'b100;
    wire [BANKS-1:0]               bank_read_req_valid, bank_read_req_ready, bank_read_req_non_cacheable, bank_read_req_unique;
    wire [BANKS*AXI_ADDR_WIDTH-1:0]    bank_read_req_addr;
    wire [BANKS*8-1:0]             bank_read_req_burst_len;
    wire [BANKS*3-1:0]             bank_read_req_size;
    wire [BANKS*AXI_SUB_ID_WIDTH-1:0]   bank_read_req_sub_id;
    wire [BANKS-1:0]               bank_read_data_valid;
    wire [BANKS*AXI_SUB_ID_WIDTH-1:0] bank_read_data_sub_id;
    wire [BANKS-1:0]               bank_read_data_non_cacheable;
    wire [BANKS-1:0]               bank_read_data_error;
    wire [BANKS-1:0]               bank_read_data_shared;
    wire [BANKS-1:0]               bank_read_data_dirty;
    wire [BANKS*LINE_WIDTH-1:0]    bank_read_line_data;
    wire [BANKS*AXI_DATA_WIDTH-1:0] bank_read_nc_data;
    wire [BANKS-1:0]               bank_write_req_valid, bank_write_req_ready, bank_write_req_non_cacheable;
    wire [BANKS*AXI_ADDR_WIDTH-1:0]    bank_write_req_addr;
    wire [BANKS*8-1:0]             bank_write_req_burst_len;
    wire [BANKS*3-1:0]             bank_write_req_size;
    wire [BANKS*AXI_SUB_ID_WIDTH-1:0]   bank_write_req_sub_id;
    wire [BANKS*LINE_WIDTH-1:0]        bank_write_req_data;
    wire [BANKS*AXI_STROBE_WIDTH-1:0]    bank_write_req_strobe;
    wire [BANKS-1:0]               bank_write_rsp_valid;
    wire [BANKS*AXI_SUB_ID_WIDTH-1:0] bank_write_rsp_sub_id;
    wire [BANKS-1:0]               bank_write_rsp_non_cacheable;
    wire [BANKS-1:0]               bank_write_rsp_error;
    reg                         maintenance_start_q;
    reg                         maintenance_operation_q;
    wire [BANKS-1:0]               bank_maintenance_done;
    wire [BANKS-1:0]               bank_amo_lock_timeout;
    wire [BANKS-1:0]               l2_error_pulse;
    wire [BANKS-1:0]               bank_refill_handover_busy;
    wire [BANKS-1:0]               bank_snoop_valid, bank_snoop_ready;
    wire [BANKS*LINE_ADDR_WIDTH-1:0] bank_snoop_line_addr;
    wire [BANKS-1:0]               bank_snoop_invalidate;
    wire [BANKS-1:0]               bank_snoop_response_valid;
    wire [BANKS*SNP_RSP_WIDTH-1:0]        bank_snoop_response_packet;
    wire [BANKS*SNP_RSP_FREE_CNT_WIDTH-1:0]    bank_snoop_response_fifo_free;
    genvar bank_idx;
    generate
        for (bank_idx = 0; bank_idx < BANKS; bank_idx = bank_idx + 1) begin : g_bank
            l1d_bank #(`L1D_PARAMS_PASS, .BANK_ID(bank_idx)) u_bank (
                .clk                          (clk),
                .rst                          (rst),
                .arrival_request_0            (bank_arrival_request_0[bank_idx]),
                .arrival_request_1            (bank_arrival_request_1[bank_idx]),
                .arrival_request_2            (bank_arrival_request_2[bank_idx]),
                .arrival_request_3            (bank_arrival_request_3[bank_idx]),
                .arrival_packet_0             (req_packet_0),
                .arrival_packet_1             (req_packet_1),
                .arrival_packet_2             (req_packet_2),
                .arrival_packet_3             (req_packet_3),
                .arrival_pc_0                 (cpu_request_pc_0),
                .arrival_pc_1                 (cpu_request_pc_1),
                .arrival_pc_2                 (cpu_request_pc_2),
                .arrival_pc_3                 (vpu_pc_zero),
                .drain_request                (bank_drain_request[bank_idx]),
                .drain_packet                 (bank_drain_packet[bank_idx*REQ_WIDTH +: REQ_WIDTH]),
                .drain_pc                     (bank_drain_pc[bank_idx*PC_WIDTH +: PC_WIDTH]),
                .arrival_allocated_0          (bank_arrival_allocated_0[bank_idx]),
                .arrival_allocated_1          (bank_arrival_allocated_1[bank_idx]),
                .arrival_allocated_2          (bank_arrival_allocated_2[bank_idx]),
                .arrival_allocated_3          (bank_arrival_allocated_3[bank_idx]),
                .drain_allocated              (bank_drain_allocated[bank_idx]),
                .tracker_free_cnt         (bank_tracker_free_count[bank_idx*TRACKER_FREE_CNT_WIDTH +: TRACKER_FREE_CNT_WIDTH]),
                .vector_slot_available           (bank_vector_slot_available[bank_idx]),
                .lsu_request_line_data        (bank_arrival_line_data[bank_idx*LINE_WIDTH +: LINE_WIDTH]),
                .lsu_response_valid           (bank_rsp_valid[bank_idx]),
                .lsu_response_packet          (bank_rsp_packet[bank_idx*RSP_WIDTH +: RSP_WIDTH]),
                .lsu_response_line_data       (bank_rsp_line_data[bank_idx*LINE_WIDTH +: LINE_WIDTH]),
                .lsu_response_fifo_free_0     (rsp_free_by_bank_0[bank_idx*RSP_FREE_CNT_WIDTH +: RSP_FREE_CNT_WIDTH]),
                .lsu_response_fifo_free_1     (rsp_free_by_bank_1[bank_idx*RSP_FREE_CNT_WIDTH +: RSP_FREE_CNT_WIDTH]),
                .lsu_response_fifo_free_2     (rsp_free_by_bank_2[bank_idx*RSP_FREE_CNT_WIDTH +: RSP_FREE_CNT_WIDTH]),
                .lsu_response_fifo_free_3     (rsp_free_by_bank_3[bank_idx*RSP_FREE_CNT_WIDTH +: RSP_FREE_CNT_WIDTH]),
                .lsu_response_fifo_free_next_0 (rsp_free_next_by_bank_0[bank_idx*RSP_FREE_CNT_WIDTH +: RSP_FREE_CNT_WIDTH]),
                .lsu_response_fifo_free_next_1 (rsp_free_next_by_bank_1[bank_idx*RSP_FREE_CNT_WIDTH +: RSP_FREE_CNT_WIDTH]),
                .lsu_response_fifo_free_next_2 (rsp_free_next_by_bank_2[bank_idx*RSP_FREE_CNT_WIDTH +: RSP_FREE_CNT_WIDTH]),
                .lsu_response_fifo_free_next_3 (rsp_free_next_by_bank_3[bank_idx*RSP_FREE_CNT_WIDTH +: RSP_FREE_CNT_WIDTH]),
                .snoop_request_valid          (bank_snoop_valid[bank_idx]),
                .snoop_request_line_addr      (bank_snoop_line_addr[bank_idx*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH]),
                .snoop_request_invalidate     (bank_snoop_invalidate[bank_idx]),
                .snoop_request_ready          (bank_snoop_ready[bank_idx]),
                .snoop_response_valid         (bank_snoop_response_valid[bank_idx]),
                .snoop_response_packet        (bank_snoop_response_packet[bank_idx*SNP_RSP_WIDTH +: SNP_RSP_WIDTH]),
                .snoop_response_fifo_free     (bank_snoop_response_fifo_free[bank_idx*SNP_RSP_FREE_CNT_WIDTH +: SNP_RSP_FREE_CNT_WIDTH]),
                .prefetch_request_valid       (pf_hint_valid[bank_idx]),
                .prefetch_request_line_addr   (pf_hint_line_addr[bank_idx*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH]),
                .prefetch_request_unique      (pf_hint_unique[bank_idx]),
                .prefetch_request_ready       (pf_hint_ready[bank_idx]),
                .axi_read_req_valid           (bank_read_req_valid[bank_idx]),
                .axi_read_req_ready           (bank_read_req_ready[bank_idx]),
                .axi_read_req_addr            (bank_read_req_addr[bank_idx*AXI_ADDR_WIDTH +: AXI_ADDR_WIDTH]),
                .axi_read_req_burst_len       (bank_read_req_burst_len[bank_idx*8 +: 8]),
                .axi_read_req_size            (bank_read_req_size[bank_idx*3 +: 3]),
                .axi_read_req_sub_id          (bank_read_req_sub_id[bank_idx*AXI_SUB_ID_WIDTH +: AXI_SUB_ID_WIDTH]),
                .axi_read_req_non_cacheable   (bank_read_req_non_cacheable[bank_idx]),
                .axi_read_req_unique          (bank_read_req_unique[bank_idx]),
                .axi_read_data_valid          (bank_read_data_valid[bank_idx]),
                .axi_read_data_sub_id         (bank_read_data_sub_id[bank_idx*AXI_SUB_ID_WIDTH +: AXI_SUB_ID_WIDTH]),
                .axi_read_data_non_cacheable  (bank_read_data_non_cacheable[bank_idx]),
                .axi_read_line_data           (bank_read_line_data[bank_idx*LINE_WIDTH +: LINE_WIDTH]),
                .axi_read_nc_data             (bank_read_nc_data[bank_idx*AXI_DATA_WIDTH +: AXI_DATA_WIDTH]),
                .axi_read_data_error          (bank_read_data_error[bank_idx]),
                .axi_read_data_shared         (bank_read_data_shared[bank_idx]),
                .axi_read_data_dirty          (bank_read_data_dirty[bank_idx]),
                .axi_write_req_valid          (bank_write_req_valid[bank_idx]),
                .axi_write_req_ready          (bank_write_req_ready[bank_idx]),
                .axi_write_req_addr           (bank_write_req_addr[bank_idx*AXI_ADDR_WIDTH +: AXI_ADDR_WIDTH]),
                .axi_write_req_burst_len      (bank_write_req_burst_len[bank_idx*8 +: 8]),
                .axi_write_req_size           (bank_write_req_size[bank_idx*3 +: 3]),
                .axi_write_req_sub_id         (bank_write_req_sub_id[bank_idx*AXI_SUB_ID_WIDTH +: AXI_SUB_ID_WIDTH]),
                .axi_write_req_non_cacheable  (bank_write_req_non_cacheable[bank_idx]),
                .axi_write_req_data           (bank_write_req_data[bank_idx*LINE_WIDTH +: LINE_WIDTH]),
                .axi_write_req_strobe         (bank_write_req_strobe[bank_idx*AXI_STROBE_WIDTH +: AXI_STROBE_WIDTH]),
                .axi_write_rsp_valid         (bank_write_rsp_valid[bank_idx]),
                .axi_write_rsp_sub_id        (bank_write_rsp_sub_id[bank_idx*AXI_SUB_ID_WIDTH +: AXI_SUB_ID_WIDTH]),
                .axi_write_rsp_non_cacheable (bank_write_rsp_non_cacheable[bank_idx]),
                .axi_write_rsp_error         (bank_write_rsp_error[bank_idx]),
                .refill_handover_busy         (bank_refill_handover_busy[bank_idx]),
                .maintenance_start                  (maintenance_start_q),
                .maintenance_is_flush            (maintenance_operation_q),
                .maintenance_done                   (bank_maintenance_done[bank_idx]),
                .amo_lock_timeout_pulse       (bank_amo_lock_timeout[bank_idx]),
                .reservation_event_pulse              (bank_reservation_event[bank_idx]),
                .other_bank_reservation_event         (other_bank_reservation_event_q[bank_idx]),
                .train_valid                  (bank_train_valid[bank_idx]),
                .train_port                   (bank_train_port[bank_idx*PORT_IDX_WIDTH +: PORT_IDX_WIDTH]),
                .train_pc                     (bank_train_pc[bank_idx*PC_WIDTH +: PC_WIDTH]),
                .train_addr                   (bank_train_addr[bank_idx*ADDR_WIDTH +: ADDR_WIDTH]),
                .train_triple_offset          (bank_train_triple_offset[bank_idx*TRAIN_TRIPLE_WIDTH +: TRAIN_TRIPLE_WIDTH]),
                .train_is_store               (bank_train_is_store[bank_idx]),
                .train_miss                   (bank_train_miss[bank_idx]),
                .train_pf_hit                 (bank_train_pf_hit[bank_idx]),
                .train_no_train               (bank_train_no_train[bank_idx]),
                .evict_valid                  (bank_evict_valid[bank_idx]),
                .evict_line_addr              (bank_evict_line_addr[bank_idx*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH]),
                .pf_feedback_valid                  (bank_pf_feedback_valid[bank_idx]),
                .pf_feedback_line_addr              (bank_pf_feedback_line_addr[bank_idx*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH]),
                .pf_feedback_result                 (bank_pf_feedback_result[bank_idx*2 +: 2]),
                .ecc_correctable              (bank_ecc_correctable[bank_idx]),
                .ecc_uncorrectable            (bank_ecc_uncorrectable[bank_idx])
            );
        end
    endgenerate
    generate
        if (HAS_PF != 0) begin : g_prefetch
            l1d_prefetch_unit #(`L1D_PARAMS_PASS) u_prefetch_unit (
                .clk              (clk),
                .rst              (rst),
                .pf_enable        (pf_enable),
                .train_valid      (bank_train_valid),
                .train_pc         (bank_train_pc),
                .train_addr       (bank_train_addr),
                .train_triple_offset (bank_train_triple_offset),
                .train_is_store   (bank_train_is_store),
                .train_miss       (bank_train_miss),
                .train_pf_hit     (bank_train_pf_hit),
                .train_no_train   (bank_train_no_train),
                .front_valid      (front_train_valid),
                .front_pc         (front_train_pc),
                .front_addr       (front_train_addr),
                .front_store      (front_train_store),
                .evict_valid      (bank_evict_valid),
                .evict_line_addr  (bank_evict_line_addr),
                .pf_feedback_valid      (bank_pf_feedback_valid),
                .pf_feedback_line_addr  (bank_pf_feedback_line_addr),
                .pf_feedback_result     (bank_pf_feedback_result),
                .pf_req_ready     (pf_hint_ready),
                .pf_req_valid     (pf_hint_valid),
                .pf_req_line_addr (pf_hint_line_addr),
                .pf_req_unique    (pf_hint_unique)
            );
        end else begin : g_no_prefetch
            assign pf_hint_valid  = {BANKS{1'b0}};
            assign pf_hint_line_addr   = {(BANKS*LINE_ADDR_WIDTH){1'b0}};
            assign pf_hint_unique = {BANKS{1'b0}};
        end
    endgenerate
    always @(posedge clk) begin : ecc_status_proc
        if (rst) begin
            ecc_correctable_pulse    <= 1'b0;
            ecc_uncorrectable_sticky <= 1'b0;
        end else begin
            ecc_correctable_pulse <= |bank_ecc_correctable;
            if (|bank_ecc_uncorrectable) ecc_uncorrectable_sticky <= 1'b1;
        end
    end
    localparam L2_SNP_ACTION_LSB    = 0;
    localparam L2_SNP_ID_LSB        = L2_SNP_ACTION_LSB + L2_SNP_ACTION_WIDTH;
    localparam L2_SNP_ADDR_LSB      = L2_SNP_ID_LSB + L2_SNP_ID_WIDTH;
    localparam SNP_ADDR_PAD_WIDTH   = ADDR_WIDTH - L2_SNP_ADDR_WIDTH;
    localparam [L2_SNP_ACTION_WIDTH-1:0] L2_SNP_ACTION_INVALIDATE = 0;
    genvar snoop_bank_idx;
    generate
        for (snoop_bank_idx = 0; snoop_bank_idx < BANKS; snoop_bank_idx = snoop_bank_idx + 1) begin : g_snoop_control
            wire [L2_SNP_PACKET_WIDTH-1:0] snoop_packet;
            wire [L2_SNP_ADDR_WIDTH-1:0]   snoop_packet_addr;
            wire [L2_SNP_ACTION_WIDTH-1:0] snoop_packet_action;
            wire [ADDR_WIDTH-1:0]          snoop_request_addr;
            wire [L2_SNP_ID_WIDTH-1:0]     snoop_request_sid;
            wire                           snoop_request_invalidate;
            wire [L2_SNP_ID_WIDTH-1:0]     snoop_response_sid;
            wire                           snoop_response_dirty;
            wire [LINE_WIDTH-1:0]          snoop_response_data;
            assign snoop_packet             = l2_snp_packet_bus[snoop_bank_idx*L2_SNP_PACKET_WIDTH +: L2_SNP_PACKET_WIDTH];
            assign snoop_packet_addr        = snoop_packet[L2_SNP_ADDR_LSB +: L2_SNP_ADDR_WIDTH];
            assign snoop_packet_action      = snoop_packet[L2_SNP_ACTION_LSB +: L2_SNP_ACTION_WIDTH];
            assign snoop_request_sid        = snoop_packet[L2_SNP_ID_LSB +: L2_SNP_ID_WIDTH];
            assign snoop_request_addr       = {{SNP_ADDR_PAD_WIDTH{1'b0}}, snoop_packet_addr};
            assign snoop_request_invalidate = (snoop_packet_action == L2_SNP_ACTION_INVALIDATE);
            assign l2_ans_packet_bus[snoop_bank_idx*L2_ANS_PACKET_WIDTH +: L2_ANS_PACKET_WIDTH] =
                {snoop_response_data,
                 snoop_response_dirty,
                 snoop_response_sid};
            l1d_snoop_ctrl #(`L1D_PARAMS_PASS, .SNP_SID_WIDTH(L2_SNP_ID_WIDTH), .BANK_ID(snoop_bank_idx)) u_snoop_control (
                .clk                           (clk),
                .rst                           (rst),
                .snoop_request_valid           (l2_snp_valid_bus[snoop_bank_idx]),
                .snoop_request_ready           (l2_snp_ready_bus[snoop_bank_idx]),
                .snoop_request_sid             (snoop_request_sid),
                .snoop_request_addr            (snoop_request_addr),
                .snoop_request_invalidate      (snoop_request_invalidate),
                .bank_snoop_valid              (bank_snoop_valid[snoop_bank_idx]),
                .bank_snoop_line_addr          (bank_snoop_line_addr[snoop_bank_idx*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH]),
                .bank_snoop_invalidate         (bank_snoop_invalidate[snoop_bank_idx]),
                .bank_snoop_ready              (bank_snoop_ready[snoop_bank_idx]),
                .bank_snoop_response_valid     (bank_snoop_response_valid[snoop_bank_idx]),
                .bank_snoop_response_packet    (bank_snoop_response_packet[snoop_bank_idx*SNP_RSP_WIDTH +: SNP_RSP_WIDTH]),
                .bank_snoop_response_fifo_free (bank_snoop_response_fifo_free[snoop_bank_idx*SNP_RSP_FREE_CNT_WIDTH +: SNP_RSP_FREE_CNT_WIDTH]),
                .snoop_response_valid          (l2_ans_valid_bus[snoop_bank_idx]),
                .snoop_response_ready          (l2_ans_ready_bus[snoop_bank_idx]),
                .snoop_response_sid            (snoop_response_sid),
                .snoop_response_dirty          (snoop_response_dirty),
                .snoop_response_data           (snoop_response_data)
            );
        end
    endgenerate
    localparam VPU_ANSWER_WIDTH = RSP_WIDTH + LINE_WIDTH;
    localparam [RSP_WIDTH-1:0] RSP_DATA_MASK = {{(RSP_WIDTH-WRITE_DATA_WIDTH){1'b0}}, {WRITE_DATA_WIDTH{1'b1}}} << RSP_DATA_LSB;
    localparam [RSP_FREE_CNT_WIDTH-1:0] RSP_FIFO_ALL_FREE = RSP_FIFO_DEPTH;
    wire [BANKS-1:0]        rsp_for_port_0;
    wire [BANKS-1:0]        rsp_for_port_1;
    wire [BANKS-1:0]        rsp_for_port_2;
    wire [BANKS-1:0]        rsp_for_port_3;
    wire [BANKS*VPU_ANSWER_WIDTH-1:0] vpu_bank_rsp_packet;
    genvar route_bank_idx;
    generate
        for (route_bank_idx = 0; route_bank_idx < BANKS; route_bank_idx = route_bank_idx + 1) begin : g_rsp_route
            wire [PORT_IDX_WIDTH-1:0] answer_port = bank_rsp_packet[route_bank_idx*RSP_WIDTH + RSP_PORT_LSB +: PORT_IDX_WIDTH];
            assign rsp_for_port_0[route_bank_idx] = bank_rsp_valid[route_bank_idx] && (answer_port == 2'd0);
            assign rsp_for_port_1[route_bank_idx] = bank_rsp_valid[route_bank_idx] && (answer_port == 2'd1);
            assign rsp_for_port_2[route_bank_idx] = bank_rsp_valid[route_bank_idx] && (answer_port == 2'd2);
            assign rsp_for_port_3[route_bank_idx] = bank_rsp_valid[route_bank_idx] && (answer_port == 2'd3);
            assign vpu_bank_rsp_packet[route_bank_idx*VPU_ANSWER_WIDTH +: VPU_ANSWER_WIDTH] =
                {bank_rsp_line_data[route_bank_idx*LINE_WIDTH +: LINE_WIDTH], (bank_rsp_packet[route_bank_idx*RSP_WIDTH +: RSP_WIDTH] & ~RSP_DATA_MASK)};
        end
    endgenerate
    wire              merged_valid_0, merged_valid_1, merged_valid_2;
    wire [RSP_WIDTH-1:0] merged_packet_0;
    wire [RSP_WIDTH-1:0] merged_packet_1;
    wire [RSP_WIDTH-1:0] merged_packet_2;
    l1d_resp_merge #(`L1D_PARAMS_PASS) u_rsp_merge_0 (
        .clk (clk), .rst (rst),
        .bank_response_valid (rsp_for_port_0), .bank_response_packet (bank_rsp_packet), .bank_response_fifo_free (rsp_free_by_bank_0),
        .bank_response_fifo_free_next (rsp_free_next_by_bank_0),
        .merged_response_valid (merged_valid_0), .merged_response_packet (merged_packet_0), .lsu_read_enable (lsu_response_read_enable_0)
    );
    l1d_resp_merge #(`L1D_PARAMS_PASS) u_rsp_merge_1 (
        .clk (clk), .rst (rst),
        .bank_response_valid (rsp_for_port_1), .bank_response_packet (bank_rsp_packet), .bank_response_fifo_free (rsp_free_by_bank_1),
        .bank_response_fifo_free_next (rsp_free_next_by_bank_1),
        .merged_response_valid (merged_valid_1), .merged_response_packet (merged_packet_1), .lsu_read_enable (lsu_response_read_enable_1)
    );
    l1d_resp_merge #(`L1D_PARAMS_PASS) u_rsp_merge_2 (
        .clk (clk), .rst (rst),
        .bank_response_valid (rsp_for_port_2), .bank_response_packet (bank_rsp_packet), .bank_response_fifo_free (rsp_free_by_bank_2),
        .bank_response_fifo_free_next (rsp_free_next_by_bank_2),
        .merged_response_valid (merged_valid_2), .merged_response_packet (merged_packet_2), .lsu_read_enable (lsu_response_read_enable_2)
    );
    assign lsu_response_valid_0 = merged_valid_0;
    assign lsu_response_size_0  = merged_packet_0[RSP_SIZE_LSB +: ACCESS_SIZE_WIDTH];
    assign lsu_response_master_id_0 = merged_packet_0[RSP_MASTER_ID_LSB  +: MASTER_ID_WIDTH];
    assign lsu_response_rob_index_0       = merged_packet_0[RSP_ROB_IDX_LSB  +: ROB_IDX_WIDTH];
    assign lsu_response_data_0      = merged_packet_0[RSP_DATA_LSB +: WRITE_DATA_WIDTH];
    assign lsu_response_valid_1 = merged_valid_1;
    assign lsu_response_size_1  = merged_packet_1[RSP_SIZE_LSB +: ACCESS_SIZE_WIDTH];
    assign lsu_response_master_id_1 = merged_packet_1[RSP_MASTER_ID_LSB  +: MASTER_ID_WIDTH];
    assign lsu_response_rob_index_1       = merged_packet_1[RSP_ROB_IDX_LSB  +: ROB_IDX_WIDTH];
    assign lsu_response_data_1      = merged_packet_1[RSP_DATA_LSB +: WRITE_DATA_WIDTH];
    assign lsu_response_valid_2 = merged_valid_2;
    assign lsu_response_is_write_ack_2 = merged_packet_2[RSP_IS_WRITE_BIT];
    assign lsu_response_size_2  = merged_packet_2[RSP_SIZE_LSB +: ACCESS_SIZE_WIDTH];
    assign lsu_response_master_id_2 = merged_packet_2[RSP_MASTER_ID_LSB  +: MASTER_ID_WIDTH];
    assign lsu_response_rob_index_2       = merged_packet_2[RSP_ROB_IDX_LSB  +: ROB_IDX_WIDTH];
    assign lsu_response_data_2      = merged_packet_2[RSP_DATA_LSB +: WRITE_DATA_WIDTH];
    generate
        if (HAS_VPU != 0) begin : g_vpu_out
            wire              merged_valid_3;
            wire [VPU_ANSWER_WIDTH-1:0] merged_packet_3;
            l1d_resp_merge #(`L1D_PARAMS_PASS, .EXTRA_WIDTH(LINE_WIDTH)) u_rsp_merge_3 (
                .clk (clk), .rst (rst),
                .bank_response_valid (rsp_for_port_3), .bank_response_packet (vpu_bank_rsp_packet),
                .bank_response_fifo_free (rsp_free_by_bank_3),
                .bank_response_fifo_free_next (rsp_free_next_by_bank_3),
                .merged_response_valid (merged_valid_3), .merged_response_packet (merged_packet_3),
                .lsu_read_enable (lsu_response_read_enable_3)
            );
            assign lsu_response_valid_3 = merged_valid_3;
            assign lsu_response_is_write_ack_3 = merged_packet_3[RSP_IS_WRITE_BIT];
            assign lsu_response_master_id_3 = merged_packet_3[RSP_MASTER_ID_LSB +: MASTER_ID_WIDTH];
            assign lsu_response_rob_index_3       = merged_packet_3[RSP_ROB_IDX_LSB +: ROB_IDX_WIDTH];
            assign lsu_response_data_3      = merged_packet_3[RSP_WIDTH +: LINE_WIDTH];
        end else begin : g_no_vpu
            assign rsp_free_by_bank_3                = {BANKS{RSP_FIFO_ALL_FREE}};
            assign rsp_free_next_by_bank_3           = {BANKS{RSP_FIFO_ALL_FREE}};
            assign lsu_response_valid_3 = 1'b0;
            assign lsu_response_is_write_ack_3 = 1'b0;
            assign lsu_response_master_id_3 = {MASTER_ID_WIDTH{1'b0}};
            assign lsu_response_rob_index_3       = {ROB_IDX_WIDTH{1'b0}};
            assign lsu_response_data_3      = {LINE_WIDTH{1'b0}};
        end
    endgenerate
    integer reservation_bank_idx;
    always @(posedge clk) begin
        if (rst) other_bank_reservation_event_q <= {BANKS{1'b0}};
        else
            for (reservation_bank_idx = 0; reservation_bank_idx < BANKS; reservation_bank_idx = reservation_bank_idx + 1)
                other_bank_reservation_event_q[reservation_bank_idx] <= |(bank_reservation_event & ~({{(BANKS-1){1'b0}}, 1'b1} << reservation_bank_idx));
    end
    genvar l2_bank_idx;
    generate
        for (l2_bank_idx = 0; l2_bank_idx < BANKS; l2_bank_idx = l2_bank_idx + 1) begin : g_l2_port
            l1d_l2_port #(`L1D_PARAMS_PASS, .L2_ADDR_WIDTH(L2_ADDR_WIDTH), .L2_PACKET_ADDR_WIDTH(L2_PACKET_ADDR_WIDTH),
                          .L2_MASTER_ID_WIDTH(L2_MASTER_ID_WIDTH), .L2_ID_WIDTH(L2_ID_WIDTH),
                          .L2_MASTER_ID(L2_MASTER_ID), .BANK_ID(l2_bank_idx)) u_l2_port (
                .clk                           (clk),
                .rst                           (rst),
                .bank_read_req_valid           (bank_read_req_valid[l2_bank_idx]),
                .bank_read_req_ready           (bank_read_req_ready[l2_bank_idx]),
                .bank_read_req_addr            (bank_read_req_addr[l2_bank_idx*AXI_ADDR_WIDTH +: AXI_ADDR_WIDTH]),
                .bank_read_req_burst_len       (bank_read_req_burst_len[l2_bank_idx*8 +: 8]),
                .bank_read_req_size            (bank_read_req_size[l2_bank_idx*3 +: 3]),
                .bank_read_req_sub_id          (bank_read_req_sub_id[l2_bank_idx*AXI_SUB_ID_WIDTH +: AXI_SUB_ID_WIDTH]),
                .bank_read_req_non_cacheable   (bank_read_req_non_cacheable[l2_bank_idx]),
                .bank_read_req_unique          (bank_read_req_unique[l2_bank_idx]),
                .bank_read_data_valid          (bank_read_data_valid[l2_bank_idx]),
                .bank_read_data_sub_id         (bank_read_data_sub_id[l2_bank_idx*AXI_SUB_ID_WIDTH +: AXI_SUB_ID_WIDTH]),
                .bank_read_data_non_cacheable  (bank_read_data_non_cacheable[l2_bank_idx]),
                .bank_read_line_data           (bank_read_line_data[l2_bank_idx*LINE_WIDTH +: LINE_WIDTH]),
                .bank_read_nc_data             (bank_read_nc_data[l2_bank_idx*AXI_DATA_WIDTH +: AXI_DATA_WIDTH]),
                .bank_read_data_error          (bank_read_data_error[l2_bank_idx]),
                .bank_read_data_shared         (bank_read_data_shared[l2_bank_idx]),
                .bank_read_data_dirty          (bank_read_data_dirty[l2_bank_idx]),
                .bank_write_req_valid          (bank_write_req_valid[l2_bank_idx]),
                .bank_write_req_ready          (bank_write_req_ready[l2_bank_idx]),
                .bank_write_req_addr           (bank_write_req_addr[l2_bank_idx*AXI_ADDR_WIDTH +: AXI_ADDR_WIDTH]),
                .bank_write_req_burst_len      (bank_write_req_burst_len[l2_bank_idx*8 +: 8]),
                .bank_write_req_size           (bank_write_req_size[l2_bank_idx*3 +: 3]),
                .bank_write_req_sub_id         (bank_write_req_sub_id[l2_bank_idx*AXI_SUB_ID_WIDTH +: AXI_SUB_ID_WIDTH]),
                .bank_write_req_non_cacheable  (bank_write_req_non_cacheable[l2_bank_idx]),
                .bank_write_req_data           (bank_write_req_data[l2_bank_idx*LINE_WIDTH +: LINE_WIDTH]),
                .bank_write_req_strobe         (bank_write_req_strobe[l2_bank_idx*AXI_STROBE_WIDTH +: AXI_STROBE_WIDTH]),
                .bank_write_rsp_valid          (bank_write_rsp_valid[l2_bank_idx]),
                .bank_write_rsp_sub_id         (bank_write_rsp_sub_id[l2_bank_idx*AXI_SUB_ID_WIDTH +: AXI_SUB_ID_WIDTH]),
                .bank_write_rsp_non_cacheable  (bank_write_rsp_non_cacheable[l2_bank_idx]),
                .bank_write_rsp_error          (bank_write_rsp_error[l2_bank_idx]),
                .bank_refill_handover_busy     (bank_refill_handover_busy[l2_bank_idx]),
                .l2_error_pulse                (l2_error_pulse[l2_bank_idx]),
                .l1_dcache_req_valid           (l2_req_valid_bus[l2_bank_idx]),
                .s0_dcache_req_ready           (l2_req_ready_bus[l2_bank_idx]),
                .l1_dcache_req                 (l2_req_packet_bus[l2_bank_idx*L2_REQ_PACKET_WIDTH +: L2_REQ_PACKET_WIDTH]),
                .l1_dcache_req_nc              (l2_req_nc_bus[l2_bank_idx]),
                .l1_dcache_req_mask            (l2_req_mask_bus[l2_bank_idx*LINE_BYTES +: LINE_BYTES]),
                .l1d_rsp_valid                 (l2_rsp_valid_bus[l2_bank_idx]),
                .l1d_rsp_ready                 (l2_rsp_ready_bus[l2_bank_idx]),
                .l1d_rsp_data                  (l2_rsp_packet_bus[l2_bank_idx*L2_RSP_PACKET_WIDTH +: L2_RSP_PACKET_WIDTH]),
                .l1d_rsp_err                   (l2_rsp_err_bus[l2_bank_idx])
            );
        end
    endgenerate
    always @(posedge clk) begin
        if (rst)         l2_error_sticky <= 1'b0;
        else if (|l2_error_pulse) l2_error_sticky <= 1'b1;
    end
    assign amo_lock_timeout_sticky = 1'b0;
    reg          maintenance_busy_q;
    reg [BANKS-1:0] maintenance_banks_done_q;
    wire [BANKS-1:0] maintenance_banks_done_now = maintenance_banks_done_q | bank_maintenance_done;
    always @(posedge clk) begin
        if (rst) begin
            maintenance_busy_q        <= 1'b0;
            maintenance_start_q       <= 1'b0;
            maintenance_operation_q          <= MAINTENANCE_CLEAN;
            maintenance_banks_done_q         <= {BANKS{1'b0}};
            flush_complete <= 1'b0;
            clean_complete <= 1'b0;
        end else begin
            maintenance_start_q       <= 1'b0;
            flush_complete <= 1'b0;
            clean_complete <= 1'b0;
            if (!maintenance_busy_q) begin
                if (flush_request || clean_request) begin
                    maintenance_busy_q  <= 1'b1;
                    maintenance_start_q <= 1'b1;
                    maintenance_operation_q    <= flush_request ? MAINTENANCE_FLUSH : MAINTENANCE_CLEAN;
                    maintenance_banks_done_q   <= {BANKS{1'b0}};
                end
            end else if (&maintenance_banks_done_now) begin
                maintenance_busy_q        <= 1'b0;
                maintenance_banks_done_q         <= {BANKS{1'b0}};
                flush_complete <= (maintenance_operation_q == MAINTENANCE_FLUSH);
                clean_complete <= (maintenance_operation_q == MAINTENANCE_CLEAN);
            end else begin
                maintenance_banks_done_q <= maintenance_banks_done_now;
            end
        end
    end
endmodule
`default_nettype wire
