`default_nettype none
`include "l1d_defines.vh"
module l1d_top #(
    parameter HAS_VPU          = `L1D_HAS_VPU
) (
    input  wire                         clk,
    input  wire                         rst,
    input  wire                         flush_request,
    input  wire                         clean_request,
    output reg                          flush_complete,
    output reg                          clean_complete,
    input  wire                         cpu_request_valid_0,
    input  wire                         cpu_request_cacheable_0,
    input  wire [1:0]     cpu_request_size_0,
    input  wire [1:0]    cpu_request_master_id_0,
    input  wire [2:0]          cpu_request_rob_index_0,
    input  wire [63:0]            cpu_request_addr_0,
    input  wire                         cpu_request_is_lr_0,
    output wire                         cpu_request_stop_0,
    input  wire                         cpu_request_valid_1,
    input  wire                         cpu_request_cacheable_1,
    input  wire [1:0]     cpu_request_size_1,
    input  wire [1:0]    cpu_request_master_id_1,
    input  wire [2:0]          cpu_request_rob_index_1,
    input  wire [63:0]            cpu_request_addr_1,
    input  wire                         cpu_request_is_lr_1,
    output wire                         cpu_request_stop_1,
    input  wire                         cpu_request_valid_2,
    input  wire                         cpu_request_cacheable_2,
    input  wire [1:0]     cpu_request_size_2,
    input  wire [1:0]    cpu_request_master_id_2,
    input  wire [2:0]          cpu_request_rob_index_2,
    input  wire [63:0]            cpu_request_addr_2,
    input  wire [63:0]  cpu_request_store_data_2,
    input  wire                         cpu_request_is_sc_2,
    input  wire                         cpu_request_is_amo_2,
    input  wire [3:0]                   cpu_request_amo_operation_2,
    output wire                         cpu_request_stop_2,
    input  wire                         cpu_request_valid_3,
    input  wire                         cpu_request_is_write_3,
    input  wire                         cpu_request_cacheable_3,
    input  wire [1:0]    cpu_request_master_id_3,
    input  wire [2:0]          cpu_request_rob_index_3,
    input  wire [63:0]            cpu_request_addr_3,
    input  wire [511:0]      cpu_request_line_data_3,
    output wire                         cpu_request_stop_3,
    input  wire [63:0]              cpu_request_pc_0,
    input  wire [63:0]              cpu_request_pc_1,
    input  wire [63:0]              cpu_request_pc_2,
    input  wire                         pf_enable,
    input  wire                         lsu_response_read_enable_0,
    output wire                         lsu_response_valid_0,
    output wire [1:0]     lsu_response_size_0,
    output wire [1:0]    lsu_response_master_id_0,
    output wire [2:0]          lsu_response_rob_index_0,
    output wire [63:0]  lsu_response_data_0,
    input  wire                         lsu_response_read_enable_1,
    output wire                         lsu_response_valid_1,
    output wire [1:0]     lsu_response_size_1,
    output wire [1:0]    lsu_response_master_id_1,
    output wire [2:0]          lsu_response_rob_index_1,
    output wire [63:0]  lsu_response_data_1,
    input  wire                         lsu_response_read_enable_2,
    output wire                         lsu_response_valid_2,
    output wire                         lsu_response_is_write_ack_2,
    output wire [1:0]     lsu_response_size_2,
    output wire [1:0]    lsu_response_master_id_2,
    output wire [2:0]          lsu_response_rob_index_2,
    output wire [63:0]  lsu_response_data_2,
    input  wire                         lsu_response_read_enable_3,
    output wire                         lsu_response_valid_3,
    output wire                         lsu_response_is_write_ack_3,
    output wire [1:0]    lsu_response_master_id_3,
    output wire [2:0]          lsu_response_rob_index_3,
    output wire [511:0]      lsu_response_data_3,
    output reg                          l2_error_sticky,
    output wire                         amo_lock_timeout_sticky,
    output reg                          ecc_correctable_pulse,
    output reg                          ecc_uncorrectable_sticky,
    output wire                             l1_dcache_req_valid_b0,
    output wire [587:0]   l1_dcache_req_b0,
    output wire                             l1_dcache_req_nc_b0,
    output wire [63:0]            l1_dcache_req_mask_b0,
    input  wire                             s0_dcache_req_ready_b0,
    input  wire                             l1d_rsp_valid_b0,
    input  wire [521:0]   l1d_rsp_data_b0,
    input  wire                             l1d_rsp_err_b0,
    output wire                             l1d_rsp_ready_b0,
    input  wire                             l1d_snp_valid_b0,
    input  wire [64:0]   l1d_snp_data_b0,
    output wire                             l1d_snp_ready_b0,
    output wire                             l1d_ans_valid_b0,
    output wire [515:0]   l1d_ans_data_b0,
    input  wire                             l1d_ans_ready_b0,
    output wire                             l1_dcache_req_valid_b1,
    output wire [587:0]   l1_dcache_req_b1,
    output wire                             l1_dcache_req_nc_b1,
    output wire [63:0]            l1_dcache_req_mask_b1,
    input  wire                             s0_dcache_req_ready_b1,
    input  wire                             l1d_rsp_valid_b1,
    input  wire [521:0]   l1d_rsp_data_b1,
    input  wire                             l1d_rsp_err_b1,
    output wire                             l1d_rsp_ready_b1,
    input  wire                             l1d_snp_valid_b1,
    input  wire [64:0]   l1d_snp_data_b1,
    output wire                             l1d_snp_ready_b1,
    output wire                             l1d_ans_valid_b1,
    output wire [515:0]   l1d_ans_data_b1,
    input  wire                             l1d_ans_ready_b1,
    output wire                             l1_dcache_req_valid_b2,
    output wire [587:0]   l1_dcache_req_b2,
    output wire                             l1_dcache_req_nc_b2,
    output wire [63:0]            l1_dcache_req_mask_b2,
    input  wire                             s0_dcache_req_ready_b2,
    input  wire                             l1d_rsp_valid_b2,
    input  wire [521:0]   l1d_rsp_data_b2,
    input  wire                             l1d_rsp_err_b2,
    output wire                             l1d_rsp_ready_b2,
    input  wire                             l1d_snp_valid_b2,
    input  wire [64:0]   l1d_snp_data_b2,
    output wire                             l1d_snp_ready_b2,
    output wire                             l1d_ans_valid_b2,
    output wire [515:0]   l1d_ans_data_b2,
    input  wire                             l1d_ans_ready_b2,
    output wire                             l1_dcache_req_valid_b3,
    output wire [587:0]   l1_dcache_req_b3,
    output wire                             l1_dcache_req_nc_b3,
    output wire [63:0]            l1_dcache_req_mask_b3,
    input  wire                             s0_dcache_req_ready_b3,
    input  wire                             l1d_rsp_valid_b3,
    input  wire [521:0]   l1d_rsp_data_b3,
    input  wire                             l1d_rsp_err_b3,
    output wire                             l1d_rsp_ready_b3,
    input  wire                             l1d_snp_valid_b3,
    input  wire [64:0]   l1d_snp_data_b3,
    output wire                             l1d_snp_ready_b3,
    output wire                             l1d_ans_valid_b3,
    output wire [515:0]   l1d_ans_data_b3,
    input  wire                             l1d_ans_ready_b3
);
    `include "l1d_encodings.vh"
    wire [3:0]                     l2_req_valid_bus;
    wire [2351:0] l2_req_packet_bus;
    wire [3:0]                     l2_req_nc_bus;
    wire [255:0]          l2_req_mask_bus;
    wire [3:0]                     l2_req_ready_bus;
    wire [3:0]                     l2_rsp_valid_bus;
    wire [2087:0] l2_rsp_packet_bus;
    wire [3:0]                     l2_rsp_err_bus;
    wire [3:0]                     l2_rsp_ready_bus;
    wire [3:0]                     l2_snp_valid_bus;
    wire [259:0] l2_snp_packet_bus;
    wire [3:0]                     l2_snp_ready_bus;
    wire [3:0]                     l2_ans_valid_bus;
    wire [2063:0] l2_ans_packet_bus;
    wire [3:0]                     l2_ans_ready_bus;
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
    wire              is_lr_0         = (1 != 0) && cpu_request_is_lr_0;
    wire              is_lr_1         = (1 != 0) && cpu_request_is_lr_1;
    wire              is_atomic_2     = (1 != 0) && (cpu_request_is_sc_2 || cpu_request_is_amo_2);
    wire              is_amo_2        = is_atomic_2 && cpu_request_is_amo_2;
    wire [3:0] amo_operation_2    = is_amo_2 ? cpu_request_amo_operation_2[3:0] : {4{1'b0}};
    wire              req_valid_0  = cpu_request_valid_0;
    wire              req_valid_1  = cpu_request_valid_1;
    wire              req_valid_2  = cpu_request_valid_2;
    wire              req_valid_3  = (HAS_VPU != 0) && cpu_request_valid_3;
    wire [147:0]  req_packet_0 = {no_pf_bits, 1'b0, 2'd0, {4{1'b0}}, 1'b0, is_lr_0, 1'b0, cpu_request_cacheable_0,
                                      cpu_request_size_0, cpu_request_master_id_0, cpu_request_rob_index_0, cpu_request_addr_0,
                                      {64{1'b0}}};
    wire [147:0]  req_packet_1 = {no_pf_bits, 1'b0, 2'd1, {4{1'b0}}, 1'b0, is_lr_1, 1'b0, cpu_request_cacheable_1,
                                      cpu_request_size_1, cpu_request_master_id_1, cpu_request_rob_index_1, cpu_request_addr_1,
                                      {64{1'b0}}};
    wire [147:0]  req_packet_2 = {no_pf_bits, 1'b0, 2'd2, amo_operation_2, is_amo_2, is_atomic_2, 1'b1, cpu_request_cacheable_2,
                                      cpu_request_size_2, cpu_request_master_id_2, cpu_request_rob_index_2, cpu_request_addr_2,
                                      cpu_request_store_data_2};
    wire [147:0]  req_packet_3 = {no_pf_bits, 1'b1, 2'd3, {4{1'b0}}, 1'b0, 1'b0, cpu_request_is_write_3, 1'b1,
                                      {2{1'b1}}, cpu_request_master_id_3, cpu_request_rob_index_3, cpu_request_addr_3,
                                      {64{1'b0}}};
    wire [3:0]           bank_arrival_request_0;
    wire [3:0]           bank_arrival_request_1;
    wire [3:0]           bank_arrival_request_2;
    wire [3:0]           bank_arrival_request_3;
    wire [3:0]           bank_drain_request;
    wire [591:0]     bank_drain_packet;
    wire [255:0]      bank_drain_pc;
    wire [2047:0]    bank_arrival_line_data;
    wire [3:0]           bank_arrival_allocated_0;
    wire [3:0]           bank_arrival_allocated_1;
    wire [3:0]           bank_arrival_allocated_2;
    wire [3:0]           bank_arrival_allocated_3;
    wire [3:0]           bank_drain_allocated;
    wire [15:0] bank_tracker_free_count;
    wire [3:0]           bank_vector_slot_available;
    wire                    port_stop_3;
    wire [63:0]         vpu_pc_zero;
    assign vpu_pc_zero = {64{1'b0}};
    l1d_port_front #(.HAS_LINE_PORT(HAS_VPU)) u_port_front (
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
    wire [3:0]               bank_rsp_valid;
    wire [295:0]        bank_rsp_packet;
    wire [2047:0]        bank_rsp_line_data;
    wire [11:0]        rsp_free_by_bank_0;
    wire [11:0]        rsp_free_by_bank_1;
    wire [11:0]        rsp_free_by_bank_2;
    wire [11:0]        rsp_free_by_bank_3;
    wire [11:0]        rsp_free_next_by_bank_0;
    wire [11:0]        rsp_free_next_by_bank_1;
    wire [11:0]        rsp_free_next_by_bank_2;
    wire [11:0]        rsp_free_next_by_bank_3;
    wire [3:0]               bank_reservation_event;
    reg  [3:0]               other_bank_reservation_event_q;
    wire [3:0]               pf_hint_valid;
    wire [231:0]   pf_hint_line_addr;
    wire [3:0]               pf_hint_unique;
    wire [3:0]               pf_hint_ready;
    wire [3:0]               bank_train_valid;
    wire [7:0]        bank_train_port;
    wire [255:0]          bank_train_pc;
    wire [255:0]        bank_train_addr;
    wire [55:0] bank_train_triple_offset;
    wire [3:0]               bank_train_is_store;
    wire [3:0]               bank_train_miss;
    wire [3:0]               bank_train_pf_hit;
    wire [3:0]               bank_train_no_train;
    wire [3:0]               bank_evict_valid;
    wire [231:0]   bank_evict_line_addr;
    wire [3:0]               bank_pf_feedback_valid;
    wire [231:0]   bank_pf_feedback_line_addr;
    wire [7:0]             bank_pf_feedback_result;
    wire [3:0]               bank_ecc_correctable;
    wire [3:0]               bank_ecc_uncorrectable;
    wire [2:0]            front_train_valid;
    wire [191:0]   front_train_pc;
    wire [191:0] front_train_addr;
    wire [2:0]            front_train_store;
    assign front_train_valid[0] = cpu_request_valid_0 && cpu_request_cacheable_0 && !is_lr_0
                                  && (cpu_request_master_id_0 == MASTER_ID_LSU);
    assign front_train_valid[1] = cpu_request_valid_1 && cpu_request_cacheable_1 && !is_lr_1
                                  && (cpu_request_master_id_1 == MASTER_ID_LSU);
    assign front_train_valid[2] = cpu_request_valid_2 && cpu_request_cacheable_2 && !is_atomic_2
                                  && (cpu_request_master_id_2 == MASTER_ID_LSU);
    assign front_train_pc    = {cpu_request_pc_2, cpu_request_pc_1, cpu_request_pc_0};
    assign front_train_addr  = {cpu_request_addr_2, cpu_request_addr_1, cpu_request_addr_0};
    assign front_train_store = 3'b100;
    wire [3:0]               bank_read_req_valid, bank_read_req_ready, bank_read_req_non_cacheable, bank_read_req_unique;
    wire [255:0]    bank_read_req_addr;
    wire [31:0]             bank_read_req_burst_len;
    wire [11:0]             bank_read_req_size;
    wire [11:0]   bank_read_req_sub_id;
    wire [3:0]               bank_read_data_valid;
    wire [11:0] bank_read_data_sub_id;
    wire [3:0]               bank_read_data_non_cacheable;
    wire [3:0]               bank_read_data_last;
    wire [3:0]               bank_read_data_error;
    wire [3:0]               bank_read_data_shared;
    wire [3:0]               bank_read_data_dirty;
    wire [511:0] bank_read_data;
    wire [3:0]               bank_write_req_valid, bank_write_req_ready, bank_write_req_non_cacheable;
    wire [255:0]    bank_write_req_addr;
    wire [31:0]             bank_write_req_burst_len;
    wire [11:0]             bank_write_req_size;
    wire [11:0]   bank_write_req_sub_id;
    wire [2047:0]        bank_write_req_data;
    wire [63:0]    bank_write_req_strobe;
    wire [3:0]               bank_write_rsp_valid;
    wire [11:0] bank_write_rsp_sub_id;
    wire [3:0]               bank_write_rsp_non_cacheable;
    wire [3:0]               bank_write_rsp_error;
    reg                         maintenance_start_q;
    reg                         maintenance_operation_q;
    wire [3:0]               bank_maintenance_done;
    wire [3:0]               bank_amo_lock_timeout;
    wire [3:0]               l2_error_pulse;
    wire [3:0]               bank_refill_handover_busy;
    wire [3:0]               bank_snoop_valid, bank_snoop_ready;
    wire [231:0] bank_snoop_line_addr;
    wire [3:0]               bank_snoop_invalidate;
    wire [3:0]               bank_snoop_response_valid;
    wire [2287:0]        bank_snoop_response_packet;
    wire [7:0]    bank_snoop_response_fifo_free;
    genvar bank_idx;
    generate
        for (bank_idx = 0; bank_idx < 4; bank_idx = bank_idx + 1) begin : g_bank
            l1d_bank #(.BANK_ID(bank_idx)) u_bank (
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
                .drain_packet                 (bank_drain_packet[bank_idx*148 +: 148]),
                .drain_pc                     (bank_drain_pc[bank_idx*64 +: 64]),
                .arrival_allocated_0          (bank_arrival_allocated_0[bank_idx]),
                .arrival_allocated_1          (bank_arrival_allocated_1[bank_idx]),
                .arrival_allocated_2          (bank_arrival_allocated_2[bank_idx]),
                .arrival_allocated_3          (bank_arrival_allocated_3[bank_idx]),
                .drain_allocated              (bank_drain_allocated[bank_idx]),
                .tracker_free_cnt         (bank_tracker_free_count[bank_idx*4 +: 4]),
                .vector_slot_available           (bank_vector_slot_available[bank_idx]),
                .lsu_request_line_data        (bank_arrival_line_data[bank_idx*512 +: 512]),
                .lsu_response_valid           (bank_rsp_valid[bank_idx]),
                .lsu_response_packet          (bank_rsp_packet[bank_idx*74 +: 74]),
                .lsu_response_line_data       (bank_rsp_line_data[bank_idx*512 +: 512]),
                .lsu_response_fifo_free_0     (rsp_free_by_bank_0[bank_idx*3 +: 3]),
                .lsu_response_fifo_free_1     (rsp_free_by_bank_1[bank_idx*3 +: 3]),
                .lsu_response_fifo_free_2     (rsp_free_by_bank_2[bank_idx*3 +: 3]),
                .lsu_response_fifo_free_3     (rsp_free_by_bank_3[bank_idx*3 +: 3]),
                .lsu_response_fifo_free_next_0 (rsp_free_next_by_bank_0[bank_idx*3 +: 3]),
                .lsu_response_fifo_free_next_1 (rsp_free_next_by_bank_1[bank_idx*3 +: 3]),
                .lsu_response_fifo_free_next_2 (rsp_free_next_by_bank_2[bank_idx*3 +: 3]),
                .lsu_response_fifo_free_next_3 (rsp_free_next_by_bank_3[bank_idx*3 +: 3]),
                .snoop_request_valid          (bank_snoop_valid[bank_idx]),
                .snoop_request_line_addr      (bank_snoop_line_addr[bank_idx*58 +: 58]),
                .snoop_request_invalidate     (bank_snoop_invalidate[bank_idx]),
                .snoop_request_ready          (bank_snoop_ready[bank_idx]),
                .snoop_response_valid         (bank_snoop_response_valid[bank_idx]),
                .snoop_response_packet        (bank_snoop_response_packet[bank_idx*572 +: 572]),
                .snoop_response_fifo_free     (bank_snoop_response_fifo_free[bank_idx*2 +: 2]),
                .prefetch_request_valid       (pf_hint_valid[bank_idx]),
                .prefetch_request_line_addr   (pf_hint_line_addr[bank_idx*58 +: 58]),
                .prefetch_request_unique      (pf_hint_unique[bank_idx]),
                .prefetch_request_ready       (pf_hint_ready[bank_idx]),
                .axi_read_req_valid           (bank_read_req_valid[bank_idx]),
                .axi_read_req_ready           (bank_read_req_ready[bank_idx]),
                .axi_read_req_addr            (bank_read_req_addr[bank_idx*64 +: 64]),
                .axi_read_req_burst_len       (bank_read_req_burst_len[bank_idx*8 +: 8]),
                .axi_read_req_size            (bank_read_req_size[bank_idx*3 +: 3]),
                .axi_read_req_sub_id          (bank_read_req_sub_id[bank_idx*3 +: 3]),
                .axi_read_req_non_cacheable   (bank_read_req_non_cacheable[bank_idx]),
                .axi_read_req_unique          (bank_read_req_unique[bank_idx]),
                .axi_read_data_valid          (bank_read_data_valid[bank_idx]),
                .axi_read_data_sub_id         (bank_read_data_sub_id[bank_idx*3 +: 3]),
                .axi_read_data_non_cacheable  (bank_read_data_non_cacheable[bank_idx]),
                .axi_read_data                (bank_read_data[bank_idx*128 +: 128]),
                .axi_read_data_last           (bank_read_data_last[bank_idx]),
                .axi_read_data_error          (bank_read_data_error[bank_idx]),
                .axi_read_data_shared         (bank_read_data_shared[bank_idx]),
                .axi_read_data_dirty          (bank_read_data_dirty[bank_idx]),
                .axi_write_req_valid          (bank_write_req_valid[bank_idx]),
                .axi_write_req_ready          (bank_write_req_ready[bank_idx]),
                .axi_write_req_addr           (bank_write_req_addr[bank_idx*64 +: 64]),
                .axi_write_req_burst_len      (bank_write_req_burst_len[bank_idx*8 +: 8]),
                .axi_write_req_size           (bank_write_req_size[bank_idx*3 +: 3]),
                .axi_write_req_sub_id         (bank_write_req_sub_id[bank_idx*3 +: 3]),
                .axi_write_req_non_cacheable  (bank_write_req_non_cacheable[bank_idx]),
                .axi_write_req_data           (bank_write_req_data[bank_idx*512 +: 512]),
                .axi_write_req_strobe         (bank_write_req_strobe[bank_idx*16 +: 16]),
                .axi_write_rsp_valid         (bank_write_rsp_valid[bank_idx]),
                .axi_write_rsp_sub_id        (bank_write_rsp_sub_id[bank_idx*3 +: 3]),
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
                .train_port                   (bank_train_port[bank_idx*2 +: 2]),
                .train_pc                     (bank_train_pc[bank_idx*64 +: 64]),
                .train_addr                   (bank_train_addr[bank_idx*64 +: 64]),
                .train_triple_offset          (bank_train_triple_offset[bank_idx*14 +: 14]),
                .train_is_store               (bank_train_is_store[bank_idx]),
                .train_miss                   (bank_train_miss[bank_idx]),
                .train_pf_hit                 (bank_train_pf_hit[bank_idx]),
                .train_no_train               (bank_train_no_train[bank_idx]),
                .evict_valid                  (bank_evict_valid[bank_idx]),
                .evict_line_addr              (bank_evict_line_addr[bank_idx*58 +: 58]),
                .pf_feedback_valid                  (bank_pf_feedback_valid[bank_idx]),
                .pf_feedback_line_addr              (bank_pf_feedback_line_addr[bank_idx*58 +: 58]),
                .pf_feedback_result                 (bank_pf_feedback_result[bank_idx*2 +: 2]),
                .ecc_correctable              (bank_ecc_correctable[bank_idx]),
                .ecc_uncorrectable            (bank_ecc_uncorrectable[bank_idx])
            );
        end
    endgenerate
    generate
        if (1 != 0) begin : g_prefetch
            l1d_prefetch_unit  u_prefetch_unit (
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
            assign pf_hint_valid  = {4{1'b0}};
            assign pf_hint_line_addr   = {232{1'b0}};
            assign pf_hint_unique = {4{1'b0}};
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
    genvar snoop_bank_idx;
    generate
        for (snoop_bank_idx = 0; snoop_bank_idx < 4; snoop_bank_idx = snoop_bank_idx + 1) begin : g_snoop_control
            wire [64:0] snoop_packet;
            wire [59:0]   snoop_packet_addr;
            wire [1:0] snoop_packet_action;
            wire [63:0]          snoop_request_addr;
            wire [2:0]     snoop_request_sid;
            wire                           snoop_request_invalidate;
            wire [2:0]     snoop_response_sid;
            wire                           snoop_response_dirty;
            wire [511:0]          snoop_response_data;
            assign snoop_packet             = l2_snp_packet_bus[snoop_bank_idx*65 +: 65];
            assign snoop_packet_addr        = snoop_packet[5 +: 60];
            assign snoop_packet_action      = snoop_packet[0 +: 2];
            assign snoop_request_sid        = snoop_packet[2 +: 3];
            assign snoop_request_addr       = {{4{1'b0}}, snoop_packet_addr};
            assign snoop_request_invalidate = (snoop_packet_action == 2'b00);
            assign l2_ans_packet_bus[snoop_bank_idx*516 +: 516] =
                {snoop_response_data,
                 snoop_response_dirty,
                 snoop_response_sid};
            l1d_snoop_ctrl #(.BANK_ID(snoop_bank_idx)) u_snoop_control (
                .clk                           (clk),
                .rst                           (rst),
                .snoop_request_valid           (l2_snp_valid_bus[snoop_bank_idx]),
                .snoop_request_ready           (l2_snp_ready_bus[snoop_bank_idx]),
                .snoop_request_sid             (snoop_request_sid),
                .snoop_request_addr            (snoop_request_addr),
                .snoop_request_invalidate      (snoop_request_invalidate),
                .bank_snoop_valid              (bank_snoop_valid[snoop_bank_idx]),
                .bank_snoop_line_addr          (bank_snoop_line_addr[snoop_bank_idx*58 +: 58]),
                .bank_snoop_invalidate         (bank_snoop_invalidate[snoop_bank_idx]),
                .bank_snoop_ready              (bank_snoop_ready[snoop_bank_idx]),
                .bank_snoop_response_valid     (bank_snoop_response_valid[snoop_bank_idx]),
                .bank_snoop_response_packet    (bank_snoop_response_packet[snoop_bank_idx*572 +: 572]),
                .bank_snoop_response_fifo_free (bank_snoop_response_fifo_free[snoop_bank_idx*2 +: 2]),
                .snoop_response_valid          (l2_ans_valid_bus[snoop_bank_idx]),
                .snoop_response_ready          (l2_ans_ready_bus[snoop_bank_idx]),
                .snoop_response_sid            (snoop_response_sid),
                .snoop_response_dirty          (snoop_response_dirty),
                .snoop_response_data           (snoop_response_data)
            );
        end
    endgenerate
    wire [3:0]        rsp_for_port_0;
    wire [3:0]        rsp_for_port_1;
    wire [3:0]        rsp_for_port_2;
    wire [3:0]        rsp_for_port_3;
    wire [2343:0] vpu_bank_rsp_packet;
    genvar route_bank_idx;
    generate
        for (route_bank_idx = 0; route_bank_idx < 4; route_bank_idx = route_bank_idx + 1) begin : g_rsp_route
            wire [1:0] answer_port = bank_rsp_packet[route_bank_idx*74 + 72 +: 2];
            assign rsp_for_port_0[route_bank_idx] = bank_rsp_valid[route_bank_idx] && (answer_port == 2'd0);
            assign rsp_for_port_1[route_bank_idx] = bank_rsp_valid[route_bank_idx] && (answer_port == 2'd1);
            assign rsp_for_port_2[route_bank_idx] = bank_rsp_valid[route_bank_idx] && (answer_port == 2'd2);
            assign rsp_for_port_3[route_bank_idx] = bank_rsp_valid[route_bank_idx] && (answer_port == 2'd3);
            assign vpu_bank_rsp_packet[route_bank_idx*586 +: 586] =
                {bank_rsp_line_data[route_bank_idx*512 +: 512], (bank_rsp_packet[route_bank_idx*74 +: 74] & ~{{10{1'b0}}, {64{1'b1}}})};
        end
    endgenerate
    wire              merged_valid_0, merged_valid_1, merged_valid_2;
    wire [73:0] merged_packet_0;
    wire [73:0] merged_packet_1;
    wire [73:0] merged_packet_2;
    l1d_resp_merge  u_rsp_merge_0 (
        .clk (clk), .rst (rst),
        .bank_response_valid (rsp_for_port_0), .bank_response_packet (bank_rsp_packet), .bank_response_fifo_free (rsp_free_by_bank_0),
        .bank_response_fifo_free_next (rsp_free_next_by_bank_0),
        .merged_response_valid (merged_valid_0), .merged_response_packet (merged_packet_0), .lsu_read_enable (lsu_response_read_enable_0)
    );
    l1d_resp_merge  u_rsp_merge_1 (
        .clk (clk), .rst (rst),
        .bank_response_valid (rsp_for_port_1), .bank_response_packet (bank_rsp_packet), .bank_response_fifo_free (rsp_free_by_bank_1),
        .bank_response_fifo_free_next (rsp_free_next_by_bank_1),
        .merged_response_valid (merged_valid_1), .merged_response_packet (merged_packet_1), .lsu_read_enable (lsu_response_read_enable_1)
    );
    l1d_resp_merge  u_rsp_merge_2 (
        .clk (clk), .rst (rst),
        .bank_response_valid (rsp_for_port_2), .bank_response_packet (bank_rsp_packet), .bank_response_fifo_free (rsp_free_by_bank_2),
        .bank_response_fifo_free_next (rsp_free_next_by_bank_2),
        .merged_response_valid (merged_valid_2), .merged_response_packet (merged_packet_2), .lsu_read_enable (lsu_response_read_enable_2)
    );
    assign lsu_response_valid_0 = merged_valid_0;
    assign lsu_response_size_0  = merged_packet_0[69 +: 2];
    assign lsu_response_master_id_0 = merged_packet_0[67  +: 2];
    assign lsu_response_rob_index_0       = merged_packet_0[64  +: 3];
    assign lsu_response_data_0      = merged_packet_0[0 +: 64];
    assign lsu_response_valid_1 = merged_valid_1;
    assign lsu_response_size_1  = merged_packet_1[69 +: 2];
    assign lsu_response_master_id_1 = merged_packet_1[67  +: 2];
    assign lsu_response_rob_index_1       = merged_packet_1[64  +: 3];
    assign lsu_response_data_1      = merged_packet_1[0 +: 64];
    assign lsu_response_valid_2 = merged_valid_2;
    assign lsu_response_is_write_ack_2 = merged_packet_2[71];
    assign lsu_response_size_2  = merged_packet_2[69 +: 2];
    assign lsu_response_master_id_2 = merged_packet_2[67  +: 2];
    assign lsu_response_rob_index_2       = merged_packet_2[64  +: 3];
    assign lsu_response_data_2      = merged_packet_2[0 +: 64];
    generate
        if (HAS_VPU != 0) begin : g_vpu_out
            wire              merged_valid_3;
            wire [585:0] merged_packet_3;
            l1d_resp_merge #(.EXTRA_WIDTH(512)) u_rsp_merge_3 (
                .clk (clk), .rst (rst),
                .bank_response_valid (rsp_for_port_3), .bank_response_packet (vpu_bank_rsp_packet),
                .bank_response_fifo_free (rsp_free_by_bank_3),
                .bank_response_fifo_free_next (rsp_free_next_by_bank_3),
                .merged_response_valid (merged_valid_3), .merged_response_packet (merged_packet_3),
                .lsu_read_enable (lsu_response_read_enable_3)
            );
            assign lsu_response_valid_3 = merged_valid_3;
            assign lsu_response_is_write_ack_3 = merged_packet_3[71];
            assign lsu_response_master_id_3 = merged_packet_3[67 +: 2];
            assign lsu_response_rob_index_3       = merged_packet_3[64 +: 3];
            assign lsu_response_data_3      = merged_packet_3[74 +: 512];
        end else begin : g_no_vpu
            assign rsp_free_by_bank_3                = {4{3'd5}};
            assign rsp_free_next_by_bank_3           = {4{3'd5}};
            assign lsu_response_valid_3 = 1'b0;
            assign lsu_response_is_write_ack_3 = 1'b0;
            assign lsu_response_master_id_3 = {2{1'b0}};
            assign lsu_response_rob_index_3       = {3{1'b0}};
            assign lsu_response_data_3      = {512{1'b0}};
        end
    endgenerate
    integer reservation_bank_idx;
    always @(posedge clk) begin
        if (rst) other_bank_reservation_event_q <= {4{1'b0}};
        else
            for (reservation_bank_idx = 0; reservation_bank_idx < 4; reservation_bank_idx = reservation_bank_idx + 1)
                other_bank_reservation_event_q[reservation_bank_idx] <= |(bank_reservation_event & ~({{3{1'b0}}, 1'b1} << reservation_bank_idx));
    end
    genvar l2_bank_idx;
    generate
        for (l2_bank_idx = 0; l2_bank_idx < 4; l2_bank_idx = l2_bank_idx + 1) begin : g_l2_port
            l1d_l2_port #(.BANK_ID(l2_bank_idx)) u_l2_port (
                .clk                           (clk),
                .rst                           (rst),
                .bank_read_req_valid           (bank_read_req_valid[l2_bank_idx]),
                .bank_read_req_ready           (bank_read_req_ready[l2_bank_idx]),
                .bank_read_req_addr            (bank_read_req_addr[l2_bank_idx*64 +: 64]),
                .bank_read_req_burst_len       (bank_read_req_burst_len[l2_bank_idx*8 +: 8]),
                .bank_read_req_size            (bank_read_req_size[l2_bank_idx*3 +: 3]),
                .bank_read_req_sub_id          (bank_read_req_sub_id[l2_bank_idx*3 +: 3]),
                .bank_read_req_non_cacheable   (bank_read_req_non_cacheable[l2_bank_idx]),
                .bank_read_req_unique          (bank_read_req_unique[l2_bank_idx]),
                .bank_read_data_valid          (bank_read_data_valid[l2_bank_idx]),
                .bank_read_data_sub_id         (bank_read_data_sub_id[l2_bank_idx*3 +: 3]),
                .bank_read_data_non_cacheable  (bank_read_data_non_cacheable[l2_bank_idx]),
                .bank_read_data                (bank_read_data[l2_bank_idx*128 +: 128]),
                .bank_read_data_last           (bank_read_data_last[l2_bank_idx]),
                .bank_read_data_error          (bank_read_data_error[l2_bank_idx]),
                .bank_read_data_shared         (bank_read_data_shared[l2_bank_idx]),
                .bank_read_data_dirty          (bank_read_data_dirty[l2_bank_idx]),
                .bank_write_req_valid          (bank_write_req_valid[l2_bank_idx]),
                .bank_write_req_ready          (bank_write_req_ready[l2_bank_idx]),
                .bank_write_req_addr           (bank_write_req_addr[l2_bank_idx*64 +: 64]),
                .bank_write_req_burst_len      (bank_write_req_burst_len[l2_bank_idx*8 +: 8]),
                .bank_write_req_size           (bank_write_req_size[l2_bank_idx*3 +: 3]),
                .bank_write_req_sub_id         (bank_write_req_sub_id[l2_bank_idx*3 +: 3]),
                .bank_write_req_non_cacheable  (bank_write_req_non_cacheable[l2_bank_idx]),
                .bank_write_req_data           (bank_write_req_data[l2_bank_idx*512 +: 512]),
                .bank_write_req_strobe         (bank_write_req_strobe[l2_bank_idx*16 +: 16]),
                .bank_write_rsp_valid          (bank_write_rsp_valid[l2_bank_idx]),
                .bank_write_rsp_sub_id         (bank_write_rsp_sub_id[l2_bank_idx*3 +: 3]),
                .bank_write_rsp_non_cacheable  (bank_write_rsp_non_cacheable[l2_bank_idx]),
                .bank_write_rsp_error          (bank_write_rsp_error[l2_bank_idx]),
                .bank_refill_handover_busy     (bank_refill_handover_busy[l2_bank_idx]),
                .l2_error_pulse                (l2_error_pulse[l2_bank_idx]),
                .l1_dcache_req_valid           (l2_req_valid_bus[l2_bank_idx]),
                .s0_dcache_req_ready           (l2_req_ready_bus[l2_bank_idx]),
                .l1_dcache_req                 (l2_req_packet_bus[l2_bank_idx*588 +: 588]),
                .l1_dcache_req_nc              (l2_req_nc_bus[l2_bank_idx]),
                .l1_dcache_req_mask            (l2_req_mask_bus[l2_bank_idx*64 +: 64]),
                .l1d_rsp_valid                 (l2_rsp_valid_bus[l2_bank_idx]),
                .l1d_rsp_ready                 (l2_rsp_ready_bus[l2_bank_idx]),
                .l1d_rsp_data                  (l2_rsp_packet_bus[l2_bank_idx*522 +: 522]),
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
    reg [3:0] maintenance_banks_done_q;
    wire [3:0] maintenance_banks_done_now = maintenance_banks_done_q | bank_maintenance_done;
    always @(posedge clk) begin
        if (rst) begin
            maintenance_busy_q        <= 1'b0;
            maintenance_start_q       <= 1'b0;
            maintenance_operation_q          <= MAINTENANCE_CLEAN;
            maintenance_banks_done_q         <= {4{1'b0}};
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
                    maintenance_banks_done_q   <= {4{1'b0}};
                end
            end else if (&maintenance_banks_done_now) begin
                maintenance_busy_q        <= 1'b0;
                maintenance_banks_done_q         <= {4{1'b0}};
                flush_complete <= (maintenance_operation_q == MAINTENANCE_FLUSH);
                clean_complete <= (maintenance_operation_q == MAINTENANCE_CLEAN);
            end else begin
                maintenance_banks_done_q <= maintenance_banks_done_now;
            end
        end
    end
endmodule
`default_nettype wire
