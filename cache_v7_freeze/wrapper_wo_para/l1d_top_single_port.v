`ifndef L1D_TOP_SINGLE_PORT_V
`define L1D_TOP_SINGLE_PORT_V
`default_nettype none
`include "l1d_defines.vh"
module l1d_top_single_port (
    input  wire                           clk,
    input  wire                           rst,
    input  wire                           flush_request,
    input  wire                           clean_request,
    output wire                           flush_complete,
    output wire                           clean_complete,
    input  wire                           cpu_request_valid,
    input  wire                           cpu_request_cacheable,
    input  wire                           cpu_request_is_write,
    input  wire [1:0]   cpu_request_size,
    input  wire [1:0]     cpu_request_master_id,
    input  wire [2:0]       cpu_request_rob_index,
    input  wire [63:0]          cpu_request_addr,
    input  wire [63:0]            cpu_request_pc,
    input  wire [63:0]    cpu_request_store_data,
    input  wire                           cpu_request_is_atomic,
    input  wire                           cpu_request_atomic_is_amo,
    input  wire [3:0]                     cpu_request_amo_operation,
    output wire                           input_queue_full,
    input  wire                           pf_enable,
    input  wire                           lsu_response_read_enable,
    output wire                           lsu_response_valid,
    output wire                           lsu_response_is_write_ack,
    output wire [1:0]   lsu_response_size,
    output wire [1:0]     lsu_response_master_id,
    output wire [2:0]       lsu_response_rob_index,
    output wire [63:0]    lsu_response_data,
    output wire                           l2_error_sticky,
    output wire                           amo_lock_timeout_sticky,
    output wire                           ecc_correctable_pulse,
    output wire                           ecc_uncorrectable_sticky,
    output wire                           l1_dcache_req_valid_b0,
    output wire [587:0] l1_dcache_req_b0,
    output wire                           l1_dcache_req_nc_b0,
    output wire [63:0]          l1_dcache_req_mask_b0,
    input  wire                           s0_dcache_req_ready_b0,
    input  wire                           l1d_rsp_valid_b0,
    input  wire [521:0] l1d_rsp_data_b0,
    input  wire                           l1d_rsp_err_b0,
    output wire                           l1d_rsp_ready_b0,
    input  wire                           l1d_snp_valid_b0,
    input  wire [64:0] l1d_snp_data_b0,
    output wire                           l1d_snp_ready_b0,
    output wire                           l1d_ans_valid_b0,
    output wire [515:0] l1d_ans_data_b0,
    input  wire                           l1d_ans_ready_b0,
    output wire                           l1_dcache_req_valid_b1,
    output wire [587:0] l1_dcache_req_b1,
    output wire                           l1_dcache_req_nc_b1,
    output wire [63:0]          l1_dcache_req_mask_b1,
    input  wire                           s0_dcache_req_ready_b1,
    input  wire                           l1d_rsp_valid_b1,
    input  wire [521:0] l1d_rsp_data_b1,
    input  wire                           l1d_rsp_err_b1,
    output wire                           l1d_rsp_ready_b1,
    input  wire                           l1d_snp_valid_b1,
    input  wire [64:0] l1d_snp_data_b1,
    output wire                           l1d_snp_ready_b1,
    output wire                           l1d_ans_valid_b1,
    output wire [515:0] l1d_ans_data_b1,
    input  wire                           l1d_ans_ready_b1,
    output wire                           l1_dcache_req_valid_b2,
    output wire [587:0] l1_dcache_req_b2,
    output wire                           l1_dcache_req_nc_b2,
    output wire [63:0]          l1_dcache_req_mask_b2,
    input  wire                           s0_dcache_req_ready_b2,
    input  wire                           l1d_rsp_valid_b2,
    input  wire [521:0] l1d_rsp_data_b2,
    input  wire                           l1d_rsp_err_b2,
    output wire                           l1d_rsp_ready_b2,
    input  wire                           l1d_snp_valid_b2,
    input  wire [64:0] l1d_snp_data_b2,
    output wire                           l1d_snp_ready_b2,
    output wire                           l1d_ans_valid_b2,
    output wire [515:0] l1d_ans_data_b2,
    input  wire                           l1d_ans_ready_b2,
    output wire                           l1_dcache_req_valid_b3,
    output wire [587:0] l1_dcache_req_b3,
    output wire                           l1_dcache_req_nc_b3,
    output wire [63:0]          l1_dcache_req_mask_b3,
    input  wire                           s0_dcache_req_ready_b3,
    input  wire                           l1d_rsp_valid_b3,
    input  wire [521:0] l1d_rsp_data_b3,
    input  wire                           l1d_rsp_err_b3,
    output wire                           l1d_rsp_ready_b3,
    input  wire                           l1d_snp_valid_b3,
    input  wire [64:0] l1d_snp_data_b3,
    output wire                           l1d_snp_ready_b3,
    output wire                           l1d_ans_valid_b3,
    output wire [515:0] l1d_ans_data_b3,
    input  wire                           l1d_ans_ready_b3
);
    wire                          pin_goes_to_store_port;
    wire [207:0]        pin_request;
    wire                          load_port_stop;
    wire                          store_port_stop;
    wire                          issue_valid;
    wire [207:0]        issue_request;
    wire                          issue_to_store_port;
    wire                          issue_is_atomic;
    wire                          issue_is_amo;
    wire [3:0] issue_amo_operation;
    wire                          issue_cacheable;
    wire [1:0]  issue_size;
    wire [1:0]    issue_master_id;
    wire [2:0]      issue_rob_index;
    wire [63:0]         issue_addr;
    wire [63:0]   issue_data;
    wire [63:0]           issue_pc;
    wire                          issue_is_sc;
    wire                          issue_is_store_amo;
    wire                          load_port_valid;
    wire                          store_port_valid;
    wire                          load_answer_valid;
    wire [1:0]  load_answer_size;
    wire [1:0]    load_answer_master_id;
    wire [2:0]      load_answer_rob_index;
    wire [63:0]   load_answer_data;
    wire                          store_answer_valid;
    wire                          store_answer_is_write_ack;
    wire [1:0]  store_answer_size;
    wire [1:0]    store_answer_master_id;
    wire [2:0]      store_answer_rob_index;
    wire [63:0]   store_answer_data;
    reg                           store_turn_q;
    reg                           shown_held_q;
    reg                           shown_is_store_q;
    wire                          show_store;
    wire                          lsu_response_valid_int;
    wire                          answer_taken;
    wire                          take_load_answer;
    wire                          take_store_answer;
    wire                          tie_low;
    wire                          tie_high;
    wire [1:0]  tie_size;
    wire [1:0]    tie_master_id;
    wire [2:0]      tie_rob_index;
    wire [63:0]         tie_addr;
    wire [63:0]           tie_pc;
    wire [511:0]       tie_line;
    wire                          port1_stop_nc;
    wire                          port3_stop_nc;
    wire                          port1_answer_valid_nc;
    wire [1:0]  port1_answer_size_nc;
    wire [1:0]    port1_answer_master_id_nc;
    wire [2:0]      port1_answer_rob_index_nc;
    wire [63:0]   port1_answer_data_nc;
    wire                          port3_answer_valid_nc;
    wire                          port3_answer_ack_nc;
    wire [1:0]    port3_answer_master_id_nc;
    wire [2:0]      port3_answer_rob_index_nc;
    wire [511:0]       port3_answer_data_nc;
    assign pin_goes_to_store_port = cpu_request_is_write || (cpu_request_is_atomic && cpu_request_atomic_is_amo);
    assign pin_request = {cpu_request_pc, pin_goes_to_store_port, cpu_request_is_atomic, cpu_request_atomic_is_amo,
                          cpu_request_amo_operation, cpu_request_is_write, cpu_request_cacheable,
                          cpu_request_size, cpu_request_master_id, cpu_request_rob_index,
                          cpu_request_addr, cpu_request_store_data};
    generate
        if (1 != 0) begin : g_input_queue
            wire                         queue_empty;
            wire                         queue_full;
            wire [207:0]       queue_front;
            wire                         queue_push;
            wire                         queue_pop;
            wire                         candidate_valid;
            wire [207:0]       candidate_request;
            wire                         candidate_port_stopped;
            wire [3:0] queue_used_slots_nc;
            wire [3:0] queue_free_slots_nc;
            wire [3:0] queue_free_slots_next_nc;
            assign candidate_valid        = !queue_empty || cpu_request_valid;
            assign candidate_request      = queue_empty ? pin_request : queue_front;
            assign candidate_port_stopped = candidate_request[143] ? store_port_stop
                                                                                    : load_port_stop;
            assign issue_valid   = candidate_valid && !candidate_port_stopped;
            assign issue_request = candidate_request;
            assign queue_pop     = !queue_empty && !candidate_port_stopped;
            assign queue_push    = cpu_request_valid && !(queue_empty && !candidate_port_stopped);
            l1d_fifo #(
                .WIDTH (208),
                .DEPTH (8)
            ) u_input_queue (
                .clk             (clk),
                .rst             (rst),
                .push            (queue_push),
                .push_data       (pin_request),
                .data_write      (queue_push),
                .pop             (queue_pop),
                .front_data      (queue_front),
                .empty           (queue_empty),
                .full            (queue_full),
                .used_slots      (queue_used_slots_nc),
                .free_slots      (queue_free_slots_nc),
                .free_slots_next (queue_free_slots_next_nc)
            );
            assign input_queue_full = queue_full;
        end else begin : g_no_input_queue
            assign issue_valid      = cpu_request_valid;
            assign issue_request    = pin_request;
            assign input_queue_full = load_port_stop || store_port_stop;
        end
    endgenerate
    assign issue_to_store_port = issue_request[143];
    assign issue_is_atomic     = issue_request[142];
    assign issue_is_amo        = issue_request[141];
    assign issue_amo_operation = issue_request[137 +: 4];
    assign issue_cacheable     = issue_request[135];
    assign issue_size          = issue_request[133 +: 2];
    assign issue_master_id     = issue_request[131 +: 2];
    assign issue_rob_index     = issue_request[128 +: 3];
    assign issue_addr          = issue_request[64 +: 64];
    assign issue_data          = issue_request[0 +: 64];
    assign issue_pc            = issue_request[144 +: 64];
    assign issue_is_sc         = issue_is_atomic && !issue_is_amo;
    assign issue_is_store_amo  = issue_is_atomic &&  issue_is_amo;
    assign load_port_valid  = issue_valid && !issue_to_store_port;
    assign store_port_valid = issue_valid &&  issue_to_store_port;
    assign show_store = shown_held_q ? shown_is_store_q
                                     : (store_answer_valid && (!load_answer_valid || store_turn_q));
    assign lsu_response_valid_int    = show_store ? store_answer_valid        : load_answer_valid;
    assign lsu_response_valid        = lsu_response_valid_int;
    assign lsu_response_is_write_ack = show_store ? store_answer_is_write_ack : 1'b0;
    assign lsu_response_size         = show_store ? store_answer_size         : load_answer_size;
    assign lsu_response_master_id    = show_store ? store_answer_master_id    : load_answer_master_id;
    assign lsu_response_rob_index    = show_store ? store_answer_rob_index    : load_answer_rob_index;
    assign lsu_response_data         = show_store ? store_answer_data         : load_answer_data;
    assign answer_taken      = lsu_response_valid_int && lsu_response_read_enable;
    assign take_load_answer  = answer_taken && !show_store;
    assign take_store_answer = answer_taken &&  show_store;
    always @(posedge clk) begin : answer_merge_proc
        if (rst) begin
            store_turn_q     <= 1'b0;
            shown_held_q     <= 1'b0;
            shown_is_store_q <= 1'b0;
        end else begin
            if (answer_taken) begin
                store_turn_q <= !show_store;
            end
            shown_held_q     <= lsu_response_valid_int && !lsu_response_read_enable;
            shown_is_store_q <= show_store;
        end
    end
    assign tie_low       = 1'b0;
    assign tie_high      = 1'b1;
    assign tie_size      = {2{1'b0}};
    assign tie_master_id = {2{1'b0}};
    assign tie_rob_index = {3{1'b0}};
    assign tie_addr      = {64{1'b0}};
    assign tie_pc        = {64{1'b0}};
    assign tie_line      = {(64*8){1'b0}};
    l1d_top #(
        .HAS_VPU                    (0)
    ) u_dcache (
        .clk                          (clk),
        .rst                          (rst),
        .flush_request                (flush_request),
        .clean_request                (clean_request),
        .flush_complete               (flush_complete),
        .clean_complete               (clean_complete),
        .cpu_request_valid_0          (load_port_valid),
        .cpu_request_cacheable_0      (issue_cacheable),
        .cpu_request_size_0           (issue_size),
        .cpu_request_master_id_0      (issue_master_id),
        .cpu_request_rob_index_0      (issue_rob_index),
        .cpu_request_addr_0           (issue_addr),
        .cpu_request_is_lr_0          (issue_is_atomic),
        .cpu_request_stop_0           (load_port_stop),
        .cpu_request_valid_1          (tie_low),
        .cpu_request_cacheable_1      (tie_high),
        .cpu_request_size_1           (tie_size),
        .cpu_request_master_id_1      (tie_master_id),
        .cpu_request_rob_index_1      (tie_rob_index),
        .cpu_request_addr_1           (tie_addr),
        .cpu_request_is_lr_1          (tie_low),
        .cpu_request_stop_1           (port1_stop_nc),
        .cpu_request_valid_2          (store_port_valid),
        .cpu_request_cacheable_2      (issue_cacheable),
        .cpu_request_size_2           (issue_size),
        .cpu_request_master_id_2      (issue_master_id),
        .cpu_request_rob_index_2      (issue_rob_index),
        .cpu_request_addr_2           (issue_addr),
        .cpu_request_store_data_2     (issue_data),
        .cpu_request_is_sc_2          (issue_is_sc),
        .cpu_request_is_amo_2         (issue_is_store_amo),
        .cpu_request_amo_operation_2  (issue_amo_operation),
        .cpu_request_stop_2           (store_port_stop),
        .cpu_request_valid_3          (tie_low),
        .cpu_request_is_write_3       (tie_low),
        .cpu_request_cacheable_3      (tie_high),
        .cpu_request_master_id_3      (tie_master_id),
        .cpu_request_rob_index_3      (tie_rob_index),
        .cpu_request_addr_3           (tie_addr),
        .cpu_request_line_data_3      (tie_line),
        .cpu_request_stop_3           (port3_stop_nc),
        .cpu_request_pc_0             (issue_pc),
        .cpu_request_pc_1             (tie_pc),
        .cpu_request_pc_2             (issue_pc),
        .pf_enable                    (pf_enable),
        .lsu_response_read_enable_0   (take_load_answer),
        .lsu_response_valid_0         (load_answer_valid),
        .lsu_response_size_0          (load_answer_size),
        .lsu_response_master_id_0     (load_answer_master_id),
        .lsu_response_rob_index_0     (load_answer_rob_index),
        .lsu_response_data_0          (load_answer_data),
        .lsu_response_read_enable_1   (tie_high),
        .lsu_response_valid_1         (port1_answer_valid_nc),
        .lsu_response_size_1          (port1_answer_size_nc),
        .lsu_response_master_id_1     (port1_answer_master_id_nc),
        .lsu_response_rob_index_1     (port1_answer_rob_index_nc),
        .lsu_response_data_1          (port1_answer_data_nc),
        .lsu_response_read_enable_2   (take_store_answer),
        .lsu_response_valid_2         (store_answer_valid),
        .lsu_response_is_write_ack_2  (store_answer_is_write_ack),
        .lsu_response_size_2          (store_answer_size),
        .lsu_response_master_id_2     (store_answer_master_id),
        .lsu_response_rob_index_2     (store_answer_rob_index),
        .lsu_response_data_2          (store_answer_data),
        .lsu_response_read_enable_3   (tie_high),
        .lsu_response_valid_3         (port3_answer_valid_nc),
        .lsu_response_is_write_ack_3  (port3_answer_ack_nc),
        .lsu_response_master_id_3     (port3_answer_master_id_nc),
        .lsu_response_rob_index_3     (port3_answer_rob_index_nc),
        .lsu_response_data_3          (port3_answer_data_nc),
        .l2_error_sticky              (l2_error_sticky),
        .amo_lock_timeout_sticky      (amo_lock_timeout_sticky),
        .ecc_correctable_pulse        (ecc_correctable_pulse),
        .ecc_uncorrectable_sticky     (ecc_uncorrectable_sticky),
        .l1_dcache_req_valid_b0       (l1_dcache_req_valid_b0),
        .l1_dcache_req_b0             (l1_dcache_req_b0),
        .l1_dcache_req_nc_b0          (l1_dcache_req_nc_b0),
        .l1_dcache_req_mask_b0        (l1_dcache_req_mask_b0),
        .s0_dcache_req_ready_b0       (s0_dcache_req_ready_b0),
        .l1d_rsp_valid_b0             (l1d_rsp_valid_b0),
        .l1d_rsp_data_b0              (l1d_rsp_data_b0),
        .l1d_rsp_err_b0               (l1d_rsp_err_b0),
        .l1d_rsp_ready_b0             (l1d_rsp_ready_b0),
        .l1d_snp_valid_b0             (l1d_snp_valid_b0),
        .l1d_snp_data_b0              (l1d_snp_data_b0),
        .l1d_snp_ready_b0             (l1d_snp_ready_b0),
        .l1d_ans_valid_b0             (l1d_ans_valid_b0),
        .l1d_ans_data_b0              (l1d_ans_data_b0),
        .l1d_ans_ready_b0             (l1d_ans_ready_b0),
        .l1_dcache_req_valid_b1       (l1_dcache_req_valid_b1),
        .l1_dcache_req_b1             (l1_dcache_req_b1),
        .l1_dcache_req_nc_b1          (l1_dcache_req_nc_b1),
        .l1_dcache_req_mask_b1        (l1_dcache_req_mask_b1),
        .s0_dcache_req_ready_b1       (s0_dcache_req_ready_b1),
        .l1d_rsp_valid_b1             (l1d_rsp_valid_b1),
        .l1d_rsp_data_b1              (l1d_rsp_data_b1),
        .l1d_rsp_err_b1               (l1d_rsp_err_b1),
        .l1d_rsp_ready_b1             (l1d_rsp_ready_b1),
        .l1d_snp_valid_b1             (l1d_snp_valid_b1),
        .l1d_snp_data_b1              (l1d_snp_data_b1),
        .l1d_snp_ready_b1             (l1d_snp_ready_b1),
        .l1d_ans_valid_b1             (l1d_ans_valid_b1),
        .l1d_ans_data_b1              (l1d_ans_data_b1),
        .l1d_ans_ready_b1             (l1d_ans_ready_b1),
        .l1_dcache_req_valid_b2       (l1_dcache_req_valid_b2),
        .l1_dcache_req_b2             (l1_dcache_req_b2),
        .l1_dcache_req_nc_b2          (l1_dcache_req_nc_b2),
        .l1_dcache_req_mask_b2        (l1_dcache_req_mask_b2),
        .s0_dcache_req_ready_b2       (s0_dcache_req_ready_b2),
        .l1d_rsp_valid_b2             (l1d_rsp_valid_b2),
        .l1d_rsp_data_b2              (l1d_rsp_data_b2),
        .l1d_rsp_err_b2               (l1d_rsp_err_b2),
        .l1d_rsp_ready_b2             (l1d_rsp_ready_b2),
        .l1d_snp_valid_b2             (l1d_snp_valid_b2),
        .l1d_snp_data_b2              (l1d_snp_data_b2),
        .l1d_snp_ready_b2             (l1d_snp_ready_b2),
        .l1d_ans_valid_b2             (l1d_ans_valid_b2),
        .l1d_ans_data_b2              (l1d_ans_data_b2),
        .l1d_ans_ready_b2             (l1d_ans_ready_b2),
        .l1_dcache_req_valid_b3       (l1_dcache_req_valid_b3),
        .l1_dcache_req_b3             (l1_dcache_req_b3),
        .l1_dcache_req_nc_b3          (l1_dcache_req_nc_b3),
        .l1_dcache_req_mask_b3        (l1_dcache_req_mask_b3),
        .s0_dcache_req_ready_b3       (s0_dcache_req_ready_b3),
        .l1d_rsp_valid_b3             (l1d_rsp_valid_b3),
        .l1d_rsp_data_b3              (l1d_rsp_data_b3),
        .l1d_rsp_err_b3               (l1d_rsp_err_b3),
        .l1d_rsp_ready_b3             (l1d_rsp_ready_b3),
        .l1d_snp_valid_b3             (l1d_snp_valid_b3),
        .l1d_snp_data_b3              (l1d_snp_data_b3),
        .l1d_snp_ready_b3             (l1d_snp_ready_b3),
        .l1d_ans_valid_b3             (l1d_ans_valid_b3),
        .l1d_ans_data_b3              (l1d_ans_data_b3),
        .l1d_ans_ready_b3             (l1d_ans_ready_b3)
    );
endmodule
`default_nettype wire
`endif
