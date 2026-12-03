`include "l1d_defines.vh"
module l1d_front_s0 #(
    `L1D_PARAMS
) (
    clk,
    rst,
    port_request_valid_0,
    port_request_packet_0,
    port_request_pc_0,
    port_stop_0,
    port_request_valid_1,
    port_request_packet_1,
    port_request_pc_1,
    port_stop_1,
    port_request_valid_2,
    port_request_packet_2,
    port_request_pc_2,
    port_stop_2,
    port_request_valid_3,
    port_request_packet_3,
    port_request_pc_3,
    port_stop_3,
    port_request_line_3,
    bank_vector_slot_available,
    bank0_lsu_rsp_fifo_free_0,
    bank0_lsu_rsp_fifo_free_1,
    bank0_lsu_rsp_fifo_free_2,
    bank0_lsu_rsp_fifo_free_3,
    bank0_lsu_rsp_fifo_free_next_0,
    bank0_lsu_rsp_fifo_free_next_1,
    bank0_lsu_rsp_fifo_free_next_2,
    bank0_lsu_rsp_fifo_free_next_3,
    bank0_snp_req_valid,
    bank0_snp_req_line_addr,
    bank0_snp_req_invalidate,
    bank0_snp_req_ready,
    bank0_snp_rsp_fifo_free,
    bank0_pf_req_valid,
    bank0_pf_req_line_addr,
    bank0_pf_req_unique,
    bank0_pf_req_ready,
    bank0_refill_handover_busy,
    bank0_s1_valid,
    bank0_s1_kind,
    bank0_s1_req_packet,
    bank0_s2_valid,
    bank0_s2_kind,
    bank0_s2_req_packet,
    bank0_s2_hit,
    bank0_s2_snp_entry_idx,
    bank0_s2_line_addr,
    bank0_s2_seat,
    bank0_s2_kill,
    bank0_s2_answered,
    bank0_s2_action_valid,
    bank0_s2_action_code,
    bank0_s2_action_wait_id,
    bank0_s2_snp_action_valid,
    bank0_s2_snp_action_code,
    bank0_s2_snp_action_wait_id,
    bank0_s2_train_sent,
    bank0_s2_seat_trained,
    bank0_s2_seat_pc,
    bank0_s3_amo_write_valid,
    bank0_amo_lock_valid,
    bank0_amo_lock_snoop_hold,
    bank0_amo_lock_line,
    bank0_amo_lock_set_valid,
    bank0_refill_token_valid,
    bank0_refill_token_mshr_id,
    bank0_refill_token_line,
    bank0_maintenance_valid,
    bank0_maintenance_set,
    bank0_maintenance_way,
    bank0_maintenance_is_flush,
    bank0_mshr_rsp_valid,
    bank0_nc_rsp_valid,
    bank0_mshr_freed,
    bank0_vc_freed,
    bank0_nc_freed,
    bank0_any_gnt,
    bank0_gnt_set,
    bank0_gnt_refill,
    bank0_gnt_maintenance,
    bank0_r_valid,
    bank0_r_kind,
    bank0_r_seat,
    bank0_r_req_packet,
    bank0_r_fresh_issue,
    bank0_r_mshr_id,
    bank0_r_line_addr,
    bank0_r_maintenance_way,
    bank0_r_maintenance_is_flush,
    bank0_r_snp_invalidate,
    bank0_r_snp_entry_idx,
    bank0_r_dependency,
    bank0_tracker_empty,
    bank0_miss_rsp_push_ok,
    bank0_vector_write_slot,
    bank0_vector_write_valid,
    bank1_lsu_rsp_fifo_free_0,
    bank1_lsu_rsp_fifo_free_1,
    bank1_lsu_rsp_fifo_free_2,
    bank1_lsu_rsp_fifo_free_3,
    bank1_lsu_rsp_fifo_free_next_0,
    bank1_lsu_rsp_fifo_free_next_1,
    bank1_lsu_rsp_fifo_free_next_2,
    bank1_lsu_rsp_fifo_free_next_3,
    bank1_snp_req_valid,
    bank1_snp_req_line_addr,
    bank1_snp_req_invalidate,
    bank1_snp_req_ready,
    bank1_snp_rsp_fifo_free,
    bank1_pf_req_valid,
    bank1_pf_req_line_addr,
    bank1_pf_req_unique,
    bank1_pf_req_ready,
    bank1_refill_handover_busy,
    bank1_s1_valid,
    bank1_s1_kind,
    bank1_s1_req_packet,
    bank1_s2_valid,
    bank1_s2_kind,
    bank1_s2_req_packet,
    bank1_s2_hit,
    bank1_s2_snp_entry_idx,
    bank1_s2_line_addr,
    bank1_s2_seat,
    bank1_s2_kill,
    bank1_s2_answered,
    bank1_s2_action_valid,
    bank1_s2_action_code,
    bank1_s2_action_wait_id,
    bank1_s2_snp_action_valid,
    bank1_s2_snp_action_code,
    bank1_s2_snp_action_wait_id,
    bank1_s2_train_sent,
    bank1_s2_seat_trained,
    bank1_s2_seat_pc,
    bank1_s3_amo_write_valid,
    bank1_amo_lock_valid,
    bank1_amo_lock_snoop_hold,
    bank1_amo_lock_line,
    bank1_amo_lock_set_valid,
    bank1_refill_token_valid,
    bank1_refill_token_mshr_id,
    bank1_refill_token_line,
    bank1_maintenance_valid,
    bank1_maintenance_set,
    bank1_maintenance_way,
    bank1_maintenance_is_flush,
    bank1_mshr_rsp_valid,
    bank1_nc_rsp_valid,
    bank1_mshr_freed,
    bank1_vc_freed,
    bank1_nc_freed,
    bank1_any_gnt,
    bank1_gnt_set,
    bank1_gnt_refill,
    bank1_gnt_maintenance,
    bank1_r_valid,
    bank1_r_kind,
    bank1_r_seat,
    bank1_r_req_packet,
    bank1_r_fresh_issue,
    bank1_r_mshr_id,
    bank1_r_line_addr,
    bank1_r_maintenance_way,
    bank1_r_maintenance_is_flush,
    bank1_r_snp_invalidate,
    bank1_r_snp_entry_idx,
    bank1_r_dependency,
    bank1_tracker_empty,
    bank1_miss_rsp_push_ok,
    bank1_vector_write_slot,
    bank1_vector_write_valid,
    bank2_lsu_rsp_fifo_free_0,
    bank2_lsu_rsp_fifo_free_1,
    bank2_lsu_rsp_fifo_free_2,
    bank2_lsu_rsp_fifo_free_3,
    bank2_lsu_rsp_fifo_free_next_0,
    bank2_lsu_rsp_fifo_free_next_1,
    bank2_lsu_rsp_fifo_free_next_2,
    bank2_lsu_rsp_fifo_free_next_3,
    bank2_snp_req_valid,
    bank2_snp_req_line_addr,
    bank2_snp_req_invalidate,
    bank2_snp_req_ready,
    bank2_snp_rsp_fifo_free,
    bank2_pf_req_valid,
    bank2_pf_req_line_addr,
    bank2_pf_req_unique,
    bank2_pf_req_ready,
    bank2_refill_handover_busy,
    bank2_s1_valid,
    bank2_s1_kind,
    bank2_s1_req_packet,
    bank2_s2_valid,
    bank2_s2_kind,
    bank2_s2_req_packet,
    bank2_s2_hit,
    bank2_s2_snp_entry_idx,
    bank2_s2_line_addr,
    bank2_s2_seat,
    bank2_s2_kill,
    bank2_s2_answered,
    bank2_s2_action_valid,
    bank2_s2_action_code,
    bank2_s2_action_wait_id,
    bank2_s2_snp_action_valid,
    bank2_s2_snp_action_code,
    bank2_s2_snp_action_wait_id,
    bank2_s2_train_sent,
    bank2_s2_seat_trained,
    bank2_s2_seat_pc,
    bank2_s3_amo_write_valid,
    bank2_amo_lock_valid,
    bank2_amo_lock_snoop_hold,
    bank2_amo_lock_line,
    bank2_amo_lock_set_valid,
    bank2_refill_token_valid,
    bank2_refill_token_mshr_id,
    bank2_refill_token_line,
    bank2_maintenance_valid,
    bank2_maintenance_set,
    bank2_maintenance_way,
    bank2_maintenance_is_flush,
    bank2_mshr_rsp_valid,
    bank2_nc_rsp_valid,
    bank2_mshr_freed,
    bank2_vc_freed,
    bank2_nc_freed,
    bank2_any_gnt,
    bank2_gnt_set,
    bank2_gnt_refill,
    bank2_gnt_maintenance,
    bank2_r_valid,
    bank2_r_kind,
    bank2_r_seat,
    bank2_r_req_packet,
    bank2_r_fresh_issue,
    bank2_r_mshr_id,
    bank2_r_line_addr,
    bank2_r_maintenance_way,
    bank2_r_maintenance_is_flush,
    bank2_r_snp_invalidate,
    bank2_r_snp_entry_idx,
    bank2_r_dependency,
    bank2_tracker_empty,
    bank2_miss_rsp_push_ok,
    bank2_vector_write_slot,
    bank2_vector_write_valid,
    bank3_lsu_rsp_fifo_free_0,
    bank3_lsu_rsp_fifo_free_1,
    bank3_lsu_rsp_fifo_free_2,
    bank3_lsu_rsp_fifo_free_3,
    bank3_lsu_rsp_fifo_free_next_0,
    bank3_lsu_rsp_fifo_free_next_1,
    bank3_lsu_rsp_fifo_free_next_2,
    bank3_lsu_rsp_fifo_free_next_3,
    bank3_snp_req_valid,
    bank3_snp_req_line_addr,
    bank3_snp_req_invalidate,
    bank3_snp_req_ready,
    bank3_snp_rsp_fifo_free,
    bank3_pf_req_valid,
    bank3_pf_req_line_addr,
    bank3_pf_req_unique,
    bank3_pf_req_ready,
    bank3_refill_handover_busy,
    bank3_s1_valid,
    bank3_s1_kind,
    bank3_s1_req_packet,
    bank3_s2_valid,
    bank3_s2_kind,
    bank3_s2_req_packet,
    bank3_s2_hit,
    bank3_s2_snp_entry_idx,
    bank3_s2_line_addr,
    bank3_s2_seat,
    bank3_s2_kill,
    bank3_s2_answered,
    bank3_s2_action_valid,
    bank3_s2_action_code,
    bank3_s2_action_wait_id,
    bank3_s2_snp_action_valid,
    bank3_s2_snp_action_code,
    bank3_s2_snp_action_wait_id,
    bank3_s2_train_sent,
    bank3_s2_seat_trained,
    bank3_s2_seat_pc,
    bank3_s3_amo_write_valid,
    bank3_amo_lock_valid,
    bank3_amo_lock_snoop_hold,
    bank3_amo_lock_line,
    bank3_amo_lock_set_valid,
    bank3_refill_token_valid,
    bank3_refill_token_mshr_id,
    bank3_refill_token_line,
    bank3_maintenance_valid,
    bank3_maintenance_set,
    bank3_maintenance_way,
    bank3_maintenance_is_flush,
    bank3_mshr_rsp_valid,
    bank3_nc_rsp_valid,
    bank3_mshr_freed,
    bank3_vc_freed,
    bank3_nc_freed,
    bank3_any_gnt,
    bank3_gnt_set,
    bank3_gnt_refill,
    bank3_gnt_maintenance,
    bank3_r_valid,
    bank3_r_kind,
    bank3_r_seat,
    bank3_r_req_packet,
    bank3_r_fresh_issue,
    bank3_r_mshr_id,
    bank3_r_line_addr,
    bank3_r_maintenance_way,
    bank3_r_maintenance_is_flush,
    bank3_r_snp_invalidate,
    bank3_r_snp_entry_idx,
    bank3_r_dependency,
    bank3_tracker_empty,
    bank3_miss_rsp_push_ok,
    bank3_vector_write_slot,
    bank3_vector_write_valid
);
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"
    localparam BANKS = NUM_BANKS;
    input  wire clk;
    input  wire rst;
    input  wire port_request_valid_0;
    input  wire [REQ_WIDTH-1:0] port_request_packet_0;
    input  wire [PC_WIDTH-1:0] port_request_pc_0;
    output wire port_stop_0;
    input  wire port_request_valid_1;
    input  wire [REQ_WIDTH-1:0] port_request_packet_1;
    input  wire [PC_WIDTH-1:0] port_request_pc_1;
    output wire port_stop_1;
    input  wire port_request_valid_2;
    input  wire [REQ_WIDTH-1:0] port_request_packet_2;
    input  wire [PC_WIDTH-1:0] port_request_pc_2;
    output wire port_stop_2;
    input  wire port_request_valid_3;
    input  wire [REQ_WIDTH-1:0] port_request_packet_3;
    input  wire [PC_WIDTH-1:0] port_request_pc_3;
    output wire port_stop_3;
    input  wire [LINE_WIDTH-1:0] port_request_line_3;
    input  wire [BANKS-1:0] bank_vector_slot_available;
    input  wire [RSP_FREE_CNT_WIDTH-1:0] bank0_lsu_rsp_fifo_free_0;
    input  wire [RSP_FREE_CNT_WIDTH-1:0] bank0_lsu_rsp_fifo_free_1;
    input  wire [RSP_FREE_CNT_WIDTH-1:0] bank0_lsu_rsp_fifo_free_2;
    input  wire [RSP_FREE_CNT_WIDTH-1:0] bank0_lsu_rsp_fifo_free_3;
    input  wire [RSP_FREE_CNT_WIDTH-1:0] bank0_lsu_rsp_fifo_free_next_0;
    input  wire [RSP_FREE_CNT_WIDTH-1:0] bank0_lsu_rsp_fifo_free_next_1;
    input  wire [RSP_FREE_CNT_WIDTH-1:0] bank0_lsu_rsp_fifo_free_next_2;
    input  wire [RSP_FREE_CNT_WIDTH-1:0] bank0_lsu_rsp_fifo_free_next_3;
    input  wire  bank0_snp_req_valid;
    input  wire [LINE_ADDR_WIDTH-1:0] bank0_snp_req_line_addr;
    input  wire  bank0_snp_req_invalidate;
    output wire  bank0_snp_req_ready;
    input  wire [SNP_RSP_FREE_CNT_WIDTH-1:0] bank0_snp_rsp_fifo_free;
    input  wire  bank0_pf_req_valid;
    input  wire [LINE_ADDR_WIDTH-1:0] bank0_pf_req_line_addr;
    input  wire  bank0_pf_req_unique;
    output wire  bank0_pf_req_ready;
    input  wire  bank0_refill_handover_busy;
    input  wire  bank0_s1_valid;
    input  wire [1:0] bank0_s1_kind;
    input  wire [REQ_WIDTH-1:0] bank0_s1_req_packet;
    input  wire  bank0_s2_valid;
    input  wire [1:0] bank0_s2_kind;
    input  wire [REQ_WIDTH-1:0] bank0_s2_req_packet;
    input  wire  bank0_s2_hit;
    input  wire [SNP_BUF_IDX_WIDTH-1:0] bank0_s2_snp_entry_idx;
    input  wire [LINE_ADDR_WIDTH-1:0] bank0_s2_line_addr;
    input  wire [SEAT_IDX_WIDTH-1:0] bank0_s2_seat;
    input  wire  bank0_s2_kill;
    input  wire  bank0_s2_answered;
    input  wire  bank0_s2_action_valid;
    input  wire [2:0] bank0_s2_action_code;
    input  wire [WAIT_ID_WIDTH-1:0] bank0_s2_action_wait_id;
    input  wire  bank0_s2_snp_action_valid;
    input  wire [1:0] bank0_s2_snp_action_code;
    input  wire [WAIT_ID_WIDTH-1:0] bank0_s2_snp_action_wait_id;
    input  wire  bank0_s2_train_sent;
    output wire  bank0_s2_seat_trained;
    output wire [PC_WIDTH-1:0] bank0_s2_seat_pc;
    input  wire  bank0_s3_amo_write_valid;
    input  wire  bank0_amo_lock_valid;
    input  wire  bank0_amo_lock_snoop_hold;
    input  wire [LINE_ADDR_WIDTH-1:0] bank0_amo_lock_line;
    input  wire  bank0_amo_lock_set_valid;
    input  wire  bank0_refill_token_valid;
    input  wire [MSHR_ID_WIDTH-1:0] bank0_refill_token_mshr_id;
    input  wire [LINE_ADDR_WIDTH-1:0] bank0_refill_token_line;
    input  wire  bank0_maintenance_valid;
    input  wire [INDEX_WIDTH-1:0] bank0_maintenance_set;
    input  wire [WAY_WIDTH-1:0] bank0_maintenance_way;
    input  wire  bank0_maintenance_is_flush;
    input  wire  bank0_mshr_rsp_valid;
    input  wire  bank0_nc_rsp_valid;
    input  wire [MSHR_ENTRIES-1:0] bank0_mshr_freed;
    input  wire [VC_SLOTS-1:0] bank0_vc_freed;
    input  wire  bank0_nc_freed;
    output wire  bank0_any_gnt;
    output wire [INDEX_WIDTH-1:0] bank0_gnt_set;
    output wire  bank0_gnt_refill;
    output wire  bank0_gnt_maintenance;
    output wire  bank0_r_valid;
    output wire [1:0] bank0_r_kind;
    output wire [SEAT_IDX_WIDTH-1:0] bank0_r_seat;
    output wire [REQ_WIDTH-1:0] bank0_r_req_packet;
    output wire  bank0_r_fresh_issue;
    output wire [MSHR_ID_WIDTH-1:0] bank0_r_mshr_id;
    output wire [LINE_ADDR_WIDTH-1:0] bank0_r_line_addr;
    output wire [WAY_WIDTH-1:0] bank0_r_maintenance_way;
    output wire  bank0_r_maintenance_is_flush;
    output wire  bank0_r_snp_invalidate;
    output wire [SNP_BUF_IDX_WIDTH-1:0] bank0_r_snp_entry_idx;
    output wire [TRACKER_ENTRIES-1:0] bank0_r_dependency;
    output wire  bank0_tracker_empty;
    output wire  bank0_miss_rsp_push_ok;
    input  wire [VECTOR_SLOT_IDX_WIDTH-1:0] bank0_vector_write_slot;
    output wire  bank0_vector_write_valid;
    input  wire [RSP_FREE_CNT_WIDTH-1:0] bank1_lsu_rsp_fifo_free_0;
    input  wire [RSP_FREE_CNT_WIDTH-1:0] bank1_lsu_rsp_fifo_free_1;
    input  wire [RSP_FREE_CNT_WIDTH-1:0] bank1_lsu_rsp_fifo_free_2;
    input  wire [RSP_FREE_CNT_WIDTH-1:0] bank1_lsu_rsp_fifo_free_3;
    input  wire [RSP_FREE_CNT_WIDTH-1:0] bank1_lsu_rsp_fifo_free_next_0;
    input  wire [RSP_FREE_CNT_WIDTH-1:0] bank1_lsu_rsp_fifo_free_next_1;
    input  wire [RSP_FREE_CNT_WIDTH-1:0] bank1_lsu_rsp_fifo_free_next_2;
    input  wire [RSP_FREE_CNT_WIDTH-1:0] bank1_lsu_rsp_fifo_free_next_3;
    input  wire  bank1_snp_req_valid;
    input  wire [LINE_ADDR_WIDTH-1:0] bank1_snp_req_line_addr;
    input  wire  bank1_snp_req_invalidate;
    output wire  bank1_snp_req_ready;
    input  wire [SNP_RSP_FREE_CNT_WIDTH-1:0] bank1_snp_rsp_fifo_free;
    input  wire  bank1_pf_req_valid;
    input  wire [LINE_ADDR_WIDTH-1:0] bank1_pf_req_line_addr;
    input  wire  bank1_pf_req_unique;
    output wire  bank1_pf_req_ready;
    input  wire  bank1_refill_handover_busy;
    input  wire  bank1_s1_valid;
    input  wire [1:0] bank1_s1_kind;
    input  wire [REQ_WIDTH-1:0] bank1_s1_req_packet;
    input  wire  bank1_s2_valid;
    input  wire [1:0] bank1_s2_kind;
    input  wire [REQ_WIDTH-1:0] bank1_s2_req_packet;
    input  wire  bank1_s2_hit;
    input  wire [SNP_BUF_IDX_WIDTH-1:0] bank1_s2_snp_entry_idx;
    input  wire [LINE_ADDR_WIDTH-1:0] bank1_s2_line_addr;
    input  wire [SEAT_IDX_WIDTH-1:0] bank1_s2_seat;
    input  wire  bank1_s2_kill;
    input  wire  bank1_s2_answered;
    input  wire  bank1_s2_action_valid;
    input  wire [2:0] bank1_s2_action_code;
    input  wire [WAIT_ID_WIDTH-1:0] bank1_s2_action_wait_id;
    input  wire  bank1_s2_snp_action_valid;
    input  wire [1:0] bank1_s2_snp_action_code;
    input  wire [WAIT_ID_WIDTH-1:0] bank1_s2_snp_action_wait_id;
    input  wire  bank1_s2_train_sent;
    output wire  bank1_s2_seat_trained;
    output wire [PC_WIDTH-1:0] bank1_s2_seat_pc;
    input  wire  bank1_s3_amo_write_valid;
    input  wire  bank1_amo_lock_valid;
    input  wire  bank1_amo_lock_snoop_hold;
    input  wire [LINE_ADDR_WIDTH-1:0] bank1_amo_lock_line;
    input  wire  bank1_amo_lock_set_valid;
    input  wire  bank1_refill_token_valid;
    input  wire [MSHR_ID_WIDTH-1:0] bank1_refill_token_mshr_id;
    input  wire [LINE_ADDR_WIDTH-1:0] bank1_refill_token_line;
    input  wire  bank1_maintenance_valid;
    input  wire [INDEX_WIDTH-1:0] bank1_maintenance_set;
    input  wire [WAY_WIDTH-1:0] bank1_maintenance_way;
    input  wire  bank1_maintenance_is_flush;
    input  wire  bank1_mshr_rsp_valid;
    input  wire  bank1_nc_rsp_valid;
    input  wire [MSHR_ENTRIES-1:0] bank1_mshr_freed;
    input  wire [VC_SLOTS-1:0] bank1_vc_freed;
    input  wire  bank1_nc_freed;
    output wire  bank1_any_gnt;
    output wire [INDEX_WIDTH-1:0] bank1_gnt_set;
    output wire  bank1_gnt_refill;
    output wire  bank1_gnt_maintenance;
    output wire  bank1_r_valid;
    output wire [1:0] bank1_r_kind;
    output wire [SEAT_IDX_WIDTH-1:0] bank1_r_seat;
    output wire [REQ_WIDTH-1:0] bank1_r_req_packet;
    output wire  bank1_r_fresh_issue;
    output wire [MSHR_ID_WIDTH-1:0] bank1_r_mshr_id;
    output wire [LINE_ADDR_WIDTH-1:0] bank1_r_line_addr;
    output wire [WAY_WIDTH-1:0] bank1_r_maintenance_way;
    output wire  bank1_r_maintenance_is_flush;
    output wire  bank1_r_snp_invalidate;
    output wire [SNP_BUF_IDX_WIDTH-1:0] bank1_r_snp_entry_idx;
    output wire [TRACKER_ENTRIES-1:0] bank1_r_dependency;
    output wire  bank1_tracker_empty;
    output wire  bank1_miss_rsp_push_ok;
    input  wire [VECTOR_SLOT_IDX_WIDTH-1:0] bank1_vector_write_slot;
    output wire  bank1_vector_write_valid;
    input  wire [RSP_FREE_CNT_WIDTH-1:0] bank2_lsu_rsp_fifo_free_0;
    input  wire [RSP_FREE_CNT_WIDTH-1:0] bank2_lsu_rsp_fifo_free_1;
    input  wire [RSP_FREE_CNT_WIDTH-1:0] bank2_lsu_rsp_fifo_free_2;
    input  wire [RSP_FREE_CNT_WIDTH-1:0] bank2_lsu_rsp_fifo_free_3;
    input  wire [RSP_FREE_CNT_WIDTH-1:0] bank2_lsu_rsp_fifo_free_next_0;
    input  wire [RSP_FREE_CNT_WIDTH-1:0] bank2_lsu_rsp_fifo_free_next_1;
    input  wire [RSP_FREE_CNT_WIDTH-1:0] bank2_lsu_rsp_fifo_free_next_2;
    input  wire [RSP_FREE_CNT_WIDTH-1:0] bank2_lsu_rsp_fifo_free_next_3;
    input  wire  bank2_snp_req_valid;
    input  wire [LINE_ADDR_WIDTH-1:0] bank2_snp_req_line_addr;
    input  wire  bank2_snp_req_invalidate;
    output wire  bank2_snp_req_ready;
    input  wire [SNP_RSP_FREE_CNT_WIDTH-1:0] bank2_snp_rsp_fifo_free;
    input  wire  bank2_pf_req_valid;
    input  wire [LINE_ADDR_WIDTH-1:0] bank2_pf_req_line_addr;
    input  wire  bank2_pf_req_unique;
    output wire  bank2_pf_req_ready;
    input  wire  bank2_refill_handover_busy;
    input  wire  bank2_s1_valid;
    input  wire [1:0] bank2_s1_kind;
    input  wire [REQ_WIDTH-1:0] bank2_s1_req_packet;
    input  wire  bank2_s2_valid;
    input  wire [1:0] bank2_s2_kind;
    input  wire [REQ_WIDTH-1:0] bank2_s2_req_packet;
    input  wire  bank2_s2_hit;
    input  wire [SNP_BUF_IDX_WIDTH-1:0] bank2_s2_snp_entry_idx;
    input  wire [LINE_ADDR_WIDTH-1:0] bank2_s2_line_addr;
    input  wire [SEAT_IDX_WIDTH-1:0] bank2_s2_seat;
    input  wire  bank2_s2_kill;
    input  wire  bank2_s2_answered;
    input  wire  bank2_s2_action_valid;
    input  wire [2:0] bank2_s2_action_code;
    input  wire [WAIT_ID_WIDTH-1:0] bank2_s2_action_wait_id;
    input  wire  bank2_s2_snp_action_valid;
    input  wire [1:0] bank2_s2_snp_action_code;
    input  wire [WAIT_ID_WIDTH-1:0] bank2_s2_snp_action_wait_id;
    input  wire  bank2_s2_train_sent;
    output wire  bank2_s2_seat_trained;
    output wire [PC_WIDTH-1:0] bank2_s2_seat_pc;
    input  wire  bank2_s3_amo_write_valid;
    input  wire  bank2_amo_lock_valid;
    input  wire  bank2_amo_lock_snoop_hold;
    input  wire [LINE_ADDR_WIDTH-1:0] bank2_amo_lock_line;
    input  wire  bank2_amo_lock_set_valid;
    input  wire  bank2_refill_token_valid;
    input  wire [MSHR_ID_WIDTH-1:0] bank2_refill_token_mshr_id;
    input  wire [LINE_ADDR_WIDTH-1:0] bank2_refill_token_line;
    input  wire  bank2_maintenance_valid;
    input  wire [INDEX_WIDTH-1:0] bank2_maintenance_set;
    input  wire [WAY_WIDTH-1:0] bank2_maintenance_way;
    input  wire  bank2_maintenance_is_flush;
    input  wire  bank2_mshr_rsp_valid;
    input  wire  bank2_nc_rsp_valid;
    input  wire [MSHR_ENTRIES-1:0] bank2_mshr_freed;
    input  wire [VC_SLOTS-1:0] bank2_vc_freed;
    input  wire  bank2_nc_freed;
    output wire  bank2_any_gnt;
    output wire [INDEX_WIDTH-1:0] bank2_gnt_set;
    output wire  bank2_gnt_refill;
    output wire  bank2_gnt_maintenance;
    output wire  bank2_r_valid;
    output wire [1:0] bank2_r_kind;
    output wire [SEAT_IDX_WIDTH-1:0] bank2_r_seat;
    output wire [REQ_WIDTH-1:0] bank2_r_req_packet;
    output wire  bank2_r_fresh_issue;
    output wire [MSHR_ID_WIDTH-1:0] bank2_r_mshr_id;
    output wire [LINE_ADDR_WIDTH-1:0] bank2_r_line_addr;
    output wire [WAY_WIDTH-1:0] bank2_r_maintenance_way;
    output wire  bank2_r_maintenance_is_flush;
    output wire  bank2_r_snp_invalidate;
    output wire [SNP_BUF_IDX_WIDTH-1:0] bank2_r_snp_entry_idx;
    output wire [TRACKER_ENTRIES-1:0] bank2_r_dependency;
    output wire  bank2_tracker_empty;
    output wire  bank2_miss_rsp_push_ok;
    input  wire [VECTOR_SLOT_IDX_WIDTH-1:0] bank2_vector_write_slot;
    output wire  bank2_vector_write_valid;
    input  wire [RSP_FREE_CNT_WIDTH-1:0] bank3_lsu_rsp_fifo_free_0;
    input  wire [RSP_FREE_CNT_WIDTH-1:0] bank3_lsu_rsp_fifo_free_1;
    input  wire [RSP_FREE_CNT_WIDTH-1:0] bank3_lsu_rsp_fifo_free_2;
    input  wire [RSP_FREE_CNT_WIDTH-1:0] bank3_lsu_rsp_fifo_free_3;
    input  wire [RSP_FREE_CNT_WIDTH-1:0] bank3_lsu_rsp_fifo_free_next_0;
    input  wire [RSP_FREE_CNT_WIDTH-1:0] bank3_lsu_rsp_fifo_free_next_1;
    input  wire [RSP_FREE_CNT_WIDTH-1:0] bank3_lsu_rsp_fifo_free_next_2;
    input  wire [RSP_FREE_CNT_WIDTH-1:0] bank3_lsu_rsp_fifo_free_next_3;
    input  wire  bank3_snp_req_valid;
    input  wire [LINE_ADDR_WIDTH-1:0] bank3_snp_req_line_addr;
    input  wire  bank3_snp_req_invalidate;
    output wire  bank3_snp_req_ready;
    input  wire [SNP_RSP_FREE_CNT_WIDTH-1:0] bank3_snp_rsp_fifo_free;
    input  wire  bank3_pf_req_valid;
    input  wire [LINE_ADDR_WIDTH-1:0] bank3_pf_req_line_addr;
    input  wire  bank3_pf_req_unique;
    output wire  bank3_pf_req_ready;
    input  wire  bank3_refill_handover_busy;
    input  wire  bank3_s1_valid;
    input  wire [1:0] bank3_s1_kind;
    input  wire [REQ_WIDTH-1:0] bank3_s1_req_packet;
    input  wire  bank3_s2_valid;
    input  wire [1:0] bank3_s2_kind;
    input  wire [REQ_WIDTH-1:0] bank3_s2_req_packet;
    input  wire  bank3_s2_hit;
    input  wire [SNP_BUF_IDX_WIDTH-1:0] bank3_s2_snp_entry_idx;
    input  wire [LINE_ADDR_WIDTH-1:0] bank3_s2_line_addr;
    input  wire [SEAT_IDX_WIDTH-1:0] bank3_s2_seat;
    input  wire  bank3_s2_kill;
    input  wire  bank3_s2_answered;
    input  wire  bank3_s2_action_valid;
    input  wire [2:0] bank3_s2_action_code;
    input  wire [WAIT_ID_WIDTH-1:0] bank3_s2_action_wait_id;
    input  wire  bank3_s2_snp_action_valid;
    input  wire [1:0] bank3_s2_snp_action_code;
    input  wire [WAIT_ID_WIDTH-1:0] bank3_s2_snp_action_wait_id;
    input  wire  bank3_s2_train_sent;
    output wire  bank3_s2_seat_trained;
    output wire [PC_WIDTH-1:0] bank3_s2_seat_pc;
    input  wire  bank3_s3_amo_write_valid;
    input  wire  bank3_amo_lock_valid;
    input  wire  bank3_amo_lock_snoop_hold;
    input  wire [LINE_ADDR_WIDTH-1:0] bank3_amo_lock_line;
    input  wire  bank3_amo_lock_set_valid;
    input  wire  bank3_refill_token_valid;
    input  wire [MSHR_ID_WIDTH-1:0] bank3_refill_token_mshr_id;
    input  wire [LINE_ADDR_WIDTH-1:0] bank3_refill_token_line;
    input  wire  bank3_maintenance_valid;
    input  wire [INDEX_WIDTH-1:0] bank3_maintenance_set;
    input  wire [WAY_WIDTH-1:0] bank3_maintenance_way;
    input  wire  bank3_maintenance_is_flush;
    input  wire  bank3_mshr_rsp_valid;
    input  wire  bank3_nc_rsp_valid;
    input  wire [MSHR_ENTRIES-1:0] bank3_mshr_freed;
    input  wire [VC_SLOTS-1:0] bank3_vc_freed;
    input  wire  bank3_nc_freed;
    output wire  bank3_any_gnt;
    output wire [INDEX_WIDTH-1:0] bank3_gnt_set;
    output wire  bank3_gnt_refill;
    output wire  bank3_gnt_maintenance;
    output wire  bank3_r_valid;
    output wire [1:0] bank3_r_kind;
    output wire [SEAT_IDX_WIDTH-1:0] bank3_r_seat;
    output wire [REQ_WIDTH-1:0] bank3_r_req_packet;
    output wire  bank3_r_fresh_issue;
    output wire [MSHR_ID_WIDTH-1:0] bank3_r_mshr_id;
    output wire [LINE_ADDR_WIDTH-1:0] bank3_r_line_addr;
    output wire [WAY_WIDTH-1:0] bank3_r_maintenance_way;
    output wire  bank3_r_maintenance_is_flush;
    output wire  bank3_r_snp_invalidate;
    output wire [SNP_BUF_IDX_WIDTH-1:0] bank3_r_snp_entry_idx;
    output wire [TRACKER_ENTRIES-1:0] bank3_r_dependency;
    output wire  bank3_tracker_empty;
    output wire  bank3_miss_rsp_push_ok;
    input  wire [VECTOR_SLOT_IDX_WIDTH-1:0] bank3_vector_write_slot;
    output wire  bank3_vector_write_valid;
    wire [BANKS*TRACKER_FREE_CNT_WIDTH-1:0] bank_tracker_free_count;
    wire [BANKS-1:0] bank_arrival_request_0;
    wire [BANKS-1:0] bank_arrival_allocated_0;
    wire [BANKS-1:0] bank_arrival_request_1;
    wire [BANKS-1:0] bank_arrival_allocated_1;
    wire [BANKS-1:0] bank_arrival_request_2;
    wire [BANKS-1:0] bank_arrival_allocated_2;
    wire [BANKS-1:0] bank_arrival_request_3;
    wire [BANKS-1:0] bank_arrival_allocated_3;
    wire [BANKS-1:0] bank_drain_request;
    wire [BANKS*REQ_WIDTH-1:0] bank_drain_packet;
    wire [BANKS*PC_WIDTH-1:0] bank_drain_pc;
    wire [BANKS*LINE_WIDTH-1:0] bank_arrival_line_data;
    wire [BANKS-1:0] bank_drain_allocated;
    l1d_port_front #(`L1D_PARAMS_PASS) u_port_front (
        .clk(clk), .rst(rst),
        .port_request_valid_0(port_request_valid_0), .port_request_packet_0(port_request_packet_0), .port_request_pc_0(port_request_pc_0), .port_stop_0(port_stop_0),
        .port_request_valid_1(port_request_valid_1), .port_request_packet_1(port_request_packet_1), .port_request_pc_1(port_request_pc_1), .port_stop_1(port_stop_1),
        .port_request_valid_2(port_request_valid_2), .port_request_packet_2(port_request_packet_2), .port_request_pc_2(port_request_pc_2), .port_stop_2(port_stop_2),
        .port_request_valid_3(port_request_valid_3), .port_request_packet_3(port_request_packet_3), .port_request_pc_3(port_request_pc_3), .port_stop_3(port_stop_3),
        .port_request_line_3(port_request_line_3), .bank_tracker_free_count(bank_tracker_free_count), .bank_vector_slot_available(bank_vector_slot_available),
        .bank_arrival_request_0(bank_arrival_request_0), .bank_arrival_allocated_0(bank_arrival_allocated_0),
        .bank_arrival_request_1(bank_arrival_request_1), .bank_arrival_allocated_1(bank_arrival_allocated_1),
        .bank_arrival_request_2(bank_arrival_request_2), .bank_arrival_allocated_2(bank_arrival_allocated_2),
        .bank_arrival_request_3(bank_arrival_request_3), .bank_arrival_allocated_3(bank_arrival_allocated_3),
        .bank_drain_request(bank_drain_request), .bank_drain_packet(bank_drain_packet), .bank_drain_pc(bank_drain_pc),
        .bank_arrival_line_data(bank_arrival_line_data), .bank_drain_allocated(bank_drain_allocated)
    );
    // cache_v7 R2: this S0-only top has no victim cache, so no slot is ever WBPEND (snoop WBPEND hold tied off)
    wire [VC_SLOTS-1:0]                 no_writeback_pending_mask;   // VC_SLOTS = 8 bits, all 0
    wire [VC_SLOTS*LINE_ADDR_WIDTH-1:0] no_slot_line_addr_flat;      // 8 x 58 bits, all 0 (not read: mask is 0)
    assign no_writeback_pending_mask = {VC_SLOTS{1'b0}};
    assign no_slot_line_addr_flat    = {(VC_SLOTS*LINE_ADDR_WIDTH){1'b0}};
    l1d_bank_s0 #(`L1D_PARAMS_PASS, .BANK_ID(0)) u_bank0_s0 (
        .clk(clk), .rst(rst),
        .arrival_request_0(bank_arrival_request_0[0]), .arrival_packet_0(port_request_packet_0), .arrival_pc_0(port_request_pc_0), .arrival_allocated_0(bank_arrival_allocated_0[0]),
        .arrival_request_1(bank_arrival_request_1[0]), .arrival_packet_1(port_request_packet_1), .arrival_pc_1(port_request_pc_1), .arrival_allocated_1(bank_arrival_allocated_1[0]),
        .arrival_request_2(bank_arrival_request_2[0]), .arrival_packet_2(port_request_packet_2), .arrival_pc_2(port_request_pc_2), .arrival_allocated_2(bank_arrival_allocated_2[0]),
        .arrival_request_3(bank_arrival_request_3[0]), .arrival_packet_3(port_request_packet_3), .arrival_pc_3(port_request_pc_3), .arrival_allocated_3(bank_arrival_allocated_3[0]),
        .drain_request(bank_drain_request[0]), .drain_packet(bank_drain_packet[0*REQ_WIDTH +: REQ_WIDTH]), .drain_pc(bank_drain_pc[0*PC_WIDTH +: PC_WIDTH]),
        .drain_allocated(bank_drain_allocated[0]), .tracker_free_cnt(bank_tracker_free_count[0*TRACKER_FREE_CNT_WIDTH +: TRACKER_FREE_CNT_WIDTH]),
        .vector_slot_available(bank_vector_slot_available[0]),
        .lsu_response_fifo_free_0(bank0_lsu_rsp_fifo_free_0),
        .lsu_response_fifo_free_1(bank0_lsu_rsp_fifo_free_1),
        .lsu_response_fifo_free_2(bank0_lsu_rsp_fifo_free_2),
        .lsu_response_fifo_free_3(bank0_lsu_rsp_fifo_free_3),
        .lsu_response_fifo_free_next_0(bank0_lsu_rsp_fifo_free_next_0),
        .lsu_response_fifo_free_next_1(bank0_lsu_rsp_fifo_free_next_1),
        .lsu_response_fifo_free_next_2(bank0_lsu_rsp_fifo_free_next_2),
        .lsu_response_fifo_free_next_3(bank0_lsu_rsp_fifo_free_next_3),
        .snoop_request_valid(bank0_snp_req_valid),
        .snoop_request_line_addr(bank0_snp_req_line_addr),
        .snoop_request_invalidate(bank0_snp_req_invalidate),
        .snoop_request_ready(bank0_snp_req_ready),
        .snoop_response_fifo_free(bank0_snp_rsp_fifo_free),
        .prefetch_request_valid(bank0_pf_req_valid),
        .prefetch_request_line_addr(bank0_pf_req_line_addr),
        .prefetch_request_unique(bank0_pf_req_unique),
        .prefetch_request_ready(bank0_pf_req_ready),
        .refill_handover_busy(bank0_refill_handover_busy),
        .s1_valid(bank0_s1_valid),
        .s1_kind(bank0_s1_kind),
        .s1_req(bank0_s1_req_packet),
        .s2_valid(bank0_s2_valid),
        .s2_kind(bank0_s2_kind),
        .s2_req(bank0_s2_req_packet),
        .s2_hit(bank0_s2_hit),
        .s2_snp_id(bank0_s2_snp_entry_idx),
        .s2_line_addr(bank0_s2_line_addr),
        .s2_seat(bank0_s2_seat),
        .s2_kill(bank0_s2_kill),
        .s2_answered(bank0_s2_answered),
        .s2_action_valid(bank0_s2_action_valid),
        .s2_action_code(bank0_s2_action_code),
        .s2_action_wait_id(bank0_s2_action_wait_id),
        .snp_action_valid(bank0_s2_snp_action_valid),
        .snp_action_code(bank0_s2_snp_action_code),
        .snp_action_wait_id(bank0_s2_snp_action_wait_id),
        .s2_train_sent(bank0_s2_train_sent),
        .s2_seat_trained(bank0_s2_seat_trained),
        .s2_seat_pc(bank0_s2_seat_pc),
        .s3_amo_valid(bank0_s3_amo_write_valid),
        .amo_lock_valid(bank0_amo_lock_valid),
        .amo_lock_snoop_hold(bank0_amo_lock_snoop_hold),
        .amo_lock_line(bank0_amo_lock_line),
        .s2_amo_read_completed(bank0_amo_lock_set_valid),
        .refill_token_valid(bank0_refill_token_valid),
        .refill_token_mshr_id(bank0_refill_token_mshr_id),
        .refill_token_line_addr(bank0_refill_token_line),
        .maintenance_token_valid(bank0_maintenance_valid),
        .maintenance_token_set(bank0_maintenance_set),
        .maintenance_token_way(bank0_maintenance_way),
        .maintenance_token_is_flush(bank0_maintenance_is_flush),
        .mshr_rsp_valid(bank0_mshr_rsp_valid),
        .nc_rsp_valid(bank0_nc_rsp_valid),
        .mshr_freed(bank0_mshr_freed),
        .vc_freed(bank0_vc_freed), .vc_writeback_pending_mask(no_writeback_pending_mask), .vc_slot_line_addr_flat(no_slot_line_addr_flat),
        .nc_freed(bank0_nc_freed),
        .sram_read_en(bank0_any_gnt),
        .sram_read_set(bank0_gnt_set),
        .refill_token_gnt(bank0_gnt_refill),
        .maintenance_token_gnt(bank0_gnt_maintenance),
        .r_valid(bank0_r_valid),
        .r_kind(bank0_r_kind),
        .r_seat(bank0_r_seat),
        .r_req(bank0_r_req_packet),
        .r_fresh_issue(bank0_r_fresh_issue),
        .r_mshr_id(bank0_r_mshr_id),
        .r_line_addr(bank0_r_line_addr),
        .r_maintenance_way(bank0_r_maintenance_way),
        .r_maintenance_is_flush(bank0_r_maintenance_is_flush),
        .r_snp_inv(bank0_r_snp_invalidate),
        .r_snp_id(bank0_r_snp_entry_idx),
        .r_seat_dependencies(bank0_r_dependency),
        .tracker_empty(bank0_tracker_empty),
        .miss_rsp_push_ok(bank0_miss_rsp_push_ok),
        .own_response_push_port({LSU_PORTS{1'b0}}),   // not read by l1d_bank_s0 since CB-2a; no S3 in this S0-only top: tied to 0, LSU_PORTS = 4 bits
        .vector_write_slot(bank0_vector_write_slot),
        .vector_write_valid(bank0_vector_write_valid)
    );
    l1d_bank_s0 #(`L1D_PARAMS_PASS, .BANK_ID(1)) u_bank1_s0 (
        .clk(clk), .rst(rst),
        .arrival_request_0(bank_arrival_request_0[1]), .arrival_packet_0(port_request_packet_0), .arrival_pc_0(port_request_pc_0), .arrival_allocated_0(bank_arrival_allocated_0[1]),
        .arrival_request_1(bank_arrival_request_1[1]), .arrival_packet_1(port_request_packet_1), .arrival_pc_1(port_request_pc_1), .arrival_allocated_1(bank_arrival_allocated_1[1]),
        .arrival_request_2(bank_arrival_request_2[1]), .arrival_packet_2(port_request_packet_2), .arrival_pc_2(port_request_pc_2), .arrival_allocated_2(bank_arrival_allocated_2[1]),
        .arrival_request_3(bank_arrival_request_3[1]), .arrival_packet_3(port_request_packet_3), .arrival_pc_3(port_request_pc_3), .arrival_allocated_3(bank_arrival_allocated_3[1]),
        .drain_request(bank_drain_request[1]), .drain_packet(bank_drain_packet[1*REQ_WIDTH +: REQ_WIDTH]), .drain_pc(bank_drain_pc[1*PC_WIDTH +: PC_WIDTH]),
        .drain_allocated(bank_drain_allocated[1]), .tracker_free_cnt(bank_tracker_free_count[1*TRACKER_FREE_CNT_WIDTH +: TRACKER_FREE_CNT_WIDTH]),
        .vector_slot_available(bank_vector_slot_available[1]),
        .lsu_response_fifo_free_0(bank1_lsu_rsp_fifo_free_0),
        .lsu_response_fifo_free_1(bank1_lsu_rsp_fifo_free_1),
        .lsu_response_fifo_free_2(bank1_lsu_rsp_fifo_free_2),
        .lsu_response_fifo_free_3(bank1_lsu_rsp_fifo_free_3),
        .lsu_response_fifo_free_next_0(bank1_lsu_rsp_fifo_free_next_0),
        .lsu_response_fifo_free_next_1(bank1_lsu_rsp_fifo_free_next_1),
        .lsu_response_fifo_free_next_2(bank1_lsu_rsp_fifo_free_next_2),
        .lsu_response_fifo_free_next_3(bank1_lsu_rsp_fifo_free_next_3),
        .snoop_request_valid(bank1_snp_req_valid),
        .snoop_request_line_addr(bank1_snp_req_line_addr),
        .snoop_request_invalidate(bank1_snp_req_invalidate),
        .snoop_request_ready(bank1_snp_req_ready),
        .snoop_response_fifo_free(bank1_snp_rsp_fifo_free),
        .prefetch_request_valid(bank1_pf_req_valid),
        .prefetch_request_line_addr(bank1_pf_req_line_addr),
        .prefetch_request_unique(bank1_pf_req_unique),
        .prefetch_request_ready(bank1_pf_req_ready),
        .refill_handover_busy(bank1_refill_handover_busy),
        .s1_valid(bank1_s1_valid),
        .s1_kind(bank1_s1_kind),
        .s1_req(bank1_s1_req_packet),
        .s2_valid(bank1_s2_valid),
        .s2_kind(bank1_s2_kind),
        .s2_req(bank1_s2_req_packet),
        .s2_hit(bank1_s2_hit),
        .s2_snp_id(bank1_s2_snp_entry_idx),
        .s2_line_addr(bank1_s2_line_addr),
        .s2_seat(bank1_s2_seat),
        .s2_kill(bank1_s2_kill),
        .s2_answered(bank1_s2_answered),
        .s2_action_valid(bank1_s2_action_valid),
        .s2_action_code(bank1_s2_action_code),
        .s2_action_wait_id(bank1_s2_action_wait_id),
        .snp_action_valid(bank1_s2_snp_action_valid),
        .snp_action_code(bank1_s2_snp_action_code),
        .snp_action_wait_id(bank1_s2_snp_action_wait_id),
        .s2_train_sent(bank1_s2_train_sent),
        .s2_seat_trained(bank1_s2_seat_trained),
        .s2_seat_pc(bank1_s2_seat_pc),
        .s3_amo_valid(bank1_s3_amo_write_valid),
        .amo_lock_valid(bank1_amo_lock_valid),
        .amo_lock_snoop_hold(bank1_amo_lock_snoop_hold),
        .amo_lock_line(bank1_amo_lock_line),
        .s2_amo_read_completed(bank1_amo_lock_set_valid),
        .refill_token_valid(bank1_refill_token_valid),
        .refill_token_mshr_id(bank1_refill_token_mshr_id),
        .refill_token_line_addr(bank1_refill_token_line),
        .maintenance_token_valid(bank1_maintenance_valid),
        .maintenance_token_set(bank1_maintenance_set),
        .maintenance_token_way(bank1_maintenance_way),
        .maintenance_token_is_flush(bank1_maintenance_is_flush),
        .mshr_rsp_valid(bank1_mshr_rsp_valid),
        .nc_rsp_valid(bank1_nc_rsp_valid),
        .mshr_freed(bank1_mshr_freed),
        .vc_freed(bank1_vc_freed), .vc_writeback_pending_mask(no_writeback_pending_mask), .vc_slot_line_addr_flat(no_slot_line_addr_flat),
        .nc_freed(bank1_nc_freed),
        .sram_read_en(bank1_any_gnt),
        .sram_read_set(bank1_gnt_set),
        .refill_token_gnt(bank1_gnt_refill),
        .maintenance_token_gnt(bank1_gnt_maintenance),
        .r_valid(bank1_r_valid),
        .r_kind(bank1_r_kind),
        .r_seat(bank1_r_seat),
        .r_req(bank1_r_req_packet),
        .r_fresh_issue(bank1_r_fresh_issue),
        .r_mshr_id(bank1_r_mshr_id),
        .r_line_addr(bank1_r_line_addr),
        .r_maintenance_way(bank1_r_maintenance_way),
        .r_maintenance_is_flush(bank1_r_maintenance_is_flush),
        .r_snp_inv(bank1_r_snp_invalidate),
        .r_snp_id(bank1_r_snp_entry_idx),
        .r_seat_dependencies(bank1_r_dependency),
        .tracker_empty(bank1_tracker_empty),
        .miss_rsp_push_ok(bank1_miss_rsp_push_ok),
        .own_response_push_port({LSU_PORTS{1'b0}}),   // not read by l1d_bank_s0 since CB-2a; no S3 in this S0-only top: tied to 0, LSU_PORTS = 4 bits
        .vector_write_slot(bank1_vector_write_slot),
        .vector_write_valid(bank1_vector_write_valid)
    );
    l1d_bank_s0 #(`L1D_PARAMS_PASS, .BANK_ID(2)) u_bank2_s0 (
        .clk(clk), .rst(rst),
        .arrival_request_0(bank_arrival_request_0[2]), .arrival_packet_0(port_request_packet_0), .arrival_pc_0(port_request_pc_0), .arrival_allocated_0(bank_arrival_allocated_0[2]),
        .arrival_request_1(bank_arrival_request_1[2]), .arrival_packet_1(port_request_packet_1), .arrival_pc_1(port_request_pc_1), .arrival_allocated_1(bank_arrival_allocated_1[2]),
        .arrival_request_2(bank_arrival_request_2[2]), .arrival_packet_2(port_request_packet_2), .arrival_pc_2(port_request_pc_2), .arrival_allocated_2(bank_arrival_allocated_2[2]),
        .arrival_request_3(bank_arrival_request_3[2]), .arrival_packet_3(port_request_packet_3), .arrival_pc_3(port_request_pc_3), .arrival_allocated_3(bank_arrival_allocated_3[2]),
        .drain_request(bank_drain_request[2]), .drain_packet(bank_drain_packet[2*REQ_WIDTH +: REQ_WIDTH]), .drain_pc(bank_drain_pc[2*PC_WIDTH +: PC_WIDTH]),
        .drain_allocated(bank_drain_allocated[2]), .tracker_free_cnt(bank_tracker_free_count[2*TRACKER_FREE_CNT_WIDTH +: TRACKER_FREE_CNT_WIDTH]),
        .vector_slot_available(bank_vector_slot_available[2]),
        .lsu_response_fifo_free_0(bank2_lsu_rsp_fifo_free_0),
        .lsu_response_fifo_free_1(bank2_lsu_rsp_fifo_free_1),
        .lsu_response_fifo_free_2(bank2_lsu_rsp_fifo_free_2),
        .lsu_response_fifo_free_3(bank2_lsu_rsp_fifo_free_3),
        .lsu_response_fifo_free_next_0(bank2_lsu_rsp_fifo_free_next_0),
        .lsu_response_fifo_free_next_1(bank2_lsu_rsp_fifo_free_next_1),
        .lsu_response_fifo_free_next_2(bank2_lsu_rsp_fifo_free_next_2),
        .lsu_response_fifo_free_next_3(bank2_lsu_rsp_fifo_free_next_3),
        .snoop_request_valid(bank2_snp_req_valid),
        .snoop_request_line_addr(bank2_snp_req_line_addr),
        .snoop_request_invalidate(bank2_snp_req_invalidate),
        .snoop_request_ready(bank2_snp_req_ready),
        .snoop_response_fifo_free(bank2_snp_rsp_fifo_free),
        .prefetch_request_valid(bank2_pf_req_valid),
        .prefetch_request_line_addr(bank2_pf_req_line_addr),
        .prefetch_request_unique(bank2_pf_req_unique),
        .prefetch_request_ready(bank2_pf_req_ready),
        .refill_handover_busy(bank2_refill_handover_busy),
        .s1_valid(bank2_s1_valid),
        .s1_kind(bank2_s1_kind),
        .s1_req(bank2_s1_req_packet),
        .s2_valid(bank2_s2_valid),
        .s2_kind(bank2_s2_kind),
        .s2_req(bank2_s2_req_packet),
        .s2_hit(bank2_s2_hit),
        .s2_snp_id(bank2_s2_snp_entry_idx),
        .s2_line_addr(bank2_s2_line_addr),
        .s2_seat(bank2_s2_seat),
        .s2_kill(bank2_s2_kill),
        .s2_answered(bank2_s2_answered),
        .s2_action_valid(bank2_s2_action_valid),
        .s2_action_code(bank2_s2_action_code),
        .s2_action_wait_id(bank2_s2_action_wait_id),
        .snp_action_valid(bank2_s2_snp_action_valid),
        .snp_action_code(bank2_s2_snp_action_code),
        .snp_action_wait_id(bank2_s2_snp_action_wait_id),
        .s2_train_sent(bank2_s2_train_sent),
        .s2_seat_trained(bank2_s2_seat_trained),
        .s2_seat_pc(bank2_s2_seat_pc),
        .s3_amo_valid(bank2_s3_amo_write_valid),
        .amo_lock_valid(bank2_amo_lock_valid),
        .amo_lock_snoop_hold(bank2_amo_lock_snoop_hold),
        .amo_lock_line(bank2_amo_lock_line),
        .s2_amo_read_completed(bank2_amo_lock_set_valid),
        .refill_token_valid(bank2_refill_token_valid),
        .refill_token_mshr_id(bank2_refill_token_mshr_id),
        .refill_token_line_addr(bank2_refill_token_line),
        .maintenance_token_valid(bank2_maintenance_valid),
        .maintenance_token_set(bank2_maintenance_set),
        .maintenance_token_way(bank2_maintenance_way),
        .maintenance_token_is_flush(bank2_maintenance_is_flush),
        .mshr_rsp_valid(bank2_mshr_rsp_valid),
        .nc_rsp_valid(bank2_nc_rsp_valid),
        .mshr_freed(bank2_mshr_freed),
        .vc_freed(bank2_vc_freed), .vc_writeback_pending_mask(no_writeback_pending_mask), .vc_slot_line_addr_flat(no_slot_line_addr_flat),
        .nc_freed(bank2_nc_freed),
        .sram_read_en(bank2_any_gnt),
        .sram_read_set(bank2_gnt_set),
        .refill_token_gnt(bank2_gnt_refill),
        .maintenance_token_gnt(bank2_gnt_maintenance),
        .r_valid(bank2_r_valid),
        .r_kind(bank2_r_kind),
        .r_seat(bank2_r_seat),
        .r_req(bank2_r_req_packet),
        .r_fresh_issue(bank2_r_fresh_issue),
        .r_mshr_id(bank2_r_mshr_id),
        .r_line_addr(bank2_r_line_addr),
        .r_maintenance_way(bank2_r_maintenance_way),
        .r_maintenance_is_flush(bank2_r_maintenance_is_flush),
        .r_snp_inv(bank2_r_snp_invalidate),
        .r_snp_id(bank2_r_snp_entry_idx),
        .r_seat_dependencies(bank2_r_dependency),
        .tracker_empty(bank2_tracker_empty),
        .miss_rsp_push_ok(bank2_miss_rsp_push_ok),
        .own_response_push_port({LSU_PORTS{1'b0}}),   // not read by l1d_bank_s0 since CB-2a; no S3 in this S0-only top: tied to 0, LSU_PORTS = 4 bits
        .vector_write_slot(bank2_vector_write_slot),
        .vector_write_valid(bank2_vector_write_valid)
    );
    l1d_bank_s0 #(`L1D_PARAMS_PASS, .BANK_ID(3)) u_bank3_s0 (
        .clk(clk), .rst(rst),
        .arrival_request_0(bank_arrival_request_0[3]), .arrival_packet_0(port_request_packet_0), .arrival_pc_0(port_request_pc_0), .arrival_allocated_0(bank_arrival_allocated_0[3]),
        .arrival_request_1(bank_arrival_request_1[3]), .arrival_packet_1(port_request_packet_1), .arrival_pc_1(port_request_pc_1), .arrival_allocated_1(bank_arrival_allocated_1[3]),
        .arrival_request_2(bank_arrival_request_2[3]), .arrival_packet_2(port_request_packet_2), .arrival_pc_2(port_request_pc_2), .arrival_allocated_2(bank_arrival_allocated_2[3]),
        .arrival_request_3(bank_arrival_request_3[3]), .arrival_packet_3(port_request_packet_3), .arrival_pc_3(port_request_pc_3), .arrival_allocated_3(bank_arrival_allocated_3[3]),
        .drain_request(bank_drain_request[3]), .drain_packet(bank_drain_packet[3*REQ_WIDTH +: REQ_WIDTH]), .drain_pc(bank_drain_pc[3*PC_WIDTH +: PC_WIDTH]),
        .drain_allocated(bank_drain_allocated[3]), .tracker_free_cnt(bank_tracker_free_count[3*TRACKER_FREE_CNT_WIDTH +: TRACKER_FREE_CNT_WIDTH]),
        .vector_slot_available(bank_vector_slot_available[3]),
        .lsu_response_fifo_free_0(bank3_lsu_rsp_fifo_free_0),
        .lsu_response_fifo_free_1(bank3_lsu_rsp_fifo_free_1),
        .lsu_response_fifo_free_2(bank3_lsu_rsp_fifo_free_2),
        .lsu_response_fifo_free_3(bank3_lsu_rsp_fifo_free_3),
        .lsu_response_fifo_free_next_0(bank3_lsu_rsp_fifo_free_next_0),
        .lsu_response_fifo_free_next_1(bank3_lsu_rsp_fifo_free_next_1),
        .lsu_response_fifo_free_next_2(bank3_lsu_rsp_fifo_free_next_2),
        .lsu_response_fifo_free_next_3(bank3_lsu_rsp_fifo_free_next_3),
        .snoop_request_valid(bank3_snp_req_valid),
        .snoop_request_line_addr(bank3_snp_req_line_addr),
        .snoop_request_invalidate(bank3_snp_req_invalidate),
        .snoop_request_ready(bank3_snp_req_ready),
        .snoop_response_fifo_free(bank3_snp_rsp_fifo_free),
        .prefetch_request_valid(bank3_pf_req_valid),
        .prefetch_request_line_addr(bank3_pf_req_line_addr),
        .prefetch_request_unique(bank3_pf_req_unique),
        .prefetch_request_ready(bank3_pf_req_ready),
        .refill_handover_busy(bank3_refill_handover_busy),
        .s1_valid(bank3_s1_valid),
        .s1_kind(bank3_s1_kind),
        .s1_req(bank3_s1_req_packet),
        .s2_valid(bank3_s2_valid),
        .s2_kind(bank3_s2_kind),
        .s2_req(bank3_s2_req_packet),
        .s2_hit(bank3_s2_hit),
        .s2_snp_id(bank3_s2_snp_entry_idx),
        .s2_line_addr(bank3_s2_line_addr),
        .s2_seat(bank3_s2_seat),
        .s2_kill(bank3_s2_kill),
        .s2_answered(bank3_s2_answered),
        .s2_action_valid(bank3_s2_action_valid),
        .s2_action_code(bank3_s2_action_code),
        .s2_action_wait_id(bank3_s2_action_wait_id),
        .snp_action_valid(bank3_s2_snp_action_valid),
        .snp_action_code(bank3_s2_snp_action_code),
        .snp_action_wait_id(bank3_s2_snp_action_wait_id),
        .s2_train_sent(bank3_s2_train_sent),
        .s2_seat_trained(bank3_s2_seat_trained),
        .s2_seat_pc(bank3_s2_seat_pc),
        .s3_amo_valid(bank3_s3_amo_write_valid),
        .amo_lock_valid(bank3_amo_lock_valid),
        .amo_lock_snoop_hold(bank3_amo_lock_snoop_hold),
        .amo_lock_line(bank3_amo_lock_line),
        .s2_amo_read_completed(bank3_amo_lock_set_valid),
        .refill_token_valid(bank3_refill_token_valid),
        .refill_token_mshr_id(bank3_refill_token_mshr_id),
        .refill_token_line_addr(bank3_refill_token_line),
        .maintenance_token_valid(bank3_maintenance_valid),
        .maintenance_token_set(bank3_maintenance_set),
        .maintenance_token_way(bank3_maintenance_way),
        .maintenance_token_is_flush(bank3_maintenance_is_flush),
        .mshr_rsp_valid(bank3_mshr_rsp_valid),
        .nc_rsp_valid(bank3_nc_rsp_valid),
        .mshr_freed(bank3_mshr_freed),
        .vc_freed(bank3_vc_freed), .vc_writeback_pending_mask(no_writeback_pending_mask), .vc_slot_line_addr_flat(no_slot_line_addr_flat),
        .nc_freed(bank3_nc_freed),
        .sram_read_en(bank3_any_gnt),
        .sram_read_set(bank3_gnt_set),
        .refill_token_gnt(bank3_gnt_refill),
        .maintenance_token_gnt(bank3_gnt_maintenance),
        .r_valid(bank3_r_valid),
        .r_kind(bank3_r_kind),
        .r_seat(bank3_r_seat),
        .r_req(bank3_r_req_packet),
        .r_fresh_issue(bank3_r_fresh_issue),
        .r_mshr_id(bank3_r_mshr_id),
        .r_line_addr(bank3_r_line_addr),
        .r_maintenance_way(bank3_r_maintenance_way),
        .r_maintenance_is_flush(bank3_r_maintenance_is_flush),
        .r_snp_inv(bank3_r_snp_invalidate),
        .r_snp_id(bank3_r_snp_entry_idx),
        .r_seat_dependencies(bank3_r_dependency),
        .tracker_empty(bank3_tracker_empty),
        .miss_rsp_push_ok(bank3_miss_rsp_push_ok),
        .own_response_push_port({LSU_PORTS{1'b0}}),   // not read by l1d_bank_s0 since CB-2a; no S3 in this S0-only top: tied to 0, LSU_PORTS = 4 bits
        .vector_write_slot(bank3_vector_write_slot),
        .vector_write_valid(bank3_vector_write_valid)
    );
endmodule
