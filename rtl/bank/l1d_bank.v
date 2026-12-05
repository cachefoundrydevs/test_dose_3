`default_nettype none
`include "l1d_defines.vh"
module l1d_bank #(`L1D_PARAMS, parameter BANK_ID = 0) (
    clk, rst,
    arrival_request_0, arrival_request_1, arrival_request_2, arrival_request_3,
    arrival_packet_0, arrival_packet_1, arrival_packet_2, arrival_packet_3,
    arrival_pc_0, arrival_pc_1, arrival_pc_2, arrival_pc_3,
    drain_request, drain_packet, drain_pc,
    arrival_allocated_0, arrival_allocated_1, arrival_allocated_2, arrival_allocated_3, drain_allocated,
    tracker_free_cnt, vector_slot_available,
    lsu_request_line_data,
    lsu_response_valid, lsu_response_packet, lsu_response_line_data,
    lsu_response_fifo_free_0, lsu_response_fifo_free_1, lsu_response_fifo_free_2, lsu_response_fifo_free_3,
    lsu_response_fifo_free_next_0, lsu_response_fifo_free_next_1, lsu_response_fifo_free_next_2, lsu_response_fifo_free_next_3,
    snoop_request_valid, snoop_request_line_addr, snoop_request_invalidate, snoop_request_ready,
    snoop_response_valid, snoop_response_packet, snoop_response_fifo_free,
    prefetch_request_valid, prefetch_request_line_addr, prefetch_request_unique, prefetch_request_ready,
    axi_read_req_valid, axi_read_req_ready, axi_read_req_addr, axi_read_req_burst_len, axi_read_req_size, axi_read_req_sub_id, axi_read_req_non_cacheable, axi_read_req_unique,
    axi_read_data_valid, axi_read_data_sub_id, axi_read_data_non_cacheable, axi_read_data, axi_read_data_last, axi_read_data_error, axi_read_data_shared, axi_read_data_dirty,
    axi_write_req_valid, axi_write_req_ready, axi_write_req_addr, axi_write_req_burst_len, axi_write_req_size, axi_write_req_sub_id, axi_write_req_non_cacheable, axi_write_req_data, axi_write_req_strobe,
    axi_write_rsp_valid, axi_write_rsp_sub_id, axi_write_rsp_non_cacheable, axi_write_rsp_error,
    refill_handover_busy,
    maintenance_start, maintenance_is_flush, maintenance_done,
    amo_lock_timeout_pulse,
    reservation_event_pulse, other_bank_reservation_event,
    train_valid, train_port, train_pc, train_addr, train_triple_offset, train_is_store, train_miss, train_pf_hit, train_no_train,
    evict_valid, evict_line_addr,
    pf_feedback_valid, pf_feedback_line_addr, pf_feedback_result,
    ecc_correctable, ecc_uncorrectable
);
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"
    localparam TRAIN_TRIPLE_WIDTH = $clog2(`L1D_PF_PAGE_BYTES) + 2;
    localparam S2_WAY_COPIES = GRANULES + 4;
    localparam S2_LIVE_COPIES = GRANULES + 2;
    localparam STORED_CHECK_WIDTH = WAYS * GRANULES * (DATA_HAMMING_WIDTH + 1);
    localparam SCRUB_CHECK_WIDTH  = GRANULES * (DATA_HAMMING_WIDTH + 1);
    input  wire                     clk;
    input  wire                     rst;
    input  wire                     arrival_request_0;
    input  wire                     arrival_request_1;
    input  wire                     arrival_request_2;
    input  wire                     arrival_request_3;
    input  wire [REQ_WIDTH-1:0]         arrival_packet_0;
    input  wire [REQ_WIDTH-1:0]         arrival_packet_1;
    input  wire [REQ_WIDTH-1:0]         arrival_packet_2;
    input  wire [REQ_WIDTH-1:0]         arrival_packet_3;
    input  wire [PC_WIDTH-1:0]          arrival_pc_0;
    input  wire [PC_WIDTH-1:0]          arrival_pc_1;
    input  wire [PC_WIDTH-1:0]          arrival_pc_2;
    input  wire [PC_WIDTH-1:0]          arrival_pc_3;
    input  wire                     drain_request;
    input  wire [REQ_WIDTH-1:0]         drain_packet;
    input  wire [PC_WIDTH-1:0]          drain_pc;
    output wire                     arrival_allocated_0;
    output wire                     arrival_allocated_1;
    output wire                     arrival_allocated_2;
    output wire                     arrival_allocated_3;
    output wire                     drain_allocated;
    output wire [TRACKER_FREE_CNT_WIDTH-1:0]     tracker_free_cnt;
    output wire                     vector_slot_available;
    input  wire [LINE_WIDTH-1:0]        lsu_request_line_data;
    output wire                     lsu_response_valid;
    output wire [RSP_WIDTH-1:0]        lsu_response_packet;
    output wire [LINE_WIDTH-1:0]        lsu_response_line_data;
    input  wire [RSP_FREE_CNT_WIDTH-1:0]        lsu_response_fifo_free_0;
    input  wire [RSP_FREE_CNT_WIDTH-1:0]        lsu_response_fifo_free_1;
    input  wire [RSP_FREE_CNT_WIDTH-1:0]        lsu_response_fifo_free_2;
    input  wire [RSP_FREE_CNT_WIDTH-1:0]        lsu_response_fifo_free_3;
    input  wire [RSP_FREE_CNT_WIDTH-1:0]        lsu_response_fifo_free_next_0;
    input  wire [RSP_FREE_CNT_WIDTH-1:0]        lsu_response_fifo_free_next_1;
    input  wire [RSP_FREE_CNT_WIDTH-1:0]        lsu_response_fifo_free_next_2;
    input  wire [RSP_FREE_CNT_WIDTH-1:0]        lsu_response_fifo_free_next_3;
    output wire                     reservation_event_pulse;
    input  wire                     other_bank_reservation_event;
    input  wire                     snoop_request_valid;
    input  wire [LINE_ADDR_WIDTH-1:0]   snoop_request_line_addr;
    input  wire                     snoop_request_invalidate;
    output wire                     snoop_request_ready;
    output wire                     snoop_response_valid;
    output wire [SNP_RSP_WIDTH-1:0]        snoop_response_packet;
    input  wire [SNP_RSP_FREE_CNT_WIDTH-1:0]    snoop_response_fifo_free;
    input  wire                     prefetch_request_valid;
    input  wire [LINE_ADDR_WIDTH-1:0]   prefetch_request_line_addr;
    input  wire                     prefetch_request_unique;
    output wire                     prefetch_request_ready;
    output wire                     axi_read_req_valid;
    input  wire                     axi_read_req_ready;
    output wire [AXI_ADDR_WIDTH-1:0]    axi_read_req_addr;
    output wire [7:0]               axi_read_req_burst_len;
    output wire [2:0]               axi_read_req_size;
    output wire [AXI_SUB_ID_WIDTH-1:0]   axi_read_req_sub_id;
    output wire                     axi_read_req_non_cacheable;
    output wire                     axi_read_req_unique;
    input  wire                     axi_read_data_valid;
    input  wire [AXI_SUB_ID_WIDTH-1:0]   axi_read_data_sub_id;
    input  wire                     axi_read_data_non_cacheable;
    input  wire [AXI_DATA_WIDTH-1:0]    axi_read_data;
    input  wire                     axi_read_data_last;
    input  wire                     axi_read_data_error;
    input  wire                     axi_read_data_shared;
    input  wire                     axi_read_data_dirty;
    input  wire                     refill_handover_busy;
    output wire                     axi_write_req_valid;
    input  wire                     axi_write_req_ready;
    output wire [AXI_ADDR_WIDTH-1:0]    axi_write_req_addr;
    output wire [7:0]               axi_write_req_burst_len;
    output wire [2:0]               axi_write_req_size;
    output wire [AXI_SUB_ID_WIDTH-1:0]   axi_write_req_sub_id;
    output wire                     axi_write_req_non_cacheable;
    output wire [LINE_WIDTH-1:0]        axi_write_req_data;
    output wire [AXI_STROBE_WIDTH-1:0]    axi_write_req_strobe;
    input  wire                     axi_write_rsp_valid;
    input  wire [AXI_SUB_ID_WIDTH-1:0]   axi_write_rsp_sub_id;
    input  wire                     axi_write_rsp_non_cacheable;
    input  wire                     axi_write_rsp_error;
    input  wire                     maintenance_start;
    input  wire                     maintenance_is_flush;
    output wire                     maintenance_done;
    output wire                     amo_lock_timeout_pulse;
    output wire                     train_valid;
    output wire [PORT_IDX_WIDTH-1:0]        train_port;
    output wire [PC_WIDTH-1:0]          train_pc;
    output wire [ADDR_WIDTH-1:0]        train_addr;
    output wire [TRAIN_TRIPLE_WIDTH-1:0] train_triple_offset;
    output wire                     train_is_store;
    output wire                     train_miss;
    output wire                     train_pf_hit;
    output wire                     train_no_train;
    output wire                     evict_valid;
    output wire [LINE_ADDR_WIDTH-1:0]   evict_line_addr;
    output wire                     pf_feedback_valid;
    output wire [LINE_ADDR_WIDTH-1:0]   pf_feedback_line_addr;
    output wire [1:0]               pf_feedback_result;
    output wire                     ecc_correctable;
    output wire                     ecc_uncorrectable;
    wire                    sram_read_en;
    wire [INDEX_WIDTH-1:0]      sram_read_set;
    wire                    refill_token_gnt, maintenance_token_gnt;
    wire                    r_valid;
    wire [1:0]              r_kind;
    wire [SEAT_IDX_WIDTH-1:0]       r_seat;
    wire [REQ_WIDTH-1:0]        r_req;
    wire                    r_fresh_issue;
    wire [MSHR_ID_WIDTH-1:0]    r_mshr_id;
    wire [LINE_ADDR_WIDTH-1:0]  r_line_addr;
    wire [WAY_WIDTH-1:0]        r_maintenance_way;
    wire                    r_maintenance_is_flush;
    wire                    r_snp_inv;
    wire [SNP_BUF_IDX_WIDTH-1:0]     r_snp_id;
    wire [TRACKER_ENTRIES-1:0]  r_seat_dependencies;
    wire                    tracker_empty;
    wire                    miss_rsp_push_ok;
    wire [LSU_PORTS-1:0]    own_response_push_port;
    wire                    s2_seat_trained;
    wire [PC_WIDTH-1:0]         s2_seat_pc;
    wire                    s1_valid;
    wire [1:0]              s1_kind;
    wire [SEAT_IDX_WIDTH-1:0]       s1_seat;
    wire [REQ_WIDTH-1:0]        s1_req;
    wire [MSHR_ID_WIDTH-1:0]    s1_mshr_id;
    wire [LINE_ADDR_WIDTH-1:0]  s1_line_addr;
    wire [WAY_WIDTH-1:0]        s1_maintenance_way;
    wire                    s1_maintenance_is_flush;
    wire                    s1_snp_inv;
    wire [SNP_BUF_IDX_WIDTH-1:0]     s1_snp_id;
    wire                    s1_kill;
    wire [WAYS*CODED_TAG_WIDTH-1:0] s1_coded_tags;
    wire [WAYS*CODED_LINE_WIDTH-1:0] s1_coded_lines;
    wire [LINE_BYTES-1:0]           s1_store_byte_en;
    wire                    refill_held;
    wire                    reservation_clear_valid;
    wire [LINE_ADDR_WIDTH-1:0]  reservation_clear_line;
    wire                    clear_line_is_s2_line;
    wire                    clear_line_is_reservation;
    wire [S2_WAY_COPIES*WAYS-1:0]    s2_way_onehot_copy;
    wire [GRANULES*MSHR_ENTRIES-1:0] s2_mshr_id_onehot_copy;
    wire [KIND_SNOOP:KIND_LSU]             s2_kind_onehot_copy;
    wire [S2_LIVE_COPIES-1:0]        s2_live_copy;
    wire                    s2_valid;
    wire [1:0]              s2_kind;
    wire [SEAT_IDX_WIDTH-1:0]       s2_seat;
    wire [REQ_WIDTH-1:0]        s2_req;
    wire [$clog2(`L1D_PF_PAGE_BYTES)-1:0] s2_addr_adder_n;
    wire [OFFSET_WIDTH-1:0]     s2_addr_lane_n;
    wire [MSHR_ID_WIDTH-1:0]    s2_mshr_id;
    wire [LINE_ADDR_WIDTH-1:0]  s2_line_addr;
    wire                    s2_snp_inv;
    wire [SNP_BUF_IDX_WIDTH-1:0]     s2_snp_id;
    wire                    s2_hit;
    wire                    s2_sc_fail;
    wire                    s2_snp_hit;
    wire                    s2_snp_hands_data;
    wire [WAY_WIDTH-1:0]        s2_way;
    wire                    s2_token_held;
    wire                    s2_refill_is_swap;
    wire                    s2_kill;
    wire [WAYS*WRITE_DATA_WIDTH-1:0] s2_load_words;
    wire [WAYS*LINE_WIDTH-1:0]  s2_lines;
    wire [WAYS*TAG_WIDTH-1:0]   s2_tags;
    wire [LINE_BYTES-1:0]   s2_store_byte_en;
    wire [LINE_WIDTH-1:0]       s2_store_line_data;
    wire                    s2_victim_wb_pend;
    wire                    s2_victim_valid;
    wire                    s2_victim_dirty;
    wire                    s2_victim_shared;
    wire [LINE_ADDR_WIDTH-1:0]  s2_victim_line_addr;
    wire [VC_ID_WIDTH-1:0]      s2_victim_vc_slot;
    wire                    s2_tag_hit;
    wire                    s2_pf_hit;
    wire                    s2_tag_blocked;
    wire [WAYS*GRANULES*DATA_HAMMING_WIDTH-1:0] s2_data_syndrome;
    wire [WAYS*GRANULES-1:0] s2_data_granule_correctable;
    wire [WAYS-1:0]         s2_data_way_correctable;
    wire [WAYS-1:0]         s2_data_way_uncorrectable;
    wire [WAYS*TAG_HAMMING_WIDTH-1:0] s2_tag_syndrome;
    wire [WAYS-1:0]         s2_tag_correctable;
    wire [WAYS-1:0]         s2_tag_uncorrectable;
    wire [STORED_CHECK_WIDTH-1:0] s2_stored_check;
    wire                    s2_refill_install;
    wire                    s2_maintenance_valid;
    wire                    s2_line_wr;
    wire                    s2_tag_scrub_wr;
    wire [WAY_WIDTH-1:0]        s2_write_way;
    wire [WAYS-1:0]         s2_write_way_onehot;
    wire [LINE_WIDTH-1:0]       s2_store_or_refill_line;
    wire [SCRUB_CHECK_WIDTH-1:0] s2_store_or_refill_check;
    wire [LINE_BYTES-1:0]       s2_new_byte_sel;
    wire [LINE_BYTES-1:0]       s2_keep_byte_sel;
    wire [GRANULES*WAYS-1:0]    s2_keep_way_sel;
    wire [LINE_WIDTH-1:0]       s2_scrub_line;
    wire [SCRUB_CHECK_WIDTH-1:0] s2_scrub_check;
    wire [GRANULES-1:0]     s2_scrub_granule_mask;
    wire [TAG_WIDTH-1:0]        s2_write_tag;
    wire [TAG_HAMMING_WIDTH:0]  s2_write_tag_check;
    wire                    s2_needs_unique;
    wire                    s2_is_amo;
    wire                    s2_allocate_is_write;
    wire                    s2_allocate_no_response;
    wire                    s2_allocate_is_pf;
    wire [LINE_WIDTH-1:0]       s2_used_way_line;
    wire                    s2_action_valid;
    wire [2:0]              s2_action_code;
    wire [WAIT_ID_WIDTH-1:0]        s2_action_wait_id;
    wire                    s2_rsp_valid;
    wire [RSP_WIDTH-1:0]       s2_rsp_packet;
    wire                    mshr_allocate, mshr_allocate_swap;
    wire                    vc_swap_start;
    wire                    nc_allocate;
    wire                    s2_lr_completed, s2_sc_completed, s2_write_completed;
    wire                    s2_amo_read_completed, s2_amo_write_completed;
    wire                    snp_action_valid;
    wire [1:0]              snp_action_code;
    wire [WAIT_ID_WIDTH-1:0]        snp_action_wait_id;
    wire                    vc_snp_hit;
    wire                    vc_insert;
    wire                    vc_release;
    wire                    s3_amo_valid;
    wire [LINE_ADDR_WIDTH-1:0]  s3_line_addr;
    wire [WAY_WIDTH-1:0]        s3_way;
    wire [LINE_WIDTH-1:0]       s3_old_line;
    wire [LINE_BYTES-1:0]   s3_amo_byte_en;
    wire [LINE_BYTES*(WRITE_DATA_WIDTH/8)-1:0] s3_amo_lane_sel;
    wire [WRITE_DATA_WIDTH-1:0] s3_amo_new_word;
    wire                    s2_train_sent;
    wire [LINE_WIDTH-1:0]       s3_merged_line;
    wire                    done_valid;
    wire [SEAT_IDX_WIDTH-1:0]       done_seat;
    wire                    mshr_rsp_taken, nc_rsp_taken;
    wire                    mshr_rd_ready, nc_rd_ready;
    wire                    vc_wr_ready, nc_wr_ready;
    wire                    sc_reservation_matches;
    wire                    amo_lock_valid, amo_lock_snoop_hold;
    wire [LINE_ADDR_WIDTH-1:0]  amo_lock_line;
    wire [LINE_ADDR_WIDTH-1:0]  reservation_line_addr;
    wire                    mshr_hit, mshr_can_allocate, mshr_hit_has_data;
    wire [MSHR_ID_WIDTH-1:0]    mshr_hit_entry_id, mshr_allocate_entry_id;
    wire                    prefetch_can_allocate;
    wire                    mshr_rd_valid, mshr_rd_unique;
    wire [LINE_ADDR_WIDTH-1:0]  mshr_rd_line_addr;
    wire [MSHR_ID_WIDTH-1:0]    mshr_rd_entry_id;
    wire                    mshr_rsp_valid;
    wire [RSP_WIDTH-1:0]       mshr_rsp_packet;
    wire [SEAT_IDX_WIDTH-1:0]       mshr_rsp_seat;
    wire                    refill_token_valid;
    wire [MSHR_ID_WIDTH-1:0]    refill_token_mshr_id;
    wire [LINE_ADDR_WIDTH-1:0]  refill_token_line_addr;
    wire [1:0]              install_state;
    wire                    install_is_swap;
    wire [VC_ID_WIDTH-1:0]      install_vc_slot;
    wire                    install_is_pf;
    wire [LINE_WIDTH-1:0]       s2_install_line_data;
    wire                    mshr_busy;
    wire [MSHR_ENTRIES-1:0] mshr_freed;
    wire                    nc_can_allocate;
    wire                    nc_rd_valid, nc_wr_valid;
    wire [ADDR_WIDTH-1:0]       nc_rd_addr, nc_wr_addr;
    wire [2:0]              nc_rd_size, nc_wr_size;
    wire [AXI_DATA_WIDTH-1:0]   nc_wr_data;
    wire [AXI_STROBE_WIDTH-1:0]   nc_wr_strobe;
    wire                    nc_rsp_valid;
    wire [RSP_WIDTH-1:0]       nc_rsp_packet;
    wire [SEAT_IDX_WIDTH-1:0]       nc_rsp_seat;
    wire                    nc_empty;
    wire                    nc_freed;
    wire                    vc_hit, vc_hit_dirty, vc_hit_shared;
    wire [VC_ID_WIDTH-1:0]      vc_hit_slot;
    wire [2:0]              vc_hit_slot_state;
    wire [LINE_WIDTH-1:0]       vc_hit_line_data;
    wire                    vc_has_free_slot;
    wire [VC_ID_WIDTH-1:0]      vc_free_slot;
    wire                    vc_wr_valid;
    wire [LINE_ADDR_WIDTH-1:0]  vc_wr_line_addr;
    wire [VC_ID_WIDTH-1:0]      vc_wr_slot_id;
    wire [LINE_WIDTH-1:0]       vc_wr_data;
    wire                    vc_empty;
    wire [VC_SLOTS-1:0]     vc_freed;
    wire [VC_SLOTS-1:0]     vc_writeback_pending_mask;
    wire [VC_SLOTS*LINE_ADDR_WIDTH-1:0] vc_slot_line_addr_flat;
    wire                    maintenance_token_valid;
    wire [INDEX_WIDTH-1:0]      maintenance_token_set;
    wire [WAY_WIDTH-1:0]        maintenance_token_way;
    wire                    maintenance_token_is_flush;
    wire                    vc_drain;
    wire                    vector_slot_free;
    wire [VECTOR_SLOT_IDX_WIDTH-1:0]   vector_write_slot;
    wire                    vector_write_valid;
    wire [VECTOR_SLOT_IDX_WIDTH-1:0]   vector_read_slot;
    wire [LINE_WIDTH-1:0]       vector_read_line_data;
    wire                    vector_release_valid;
    wire [VECTOR_SLOT_IDX_WIDTH-1:0]   vector_release_slot;
    wire [LINE_WIDTH-1:0]       s2_line_answer;
    wire [ADDR_WIDTH-1:0]           s2_addr;
    wire [OFFSET_WIDTH-1:0]         s2_byte_offset;
    wire [ACCESS_SIZE_WIDTH-1:0]    s2_access_size;
    wire [MASTER_ID_WIDTH-1:0]   s2_master_id;
    wire [ROB_IDX_WIDTH-1:0]         s2_rob_idx;
    wire [PORT_IDX_WIDTH-1:0]           s2_port;
    wire [WRITE_DATA_WIDTH-1:0] s2_store_data;
    assign s2_addr  = s2_req[REQ_ADDR_LSB +: ADDR_WIDTH];
    assign s2_byte_offset   = s2_addr[OFFSET_WIDTH-1:0];
    assign s2_access_size  = s2_req[REQ_SIZE_LSB +: ACCESS_SIZE_WIDTH];
    assign s2_master_id = s2_req[REQ_MASTER_ID_LSB +: MASTER_ID_WIDTH];
    assign s2_rob_idx   = s2_req[REQ_ROB_IDX_LSB +: ROB_IDX_WIDTH];
    assign s2_port  = s2_req[REQ_PORT_LSB +: PORT_IDX_WIDTH];
    assign s2_store_data = s2_req[REQ_DATA_LSB +: WRITE_DATA_WIDTH];
    wire axi_read_beat_cacheable;
    wire axi_read_beat_nc;
    wire axi_write_rsp_nc;
    wire axi_write_rsp_cacheable;
    assign axi_read_beat_cacheable  = axi_read_data_valid  && !axi_read_data_non_cacheable;
    assign axi_read_beat_nc         = axi_read_data_valid  &&  axi_read_data_non_cacheable;
    assign axi_write_rsp_nc        = axi_write_rsp_valid &&  axi_write_rsp_non_cacheable;
    assign axi_write_rsp_cacheable = axi_write_rsp_valid && !axi_write_rsp_non_cacheable;
    l1d_vec_store_buf #(`L1D_PARAMS_PASS, .BANK_ID(BANK_ID)) u_vector_store_buf (
        .clk             (clk),
        .rst             (rst),
        .write_valid     (vector_write_valid),
        .write_line_data (lsu_request_line_data),
        .slot_available  (vector_slot_free),
        .write_slot      (vector_write_slot),
        .read_slot       (vector_read_slot),
        .read_line_data  (vector_read_line_data),
        .release_valid   (vector_release_valid),
        .release_slot    (vector_release_slot)
    );
    assign vector_slot_available = vector_slot_free;
    assign lsu_response_line_data = s2_line_answer;
    l1d_bank_s0 #(`L1D_PARAMS_PASS, .BANK_ID(BANK_ID)) u_bank_s0 (
        .clk                           (clk),
        .rst                           (rst),
        .arrival_request_0             (arrival_request_0),
        .arrival_request_1             (arrival_request_1),
        .arrival_request_2             (arrival_request_2),
        .arrival_request_3             (arrival_request_3),
        .arrival_packet_0              (arrival_packet_0),
        .arrival_packet_1              (arrival_packet_1),
        .arrival_packet_2              (arrival_packet_2),
        .arrival_packet_3              (arrival_packet_3),
        .arrival_pc_0                  (arrival_pc_0),
        .arrival_pc_1                  (arrival_pc_1),
        .arrival_pc_2                  (arrival_pc_2),
        .arrival_pc_3                  (arrival_pc_3),
        .drain_request                 (drain_request),
        .drain_packet                  (drain_packet),
        .drain_pc                      (drain_pc),
        .arrival_allocated_0           (arrival_allocated_0),
        .arrival_allocated_1           (arrival_allocated_1),
        .arrival_allocated_2           (arrival_allocated_2),
        .arrival_allocated_3           (arrival_allocated_3),
        .drain_allocated               (drain_allocated),
        .tracker_free_cnt          (tracker_free_cnt),
        .lsu_response_fifo_free_0      (lsu_response_fifo_free_0),
        .lsu_response_fifo_free_1      (lsu_response_fifo_free_1),
        .lsu_response_fifo_free_2      (lsu_response_fifo_free_2),
        .lsu_response_fifo_free_3      (lsu_response_fifo_free_3),
        .lsu_response_fifo_free_next_0 (lsu_response_fifo_free_next_0),
        .lsu_response_fifo_free_next_1 (lsu_response_fifo_free_next_1),
        .lsu_response_fifo_free_next_2 (lsu_response_fifo_free_next_2),
        .lsu_response_fifo_free_next_3 (lsu_response_fifo_free_next_3),
        .snoop_request_valid           (snoop_request_valid),
        .snoop_request_line_addr       (snoop_request_line_addr),
        .snoop_request_invalidate      (snoop_request_invalidate),
        .snoop_request_ready           (snoop_request_ready),
        .snoop_response_fifo_free      (snoop_response_fifo_free),
        .prefetch_request_valid        (prefetch_request_valid),
        .prefetch_request_line_addr    (prefetch_request_line_addr),
        .prefetch_request_unique       (prefetch_request_unique),
        .prefetch_request_ready        (prefetch_request_ready),
        .refill_handover_busy          (refill_handover_busy),
        .s1_valid (s1_valid), .s1_kind (s1_kind), .s1_req (s1_req),
        .s2_valid (s2_valid), .s2_kind (s2_kind), .s2_req (s2_req), .s2_hit (s2_hit),
        .s2_snp_id (s2_snp_id), .s2_line_addr (s2_line_addr), .s2_seat (s2_seat), .s2_kill (s2_kill), .s2_answered (s2_rsp_valid),
        .s2_action_valid (s2_action_valid), .s2_action_code (s2_action_code), .s2_action_wait_id (s2_action_wait_id),
        .snp_action_valid (snp_action_valid), .snp_action_code (snp_action_code), .snp_action_wait_id (snp_action_wait_id),
        .s2_train_sent (s2_train_sent), .s2_seat_trained (s2_seat_trained), .s2_seat_pc (s2_seat_pc),
        .s3_amo_valid (s3_amo_valid),
        .amo_lock_valid (amo_lock_valid), .amo_lock_snoop_hold (amo_lock_snoop_hold), .amo_lock_line (amo_lock_line), .s2_amo_read_completed (s2_amo_read_completed),
        .refill_token_valid (refill_token_valid), .refill_token_mshr_id (refill_token_mshr_id), .refill_token_line_addr (refill_token_line_addr),
        .maintenance_token_valid (maintenance_token_valid), .maintenance_token_set (maintenance_token_set), .maintenance_token_way (maintenance_token_way), .maintenance_token_is_flush (maintenance_token_is_flush),
        .mshr_rsp_valid (mshr_rsp_valid), .nc_rsp_valid (nc_rsp_valid),
        .mshr_freed (mshr_freed), .vc_freed (vc_freed), .nc_freed (nc_freed),
        .vc_writeback_pending_mask (vc_writeback_pending_mask), .vc_slot_line_addr_flat (vc_slot_line_addr_flat),
        .sram_read_en (sram_read_en), .sram_read_set (sram_read_set), .refill_token_gnt (refill_token_gnt), .maintenance_token_gnt (maintenance_token_gnt),
        .r_valid (r_valid), .r_kind (r_kind), .r_seat (r_seat), .r_req (r_req), .r_fresh_issue (r_fresh_issue), .r_mshr_id (r_mshr_id),
        .r_line_addr (r_line_addr), .r_maintenance_way (r_maintenance_way), .r_maintenance_is_flush (r_maintenance_is_flush), .r_snp_inv (r_snp_inv), .r_snp_id (r_snp_id), .r_seat_dependencies (r_seat_dependencies),
        .tracker_empty (tracker_empty), .miss_rsp_push_ok (miss_rsp_push_ok), .own_response_push_port (own_response_push_port),
        .vector_slot_available (vector_slot_free), .vector_write_slot (vector_write_slot), .vector_write_valid (vector_write_valid)
    );
    l1d_bank_r #(`L1D_PARAMS_PASS, .BANK_ID(BANK_ID)) u_bank_r (
        .clk (clk), .rst (rst),
        .sram_read_en (sram_read_en), .sram_read_set (sram_read_set),
        .r_valid (r_valid), .r_kind (r_kind), .r_seat (r_seat), .r_req (r_req), .r_fresh_issue (r_fresh_issue), .r_mshr_id (r_mshr_id),
        .r_line_addr (r_line_addr), .r_maintenance_way (r_maintenance_way), .r_maintenance_is_flush (r_maintenance_is_flush), .r_snp_inv (r_snp_inv), .r_snp_id (r_snp_id),
        .r_seat_dependencies (r_seat_dependencies),
        .s2_refill_install (s2_refill_install), .s2_line_wr (s2_line_wr), .s2_tag_scrub_wr (s2_tag_scrub_wr), .s2_write_way (s2_write_way),
        .s2_write_way_onehot (s2_write_way_onehot),
        .s2_line_addr (s2_line_addr),
        .s2_live_copy (s2_live_copy[GRANULES-1:0]), .s2_cacheable (s2_req[REQ_CACHEABLE_BIT]), .s2_hit (s2_hit),
        .s2_new_byte_sel (s2_new_byte_sel), .s2_keep_byte_sel (s2_keep_byte_sel),
        .s2_store_line_data (s2_store_line_data), .s2_install_line_data (s2_install_line_data),
        .s2_lines (s2_lines), .s2_data_syndrome (s2_data_syndrome),
        .s2_data_granule_correctable (s2_data_granule_correctable), .s2_data_way_correctable (s2_data_way_correctable),
        .s2_data_way_uncorrectable (s2_data_way_uncorrectable), .s2_stored_check (s2_stored_check),
        .s2_write_tag (s2_write_tag), .s2_write_tag_check (s2_write_tag_check),
        .s3_amo_valid (s3_amo_valid), .s3_way (s3_way), .s3_line_addr (s3_line_addr), .s3_merged_line (s3_merged_line),
        .s1_valid (s1_valid), .s1_kind (s1_kind), .s1_seat (s1_seat), .s1_req (s1_req), .s1_mshr_id (s1_mshr_id),
        .s1_line_addr (s1_line_addr), .s1_maintenance_way (s1_maintenance_way), .s1_maintenance_is_flush (s1_maintenance_is_flush), .s1_snp_inv (s1_snp_inv), .s1_snp_id (s1_snp_id),
        .s1_kill (s1_kill), .s1_coded_tags (s1_coded_tags), .s1_coded_lines (s1_coded_lines),
        .s1_store_byte_en (s1_store_byte_en)
    );
    l1d_bank_s1 #(`L1D_PARAMS_PASS, .BANK_ID(BANK_ID)) u_bank_s1 (
        .clk (clk), .rst (rst),
        .s1_valid (s1_valid), .s1_kind (s1_kind), .s1_seat (s1_seat), .s1_req (s1_req), .s1_mshr_id (s1_mshr_id),
        .s1_line_addr (s1_line_addr), .s1_maintenance_way (s1_maintenance_way), .s1_maintenance_is_flush (s1_maintenance_is_flush), .s1_snp_inv (s1_snp_inv), .s1_snp_id (s1_snp_id),
        .s1_kill (s1_kill), .s1_coded_tags (s1_coded_tags), .s1_coded_lines (s1_coded_lines),
        .s1_store_byte_en (s1_store_byte_en),
        .r_line_addr (r_line_addr),
        .amo_lock_valid (amo_lock_valid), .amo_lock_line (amo_lock_line),
        .install_state (install_state), .install_is_swap (install_is_swap), .install_vc_slot (install_vc_slot), .install_is_pf (install_is_pf),
        .vc_has_free_slot (vc_has_free_slot), .vc_free_slot (vc_free_slot),
        .sc_reservation_matches (sc_reservation_matches), .reservation_line_addr (reservation_line_addr),
        .refill_held (refill_held), .reservation_clear_valid (reservation_clear_valid), .reservation_clear_line (reservation_clear_line),
        .clear_line_is_s2_line (clear_line_is_s2_line), .clear_line_is_reservation (clear_line_is_reservation),
        .vector_read_slot (vector_read_slot), .vector_read_line_data (vector_read_line_data),
        .s2_valid (s2_valid), .s2_kind (s2_kind), .s2_seat (s2_seat), .s2_req (s2_req), .s2_addr_adder_n (s2_addr_adder_n), .s2_addr_lane_n (s2_addr_lane_n), .s2_mshr_id (s2_mshr_id),
        .s2_line_addr (s2_line_addr), .s2_snp_inv (s2_snp_inv), .s2_snp_id (s2_snp_id),
        .s2_hit (s2_hit), .s2_sc_fail (s2_sc_fail), .s2_snp_hit (s2_snp_hit), .s2_snp_hands_data (s2_snp_hands_data), .s2_way (s2_way),
        .s2_token_held (s2_token_held), .s2_refill_is_swap (s2_refill_is_swap), .s2_kill (s2_kill),
        .s2_load_words (s2_load_words), .s2_lines (s2_lines), .s2_store_byte_en (s2_store_byte_en), .s2_store_line_data (s2_store_line_data),
        .s2_victim_wb_pend (s2_victim_wb_pend), .s2_victim_valid (s2_victim_valid), .s2_victim_dirty (s2_victim_dirty), .s2_victim_shared (s2_victim_shared),
        .s2_victim_line_addr (s2_victim_line_addr), .s2_victim_vc_slot (s2_victim_vc_slot),
        .s2_tag_hit (s2_tag_hit), .s2_pf_hit (s2_pf_hit),
        .s2_data_syndrome (s2_data_syndrome), .s2_data_granule_correctable (s2_data_granule_correctable), .s2_data_way_correctable (s2_data_way_correctable), .s2_data_way_uncorrectable (s2_data_way_uncorrectable),
        .s2_stored_check (s2_stored_check),
        .s2_tag_syndrome (s2_tag_syndrome), .s2_tag_correctable_raw (), .s2_tag_correctable (s2_tag_correctable), .s2_tag_uncorrectable (s2_tag_uncorrectable),
        .s2_tag_blocked (s2_tag_blocked), .s2_tags (s2_tags),
        .s2_way_onehot_copy (s2_way_onehot_copy), .s2_mshr_id_onehot_copy (s2_mshr_id_onehot_copy),
        .s2_kind_onehot_copy (s2_kind_onehot_copy), .s2_live_copy (s2_live_copy),
        .s2_new_byte_sel (s2_new_byte_sel), .s2_keep_byte_sel (s2_keep_byte_sel), .s2_keep_way_sel (s2_keep_way_sel)
    );
    l1d_bank_s2 #(`L1D_PARAMS_PASS, .BANK_ID(BANK_ID)) u_bank_s2 (
        .clk (clk), .rst (rst),
        .s2_valid (s2_valid), .s2_kind (s2_kind), .s2_seat (s2_seat), .s2_req (s2_req), .s2_addr_adder_n (s2_addr_adder_n), .s2_addr_lane_n (s2_addr_lane_n), .s2_mshr_id (s2_mshr_id),
        .s2_line_addr (s2_line_addr), .s2_snp_inv (s2_snp_inv),
        .s2_hit (s2_hit), .s2_sc_fail (s2_sc_fail), .s2_snp_hit (s2_snp_hit), .s2_snp_hands_data (s2_snp_hands_data), .s2_way (s2_way),
        .s2_token_held (s2_token_held), .s2_refill_is_swap (s2_refill_is_swap), .s2_kill (s2_kill),
        .s2_way_onehot_copy (s2_way_onehot_copy),
        .s2_kind_onehot_copy (s2_kind_onehot_copy), .s2_live_copy (s2_live_copy),
        .s2_new_byte_sel (s2_new_byte_sel), .s2_keep_byte_sel (s2_keep_byte_sel), .s2_keep_way_sel (s2_keep_way_sel),
        .s2_load_words (s2_load_words), .s2_lines (s2_lines), .s2_tags (s2_tags), .s2_store_byte_en (s2_store_byte_en), .s2_store_line_data (s2_store_line_data),
        .s2_victim_wb_pend (s2_victim_wb_pend), .s2_victim_valid (s2_victim_valid), .s2_victim_dirty (s2_victim_dirty), .s2_victim_shared (s2_victim_shared),
        .s2_victim_line_addr (s2_victim_line_addr), .s2_victim_vc_slot (s2_victim_vc_slot),
        .s2_tag_hit (s2_tag_hit), .s2_pf_hit (s2_pf_hit), .s2_tag_blocked (s2_tag_blocked),
        .s2_data_syndrome (s2_data_syndrome), .s2_data_granule_correctable (s2_data_granule_correctable), .s2_data_way_correctable (s2_data_way_correctable), .s2_data_way_uncorrectable (s2_data_way_uncorrectable),
        .s2_stored_check (s2_stored_check),
        .s2_tag_syndrome (s2_tag_syndrome), .s2_tag_correctable (s2_tag_correctable), .s2_tag_uncorrectable (s2_tag_uncorrectable),
        .s2_seat_trained (s2_seat_trained), .s2_seat_pc (s2_seat_pc),
        .s2_install_line_data (s2_install_line_data),
        .mshr_hit (mshr_hit), .mshr_hit_entry_id (mshr_hit_entry_id), .mshr_hit_has_data (mshr_hit_has_data), .mshr_can_allocate (mshr_can_allocate), .mshr_allocate_entry_id (mshr_allocate_entry_id),
        .prefetch_can_allocate (prefetch_can_allocate),
        .vc_hit (vc_hit), .vc_hit_slot (vc_hit_slot), .vc_hit_slot_state (vc_hit_slot_state), .vc_hit_line_data (vc_hit_line_data), .vc_hit_dirty (vc_hit_dirty),
        .nc_can_allocate (nc_can_allocate),
        .s2_refill_install (s2_refill_install), .s2_maintenance_valid (s2_maintenance_valid), .s2_line_wr (s2_line_wr), .s2_tag_scrub_wr (s2_tag_scrub_wr),
        .s2_write_way (s2_write_way), .s2_write_way_onehot (s2_write_way_onehot),
        .s2_store_or_refill_line (s2_store_or_refill_line), .s2_store_or_refill_check (s2_store_or_refill_check),
        .s2_scrub_line (s2_scrub_line),
        .s2_scrub_check (s2_scrub_check), .s2_scrub_granule_mask (s2_scrub_granule_mask),
        .s2_write_tag (s2_write_tag), .s2_write_tag_check (s2_write_tag_check),
        .s2_needs_unique (s2_needs_unique), .s2_is_amo (s2_is_amo), .s2_allocate_is_write (s2_allocate_is_write),
        .s2_allocate_no_response (s2_allocate_no_response), .s2_allocate_is_pf (s2_allocate_is_pf),
        .s2_line_answer (s2_line_answer), .vector_release_valid (vector_release_valid), .vector_release_slot (vector_release_slot),
        .s2_used_way_line (s2_used_way_line),
        .s2_action_valid (s2_action_valid), .s2_action_code (s2_action_code), .s2_action_wait_id (s2_action_wait_id),
        .s2_rsp_valid (s2_rsp_valid), .s2_rsp_packet (s2_rsp_packet),
        .mshr_allocate (mshr_allocate), .mshr_allocate_swap (mshr_allocate_swap), .vc_swap_start (vc_swap_start), .nc_allocate (nc_allocate),
        .s2_lr_completed (s2_lr_completed), .s2_sc_completed (s2_sc_completed), .s2_write_completed (s2_write_completed), .s2_amo_read_completed (s2_amo_read_completed), .s2_amo_write_completed (s2_amo_write_completed),
        .reservation_event_pulse (reservation_event_pulse),
        .snoop_response_valid (snoop_response_valid), .snoop_response_packet (snoop_response_packet),
        .snp_action_valid (snp_action_valid), .snp_action_code (snp_action_code), .snp_action_wait_id (snp_action_wait_id),
        .vc_snp_hit (vc_snp_hit), .vc_insert (vc_insert), .vc_release (vc_release),
        .s3_amo_valid (s3_amo_valid), .s3_line_addr (s3_line_addr), .s3_way (s3_way), .s3_old_line (s3_old_line),
        .s3_amo_byte_en (s3_amo_byte_en), .s3_amo_lane_sel (s3_amo_lane_sel), .s3_amo_new_word (s3_amo_new_word),
        .s2_train_sent (s2_train_sent), .train_valid (train_valid), .train_port (train_port), .train_pc (train_pc),
        .train_addr (train_addr), .train_triple_offset (train_triple_offset), .train_is_store (train_is_store), .train_miss (train_miss),
        .train_pf_hit (train_pf_hit), .train_no_train (train_no_train),
        .evict_valid (evict_valid), .evict_line_addr (evict_line_addr),
        .pf_feedback_valid (pf_feedback_valid), .pf_feedback_line_addr (pf_feedback_line_addr), .pf_feedback_result (pf_feedback_result),
        .ecc_correctable (ecc_correctable), .ecc_uncorrectable (ecc_uncorrectable)
    );
    l1d_bank_s3 #(`L1D_PARAMS_PASS, .BANK_ID(BANK_ID)) u_bank_s3 (
        .clk (clk), .rst (rst),
        .s3_old_line (s3_old_line), .s3_amo_byte_en (s3_amo_byte_en), .s3_amo_lane_sel (s3_amo_lane_sel), .s3_amo_new_word (s3_amo_new_word), .s3_merged_line (s3_merged_line),
        .s2_rsp_valid (s2_rsp_valid), .s2_rsp_packet (s2_rsp_packet), .s2_seat (s2_seat),
        .mshr_rsp_valid (mshr_rsp_valid), .mshr_rsp_packet (mshr_rsp_packet), .mshr_rsp_seat (mshr_rsp_seat), .mshr_rsp_taken (mshr_rsp_taken),
        .nc_rsp_valid (nc_rsp_valid), .nc_rsp_packet (nc_rsp_packet), .nc_rsp_seat (nc_rsp_seat), .nc_rsp_taken (nc_rsp_taken),
        .miss_rsp_push_ok (miss_rsp_push_ok), .lsu_response_fifo_free_0 (lsu_response_fifo_free_0), .lsu_response_fifo_free_1 (lsu_response_fifo_free_1),
        .lsu_response_fifo_free_2 (lsu_response_fifo_free_2), .lsu_response_fifo_free_3 (lsu_response_fifo_free_3),
        .lsu_response_valid (lsu_response_valid), .lsu_response_packet (lsu_response_packet), .own_response_push_port (own_response_push_port),
        .done_valid (done_valid), .done_seat (done_seat),
        .mshr_rd_valid (mshr_rd_valid), .mshr_rd_ready (mshr_rd_ready), .mshr_rd_line_addr (mshr_rd_line_addr), .mshr_rd_entry_id (mshr_rd_entry_id), .mshr_rd_unique (mshr_rd_unique),
        .nc_rd_valid (nc_rd_valid), .nc_rd_ready (nc_rd_ready), .nc_rd_addr (nc_rd_addr), .nc_rd_size (nc_rd_size),
        .vc_wr_valid (vc_wr_valid), .vc_wr_ready (vc_wr_ready), .vc_wr_line_addr (vc_wr_line_addr), .vc_wr_slot_id (vc_wr_slot_id), .vc_wr_data (vc_wr_data),
        .nc_wr_valid (nc_wr_valid), .nc_wr_ready (nc_wr_ready), .nc_wr_addr (nc_wr_addr), .nc_wr_size (nc_wr_size),
        .nc_wr_data (nc_wr_data), .nc_wr_strobe (nc_wr_strobe),
        .axi_read_req_valid (axi_read_req_valid), .axi_read_req_ready (axi_read_req_ready),
        .axi_read_req_addr (axi_read_req_addr), .axi_read_req_burst_len (axi_read_req_burst_len),
        .axi_read_req_size (axi_read_req_size), .axi_read_req_sub_id (axi_read_req_sub_id),
        .axi_read_req_non_cacheable (axi_read_req_non_cacheable), .axi_read_req_unique (axi_read_req_unique),
        .axi_write_req_valid (axi_write_req_valid), .axi_write_req_ready (axi_write_req_ready),
        .axi_write_req_addr (axi_write_req_addr), .axi_write_req_burst_len (axi_write_req_burst_len),
        .axi_write_req_size (axi_write_req_size), .axi_write_req_sub_id (axi_write_req_sub_id),
        .axi_write_req_non_cacheable (axi_write_req_non_cacheable), .axi_write_req_data (axi_write_req_data),
        .axi_write_req_strobe (axi_write_req_strobe)
    );
    l1d_reservation_unit #(`L1D_PARAMS_PASS) u_reservation_unit (
        .clk                    (clk),
        .rst                    (rst),
        .sc_check_line_addr     (s1_line_addr),
        .sc_reservation_matches (sc_reservation_matches),
        .s2_line_addr           (s2_line_addr),
        .s2_lr_completed        (s2_lr_completed),
        .s2_sc_completed        (s2_sc_completed),
        .s2_write_completed     (s2_write_completed),
        .s2_amo_read_completed  (s2_amo_read_completed),
        .s2_amo_read_was_hit    (s2_hit),
        .s2_amo_write_completed (s2_amo_write_completed),
        .s2_install_valid       (s2_refill_install),
        .s2_install_line_addr   (s2_line_addr),
        .s1_clear_valid         (reservation_clear_valid),
        .s1_clear_line_addr     (reservation_clear_line),
        .clear_line_is_s2_line       (clear_line_is_s2_line),
        .clear_line_is_reservation      (clear_line_is_reservation),
        .maintenance_clear            (maintenance_start),
        .other_bank_reservation_clear   (other_bank_reservation_event),
        .reservation_valid      (),
        .reservation_line_addr  (reservation_line_addr),
        .amo_lock_valid         (amo_lock_valid),
        .amo_lock_snoop_hold    (amo_lock_snoop_hold),
        .amo_lock_line          (amo_lock_line),
        .amo_lock_timeout_pulse (amo_lock_timeout_pulse)
    );
    l1d_mshr #(`L1D_PARAMS_PASS) u_mshr (
        .clk                      (clk),
        .rst                      (rst),
        .lookup_line_addr_next    (s1_line_addr),
        .lookup_line_addr         (s2_line_addr),
        .lookup_hit               (mshr_hit),
        .lookup_entry_id          (mshr_hit_entry_id),
        .lookup_entry_has_data    (mshr_hit_has_data),
        .allocate_valid           (mshr_allocate),
        .allocate_line_addr       (s2_line_addr),
        .allocate_is_swap         (mshr_allocate_swap),
        .allocate_swap_line_data  (vc_hit_line_data),
        .allocate_swap_dirty      (vc_hit_dirty),
        .allocate_swap_shared     (vc_hit_shared),
        .allocate_swap_vc_slot    (vc_hit_slot),
        .allocate_unique_read     (s2_needs_unique),
        .allocate_seat            (s2_seat),
        .allocate_is_write        (s2_allocate_is_write),
        .allocate_no_response     (s2_allocate_no_response),
        .allocate_is_prefetch     (s2_allocate_is_pf),
        .allocate_access_size     (s2_access_size),
        .allocate_master_id       (s2_master_id),
        .allocate_rob_index       (s2_rob_idx),
        .allocate_port            (s2_port),
        .allocate_byte_offset     (s2_byte_offset),
        .allocate_store_data      (s2_store_data),
        .can_allocate             (mshr_can_allocate),
        .allocate_entry_id        (mshr_allocate_entry_id),
        .prefetch_can_allocate    (prefetch_can_allocate),
        .axi_read_req_valid       (mshr_rd_valid),
        .axi_read_req_ready       (mshr_rd_ready),
        .axi_read_req_line_addr   (mshr_rd_line_addr),
        .axi_read_req_sub_id      (mshr_rd_entry_id),
        .axi_read_req_unique      (mshr_rd_unique),
        .axi_read_beat_valid      (axi_read_beat_cacheable),
        .axi_read_beat_sub_id     (axi_read_data_sub_id[MSHR_ID_WIDTH-1:0]),
        .axi_read_beat_data       (axi_read_data),
        .axi_read_beat_last       (axi_read_data_last),
        .axi_read_beat_error      (axi_read_data_error),
        .axi_read_beat_shared     (axi_read_data_shared),
        .axi_read_beat_dirty      (axi_read_data_dirty),
        .response_valid           (mshr_rsp_valid),
        .response_packet          (mshr_rsp_packet),
        .response_seat            (mshr_rsp_seat),
        .response_taken           (mshr_rsp_taken),
        .refill_token_valid       (refill_token_valid),
        .refill_token_entry_id    (refill_token_mshr_id),
        .refill_token_line_addr   (refill_token_line_addr),
        .refill_token_granted     (refill_token_gnt),
        .s1_install_entry_id      (s1_mshr_id),
        .s1_install_state         (install_state),
        .s1_install_is_swap       (install_is_swap),
        .s1_install_vc_slot       (install_vc_slot),
        .s1_install_is_prefetch   (install_is_pf),
        .s2_install_entry_id      (s2_mshr_id),
        .s2_install_entry_onehot  (s2_mshr_id_onehot_copy),
        .s2_install_line_data     (s2_install_line_data),
        .s1_token_held_valid      (refill_held),
        .s1_token_held_entry_id   (s1_mshr_id),
        .s2_install_done_valid    (s2_refill_install),
        .s2_install_done_entry_id (s2_mshr_id),
        .any_entry_busy           (mshr_busy),
        .entry_freed_pulses       (mshr_freed)
    );
    l1d_mshr_nc #(`L1D_PARAMS_PASS) u_mshr_nc (
        .clk                  (clk),
        .rst                  (rst),
        .allocate_valid       (nc_allocate),
        .allocate_seat        (s2_seat),
        .allocate_is_write    (s2_req[REQ_IS_WRITE_BIT]),
        .allocate_access_size (s2_access_size),
        .allocate_master_id   (s2_master_id),
        .allocate_rob_index   (s2_rob_idx),
        .allocate_port        (s2_port),
        .allocate_addr        (s2_addr),
        .allocate_store_data  (s2_store_data),
        .can_allocate         (nc_can_allocate),
        .axi_read_req_valid   (nc_rd_valid),
        .axi_read_req_ready   (nc_rd_ready),
        .axi_read_req_addr    (nc_rd_addr),
        .axi_read_req_size    (nc_rd_size),
        .axi_read_beat_valid  (axi_read_beat_nc),
        .axi_read_beat_data   (axi_read_data),
        .axi_read_beat_error  (axi_read_data_error),
        .axi_write_req_valid  (nc_wr_valid),
        .axi_write_req_ready  (nc_wr_ready),
        .axi_write_req_addr   (nc_wr_addr),
        .axi_write_req_size   (nc_wr_size),
        .axi_write_req_data   (nc_wr_data),
        .axi_write_req_strobe (nc_wr_strobe),
        .axi_write_rsp_valid (axi_write_rsp_nc),
        .axi_write_rsp_error (axi_write_rsp_error),
        .response_valid       (nc_rsp_valid),
        .response_packet      (nc_rsp_packet),
        .response_seat        (nc_rsp_seat),
        .response_taken       (nc_rsp_taken),
        .queue_empty          (nc_empty),
        .entry_freed_pulse    (nc_freed)
    );
    l1d_victim_cache #(`L1D_PARAMS_PASS) u_victim_cache (
        .clk                         (clk),
        .rst                         (rst),
        .lookup_line_addr_next       (s1_line_addr),
        .lookup_line_addr            (s2_line_addr),
        .lookup_hit                  (vc_hit),
        .lookup_slot                 (vc_hit_slot),
        .lookup_slot_state           (vc_hit_slot_state),
        .lookup_line_data            (vc_hit_line_data),
        .lookup_dirty                (vc_hit_dirty),
        .lookup_shared               (vc_hit_shared),
        .victim_slot_available       (vc_has_free_slot),
        .victim_slot_index           (vc_free_slot),
        .insert_valid                (vc_insert),
        .insert_slot                 (s2_victim_vc_slot),
        .insert_line_addr            (s2_victim_line_addr),
        .insert_line_data            (s2_used_way_line),
        .insert_dirty                (s2_victim_dirty),
        .insert_shared               (s2_victim_shared),
        .insert_as_writeback_pending (s2_victim_wb_pend),
        .swap_start_valid            (vc_swap_start),
        .swap_start_slot             (vc_hit_slot),
        .release_valid               (vc_release),
        .release_slot                (s2_victim_vc_slot),
        .snoop_hit_valid             (vc_snp_hit),
        .snoop_hit_slot              (vc_hit_slot),
        .snoop_invalidate            (s2_snp_inv),
        .drain_enable                (vc_drain),
        .writeback_req_valid         (vc_wr_valid),
        .writeback_req_ready         (vc_wr_ready),
        .writeback_req_line_addr     (vc_wr_line_addr),
        .writeback_req_slot_id       (vc_wr_slot_id),
        .writeback_req_data          (vc_wr_data),
        .writeback_done_valid        (axi_write_rsp_cacheable),
        .writeback_done_slot_id      (axi_write_rsp_sub_id[VC_ID_WIDTH-1:0]),
        .all_slots_free              (vc_empty),
        .slot_freed_pulses           (vc_freed),
        .writeback_pending_mask      (vc_writeback_pending_mask),
        .slot_line_addr_flat         (vc_slot_line_addr_flat)
    );
    wire bank_idle;
    assign bank_idle = tracker_empty && !r_valid && !s1_valid && !s2_valid && !s3_amo_valid && !mshr_busy && nc_empty && !amo_lock_valid;
    l1d_maint #(`L1D_PARAMS_PASS) u_maintenance_walker (
        .clk                (clk),
        .rst                (rst),
        .maintenance_start        (maintenance_start),
        .maintenance_is_flush  (maintenance_is_flush),
        .bank_idle          (bank_idle),
        .victim_cache_empty (vc_empty),
        .victim_cache_drain (vc_drain),
        .token_valid        (maintenance_token_valid),
        .token_set          (maintenance_token_set),
        .token_way          (maintenance_token_way),
        .token_is_flush  (maintenance_token_is_flush),
        .token_granted      (maintenance_token_gnt),
        .s2_result_valid    (s2_maintenance_valid),
        .s2_result_held     (s2_token_held),
        .maintenance_done         (maintenance_done),
        .maintenance_busy         ()
    );
endmodule
`default_nettype wire
