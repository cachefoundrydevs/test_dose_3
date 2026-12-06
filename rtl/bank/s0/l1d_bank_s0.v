`ifndef L1D_BANK_S0_V
`define L1D_BANK_S0_V
`default_nettype none
`include "l1d_defines.vh"
module l1d_bank_s0 #(
    `L1D_PARAMS,
    parameter BANK_ID = 0
) (
    clk, rst,
    arrival_request_0, arrival_request_1, arrival_request_2, arrival_request_3,
    arrival_packet_0, arrival_packet_1, arrival_packet_2, arrival_packet_3,
    arrival_pc_0, arrival_pc_1, arrival_pc_2, arrival_pc_3,
    drain_request, drain_packet, drain_pc,
    arrival_allocated_0, arrival_allocated_1, arrival_allocated_2, arrival_allocated_3, drain_allocated,
    tracker_free_cnt,
    lsu_response_fifo_free_0, lsu_response_fifo_free_1, lsu_response_fifo_free_2, lsu_response_fifo_free_3,
    lsu_response_fifo_free_next_0, lsu_response_fifo_free_next_1, lsu_response_fifo_free_next_2, lsu_response_fifo_free_next_3,
    snoop_request_valid, snoop_request_line_addr, snoop_request_invalidate, snoop_request_ready, snoop_response_fifo_free,
    prefetch_request_valid, prefetch_request_line_addr, prefetch_request_unique, prefetch_request_ready,
    refill_handover_busy,
    s1_valid, s1_kind, s1_req,
    s2_valid, s2_kind, s2_req, s2_hit, s2_snp_id, s2_line_addr, s2_seat, s2_kill, s2_answered,
    s2_action_valid, s2_action_code, s2_action_wait_id, snp_action_valid, snp_action_code, snp_action_wait_id,
    s2_train_sent, s2_seat_trained, s2_seat_pc,
    s3_amo_valid,
    amo_lock_valid, amo_lock_snoop_hold, amo_lock_line, s2_amo_read_completed,
    refill_token_valid, refill_token_mshr_id, refill_token_line_addr, maintenance_token_valid, maintenance_token_set, maintenance_token_way, maintenance_token_is_flush,
    mshr_rsp_valid, nc_rsp_valid,
    mshr_freed, vc_freed, nc_freed,
    vc_writeback_pending_mask, vc_slot_line_addr_flat,
    sram_read_en, sram_read_set, refill_token_gnt, maintenance_token_gnt,
    r_valid, r_kind, r_seat, r_req, r_fresh_issue, r_mshr_id, r_line_addr, r_maintenance_way, r_maintenance_is_flush, r_snp_inv, r_snp_id, r_seat_dependencies,
    tracker_empty, miss_rsp_push_ok, own_response_push_port,
    vector_slot_available, vector_write_slot, vector_write_valid
);
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"
    localparam [BANK_WIDTH-1:0]   BANK_FIELD = BANK_ID;
    localparam [OFFSET_WIDTH-1:0] ZERO_OFFSET   = {OFFSET_WIDTH{1'b0}};
    localparam REQ_SET_LSB  = REQ_ADDR_LSB + OFFSET_WIDTH + LINE_ADDR_SET_LSB;
    localparam REQ_LINE_ADDR_LSB = REQ_ADDR_LSB + OFFSET_WIDTH;
    localparam SEATS          = TRACKER_ENTRIES;
    localparam [RSP_FREE_CNT_WIDTH:0]  CREDIT_ONE   = 1;
    localparam [RSP_FREE_CNT_WIDTH:0]  CREDIT_TWO   = 2;
    localparam [RSP_FREE_CNT_WIDTH:0]  CREDIT_THREE = 3;
    localparam [RSP_FREE_CNT_WIDTH:0]  CREDIT_FOUR  = 4;
    localparam [RSP_FREE_CNT_WIDTH:0]  CREDIT_FIVE  = 5;
    input  wire                        clk;
    input  wire                        rst;
    input  wire                        arrival_request_0;
    input  wire                        arrival_request_1;
    input  wire                        arrival_request_2;
    input  wire                        arrival_request_3;
    input  wire [REQ_WIDTH-1:0]            arrival_packet_0;
    input  wire [REQ_WIDTH-1:0]            arrival_packet_1;
    input  wire [REQ_WIDTH-1:0]            arrival_packet_2;
    input  wire [REQ_WIDTH-1:0]            arrival_packet_3;
    input  wire [PC_WIDTH-1:0]             arrival_pc_0;
    input  wire [PC_WIDTH-1:0]             arrival_pc_1;
    input  wire [PC_WIDTH-1:0]             arrival_pc_2;
    input  wire [PC_WIDTH-1:0]             arrival_pc_3;
    input  wire                        drain_request;
    input  wire [REQ_WIDTH-1:0]            drain_packet;
    input  wire [PC_WIDTH-1:0]             drain_pc;
    output wire                        arrival_allocated_0;
    output wire                        arrival_allocated_1;
    output wire                        arrival_allocated_2;
    output wire                        arrival_allocated_3;
    output wire                        drain_allocated;
    output wire [TRACKER_FREE_CNT_WIDTH-1:0]        tracker_free_cnt;
    input  wire [RSP_FREE_CNT_WIDTH-1:0]           lsu_response_fifo_free_0;
    input  wire [RSP_FREE_CNT_WIDTH-1:0]           lsu_response_fifo_free_1;
    input  wire [RSP_FREE_CNT_WIDTH-1:0]           lsu_response_fifo_free_2;
    input  wire [RSP_FREE_CNT_WIDTH-1:0]           lsu_response_fifo_free_3;
    input  wire [RSP_FREE_CNT_WIDTH-1:0]           lsu_response_fifo_free_next_0;
    input  wire [RSP_FREE_CNT_WIDTH-1:0]           lsu_response_fifo_free_next_1;
    input  wire [RSP_FREE_CNT_WIDTH-1:0]           lsu_response_fifo_free_next_2;
    input  wire [RSP_FREE_CNT_WIDTH-1:0]           lsu_response_fifo_free_next_3;
    input  wire                        snoop_request_valid;
    input  wire [LINE_ADDR_WIDTH-1:0]      snoop_request_line_addr;
    input  wire                        snoop_request_invalidate;
    output wire                        snoop_request_ready;
    input  wire [SNP_RSP_FREE_CNT_WIDTH-1:0]       snoop_response_fifo_free;
    input  wire                        prefetch_request_valid;
    input  wire [LINE_ADDR_WIDTH-1:0]      prefetch_request_line_addr;
    input  wire                        prefetch_request_unique;
    output wire                        prefetch_request_ready;
    input  wire                        refill_handover_busy;
    input  wire                        s1_valid;
    input  wire [1:0]                  s1_kind;
    input  wire [REQ_WIDTH-1:0]            s1_req;
    input  wire                        s2_valid;
    input  wire [1:0]                  s2_kind;
    input  wire [REQ_WIDTH-1:0]            s2_req;
    input  wire                        s2_hit;
    input  wire [SNP_BUF_IDX_WIDTH-1:0]         s2_snp_id;
    input  wire [LINE_ADDR_WIDTH-1:0]      s2_line_addr;
    input  wire [SEAT_IDX_WIDTH-1:0]           s2_seat;
    input  wire                        s2_kill;
    input  wire                        s2_answered;
    input  wire                        s2_action_valid;
    input  wire [2:0]                  s2_action_code;
    input  wire [WAIT_ID_WIDTH-1:0]            s2_action_wait_id;
    input  wire                        snp_action_valid;
    input  wire [1:0]                  snp_action_code;
    input  wire [WAIT_ID_WIDTH-1:0]            snp_action_wait_id;
    input  wire                        s2_train_sent;
    output wire                        s2_seat_trained;
    output wire [PC_WIDTH-1:0]             s2_seat_pc;
    input  wire                        s3_amo_valid;
    input  wire                        amo_lock_valid;
    input  wire                        amo_lock_snoop_hold;
    input  wire [LINE_ADDR_WIDTH-1:0]      amo_lock_line;
    input  wire                        s2_amo_read_completed;
    input  wire                        refill_token_valid;
    input  wire [MSHR_ID_WIDTH-1:0]        refill_token_mshr_id;
    input  wire [LINE_ADDR_WIDTH-1:0]      refill_token_line_addr;
    input  wire                        maintenance_token_valid;
    input  wire [INDEX_WIDTH-1:0]          maintenance_token_set;
    input  wire [WAY_WIDTH-1:0]            maintenance_token_way;
    input  wire                        maintenance_token_is_flush;
    input  wire                        mshr_rsp_valid;
    input  wire                        nc_rsp_valid;
    input  wire [MSHR_ENTRIES-1:0]     mshr_freed;
    input  wire [VC_SLOTS-1:0]         vc_freed;
    input  wire [VC_SLOTS-1:0]         vc_writeback_pending_mask;
    input  wire [VC_SLOTS*LINE_ADDR_WIDTH-1:0] vc_slot_line_addr_flat;
    input  wire                        nc_freed;
    output wire                        sram_read_en;
    output wire [INDEX_WIDTH-1:0]          sram_read_set;
    output wire                        refill_token_gnt;
    output wire                        maintenance_token_gnt;
    output reg                         r_valid;
    output reg  [1:0]                  r_kind;
    output reg  [SEAT_IDX_WIDTH-1:0]           r_seat;
    output reg  [REQ_WIDTH-1:0]            r_req;
    output reg                         r_fresh_issue;
    output reg  [MSHR_ID_WIDTH-1:0]        r_mshr_id;
    output reg  [LINE_ADDR_WIDTH-1:0]      r_line_addr;
    output reg  [WAY_WIDTH-1:0]            r_maintenance_way;
    output reg                         r_maintenance_is_flush;
    output reg                         r_snp_inv;
    output reg  [SNP_BUF_IDX_WIDTH-1:0]         r_snp_id;
    output wire [TRACKER_ENTRIES-1:0]      r_seat_dependencies;
    output wire                        tracker_empty;
    output wire                        miss_rsp_push_ok;
    input  wire [LSU_PORTS-1:0]        own_response_push_port;
    input  wire                        vector_slot_available;
    input  wire [VECTOR_SLOT_IDX_WIDTH-1:0]       vector_write_slot;
    output wire                        vector_write_valid;
    reg                r_cpu_q;
    wire               s1_lsu;
    wire               s2_lsu;
    wire               s2_cpu;
    wire [PORT_IDX_WIDTH-1:0]  r_port;
    wire [PORT_IDX_WIDTH-1:0]  s1_port;
    wire [PORT_IDX_WIDTH-1:0]  s2_port;
    wire               r_is_write;
    wire               s1_is_write;
    wire               s1_pf;
    assign s1_lsu  = s1_valid && (s1_kind == KIND_LSU);
    assign s2_lsu  = s2_valid && (s2_kind == KIND_LSU);
    assign s2_cpu  = s2_lsu && !s2_req[REQ_PF_BIT];
    assign s1_pf   = s1_req[REQ_PF_BIT];
    assign r_port  = r_req[REQ_PORT_LSB +: PORT_IDX_WIDTH];
    assign s1_port = s1_req[REQ_PORT_LSB +: PORT_IDX_WIDTH];
    assign s2_port = s2_req[REQ_PORT_LSB +: PORT_IDX_WIDTH];
    assign r_is_write    = r_req[REQ_IS_WRITE_BIT];
    assign s1_is_write   = s1_req[REQ_IS_WRITE_BIT];
    wire [LSU_PORTS-1:0] arrival_request;
    wire [LSU_PORTS-1:0] lowest_req_onehot;
    wire                 any_pins_arrival;
    assign arrival_request = {arrival_request_3, arrival_request_2, arrival_request_1, arrival_request_0};
    assign lowest_req_onehot[0]   = arrival_request[0];
    assign lowest_req_onehot[1]   = arrival_request[1] & ~arrival_request[0];
    assign lowest_req_onehot[2]   = arrival_request[2] & ~arrival_request[1] & ~arrival_request[0];
    assign lowest_req_onehot[3]   = arrival_request[3] & ~arrival_request[2] & ~arrival_request[1] & ~arrival_request[0];
    assign any_pins_arrival = |arrival_request;
    reg  [REQ_WIDTH-1:0]   fresh_packet;
    wire [LSU_PORTS*REQ_WIDTH-1:0] arrival_packet_flat;
    assign arrival_packet_flat = {arrival_packet_3, arrival_packet_2, arrival_packet_1, arrival_packet_0};
    integer packet_port_idx;
    always @* begin : fresh_packet_proc
        fresh_packet = {REQ_WIDTH{1'b0}};
        for (packet_port_idx = 0; packet_port_idx < LSU_PORTS; packet_port_idx = packet_port_idx + 1)
            fresh_packet = fresh_packet | ({REQ_WIDTH{lowest_req_onehot[packet_port_idx]}} & arrival_packet_flat[packet_port_idx*REQ_WIDTH +: REQ_WIDTH]);
        if (fresh_packet[REQ_WHOLE_LINE_BIT] && fresh_packet[REQ_IS_WRITE_BIT])
            fresh_packet[REQ_DATA_LSB +: VECTOR_SLOT_IDX_WIDTH] = vector_write_slot;
    end
    wire [INDEX_WIDTH-1:0]     fresh_set;
    wire [LINE_ADDR_WIDTH-1:0] fresh_line_addr;
    wire                   fresh_is_write;
    wire                   fresh_is_amo;
    assign fresh_set      = fresh_packet[REQ_SET_LSB +: INDEX_WIDTH];
    assign fresh_line_addr     = fresh_packet[REQ_LINE_ADDR_LSB +: LINE_ADDR_WIDTH];
    assign fresh_is_write = fresh_packet[REQ_IS_WRITE_BIT];
    assign fresh_is_amo   = fresh_packet[REQ_AMO_BIT] & fresh_packet[REQ_READ_MODIFY_WRITE_BIT];
    wire                   fresh_allowed;
    reg  [LSU_PORTS-1:0]   credit_q;
    wire                   fresh_issue;
    wire [LSU_PORTS-1:0]   fresh_port_onehot;
    wire [SEATS-1:0]          fresh_entry_onehot;
    wire                   tracker_any_pins_unused;
    wire                   oldest_ready_valid;
    wire [SEATS-1:0]          oldest_ready_onehot;
    wire [INDEX_WIDTH-1:0]     oldest_ready_set;
    wire [LINE_ADDR_WIDTH-1:0] oldest_ready_line;
    wire [PORT_IDX_WIDTH-1:0]      oldest_ready_port;
    wire                   oldest_ready_credit_ok;
    wire                   oldest_ready_is_write;
    wire                   oldest_ready_is_whole_line;
    wire                   oldest_ready_is_amo;
    wire                   arrival_book_valid;
    wire [SEATS-1:0]          arrival_book_entry_onehot;
    wire [INDEX_WIDTH-1:0]     arrival_book_set;
    wire [LINE_ADDR_WIDTH-1:0] arrival_book_line;
    wire [PORT_IDX_WIDTH-1:0]      arrival_book_port;
    wire                   arrival_book_is_write;
    wire                   arrival_book_is_whole_line;
    wire                   arrival_book_is_amo;
    wire                   arrival_book_credit_ok;
    wire                   book_arrival_allowed;
    wire                   arrival_book_go;
    wire [SEATS-1:0]          arrival_booked_entry_onehot;
    wire [LINE_ADDR_WIDTH-1:0] arrival_booked_line;
    wire [PORT_IDX_WIDTH-1:0]      arrival_booked_port;
    wire                   arrival_booked_is_write;
    wire                   arrival_booked_is_amo;
    reg  [LSU_PORTS-1:0] credit_book_next;
    wire [SEATS-1:0]          book_entry_onehot;
    wire [SEATS-1:0]          book_ready_onehot;
    wire [SEATS-1:0]          issue_entry_onehot;
    wire [SEATS*REQ_WIDTH-1:0]    entry_packet_flat;
    wire [SEATS*PC_WIDTH-1:0]     entry_pc_flat;
    wire [SEATS-1:0]          entry_valid;
    l1d_req_tracker #(`L1D_PARAMS_PASS, .BANK_ID(BANK_ID)) u_tracker (
        .clk                       (clk),
        .rst                       (rst),
        .arrival_request_0         (arrival_request_0),
        .arrival_request_1         (arrival_request_1),
        .arrival_request_2         (arrival_request_2),
        .arrival_request_3         (arrival_request_3),
        .arrival_packet_0          (arrival_packet_0),
        .arrival_packet_1          (arrival_packet_1),
        .arrival_packet_2          (arrival_packet_2),
        .arrival_packet_3          (arrival_packet_3),
        .arrival_pc_0              (arrival_pc_0),
        .arrival_pc_1              (arrival_pc_1),
        .arrival_pc_2              (arrival_pc_2),
        .arrival_pc_3              (arrival_pc_3),
        .drain_request             (drain_request),
        .drain_packet              (drain_packet),
        .drain_pc                  (drain_pc),
        .vector_slot_available        (vector_slot_available),
        .vector_write_slot            (vector_write_slot),
        .vector_write_valid           (vector_write_valid),
        .fresh_allowed           (fresh_allowed),
        .credit_q_0                (credit_q[0]),
        .credit_q_1                (credit_q[1]),
        .credit_q_2                (credit_q[2]),
        .credit_q_3                (credit_q[3]),
        .credit_book_next          (credit_book_next),
        .fresh_issue               (fresh_issue),
        .fresh_port_onehot         (fresh_port_onehot),
        .fresh_entry_onehot        (fresh_entry_onehot),
        .any_pins_arrival          (tracker_any_pins_unused),
        .arrival_allocated_0       (arrival_allocated_0),
        .arrival_allocated_1       (arrival_allocated_1),
        .arrival_allocated_2       (arrival_allocated_2),
        .arrival_allocated_3       (arrival_allocated_3),
        .drain_allocated           (drain_allocated),
        .oldest_ready_valid        (oldest_ready_valid),
        .oldest_ready_onehot       (oldest_ready_onehot),
        .oldest_ready_set          (oldest_ready_set),
        .oldest_ready_line         (oldest_ready_line),
        .oldest_ready_port         (oldest_ready_port),
        .oldest_ready_credit_ok    (oldest_ready_credit_ok),
        .oldest_ready_is_write     (oldest_ready_is_write),
        .oldest_ready_is_whole_line   (oldest_ready_is_whole_line),
        .oldest_ready_is_amo       (oldest_ready_is_amo),
        .arrival_book_valid        (arrival_book_valid),
        .arrival_book_entry_onehot (arrival_book_entry_onehot),
        .arrival_book_set          (arrival_book_set),
        .arrival_book_line         (arrival_book_line),
        .arrival_book_port         (arrival_book_port),
        .arrival_book_is_write     (arrival_book_is_write),
        .arrival_book_is_whole_line   (arrival_book_is_whole_line),
        .arrival_book_is_amo       (arrival_book_is_amo),
        .arrival_book_credit_ok    (arrival_book_credit_ok),
        .arrival_book_allowed      (book_arrival_allowed),
        .arrival_book_go           (arrival_book_go),
        .arrival_booked_entry_onehot (arrival_booked_entry_onehot),
        .arrival_booked_line       (arrival_booked_line),
        .arrival_booked_port       (arrival_booked_port),
        .arrival_booked_is_write   (arrival_booked_is_write),
        .arrival_booked_is_amo     (arrival_booked_is_amo),
        .book_entry_onehot         (book_entry_onehot),
        .book_ready_onehot         (book_ready_onehot),
        .issue_entry_onehot        (issue_entry_onehot),
        .entry_packet_flat         (entry_packet_flat),
        .entry_pc_flat             (entry_pc_flat),
        .s2_cpu_valid              (s2_cpu),
        .s2_seat                   (s2_seat),
        .s2_kill                   (s2_kill),
        .s2_answered               (s2_answered),
        .s2_action_valid                 (s2_action_valid),
        .s2_action_code                  (s2_action_code),
        .s2_action_wait_id                    (s2_action_wait_id),
        .s2_train_sent             (s2_train_sent),
        .s2_seat_trained           (s2_seat_trained),
        .s2_seat_pc                (s2_seat_pc),
        .mshr_freed                (mshr_freed),
        .vc_freed                  (vc_freed),
        .nc_freed                  (nc_freed),
        .free_count_q              (tracker_free_cnt),
        .entry_valid             (entry_valid),
        .tracker_empty             (tracker_empty),
        .r_seat                    (r_seat),
        .r_seat_dependency               (r_seat_dependencies)
    );
    wire [LSU_PORTS*RSP_FREE_CNT_WIDTH-1:0] free_now_flat;
    wire [LSU_PORTS*RSP_FREE_CNT_WIDTH-1:0] free_next_flat;
    assign free_now_flat  = {lsu_response_fifo_free_3, lsu_response_fifo_free_2, lsu_response_fifo_free_1, lsu_response_fifo_free_0};
    assign free_next_flat = {lsu_response_fifo_free_next_3, lsu_response_fifo_free_next_2, lsu_response_fifo_free_next_1, lsu_response_fifo_free_next_0};
    wire                 book_entry_issue;
    reg  [PORT_IDX_WIDTH-1:0]    book_port_q;
    reg                  book_is_write_q;
    reg                  book_is_amo_q;
    reg  [LSU_PORTS-1:0] r_is_port;
    reg  [LSU_PORTS-1:0] s1_is_port;
    reg  [LSU_PORTS-1:0] issue_is_port;
    reg  [LSU_PORTS-1:0] credit_next;
    reg  [LSU_PORTS-1:0] credit_book_if_none;
    reg  [LSU_PORTS-1:0] credit_book_if_issue;
    reg  [LSU_PORTS-1:0] port_miss_push_ok;
    reg  [RSP_FREE_CNT_WIDTH:0]      free_now_wide;
    reg                  free_at_least_one;
    reg                  free_at_least_two;
    reg                  free_at_least_three;
    reg                  free_at_least_four;
    reg                  free_at_least_five;
    reg  [LSU_PORTS-1:0] own_push_bound;
    reg  [LSU_PORTS-1:0] rsp_fifo_has_room;
    reg                  miss_push_possible;
    integer room_port_idx;
    always @* begin : rsp_room_proc
        for (room_port_idx = 0; room_port_idx < LSU_PORTS; room_port_idx = room_port_idx + 1)
            rsp_fifo_has_room[room_port_idx] = (free_now_flat[room_port_idx*RSP_FREE_CNT_WIDTH +: RSP_FREE_CNT_WIDTH] != {RSP_FREE_CNT_WIDTH{1'b0}});
        miss_push_possible = (mshr_rsp_valid || nc_rsp_valid) && (&rsp_fifo_has_room);
    end
    integer credit_port_idx;
    always @* begin : credit_next_proc
        for (credit_port_idx = 0; credit_port_idx < LSU_PORTS; credit_port_idx = credit_port_idx + 1) begin
            r_is_port[credit_port_idx]     = r_cpu_q && (r_port == credit_port_idx[PORT_IDX_WIDTH-1:0]);
            s1_is_port[credit_port_idx]    = s1_lsu && !s1_pf && (s1_port == credit_port_idx[PORT_IDX_WIDTH-1:0]);
            issue_is_port[credit_port_idx] = (book_entry_issue && (book_port_q == credit_port_idx[PORT_IDX_WIDTH-1:0])) || (fresh_issue && fresh_port_onehot[credit_port_idx]);
            own_push_bound[credit_port_idx] = (s2_cpu && !s2_kill && (s2_port == credit_port_idx[PORT_IDX_WIDTH-1:0])) || miss_push_possible;
            free_now_wide           = {1'b0, free_now_flat[credit_port_idx*RSP_FREE_CNT_WIDTH +: RSP_FREE_CNT_WIDTH]};
            free_at_least_two          = (free_now_wide >= CREDIT_TWO);
            free_at_least_three        = (free_now_wide >= CREDIT_THREE);
            free_at_least_four         = (free_now_wide >= CREDIT_FOUR);
            free_at_least_five         = (free_now_wide >= CREDIT_FIVE);
            credit_next[credit_port_idx]   = issue_is_port[credit_port_idx]
                                   ? (own_push_bound[credit_port_idx] ? (r_is_port[credit_port_idx] ? free_at_least_five  : free_at_least_four)
                                                                      : (r_is_port[credit_port_idx] ? free_at_least_four  : free_at_least_three))
                                   : (own_push_bound[credit_port_idx] ? (r_is_port[credit_port_idx] ? free_at_least_four  : free_at_least_three)
                                                                      : (r_is_port[credit_port_idx] ? free_at_least_three : free_at_least_two));
            credit_book_if_none[credit_port_idx]  = own_push_bound[credit_port_idx] ? (r_is_port[credit_port_idx] ? free_at_least_four  : free_at_least_three)
                                                                            : (r_is_port[credit_port_idx] ? free_at_least_three : free_at_least_two);
            credit_book_if_issue[credit_port_idx] = own_push_bound[credit_port_idx] ? (r_is_port[credit_port_idx] ? free_at_least_five  : free_at_least_four)
                                                                            : (r_is_port[credit_port_idx] ? free_at_least_four  : free_at_least_three);
            credit_book_next[credit_port_idx] = issue_is_port[credit_port_idx] ? credit_book_if_issue[credit_port_idx] : credit_book_if_none[credit_port_idx];
            free_at_least_one          = (free_now_wide >= CREDIT_ONE);
            port_miss_push_ok[credit_port_idx]  = s1_is_port[credit_port_idx] ? (r_is_port[credit_port_idx] ? free_at_least_three : free_at_least_two)
                                                         : (r_is_port[credit_port_idx] ? free_at_least_two   : free_at_least_one);
        end
    end
    assign miss_rsp_push_ok = &port_miss_push_ok;
    always @(posedge clk) begin : credit_proc
        if (rst) credit_q <= {LSU_PORTS{1'b1}};
        else     credit_q <= credit_next;
    end
    wire entry_credit_ok;
    wire arrival_credit_ok;
    assign entry_credit_ok   = oldest_ready_credit_ok;
    assign arrival_credit_ok = arrival_book_credit_ok;
    wire                   snp_offer_valid;
    wire                   snp_offer_inv;
    wire [SNP_BUF_IDX_WIDTH-1:0]    snp_offer_id;
    wire [LINE_ADDR_WIDTH-1:0] snp_offer_line_addr;
    wire                   snp_offer_gnt;
    wire                   snp_rsp_credit;
    wire                   r_amo_read;
    wire                   s1_amo_read;
    wire                   s2_amo_read;
    wire                   amo_read_busy;
    assign snp_rsp_credit  = (snoop_response_fifo_free != {SNP_RSP_FREE_CNT_WIDTH{1'b0}});
    assign r_amo_read  = r_cpu_q && r_req[REQ_AMO_BIT]  && r_req[REQ_READ_MODIFY_WRITE_BIT]  && !r_req[REQ_IS_WRITE_BIT];
    assign s1_amo_read = s1_lsu  && s1_req[REQ_AMO_BIT] && s1_req[REQ_READ_MODIFY_WRITE_BIT] && !s1_req[REQ_IS_WRITE_BIT];
    assign s2_amo_read = s2_lsu  && s2_req[REQ_AMO_BIT] && s2_req[REQ_READ_MODIFY_WRITE_BIT] && !s2_req[REQ_IS_WRITE_BIT];
    assign amo_read_busy   = r_amo_read || s1_amo_read || s2_amo_read;
    localparam CLEAN_WINDOW_STAGES = 4;
    wire                           clean_issue_now;
    reg  [CLEAN_WINDOW_STAGES-1:0] clean_window_q;
    wire                           clean_in_pipeline;
    wire amo_hold_snoops;
    assign amo_hold_snoops = amo_read_busy || refill_handover_busy || clean_in_pipeline;
    l1d_snoop_buf #(`L1D_PARAMS_PASS) u_snp (
        .clk                  (clk),
        .rst                  (rst),
        .new_snoop_valid      (snoop_request_valid),
        .new_snoop_line_addr  (snoop_request_line_addr),
        .new_snoop_invalidate (snoop_request_invalidate),
        .new_snoop_ready      (snoop_request_ready),
        .amo_lock_snoop_hold  (amo_lock_snoop_hold),
        .amo_lock_line        (amo_lock_line),
        .amo_read_in_pipeline (amo_hold_snoops),
        .amo_lock_set_valid   (s2_amo_read_completed),
        .amo_lock_set_line    (s2_line_addr),
        .offer_valid          (snp_offer_valid),
        .offer_entry_id       (snp_offer_id),
        .offer_line_addr      (snp_offer_line_addr),
        .offer_invalidate     (snp_offer_inv),
        .offer_granted        (snp_offer_gnt),
        .s2_action_valid      (snp_action_valid),
        .s2_action_entry_id   (s2_snp_id),
        .s2_action_code       (snp_action_code),
        .s2_action_wait_id    (snp_action_wait_id),
        .mshr_entry_freed     (mshr_freed),
        .victim_slot_freed    (vc_freed),
        .writeback_pending_mask  (vc_writeback_pending_mask),
        .writeback_pending_lines (vc_slot_line_addr_flat),
        .buffer_empty         ()
    );
    reg                    pf_valid_q;
    reg  [LINE_ADDR_WIDTH-1:0] pf_line_q;
    reg                    pf_unique_q;
    reg                    pf_booked_q;
    wire                   pf_issue;
    wire                   pf_take_new;
    assign pf_take_new            = prefetch_request_valid && !pf_booked_q && (HAS_PF != 0);
    assign prefetch_request_ready = !pf_booked_q;
    wire [REQ_WIDTH-1:0]       pf_packet;
    assign pf_packet = {pf_unique_q, 1'b1, 1'b0, {PORT_IDX_WIDTH{1'b0}}, {AMO_OPERATION_WIDTH{1'b0}}, 1'b0, 1'b0, 1'b0, 1'b1,
                        {ACCESS_SIZE_WIDTH{1'b0}}, {MASTER_ID_WIDTH{1'b0}}, {ROB_IDX_WIDTH{1'b0}}, {pf_line_q, ZERO_OFFSET}, {WRITE_DATA_WIDTH{1'b0}}};
    wire book_valid;
    wire [BOOK_KIND_WIDTH-1:0] book_kind_onehot;
    wire book_now_snoop, book_now_refill, book_now_maintenance;
    wire book_now_entry, book_now_prefetch;
    wire cpu_work_go;
    wire book_now_arrival;
    wire book_now_prefetch_no_arrival;
    wire amo_issued_now;
    wire store_in_flight_next;
    wire s2_amo_served;
    assign amo_issued_now       = (book_entry_issue && book_is_amo_q) || (fresh_issue && fresh_is_amo);
    assign s2_amo_served        = s2_cpu && s2_hit && !s2_kill && s2_req[REQ_AMO_BIT] && s2_req[REQ_READ_MODIFY_WRITE_BIT];
    wire s2_holds_amo;
    assign s2_holds_amo         = s2_cpu && s2_req[REQ_AMO_BIT] && s2_req[REQ_READ_MODIFY_WRITE_BIT];
    assign store_in_flight_next = (book_entry_issue && book_is_write_q) || (fresh_issue && fresh_is_write) ||
                                  (r_cpu_q && r_is_write) || (s1_lsu && !s1_pf && s1_is_write) || s2_amo_served;
    l1d_book_select #(.REFILL_SKIP_CYCLES(REFILL_SKIP_CYCLES + 1), .REFILL_SNP_LOSS_MAX(REFILL_SNP_LOSS_MAX), .BOOK_KIND_WIDTH(BOOK_KIND_WIDTH)) u_book (
        .clk                  (clk),
        .rst                  (rst),
        .snoop_offer_valid    (snp_offer_valid),
        .snoop_credit_ok      (snp_rsp_credit),
        .refill_token_valid   (refill_token_valid),
        .maintenance_token_valid    (maintenance_token_valid),
        .entry_ready_valid    (oldest_ready_valid),
        .entry_credit_ok      (entry_credit_ok),
        .arrival_ready_valid  (arrival_book_valid),
        .arrival_credit_ok    (arrival_credit_ok),
        .prefetch_valid       (pf_valid_q && !pf_booked_q),
        .amo_issued_now       (amo_issued_now),
        .store_in_flight_next (store_in_flight_next),
        .amo_write_next       (s2_holds_amo),
        .book_valid_q         (book_valid),
        .book_kind_onehot_q          (book_kind_onehot),
        .fresh_allowed_q      (fresh_allowed),
        .book_now_snoop       (book_now_snoop),
        .book_now_refill      (book_now_refill),
        .book_now_maintenance       (book_now_maintenance),
        .book_now_entry       (book_now_entry),
        .book_now_arrival     (book_now_arrival),
        .book_now_prefetch    (book_now_prefetch),
        .book_now_prefetch_no_arrival (book_now_prefetch_no_arrival),
        .book_arrival_allowed         (book_arrival_allowed),
        .cpu_work_go                  (cpu_work_go)
    );
    assign book_ready_onehot = {SEATS{book_now_entry}} & oldest_ready_onehot;
    wire                   entry_bookable;
    wire                   arrival_bookable;
    wire                   prefetch_offered;
    assign entry_bookable   = oldest_ready_credit_ok;
    assign arrival_bookable = arrival_book_credit_ok;
    assign prefetch_offered = pf_valid_q && !pf_booked_q;
    assign book_entry_onehot = {SEATS{cpu_work_go}} &
                               (entry_bookable   ? oldest_ready_onehot :
                                arrival_bookable ? arrival_book_entry_onehot : {SEATS{1'b0}});
    wire [LINE_ADDR_WIDTH-1:0] maintenance_token_line_addr;
    assign maintenance_token_line_addr = {{TAG_WIDTH{1'b0}}, maintenance_token_set, BANK_FIELD};
    reg  [LINE_ADDR_WIDTH-1:0] snoop_line_candidate_q;
    reg  [LINE_ADDR_WIDTH-1:0] refill_line_candidate_q;
    reg  [INDEX_WIDTH-1:0]     maintenance_set_candidate_q;
    reg  [LINE_ADDR_WIDTH-1:0] prefetch_line_candidate_q;
    wire [LINE_ADDR_WIDTH-1:0] maintenance_line_candidate;
    wire [LINE_ADDR_WIDTH-1:0] book_line_addr;
    reg  [INDEX_WIDTH-1:0]     book_set_q;
    wire [INDEX_WIDTH-1:0]     book_set_next;
    reg  [SEATS-1:0]          book_entry_onehot_q;
    reg  [SEATS-1:0]          book_entry_sel_q [0:3];
    reg  [SNP_BUF_IDX_WIDTH-1:0]    book_snp_id_q;
    reg                    book_snp_inv_q;
    reg  [MSHR_ID_WIDTH-1:0]   book_mshr_id_q;
    reg  [WAY_WIDTH-1:0]       book_maintenance_way_q;
    reg                    book_maintenance_is_flush_q;
    reg  [PORT_IDX_WIDTH-1:0]      book_port_next;
    reg                    book_is_write_next;
    reg                    book_is_amo_next;
    wire [PORT_IDX_WIDTH-1:0]      book_port_no_arrival;
    wire                   book_is_write_no_arrival;
    wire                   book_is_amo_no_arrival;
    wire [INDEX_WIDTH-1:0] book_set_cpu_work;
    assign book_set_cpu_work = entry_bookable   ? oldest_ready_set :
                               arrival_bookable ? arrival_book_set :
                               prefetch_offered ? pf_line_q[LINE_ADDR_SET_LSB +: INDEX_WIDTH] : {INDEX_WIDTH{1'b0}};
    assign book_set_next = ({INDEX_WIDTH{cpu_work_go}}          & book_set_cpu_work) |
                           ({INDEX_WIDTH{book_now_snoop}}    & snp_offer_line_addr[LINE_ADDR_SET_LSB +: INDEX_WIDTH]) |
                           ({INDEX_WIDTH{book_now_refill}}   & refill_token_line_addr[LINE_ADDR_SET_LSB +: INDEX_WIDTH]) |
                           ({INDEX_WIDTH{book_now_maintenance}}    & maintenance_token_line_addr[LINE_ADDR_SET_LSB +: INDEX_WIDTH]);
    assign book_port_no_arrival     = entry_bookable ? oldest_ready_port     : arrival_bookable ? arrival_book_port     : {PORT_IDX_WIDTH{1'b0}};
    assign book_is_write_no_arrival = entry_bookable ? oldest_ready_is_write : arrival_bookable && arrival_book_is_write;
    assign book_is_amo_no_arrival   = entry_bookable ? oldest_ready_is_amo   : arrival_bookable && arrival_book_is_amo;
    always @* begin : book_fields_next_proc
        book_port_next     = {PORT_IDX_WIDTH{cpu_work_go}} & book_port_no_arrival;
        book_is_write_next = cpu_work_go & book_is_write_no_arrival;
        book_is_amo_next   = cpu_work_go & book_is_amo_no_arrival;
    end
    always @(posedge clk) begin : book_candidate_proc
        snoop_line_candidate_q    <= snp_offer_line_addr;
        refill_line_candidate_q   <= refill_token_line_addr;
        maintenance_set_candidate_q     <= maintenance_token_set;
        prefetch_line_candidate_q <= pf_line_q;
    end
    integer copy_idx;
    always @(posedge clk) begin : book_fields_proc
        if (rst) begin
            book_entry_onehot_q <= {SEATS{1'b0}};
            for (copy_idx = 0; copy_idx < 4; copy_idx = copy_idx + 1) book_entry_sel_q[copy_idx] <= {SEATS{1'b0}};
            pf_booked_q <= 1'b0;
        end else begin
            book_set_q          <= book_set_next;
            book_port_q         <= book_port_next;
            book_is_write_q     <= book_is_write_next;
            book_is_amo_q       <= book_is_amo_next;
            book_entry_onehot_q <= book_entry_onehot;
            for (copy_idx = 0; copy_idx < 4; copy_idx = copy_idx + 1) book_entry_sel_q[copy_idx] <= book_entry_onehot;
            book_snp_id_q          <= snp_offer_id;
            book_snp_inv_q         <= snp_offer_inv;
            book_mshr_id_q          <= refill_token_mshr_id;
            book_maintenance_way_q         <= maintenance_token_way;
            book_maintenance_is_flush_q          <= maintenance_token_is_flush;
            pf_booked_q         <= book_now_prefetch;
        end
    end
    assign clean_issue_now   = book_valid && book_kind_onehot[BOOK_MAINTENANCE_BIT] && !book_maintenance_is_flush_q;
    assign clean_in_pipeline = clean_issue_now || (|clean_window_q);
    always @(posedge clk) begin : clean_window_proc
        if (rst)
            clean_window_q <= {CLEAN_WINDOW_STAGES{1'b0}};
        else
            clean_window_q <= {clean_window_q[CLEAN_WINDOW_STAGES-2:0], clean_issue_now};
    end
    wire snoop_issue;
    wire refill_issue;
    wire maintenance_issue;
    wire book_issue;
    assign snoop_issue      = book_valid && book_kind_onehot[BOOK_SNOOP_BIT]  && snp_offer_valid && (snp_offer_id == book_snp_id_q);
    assign refill_issue     = book_valid && book_kind_onehot[BOOK_REFILL_BIT] && refill_token_valid && (refill_token_mshr_id == book_mshr_id_q);
    assign maintenance_issue      = book_valid && book_kind_onehot[BOOK_MAINTENANCE_BIT]  && maintenance_token_valid;
    assign book_entry_issue = book_valid && book_kind_onehot[BOOK_ENTRY_BIT];
    assign pf_issue         = book_valid && book_kind_onehot[BOOK_PF_BIT];
    assign book_issue       = snoop_issue || refill_issue || maintenance_issue || book_entry_issue || pf_issue;
    assign snp_offer_gnt          = snoop_issue;
    assign refill_token_gnt         = refill_issue;
    assign maintenance_token_gnt          = maintenance_issue;
    assign issue_entry_onehot = {SEATS{book_entry_issue}} & book_entry_onehot_q;
    always @(posedge clk) begin : pf_proc
        if (rst) begin
            pf_valid_q <= 1'b0;
        end else begin
            if (pf_take_new)      pf_valid_q <= 1'b1;
            else if (pf_issue)    pf_valid_q <= 1'b0;
            if (pf_take_new) begin
                pf_line_q   <= prefetch_request_line_addr;
                pf_unique_q <= prefetch_request_unique;
            end
        end
    end
    assign sram_read_set   = book_valid ? book_set_q : fresh_set;
    assign sram_read_en = book_valid || any_pins_arrival;
    reg  [REQ_WIDTH-1:0] booked_entry_packet;
    integer packet_entry_idx;
    integer packet_group_idx;
    localparam PACKET_GROUP_WIDTH = (REQ_WIDTH + 3) / 4;
    always @* begin : booked_entry_packet_proc
        booked_entry_packet = {REQ_WIDTH{1'b0}};
        for (packet_entry_idx = 0; packet_entry_idx < SEATS; packet_entry_idx = packet_entry_idx + 1)
            for (packet_group_idx = 0; packet_group_idx < 4; packet_group_idx = packet_group_idx + 1)
                if (packet_group_idx * PACKET_GROUP_WIDTH < REQ_WIDTH)
                    booked_entry_packet[packet_group_idx*PACKET_GROUP_WIDTH +: PACKET_GROUP_WIDTH] = booked_entry_packet[packet_group_idx*PACKET_GROUP_WIDTH +: PACKET_GROUP_WIDTH] |
                        ({PACKET_GROUP_WIDTH{book_entry_sel_q[packet_group_idx][packet_entry_idx]}} & entry_packet_flat[packet_entry_idx*REQ_WIDTH + packet_group_idx*PACKET_GROUP_WIDTH +: PACKET_GROUP_WIDTH]);
    end
    assign maintenance_line_candidate = {{TAG_WIDTH{1'b0}}, maintenance_set_candidate_q, BANK_FIELD};
    assign book_line_addr = ({LINE_ADDR_WIDTH{book_kind_onehot[BOOK_ENTRY_BIT]}}  & booked_entry_packet[REQ_LINE_ADDR_LSB +: LINE_ADDR_WIDTH]) |
                       ({LINE_ADDR_WIDTH{book_kind_onehot[BOOK_SNOOP_BIT]}}  & snoop_line_candidate_q) |
                       ({LINE_ADDR_WIDTH{book_kind_onehot[BOOK_REFILL_BIT]}} & refill_line_candidate_q) |
                       ({LINE_ADDR_WIDTH{book_kind_onehot[BOOK_MAINTENANCE_BIT]}}  & maintenance_line_candidate) |
                       ({LINE_ADDR_WIDTH{book_kind_onehot[BOOK_PF_BIT]}}     & prefetch_line_candidate_q);
    wire [REQ_WIDTH-1:0] booked_packet;
    assign booked_packet = book_kind_onehot[BOOK_PF_BIT] ? pf_packet : booked_entry_packet;
    wire [1:0] booked_kind;
    assign booked_kind = book_kind_onehot[BOOK_SNOOP_BIT]  ? KIND_SNOOP :
                         book_kind_onehot[BOOK_REFILL_BIT] ? KIND_REFILL :
                         book_kind_onehot[BOOK_MAINTENANCE_BIT]  ? KIND_MAINTENANCE : KIND_LSU;
    reg  [SEAT_IDX_WIDTH-1:0] booked_seat;
    reg  [SEAT_IDX_WIDTH-1:0] fresh_seat;
    integer seat_entry_idx;
    always @* begin : seat_encode_proc
        booked_seat = {SEAT_IDX_WIDTH{1'b0}};
        fresh_seat  = {SEAT_IDX_WIDTH{1'b0}};
        for (seat_entry_idx = 0; seat_entry_idx < SEATS; seat_entry_idx = seat_entry_idx + 1) begin
            if (book_entry_onehot_q[seat_entry_idx]) booked_seat = booked_seat | seat_entry_idx[SEAT_IDX_WIDTH-1:0];
            if (fresh_entry_onehot[seat_entry_idx])  fresh_seat  = fresh_seat  | seat_entry_idx[SEAT_IDX_WIDTH-1:0];
        end
    end
    always @(posedge clk) begin : stage_r_load_proc
        if (rst) begin
            r_valid <= 1'b0;
            r_cpu_q <= 1'b0;
            r_fresh_issue  <= 1'b0;
        end else begin
            r_valid <= book_issue || fresh_issue;
            r_cpu_q <= book_entry_issue || fresh_issue;
            r_fresh_issue  <= fresh_issue;
            r_kind  <= book_valid ? booked_kind : KIND_LSU;
            r_req   <= book_valid ? booked_packet : fresh_packet;
            r_line_addr  <= book_valid ? book_line_addr : fresh_line_addr;
            r_seat  <= book_valid ? booked_seat : fresh_seat;
            r_mshr_id   <= book_mshr_id_q;
            r_maintenance_way  <= book_maintenance_way_q;
            r_maintenance_is_flush   <= book_maintenance_is_flush_q;
            r_snp_inv  <= book_snp_inv_q;
            r_snp_id   <= book_snp_id_q;
        end
    end
endmodule
`default_nettype wire
`endif
