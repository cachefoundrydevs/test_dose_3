`ifndef L1D_REQ_TRACKER_V
`define L1D_REQ_TRACKER_V
`default_nettype none
`include "l1d_defines.vh"
module l1d_req_tracker #(
    `L1D_PARAMS,
    parameter BANK_ID = 0
) (
    clk, rst, arrival_request_0, arrival_request_1, arrival_request_2, arrival_request_3,
    arrival_packet_0, arrival_packet_1, arrival_packet_2, arrival_packet_3, arrival_pc_0, arrival_pc_1,
    arrival_pc_2, arrival_pc_3, drain_request, drain_packet, drain_pc, vector_slot_available,
    vector_write_slot, vector_write_valid, fresh_allowed, credit_q_0, credit_q_1, credit_q_2,
    credit_q_3, credit_book_next, fresh_issue, fresh_port_onehot, fresh_entry_onehot, any_pins_arrival, arrival_allocated_0,
    arrival_allocated_1, arrival_allocated_2, arrival_allocated_3, drain_allocated, oldest_ready_valid, oldest_ready_onehot,
    oldest_ready_set, oldest_ready_line, oldest_ready_port, oldest_ready_credit_ok, oldest_ready_is_write, oldest_ready_is_whole_line, oldest_ready_is_amo,
    arrival_book_valid, arrival_book_entry_onehot, arrival_book_set, arrival_book_line, arrival_book_port, arrival_book_is_write,
    arrival_book_is_whole_line, arrival_book_is_amo, arrival_book_credit_ok, arrival_book_allowed, arrival_book_go, arrival_booked_entry_onehot, arrival_booked_line,
    arrival_booked_port, arrival_booked_is_write, arrival_booked_is_amo, book_entry_onehot, book_ready_onehot, issue_entry_onehot, entry_packet_flat, entry_pc_flat,
    s2_cpu_valid, s2_seat, s2_kill, s2_answered, s2_action_valid, s2_action_code,
    s2_action_wait_id, s2_train_sent, s2_seat_trained, s2_seat_pc, mshr_freed, vc_freed,
    nc_freed, free_count_q, entry_valid, tracker_empty,
    r_seat, r_seat_dependency
);
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"
    input  wire clk;
    input  wire rst;
    input  wire arrival_request_0;
    input  wire arrival_request_1;
    input  wire arrival_request_2;
    input  wire arrival_request_3;
    input  wire [REQ_WIDTH-1:0]  arrival_packet_0;
    input  wire [REQ_WIDTH-1:0]  arrival_packet_1;
    input  wire [REQ_WIDTH-1:0]  arrival_packet_2;
    input  wire [REQ_WIDTH-1:0]  arrival_packet_3;
    input  wire [PC_WIDTH-1:0]             arrival_pc_0;
    input  wire [PC_WIDTH-1:0]             arrival_pc_1;
    input  wire [PC_WIDTH-1:0]             arrival_pc_2;
    input  wire [PC_WIDTH-1:0]             arrival_pc_3;
    input  wire drain_request;
    input  wire [REQ_WIDTH-1:0]  drain_packet;
    input  wire [PC_WIDTH-1:0]             drain_pc;
    input  wire vector_slot_available;
    input  wire [VECTOR_SLOT_IDX_WIDTH-1:0] vector_write_slot;
    output wire vector_write_valid;
    input  wire fresh_allowed;
    input  wire credit_q_0;
    input  wire credit_q_1;
    input  wire credit_q_2;
    input  wire credit_q_3;
    input  wire [LSU_PORTS-1:0] credit_book_next;
    output wire fresh_issue;
    output wire [3:0]                  fresh_port_onehot;
    output wire [TRACKER_ENTRIES-1:0]      fresh_entry_onehot;
    output wire any_pins_arrival;
    output wire arrival_allocated_0;
    output wire arrival_allocated_1;
    output wire arrival_allocated_2;
    output wire arrival_allocated_3;
    output wire drain_allocated;
    output wire oldest_ready_valid;
    output wire [TRACKER_ENTRIES-1:0]      oldest_ready_onehot;
    output wire [INDEX_WIDTH-1:0] oldest_ready_set;
    output wire [LINE_ADDR_WIDTH-1:0] oldest_ready_line;
    output wire [PORT_IDX_WIDTH-1:0] oldest_ready_port;
    output wire oldest_ready_credit_ok;
    output wire oldest_ready_is_write;
    output wire oldest_ready_is_whole_line;
    output wire oldest_ready_is_amo;
    output wire arrival_book_valid;
    output wire [TRACKER_ENTRIES-1:0]      arrival_book_entry_onehot;
    output wire [INDEX_WIDTH-1:0] arrival_book_set;
    output wire [LINE_ADDR_WIDTH-1:0] arrival_book_line;
    output wire [PORT_IDX_WIDTH-1:0] arrival_book_port;
    output wire arrival_book_is_write;
    output wire arrival_book_is_whole_line;
    output wire arrival_book_is_amo;
    output wire arrival_book_credit_ok;
    input  wire arrival_book_allowed;
    output wire arrival_book_go;
    output wire [TRACKER_ENTRIES-1:0]      arrival_booked_entry_onehot;
    output wire [LINE_ADDR_WIDTH-1:0]      arrival_booked_line;
    output wire [PORT_IDX_WIDTH-1:0]           arrival_booked_port;
    output wire                        arrival_booked_is_write;
    output wire                        arrival_booked_is_amo;
    input  wire [TRACKER_ENTRIES-1:0]      book_entry_onehot;
    input  wire [TRACKER_ENTRIES-1:0]      book_ready_onehot;
    input  wire [TRACKER_ENTRIES-1:0]      issue_entry_onehot;
    output wire [TRACKER_ENTRIES*REQ_WIDTH-1:0] entry_packet_flat;
    output wire [TRACKER_ENTRIES*PC_WIDTH-1:0] entry_pc_flat;
    input  wire s2_cpu_valid;
    input  wire [SEAT_IDX_WIDTH-1:0] s2_seat;
    input  wire s2_kill;
    input  wire s2_answered;
    input  wire s2_action_valid;
    input  wire [2:0]                  s2_action_code;
    input  wire [WAIT_ID_WIDTH-1:0]  s2_action_wait_id;
    input  wire s2_train_sent;
    output wire s2_seat_trained;
    output wire [PC_WIDTH-1:0]             s2_seat_pc;
    input  wire [MSHR_ENTRIES-1:0]     mshr_freed;
    input  wire [VC_SLOTS-1:0]         vc_freed;
    input  wire nc_freed;
    input  wire [SEAT_IDX_WIDTH-1:0] r_seat;
    output wire [TRACKER_ENTRIES-1:0] r_seat_dependency;
    output reg  [TRACKER_FREE_CNT_WIDTH-1:0] free_count_q;
    output wire [TRACKER_ENTRIES-1:0]      entry_valid;
    output wire tracker_empty;
    localparam ENTRIES          = TRACKER_ENTRIES;
    localparam SOURCES          = LSU_PORTS + 1;
    localparam RANK_WIDTH      = 3;
    localparam ALLOCATE_MAX          = (TRACKER_ALLOCATE_MAX < SOURCES) ? TRACKER_ALLOCATE_MAX : SOURCES;
    localparam REQ_SET_LSB  = REQ_ADDR_LSB + OFFSET_WIDTH + LINE_ADDR_SET_LSB;
    localparam REQ_LINE_ADDR_LSB = REQ_ADDR_LSB + OFFSET_WIDTH;
    localparam [TRACKER_FREE_CNT_WIDTH-1:0] ENTRIES_COUNT = ENTRIES;
    localparam [REQ_WIDTH-1:0] VECTOR_SLOT_MASK = {{(REQ_WIDTH-VECTOR_SLOT_IDX_WIDTH){1'b0}}, {VECTOR_SLOT_IDX_WIDTH{1'b1}}} << REQ_DATA_LSB;
    reg  [ENTRIES-1:0]           valid_q;
    reg  [ENTRIES-1:0]           valid_copy_q;
    reg  [TRACKER_STATE_WIDTH-1:0]  state_q [0:ENTRIES-1];
    reg  [REQ_WIDTH-1:0]        packet_q [0:ENTRIES-1];
    reg  [PC_WIDTH-1:0]         pc_q [0:ENTRIES-1];
    reg  [INDEX_WIDTH-1:0]      set_q [0:ENTRIES-1];
    reg  [ENTRIES-1:0]           write_q;
    reg  [ENTRIES-1:0]           dependency_q [0:ENTRIES-1];
    reg  [MSHR_ENTRIES-1:0] wait_mshr_q [0:ENTRIES-1];
    reg  [VC_SLOTS-1:0]     wait_vc_q [0:ENTRIES-1];
    reg  [ENTRIES-1:0]           wait_nc_q;
    reg  [ENTRIES-1:0]           trained_q;
    wire [SOURCES-1:0]       source_valid;
    wire [SOURCES*REQ_WIDTH-1:0] source_packet;
    wire [SOURCES*PC_WIDTH-1:0]  source_pc;
    wire [SOURCES-1:0]       source_write;
    wire [SOURCES-1:0]       source_whole_line;
    wire [SOURCES-1:0]       source_line_store;
    wire [SOURCES-1:0]       source_place_ok;
    wire [SOURCES-1:0]       eligible;
    wire [SOURCES*INDEX_WIDTH-1:0] source_set;
    wire [SOURCES-1:0]       source_credit_ok;
    assign source_valid  = {drain_request, arrival_request_3, arrival_request_2, arrival_request_1, arrival_request_0};
    assign source_packet = {drain_packet, arrival_packet_3, arrival_packet_2, arrival_packet_1, arrival_packet_0};
    assign source_pc     = {drain_pc, arrival_pc_3, arrival_pc_2, arrival_pc_1, arrival_pc_0};
    genvar source_idx;
    generate
        for (source_idx = 0; source_idx < SOURCES; source_idx = source_idx + 1) begin : g_source
            assign source_write[source_idx]      = source_packet[source_idx*REQ_WIDTH + REQ_IS_WRITE_BIT];
            assign source_whole_line[source_idx]    = source_packet[source_idx*REQ_WIDTH + REQ_WHOLE_LINE_BIT];
            assign source_line_store[source_idx] = source_whole_line[source_idx] & source_write[source_idx];
            assign source_place_ok[source_idx]   = !source_line_store[source_idx] | vector_slot_available;
            assign eligible[source_idx]       = source_valid[source_idx] & source_place_ok[source_idx];
            assign source_set[source_idx*INDEX_WIDTH +: INDEX_WIDTH] = source_packet[source_idx*REQ_WIDTH + REQ_SET_LSB +: INDEX_WIDTH];
            assign source_credit_ok[source_idx]  = credit_book_next[source_packet[source_idx*REQ_WIDTH + REQ_PORT_LSB +: PORT_IDX_WIDTH]];
        end
    endgenerate
    assign any_pins_arrival = |source_valid[LSU_PORTS-1:0];
    reg  [RANK_WIDTH-1:0] source_rank [0:SOURCES-1];
    integer rank_source_idx;
    integer rank_lower_idx;
    always @* begin
        for (rank_source_idx = 0; rank_source_idx < SOURCES; rank_source_idx = rank_source_idx + 1) begin
            source_rank[rank_source_idx] = {RANK_WIDTH{1'b0}};
            for (rank_lower_idx = 0; rank_lower_idx < rank_source_idx; rank_lower_idx = rank_lower_idx + 1)
                source_rank[rank_source_idx] = eligible[rank_lower_idx] ?
                                 {source_rank[rank_source_idx][1] | source_rank[rank_source_idx][2],
                                  source_rank[rank_source_idx][0], ~source_rank[rank_source_idx][2]} :
                                 source_rank[rank_source_idx];
        end
    end
    wire [SOURCES-1:0] source_allocate;
    wire [ENTRIES:0]   free_room;
    reg  [ENTRIES:0]   free_room_q;
    reg  [ENTRIES:0]   free_room_copy_q;
    assign free_room = free_room_q;
    genvar allocate_source_idx;
    generate
        for (allocate_source_idx = 0; allocate_source_idx < SOURCES; allocate_source_idx = allocate_source_idx + 1) begin : g_allocate
            wire rank_in_room;
            wire rank_in_max;
            assign rank_in_room = ((source_rank[allocate_source_idx] == 3'b000) && free_room[0]) ||
                                  ((source_rank[allocate_source_idx] == 3'b001) && free_room[1]) ||
                                  ((source_rank[allocate_source_idx] == 3'b011) && free_room[2]) ||
                                  ((source_rank[allocate_source_idx] == 3'b111) && free_room[3]) ||
                                  ((source_rank[allocate_source_idx] == 3'b110) && free_room[4]);
            assign rank_in_max  = ((source_rank[allocate_source_idx] == 3'b000) && (0 < ALLOCATE_MAX)) ||
                                  ((source_rank[allocate_source_idx] == 3'b001) && (1 < ALLOCATE_MAX)) ||
                                  ((source_rank[allocate_source_idx] == 3'b011) && (2 < ALLOCATE_MAX)) ||
                                  ((source_rank[allocate_source_idx] == 3'b111) && (3 < ALLOCATE_MAX)) ||
                                  ((source_rank[allocate_source_idx] == 3'b110) && (4 < ALLOCATE_MAX));
            assign source_allocate[allocate_source_idx] = eligible[allocate_source_idx] & rank_in_room & rank_in_max;
        end
    endgenerate
    assign arrival_allocated_0 = source_allocate[0];
    assign arrival_allocated_1 = source_allocate[1];
    assign arrival_allocated_2 = source_allocate[2];
    assign arrival_allocated_3 = source_allocate[3];
    assign drain_allocated     = source_allocate[LSU_PORTS];
    assign vector_write_valid     = |(source_allocate & source_line_store);
    wire [ALLOCATE_MAX*ENTRIES-1:0] free_pick;
    reg  [ALLOCATE_MAX*ENTRIES-1:0] free_pick_q;
    generate
        if (ALLOCATE_MAX <= 2) begin : g_pick_chain
            wire [ENTRIES-1:0] free_now;
            wire [ENTRIES-1:0] first_free;
            wire [ENTRIES-1:0] rest_free;
            wire [ENTRIES-1:0] second_free;
            assign free_now = ~valid_q;
            genvar chain_entry_idx;
            for (chain_entry_idx = 0; chain_entry_idx < ENTRIES; chain_entry_idx = chain_entry_idx + 1) begin : g_chain
                if (chain_entry_idx == 0) begin : g_first
                    assign first_free[chain_entry_idx]  = free_now[chain_entry_idx];
                    assign second_free[chain_entry_idx] = 1'b0;
                end else begin : g_rest
                    assign first_free[chain_entry_idx]  = free_now[chain_entry_idx] & ~|free_now[chain_entry_idx-1:0];
                    assign second_free[chain_entry_idx] = rest_free[chain_entry_idx] & ~|rest_free[chain_entry_idx-1:0];
                end
            end
            assign rest_free = free_now & ~first_free;
            assign free_pick[0 +: ENTRIES] = first_free;
            if (ALLOCATE_MAX == 2) begin : g_two
                assign free_pick[ENTRIES +: ENTRIES] = second_free;
            end
        end else begin : g_pick_count
            reg [RANK_WIDTH-1:0] free_below [0:ENTRIES-1];
            integer below_entry_idx;
            integer below_lower_idx;
            always @* begin
                for (below_entry_idx = 0; below_entry_idx < ENTRIES; below_entry_idx = below_entry_idx + 1) begin
                    free_below[below_entry_idx] = {RANK_WIDTH{1'b0}};
                    for (below_lower_idx = 0; below_lower_idx < below_entry_idx; below_lower_idx = below_lower_idx + 1)
                        free_below[below_entry_idx] = ~valid_q[below_lower_idx] ?
                                               {free_below[below_entry_idx][1] | free_below[below_entry_idx][2],
                                                free_below[below_entry_idx][0], ~free_below[below_entry_idx][2]} :
                                               free_below[below_entry_idx];
                end
            end
            genvar pick_rank_idx, pick_entry_idx;
            for (pick_rank_idx = 0; pick_rank_idx < ALLOCATE_MAX; pick_rank_idx = pick_rank_idx + 1) begin : g_pick_rank
                for (pick_entry_idx = 0; pick_entry_idx < ENTRIES; pick_entry_idx = pick_entry_idx + 1) begin : g_pick_entry
                    assign free_pick[pick_rank_idx*ENTRIES + pick_entry_idx] = free_pick_q[pick_rank_idx*ENTRIES + pick_entry_idx];
                end
            end
        end
    endgenerate
    reg  [ALLOCATE_MAX-1:0] rank_onehot [0:SOURCES-1];
    reg  [ALLOCATE_MAX-1:0] rank_allocate;
    integer onehot_source_idx;
    integer onehot_rank_idx;
    always @* begin
        rank_allocate = {ALLOCATE_MAX{1'b0}};
        for (onehot_source_idx = 0; onehot_source_idx < SOURCES; onehot_source_idx = onehot_source_idx + 1)
            for (onehot_rank_idx = 0; onehot_rank_idx < ALLOCATE_MAX; onehot_rank_idx = onehot_rank_idx + 1) begin
                rank_onehot[onehot_source_idx][onehot_rank_idx] = eligible[onehot_source_idx] &&
                    (source_rank[onehot_source_idx] == ((onehot_rank_idx < RANK_WIDTH) ? ((1 << onehot_rank_idx) - 1) :
                                      (((1 << RANK_WIDTH) - 1) & ~((1 << (onehot_rank_idx - RANK_WIDTH)) - 1))));
                rank_allocate[onehot_rank_idx] = rank_allocate[onehot_rank_idx] | (rank_onehot[onehot_source_idx][onehot_rank_idx] & free_room_copy_q[onehot_rank_idx]);
            end
    end
    reg  [ENTRIES-1:0] source_entry [0:SOURCES-1];
    reg  [SOURCES-1:0] data_sel [0:ENTRIES-1];
    reg  [ENTRIES-1:0] allocate_en;
    reg  [ALLOCATE_MAX*ENTRIES-1:0] age_group_onehot;
    integer select_source_idx;
    integer select_rank_idx;
    integer select_entry_idx;
    always @* begin
        for (select_source_idx = 0; select_source_idx < SOURCES; select_source_idx = select_source_idx + 1) begin
            source_entry[select_source_idx] = {ENTRIES{1'b0}};
            for (select_rank_idx = 0; select_rank_idx < ALLOCATE_MAX; select_rank_idx = select_rank_idx + 1)
                if (source_rank[select_source_idx] == ((select_rank_idx < RANK_WIDTH) ? ((1 << select_rank_idx) - 1) :
                                     (((1 << RANK_WIDTH) - 1) & ~((1 << (select_rank_idx - RANK_WIDTH)) - 1))))
                    source_entry[select_source_idx] = source_entry[select_source_idx] | free_pick[select_rank_idx*ENTRIES +: ENTRIES];
        end
        for (select_entry_idx = 0; select_entry_idx < ENTRIES; select_entry_idx = select_entry_idx + 1) begin
            allocate_en[select_entry_idx] = 1'b0;
            for (select_source_idx = 0; select_source_idx < SOURCES; select_source_idx = select_source_idx + 1) begin
                data_sel[select_entry_idx][select_source_idx] = eligible[select_source_idx] & source_entry[select_source_idx][select_entry_idx];
                allocate_en[select_entry_idx] = allocate_en[select_entry_idx] |
                    ((select_source_idx < ALLOCATE_MAX) &&
                     rank_allocate[(select_source_idx < ALLOCATE_MAX) ? select_source_idx : 0] &&
                     free_pick[((select_source_idx < ALLOCATE_MAX) ? select_source_idx : 0)*ENTRIES + select_entry_idx]);
            end
        end
        for (select_rank_idx = 0; select_rank_idx < ALLOCATE_MAX; select_rank_idx = select_rank_idx + 1) begin
            age_group_onehot[select_rank_idx*ENTRIES +: ENTRIES] = {ENTRIES{1'b0}};
            for (select_source_idx = 0; select_source_idx < SOURCES; select_source_idx = select_source_idx + 1)
                if ((select_source_idx == select_rank_idx) && rank_allocate[select_rank_idx])
                    age_group_onehot[select_rank_idx*ENTRIES +: ENTRIES] = age_group_onehot[select_rank_idx*ENTRIES +: ENTRIES] | free_pick[select_rank_idx*ENTRIES +: ENTRIES];
        end
    end
    reg  [REQ_WIDTH-1:0] load_packet [0:ENTRIES-1];
    reg  [PC_WIDTH-1:0]  load_pc [0:ENTRIES-1];
    reg  [ENTRIES-1:0]    load_line_store;
    integer load_entry_idx;
    integer load_source_idx;
    always @* begin
        for (load_entry_idx = 0; load_entry_idx < ENTRIES; load_entry_idx = load_entry_idx + 1) begin
            load_packet[load_entry_idx]     = {REQ_WIDTH{1'b0}};
            load_pc[load_entry_idx]         = {PC_WIDTH{1'b0}};
            load_line_store[load_entry_idx] = 1'b0;
            for (load_source_idx = 0; load_source_idx < SOURCES; load_source_idx = load_source_idx + 1) begin
                load_packet[load_entry_idx] = load_packet[load_entry_idx] | ({REQ_WIDTH{data_sel[load_entry_idx][load_source_idx]}} & source_packet[load_source_idx*REQ_WIDTH +: REQ_WIDTH]);
                load_pc[load_entry_idx]     = load_pc[load_entry_idx]     | ({PC_WIDTH{data_sel[load_entry_idx][load_source_idx]}}  & source_pc[load_source_idx*PC_WIDTH +: PC_WIDTH]);
                load_line_store[load_entry_idx] = load_line_store[load_entry_idx] | (data_sel[load_entry_idx][load_source_idx] & source_line_store[load_source_idx]);
            end
            if (load_line_store[load_entry_idx])
                load_packet[load_entry_idx] = (load_packet[load_entry_idx] & ~VECTOR_SLOT_MASK) |
                                        ({{(REQ_WIDTH-VECTOR_SLOT_IDX_WIDTH){1'b0}}, vector_write_slot} << REQ_DATA_LSB);
        end
    end
    wire [3:0] port_credit;
    reg  [LSU_PORTS-1:0] lowest_req;
    reg  [LSU_PORTS-1:0] lowest_port;
    reg                  lowest_credit;
    reg                  lower_req_seen;
    integer lowest_port_idx;
    assign port_credit = {credit_q_3, credit_q_2, credit_q_1, credit_q_0};
    always @* begin
        lowest_credit  = 1'b0;
        lower_req_seen = 1'b0;
        for (lowest_port_idx = 0; lowest_port_idx < LSU_PORTS; lowest_port_idx = lowest_port_idx + 1) begin
            lowest_req[lowest_port_idx]  = source_valid[lowest_port_idx] & ~|(source_valid[LSU_PORTS-1:0] & ~({LSU_PORTS{1'b1}} << lowest_port_idx));
            lower_req_seen       = lower_req_seen | source_valid[lowest_port_idx];
            lowest_port[lowest_port_idx] = lowest_req[lowest_port_idx] & source_allocate[lowest_port_idx];
            lowest_credit        = lowest_credit | (lowest_port[lowest_port_idx] & port_credit[lowest_port_idx]);
        end
    end
    assign fresh_issue        = fresh_allowed & (|lowest_port) & lowest_credit;
    assign fresh_port_onehot  = lowest_port;
    assign fresh_entry_onehot = free_pick[0 +: ENTRIES];
    wire [ENTRIES-1:0] freed_now;
    reg  [ENTRIES-1:0] new_dependency [0:SOURCES-1];
    reg           same_set_pair;
    integer dependency_source_idx;
    integer dependency_entry_idx;
    integer dependency_lower_idx;
    reg  [ENTRIES-1:0] older_dependency [0:SOURCES-1];
    reg  [SOURCES-1:0] lower_pair [0:SOURCES-1];
    always @* begin
        for (dependency_source_idx = 0; dependency_source_idx < SOURCES; dependency_source_idx = dependency_source_idx + 1) begin
            for (dependency_entry_idx = 0; dependency_entry_idx < ENTRIES; dependency_entry_idx = dependency_entry_idx + 1)
                older_dependency[dependency_source_idx][dependency_entry_idx] = (source_write[dependency_source_idx] ? valid_q[dependency_entry_idx]
                                                                : (valid_q[dependency_entry_idx] & write_q[dependency_entry_idx])) &
                                             (set_q[dependency_entry_idx] == source_set[dependency_source_idx*INDEX_WIDTH +: INDEX_WIDTH]);
            new_dependency[dependency_source_idx]   = older_dependency[dependency_source_idx] & ~freed_now;
            lower_pair[dependency_source_idx] = {SOURCES{1'b0}};
            for (dependency_lower_idx = 0; dependency_lower_idx < dependency_source_idx; dependency_lower_idx = dependency_lower_idx + 1) begin
                same_set_pair = source_allocate[dependency_lower_idx] &&
                                (source_set[dependency_lower_idx*INDEX_WIDTH +: INDEX_WIDTH] == source_set[dependency_source_idx*INDEX_WIDTH +: INDEX_WIDTH]) &&
                                (source_write[dependency_lower_idx] || source_write[dependency_source_idx]);
                lower_pair[dependency_source_idx][dependency_lower_idx] = eligible[dependency_lower_idx] &&
                    (source_set[dependency_lower_idx*INDEX_WIDTH +: INDEX_WIDTH] == source_set[dependency_source_idx*INDEX_WIDTH +: INDEX_WIDTH]) &&
                    (source_write[dependency_lower_idx] || source_write[dependency_source_idx]);
                if (same_set_pair)
                    new_dependency[dependency_source_idx] = new_dependency[dependency_source_idx] | source_entry[dependency_lower_idx];
            end
        end
    end
    reg  [ENTRIES-1:0] rank_older_dependency [0:ALLOCATE_MAX-1];
    reg  [ALLOCATE_MAX-1:0] rank_pair [0:ALLOCATE_MAX-1];
    reg  [ENTRIES-1:0] load_dependency [0:ENTRIES-1];
    reg  [ENTRIES-1:0] load_dependency_older [0:ENTRIES-1];
    reg  [ENTRIES-1:0] load_dependency_lower [0:ENTRIES-1];
    integer rank_dependency_idx;
    integer rank_dependency_source_idx;
    integer rank_dependency_lower_idx;
    integer load_dependency_entry_idx;
    integer load_dependency_rank_idx;
    integer load_dependency_lower_idx;
    always @* begin
        for (rank_dependency_idx = 0; rank_dependency_idx < ALLOCATE_MAX; rank_dependency_idx = rank_dependency_idx + 1) begin
            rank_older_dependency[rank_dependency_idx] = {ENTRIES{1'b0}};
            rank_pair[rank_dependency_idx]     = {ALLOCATE_MAX{1'b0}};
            for (rank_dependency_source_idx = 0; rank_dependency_source_idx < SOURCES; rank_dependency_source_idx = rank_dependency_source_idx + 1) begin
                if (rank_onehot[rank_dependency_source_idx][rank_dependency_idx])
                    rank_older_dependency[rank_dependency_idx] = rank_older_dependency[rank_dependency_idx] | older_dependency[rank_dependency_source_idx];
                for (rank_dependency_lower_idx = 0; rank_dependency_lower_idx < SOURCES; rank_dependency_lower_idx = rank_dependency_lower_idx + 1)
                    if (rank_onehot[rank_dependency_source_idx][rank_dependency_idx] && lower_pair[rank_dependency_source_idx][rank_dependency_lower_idx])
                        rank_pair[rank_dependency_idx] = rank_pair[rank_dependency_idx] | rank_onehot[rank_dependency_lower_idx];
            end
        end
        for (load_dependency_entry_idx = 0; load_dependency_entry_idx < ENTRIES; load_dependency_entry_idx = load_dependency_entry_idx + 1) begin
            load_dependency_older[load_dependency_entry_idx] = {ENTRIES{1'b0}};
            load_dependency_lower[load_dependency_entry_idx] = {ENTRIES{1'b0}};
            for (load_dependency_rank_idx = 0; load_dependency_rank_idx < ALLOCATE_MAX; load_dependency_rank_idx = load_dependency_rank_idx + 1) begin
                if (free_pick[load_dependency_rank_idx*ENTRIES + load_dependency_entry_idx])
                    load_dependency_older[load_dependency_entry_idx] = load_dependency_older[load_dependency_entry_idx] | rank_older_dependency[load_dependency_rank_idx];
                for (load_dependency_lower_idx = 0; load_dependency_lower_idx < ALLOCATE_MAX; load_dependency_lower_idx = load_dependency_lower_idx + 1)
                    if (free_pick[load_dependency_rank_idx*ENTRIES + load_dependency_entry_idx] && rank_pair[load_dependency_rank_idx][load_dependency_lower_idx])
                        load_dependency_lower[load_dependency_entry_idx] = load_dependency_lower[load_dependency_entry_idx] | free_pick[load_dependency_lower_idx*ENTRIES +: ENTRIES];
            end
            load_dependency[load_dependency_entry_idx] = (load_dependency_older[load_dependency_entry_idx] & ~freed_now) | load_dependency_lower[load_dependency_entry_idx];
        end
    end
    reg  [SOURCES-1:0] arrival_candidate;
    reg  [SOURCES-1:0] arrival_pick;
    reg           arrival_seen;
    integer arrival_source_idx;
    reg  [ALLOCATE_MAX-1:0] pick_any;
    reg  [SOURCES-1:0] pair_block;
    reg  [SOURCES-1:0] candidate_no_fresh;
    reg  [SOURCES-1:0] candidate_fresh;
    reg  [SOURCES-1:0] pick_no_fresh;
    reg  [SOURCES-1:0] pick_fresh;
    integer pick_any_rank_idx;
    integer pair_lower_idx;
    reg  [SOURCES-1:0] older_zero;
    integer older_zero_source_idx;
    always @* begin
        for (older_zero_source_idx = 0; older_zero_source_idx < SOURCES; older_zero_source_idx = older_zero_source_idx + 1)
            older_zero[older_zero_source_idx] = (older_dependency[older_zero_source_idx] == {ENTRIES{1'b0}});
    end
    always @* begin
        for (pick_any_rank_idx = 0; pick_any_rank_idx < ALLOCATE_MAX; pick_any_rank_idx = pick_any_rank_idx + 1)
            pick_any[pick_any_rank_idx] = |free_pick[pick_any_rank_idx*ENTRIES +: ENTRIES];
        arrival_seen = 1'b0;
        for (arrival_source_idx = 0; arrival_source_idx < SOURCES; arrival_source_idx = arrival_source_idx + 1) begin
            pair_block[arrival_source_idx] = 1'b0;
            for (pair_lower_idx = 0; pair_lower_idx < SOURCES; pair_lower_idx = pair_lower_idx + 1)
                if (lower_pair[arrival_source_idx][pair_lower_idx])
                    pair_block[arrival_source_idx] = pair_block[arrival_source_idx] | (|(rank_onehot[pair_lower_idx] & pick_any));
            candidate_no_fresh[arrival_source_idx] = source_allocate[arrival_source_idx] && older_zero[arrival_source_idx] && !pair_block[arrival_source_idx];
            candidate_fresh[arrival_source_idx]   = candidate_no_fresh[arrival_source_idx] &&
                                   !((source_rank[arrival_source_idx] == {RANK_WIDTH{1'b0}}) && (arrival_source_idx < LSU_PORTS));
        end
        for (arrival_source_idx = 0; arrival_source_idx < SOURCES; arrival_source_idx = arrival_source_idx + 1) begin
            pick_no_fresh[arrival_source_idx] = candidate_no_fresh[arrival_source_idx] && !(|(candidate_no_fresh & ~({SOURCES{1'b1}} << arrival_source_idx)));
            pick_fresh[arrival_source_idx]   = candidate_fresh[arrival_source_idx]   && !(|(candidate_fresh   & ~({SOURCES{1'b1}} << arrival_source_idx)));
            arrival_candidate[arrival_source_idx] = fresh_issue ? candidate_fresh[arrival_source_idx] : candidate_no_fresh[arrival_source_idx];
            arrival_pick[arrival_source_idx] = fresh_issue ? pick_fresh[arrival_source_idx] : pick_no_fresh[arrival_source_idx];
            arrival_seen         = arrival_seen || arrival_candidate[arrival_source_idx];
        end
    end
    reg  [ENTRIES-1:0]          book_entry;
    reg  [REQ_WIDTH-1:0]       book_packet;
    reg  [ENTRIES-1:0]          book_entry_no_fresh;
    reg  [ENTRIES-1:0]          book_entry_fresh;
    reg  [REQ_WIDTH-1:0]       book_packet_no_fresh;
    reg  [REQ_WIDTH-1:0]       book_packet_fresh;
    integer book_select_source_idx;
    always @* begin
        book_entry_no_fresh  = {ENTRIES{1'b0}};
        book_entry_fresh    = {ENTRIES{1'b0}};
        book_packet_no_fresh = {REQ_WIDTH{1'b0}};
        book_packet_fresh   = {REQ_WIDTH{1'b0}};
        for (book_select_source_idx = 0; book_select_source_idx < SOURCES; book_select_source_idx = book_select_source_idx + 1) begin
            book_entry_no_fresh  = book_entry_no_fresh  | ({ENTRIES{pick_no_fresh[book_select_source_idx]}}    & source_entry[book_select_source_idx]);
            book_entry_fresh    = book_entry_fresh    | ({ENTRIES{pick_fresh[book_select_source_idx]}}      & source_entry[book_select_source_idx]);
            book_packet_no_fresh = book_packet_no_fresh | ({REQ_WIDTH{pick_no_fresh[book_select_source_idx]}} & source_packet[book_select_source_idx*REQ_WIDTH +: REQ_WIDTH]);
            book_packet_fresh   = book_packet_fresh   | ({REQ_WIDTH{pick_fresh[book_select_source_idx]}}   & source_packet[book_select_source_idx*REQ_WIDTH +: REQ_WIDTH]);
        end
        book_entry  = fresh_issue ? book_entry_fresh  : book_entry_no_fresh;
        book_packet = fresh_issue ? book_packet_fresh : book_packet_no_fresh;
    end
    assign arrival_book_valid        = arrival_seen;
    assign arrival_book_entry_onehot = book_entry;
    assign arrival_book_set          = book_packet[REQ_SET_LSB +: INDEX_WIDTH];
    assign arrival_book_line         = book_packet[REQ_LINE_ADDR_LSB +: LINE_ADDR_WIDTH];
    assign arrival_book_port         = book_packet[REQ_PORT_LSB +: PORT_IDX_WIDTH];
    assign arrival_book_is_write     = book_packet[REQ_IS_WRITE_BIT];
    assign arrival_book_is_whole_line   = book_packet[REQ_WHOLE_LINE_BIT];
    assign arrival_book_is_amo       = book_packet[REQ_AMO_BIT] & book_packet[REQ_READ_MODIFY_WRITE_BIT];
    assign arrival_book_credit_ok    = |(arrival_pick & source_credit_ok);
    wire [SOURCES-1:0] arrival_booked_source;
    reg  [ENTRIES-1:0]    booked_entry_or;
    reg  [LINE_ADDR_WIDTH-1:0] booked_line_or;
    reg  [PORT_IDX_WIDTH-1:0] booked_port_or;
    reg              booked_is_write_or;
    reg              booked_is_amo_or;
    integer booked_source_idx;
    assign arrival_booked_source = arrival_pick & source_credit_ok & {SOURCES{arrival_book_allowed}};
    always @* begin
        booked_entry_or    = {ENTRIES{1'b0}};
        booked_line_or     = {LINE_ADDR_WIDTH{1'b0}};
        booked_port_or     = {PORT_IDX_WIDTH{1'b0}};
        booked_is_write_or = 1'b0;
        booked_is_amo_or   = 1'b0;
        for (booked_source_idx = 0; booked_source_idx < SOURCES; booked_source_idx = booked_source_idx + 1) begin
            booked_entry_or    = booked_entry_or    | ({ENTRIES{arrival_booked_source[booked_source_idx]}}        & source_entry[booked_source_idx]);
            booked_line_or     = booked_line_or     | ({LINE_ADDR_WIDTH{arrival_booked_source[booked_source_idx]}} & source_packet[booked_source_idx*REQ_WIDTH + REQ_LINE_ADDR_LSB +: LINE_ADDR_WIDTH]);
            booked_port_or     = booked_port_or     | ({PORT_IDX_WIDTH{arrival_booked_source[booked_source_idx]}}     & source_packet[booked_source_idx*REQ_WIDTH + REQ_PORT_LSB +: PORT_IDX_WIDTH]);
            booked_is_write_or = booked_is_write_or | (arrival_booked_source[booked_source_idx] & source_packet[booked_source_idx*REQ_WIDTH + REQ_IS_WRITE_BIT]);
            booked_is_amo_or   = booked_is_amo_or   | (arrival_booked_source[booked_source_idx] & source_packet[booked_source_idx*REQ_WIDTH + REQ_AMO_BIT] &
                                                       source_packet[booked_source_idx*REQ_WIDTH + REQ_READ_MODIFY_WRITE_BIT]);
        end
    end
    assign arrival_book_go              = |arrival_booked_source;
    assign arrival_booked_entry_onehot  = booked_entry_or;
    assign arrival_booked_line          = booked_line_or;
    assign arrival_booked_port          = booked_port_or;
    assign arrival_booked_is_write      = booked_is_write_or;
    assign arrival_booked_is_amo        = booked_is_amo_or;
    reg  [ENTRIES-1:0] ready_candidate;
    reg  [ENTRIES-1:0] deps_zero_q;
    integer ready_entry_idx;
    always @* begin
        for (ready_entry_idx = 0; ready_entry_idx < ENTRIES; ready_entry_idx = ready_entry_idx + 1)
            ready_candidate[ready_entry_idx] = valid_q[ready_entry_idx] & state_q[ready_entry_idx][TRACKER_READY_BIT] & deps_zero_q[ready_entry_idx];
    end
    wire [ENTRIES*ENTRIES-1:0] older_than_flat;
    wire [SEAT_IDX_WIDTH-1:0] oldest_index_unused;
    l1d_age_matrix #(.ENTRIES(ENTRIES), .IDX_WIDTH(SEAT_IDX_WIDTH), .ONEHOT_ALLOCATE(1), .ONEHOT_ENCODE(1), .MULTI_ALLOCATE(1), .MULTI_GROUPS(ALLOCATE_MAX)) u_ready_age_matrix (
        .clk                   (clk),
        .rst                   (rst),
        .allocate_valid        (1'b0),
        .allocate_index        ({SEAT_IDX_WIDTH{1'b0}}),
        .allocate_onehot       ({ENTRIES{1'b0}}),
        .allocate_group_onehot (age_group_onehot),
        .candidate_mask        (ready_candidate),
        .older_than_flat       (older_than_flat),
        .oldest_onehot         (oldest_ready_onehot),
        .oldest_index          (oldest_index_unused),
        .any_candidate         (oldest_ready_valid)
    );
    reg  [REQ_WIDTH-1:0] oldest_ready_packet;
    integer oldest_entry_idx;
    always @* begin
        oldest_ready_packet = {REQ_WIDTH{1'b0}};
        for (oldest_entry_idx = 0; oldest_entry_idx < ENTRIES; oldest_entry_idx = oldest_entry_idx + 1)
            oldest_ready_packet = oldest_ready_packet | ({REQ_WIDTH{oldest_ready_onehot[oldest_entry_idx]}} & packet_q[oldest_entry_idx]);
    end
    assign oldest_ready_set        = oldest_ready_packet[REQ_SET_LSB +: INDEX_WIDTH];
    assign oldest_ready_line       = oldest_ready_packet[REQ_LINE_ADDR_LSB +: LINE_ADDR_WIDTH];
    assign oldest_ready_port       = oldest_ready_packet[REQ_PORT_LSB +: PORT_IDX_WIDTH];
    reg     oldest_credit_or;
    integer credit_entry_idx;
    always @* begin
        oldest_credit_or = 1'b0;
        for (credit_entry_idx = 0; credit_entry_idx < ENTRIES; credit_entry_idx = credit_entry_idx + 1)
            oldest_credit_or = oldest_credit_or | (oldest_ready_onehot[credit_entry_idx] &
                               credit_book_next[packet_q[credit_entry_idx][REQ_PORT_LSB +: PORT_IDX_WIDTH]]);
    end
    assign oldest_ready_credit_ok  = oldest_credit_or;
    assign oldest_ready_is_write   = oldest_ready_packet[REQ_IS_WRITE_BIT];
    assign oldest_ready_is_whole_line = oldest_ready_packet[REQ_WHOLE_LINE_BIT];
    assign oldest_ready_is_amo     = oldest_ready_packet[REQ_AMO_BIT] & oldest_ready_packet[REQ_READ_MODIFY_WRITE_BIT];
    genvar flat_entry_idx;
    generate
        for (flat_entry_idx = 0; flat_entry_idx < ENTRIES; flat_entry_idx = flat_entry_idx + 1) begin : g_flat
            assign entry_packet_flat[flat_entry_idx*REQ_WIDTH +: REQ_WIDTH] = packet_q[flat_entry_idx];
            assign entry_pc_flat[flat_entry_idx*PC_WIDTH +: PC_WIDTH]       = pc_q[flat_entry_idx];
        end
    endgenerate
    reg  [ENTRIES-1:0] s2_entry_onehot;
    integer s2_decode_idx;
    always @* begin
        for (s2_decode_idx = 0; s2_decode_idx < ENTRIES; s2_decode_idx = s2_decode_idx + 1)
            s2_entry_onehot[s2_decode_idx] = s2_cpu_valid && (s2_seat == s2_decode_idx[SEAT_IDX_WIDTH-1:0]);
    end
    wire s2_free_entry;
    wire s2_to_ready;
    wire s2_to_wait;
    assign s2_free_entry = !s2_kill && (s2_answered || (s2_action_valid && (s2_action_code == ACTION_OWNED)));
    assign s2_to_ready   = s2_kill || (s2_action_valid && (s2_action_code == ACTION_WAIT_ECC_SCRUB));
    assign s2_to_wait    = !s2_kill && s2_action_valid && ((s2_action_code == ACTION_WAIT_MSHR) || (s2_action_code == ACTION_WAIT_ANY_MSHR) ||
                                                     (s2_action_code == ACTION_WAIT_VC)   || (s2_action_code == ACTION_WAIT_NC));
    assign freed_now = s2_entry_onehot & {ENTRIES{s2_free_entry}};
    wire [MSHR_ENTRIES-1:0] wait_mshr_mask;
    wire [VC_SLOTS-1:0]     wait_vc_mask;
    wire                    wait_nc_bit;
    wire                    wake_up_now;
    assign wait_mshr_mask = (s2_action_code == ACTION_WAIT_MSHR) ? ({{(MSHR_ENTRIES-1){1'b0}}, 1'b1} << s2_action_wait_id[MSHR_ID_WIDTH-1:0]) :
                            (s2_action_code == ACTION_WAIT_ANY_MSHR)  ? {MSHR_ENTRIES{1'b1}} : {MSHR_ENTRIES{1'b0}};
    assign wait_vc_mask   = (s2_action_code == ACTION_WAIT_VC) ? ({{(VC_SLOTS-1){1'b0}}, 1'b1} << s2_action_wait_id[VC_ID_WIDTH-1:0]) : {VC_SLOTS{1'b0}};
    assign wait_nc_bit    = (s2_action_code == ACTION_WAIT_NC);
    assign wake_up_now = (|(wait_mshr_mask & mshr_freed)) || (|(wait_vc_mask & vc_freed)) || (wait_nc_bit && nc_freed);
    assign s2_seat_trained = trained_q[s2_seat];
    assign s2_seat_pc      = pc_q[s2_seat];
    assign r_seat_dependency     = dependency_q[r_seat];
    reg  [RANK_WIDTH-1:0]    allocate_cnt;
    integer allocate_cnt_source_idx;
    always @* begin
        allocate_cnt = {RANK_WIDTH{1'b0}};
        for (allocate_cnt_source_idx = 0; allocate_cnt_source_idx < SOURCES; allocate_cnt_source_idx = allocate_cnt_source_idx + 1)
            allocate_cnt = source_allocate[allocate_cnt_source_idx] ? {source_rank[allocate_cnt_source_idx][2], ~source_rank[allocate_cnt_source_idx][2] & source_rank[allocate_cnt_source_idx][0],
                                         ~source_rank[allocate_cnt_source_idx][0] | (source_rank[allocate_cnt_source_idx][1] & ~source_rank[allocate_cnt_source_idx][2])} : allocate_cnt;
    end
    reg  [TRACKER_FREE_CNT_WIDTH-1:0] free_count_pick;
    reg                  s2_frees;
    integer pick_allocate_cnt_idx;
    reg  [TRACKER_FREE_CNT_WIDTH-1:0] count_plus;
    reg  [TRACKER_FREE_CNT_WIDTH-1:0] count_minus;
    reg  [TRACKER_FREE_CNT_WIDTH-1:0] pick_allocate_cnt_value;
    reg  [ENTRIES:0]          free_room_next;
    reg  [ENTRIES:0]          room_now;
    reg  [ENTRIES:0]          room_plus;
    reg  [ENTRIES:0]          room_minus;
    reg  [TRACKER_FREE_CNT_WIDTH-1:0] free_count_if_freed;
    reg  [TRACKER_FREE_CNT_WIDTH-1:0] free_count_if_kept;
    reg  [ENTRIES:0]          free_room_if_freed;
    reg  [ENTRIES:0]          free_room_if_kept;
    integer count_value_idx;
    always @* begin
        s2_frees        = s2_cpu_valid && s2_free_entry && ({1'b0, s2_seat} < ENTRIES);
        free_count_if_freed = {TRACKER_FREE_CNT_WIDTH{1'b0}};
        free_count_if_kept  = {TRACKER_FREE_CNT_WIDTH{1'b0}};
        free_room_if_freed  = {(ENTRIES+1){1'b0}};
        free_room_if_kept   = {(ENTRIES+1){1'b0}};
        room_now        = ~({(ENTRIES+1){1'b1}} << free_count_q);
        for (pick_allocate_cnt_idx = 0; pick_allocate_cnt_idx <= ALLOCATE_MAX; pick_allocate_cnt_idx = pick_allocate_cnt_idx + 1) begin
            pick_allocate_cnt_value = pick_allocate_cnt_idx[TRACKER_FREE_CNT_WIDTH-1:0];
            count_plus  = {TRACKER_FREE_CNT_WIDTH{1'b0}};
            count_minus = {TRACKER_FREE_CNT_WIDTH{1'b0}};
            for (count_value_idx = 0; count_value_idx < (1 << TRACKER_FREE_CNT_WIDTH); count_value_idx = count_value_idx + 1)
                if (free_count_q == count_value_idx[TRACKER_FREE_CNT_WIDTH-1:0]) begin
                    count_plus  = count_plus  | ((count_value_idx[TRACKER_FREE_CNT_WIDTH-1:0] + {{(TRACKER_FREE_CNT_WIDTH-1){1'b0}}, 1'b1}) - pick_allocate_cnt_value);
                    count_minus = count_minus | (count_value_idx[TRACKER_FREE_CNT_WIDTH-1:0] - pick_allocate_cnt_value);
                end
            if ((pick_allocate_cnt_idx > 0) && !room_now[(pick_allocate_cnt_idx > 0) ? pick_allocate_cnt_idx - 1 : 0])
                room_minus = {(ENTRIES+1){1'b1}};
            else
                room_minus = room_now >> pick_allocate_cnt_idx;
            if (pick_allocate_cnt_idx == 0)
                room_plus = (free_count_q == {TRACKER_FREE_CNT_WIDTH{1'b1}}) ? {(ENTRIES+1){1'b0}} :
                            ((room_now << 1) | {{ENTRIES{1'b0}}, 1'b1});
            else if ((pick_allocate_cnt_idx > 1) && !room_now[(pick_allocate_cnt_idx > 1) ? pick_allocate_cnt_idx - 2 : 0])
                room_plus = {(ENTRIES+1){1'b1}};
            else
                room_plus = room_now >> ((pick_allocate_cnt_idx > 0) ? pick_allocate_cnt_idx - 1 : 0);
            if (((pick_allocate_cnt_idx == 0)  || rank_allocate[(pick_allocate_cnt_idx > 0) ? pick_allocate_cnt_idx - 1 : 0]) &&
                ((pick_allocate_cnt_idx == ALLOCATE_MAX) || !rank_allocate[(pick_allocate_cnt_idx < ALLOCATE_MAX) ? pick_allocate_cnt_idx : 0])) begin
                free_count_if_freed = free_count_if_freed | count_plus;
                free_count_if_kept  = free_count_if_kept  | count_minus;
                free_room_if_freed  = free_room_if_freed  | room_plus;
                free_room_if_kept   = free_room_if_kept   | room_minus;
            end
        end
        free_count_pick = s2_frees ? free_count_if_freed : free_count_if_kept;
        free_room_next  = s2_frees ? free_room_if_freed  : free_room_if_kept;
    end
    always @(posedge clk) begin : free_room_proc
        if (rst) begin
            free_room_q     <= ~({(ENTRIES+1){1'b1}} << ENTRIES_COUNT);
            free_room_copy_q <= ~({(ENTRIES+1){1'b1}} << ENTRIES_COUNT);
        end else begin
            free_room_q     <= free_room_next;
            free_room_copy_q <= free_room_next;
        end
    end
    wire [TRACKER_FREE_CNT_WIDTH-1:0] free_count_next;
    assign free_count_next = free_count_pick;
    localparam AT_LEAST_WIDTH = 2 * ALLOCATE_MAX + 1;
    reg  [AT_LEAST_WIDTH-1:0]  free_below_at_least [0:ENTRIES-1];
    reg  [2*ALLOCATE_MAX*ENTRIES-1:0] free_rank;
    reg  [ENTRIES-1:0]    s2_freeable_onehot;
    reg  [AT_LEAST_WIDTH-1:0]  s2_freeable_at_least;
    reg              s2_freeable_any;
    reg  [ALLOCATE_MAX*ENTRIES-1:0] free_pick_if_freed;
    reg  [ALLOCATE_MAX*ENTRIES-1:0] free_pick_if_kept;
    reg  [ALLOCATE_MAX:0]      allocate_cnt_onehot;
    reg  [ALLOCATE_MAX*ENTRIES-1:0] free_pick_next;
    integer at_least_entry_idx;
    integer free_rank_idx;
    integer next_pick_rank_idx;
    integer next_allocate_cnt_idx;
    localparam PREFIX_STEPS = $clog2(ENTRIES);
    function automatic [AT_LEAST_WIDTH-1:0] thermometer_merge;
        input [AT_LEAST_WIDTH-1:0] operand_a;
        input [AT_LEAST_WIDTH-1:0] operand_b;
        integer bit_idx;
        integer part_idx;
        begin
            thermometer_merge = {AT_LEAST_WIDTH{1'b0}};
            for (bit_idx = 0; bit_idx < AT_LEAST_WIDTH; bit_idx = bit_idx + 1)
                for (part_idx = 0; part_idx <= bit_idx; part_idx = part_idx + 1)
                    thermometer_merge[bit_idx] = thermometer_merge[bit_idx] |
                        (operand_a[part_idx] & operand_b[bit_idx-part_idx]);
        end
    endfunction
    wire [(PREFIX_STEPS+1)*ENTRIES*AT_LEAST_WIDTH-1:0] prefix_at_least_flat;
    genvar prefix_step;
    genvar prefix_entry;
    generate
        for (prefix_entry = 0; prefix_entry < ENTRIES; prefix_entry = prefix_entry + 1) begin : g_prefix_step0
            assign prefix_at_least_flat[prefix_entry*AT_LEAST_WIDTH +: AT_LEAST_WIDTH] =
                {{(AT_LEAST_WIDTH-2){1'b0}}, !valid_copy_q[prefix_entry], 1'b1};
        end
        for (prefix_step = 1; prefix_step <= PREFIX_STEPS; prefix_step = prefix_step + 1) begin : g_prefix_step
            for (prefix_entry = 0; prefix_entry < ENTRIES; prefix_entry = prefix_entry + 1) begin : g_entry
                assign prefix_at_least_flat[(prefix_step*ENTRIES + prefix_entry)*AT_LEAST_WIDTH +: AT_LEAST_WIDTH] =
                    thermometer_merge(
                        prefix_at_least_flat[((prefix_step-1)*ENTRIES + prefix_entry)*AT_LEAST_WIDTH +: AT_LEAST_WIDTH],
                        (prefix_entry >= (1 << (prefix_step-1)))
                            ? prefix_at_least_flat[((prefix_step-1)*ENTRIES +
                                  ((prefix_entry >= (1 << (prefix_step-1))) ? prefix_entry - (1 << (prefix_step-1)) : 0))*AT_LEAST_WIDTH +: AT_LEAST_WIDTH]
                            : {{(AT_LEAST_WIDTH-1){1'b0}}, 1'b1});
            end
        end
    endgenerate
    always @* begin
        for (at_least_entry_idx = 0; at_least_entry_idx < ENTRIES; at_least_entry_idx = at_least_entry_idx + 1) begin
            free_below_at_least[at_least_entry_idx] = (at_least_entry_idx == 0) ? {{(AT_LEAST_WIDTH-1){1'b0}}, 1'b1} :
                                prefix_at_least_flat[(PREFIX_STEPS*ENTRIES + ((at_least_entry_idx > 0) ? at_least_entry_idx - 1 : 0))*AT_LEAST_WIDTH +: AT_LEAST_WIDTH];
            for (free_rank_idx = 0; free_rank_idx < 2 * ALLOCATE_MAX; free_rank_idx = free_rank_idx + 1)
                free_rank[free_rank_idx*ENTRIES + at_least_entry_idx] = !valid_copy_q[at_least_entry_idx] && free_below_at_least[at_least_entry_idx][free_rank_idx] &&
                                                   !free_below_at_least[at_least_entry_idx][free_rank_idx+1];
        end
        s2_freeable_onehot = s2_entry_onehot & valid_q;
        s2_freeable_any    = |s2_freeable_onehot;
        s2_freeable_at_least     = {AT_LEAST_WIDTH{1'b0}};
        for (at_least_entry_idx = 0; at_least_entry_idx < ENTRIES; at_least_entry_idx = at_least_entry_idx + 1)
            if (s2_freeable_onehot[at_least_entry_idx])
                s2_freeable_at_least = s2_freeable_at_least | free_below_at_least[at_least_entry_idx];
        for (next_allocate_cnt_idx = 0; next_allocate_cnt_idx <= ALLOCATE_MAX; next_allocate_cnt_idx = next_allocate_cnt_idx + 1)
            allocate_cnt_onehot[next_allocate_cnt_idx] = ((next_allocate_cnt_idx == 0) || rank_allocate[(next_allocate_cnt_idx > 0) ? next_allocate_cnt_idx - 1 : 0]) &&
                                       ((next_allocate_cnt_idx == ALLOCATE_MAX) || !rank_allocate[(next_allocate_cnt_idx < ALLOCATE_MAX) ? next_allocate_cnt_idx : 0]);
        free_pick_if_freed = {ALLOCATE_MAX*ENTRIES{1'b0}};
        free_pick_if_kept  = {ALLOCATE_MAX*ENTRIES{1'b0}};
        for (next_pick_rank_idx = 0; next_pick_rank_idx < ALLOCATE_MAX; next_pick_rank_idx = next_pick_rank_idx + 1)
            for (next_allocate_cnt_idx = 0; next_allocate_cnt_idx <= ALLOCATE_MAX; next_allocate_cnt_idx = next_allocate_cnt_idx + 1)
                if (allocate_cnt_onehot[next_allocate_cnt_idx]) begin
                    if (s2_freeable_any && ((next_pick_rank_idx == 0) || s2_freeable_at_least[next_pick_rank_idx+next_allocate_cnt_idx]) && !s2_freeable_at_least[next_pick_rank_idx+next_allocate_cnt_idx+1])
                        free_pick_if_freed[next_pick_rank_idx*ENTRIES +: ENTRIES] = free_pick_if_freed[next_pick_rank_idx*ENTRIES +: ENTRIES] | s2_freeable_onehot;
                    else if (s2_freeable_any && (next_pick_rank_idx > 0) && !s2_freeable_at_least[next_pick_rank_idx+next_allocate_cnt_idx])
                        free_pick_if_freed[next_pick_rank_idx*ENTRIES +: ENTRIES] = free_pick_if_freed[next_pick_rank_idx*ENTRIES +: ENTRIES] |
                            free_rank[(((next_pick_rank_idx > 0) ? next_pick_rank_idx - 1 : 0) + next_allocate_cnt_idx)*ENTRIES +: ENTRIES];
                    else if (next_pick_rank_idx + next_allocate_cnt_idx < 2 * ALLOCATE_MAX)
                        free_pick_if_freed[next_pick_rank_idx*ENTRIES +: ENTRIES] = free_pick_if_freed[next_pick_rank_idx*ENTRIES +: ENTRIES] |
                            free_rank[(next_pick_rank_idx+next_allocate_cnt_idx)*ENTRIES +: ENTRIES];
                    if (next_pick_rank_idx + next_allocate_cnt_idx < 2 * ALLOCATE_MAX)
                        free_pick_if_kept[next_pick_rank_idx*ENTRIES +: ENTRIES] = free_pick_if_kept[next_pick_rank_idx*ENTRIES +: ENTRIES] |
                            free_rank[(next_pick_rank_idx+next_allocate_cnt_idx)*ENTRIES +: ENTRIES];
                end
        free_pick_next = s2_free_entry ? free_pick_if_freed : free_pick_if_kept;
    end
    integer reset_pick_rank_idx;
    always @(posedge clk) begin : free_pick_proc
        if (rst) begin
            for (reset_pick_rank_idx = 0; reset_pick_rank_idx < ALLOCATE_MAX; reset_pick_rank_idx = reset_pick_rank_idx + 1)
                free_pick_q[reset_pick_rank_idx*ENTRIES +: ENTRIES] <= {{(ENTRIES-1){1'b0}}, 1'b1} << reset_pick_rank_idx;
        end else begin
            free_pick_q <= free_pick_next;
        end
    end
    reg  [SOURCES-1:0] source_zero_if_kept;
    reg  [SOURCES-1:0] source_zero_if_freed;
    reg  [ENTRIES-1:0] deps_zero_next_if_kept;
    reg  [ENTRIES-1:0] deps_zero_next_if_freed;
    reg                alloc_zero_if_kept;
    reg                alloc_zero_if_freed;
    integer zero_source_idx;
    integer zero_entry_idx;
    always @* begin
        for (zero_source_idx = 0; zero_source_idx < SOURCES; zero_source_idx = zero_source_idx + 1) begin
            source_zero_if_kept[zero_source_idx]  = older_zero[zero_source_idx] && !pair_block[zero_source_idx];
            source_zero_if_freed[zero_source_idx] = ((older_dependency[zero_source_idx] & ~s2_entry_onehot) == {ENTRIES{1'b0}}) &&
                                                    !pair_block[zero_source_idx];
        end
        for (zero_entry_idx = 0; zero_entry_idx < ENTRIES; zero_entry_idx = zero_entry_idx + 1) begin
            alloc_zero_if_kept  = 1'b1;
            alloc_zero_if_freed = 1'b1;
            for (zero_source_idx = 0; zero_source_idx < SOURCES; zero_source_idx = zero_source_idx + 1) begin
                alloc_zero_if_kept  = alloc_zero_if_kept  && (!data_sel[zero_entry_idx][zero_source_idx] || source_zero_if_kept[zero_source_idx]);
                alloc_zero_if_freed = alloc_zero_if_freed && (!data_sel[zero_entry_idx][zero_source_idx] || source_zero_if_freed[zero_source_idx]);
            end
            deps_zero_next_if_kept[zero_entry_idx]  = allocate_en[zero_entry_idx] ? alloc_zero_if_kept :
                                                      valid_q[zero_entry_idx]     ? (dependency_q[zero_entry_idx] == {ENTRIES{1'b0}}) :
                                                                                    deps_zero_q[zero_entry_idx];
            deps_zero_next_if_freed[zero_entry_idx] = allocate_en[zero_entry_idx] ? alloc_zero_if_freed :
                                                      valid_q[zero_entry_idx]     ? ((dependency_q[zero_entry_idx] & ~s2_entry_onehot) == {ENTRIES{1'b0}}) :
                                                                                    deps_zero_q[zero_entry_idx];
        end
    end
    always @(posedge clk) begin : deps_zero_proc
        if (rst) deps_zero_q <= {ENTRIES{1'b1}};
        else     deps_zero_q <= s2_free_entry ? deps_zero_next_if_freed : deps_zero_next_if_kept;
    end
    reg  [TRACKER_STATE_WIDTH-1:0] s2_new_state;
    reg                            s2_keep_state;
    reg  [TRACKER_STATE_WIDTH-1:0] state_next [0:ENTRIES-1];
    reg  [TRACKER_STATE_WIDTH-1:0] state_early;
    reg  [TRACKER_STATE_WIDTH-1:0] booked_state;
    reg  [TRACKER_STATE_WIDTH-1:0] ready_state;
    reg  [TRACKER_STATE_WIDTH-1:0] in_flight_state;
    reg  [TRACKER_STATE_WIDTH-1:0] wait_state;
    reg                            s2_change_sel;
    reg                            booked_sel;
    integer state_entry_idx;
    always @* begin : state_next_proc
        booked_state    = {TRACKER_STATE_WIDTH{1'b0}}; booked_state[TRACKER_BOOKED_BIT]       = 1'b1;
        ready_state     = {TRACKER_STATE_WIDTH{1'b0}}; ready_state[TRACKER_READY_BIT]         = 1'b1;
        in_flight_state = {TRACKER_STATE_WIDTH{1'b0}}; in_flight_state[TRACKER_IN_FLIGHT_BIT] = 1'b1;
        wait_state      = {TRACKER_STATE_WIDTH{1'b0}}; wait_state[TRACKER_WAIT_BIT]           = 1'b1;
        s2_keep_state = !s2_free_entry && !s2_to_ready && !s2_to_wait;
        s2_new_state  = s2_free_entry ? {TRACKER_STATE_WIDTH{1'b0}} :
                        s2_to_ready   ? ready_state :
                        wake_up_now   ? ready_state : wait_state;
        for (state_entry_idx = 0; state_entry_idx < ENTRIES; state_entry_idx = state_entry_idx + 1) begin
            state_early = state_q[state_entry_idx];
            if (allocate_en[state_entry_idx]) begin
                if (fresh_issue && fresh_entry_onehot[state_entry_idx]) state_early = in_flight_state;
                else if (book_entry_onehot[state_entry_idx])            state_early = booked_state;
                else                                                    state_early = ready_state;
            end else if (valid_q[state_entry_idx] && !s2_entry_onehot[state_entry_idx]) begin
                if (state_q[state_entry_idx][TRACKER_WAIT_BIT] &&
                    ((|(wait_mshr_q[state_entry_idx] & mshr_freed)) || (|(wait_vc_q[state_entry_idx] & vc_freed)) || (wait_nc_q[state_entry_idx] && nc_freed)))
                    state_early = ready_state;
                if (issue_entry_onehot[state_entry_idx]) state_early = in_flight_state;
            end
            booked_sel    = !allocate_en[state_entry_idx] && valid_q[state_entry_idx] && !s2_entry_onehot[state_entry_idx] &&
                            !issue_entry_onehot[state_entry_idx] && state_q[state_entry_idx][TRACKER_READY_BIT] &&
                            book_ready_onehot[state_entry_idx];
            s2_change_sel = !allocate_en[state_entry_idx] && valid_q[state_entry_idx] && s2_entry_onehot[state_entry_idx] && !s2_keep_state;
            state_next[state_entry_idx] = s2_change_sel ? s2_new_state :
                                          booked_sel    ? booked_state : state_early;
        end
    end
    integer update_entry_idx;
    always @(posedge clk) begin : tracker_proc
        if (rst) begin
            valid_q      <= {ENTRIES{1'b0}};
            valid_copy_q  <= {ENTRIES{1'b0}};
            write_q      <= {ENTRIES{1'b0}};
            wait_nc_q    <= {ENTRIES{1'b0}};
            trained_q    <= {ENTRIES{1'b0}};
            free_count_q <= ENTRIES_COUNT;
            for (update_entry_idx = 0; update_entry_idx < ENTRIES; update_entry_idx = update_entry_idx + 1) begin
                state_q[update_entry_idx]     <= {TRACKER_STATE_WIDTH{1'b0}};
                dependency_q[update_entry_idx]      <= {ENTRIES{1'b0}};
                wait_mshr_q[update_entry_idx] <= {MSHR_ENTRIES{1'b0}};
                wait_vc_q[update_entry_idx]   <= {VC_SLOTS{1'b0}};
            end
        end else begin
            free_count_q <= free_count_next;
            for (update_entry_idx = 0; update_entry_idx < ENTRIES; update_entry_idx = update_entry_idx + 1)
                state_q[update_entry_idx] <= state_next[update_entry_idx];
            valid_copy_q  <= valid_q;
            for (update_entry_idx = 0; update_entry_idx < ENTRIES; update_entry_idx = update_entry_idx + 1) begin
                if (!valid_q[update_entry_idx]) begin
                    packet_q[update_entry_idx] <= load_packet[update_entry_idx];
                    pc_q[update_entry_idx]     <= load_pc[update_entry_idx];
                    set_q[update_entry_idx]    <= load_packet[update_entry_idx][REQ_SET_LSB +: INDEX_WIDTH];
                    write_q[update_entry_idx]  <= load_packet[update_entry_idx][REQ_IS_WRITE_BIT];
                end
                if (allocate_en[update_entry_idx]) begin
                    valid_q[update_entry_idx]     <= 1'b1;
                    valid_copy_q[update_entry_idx] <= 1'b1;
                    trained_q[update_entry_idx]   <= 1'b0;
                    wait_nc_q[update_entry_idx]   <= 1'b0;
                    wait_mshr_q[update_entry_idx] <= {MSHR_ENTRIES{1'b0}};
                    wait_vc_q[update_entry_idx]   <= {VC_SLOTS{1'b0}};
                    dependency_q[update_entry_idx] <= load_dependency[update_entry_idx];
                end else if (valid_q[update_entry_idx]) begin
                    dependency_q[update_entry_idx] <= dependency_q[update_entry_idx] & ~freed_now;
                    if (s2_entry_onehot[update_entry_idx]) begin
                        if (s2_free_entry) begin
                            valid_q[update_entry_idx] <= 1'b0;
                            valid_copy_q[update_entry_idx] <= 1'b0;
                        end else if (!s2_to_ready && s2_to_wait) begin
                            wait_mshr_q[update_entry_idx] <= wait_mshr_mask;
                            wait_vc_q[update_entry_idx]   <= wait_vc_mask;
                            wait_nc_q[update_entry_idx]   <= wait_nc_bit;
                        end
                        if (s2_train_sent) trained_q[update_entry_idx] <= 1'b1;
                    end
                end
            end
        end
    end
    assign entry_valid = valid_q;
    assign tracker_empty = ~|valid_q;
endmodule
`default_nettype wire
`endif
