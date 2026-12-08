`default_nettype none
`include "l1d_defines.vh"
module l1d_snoop_buf #(`L1D_PARAMS) (
    clk, rst,
    new_snoop_valid, new_snoop_line_addr, new_snoop_invalidate, new_snoop_ready,
    amo_lock_snoop_hold, amo_lock_line, amo_read_in_pipeline, amo_lock_set_valid, amo_lock_set_line,
    offer_valid, offer_entry_id, offer_line_addr, offer_invalidate, offer_granted,
    s2_action_valid, s2_action_entry_id, s2_action_code, s2_action_wait_id,
    mshr_entry_freed, victim_slot_freed,
    writeback_pending_mask, writeback_pending_lines,
    buffer_empty
);
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"
    localparam ENTRIES = (SNP_BUF_DEPTH < 2) ? 2 : SNP_BUF_DEPTH;
    localparam AGE_GROUPS = 4;
    input  wire                    clk;
    input  wire                    rst;
    input  wire                    new_snoop_valid;
    input  wire [LINE_ADDR_WIDTH-1:0]  new_snoop_line_addr;
    input  wire                    new_snoop_invalidate;
    output wire                    new_snoop_ready;
    input  wire                    amo_lock_snoop_hold;
    input  wire [LINE_ADDR_WIDTH-1:0]  amo_lock_line;
    input  wire                    amo_read_in_pipeline;
    input  wire                    amo_lock_set_valid;
    input  wire [LINE_ADDR_WIDTH-1:0]  amo_lock_set_line;
    output wire                    offer_valid;
    output wire [SNP_BUF_IDX_WIDTH-1:0]     offer_entry_id;
    output wire [LINE_ADDR_WIDTH-1:0]  offer_line_addr;
    output wire                    offer_invalidate;
    input  wire                    offer_granted;
    input  wire                    s2_action_valid;
    input  wire [SNP_BUF_IDX_WIDTH-1:0]     s2_action_entry_id;
    input  wire [1:0]              s2_action_code;
    input  wire [WAIT_ID_WIDTH-1:0]        s2_action_wait_id;
    input  wire [MSHR_ENTRIES-1:0] mshr_entry_freed;
    input  wire [VC_SLOTS-1:0]     victim_slot_freed;
    input  wire [VC_SLOTS-1:0]     writeback_pending_mask;
    input  wire [VC_SLOTS*LINE_ADDR_WIDTH-1:0] writeback_pending_lines;
    output wire                    buffer_empty;
    reg                   entry_valid_q  [0:ENTRIES-1];
    reg [1:0]             entry_state_q  [0:ENTRIES-1];
    reg [LINE_ADDR_WIDTH-1:0] entry_line_addr_q  [0:ENTRIES-1];
    reg                   entry_invalidate_q  [0:ENTRIES-1];
    reg [WAIT_ID_WIDTH-1:0]       entry_wait_id_q [0:ENTRIES-1];
    reg [ENTRIES-1:0]           same_line_q  [0:ENTRIES-1];
    reg [ENTRIES-1:0]           entry_wb_hold_q;
    wire [ENTRIES-1:0]        entry_used;
    wire [ENTRIES-1:0]        free_entry_onehot;
    reg  [ENTRIES-1:0]        free_entry_scan;
    reg                 free_seen;
    integer             free_scan_idx;
    always @* begin
        free_seen = 1'b0;
        for (free_scan_idx = 0; free_scan_idx < ENTRIES; free_scan_idx = free_scan_idx + 1) begin
            free_entry_scan[free_scan_idx] = ~entry_used[free_scan_idx] & ~free_seen;
            free_seen    = free_seen | ~entry_used[free_scan_idx];
        end
    end
    assign free_entry_onehot = free_entry_scan;
    wire                any_free = ~&entry_used;
    reg  [SNP_BUF_IDX_WIDTH-1:0] free_entry_idx;
    integer             free_encode_idx;
    always @* begin
        free_entry_idx = {SNP_BUF_IDX_WIDTH{1'b0}};
        for (free_encode_idx = 0; free_encode_idx < ENTRIES; free_encode_idx = free_encode_idx + 1)
            if (free_entry_onehot[free_encode_idx]) free_entry_idx = free_entry_idx | free_encode_idx[SNP_BUF_IDX_WIDTH-1:0];
    end
    assign new_snoop_ready = any_free;
    wire allocate_now   = new_snoop_valid && any_free;
    wire [ENTRIES*ENTRIES-1:0] older_than_flat;
    wire [ENTRIES-1:0]   entry_in_flight;
    reg  [ENTRIES-1:0]   candidate_mask;
    integer candidate_idx;
    integer other_idx;
    genvar entry_idx;
    generate
        for (entry_idx = 0; entry_idx < ENTRIES; entry_idx = entry_idx + 1) begin : g_entry
            assign entry_used[entry_idx] = entry_valid_q[entry_idx];
            assign entry_in_flight[entry_idx] = entry_valid_q[entry_idx] && (entry_state_q[entry_idx] == SNP_HEAD_IN_FLIGHT);
        end
    endgenerate
    always @* begin
        for (candidate_idx = 0; candidate_idx < ENTRIES; candidate_idx = candidate_idx + 1) begin
            candidate_mask[candidate_idx] = entry_valid_q[candidate_idx] && (entry_state_q[candidate_idx] == SNP_HEAD_READY) && !amo_read_in_pipeline &&
                                            !entry_wb_hold_q[candidate_idx];
            for (other_idx = 0; other_idx < ENTRIES; other_idx = other_idx + 1)
                if (other_idx != candidate_idx && entry_valid_q[other_idx] && older_than_flat[other_idx*ENTRIES + candidate_idx] && same_line_q[other_idx][candidate_idx])
                    candidate_mask[candidate_idx] = 1'b0;
        end
    end
    wire any_candidate;
    wire [ENTRIES-1:0] oldest_candidate_onehot;
    l1d_age_matrix #(.ENTRIES(ENTRIES), .IDX_WIDTH(SNP_BUF_IDX_WIDTH), .ONEHOT_ALLOCATE(1), .ONEHOT_ENCODE(1), .MULTI_GROUPS(AGE_GROUPS)) u_snoop_age_matrix (
        .clk             (clk),
        .rst             (rst),
        .allocate_valid  (allocate_now),
        .allocate_index  ({SNP_BUF_IDX_WIDTH{1'b0}}),
        .allocate_onehot (free_entry_onehot),
        .allocate_group_onehot ({(AGE_GROUPS*ENTRIES){1'b0}}),
        .candidate_mask  (candidate_mask),
        .older_than_flat (older_than_flat),
        .oldest_onehot   (oldest_candidate_onehot),
        .oldest_index    (offer_entry_id),
        .any_candidate   (any_candidate)
    );
    assign offer_valid = any_candidate && !(|entry_in_flight);
    wire [ENTRIES-1:0] offer_onehot = {oldest_candidate_onehot[ENTRIES-1:1], ~|oldest_candidate_onehot[ENTRIES-1:1]};
    reg  [LINE_ADDR_WIDTH-1:0] offer_line_sel;
    reg                    offer_invalidate_sel;
    integer                offer_idx;
    always @* begin
        offer_line_sel = {LINE_ADDR_WIDTH{1'b0}};
        offer_invalidate_sel  = 1'b0;
        for (offer_idx = 0; offer_idx < ENTRIES; offer_idx = offer_idx + 1) begin
            offer_line_sel = offer_line_sel | ({LINE_ADDR_WIDTH{offer_onehot[offer_idx]}} & entry_line_addr_q[offer_idx]);
            offer_invalidate_sel  = offer_invalidate_sel  | (offer_onehot[offer_idx] & entry_invalidate_q[offer_idx]);
        end
    end
    assign offer_line_addr  = offer_line_sel;
    assign offer_invalidate = offer_invalidate_sel;
    assign buffer_empty     = ~|entry_used;
    function [1:0] pick_wait_state;
        input [1:0]       wait_code;
        input [WAIT_ID_WIDTH-1:0] wait_id;
        begin
            case (wait_code)
                SNP_ACTION_WAIT_MSHR: pick_wait_state = mshr_entry_freed[wait_id[MSHR_ID_WIDTH-1:0]] ? SNP_HEAD_READY : SNP_HEAD_WAIT_MSHR;
                SNP_ACTION_WAIT_VC:   pick_wait_state = victim_slot_freed[wait_id[VC_ID_WIDTH-1:0]]     ? SNP_HEAD_READY : SNP_HEAD_WAIT_VC;
                default:    pick_wait_state = SNP_HEAD_READY;
            endcase
        end
    endfunction
    wire [ENTRIES-1:0] new_line_matches_entry;
    generate
        for (entry_idx = 0; entry_idx < ENTRIES; entry_idx = entry_idx + 1) begin : g_line_compare
            assign new_line_matches_entry[entry_idx] = (new_snoop_line_addr == entry_line_addr_q[entry_idx]);
        end
    endgenerate
    reg                 new_line_wb_pending;
    reg  [ENTRIES-1:0]  entry_line_wb_pending;
    integer             wb_slot_idx;
    integer             wb_entry_idx;
    always @* begin : wb_pending_match_proc
        new_line_wb_pending   = 1'b0;
        entry_line_wb_pending = {ENTRIES{1'b0}};
        for (wb_slot_idx = 0; wb_slot_idx < VC_SLOTS; wb_slot_idx = wb_slot_idx + 1) begin
            new_line_wb_pending = new_line_wb_pending ||
                (writeback_pending_mask[wb_slot_idx] &&
                 (writeback_pending_lines[wb_slot_idx*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH] == new_snoop_line_addr));
            for (wb_entry_idx = 0; wb_entry_idx < ENTRIES; wb_entry_idx = wb_entry_idx + 1)
                entry_line_wb_pending[wb_entry_idx] = entry_line_wb_pending[wb_entry_idx] ||
                    (writeback_pending_mask[wb_slot_idx] &&
                     (writeback_pending_lines[wb_slot_idx*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH] == entry_line_addr_q[wb_entry_idx]));
        end
    end
    integer hold_entry_idx;
    always @(posedge clk) begin : wb_hold_proc
        if (rst) begin
            entry_wb_hold_q <= {ENTRIES{1'b0}};
        end else begin
            for (hold_entry_idx = 0; hold_entry_idx < ENTRIES; hold_entry_idx = hold_entry_idx + 1)
                entry_wb_hold_q[hold_entry_idx] <= (allocate_now && free_entry_onehot[hold_entry_idx]) ? new_line_wb_pending
                                                                                                       : entry_line_wb_pending[hold_entry_idx];
        end
    end
    integer state_entry_idx;
    integer pair_entry_idx;
    always @(posedge clk) begin
        if (rst) begin
            for (state_entry_idx = 0; state_entry_idx < ENTRIES; state_entry_idx = state_entry_idx + 1) begin
                entry_valid_q[state_entry_idx]  <= 1'b0;
                entry_state_q[state_entry_idx]  <= SNP_HEAD_READY;
                entry_line_addr_q[state_entry_idx]  <= {LINE_ADDR_WIDTH{1'b0}};
                entry_invalidate_q[state_entry_idx]  <= 1'b0;
                entry_wait_id_q[state_entry_idx] <= {WAIT_ID_WIDTH{1'b0}};
                same_line_q[state_entry_idx]  <= {ENTRIES{1'b1}};
            end
        end else begin
            for (state_entry_idx = 0; state_entry_idx < ENTRIES; state_entry_idx = state_entry_idx + 1) begin
                case (entry_state_q[state_entry_idx])
                    SNP_HEAD_WAIT_MSHR: if (mshr_entry_freed[entry_wait_id_q[state_entry_idx][MSHR_ID_WIDTH-1:0]]) entry_state_q[state_entry_idx] <= SNP_HEAD_READY;
                    SNP_HEAD_WAIT_VC:   if (victim_slot_freed[entry_wait_id_q[state_entry_idx][VC_ID_WIDTH-1:0]])     entry_state_q[state_entry_idx] <= SNP_HEAD_READY;
                    default: ;
                endcase
                if (allocate_now && free_entry_onehot[state_entry_idx]) begin
                    entry_valid_q[state_entry_idx] <= 1'b1;
                    entry_state_q[state_entry_idx] <= SNP_HEAD_READY;
                    entry_line_addr_q[state_entry_idx] <= new_snoop_line_addr;
                    entry_invalidate_q[state_entry_idx] <= new_snoop_invalidate;
                end
                for (pair_entry_idx = 0; pair_entry_idx < ENTRIES; pair_entry_idx = pair_entry_idx + 1) begin
                    if (pair_entry_idx != state_entry_idx) begin
                        if (allocate_now && free_entry_onehot[state_entry_idx])       same_line_q[state_entry_idx][pair_entry_idx] <= new_line_matches_entry[pair_entry_idx];
                        else if (allocate_now && free_entry_onehot[pair_entry_idx]) same_line_q[state_entry_idx][pair_entry_idx] <= new_line_matches_entry[state_entry_idx];
                    end
                end
                if (offer_granted && oldest_candidate_onehot[state_entry_idx])
                    entry_state_q[state_entry_idx] <= SNP_HEAD_IN_FLIGHT;
                if (s2_action_valid && (s2_action_entry_id == state_entry_idx[SNP_BUF_IDX_WIDTH-1:0])) begin
                    if (s2_action_code == SNP_ACTION_DONE) begin
                        entry_valid_q[state_entry_idx] <= 1'b0;
                        entry_state_q[state_entry_idx] <= SNP_HEAD_READY;
                    end else begin
                        entry_state_q[state_entry_idx]  <= pick_wait_state(s2_action_code, s2_action_wait_id);
                        entry_wait_id_q[state_entry_idx] <= s2_action_wait_id;
                    end
                end
            end
        end
    end
endmodule
`default_nettype wire
