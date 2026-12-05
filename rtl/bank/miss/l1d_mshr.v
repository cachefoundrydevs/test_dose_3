`define L1D_CHECK_M7
`default_nettype none
`include "l1d_defines.vh"
module l1d_mshr #(`L1D_PARAMS) (
    clk, rst,
    lookup_line_addr_next, lookup_line_addr, lookup_hit, lookup_entry_id, lookup_entry_has_data,
    allocate_valid, allocate_line_addr, allocate_is_swap, allocate_swap_line_data, allocate_swap_dirty, allocate_swap_shared, allocate_swap_vc_slot,
    allocate_unique_read, allocate_seat, allocate_is_write, allocate_no_response, allocate_is_prefetch, allocate_access_size, allocate_master_id, allocate_rob_index, allocate_port, allocate_byte_offset, allocate_store_data, can_allocate, allocate_entry_id, prefetch_can_allocate,
    axi_read_req_valid, axi_read_req_ready, axi_read_req_line_addr, axi_read_req_sub_id, axi_read_req_unique,
    axi_read_beat_valid, axi_read_beat_sub_id, axi_read_beat_data, axi_read_beat_last, axi_read_beat_error, axi_read_beat_shared, axi_read_beat_dirty,
    response_valid, response_packet, response_seat, response_taken,
    refill_token_valid, refill_token_entry_id, refill_token_line_addr, refill_token_granted,
    s1_install_entry_id, s1_install_state, s1_install_is_swap, s1_install_vc_slot, s1_install_is_prefetch,
    s2_install_entry_id, s2_install_entry_onehot, s2_install_line_data,
    s1_token_held_valid, s1_token_held_entry_id, s2_install_done_valid, s2_install_done_entry_id,
    any_entry_busy, entry_freed_pulses
);
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"
    localparam ENTRIES = MSHR_ENTRIES;
    input  wire                        clk;
    input  wire                        rst;
    input  wire [LINE_ADDR_WIDTH-1:0]      lookup_line_addr_next;
    input  wire [LINE_ADDR_WIDTH-1:0]      lookup_line_addr;
    output wire                        lookup_hit;
    output wire [MSHR_ID_WIDTH-1:0]        lookup_entry_id;
    output wire                        lookup_entry_has_data;
    input  wire                        allocate_valid;
    input  wire [LINE_ADDR_WIDTH-1:0]      allocate_line_addr;
    input  wire                        allocate_is_swap;
    input  wire [LINE_WIDTH-1:0]           allocate_swap_line_data;
    input  wire                        allocate_swap_dirty;
    input  wire                        allocate_swap_shared;
    input  wire [VC_ID_WIDTH-1:0]          allocate_swap_vc_slot;
    input  wire                        allocate_unique_read;
    input  wire [SEAT_IDX_WIDTH-1:0]           allocate_seat;
    input  wire                        allocate_is_write;
    input  wire                        allocate_no_response;
    input  wire                        allocate_is_prefetch;
    input  wire [ACCESS_SIZE_WIDTH-1:0]    allocate_access_size;
    input  wire [MASTER_ID_WIDTH-1:0]   allocate_master_id;
    input  wire [ROB_IDX_WIDTH-1:0]         allocate_rob_index;
    input  wire [PORT_IDX_WIDTH-1:0]           allocate_port;
    input  wire [OFFSET_WIDTH-1:0]         allocate_byte_offset;
    input  wire [WRITE_DATA_WIDTH-1:0] allocate_store_data;
    output wire                        can_allocate;
    output wire [MSHR_ID_WIDTH-1:0]        allocate_entry_id;
    output wire                        prefetch_can_allocate;
    output wire                        axi_read_req_valid;
    input  wire                        axi_read_req_ready;
    output wire [LINE_ADDR_WIDTH-1:0]      axi_read_req_line_addr;
    output wire [MSHR_ID_WIDTH-1:0]        axi_read_req_sub_id;
    output wire                        axi_read_req_unique;
    input  wire                        axi_read_beat_valid;
    input  wire [MSHR_ID_WIDTH-1:0]        axi_read_beat_sub_id;
    input  wire [AXI_DATA_WIDTH-1:0]       axi_read_beat_data;
    input  wire                        axi_read_beat_last;
    input  wire                        axi_read_beat_error;
    input  wire                        axi_read_beat_shared;
    input  wire                        axi_read_beat_dirty;
    output wire                        response_valid;
    output wire [RSP_WIDTH-1:0]           response_packet;
    output wire [SEAT_IDX_WIDTH-1:0]           response_seat;
    input  wire                        response_taken;
    output wire                        refill_token_valid;
    output wire [MSHR_ID_WIDTH-1:0]        refill_token_entry_id;
    output wire [LINE_ADDR_WIDTH-1:0]      refill_token_line_addr;
    input  wire                        refill_token_granted;
    input  wire [MSHR_ID_WIDTH-1:0]        s1_install_entry_id;
    output wire [1:0]                  s1_install_state;
    output wire                        s1_install_is_swap;
    output wire [VC_ID_WIDTH-1:0]          s1_install_vc_slot;
    output wire                        s1_install_is_prefetch;
    input  wire [MSHR_ID_WIDTH-1:0]        s2_install_entry_id;
    input  wire [GRANULES*ENTRIES-1:0]       s2_install_entry_onehot;
    output wire [LINE_WIDTH-1:0]           s2_install_line_data;
    input  wire                        s1_token_held_valid;
    input  wire [MSHR_ID_WIDTH-1:0]        s1_token_held_entry_id;
    input  wire                        s2_install_done_valid;
    input  wire [MSHR_ID_WIDTH-1:0]        s2_install_done_entry_id;
    output wire                        any_entry_busy;
    output wire [ENTRIES-1:0]                entry_freed_pulses;
    wire [ENTRIES-1:0]               entry_busy, entry_read_addr_req, entry_rsp_req, entry_token_req, entry_is_swap, entry_unique_read, entry_has_data;
    wire [ENTRIES-1:0]               entry_is_prefetch;
    wire [ENTRIES-1:0]               entry_busy_prefetch;
    wire [2*ENTRIES-1:0]             entry_install_state;
    wire [ENTRIES*LINE_ADDR_WIDTH-1:0]   entry_line_addr;
    wire [ENTRIES*RSP_WIDTH-1:0]        entry_rsp_packet;
    wire [ENTRIES*SEAT_IDX_WIDTH-1:0]        entry_rsp_seat;
    wire [ENTRIES*LINE_WIDTH-1:0]        entry_line_data;
    wire [ENTRIES*VC_ID_WIDTH-1:0]       entry_swap_vc_slot;
    reg  [ENTRIES-1:0] lookup_line_match_q;
    wire [ENTRIES-1:0] lookup_match;
    assign lookup_match = lookup_line_match_q & entry_busy;
    l1d_pri_enc #(.REQUESTERS(ENTRIES), .IDX_WIDTH(MSHR_ID_WIDTH)) u_lookup_pri_enc (
        .request_bits (lookup_match), .lowest_set_index (lookup_entry_id), .any_set (lookup_hit)
    );
    l1d_pri_enc #(.REQUESTERS(ENTRIES), .IDX_WIDTH(MSHR_ID_WIDTH)) u_free_pri_enc (
        .request_bits (~entry_busy), .lowest_set_index (allocate_entry_id), .any_set (can_allocate)
    );
    reg [ENTRIES-1:0] free_entry_onehot;
    reg         busy_below;
    integer     free_entry_idx;
    always @* begin
        busy_below = 1'b1;
        for (free_entry_idx = 0; free_entry_idx < ENTRIES; free_entry_idx = free_entry_idx + 1) begin
            free_entry_onehot[free_entry_idx]  = ~entry_busy[free_entry_idx] & busy_below;
            busy_below = busy_below & entry_busy[free_entry_idx];
        end
    end
    wire [ENTRIES-1:0]         read_addr_gnt_onehot, rsp_gnt_onehot, token_gnt_onehot;
    wire [MSHR_ID_WIDTH-1:0] read_addr_gnt_idx, rsp_gnt_idx, token_gnt_idx;
    l1d_arb_rr #(.REQUESTERS(ENTRIES), .IDX_WIDTH(MSHR_ID_WIDTH)) u_read_addr_arbiter (
        .clk(clk), .rst(rst), .request_bits(entry_read_addr_req), .grant_taken(axi_read_req_ready), .grant_onehot(read_addr_gnt_onehot), .grant_index(read_addr_gnt_idx), .any_request(axi_read_req_valid)
    );
    l1d_arb_rr #(.REQUESTERS(ENTRIES), .IDX_WIDTH(MSHR_ID_WIDTH)) u_rsp_arbiter (
        .clk(clk), .rst(rst), .request_bits(entry_rsp_req), .grant_taken(response_taken), .grant_onehot(rsp_gnt_onehot), .grant_index(rsp_gnt_idx), .any_request(response_valid)
    );
    l1d_arb_rr #(.REQUESTERS(ENTRIES), .IDX_WIDTH(MSHR_ID_WIDTH)) u_token_arbiter (
        .clk(clk), .rst(rst), .request_bits(entry_token_req), .grant_taken(refill_token_granted), .grant_onehot(token_gnt_onehot), .grant_index(token_gnt_idx), .any_request(refill_token_valid)
    );
    wire [ENTRIES-1:0] entry_read_addr_req_control, entry_rsp_req_control, entry_token_req_control;
    wire [ENTRIES-1:0] read_addr_control_gnt_onehot, rsp_control_gnt_onehot, token_control_gnt_onehot;
    l1d_arb_rr #(.REQUESTERS(ENTRIES), .IDX_WIDTH(MSHR_ID_WIDTH)) u_read_addr_arbiter_control (
        .clk(clk), .rst(rst), .request_bits(entry_read_addr_req_control), .grant_taken(axi_read_req_ready), .grant_onehot(read_addr_control_gnt_onehot), .grant_index(), .any_request()
    );
    l1d_arb_rr #(.REQUESTERS(ENTRIES), .IDX_WIDTH(MSHR_ID_WIDTH)) u_rsp_arbiter_control (
        .clk(clk), .rst(rst), .request_bits(entry_rsp_req_control), .grant_taken(response_taken), .grant_onehot(rsp_control_gnt_onehot), .grant_index(), .any_request()
    );
    l1d_arb_rr #(.REQUESTERS(ENTRIES), .IDX_WIDTH(MSHR_ID_WIDTH)) u_token_arbiter_control (
        .clk(clk), .rst(rst), .request_bits(entry_token_req_control), .grant_taken(refill_token_granted), .grant_onehot(token_control_gnt_onehot), .grant_index(), .any_request()
    );
    reg [ENTRIES-1:0] read_addr_round_mask;
    wire [ENTRIES-1:0] read_addr_round_mask_next, read_addr_masked_req, read_addr_masked_gnt, read_addr_unmasked_gnt;
    wire [ENTRIES-1:0] read_addr_masked_sel, read_addr_unmasked_sel;
    wire read_addr_use_masked = |read_addr_masked_req;
    genvar read_addr_entry_idx;
    generate
        for (read_addr_entry_idx = 0; read_addr_entry_idx < ENTRIES; read_addr_entry_idx = read_addr_entry_idx + 1) begin : g_read_addr_round
            if (read_addr_entry_idx == 0) begin : g_first_entry
                assign read_addr_round_mask_next[read_addr_entry_idx] = 1'b0;
                assign read_addr_masked_gnt[read_addr_entry_idx] = read_addr_masked_req[read_addr_entry_idx];
                assign read_addr_unmasked_gnt[read_addr_entry_idx] = entry_read_addr_req[read_addr_entry_idx];
            end else begin : g_later_entry
                assign read_addr_round_mask_next[read_addr_entry_idx] = |read_addr_gnt_onehot[read_addr_entry_idx-1:0];
                assign read_addr_masked_gnt[read_addr_entry_idx] = read_addr_masked_req[read_addr_entry_idx] & ~|read_addr_masked_req[read_addr_entry_idx-1:0];
                assign read_addr_unmasked_gnt[read_addr_entry_idx] = entry_read_addr_req[read_addr_entry_idx] & ~|entry_read_addr_req[read_addr_entry_idx-1:0];
            end
        end
    endgenerate
    always @(posedge clk) begin
        if (rst) read_addr_round_mask <= {ENTRIES{1'b0}};
        else if (axi_read_req_ready && axi_read_req_valid) read_addr_round_mask <= read_addr_round_mask_next;
    end
    assign read_addr_masked_req = entry_read_addr_req & read_addr_round_mask;
    assign read_addr_masked_sel = {read_addr_masked_gnt[ENTRIES-1:1], ~|read_addr_masked_gnt[ENTRIES-1:1]};
    assign read_addr_unmasked_sel = {read_addr_unmasked_gnt[ENTRIES-1:1], ~|read_addr_unmasked_gnt[ENTRIES-1:1]};
    reg [ENTRIES-1:0] rsp_round_mask;
    wire [ENTRIES-1:0] rsp_round_mask_next, rsp_masked_req, rsp_masked_gnt, rsp_unmasked_gnt;
    wire [ENTRIES-1:0] rsp_masked_sel, rsp_unmasked_sel;
    wire rsp_use_masked = |rsp_masked_req;
    genvar rsp_entry_idx;
    generate
        for (rsp_entry_idx = 0; rsp_entry_idx < ENTRIES; rsp_entry_idx = rsp_entry_idx + 1) begin : g_rsp_round
            if (rsp_entry_idx == 0) begin : g_first_entry
                assign rsp_round_mask_next[rsp_entry_idx] = 1'b0;
                assign rsp_masked_gnt[rsp_entry_idx] = rsp_masked_req[rsp_entry_idx];
                assign rsp_unmasked_gnt[rsp_entry_idx] = entry_rsp_req[rsp_entry_idx];
            end else begin : g_later_entry
                assign rsp_round_mask_next[rsp_entry_idx] = |rsp_gnt_onehot[rsp_entry_idx-1:0];
                assign rsp_masked_gnt[rsp_entry_idx] = rsp_masked_req[rsp_entry_idx] & ~|rsp_masked_req[rsp_entry_idx-1:0];
                assign rsp_unmasked_gnt[rsp_entry_idx] = entry_rsp_req[rsp_entry_idx] & ~|entry_rsp_req[rsp_entry_idx-1:0];
            end
        end
    endgenerate
    always @(posedge clk) begin
        if (rst) rsp_round_mask <= {ENTRIES{1'b0}};
        else if (response_taken && response_valid) rsp_round_mask <= rsp_round_mask_next;
    end
    assign rsp_masked_req = entry_rsp_req & rsp_round_mask;
    assign rsp_masked_sel = {rsp_masked_gnt[ENTRIES-1:1], ~|rsp_masked_gnt[ENTRIES-1:1]};
    assign rsp_unmasked_sel = {rsp_unmasked_gnt[ENTRIES-1:1], ~|rsp_unmasked_gnt[ENTRIES-1:1]};
    reg [ENTRIES-1:0] token_round_mask;
    wire [ENTRIES-1:0] token_round_mask_next, token_masked_req, token_masked_gnt, token_unmasked_gnt;
    wire [ENTRIES-1:0] token_masked_sel, token_unmasked_sel;
    wire token_use_masked = |token_masked_req;
    genvar token_entry_idx;
    generate
        for (token_entry_idx = 0; token_entry_idx < ENTRIES; token_entry_idx = token_entry_idx + 1) begin : g_token_round
            if (token_entry_idx == 0) begin : g_first_entry
                assign token_round_mask_next[token_entry_idx] = 1'b0;
                assign token_masked_gnt[token_entry_idx] = token_masked_req[token_entry_idx];
                assign token_unmasked_gnt[token_entry_idx] = entry_token_req[token_entry_idx];
            end else begin : g_later_entry
                assign token_round_mask_next[token_entry_idx] = |token_gnt_onehot[token_entry_idx-1:0];
                assign token_masked_gnt[token_entry_idx] = token_masked_req[token_entry_idx] & ~|token_masked_req[token_entry_idx-1:0];
                assign token_unmasked_gnt[token_entry_idx] = entry_token_req[token_entry_idx] & ~|entry_token_req[token_entry_idx-1:0];
            end
        end
    endgenerate
    always @(posedge clk) begin
        if (rst) token_round_mask <= {ENTRIES{1'b0}};
        else if (refill_token_granted && refill_token_valid) token_round_mask <= token_round_mask_next;
    end
    assign token_masked_req = entry_token_req & token_round_mask;
    assign token_masked_sel = {token_masked_gnt[ENTRIES-1:1], ~|token_masked_gnt[ENTRIES-1:1]};
    assign token_unmasked_sel = {token_unmasked_gnt[ENTRIES-1:1], ~|token_unmasked_gnt[ENTRIES-1:1]};
    wire [LINE_ADDR_WIDTH-1:0] read_line_addr, token_line_addr;
    wire read_addr_unique;
    wire [RSP_WIDTH-1:0] rsp_packet_pick;
    wire [SEAT_IDX_WIDTH-1:0] rsp_seat_pick;
    reg [LINE_ADDR_WIDTH-1:0] read_addr_line_masked, read_addr_line_unmasked, token_line_masked, token_line_unmasked;
    reg read_addr_unique_masked, read_addr_unique_unmasked;
    reg [RSP_WIDTH-1:0] rsp_packet_masked, rsp_packet_unmasked;
    reg [SEAT_IDX_WIDTH-1:0] rsp_seat_masked, rsp_seat_unmasked;
    integer pick_entry_idx;
    always @* begin
        read_addr_line_masked = {LINE_ADDR_WIDTH{1'b0}}; read_addr_line_unmasked = {LINE_ADDR_WIDTH{1'b0}};
        token_line_masked = {LINE_ADDR_WIDTH{1'b0}}; token_line_unmasked = {LINE_ADDR_WIDTH{1'b0}};
        rsp_packet_masked = {RSP_WIDTH{1'b0}}; rsp_packet_unmasked = {RSP_WIDTH{1'b0}};
        rsp_seat_masked = {SEAT_IDX_WIDTH{1'b0}}; rsp_seat_unmasked = {SEAT_IDX_WIDTH{1'b0}};
        read_addr_unique_masked = 1'b0; read_addr_unique_unmasked = 1'b0;
        for (pick_entry_idx = 0; pick_entry_idx < ENTRIES; pick_entry_idx = pick_entry_idx + 1) begin
            read_addr_line_masked = read_addr_line_masked | ({LINE_ADDR_WIDTH{read_addr_masked_sel[pick_entry_idx]}} & entry_line_addr[pick_entry_idx*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH]);
            read_addr_line_unmasked = read_addr_line_unmasked | ({LINE_ADDR_WIDTH{read_addr_unmasked_sel[pick_entry_idx]}} & entry_line_addr[pick_entry_idx*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH]);
            token_line_masked = token_line_masked | ({LINE_ADDR_WIDTH{token_masked_sel[pick_entry_idx]}} & entry_line_addr[pick_entry_idx*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH]);
            token_line_unmasked = token_line_unmasked | ({LINE_ADDR_WIDTH{token_unmasked_sel[pick_entry_idx]}} & entry_line_addr[pick_entry_idx*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH]);
            rsp_packet_masked = rsp_packet_masked | ({RSP_WIDTH{rsp_masked_sel[pick_entry_idx]}} & entry_rsp_packet[pick_entry_idx*RSP_WIDTH +: RSP_WIDTH]);
            rsp_packet_unmasked = rsp_packet_unmasked | ({RSP_WIDTH{rsp_unmasked_sel[pick_entry_idx]}} & entry_rsp_packet[pick_entry_idx*RSP_WIDTH +: RSP_WIDTH]);
            rsp_seat_masked = rsp_seat_masked | ({SEAT_IDX_WIDTH{rsp_masked_sel[pick_entry_idx]}} & entry_rsp_seat[pick_entry_idx*SEAT_IDX_WIDTH +: SEAT_IDX_WIDTH]);
            rsp_seat_unmasked = rsp_seat_unmasked | ({SEAT_IDX_WIDTH{rsp_unmasked_sel[pick_entry_idx]}} & entry_rsp_seat[pick_entry_idx*SEAT_IDX_WIDTH +: SEAT_IDX_WIDTH]);
            read_addr_unique_masked = read_addr_unique_masked | (read_addr_masked_sel[pick_entry_idx] & entry_unique_read[pick_entry_idx]);
            read_addr_unique_unmasked = read_addr_unique_unmasked | (read_addr_unmasked_sel[pick_entry_idx] & entry_unique_read[pick_entry_idx]);
        end
    end
    assign read_line_addr = read_addr_use_masked ? read_addr_line_masked : read_addr_line_unmasked;
    assign read_addr_unique = read_addr_use_masked ? read_addr_unique_masked : read_addr_unique_unmasked;
    assign token_line_addr = token_use_masked ? token_line_masked : token_line_unmasked;
    assign rsp_packet_pick = rsp_use_masked ? rsp_packet_masked : rsp_packet_unmasked;
    assign rsp_seat_pick = rsp_use_masked ? rsp_seat_masked : rsp_seat_unmasked;
    assign axi_read_req_line_addr   = read_line_addr;
    assign axi_read_req_sub_id    = read_addr_gnt_idx;
    assign axi_read_req_unique = read_addr_unique;
    assign response_packet  = rsp_packet_pick;
    assign response_seat = rsp_seat_pick;
    assign refill_token_entry_id    = token_gnt_idx;
    assign refill_token_line_addr  = token_line_addr;
    reg [ENTRIES-1:0] lookup_first_onehot;
    reg         lower_match_seen;
    integer     lookup_entry_idx;
    always @* begin
        lower_match_seen = 1'b0;
        for (lookup_entry_idx = 0; lookup_entry_idx < ENTRIES; lookup_entry_idx = lookup_entry_idx + 1) begin
            lookup_first_onehot[lookup_entry_idx] = lookup_match[lookup_entry_idx] & ~lower_match_seen;
            lower_match_seen     = lower_match_seen | lookup_match[lookup_entry_idx];
        end
    end
    assign lookup_entry_has_data = |(lookup_first_onehot & entry_has_data);
    assign s1_install_state  = entry_install_state[2*s1_install_entry_id +: 2];
    assign s1_install_is_swap   = entry_is_swap[s1_install_entry_id];
    assign s1_install_vc_slot   = entry_swap_vc_slot[s1_install_entry_id*VC_ID_WIDTH +: VC_ID_WIDTH];
    reg     [LINE_WIDTH-1:0] install_line_pick;
    reg     [LINE_WIDTH-1:0] s2_install_line_q;
    integer              install_entry_idx;
    always @* begin : install_line_pick_proc
        install_line_pick = {LINE_WIDTH{1'b0}};
        for (install_entry_idx = 0; install_entry_idx < ENTRIES; install_entry_idx = install_entry_idx + 1)
            install_line_pick = install_line_pick |
                ({LINE_WIDTH{s1_install_entry_id == install_entry_idx}} & entry_line_data[install_entry_idx*LINE_WIDTH +: LINE_WIDTH]);
    end
    always @(posedge clk) begin : install_line_reg_proc
        s2_install_line_q <= install_line_pick;
    end
    wire [GRANULES*ENTRIES-1:0] install_entry_onehot_unused;
    assign install_entry_onehot_unused = s2_install_entry_onehot;
    assign s2_install_line_data = s2_install_line_q;
    assign any_entry_busy  = |entry_busy;
    assign s1_install_is_prefetch = entry_is_prefetch[s1_install_entry_id];
    localparam PF_PADDED_ENTRIES = (1 << MSHR_ID_WIDTH);
    localparam PF_THERMO_STRIDE  = 2 * PF_PADDED_ENTRIES;
    localparam PF_THERMO_BITS    = (MSHR_ID_WIDTH + 1) * PF_THERMO_STRIDE;
    reg  [PF_THERMO_BITS-1:0] pf_thermo_levels;
    reg                pf_room_q;
    integer            pf_level_idx;
    integer            pf_group_idx;
    integer            pf_slot_idx;
    integer            pf_low_idx;
    integer            pf_high_idx;
    integer            pf_group_width;
    reg                pf_merge_bit;
    always @* begin
        pf_thermo_levels = {PF_THERMO_BITS{1'b0}};
        for (pf_group_idx = 0; pf_group_idx < PF_PADDED_ENTRIES; pf_group_idx = pf_group_idx + 1) begin
            pf_thermo_levels[pf_group_idx*2]     = 1'b1;
            pf_thermo_levels[pf_group_idx*2 + 1] = (pf_group_idx < ENTRIES) ? entry_busy_prefetch[pf_group_idx % ENTRIES] : 1'b0;
        end
        for (pf_level_idx = 0; pf_level_idx < MSHR_ID_WIDTH; pf_level_idx = pf_level_idx + 1) begin
            pf_group_width = (1 << pf_level_idx);
            for (pf_group_idx = 0; pf_group_idx < PF_PADDED_ENTRIES / 2; pf_group_idx = pf_group_idx + 1) begin
                for (pf_slot_idx = 0; pf_slot_idx <= PF_PADDED_ENTRIES; pf_slot_idx = pf_slot_idx + 1) begin
                    if (pf_group_idx < (PF_PADDED_ENTRIES >> (pf_level_idx + 1)) && pf_slot_idx <= 2*pf_group_width) begin
                        pf_merge_bit = 1'b0;
                        for (pf_low_idx = 0; pf_low_idx <= PF_PADDED_ENTRIES / 2; pf_low_idx = pf_low_idx + 1) begin
                            pf_high_idx = pf_slot_idx - pf_low_idx;
                            if (pf_low_idx <= pf_group_width && pf_high_idx >= 0 && pf_high_idx <= pf_group_width)
                                pf_merge_bit = pf_merge_bit |
                                    (pf_thermo_levels[pf_level_idx*PF_THERMO_STRIDE + (2*pf_group_idx)*(pf_group_width+1) + pf_low_idx] &
                                     pf_thermo_levels[pf_level_idx*PF_THERMO_STRIDE + (2*pf_group_idx+1)*(pf_group_width+1) + pf_high_idx]);
                        end
                        pf_thermo_levels[(pf_level_idx+1)*PF_THERMO_STRIDE + pf_group_idx*(2*pf_group_width+1) + pf_slot_idx] = pf_merge_bit;
                    end
                end
            end
        end
    end
    localparam PF_ROOM_IF_NONE_LIMIT  = PF_MSHR_MAX;
    localparam PF_ROOM_IF_ALLOCATE_LIMIT = (PF_MSHR_MAX == 0) ? 0 : (PF_MSHR_MAX - 1);
    wire pf_room_if_allocate;
    wire pf_room_if_none;
    localparam PF_ROOM_TOP_BASE = MSHR_ID_WIDTH * PF_THERMO_STRIDE;
    generate
        if (PF_ROOM_IF_ALLOCATE_LIMIT <= 0) begin : g_alloc_limit_zero
            assign pf_room_if_allocate = 1'b0;
        end else if (PF_ROOM_IF_ALLOCATE_LIMIT > ENTRIES) begin : g_alloc_limit_above
            assign pf_room_if_allocate = 1'b1;
        end else begin : g_alloc_limit_inside
            assign pf_room_if_allocate = ~pf_thermo_levels[PF_ROOM_TOP_BASE + PF_ROOM_IF_ALLOCATE_LIMIT];
        end
        if (PF_ROOM_IF_NONE_LIMIT <= 0) begin : g_none_limit_zero
            assign pf_room_if_none = 1'b0;
        end else if (PF_ROOM_IF_NONE_LIMIT > ENTRIES) begin : g_none_limit_above
            assign pf_room_if_none = 1'b1;
        end else begin : g_none_limit_inside
            assign pf_room_if_none = ~pf_thermo_levels[PF_ROOM_TOP_BASE + PF_ROOM_IF_NONE_LIMIT];
        end
    endgenerate
    always @(posedge clk) begin : pf_room_proc
        if (rst) pf_room_q <= (PF_MSHR_MAX != 0);
        else     pf_room_q <= allocate_valid ? (allocate_is_prefetch ? pf_room_if_allocate : pf_room_if_none)
                                             : pf_room_if_none;
    end
    assign prefetch_can_allocate = pf_room_q;
    genvar entry_idx;
    generate
        for (entry_idx = 0; entry_idx < ENTRIES; entry_idx = entry_idx + 1) begin : g_entry
            l1d_mshr_entry #(`L1D_PARAMS_PASS, .ENTRY_ID(entry_idx)) u_mshr_entry (
                .clk                     (clk),
                .rst                     (rst),
                .allocate_valid          (allocate_valid && free_entry_onehot[entry_idx]),
                .allocate_line_addr      (allocate_line_addr),
                .allocate_is_swap        (allocate_is_swap),
                .allocate_swap_line_data (allocate_swap_line_data),
                .allocate_swap_dirty     (allocate_swap_dirty),
                .allocate_swap_shared    (allocate_swap_shared),
                .allocate_swap_vc_slot   (allocate_swap_vc_slot),
                .allocate_unique_read    (allocate_unique_read),
                .allocate_seat           (allocate_seat),
                .allocate_is_write       (allocate_is_write),
                .allocate_no_response    (allocate_no_response),
                .allocate_is_prefetch    (allocate_is_prefetch),
                .allocate_access_size    (allocate_access_size),
                .allocate_master_id      (allocate_master_id),
                .allocate_rob_index      (allocate_rob_index),
                .allocate_port           (allocate_port),
                .allocate_byte_offset    (allocate_byte_offset),
                .allocate_store_data     (allocate_store_data),
                .axi_read_addr_accepted  (axi_read_req_ready && read_addr_control_gnt_onehot[entry_idx]),
                .axi_read_beat_valid     (axi_read_beat_valid && (axi_read_beat_sub_id == entry_idx)),
                .axi_read_beat_data      (axi_read_beat_data),
                .axi_read_beat_last      (axi_read_beat_last),
                .axi_read_beat_error     (axi_read_beat_error),
                .axi_read_beat_shared    (axi_read_beat_shared),
                .axi_read_beat_dirty     (axi_read_beat_dirty),
                .response_taken          (response_taken && rsp_control_gnt_onehot[entry_idx]),
                .refill_token_granted    (refill_token_granted && token_control_gnt_onehot[entry_idx]),
                .refill_token_held_by_s1 (s1_token_held_valid && (s1_token_held_entry_id == entry_idx)),
                .install_done_by_s2      (s2_install_done_valid && (s2_install_done_entry_id == entry_idx)),
                .entry_busy              (entry_busy[entry_idx]),
                .entry_line_addr         (entry_line_addr[entry_idx*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH]),
                .axi_read_addr_request   (entry_read_addr_req[entry_idx]),
                .axi_read_is_unique      (entry_unique_read[entry_idx]),
                .response_request        (entry_rsp_req[entry_idx]),
                .response_packet         (entry_rsp_packet[entry_idx*RSP_WIDTH +: RSP_WIDTH]),
                .response_seat           (entry_rsp_seat[entry_idx*SEAT_IDX_WIDTH +: SEAT_IDX_WIDTH]),
                .refill_token_request    (entry_token_req[entry_idx]),
                .axi_read_addr_request_control (entry_read_addr_req_control[entry_idx]),
                .response_request_control      (entry_rsp_req_control[entry_idx]),
                .refill_token_request_control  (entry_token_req_control[entry_idx]),
                .line_buffer_data        (entry_line_data[entry_idx*LINE_WIDTH +: LINE_WIDTH]),
                .install_state           (entry_install_state[2*entry_idx +: 2]),
                .line_buffer_has_data    (entry_has_data[entry_idx]),
                .entry_is_swap           (entry_is_swap[entry_idx]),
                .entry_swap_vc_slot      (entry_swap_vc_slot[entry_idx*VC_ID_WIDTH +: VC_ID_WIDTH]),
                .entry_freed_pulse       (entry_freed_pulses[entry_idx]),
                .entry_is_prefetch       (entry_is_prefetch[entry_idx]),
                .entry_busy_prefetch     (entry_busy_prefetch[entry_idx])
            );
            always @(posedge clk) begin
                if (rst) begin
                    lookup_line_match_q[entry_idx] <= 1'b0;
                end else if (entry_busy[entry_idx]) begin
                    lookup_line_match_q[entry_idx] <= (entry_line_addr[entry_idx*LINE_ADDR_WIDTH +: LINE_ADDR_WIDTH] == lookup_line_addr_next);
                end else begin
                    lookup_line_match_q[entry_idx] <= (allocate_line_addr == lookup_line_addr_next);
                end
            end
        end
    endgenerate
endmodule
`default_nettype wire
