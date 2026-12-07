`ifndef L1D_BANK_S1_V
`define L1D_BANK_S1_V
`default_nettype none
`include "l1d_defines.vh"
module l1d_bank_s1 #(
    parameter BANK_ID = 0
) (
    clk, rst,
    s1_valid, s1_kind, s1_seat, s1_req, s1_mshr_id, s1_line_addr, s1_maintenance_way, s1_maintenance_is_flush, s1_snp_inv, s1_snp_id, s1_kill,
    s1_coded_tags, s1_coded_lines, s1_store_byte_en, r_line_addr,
    amo_lock_valid, amo_lock_line,
    install_state, install_is_swap, install_vc_slot, install_is_pf, vc_has_free_slot, vc_free_slot,
    sc_reservation_matches, reservation_line_addr,
    refill_held, reservation_clear_valid, reservation_clear_line, clear_line_is_s2_line, clear_line_is_reservation,
    vector_read_slot, vector_read_line_data,
    s2_valid, s2_kind, s2_seat, s2_req, s2_mshr_id, s2_line_addr, s2_snp_inv, s2_snp_id,
    s2_hit, s2_sc_fail, s2_snp_hit, s2_snp_hands_data, s2_way, s2_token_held, s2_refill_is_swap, s2_kill,
    s2_load_words, s2_lines, s2_store_byte_en, s2_store_line_data,
    s2_victim_wb_pend, s2_victim_valid, s2_victim_dirty, s2_victim_shared, s2_victim_line_addr, s2_victim_vc_slot,
    s2_tag_hit, s2_pf_hit,
    s2_data_syndrome, s2_data_granule_correctable, s2_data_way_correctable, s2_data_way_uncorrectable, s2_stored_check,
    s2_tag_syndrome, s2_tag_correctable_raw, s2_tag_correctable, s2_tag_uncorrectable, s2_tag_blocked,
    s2_tags, s2_way_onehot_copy, s2_mshr_id_onehot_copy,
    s2_kind_onehot_copy, s2_live_copy,
    s2_new_byte_sel, s2_keep_byte_sel, s2_keep_way_sel
);
    `include "l1d_encodings.vh"
    localparam [1:0]   BANK_FIELD = BANK_ID;
    input  wire                        clk;
    input  wire                        rst;
    input  wire                        s1_valid;
    input  wire [1:0]                  s1_kind;
    input  wire [2:0]           s1_seat;
    input  wire [147:0]            s1_req;
    input  wire [2:0]        s1_mshr_id;
    input  wire [57:0]      s1_line_addr;
    input  wire [1:0]            s1_maintenance_way;
    input  wire                        s1_maintenance_is_flush;
    input  wire                        s1_snp_inv;
    input  wire [0:0]         s1_snp_id;
    input  wire                        s1_kill;
    input  wire [227:0]     s1_coded_tags;
    input  wire [2303:0]     s1_coded_lines;
    input  wire [63:0]           s1_store_byte_en;
    input  wire [57:0]      r_line_addr;
    input  wire                        amo_lock_valid;
    input  wire [57:0]      amo_lock_line;
    input  wire [1:0]                  install_state;
    input  wire                        install_is_swap;
    input  wire [2:0]          install_vc_slot;
    input  wire                        install_is_pf;
    input  wire                        vc_has_free_slot;
    input  wire [2:0]          vc_free_slot;
    input  wire                        sc_reservation_matches;
    input  wire [57:0]      reservation_line_addr;
    output wire                        refill_held;
    output wire                        reservation_clear_valid;
    output wire [57:0]      reservation_clear_line;
    output wire                        clear_line_is_s2_line;
    output wire                        clear_line_is_reservation;
    output wire [0:0]       vector_read_slot;
    input  wire [511:0]           vector_read_line_data;
    output reg                         s2_valid;
    output reg  [1:0]                  s2_kind;
    output reg  [2:0]           s2_seat;
    output reg  [147:0]            s2_req;
    output reg  [2:0]        s2_mshr_id;
    output reg  [57:0]      s2_line_addr;
    output reg                         s2_snp_inv;
    output reg  [0:0]         s2_snp_id;
    output reg                         s2_hit;
    output reg                         s2_sc_fail;
    output reg                         s2_snp_hit;
    output reg                         s2_snp_hands_data;
    output reg  [1:0]            s2_way;
    output reg                         s2_token_held;
    output reg                         s2_refill_is_swap;
    output reg                         s2_kill;
    output reg  [255:0] s2_load_words;
    output reg  [2047:0]      s2_lines;
    output reg  [63:0]       s2_store_byte_en;
    output reg  [511:0]           s2_store_line_data;
    output reg                         s2_victim_wb_pend;
    output reg                         s2_victim_valid;
    output reg                         s2_victim_dirty;
    output reg                         s2_victim_shared;
    output reg  [57:0]      s2_victim_line_addr;
    output reg  [2:0]          s2_victim_vc_slot;
    output reg                         s2_tag_hit;
    output reg                         s2_pf_hit;
    output reg  [223:0]           s2_data_syndrome;
    output reg  [31:0]            s2_data_granule_correctable;
    output reg  [3:0]             s2_data_way_correctable;
    output reg  [3:0]             s2_data_way_uncorrectable;
    output reg  [255:0]   s2_stored_check;
    output reg  [23:0]          s2_tag_syndrome;
    output reg  [3:0]             s2_tag_correctable_raw;
    output reg  [3:0]             s2_tag_correctable;
    output reg  [3:0]             s2_tag_uncorrectable;
    output reg                         s2_tag_blocked;
    output reg  [199:0]       s2_tags;
    output reg  [47:0] s2_way_onehot_copy;
    output reg  [63:0] s2_mshr_id_onehot_copy;
    output reg [KIND_SNOOP:KIND_LSU] s2_kind_onehot_copy;
    output reg [9:0] s2_live_copy;
    output reg [63:0]     s2_new_byte_sel;
    output reg [63:0]     s2_keep_byte_sel;
    output reg [31:0]  s2_keep_way_sel;
    wire [199:0]    s1_tags;
    wire [2047:0]   s1_lines;
    genvar split_way_idx;
    generate
        for (split_way_idx = 0; split_way_idx < 4; split_way_idx = split_way_idx + 1) begin : g_split_way
            assign s1_tags[split_way_idx*50 +: 50]      = s1_coded_tags[split_way_idx*57 +: 50];
            assign s1_lines[split_way_idx*512 +: 512] = s1_coded_lines[split_way_idx*576 +: 512];
        end
    endgenerate
    wire [5:0] s1_set;
    wire [49:0]   s1_tag;
    wire               s1_cacheable;
    wire               s1_store;
    wire               s1_amo;
    wire               s1_is_sc;
    wire               s1_pf;
    wire [5:0] s1_byte_offset;
    wire [1:0] s1_access_size;
    wire [63:0] s1_write_data;
    wire               s1_lsu, s1_refill, s1_maintenance_valid, s1_snp;
    wire               s1_whole_line;
    wire               s2_lsu;
    assign s1_set     = s1_line_addr[2 +: 6];
    wire [5:0] r_set;
    assign r_set      = r_line_addr[2 +: 6];
    assign s1_tag     = s1_line_addr[8 +: 50];
    assign s1_cacheable   = s1_req[135];
    assign s1_store   = (s1_req[136] == OPERATION_WRITE);
    assign s1_amo     = s1_req[137];
    assign s1_is_sc   = s1_amo && !s1_req[138] && s1_store;
    assign s1_pf      = s1_req[146];
    assign s1_byte_offset     = s1_req[64 +: 6];
    assign s1_access_size    = s1_req[133 +: 2];
    assign s1_write_data   = s1_req[0 +: 64];
    assign s1_lsu     = s1_valid && (s1_kind == KIND_LSU);
    assign s1_refill  = s1_valid && (s1_kind == KIND_REFILL);
    assign s1_maintenance_valid   = s1_valid && (s1_kind == KIND_MAINTENANCE);
    assign s1_snp     = s1_valid && (s1_kind == KIND_SNOOP);
    assign s1_whole_line = s1_req[145];
    assign s2_lsu     = s2_valid && (s2_kind == KIND_LSU);
    assign vector_read_slot = s1_req[0 +: 1];
    wire [7:0] set_way_states;
    wire [2:0]   set_plru_bits;
    wire [3:0]   set_pf_bits;
    wire              state_wr_en;
    wire [1:0]  state_wr_way;
    wire [1:0]        state_wr_value;
    wire              plru_wr_en;
    wire [2:0]   plru_wr_value;
    wire              pf_wr_en;
    wire              pf_wr_value;
    wire [1:0]  s1_way;
    wire [3:0]   set_way_valid;
    wire [3:0]   state_wr_way_en;
    wire [7:0] state_wr_way_value;
    wire [3:0]   pf_wr_way_en;
    wire [3:0]   plru_wr_way_en;
    wire [11:0] plru_next_per_way;
    wire [3:0]   meta_first_invalid_onehot_unused;
    wire              meta_any_invalid_unused;
    l1d_meta_flops u_meta (
        .clk                    (clk),
        .rst                    (rst),
        .read_set               (s1_set),
        .read_set_next          (r_set),
        .read_way_states_flat   (set_way_states),
        .read_way_valid         (set_way_valid),
        .read_plru_bits         (set_plru_bits),
        .read_pf_bits           (set_pf_bits),
        .read_first_invalid_onehot (meta_first_invalid_onehot_unused),
        .read_any_invalid       (meta_any_invalid_unused),
        .state_write_enable     (state_wr_en),
        .state_write_set        (s1_set),
        .state_write_way        (state_wr_way),
        .state_write_value      (state_wr_value),
        .state_write_way_enable (state_wr_way_en),
        .state_write_way_value  (state_wr_way_value),
        .plru_write_enable      (plru_wr_en),
        .plru_write_set         (s1_set),
        .plru_write_value       (plru_wr_value),
        .plru_write_way_enable  (plru_wr_way_en),
        .plru_write_way_value   (plru_next_per_way),
        .pf_write_enable        (pf_wr_en),
        .pf_write_set           (s1_set),
        .pf_write_way           (s1_way),
        .pf_write_value         (pf_wr_value),
        .pf_write_way_enable    (pf_wr_way_en)
    );
    wire [223:0]  data_syndrome;
    wire [31:0]   data_granule_correctable;
    wire [31:0]   data_granule_uncorrectable;
    wire [3:0]    data_way_correctable;
    wire [3:0]    data_way_uncorrectable;
    wire [23:0] tag_syndrome;
    wire [3:0]    tag_correctable_raw;
    wire [3:0]    tag_uncorrectable_raw;
    wire [3:0]    way_valid;
    wire [3:0]    tag_correctable;
    wire [3:0]    tag_uncorrectable;
    wire               tag_err_any;
    wire [255:0] s1_stored_check;
    generate
        if (1 != 0) begin : g_ecc
            genvar ecc_way_idx, ecc_granule_idx;
            for (ecc_way_idx = 0; ecc_way_idx < 4; ecc_way_idx = ecc_way_idx + 1) begin : g_ecc_way
                for (ecc_granule_idx = 0; ecc_granule_idx < 8; ecc_granule_idx = ecc_granule_idx + 1) begin : g_ecc_granule
                    wire parity_unused;
                    l1d_ecc_syn #(.DATA_WIDTH(64), .HAMMING_WIDTH(7)) u_data_ecc_syn (
                        .data          (s1_coded_lines[ecc_way_idx*576 + ecc_granule_idx*64 +: 64]),
                        .check_bits         (s1_coded_lines[ecc_way_idx*576 + 512 + ecc_granule_idx*8 +: 8]),
                        .syndrome      (data_syndrome[(ecc_way_idx*8 + ecc_granule_idx)*7 +: 7]),
                        .parity_odd    (parity_unused),
                        .correctable   (data_granule_correctable[ecc_way_idx*8 + ecc_granule_idx]),
                        .uncorrectable (data_granule_uncorrectable[ecc_way_idx*8 + ecc_granule_idx])
                    );
                end
                assign data_way_correctable[ecc_way_idx] = |data_granule_correctable[ecc_way_idx*8 +: 8];
                assign s1_stored_check[ecc_way_idx*64 +: 64] = s1_coded_lines[ecc_way_idx*576 + 512 +: 64];
                assign data_way_uncorrectable[ecc_way_idx] = |data_granule_uncorrectable[ecc_way_idx*8 +: 8];
                wire tag_parity_unused;
                l1d_ecc_syn #(.DATA_WIDTH(50), .HAMMING_WIDTH(6)) u_tag_ecc_syn (
                    .data          (s1_coded_tags[ecc_way_idx*57 +: 50]),
                    .check_bits         (s1_coded_tags[ecc_way_idx*57 + 50 +: 7]),
                    .syndrome      (tag_syndrome[ecc_way_idx*6 +: 6]),
                    .parity_odd    (tag_parity_unused),
                    .correctable   (tag_correctable_raw[ecc_way_idx]),
                    .uncorrectable (tag_uncorrectable_raw[ecc_way_idx])
                );
            end
        end else begin : g_no_ecc
            assign data_syndrome  = {224{1'b0}};
            assign data_granule_correctable   = {32{1'b0}};
            assign data_granule_uncorrectable  = {32{1'b0}};
            assign data_way_correctable    = {4{1'b0}};
            assign data_way_uncorrectable    = {4{1'b0}};
            assign tag_syndrome   = {24{1'b0}};
            assign tag_correctable_raw    = {4{1'b0}};
            assign tag_uncorrectable_raw = {4{1'b0}};
            assign s1_stored_check = {256{1'b0}};
        end
    endgenerate
    genvar valid_way_idx;
    generate
        for (valid_way_idx = 0; valid_way_idx < 4; valid_way_idx = valid_way_idx + 1) begin : g_way_valid
            assign way_valid[valid_way_idx] = set_way_valid[valid_way_idx];
            assign tag_correctable[valid_way_idx]    = tag_correctable_raw[valid_way_idx] & way_valid[valid_way_idx];
            assign tag_uncorrectable[valid_way_idx]    = tag_uncorrectable_raw[valid_way_idx] & way_valid[valid_way_idx];
        end
    endgenerate
    assign tag_err_any = |(tag_correctable | tag_uncorrectable);
    wire             tag_hit;
    wire [1:0] hit_way, victim_way, refill_victim_way;
    wire [1:0] accessed_way;
    assign accessed_way = (s1_kind == KIND_LSU) ? hit_way : refill_victim_way;
    wire [2:0]  lookup_plru_bits_next;
    wire             lookup_hit;
    wire [1:0] lookup_hit_way;
    l1d_s1_lookup u_lookup (
        .way_tags_flat   (s1_tags),
        .way_states_flat (set_way_states),
        .plru_bits       (set_plru_bits),
        .lookup_tag      (s1_tag),
        .accessed_way    (accessed_way),
        .hit             (lookup_hit),
        .hit_way         (lookup_hit_way),
        .victim_way      (victim_way),
        .plru_bits_next  (lookup_plru_bits_next)
    );
    wire [3:0]   way_tag_match;
    wire [3:0]   hit_way_onehot;
    wire [3:0]   refill_victim_onehot;
    wire [3:0]   accessed_way_onehot;
    wire [3:0]   hit_first_onehot;
    wire [7:0] plru_victim_per_way;
    wire [3:0]   first_invalid_onehot;
    wire              any_invalid;
    wire [3:0]   plru_victim_onehot;
    wire [3:0]   victim_before_lock_onehot;
    wire [3:0]   way_is_locked;
    wire [3:0]   partner_valid;
    assign any_invalid = !(&way_valid);
    genvar lookup_way_idx;
    generate
        for (lookup_way_idx = 0; lookup_way_idx < 4; lookup_way_idx = lookup_way_idx + 1) begin : g_hit_onehot
            wire [1:0] plru_access_way;
            assign plru_access_way           = lookup_way_idx;
            assign way_tag_match[lookup_way_idx]  = way_valid[lookup_way_idx] && (s1_tags[lookup_way_idx*50 +: 50] == s1_tag);
            if (lookup_way_idx == 0) begin : g_first_way
                assign hit_way_onehot[lookup_way_idx] = way_tag_match[lookup_way_idx] || !(|way_tag_match);
                assign hit_first_onehot[lookup_way_idx]  = way_tag_match[lookup_way_idx];
                assign first_invalid_onehot[lookup_way_idx]  = !way_valid[lookup_way_idx];
            end else begin : g_upper_way
                assign hit_way_onehot[lookup_way_idx] = way_tag_match[lookup_way_idx] && !(|way_tag_match[lookup_way_idx-1:0]);
                assign hit_first_onehot[lookup_way_idx]  = hit_way_onehot[lookup_way_idx];
                assign first_invalid_onehot[lookup_way_idx]  = !way_valid[lookup_way_idx] && (&way_valid[lookup_way_idx-1:0]);
            end
            assign accessed_way_onehot[lookup_way_idx]     = (s1_kind == KIND_LSU) ? hit_way_onehot[lookup_way_idx] : refill_victim_onehot[lookup_way_idx];
            l1d_plru u_plru_way (
                .plru_bits      (set_plru_bits),
                .accessed_way   (plru_access_way),
                .victim_way     (plru_victim_per_way[lookup_way_idx*2 +: 2]),
                .plru_bits_next (plru_next_per_way[lookup_way_idx*(4-1) +: 4-1])
            );
        end
    endgenerate
    assign tag_hit = |way_tag_match;
    reg  [2:0] plru_pick;
    reg  [1:0]      hit_state_pick;
    reg  [1:0] hit_way_pick;
    integer         pick_way_idx;
    always @* begin
        plru_pick   = {(4-1){1'b0}};
        hit_state_pick = 2'b00;
        hit_way_pick = {2{1'b0}};
        for (pick_way_idx = 0; pick_way_idx < 4; pick_way_idx = pick_way_idx + 1) begin
            hit_way_pick = hit_way_pick | ({2{hit_way_onehot[pick_way_idx]}} & pick_way_idx[1:0]);
            plru_pick   = plru_pick   | ({(4-1){accessed_way_onehot[pick_way_idx]}} & plru_next_per_way[pick_way_idx*(4-1) +: 4-1]);
            hit_state_pick = hit_state_pick | ({2{hit_way_onehot[pick_way_idx]}} & set_way_states[2*pick_way_idx +: 2]);
        end
    end
    assign plru_wr_value = plru_pick;
    wire [1:0] hit_state;
    assign hit_state = hit_state_pick;
    assign hit_way = hit_way_pick;
    wire s2_lr_or_sc;
    wire sc_may_succeed;
    wire s1_live;
    wire s1_sc_fail;
    wire s1_lsu_tag_hit;
    assign s2_lr_or_sc   = s2_lsu && s2_req[137] && !s2_req[138];
    assign sc_may_succeed     = sc_reservation_matches && !s2_lr_or_sc;
    assign s1_live   = s1_lsu && !s1_kill && !s1_pf && !tag_err_any;
    assign s1_sc_fail = s1_live && s1_cacheable && s1_is_sc && !sc_may_succeed;
    assign s1_lsu_tag_hit = s1_live && s1_cacheable && tag_hit && !s1_sc_fail;
    wire s1_lsu_tag_hit_early;
    wire s1_lsu_served_if_hit;
    assign s1_lsu_served_if_hit       = s1_lsu && !s1_kill && !s1_pf && s1_cacheable && !(s1_is_sc && !sc_may_succeed);
    assign s1_lsu_tag_hit_early = s1_lsu_served_if_hit && tag_hit;
    wire [57:0] lookup_victim_line;
    wire                   victim_is_locked;
    wire [1:0]             victim_state;
    wire                   victim_valid, victim_dirty;
    wire [57:0] victim_line_addr;
    wire [2:0]     refill_vc_slot;
    assign lookup_victim_line  = {s1_tags[victim_way*50 +: 50], s1_set, BANK_FIELD};
    wire [3:0] way_line_is_locked;
    genvar lock_way_idx;
    generate
        for (lock_way_idx = 0; lock_way_idx < 4; lock_way_idx = lock_way_idx + 1) begin : g_lock_compare
            assign way_line_is_locked[lock_way_idx] = ({s1_tags[lock_way_idx*50 +: 50], s1_set, BANK_FIELD} == amo_lock_line);
        end
    endgenerate
    genvar victim_way_idx;
    generate
        for (victim_way_idx = 0; victim_way_idx < 4; victim_way_idx = victim_way_idx + 1) begin : g_victim_onehot
            wire [1:0] victim_way_number;
            assign victim_way_number          = victim_way_idx;
            assign plru_victim_onehot[victim_way_idx]  = (plru_victim_per_way[1:0] == victim_way_number);
            assign victim_before_lock_onehot[victim_way_idx]  = any_invalid ? first_invalid_onehot[victim_way_idx] : plru_victim_onehot[victim_way_idx];
            assign way_is_locked[victim_way_idx]       = amo_lock_valid && way_line_is_locked[victim_way_idx];
            assign partner_valid[victim_way_idx]  = way_valid[victim_way_idx ^ 1];
            assign refill_victim_onehot[victim_way_idx]    = (victim_before_lock_onehot[victim_way_idx] && !way_is_locked[victim_way_idx]) || (victim_before_lock_onehot[victim_way_idx ^ 1] && way_is_locked[victim_way_idx ^ 1]);
        end
    endgenerate
    assign victim_is_locked = |(victim_before_lock_onehot & way_is_locked);
    reg  [1:0] victim_way_pick;
    reg  [1:0]       victim_state_pick;
    reg  [49:0] victim_tag_pick;
    integer          victim_pick_idx;
    always @* begin
        victim_way_pick = {2{1'b0}};
        victim_state_pick  = 2'b00;
        victim_tag_pick = {50{1'b0}};
        for (victim_pick_idx = 0; victim_pick_idx < 4; victim_pick_idx = victim_pick_idx + 1) begin
            victim_way_pick = victim_way_pick | ({2{refill_victim_onehot[victim_pick_idx]}} & victim_pick_idx[1:0]);
            victim_state_pick  = victim_state_pick  | ({2{refill_victim_onehot[victim_pick_idx]}}     & set_way_states[2*victim_pick_idx +: 2]);
            victim_tag_pick = victim_tag_pick | ({50{refill_victim_onehot[victim_pick_idx]}} & s1_tags[victim_pick_idx*50 +: 50]);
        end
    end
    assign refill_victim_way = victim_way_pick;
    assign victim_state     = victim_state_pick;
    assign victim_valid  = !any_invalid || |(first_invalid_onehot & way_is_locked & partner_valid);
    assign victim_dirty  = (victim_state == STATE_MODIFIED);
    assign victim_line_addr   = {victim_tag_pick, s1_set, BANK_FIELD};
    assign refill_vc_slot   = install_is_swap ? install_vc_slot : vc_free_slot;
    assign refill_held   = s1_refill && victim_valid && !install_is_swap && !vc_has_free_slot;
    wire [1:0]             walk_state;
    wire                   walk_dirty;
    wire [57:0] walk_line_addr;
    wire                   maintenance_held;
    assign walk_state    = set_way_states[2*s1_maintenance_way +: 2];
    assign walk_dirty = (walk_state == STATE_MODIFIED);
    assign walk_line_addr = {s1_tags[s1_maintenance_way*50 +: 50], s1_set, BANK_FIELD};
    assign maintenance_held   = s1_maintenance_valid && walk_dirty && !vc_has_free_slot;
    reg  [3:0] meta_event_code;
    wire [1:0] meta_state_next;
    wire       meta_state_wr_en, upgrade_needed, snp_hands_data;
    always @* begin
        meta_event_code  = EVENT_NONE;
        if (s1_lsu_tag_hit)
            meta_event_code = s1_store ? EVENT_WRITE_HIT : (s1_amo ? EVENT_UNIQUE_HIT : EVENT_LOAD_HIT);
        else if (s1_refill && !refill_held)
            meta_event_code = EVENT_INSTALL;
        else if (s1_maintenance_valid && !maintenance_held) begin
            meta_event_code  = (s1_maintenance_is_flush == MAINTENANCE_FLUSH) ? EVENT_FLUSH : EVENT_CLEAN;
        end else if (s1_snp && tag_hit)
            meta_event_code = s1_snp_inv ? EVENT_SNP_INV : EVENT_SNP_READ;
    end
    reg  [3:0] hit_event_code;
    always @* begin
        if (s1_snp)
            hit_event_code = s1_snp_inv ? EVENT_SNP_INV : EVENT_SNP_READ;
        else
            hit_event_code = s1_store ? EVENT_WRITE_HIT : (s1_amo ? EVENT_UNIQUE_HIT : EVENT_LOAD_HIT);
    end
    wire [7:0] way_state_next;
    wire [3:0]   way_state_wr_en, way_upgrade_needed, way_hands_data;
    genvar mesi_way_idx;
    generate
        for (mesi_way_idx = 0; mesi_way_idx < 4; mesi_way_idx = mesi_way_idx + 1) begin : g_mesi_way
            l1d_mesi_next u_mesi_way (
                .event_code            (hit_event_code),
                .current_state         (set_way_states[2*mesi_way_idx +: 2]),
                .install_state         (install_state),
                .next_state            (way_state_next[2*mesi_way_idx +: 2]),
                .state_write_enable    (way_state_wr_en[mesi_way_idx]),
                .upgrade_needed        (way_upgrade_needed[mesi_way_idx]),
                .snoop_hands_over_data (way_hands_data[mesi_way_idx])
            );
        end
    endgenerate
    wire [1:0] hit_state_next;
    wire       hit_state_wr_en, hit_upgrade_needed, hit_hands_data;
    reg  [1:0] hit_state_next_pick;
    reg        hit_state_wr_en_pick, hit_upgrade_pick, hit_hands_data_pick;
    integer    hit_pick_idx;
    always @* begin
        hit_state_next_pick  = 2'b00;
        hit_state_wr_en_pick   = 1'b0;
        hit_upgrade_pick  = 1'b0;
        hit_hands_data_pick = 1'b0;
        for (hit_pick_idx = 0; hit_pick_idx < 4; hit_pick_idx = hit_pick_idx + 1) begin
            hit_state_next_pick  = hit_state_next_pick  | ({2{hit_way_onehot[hit_pick_idx]}} & way_state_next[2*hit_pick_idx +: 2]);
            hit_state_wr_en_pick   = hit_state_wr_en_pick   | (hit_way_onehot[hit_pick_idx] & way_state_wr_en[hit_pick_idx]);
            hit_upgrade_pick  = hit_upgrade_pick  | (hit_way_onehot[hit_pick_idx] & way_upgrade_needed[hit_pick_idx]);
            hit_hands_data_pick = hit_hands_data_pick | (hit_way_onehot[hit_pick_idx] & way_hands_data[hit_pick_idx]);
        end
    end
    assign hit_state_next  = hit_state_next_pick;
    assign hit_state_wr_en   = hit_state_wr_en_pick;
    assign hit_upgrade_needed  = hit_upgrade_pick;
    assign hit_hands_data = hit_hands_data_pick;
    wire [1:0] walk_state_next;
    wire       walk_state_wr_en, walk_upgrade_unused, walk_hands_data_unused;
    l1d_mesi_next u_walk_mesi_next (
        .event_code            ((s1_maintenance_is_flush == MAINTENANCE_FLUSH) ? EVENT_FLUSH : EVENT_CLEAN),
        .current_state         (walk_state),
        .install_state         (install_state),
        .next_state            (walk_state_next),
        .state_write_enable    (walk_state_wr_en),
        .upgrade_needed        (walk_upgrade_unused),
        .snoop_hands_over_data (walk_hands_data_unused)
    );
    wire event_is_cpu_hit, event_is_install, event_is_walk, event_is_snp_hit;
    assign event_is_cpu_hit  = s1_lsu_tag_hit;
    assign event_is_install = s1_refill && !refill_held;
    assign event_is_walk = s1_maintenance_valid && !maintenance_held;
    assign event_is_snp_hit  = s1_snp && tag_hit;
    assign meta_state_wr_en   = (s1_lsu_tag_hit_early && hit_state_wr_en && !tag_err_any) || event_is_install || (event_is_walk && walk_state_wr_en) || (event_is_snp_hit && hit_state_wr_en);
    assign upgrade_needed  = s1_lsu_tag_hit_early && hit_upgrade_needed && !tag_err_any;
    assign snp_hands_data = event_is_snp_hit && hit_hands_data;
    assign meta_state_next  = (event_is_cpu_hit || event_is_snp_hit) ? hit_state_next :
                    event_is_install              ? install_state :
                    event_is_walk              ? walk_state_next : hit_state;
    wire s1_hit;
    assign s1_hit = s1_lsu_served_if_hit && !tag_err_any && |(hit_first_onehot & ~way_upgrade_needed);
    assign s1_way = (s1_kind == KIND_REFILL) ? refill_victim_way :
                    (s1_kind == KIND_MAINTENANCE)  ? s1_maintenance_way : hit_way;
    assign state_wr_en  = meta_state_wr_en;
    assign state_wr_way = s1_way;
    assign state_wr_value = meta_state_next;
    assign plru_wr_en  = s1_hit || (s1_refill && !refill_held);
    wire pf_demand_hit;
    assign pf_demand_hit = s1_hit && |(hit_way_onehot & set_pf_bits);
    assign pf_wr_en  = pf_demand_hit || (s1_refill && !refill_held) || (s1_snp && tag_hit && s1_snp_inv) ||
                    (s1_maintenance_valid && !maintenance_held && (s1_maintenance_is_flush == MAINTENANCE_FLUSH));
    assign pf_wr_value = s1_refill && install_is_pf;
    wire       refill_may_evict;
    wire [3:0] install_way_onehot;
    wire [3:0] walk_way_onehot;
    assign refill_may_evict = install_is_swap || vc_has_free_slot;
    genvar write_way_idx;
    generate
        for (write_way_idx = 0; write_way_idx < 4; write_way_idx = write_way_idx + 1) begin : g_write_way
            wire [1:0] write_way_number;
            assign write_way_number    = write_way_idx;
            assign walk_way_onehot[write_way_idx]  = (s1_maintenance_way == write_way_number);
            assign install_way_onehot[write_way_idx]  = s1_refill && refill_victim_onehot[write_way_idx] && (!way_valid[write_way_idx] || refill_may_evict);
            assign state_wr_way_en[write_way_idx] = (((s1_lsu_served_if_hit && !tag_err_any) || s1_snp) && hit_first_onehot[write_way_idx] && way_state_wr_en[write_way_idx]) ||
                                   install_way_onehot[write_way_idx] || (event_is_walk && walk_state_wr_en && walk_way_onehot[write_way_idx]);
            assign state_wr_way_value[2*write_way_idx +: 2] = (s1_kind == KIND_REFILL) ? install_state :
                                           (s1_kind == KIND_MAINTENANCE)  ? walk_state_next : way_state_next[2*write_way_idx +: 2];
            assign plru_wr_way_en[write_way_idx] = (s1_lsu_served_if_hit && !tag_err_any && hit_first_onehot[write_way_idx] && !way_upgrade_needed[write_way_idx]) || install_way_onehot[write_way_idx];
            assign pf_wr_way_en[write_way_idx] = (s1_lsu_served_if_hit && !tag_err_any && hit_first_onehot[write_way_idx] && !way_upgrade_needed[write_way_idx] && set_pf_bits[write_way_idx]) ||
                                   install_way_onehot[write_way_idx] || (s1_snp && s1_snp_inv && hit_first_onehot[write_way_idx]) ||
                                   (event_is_walk && (s1_maintenance_is_flush == MAINTENANCE_FLUSH) && walk_way_onehot[write_way_idx]);
        end
    endgenerate
    wire [511:0]     store_data_extended;
    wire [511:0]     store_line_data;
    assign store_data_extended = {{(512-64){1'b0}}, s1_write_data};
    assign store_line_data  = s1_whole_line ? vector_read_line_data : (store_data_extended << {s1_byte_offset, 3'b000});
    wire [255:0] s1_load_words;
    genvar word_way_idx;
    generate
        for (word_way_idx = 0; word_way_idx < 4; word_way_idx = word_way_idx + 1) begin : g_load_word
            l1d_resp_gen u_load_word (
                .source_block (s1_lines[word_way_idx*512 +: 512]), .byte_offset (s1_byte_offset), .access_size (s1_access_size),
                .load_data    (s1_load_words[word_way_idx*64 +: 64])
            );
        end
    endgenerate
    wire s1_evict;
    assign s1_evict        = (1 != 0) && s1_refill && !refill_held && victim_valid;
    assign reservation_clear_valid = s1_snp || s1_evict;
    assign reservation_clear_line  = s1_snp ? s1_line_addr : victim_line_addr;
    wire [3:0] way_line_is_s2_line;
    wire [3:0] way_line_is_reservation;
    wire            snp_line_is_s2_line;
    wire            snp_line_is_reservation;
    genvar clear_way_idx;
    generate
        for (clear_way_idx = 0; clear_way_idx < 4; clear_way_idx = clear_way_idx + 1) begin : g_clear_match
            assign way_line_is_s2_line[clear_way_idx]  = !s1_snp &&
                   ({s1_tags[clear_way_idx*50 +: 50], s1_set, BANK_FIELD} == s2_line_addr);
            assign way_line_is_reservation[clear_way_idx] = !s1_snp &&
                   ({s1_tags[clear_way_idx*50 +: 50], s1_set, BANK_FIELD} == reservation_line_addr);
        end
    endgenerate
    assign snp_line_is_s2_line  = s1_snp && (s1_line_addr == s2_line_addr);
    assign snp_line_is_reservation = s1_snp && (s1_line_addr == reservation_line_addr);
    assign clear_line_is_s2_line  = snp_line_is_s2_line  || |(refill_victim_onehot & way_line_is_s2_line);
    assign clear_line_is_reservation = snp_line_is_reservation || |(refill_victim_onehot & way_line_is_reservation);
    wire [3:0]         s1_way_onehot;
    wire [3:0]         s2_way_decoded;
    wire [7:0] s1_mshr_id_onehot;
    wire [7:0] s2_mshr_id_decoded;
    assign s1_way_onehot = (s1_kind == KIND_REFILL) ? refill_victim_onehot :
                           (s1_kind == KIND_MAINTENANCE)  ? walk_way_onehot : hit_way_onehot;
    genvar decode_way_idx;
    generate
        for (decode_way_idx = 0; decode_way_idx < 4; decode_way_idx = decode_way_idx + 1) begin : g_way_decode
            wire [1:0] decode_way_number;
            assign decode_way_number                     = decode_way_idx;
            assign s2_way_decoded[decode_way_idx] = (s2_way == decode_way_number);
        end
    endgenerate
    genvar decode_entry_idx;
    generate
        for (decode_entry_idx = 0; decode_entry_idx < 8; decode_entry_idx = decode_entry_idx + 1) begin : g_mshr_id_decode
            wire [2:0] entry_number;
            assign entry_number                     = decode_entry_idx;
            assign s1_mshr_id_onehot[decode_entry_idx]  = (s1_mshr_id == entry_number);
            assign s2_mshr_id_decoded[decode_entry_idx] = (s2_mshr_id == entry_number);
        end
    endgenerate
    wire                     s1_store_live;
    wire [31:0] keep_way_sel_next;
    assign s1_store_live = s1_lsu && !s1_pf && !s1_kill;
    genvar keep_granule_idx;
    generate
        for (keep_granule_idx = 0; keep_granule_idx < 8; keep_granule_idx = keep_granule_idx + 1) begin : g_keep_way_sel
            assign keep_way_sel_next[keep_granule_idx*4 +: 4] =
                   s1_way_onehot & {4{~&s1_store_byte_en[keep_granule_idx*8 +: 8]}};
        end
    endgenerate
    always @(posedge clk) begin : onehot_copy_proc
        if (rst) begin
            s2_way_onehot_copy <= {12{s2_way_decoded}};
            s2_mshr_id_onehot_copy <= {8{s2_mshr_id_decoded}};
            s2_kind_onehot_copy[KIND_LSU]    <= 1'b0;
            s2_kind_onehot_copy[KIND_REFILL] <= 1'b0;
            s2_kind_onehot_copy[KIND_MAINTENANCE]  <= 1'b0;
            s2_kind_onehot_copy[KIND_SNOOP]  <= 1'b0;
            s2_live_copy                  <= {10{1'b0}};
            s2_new_byte_sel               <= {64{1'b0}};
            s2_keep_byte_sel              <= {64{1'b0}};
            s2_keep_way_sel               <= {(8*4){1'b0}};
        end else begin
            s2_way_onehot_copy <= {12{s1_way_onehot}};
            s2_mshr_id_onehot_copy <= {8{s1_mshr_id_onehot}};
            s2_kind_onehot_copy[KIND_LSU]    <= s1_lsu;
            s2_kind_onehot_copy[KIND_REFILL] <= s1_refill;
            s2_kind_onehot_copy[KIND_MAINTENANCE]  <= s1_maintenance_valid;
            s2_kind_onehot_copy[KIND_SNOOP]  <= s1_snp;
            s2_live_copy                  <= {10{s1_lsu && !s1_pf && !s1_kill}};
            s2_new_byte_sel               <= {64{s1_store_live}} &  s1_store_byte_en;
            s2_keep_byte_sel              <= {64{s1_store_live}} & ~s1_store_byte_en;
            s2_keep_way_sel               <= keep_way_sel_next;
        end
    end
    always @(posedge clk) begin : s1_to_s2_proc
        if (rst) begin
            s2_valid <= 1'b0;
        end else begin
            s2_valid       <= s1_valid;
            s2_kind        <= s1_kind;
            s2_seat        <= s1_seat;
            s2_req         <= s1_req;
            s2_mshr_id         <= s1_mshr_id;
            s2_line_addr        <= s1_line_addr;
            s2_snp_inv        <= s1_snp_inv;
            s2_snp_id         <= s1_snp_id;
            s2_hit         <= s1_hit;
            s2_sc_fail      <= s1_sc_fail;
            s2_snp_hit     <= s1_snp && tag_hit;
            s2_snp_hands_data        <= snp_hands_data;
            s2_way         <= s1_way;
            s2_token_held        <= refill_held || maintenance_held;
            s2_refill_is_swap        <= install_is_swap;
            s2_kill        <= s1_kill;
            s2_load_words       <= s1_load_words;
            s2_lines       <= s1_lines;
            s2_store_byte_en       <= s1_store_byte_en;
            s2_store_line_data      <= store_line_data;
            s2_victim_wb_pend      <= s1_maintenance_valid;
            s2_tag_hit     <= s1_lsu && s1_cacheable && tag_hit;
            s2_pf_hit      <= pf_demand_hit;
            s2_data_syndrome   <= data_syndrome;
            s2_data_granule_correctable    <= data_granule_correctable;
            s2_data_way_correctable     <= data_way_correctable;
            s2_data_way_uncorrectable     <= data_way_uncorrectable;
            s2_stored_check <= s1_stored_check;
            s2_tag_syndrome    <= tag_syndrome;
            s2_tag_correctable_raw     <= tag_correctable_raw;
            s2_tag_correctable      <= tag_correctable;
            s2_tag_uncorrectable      <= tag_uncorrectable;
            s2_tag_blocked <= s1_lsu && !s1_kill && !s1_pf && tag_err_any;
            s2_tags        <= s1_tags;
            if (s1_maintenance_valid) begin
                s2_victim_valid  <= walk_dirty;
                s2_victim_dirty  <= 1'b1;
                s2_victim_shared <= 1'b0;
                s2_victim_line_addr   <= walk_line_addr;
                s2_victim_vc_slot    <= vc_free_slot;
            end else begin
                s2_victim_valid  <= victim_valid;
                s2_victim_dirty  <= victim_dirty;
                s2_victim_shared <= (victim_state == STATE_SHARED);
                s2_victim_line_addr   <= victim_line_addr;
                s2_victim_vc_slot    <= refill_vc_slot;
            end
        end
    end
endmodule
`default_nettype wire
`endif
