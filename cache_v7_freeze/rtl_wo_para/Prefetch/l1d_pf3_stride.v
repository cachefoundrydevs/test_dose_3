`ifndef L1D_PF3_STRIDE_V
`define L1D_PF3_STRIDE_V
`default_nettype none
module l1d_pf3_stride (
    input  wire                      clk,
    input  wire                      rst,
    input  wire                      pf_enable,
    input  wire                      clear,
    input  wire [3:0]             train_valid,
    input  wire [3:0]             train_no_train,
    input  wire [3:0]             train_is_store,
    input  wire [255:0]        train_pc,
    input  wire [255:0]      train_addr,
    input  wire [55:0] train_triple_offset,
    output wire                      candidate_valid,
    output wire [4:0]               candidate_valid_copies,
    output wire [57:0] candidate_line_addr,
    output reg  [3:0]             candidate_bank_onehot,
    output wire                      candidate_unique
);
    reg  [3:0]        lane_pick_onehot;
    reg                  lower_lane_seen;
    reg  [47:0]  lane_pc_tag;
    reg  [39:0]   lane_page_hash;
    wire [55:0]  lane_triple_offset;
    reg                  pick_any;
    reg  [3:0]     pick_set_idx;
    reg                  pick_is_store;
    reg  [9:0]      pick_page_hash;
    reg  [43:0]     pick_page_number;
    reg  [15:0]        pick_set_onehot;
    wire                 pick_take;
    reg  [195:0]   lane_event_word;
    wire [391:0] pick_event_word_copies;
    wire [191:0] s1_pc_tag_copies;
    wire [159:0] s1_page_hash_copies;
    reg  [3:0]        lane_event_page_match;
    reg  [3:0]        lane_prev_page_match;
    reg                  s2_event_vld_q;
    reg  [9:0]      s2_event_page_hash_q;
    reg                  s2_event_is_store_q;
    reg  [43:0]     s2_event_page_number_q;
    reg  [11:0]     s2_event_pc_tag_q;
    wire [15:0] copy_set_onehot;
    wire [783:0] copy_event_word;
    wire [783:0] copy_prev_event_word;
    wire [63:0]  copy_event_lane_onehot;
    wire [783:0] copy_event_word_next;
    wire [63:0]  copy_lane_onehot_next;
    wire [63:0]  copy_lane_prev_prev_next;
    wire [63:0]  copy_lane_prev_prev_key_match;
    wire [63:0]  copy_lane_event_page_match;
    wire [63:0]  copy_lane_prev_page_match;
    reg  [3:0]            lane_prev_prev_key_match;
    wire [15:0]            copy_fresh_key_match;
    wire [15:0]            copy_fresh_correct;
    wire [207:0] copy_fresh_stride;
    wire [207:0] copy_fresh_expected;
    wire [239:0] copy_fresh_triple_stride;
    wire [239:0] copy_fresh_target;
    wire [15:0]            copy_fresh_stride_nonzero;
    reg                  s3_event_vld_q;
    reg                  s3_event_is_store_q;
    reg  [9:0]      s3_event_page_hash_q;
    reg  [43:0]     s3_event_page_number_q;
    reg  [11:0]     s3_event_pc_tag_q;
    reg  [15:0]        set_fire_if_prev_idle_q;
    reg  [15:0]        set_fire_if_prev_sent_q;
    wire [14:0]      candidate_valid_all_copies;
    wire [5:0]     candidate_target_line;
    wire [95:0]  set_target_line_flat;
    wire [63:0]     set_target_bank_onehot_flat;
    reg  [23:0]  group_target_line_q;
    wire [5:0]     out_target_line;
    reg  [15:0]     group_target_bank_onehot_q;
    wire [3:0]        target_bank_onehot;
    wire [47:0]      copy_prev_target_line;
    wire [63:0]       entry_hit;
    wire [191:0]     entry_class;
    wire [63:0]       entry_fire_if_prev_idle;
    wire [63:0]       entry_fire_if_prev_sent;
    wire [383:0] entry_target_line;
    wire [63:0]       entry_allocate;
    reg  [3:0]       filter_vld_q;
    reg  [39:0]  filter_page_hash_q;
    wire [23:0]             filter_target_line_next;
    wire [191:0]        copy_filter_target_line;
    reg                         prev_sent_q;
    always @* begin : lane_fold_proc
        integer lane_idx;
        integer bit_idx;
        lane_pc_tag = {48{1'b0}};
        lane_page_hash  = {40{1'b0}};
        for (lane_idx = 0; lane_idx < 4; lane_idx = lane_idx + 1) begin
            for (bit_idx = 0; bit_idx < 59; bit_idx = bit_idx + 1) begin
                lane_pc_tag[lane_idx*12 + (bit_idx % 12)] =
                    lane_pc_tag[lane_idx*12 + (bit_idx % 12)]
                    ^ train_pc[lane_idx*64 + 5 + bit_idx];
            end
            for (bit_idx = 0; bit_idx < 44; bit_idx = bit_idx + 1) begin
                lane_page_hash[lane_idx*10 + (bit_idx % 10)] =
                    lane_page_hash[lane_idx*10 + (bit_idx % 10)]
                    ^ train_addr[lane_idx*64 + 12 + bit_idx];
            end
        end
    end
    assign lane_triple_offset = train_triple_offset;
    always @* begin : lane_pick_proc
        integer lane_idx;
        integer set_idx;
        lower_lane_seen = 1'b0;
        for (lane_idx = 0; lane_idx < 4; lane_idx = lane_idx + 1) begin
            lane_pick_onehot[lane_idx] = train_valid[lane_idx]
                                  & ~train_no_train[lane_idx] & ~lower_lane_seen;
            lower_lane_seen = lower_lane_seen
                        | (train_valid[lane_idx] & ~train_no_train[lane_idx]);
        end
        pick_any = 1'b0;
        pick_set_idx = {4{1'b0}};
        pick_is_store  = 1'b0;
        pick_page_hash  = {10{1'b0}};
        pick_page_number = {44{1'b0}};
        for (lane_idx = 0; lane_idx < 4; lane_idx = lane_idx + 1) begin
            pick_any = pick_any | lane_pick_onehot[lane_idx];
            pick_set_idx = pick_set_idx | ({4{lane_pick_onehot[lane_idx]}}
                       & train_pc[lane_idx*64 + 1 +: 4]);
            pick_is_store  = pick_is_store | (lane_pick_onehot[lane_idx] & train_is_store[lane_idx]);
            pick_page_hash  = pick_page_hash | ({10{lane_pick_onehot[lane_idx]}}
                       & lane_page_hash[lane_idx*10 +: 10]);
            pick_page_number = pick_page_number | ({44{lane_pick_onehot[lane_idx]}}
                       & train_addr[lane_idx*64 + 12 +: 44]);
        end
        for (lane_idx = 0; lane_idx < 4; lane_idx = lane_idx + 1) begin
            lane_event_word[lane_idx*49 +: 49] = {49{lane_pick_onehot[lane_idx]}} & {
                lane_pc_tag[lane_idx*12 +: 12],
                train_is_store[lane_idx],
                train_addr[lane_idx*64 +: 12],
                lane_triple_offset[lane_idx*14 +: 14],
                lane_page_hash[lane_idx*10 +: 10]};
        end
        for (set_idx = 0; set_idx < 16; set_idx = set_idx + 1) begin
            pick_set_onehot[set_idx] = pick_take & (pick_set_idx == set_idx[3:0]);
        end
    end
    assign pick_take  = pick_any & pf_enable & ~clear;
    always @* begin : prev_prev_key_proc
        integer lane_idx;
        for (lane_idx = 0; lane_idx < 4; lane_idx = lane_idx + 1) begin
            lane_prev_prev_key_match[lane_idx] =
                (lane_pc_tag[lane_idx*12 +: 12] == s3_event_pc_tag_q)
                & (train_is_store[lane_idx] == s3_event_is_store_q);
        end
    end
    always @* begin : page_hash_compare_proc
        integer lane_idx;
        for (lane_idx = 0; lane_idx < 4; lane_idx = lane_idx + 1) begin
            lane_event_page_match[lane_idx] = (lane_page_hash[lane_idx*10 +: 10] == s2_event_page_hash_q);
            lane_prev_page_match[lane_idx]  = (lane_page_hash[lane_idx*10 +: 10] == s3_event_page_hash_q);
        end
    end
    genvar fold_copy_idx;
    genvar fold_lane_idx;
    generate
        for (fold_copy_idx = 0; fold_copy_idx < 4; fold_copy_idx = fold_copy_idx + 1) begin : g_fold_copy
            for (fold_lane_idx = 0; fold_lane_idx < 4; fold_lane_idx = fold_lane_idx + 1) begin : g_fold_lane
                l1d_pf3_fold #(.IN_WIDTH(59), .OUT_WIDTH(12)) u_pc_tag_fold (
                    .in_bits  (train_pc[fold_lane_idx*64 + 5 +: 59]),
                    .folded_bits (s1_pc_tag_copies[(fold_copy_idx*4 + fold_lane_idx)*12 +: 12])
                );
                l1d_pf3_fold #(.IN_WIDTH(44), .OUT_WIDTH(10)) u_page_hash_fold (
                    .in_bits  (train_addr[fold_lane_idx*64 + 12 +: 44]),
                    .folded_bits (s1_page_hash_copies[(fold_copy_idx*4 + fold_lane_idx)*10 +: 10])
                );
            end
        end
    endgenerate
    genvar pick_copy_idx;
    generate
        for (pick_copy_idx = 0; pick_copy_idx < 8; pick_copy_idx = pick_copy_idx + 1) begin : g_pick_copy
            l1d_pf3_or_rows #(.ROW_WIDTH (49), .ROWS (4)) u_pick_or_rows (
                .rows   (lane_event_word),
                .rows_or (pick_event_word_copies[pick_copy_idx*49 +: 49])
            );
        end
    endgenerate
    always @(posedge clk) begin : s1_reg_proc
        if (rst) begin
            s2_event_vld_q <= 1'b0;
        end
        else begin
            s2_event_vld_q <= pick_take;
        end
        s2_event_page_hash_q  <= pick_page_hash;
        s2_event_is_store_q  <= pick_is_store;
        s2_event_page_number_q <= pick_page_number;
        s2_event_pc_tag_q <= pick_event_word_copies[48 -: 12];
    end
    genvar event_copy_idx;
    generate
        for (event_copy_idx = 0; event_copy_idx < 16; event_copy_idx = event_copy_idx + 1) begin : g_event_copy
            wire copy_set_picked;
            assign copy_set_picked = |pick_set_onehot[event_copy_idx*1 +: 1];
            assign copy_event_word_next[event_copy_idx*49 +: 49] =
                   pick_event_word_copies[(event_copy_idx/2)*49 +: 49] & {49{copy_set_picked}};
            assign copy_lane_onehot_next[event_copy_idx*4 +: 4]    = lane_pick_onehot         & {4{copy_set_picked}};
            assign copy_lane_prev_prev_next[event_copy_idx*4 +: 4] = lane_prev_prev_key_match & {4{copy_set_picked}};
            l1d_pf3_rep #(.WIDTH(1), .HAS_RESET(1), .HAS_LOAD_EN(0)) u_set_onehot_reg (
                .clk (clk),
                .rst (rst),
                .load_en  (1'b1),
                .stage_value   (pick_set_onehot[event_copy_idx*1 +: 1]),
                .copy_q   (copy_set_onehot[event_copy_idx*1 +: 1])
            );
            l1d_pf3_rep #(.WIDTH(49), .HAS_RESET(0), .HAS_LOAD_EN(0)) u_event_reg (
                .clk (clk),
                .rst (1'b0),
                .load_en  (1'b1),
                .stage_value   (copy_event_word_next[event_copy_idx*49 +: 49]),
                .copy_q   (copy_event_word[event_copy_idx*49 +: 49])
            );
            l1d_pf3_rep #(.WIDTH(16), .HAS_RESET(0), .HAS_LOAD_EN(0)) u_lane_compare_reg (
                .clk (clk),
                .rst (1'b0),
                .load_en  (1'b1),
                .stage_value   ({lane_pick_onehot, lane_prev_prev_key_match, lane_event_page_match, lane_prev_page_match}
                                & {16{copy_set_picked}}),
                .copy_q   ({copy_event_lane_onehot[event_copy_idx*4 +: 4], copy_lane_prev_prev_key_match[event_copy_idx*4 +: 4],
                       copy_lane_event_page_match[event_copy_idx*4 +: 4], copy_lane_prev_page_match[event_copy_idx*4 +: 4]})
            );
            l1d_pf3_rep #(.WIDTH(49), .HAS_RESET(0), .HAS_LOAD_EN(0)) u_prev_event_reg (
                .clk (clk),
                .rst (1'b0),
                .load_en  (1'b1),
                .stage_value   (copy_event_word[event_copy_idx*49 +: 49]),
                .copy_q   (copy_prev_event_word[event_copy_idx*49 +: 49])
            );
            l1d_pf3_stride_anew u_stride_anew (
                .event_pc_tag    (copy_event_word[event_copy_idx*49 + 48 -: 12]),
                .event_is_store     (copy_event_word[event_copy_idx*49 + 36]),
                .event_offset     (copy_event_word[event_copy_idx*49 + 24 +: 12]),
                .event_triple_offset    (copy_event_word[event_copy_idx*49 + 10 +: 14]),
                .event_page_hash     (copy_event_word[event_copy_idx*49 +: 10]),
                .prev_pc_tag     (copy_prev_event_word[event_copy_idx*49 + 48 -: 12]),
                .prev_is_store      (copy_prev_event_word[event_copy_idx*49 + 36]),
                .prev_offset      (copy_prev_event_word[event_copy_idx*49 + 24 +: 12]),
                .prev_triple_offset     (copy_prev_event_word[event_copy_idx*49 + 10 +: 14]),
                .prev_page_hash      (copy_prev_event_word[event_copy_idx*49 +: 10]),
                .fresh_key_match     (copy_fresh_key_match[event_copy_idx]),
                .fresh_correct (copy_fresh_correct[event_copy_idx]),
                .fresh_stride  (copy_fresh_stride[event_copy_idx*13 +: 13]),
                .fresh_expected     (copy_fresh_expected[event_copy_idx*13 +: 13]),
                .fresh_triple_stride      (copy_fresh_triple_stride[event_copy_idx*15 +: 15]),
                .fresh_target     (copy_fresh_target[event_copy_idx*15 +: 15]),
                .fresh_stride_nonzero      (copy_fresh_stride_nonzero[event_copy_idx])
            );
        end
    endgenerate
    genvar filter_copy_idx;
    generate
        for (filter_copy_idx = 0; filter_copy_idx < 8; filter_copy_idx = filter_copy_idx + 1) begin : g_filter_copy
            l1d_pf3_or_rows #(.ROW_WIDTH(6), .ROWS(4)) u_prev_target_line_or (
                .rows   (group_target_line_q),
                .rows_or (copy_prev_target_line[filter_copy_idx*6 +: 6])
            );
            l1d_pf3_rep #(.WIDTH(24), .HAS_RESET(0), .HAS_LOAD_EN(1)) u_filter_target_line_reg (
                .clk (clk),
                .rst (1'b0),
                .load_en  (candidate_valid_all_copies[7 + filter_copy_idx]),
                .stage_value   (filter_target_line_next),
                .copy_q   (copy_filter_target_line[filter_copy_idx*24 +: 24])
            );
        end
    endgenerate
    genvar table_set_idx;
    generate
        for (table_set_idx = 0; table_set_idx < 16; table_set_idx = table_set_idx + 1) begin : g_set
            wire                 event_set_on;
            wire [11:0]     event_pc_tag;
            wire                 event_is_store;
            wire [11:0]    event_offset;
            wire [13:0]     event_triple_offset;
            wire [9:0]      event_page_hash;
            wire [11:0]    s1_event_offset;
            wire [13:0]     s1_event_triple_offset;
            wire [11:0]     prev_pc_tag;
            wire                 prev_is_store;
            wire [11:0]    prev_offset;
            wire [13:0]     prev_triple_offset;
            wire [9:0]      prev_page_hash;
            wire [3:0] filter_page_match;
            wire                 prev_page_match;
            wire                 set_miss;
            reg  [11:0]      way_class;
            reg  [3:0]        victim_way_onehot;
            reg                  way_beaten;
            genvar table_way_idx;
            genvar filter_slot_idx;
            assign event_set_on = copy_set_onehot[(table_set_idx / 1)*1 + (table_set_idx % 1)];
            assign {event_pc_tag, event_is_store, event_offset, event_triple_offset, event_page_hash} =
                   copy_event_word[(table_set_idx / 1)*49 +: 49];
            assign s1_event_offset        = copy_event_word_next[(table_set_idx / 1)*49 + 24 +: 12];
            assign s1_event_triple_offset = copy_event_word_next[(table_set_idx / 1)*49 + 10 +: 14];
            assign {prev_pc_tag, prev_is_store, prev_offset, prev_triple_offset, prev_page_hash} =
                   copy_prev_event_word[(table_set_idx / 1)*49 +: 49];
            for (filter_slot_idx = 0; filter_slot_idx < 4; filter_slot_idx = filter_slot_idx + 1) begin : g_filter_page_match
                assign filter_page_match[filter_slot_idx] = filter_vld_q[filter_slot_idx]
                                         & (filter_page_hash_q[filter_slot_idx*10 +: 10] == event_page_hash);
            end
            assign prev_page_match = s3_event_vld_q & (s3_event_page_hash_q == event_page_hash);
            for (table_way_idx = 0; table_way_idx < 4; table_way_idx = table_way_idx + 1) begin : g_way
                assign entry_allocate[(table_set_idx * 4 + table_way_idx)] = event_set_on & set_miss & victim_way_onehot[table_way_idx];
                l1d_pf3_stride_entry u_entry (
                    .clk        (clk),
                    .rst        (rst),
                    .clear      (clear),
                    .event_set_on  (event_set_on),
                    .s1_lane_pc_tag     (s1_pc_tag_copies[(table_set_idx/4)*48 +: 48]),
                    .s1_lane_is_store      (train_is_store),
                    .s1_event_lane_onehot  (copy_lane_onehot_next[(table_set_idx / 1)*4 +: 4]),
                    .s1_lane_prev_prev_key_match (copy_lane_prev_prev_next[(table_set_idx / 1)*4 +: 4]),
                    .s1_event_offset       (s1_event_offset),
                    .s1_event_triple_offset (s1_event_triple_offset),
                    .event_lane_onehot    (copy_event_lane_onehot[(table_set_idx / 1)*4 +: 4]),
                    .lane_prev_prev_key_match  (copy_lane_prev_prev_key_match[(table_set_idx / 1)*4 +: 4]),
                    .s1_lane_page_hash      (s1_page_hash_copies[(table_set_idx/4)*40 +: 40]),
                    .lane_event_page_match   (copy_lane_event_page_match[(table_set_idx / 1)*4 +: 4]),
                    .lane_prev_page_match    (copy_lane_prev_page_match[(table_set_idx / 1)*4 +: 4]),
                    .event_pc_tag     (event_pc_tag),
                    .event_is_store      (event_is_store),
                    .event_offset      (event_offset),
                    .event_triple_offset     (event_triple_offset),
                    .event_page_hash      (event_page_hash),
                    .filter_page_match    (filter_page_match),
                    .filter_target_line   (copy_filter_target_line[(table_set_idx/2)*24 +: 24]),
                    .prev_page_match    (prev_page_match),
                    .prev_target_line   (copy_prev_target_line[(table_set_idx/2)*6 +: 6]),
                    .prev_pc_tag      (prev_pc_tag),
                    .prev_is_store       (prev_is_store),
                    .prev_offset       (prev_offset),
                    .prev_triple_offset      (prev_triple_offset),
                    .prev_page_hash       (prev_page_hash),
                    .fresh_key_match      (copy_fresh_key_match[(table_set_idx / 1)]),
                    .fresh_correct  (copy_fresh_correct[(table_set_idx / 1)]),
                    .fresh_stride   (copy_fresh_stride[(table_set_idx / 1)*13 +: 13]),
                    .fresh_expected      (copy_fresh_expected[(table_set_idx / 1)*13 +: 13]),
                    .fresh_triple_stride       (copy_fresh_triple_stride[(table_set_idx / 1)*15 +: 15]),
                    .fresh_target      (copy_fresh_target[(table_set_idx / 1)*15 +: 15]),
                    .fresh_stride_nonzero       (copy_fresh_stride_nonzero[(table_set_idx / 1)]),
                    .allocate_en   (entry_allocate[(table_set_idx * 4 + table_way_idx)]),
                    .hit        (entry_hit[(table_set_idx * 4 + table_way_idx)]),
                    .replace_class (entry_class[(table_set_idx * 4 + table_way_idx)*3 +: 3]),
                    .fire_if_prev_idle   (entry_fire_if_prev_idle[(table_set_idx * 4 + table_way_idx)]),
                    .fire_if_prev_sent   (entry_fire_if_prev_sent[(table_set_idx * 4 + table_way_idx)]),
                    .target_line    (entry_target_line[(table_set_idx * 4 + table_way_idx)*6 +: 6])
                );
            end
            assign set_miss = ~(|entry_hit[table_set_idx*4 +: 4]);
            always @* begin : victim_proc
                integer way_idx;
                integer other_way_idx;
                way_class = entry_class[table_set_idx*12 +: 12];
                for (way_idx = 0; way_idx < 4; way_idx = way_idx + 1) begin
                    way_beaten = 1'b0;
                    for (other_way_idx = 0; other_way_idx < 4; other_way_idx = other_way_idx + 1) begin
                        if (other_way_idx != way_idx) begin
                            if ((way_class[other_way_idx*3 +: 3] < way_class[way_idx*3 +: 3])
                                || ((way_class[other_way_idx*3 +: 3] == way_class[way_idx*3 +: 3])
                                    && (other_way_idx < way_idx))) begin
                                way_beaten = 1'b1;
                            end
                        end
                    end
                    victim_way_onehot[way_idx] = ~way_beaten;
                end
            end
            always @(posedge clk) begin : set_fire_proc
                if (rst || clear) begin
                    set_fire_if_prev_idle_q[table_set_idx] <= 1'b0;
                    set_fire_if_prev_sent_q[table_set_idx] <= 1'b0;
                end
                else begin
                    set_fire_if_prev_idle_q[table_set_idx] <= |entry_fire_if_prev_idle[table_set_idx*4 +: 4];
                    set_fire_if_prev_sent_q[table_set_idx] <= |entry_fire_if_prev_sent[table_set_idx*4 +: 4];
                end
            end
            reg [5:0] set_target_line_next;
            always @* begin : set_target_line_proc
                integer way_idx;
                set_target_line_next = {6{1'b0}};
                for (way_idx = 0; way_idx < 4; way_idx = way_idx + 1) begin
                    set_target_line_next = set_target_line_next
                        | ({6{entry_hit[table_set_idx*4 + way_idx]}}
                           & entry_target_line[(table_set_idx*4 + way_idx)*6 +: 6]);
                end
            end
            reg [3:0] set_target_bank_onehot_next;
            always @* begin : set_target_bank_proc
                integer way_idx;
                integer bank_idx;
                set_target_bank_onehot_next = {4{1'b0}};
                for (way_idx = 0; way_idx < 4; way_idx = way_idx + 1) begin
                    for (bank_idx = 0; bank_idx < 4; bank_idx = bank_idx + 1) begin
                        set_target_bank_onehot_next[bank_idx] = set_target_bank_onehot_next[bank_idx]
                            | (entry_hit[table_set_idx*4 + way_idx]
                               & (entry_target_line[(table_set_idx*4 + way_idx)*6 +: 2]
                                  == bank_idx[1:0]));
                    end
                end
            end
            assign set_target_line_flat[table_set_idx*6 +: 6] = set_target_line_next;
            assign set_target_bank_onehot_flat[table_set_idx*4 +: 4]     = set_target_bank_onehot_next;
        end
    endgenerate
    reg  [23:0] group_target_line_next;
    reg  [15:0]    group_target_bank_onehot_next;
    always @* begin : group_next_proc
        integer group_idx;
        integer group_set_idx;
        group_target_line_next  = {24{1'b0}};
        group_target_bank_onehot_next = {16{1'b0}};
        for (group_idx = 0; group_idx < 4; group_idx = group_idx + 1) begin
            for (group_set_idx = 0; group_set_idx < 4; group_set_idx = group_set_idx + 1) begin
                group_target_line_next[group_idx*6 +: 6] =
                    group_target_line_next[group_idx*6 +: 6]
                    | set_target_line_flat[(group_idx*4 + group_set_idx)*6 +: 6];
                group_target_bank_onehot_next[group_idx*4 +: 4] =
                    group_target_bank_onehot_next[group_idx*4 +: 4]
                    | set_target_bank_onehot_flat[(group_idx*4 + group_set_idx)*4 +: 4];
            end
        end
    end
    always @(posedge clk) begin : group_target_reg_proc
        group_target_line_q     <= group_target_line_next;
        group_target_bank_onehot_q <= group_target_bank_onehot_next;
    end
    l1d_pf3_or_rows #(.ROW_WIDTH(6), .ROWS(4)) u_candidate_line_or (
        .rows   (group_target_line_q),
        .rows_or (candidate_target_line)
    );
    l1d_pf3_or_rows #(.ROW_WIDTH(6), .ROWS(4)) u_out_target_line_or (
        .rows   (group_target_line_q),
        .rows_or (out_target_line)
    );
    l1d_pf3_or_rows #(.ROW_WIDTH(4), .ROWS(4)) u_target_bank_or (
        .rows   (group_target_bank_onehot_q),
        .rows_or (target_bank_onehot)
    );
    always @(posedge clk) begin : s2_reg_proc
        if (rst) begin
            s3_event_vld_q <= 1'b0;
        end
        else begin
            s3_event_vld_q <= s2_event_vld_q & ~clear;
        end
        s3_event_is_store_q      <= s2_event_is_store_q;
        s3_event_page_hash_q      <= s2_event_page_hash_q;
        s3_event_page_number_q     <= s2_event_page_number_q;
        s3_event_pc_tag_q          <= s2_event_pc_tag_q;
    end
    genvar valid_copy_idx;
    generate
        for (valid_copy_idx = 0; valid_copy_idx < 15; valid_copy_idx = valid_copy_idx + 1) begin : g_candidate_valid_copy
            wire any_fire_if_prev_sent;
            wire any_fire_if_prev_idle;
            l1d_pf3_or_rows #(.ROW_WIDTH (1), .ROWS (16)) u_fire_if_prev_sent_or (
                .rows (set_fire_if_prev_sent_q), .rows_or (any_fire_if_prev_sent)
            );
            l1d_pf3_or_rows #(.ROW_WIDTH (1), .ROWS (16)) u_fire_if_prev_idle_or (
                .rows (set_fire_if_prev_idle_q), .rows_or (any_fire_if_prev_idle)
            );
            assign candidate_valid_all_copies[valid_copy_idx] = (prev_sent_q ? any_fire_if_prev_sent : any_fire_if_prev_idle)
                                       & pf_enable & ~clear;
        end
    endgenerate
    assign candidate_valid    = candidate_valid_all_copies[0];
    assign candidate_valid_copies = candidate_valid_all_copies[5:1];
    assign candidate_line_addr   = {{8{1'b0}}, s3_event_page_number_q, out_target_line};
    assign candidate_unique = s3_event_is_store_q;
    always @* begin : bank_proc
        integer bank_idx;
        for (bank_idx = 0; bank_idx < 4; bank_idx = bank_idx + 1) begin
            candidate_bank_onehot[bank_idx] = target_bank_onehot[bank_idx];
        end
    end
    assign filter_target_line_next = {copy_filter_target_line[17:0], candidate_target_line};
    always @(posedge clk) begin : filter_proc
        if (rst || clear) begin
            filter_vld_q   <= {4{1'b0}};
            prev_sent_q <= 1'b0;
        end
        else begin
            prev_sent_q <= candidate_valid_all_copies[6];
            if (candidate_valid_all_copies[6]) begin
                filter_vld_q <= {filter_vld_q[2:0], 1'b1};
            end
        end
        if (candidate_valid_all_copies[6]) begin
            filter_page_hash_q <= {filter_page_hash_q[29:0], s3_event_page_hash_q};
        end
    end
endmodule
`default_nettype wire
`endif
