`ifndef L1D_BANK_S2_V
`define L1D_BANK_S2_V
`default_nettype none
`include "l1d_defines.vh"
module l1d_bank_s2 #(
    `L1D_PARAMS,
    parameter BANK_ID = 0
) (
    clk, rst,
    s2_valid, s2_kind, s2_seat, s2_req, s2_addr_adder_n, s2_addr_lane_n, s2_mshr_id, s2_line_addr, s2_snp_inv,
    s2_hit, s2_sc_fail, s2_snp_hit, s2_snp_hands_data, s2_way, s2_way_onehot_copy, s2_token_held, s2_refill_is_swap, s2_kill,
    s2_kind_onehot_copy, s2_live_copy, s2_new_byte_sel, s2_keep_byte_sel, s2_keep_way_sel, s2_scrub_way_sel, s2_keep_check_byte_sel,
    s2_load_words, s2_lines, s2_tags, s2_store_byte_en, s2_store_line_data,
    s2_victim_wb_pend, s2_victim_valid, s2_victim_dirty, s2_victim_shared, s2_victim_line_addr, s2_victim_vc_slot,
    s2_tag_hit, s2_pf_hit, s2_tag_blocked,
    s2_data_syndrome, s2_data_granule_correctable, s2_data_way_correctable, s2_data_way_uncorrectable, s2_stored_check,
    s2_tag_syndrome, s2_tag_correctable, s2_tag_uncorrectable,
    s2_seat_trained, s2_seat_pc,
    s2_install_line_data,
    mshr_hit, mshr_hit_entry_id, mshr_hit_has_data, mshr_can_allocate, mshr_allocate_entry_id, prefetch_can_allocate,
    vc_hit, vc_hit_slot, vc_hit_slot_state, vc_hit_line_data, vc_hit_dirty,
    nc_can_allocate,
    s2_refill_install, s2_maintenance_valid, s2_line_wr, s2_tag_scrub_wr, s2_write_way, s2_write_way_onehot,
    s2_store_or_refill_line, s2_store_or_refill_check, s2_scrub_line, s2_scrub_check, s2_scrub_granule_mask, s2_write_tag, s2_write_tag_check,
    s2_needs_unique, s2_is_amo, s2_allocate_is_write, s2_allocate_no_response, s2_allocate_is_pf,
    s2_line_answer, vector_release_valid, vector_release_slot,
    s2_used_way_line,
    s2_action_valid, s2_action_code, s2_action_wait_id,
    s2_rsp_valid, s2_rsp_packet,
    mshr_allocate, mshr_allocate_swap, vc_swap_start, nc_allocate,
    s2_lr_completed, s2_sc_completed, s2_write_completed, s2_amo_read_completed, s2_amo_write_completed, reservation_event_pulse,
    snoop_response_valid, snoop_response_packet,
    snp_action_valid, snp_action_code, snp_action_wait_id,
    vc_snp_hit, vc_insert, vc_release,
    s3_amo_valid, s3_line_addr, s3_way, s3_old_line, s3_amo_byte_en, s3_amo_lane_sel, s3_amo_new_word,
    s2_train_sent, train_valid, train_port, train_pc, train_addr, train_triple_offset, train_is_store, train_miss, train_pf_hit, train_no_train,
    evict_valid, evict_line_addr,
    pf_feedback_valid, pf_feedback_line_addr, pf_feedback_result,
    ecc_correctable, ecc_uncorrectable
);
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"
    localparam [WRITE_DATA_WIDTH-1:0] SC_FAIL_DATA_WORD = {{(WRITE_DATA_WIDTH-1){1'b0}}, SC_RESULT_FAIL};
    localparam ALL_WAYS_SYNDROME_WIDTH  = WAYS * GRANULES * DATA_HAMMING_WIDTH;
    localparam HIT_WAY_SYNDROME_WIDTH = GRANULES * DATA_HAMMING_WIDTH;
    localparam TRAIN_PAGE_OFFSET_WIDTH = $clog2(`L1D_PF_PAGE_BYTES);
    localparam TRAIN_TRIPLE_WIDTH = TRAIN_PAGE_OFFSET_WIDTH + 2;
    localparam ALL_WAYS_FIXABLE_WIDTH   = WAYS * GRANULES;
    localparam ALL_TAG_SYNDROME_WIDTH = WAYS * TAG_HAMMING_WIDTH;
    localparam S2_WAY_COPIES = GRANULES + 4;
    localparam WAY_COPY_LOAD_WORD     = GRANULES;
    localparam WAY_COPY_ECC      = GRANULES + 1;
    localparam WAY_COPY_CONTROL     = GRANULES + 2;
    localparam WAY_COPY_AMO      = GRANULES + 3;
    localparam S2_LIVE_COPIES = GRANULES + 2;
    localparam STORED_CHECK_WIDTH = WAYS * GRANULES * (DATA_HAMMING_WIDTH + 1);
    localparam SCRUB_CHECK_WIDTH  = GRANULES * (DATA_HAMMING_WIDTH + 1);
    function integer find_data_bit_position;
        input integer data_bit_idx;
        integer candidate_position;
        integer data_positions_seen;
        integer candidate_is_power_of_two;
        integer power_idx;
        begin
            find_data_bit_position = 0;
            data_positions_seen         = 0;
            for (candidate_position = 1; candidate_position <= GRANULE_DATA_WIDTH + DATA_HAMMING_WIDTH; candidate_position = candidate_position + 1) begin
                candidate_is_power_of_two = 0;
                for (power_idx = 0; power_idx <= DATA_HAMMING_WIDTH; power_idx = power_idx + 1)
                    if (candidate_position == (1 << power_idx)) candidate_is_power_of_two = 1;
                if (candidate_is_power_of_two == 0) begin
                    if (data_positions_seen == data_bit_idx) find_data_bit_position = candidate_position;
                    data_positions_seen = data_positions_seen + 1;
                end
            end
        end
    endfunction
    function [(1 << DATA_HAMMING_WIDTH)-1:0] build_data_position_mask;
        input integer unused_input;
        integer data_bit_idx;
        begin
            build_data_position_mask = {(1 << DATA_HAMMING_WIDTH){1'b0}};
            for (data_bit_idx = 0; data_bit_idx < GRANULE_DATA_WIDTH; data_bit_idx = data_bit_idx + 1)
                build_data_position_mask[find_data_bit_position(data_bit_idx)] = 1'b1;
        end
    endfunction
    localparam [(1 << DATA_HAMMING_WIDTH)-1:0] DATA_POSITION_MASK = build_data_position_mask(0);
    input  wire                        clk;
    input  wire                        rst;
    input  wire                        s2_valid;
    input  wire [1:0]                  s2_kind;
    input  wire [SEAT_IDX_WIDTH-1:0]           s2_seat;
    input  wire [REQ_WIDTH-1:0]            s2_req;
    input  wire [$clog2(`L1D_PF_PAGE_BYTES)-1:0] s2_addr_adder_n;
    input  wire [OFFSET_WIDTH-1:0]         s2_addr_lane_n;
    input  wire [MSHR_ID_WIDTH-1:0]        s2_mshr_id;
    input  wire [LINE_ADDR_WIDTH-1:0]      s2_line_addr;
    input  wire                        s2_snp_inv;
    input  wire                        s2_hit;
    input  wire                        s2_sc_fail;
    input  wire                        s2_snp_hit;
    input  wire                        s2_snp_hands_data;
    input  wire [WAY_WIDTH-1:0]            s2_way;
    input  wire [S2_WAY_COPIES*WAYS-1:0] s2_way_onehot_copy;
    input  wire [LINE_BYTES-1:0]       s2_new_byte_sel;
    input  wire [LINE_BYTES-1:0]       s2_keep_byte_sel;
    input  wire [GRANULES*WAYS-1:0]    s2_keep_way_sel;
    input  wire [LINE_BYTES-1:0]       s2_keep_check_byte_sel;
    input  wire [GRANULES*WAYS-1:0]    s2_scrub_way_sel;
    input  wire                        s2_token_held;
    input  wire                        s2_refill_is_swap;
    input  wire                        s2_kill;
    input  wire [KIND_SNOOP:KIND_LSU]        s2_kind_onehot_copy;
    input  wire [S2_LIVE_COPIES-1:0]   s2_live_copy;
    input  wire [WAYS*WRITE_DATA_WIDTH-1:0] s2_load_words;
    input  wire [WAYS*LINE_WIDTH-1:0]      s2_lines;
    input  wire [WAYS*TAG_WIDTH-1:0]       s2_tags;
    input  wire [LINE_BYTES-1:0]       s2_store_byte_en;
    input  wire [LINE_WIDTH-1:0]           s2_store_line_data;
    input  wire                        s2_victim_wb_pend;
    input  wire                        s2_victim_valid;
    input  wire                        s2_victim_dirty;
    input  wire                        s2_victim_shared;
    input  wire [LINE_ADDR_WIDTH-1:0]      s2_victim_line_addr;
    input  wire [VC_ID_WIDTH-1:0]          s2_victim_vc_slot;
    input  wire                        s2_tag_hit;
    input  wire                        s2_pf_hit;
    input  wire                        s2_tag_blocked;
    input  wire [ALL_WAYS_SYNDROME_WIDTH-1:0]           s2_data_syndrome;
    input  wire [ALL_WAYS_FIXABLE_WIDTH-1:0]            s2_data_granule_correctable;
    input  wire [WAYS-1:0]             s2_data_way_correctable;
    input  wire [WAYS-1:0]             s2_data_way_uncorrectable;
    input  wire [STORED_CHECK_WIDTH-1:0]   s2_stored_check;
    input  wire [ALL_TAG_SYNDROME_WIDTH-1:0]          s2_tag_syndrome;
    input  wire [WAYS-1:0]             s2_tag_correctable;
    input  wire [WAYS-1:0]             s2_tag_uncorrectable;
    input  wire                        s2_seat_trained;
    input  wire [PC_WIDTH-1:0]             s2_seat_pc;
    input  wire [LINE_WIDTH-1:0]           s2_install_line_data;
    input  wire                        mshr_hit;
    input  wire [MSHR_ID_WIDTH-1:0]        mshr_hit_entry_id;
    input  wire                        mshr_hit_has_data;
    input  wire                        mshr_can_allocate;
    input  wire [MSHR_ID_WIDTH-1:0]        mshr_allocate_entry_id;
    input  wire                        prefetch_can_allocate;
    input  wire                        vc_hit;
    input  wire [VC_ID_WIDTH-1:0]          vc_hit_slot;
    input  wire [2:0]                  vc_hit_slot_state;
    input  wire [LINE_WIDTH-1:0]           vc_hit_line_data;
    input  wire                        vc_hit_dirty;
    input  wire                        nc_can_allocate;
    output wire                        s2_refill_install;
    output wire                        s2_maintenance_valid;
    output wire                        s2_line_wr;
    output wire                        s2_tag_scrub_wr;
    output wire [WAY_WIDTH-1:0]            s2_write_way;
    output wire [WAYS-1:0]             s2_write_way_onehot;
    output reg  [LINE_WIDTH-1:0]           s2_store_or_refill_line;
    output wire [SCRUB_CHECK_WIDTH-1:0]    s2_store_or_refill_check;
    output wire [LINE_WIDTH-1:0]           s2_scrub_line;
    output wire [SCRUB_CHECK_WIDTH-1:0]    s2_scrub_check;
    output wire [GRANULES-1:0]         s2_scrub_granule_mask;
    output wire [TAG_WIDTH-1:0]            s2_write_tag;
    output wire [TAG_HAMMING_WIDTH:0]      s2_write_tag_check;
    output wire                        s2_needs_unique;
    output wire                        s2_is_amo;
    output wire                        s2_allocate_is_write;
    output wire                        s2_allocate_no_response;
    output wire                        s2_allocate_is_pf;
    output wire [LINE_WIDTH-1:0]           s2_line_answer;
    output wire                        vector_release_valid;
    output wire [VECTOR_SLOT_IDX_WIDTH-1:0]       vector_release_slot;
    output reg  [LINE_WIDTH-1:0]           s2_used_way_line;
    output reg                         s2_action_valid;
    output reg  [2:0]                  s2_action_code;
    output reg  [WAIT_ID_WIDTH-1:0]            s2_action_wait_id;
    output reg                         s2_rsp_valid;
    output wire [RSP_WIDTH-1:0]           s2_rsp_packet;
    output reg                         mshr_allocate;
    output reg                         mshr_allocate_swap;
    output reg                         vc_swap_start;
    output reg                         nc_allocate;
    output wire                        s2_lr_completed;
    output wire                        s2_sc_completed;
    output wire                        s2_write_completed;
    output wire                        s2_amo_read_completed;
    output wire                        s2_amo_write_completed;
    output wire                        reservation_event_pulse;
    output wire                        snoop_response_valid;
    output wire [SNP_RSP_WIDTH-1:0]           snoop_response_packet;
    output reg                         snp_action_valid;
    output reg  [1:0]                  snp_action_code;
    output reg  [WAIT_ID_WIDTH-1:0]            snp_action_wait_id;
    output reg                         vc_snp_hit;
    output wire                        vc_insert;
    output wire                        vc_release;
    output reg                         s3_amo_valid;
    output reg  [LINE_ADDR_WIDTH-1:0]      s3_line_addr;
    output reg  [WAY_WIDTH-1:0]            s3_way;
    output reg  [LINE_WIDTH-1:0]           s3_old_line;
    output reg  [LINE_BYTES-1:0]       s3_amo_byte_en;
    output reg  [LINE_BYTES*(WRITE_DATA_WIDTH/8)-1:0] s3_amo_lane_sel;
    output reg  [WRITE_DATA_WIDTH-1:0] s3_amo_new_word;
    output wire                        s2_train_sent;
    output reg                         train_valid;
    output reg  [PORT_IDX_WIDTH-1:0]           train_port;
    output reg  [PC_WIDTH-1:0]             train_pc;
    output reg  [ADDR_WIDTH-1:0]           train_addr;
    output reg  [TRAIN_TRIPLE_WIDTH-1:0]   train_triple_offset;
    output reg                         train_is_store;
    output reg                         train_miss;
    output reg                         train_pf_hit;
    output reg                         train_no_train;
    output reg                         evict_valid;
    output reg  [LINE_ADDR_WIDTH-1:0]      evict_line_addr;
    output reg                         pf_feedback_valid;
    output reg  [LINE_ADDR_WIDTH-1:0]      pf_feedback_line_addr;
    output reg  [1:0]                  pf_feedback_result;
    output reg                         ecc_correctable;
    output reg                         ecc_uncorrectable;
    wire               s2_lsu;
    wire               s2_pf;
    wire               s2_pf_unique;
    wire               s2_lsu_pf;
    wire               s2_cpu;
    wire               s2_live;
    wire               s2_whole_line_access;
    wire               s2_cacheable;
    wire               s2_store;
    wire               s2_is_atomic;
    wire               s2_read_modify_write;
    wire               s2_is_lr;
    wire               s2_is_sc;
    wire [ADDR_WIDTH-1:0]  s2_addr;
    wire [OFFSET_WIDTH-1:0]         s2_byte_offset;
    wire [ACCESS_SIZE_WIDTH-1:0]    s2_access_size;
    wire [MASTER_ID_WIDTH-1:0]   s2_master_id;
    wire [ROB_IDX_WIDTH-1:0]         s2_rob_idx;
    wire [PORT_IDX_WIDTH-1:0]           s2_port;
    wire [WRITE_DATA_WIDTH-1:0] s2_store_data;
    assign s2_lsu     = s2_kind_onehot_copy[KIND_LSU];
    assign s2_pf      = s2_req[REQ_PF_BIT];
    assign s2_pf_unique     = s2_req[REQ_PF_UNIQUE_BIT];
    assign s2_lsu_pf   = s2_lsu && s2_pf;
    assign s2_cpu     = s2_lsu && !s2_pf;
    assign s2_live    = s2_live_copy[GRANULES];
    assign s2_whole_line_access = s2_req[REQ_WHOLE_LINE_BIT];
    assign s2_cacheable   = s2_req[REQ_CACHEABLE_BIT];
    assign s2_store   = (s2_req[REQ_IS_WRITE_BIT] == OPERATION_WRITE);
    assign s2_is_atomic     = s2_req[REQ_AMO_BIT];
    assign s2_read_modify_write     = s2_req[REQ_READ_MODIFY_WRITE_BIT];
    assign s2_is_lr   = s2_is_atomic && !s2_read_modify_write && !s2_store;
    assign s2_is_sc   = s2_is_atomic && !s2_read_modify_write &&  s2_store;
    assign s2_is_amo    = s2_is_atomic && s2_read_modify_write;
    assign s2_addr    = s2_req[REQ_ADDR_LSB +: ADDR_WIDTH];
    wire [TRAIN_TRIPLE_WIDTH-1:0] s2_triple_offset;
    l1d_pf3_ks_add #(.WIDTH(TRAIN_TRIPLE_WIDTH), .SUBTRACT(0)) u_triple_offset_add (
        .operand_a ({2'b00, ~s2_addr_adder_n}),
        .operand_b ({1'b0, ~s2_addr_adder_n, 1'b0}),
        .sum       (s2_triple_offset)
    );
    assign s2_byte_offset     = s2_addr[OFFSET_WIDTH-1:0];
    assign s2_access_size    = s2_req[REQ_SIZE_LSB +: ACCESS_SIZE_WIDTH];
    assign s2_master_id   = s2_req[REQ_MASTER_ID_LSB +: MASTER_ID_WIDTH];
    assign s2_rob_idx     = s2_req[REQ_ROB_IDX_LSB +: ROB_IDX_WIDTH];
    assign s2_port    = s2_req[REQ_PORT_LSB +: PORT_IDX_WIDTH];
    assign s2_store_data   = s2_req[REQ_DATA_LSB +: WRITE_DATA_WIDTH];
    assign s2_needs_unique               = s2_pf ? s2_pf_unique : (s2_store || s2_is_atomic);
    assign s2_allocate_is_write     = s2_req[REQ_IS_WRITE_BIT] && !s2_is_amo && !s2_whole_line_access;
    assign s2_allocate_no_response  = s2_is_amo || s2_whole_line_access || s2_pf;
    assign s2_allocate_is_pf  = s2_pf;
    wire s2_snp;
    assign s2_refill_install = s2_kind_onehot_copy[KIND_REFILL] && !s2_token_held;
    assign s2_maintenance_valid  = s2_kind_onehot_copy[KIND_MAINTENANCE];
    assign s2_snp    = s2_kind_onehot_copy[KIND_SNOOP];
    integer line_way_idx;
    integer line_granule_idx;
    always @* begin
        s2_used_way_line = {LINE_WIDTH{1'b0}};
        for (line_granule_idx = 0; line_granule_idx < GRANULES; line_granule_idx = line_granule_idx + 1) begin
            for (line_way_idx = 0; line_way_idx < WAYS; line_way_idx = line_way_idx + 1) begin
                s2_used_way_line[line_granule_idx*GRANULE_DATA_WIDTH +: GRANULE_DATA_WIDTH] = s2_used_way_line[line_granule_idx*GRANULE_DATA_WIDTH +: GRANULE_DATA_WIDTH] |
                    ({GRANULE_DATA_WIDTH{s2_way_onehot_copy[line_granule_idx*WAYS + line_way_idx]}} &
                     s2_lines[line_way_idx*LINE_WIDTH + line_granule_idx*GRANULE_DATA_WIDTH +: GRANULE_DATA_WIDTH]);
            end
        end
    end
    wire [WAYS-1:0] hit_way_onehot;
    generate
        genvar hit_way_idx;
        for (hit_way_idx = 0; hit_way_idx < WAYS; hit_way_idx = hit_way_idx + 1) begin : g_hit_way_onehot
            assign hit_way_onehot[hit_way_idx] = s2_way_onehot_copy[WAY_COPY_AMO*WAYS + hit_way_idx];
        end
    endgenerate
    reg                hit_data_correctable;
    reg                hit_data_uncorrectable;
    integer ecc_way_idx;
    always @* begin
        hit_data_correctable = 1'b0;
        hit_data_uncorrectable = 1'b0;
        for (ecc_way_idx = 0; ecc_way_idx < WAYS; ecc_way_idx = ecc_way_idx + 1) begin
            hit_data_correctable = hit_data_correctable | (s2_way_onehot_copy[WAY_COPY_ECC*WAYS + ecc_way_idx] & s2_data_way_correctable[ecc_way_idx]);
            hit_data_uncorrectable = hit_data_uncorrectable | (s2_way_onehot_copy[WAY_COPY_ECC*WAYS + ecc_way_idx] & s2_data_way_uncorrectable[ecc_way_idx]);
        end
    end
    reg  [WAYS-1:0]    tag_scrub_way_onehot;
    reg                tag_scrub_seen;
    reg  [WAY_WIDTH-1:0]   tag_scrub_way;
    reg  [TAG_WIDTH-1:0]   tag_scrub_raw_tag;
    reg  [TAG_HAMMING_WIDTH-1:0] tag_scrub_syndrome;
    wire               tag_correctable_any;
    wire               tag_uncorrectable_any;
    integer tag_way_idx;
    always @* begin
        tag_scrub_seen = 1'b0;
        tag_scrub_way  = {WAY_WIDTH{1'b0}};
        tag_scrub_raw_tag  = {TAG_WIDTH{1'b0}};
        tag_scrub_syndrome = {TAG_HAMMING_WIDTH{1'b0}};
        for (tag_way_idx = 0; tag_way_idx < WAYS; tag_way_idx = tag_way_idx + 1) begin
            tag_scrub_way_onehot[tag_way_idx] = s2_tag_correctable[tag_way_idx] & ~tag_scrub_seen;
            tag_scrub_seen       = tag_scrub_seen | s2_tag_correctable[tag_way_idx];
            tag_scrub_way        = tag_scrub_way  | ({WAY_WIDTH{tag_scrub_way_onehot[tag_way_idx]}} & tag_way_idx[WAY_WIDTH-1:0]);
            tag_scrub_raw_tag        = tag_scrub_raw_tag  | ({TAG_WIDTH{tag_scrub_way_onehot[tag_way_idx]}} & s2_tags[tag_way_idx*TAG_WIDTH +: TAG_WIDTH]);
            tag_scrub_syndrome       = tag_scrub_syndrome | ({TAG_HAMMING_WIDTH{tag_scrub_way_onehot[tag_way_idx]}} & s2_tag_syndrome[tag_way_idx*TAG_HAMMING_WIDTH +: TAG_HAMMING_WIDTH]);
        end
    end
    assign tag_correctable_any = |s2_tag_correctable;
    assign tag_uncorrectable_any    = |s2_tag_uncorrectable;
    wire ecc_data_scrub;
    wire ecc_data_uncorrectable;
    wire ecc_tag_blocked;
    wire ecc_tag_scrub_wr;
    wire ecc_tag_uncorrectable;
    wire            live_cacheable_hit;
    wire [WAYS-1:0] way_data_scrub_flag;
    wire [WAYS-1:0] way_data_uncorrectable_flag;
    assign live_cacheable_hit = s2_live && s2_cacheable && s2_hit;
    assign way_data_scrub_flag  = {WAYS{live_cacheable_hit}} & s2_data_way_correctable & ~s2_data_way_uncorrectable;
    assign way_data_uncorrectable_flag   = {WAYS{live_cacheable_hit}} & s2_data_way_uncorrectable;
    assign ecc_data_uncorrectable    = |(s2_way_onehot_copy[WAY_COPY_CONTROL*WAYS +: WAYS] & way_data_uncorrectable_flag);
    assign ecc_data_scrub   = |(s2_way_onehot_copy[WAY_COPY_CONTROL*WAYS +: WAYS] & way_data_scrub_flag);
    assign ecc_tag_blocked    = s2_live_copy[GRANULES + 1] && s2_tag_blocked;
    assign ecc_tag_scrub_wr = ecc_tag_blocked && tag_correctable_any;
    assign ecc_tag_uncorrectable     = ecc_tag_blocked && !tag_correctable_any && tag_uncorrectable_any;
    wire [TAG_WIDTH-1:0]  scrub_fixed_tag;
    generate
        if (HAS_ECC != 0) begin : g_ecc_fix
            genvar fix_granule_idx;
            genvar fix_way_idx_data;
            for (fix_granule_idx = 0; fix_granule_idx < GRANULES; fix_granule_idx = fix_granule_idx + 1) begin : g_fix_granule
                wire [WAYS*GRANULE_DATA_WIDTH-1:0] way_fixed_granule;
                wire [WAYS*DATA_ECC_WIDTH-1:0]     way_fixed_check;
                reg  [GRANULE_DATA_WIDTH-1:0]      picked_fixed_granule;
                reg  [DATA_ECC_WIDTH-1:0]          picked_fixed_check;
                for (fix_way_idx_data = 0; fix_way_idx_data < WAYS; fix_way_idx_data = fix_way_idx_data + 1) begin : g_fix_way
                    wire [DATA_HAMMING_WIDTH-1:0] granule_syndrome;
                    wire                  granule_fixable;
                    wire                  granule_flips_data;
                    wire [DATA_ECC_WIDTH-1:0] granule_check_delta;
                    assign granule_syndrome    = s2_data_syndrome[(fix_way_idx_data*GRANULES + fix_granule_idx)*DATA_HAMMING_WIDTH +: DATA_HAMMING_WIDTH];
                    assign granule_fixable     = s2_data_granule_correctable[fix_way_idx_data*GRANULES + fix_granule_idx];
                    assign granule_flips_data  = granule_fixable & DATA_POSITION_MASK[granule_syndrome];
                    assign granule_check_delta = {granule_fixable ^ (^granule_syndrome), granule_syndrome};
                    l1d_ecc_fix #(.DATA_WIDTH(GRANULE_DATA_WIDTH), .HAMMING_WIDTH(DATA_HAMMING_WIDTH)) u_granule_ecc_fix (
                        .data       (s2_lines[fix_way_idx_data*LINE_WIDTH + fix_granule_idx*GRANULE_DATA_WIDTH +: GRANULE_DATA_WIDTH]),
                        .syndrome   (granule_syndrome),
                        .fix_enable (granule_fixable),
                        .fixed_data (way_fixed_granule[fix_way_idx_data*GRANULE_DATA_WIDTH +: GRANULE_DATA_WIDTH])
                    );
                    assign way_fixed_check[fix_way_idx_data*DATA_ECC_WIDTH +: DATA_ECC_WIDTH] =
                           s2_stored_check[(fix_way_idx_data*GRANULES + fix_granule_idx)*DATA_ECC_WIDTH +: DATA_ECC_WIDTH] ^
                           ({DATA_ECC_WIDTH{~granule_flips_data}} & granule_check_delta);
                end
                integer pick_scrub_way_idx;
                always @* begin : scrub_pick_proc
                    picked_fixed_granule = {GRANULE_DATA_WIDTH{1'b0}};
                    picked_fixed_check   = {DATA_ECC_WIDTH{1'b0}};
                    for (pick_scrub_way_idx = 0; pick_scrub_way_idx < WAYS; pick_scrub_way_idx = pick_scrub_way_idx + 1) begin
                        picked_fixed_granule = picked_fixed_granule |
                            ({GRANULE_DATA_WIDTH{s2_scrub_way_sel[fix_granule_idx*WAYS + pick_scrub_way_idx]}} &
                             way_fixed_granule[pick_scrub_way_idx*GRANULE_DATA_WIDTH +: GRANULE_DATA_WIDTH]);
                        picked_fixed_check   = picked_fixed_check |
                            ({DATA_ECC_WIDTH{s2_scrub_way_sel[fix_granule_idx*WAYS + pick_scrub_way_idx]}} &
                             way_fixed_check[pick_scrub_way_idx*DATA_ECC_WIDTH +: DATA_ECC_WIDTH]);
                    end
                end
                assign s2_scrub_line[fix_granule_idx*GRANULE_DATA_WIDTH +: GRANULE_DATA_WIDTH] = picked_fixed_granule;
                assign s2_scrub_check[fix_granule_idx*DATA_ECC_WIDTH +: DATA_ECC_WIDTH]        = picked_fixed_check;
            end
            genvar fix_way_idx;
            wire [WAYS*TAG_WIDTH-1:0]           way_fixed_tag;
            wire [WAYS*(TAG_HAMMING_WIDTH+1)-1:0] way_fixed_tag_check;
            for (fix_way_idx = 0; fix_way_idx < WAYS; fix_way_idx = fix_way_idx + 1) begin : g_tag_fix_way
                l1d_ecc_fix #(.DATA_WIDTH(TAG_WIDTH), .HAMMING_WIDTH(TAG_HAMMING_WIDTH)) u_tag_ecc_fix (
                    .data       (s2_tags[fix_way_idx*TAG_WIDTH +: TAG_WIDTH]),
                    .syndrome   (s2_tag_syndrome[fix_way_idx*TAG_HAMMING_WIDTH +: TAG_HAMMING_WIDTH]),
                    .fix_enable (s2_tag_correctable[fix_way_idx]),
                    .fixed_data (way_fixed_tag[fix_way_idx*TAG_WIDTH +: TAG_WIDTH])
                );
                l1d_ecc_enc #(.DATA_WIDTH(TAG_WIDTH), .HAMMING_WIDTH(TAG_HAMMING_WIDTH)) u_fixed_tag_ecc_enc (
                    .data       (way_fixed_tag[fix_way_idx*TAG_WIDTH +: TAG_WIDTH]),
                    .check_bits (way_fixed_tag_check[fix_way_idx*(TAG_HAMMING_WIDTH+1) +: TAG_HAMMING_WIDTH+1])
                );
            end
            reg [TAG_WIDTH-1:0]         picked_fixed_tag;
            reg [TAG_HAMMING_WIDTH:0]   picked_fixed_tag_check;
            wire [TAG_HAMMING_WIDTH:0]  line_tag_check;
            integer pick_way_idx;
            always @* begin : fixed_tag_pick_proc
                picked_fixed_tag       = {TAG_WIDTH{1'b0}};
                picked_fixed_tag_check = {(TAG_HAMMING_WIDTH+1){1'b0}};
                for (pick_way_idx = 0; pick_way_idx < WAYS; pick_way_idx = pick_way_idx + 1) begin
                    picked_fixed_tag       = picked_fixed_tag | ({TAG_WIDTH{tag_scrub_way_onehot[pick_way_idx]}} &
                                             way_fixed_tag[pick_way_idx*TAG_WIDTH +: TAG_WIDTH]);
                    picked_fixed_tag_check = picked_fixed_tag_check | ({(TAG_HAMMING_WIDTH+1){tag_scrub_way_onehot[pick_way_idx]}} &
                                             way_fixed_tag_check[pick_way_idx*(TAG_HAMMING_WIDTH+1) +: TAG_HAMMING_WIDTH+1]);
                end
            end
            l1d_ecc_enc #(.DATA_WIDTH(TAG_WIDTH), .HAMMING_WIDTH(TAG_HAMMING_WIDTH)) u_line_tag_ecc_enc (
                .data       (s2_line_addr[LINE_ADDR_TAG_LSB +: TAG_WIDTH]),
                .check_bits (line_tag_check)
            );
            assign scrub_fixed_tag    = picked_fixed_tag;
            assign s2_write_tag_check = ecc_tag_scrub_wr ? picked_fixed_tag_check : line_tag_check;
        end else begin : g_no_ecc_fix
            assign s2_scrub_line = s2_used_way_line;
            assign scrub_fixed_tag  = tag_scrub_raw_tag;
            assign s2_write_tag_check = {(TAG_HAMMING_WIDTH+1){1'b0}};
            assign s2_scrub_check = {SCRUB_CHECK_WIDTH{1'b0}};
        end
    endgenerate
    wire [WRITE_DATA_WIDTH-1:0] vc_load_data;
    reg  [WRITE_DATA_WIDTH-1:0] hit_load_data;
    integer load_way_idx;
    always @* begin
        hit_load_data = {WRITE_DATA_WIDTH{1'b0}};
        for (load_way_idx = 0; load_way_idx < WAYS; load_way_idx = load_way_idx + 1)
            hit_load_data = hit_load_data | ({WRITE_DATA_WIDTH{s2_way_onehot_copy[WAY_COPY_LOAD_WORD*WAYS + load_way_idx]}} &
                                   s2_load_words[load_way_idx*WRITE_DATA_WIDTH +: WRITE_DATA_WIDTH]);
    end
    l1d_resp_gen #(.BLOCK_BYTES(LINE_BYTES), .WRITE_DATA_WIDTH(WRITE_DATA_WIDTH),
                   .ACCESS_SIZE_WIDTH(ACCESS_SIZE_WIDTH), .OFFSET_WIDTH(OFFSET_WIDTH)) u_vc_load_rsp_gen (
        .source_block (vc_hit_line_data), .byte_offset (s2_byte_offset), .access_size (s2_access_size), .load_data (vc_load_data)
    );
    reg  rsp_from_vc;
    reg  rsp_sc_fail;
    reg  rsp_zero;
    reg  [1:0] pf_result;
    wire vc_line_present;
    assign vc_line_present = vc_hit && ((vc_hit_slot_state == VC_SLOT_VALID) || (vc_hit_slot_state == VC_SLOT_WB_PEND));
    always @* begin
        s2_rsp_valid    = 1'b0;
        rsp_from_vc = 1'b0;
        rsp_sc_fail  = 1'b0;
        rsp_zero    = 1'b0;
        mshr_allocate    = 1'b0;
        mshr_allocate_swap     = 1'b0;
        vc_swap_start    = 1'b0;
        nc_allocate    = 1'b0;
        s2_action_valid  = 1'b0;
        s2_action_code   = ACTION_NONE;
        s2_action_wait_id     = {WAIT_ID_WIDTH{1'b0}};
        pf_result  = PF_FEEDBACK_DROPPED;
        if (s2_lsu_pf) begin
            if (s2_tag_hit || vc_line_present) begin
                pf_result = PF_FEEDBACK_IN_CACHE;
            end else if (mshr_hit) begin
                pf_result = PF_FEEDBACK_IN_FLIGHT;
            end else if (mshr_can_allocate && prefetch_can_allocate) begin
                mshr_allocate   = 1'b1;
                pf_result = PF_FEEDBACK_ISSUED;
            end else begin
                pf_result = PF_FEEDBACK_DROPPED;
            end
        end else if (s2_lsu && s2_kill) begin
            s2_action_valid = 1'b1;
            s2_action_code  = ACTION_NONE;
        end else if (s2_live) begin
            if (s2_tag_blocked) begin
                s2_action_valid = 1'b1;
                s2_action_code  = ACTION_WAIT_ECC_SCRUB;
            end else if (!s2_cacheable) begin
                if (s2_is_sc) begin
                    s2_rsp_valid   = 1'b1;
                    rsp_sc_fail = 1'b1;
                end else if (s2_is_amo) begin
                    s2_rsp_valid = 1'b1;
                    rsp_zero = 1'b1;
                end else begin
                    s2_action_valid = 1'b1;
                    if (nc_can_allocate) begin
                        nc_allocate  = 1'b1;
                        s2_action_code = ACTION_OWNED;
                    end else begin
                        s2_action_code = ACTION_WAIT_NC;
                    end
                end
            end else if (s2_sc_fail) begin
                s2_rsp_valid   = 1'b1;
                rsp_sc_fail = 1'b1;
            end else if (s2_hit && ecc_data_scrub) begin
                s2_action_valid = 1'b1;
                s2_action_code  = ACTION_WAIT_ECC_SCRUB;
            end else if (s2_hit) begin
                s2_rsp_valid = 1'b1;
            end else if (mshr_hit) begin
                s2_action_valid = 1'b1;
                s2_action_code  = ACTION_WAIT_MSHR;
                s2_action_wait_id    = mshr_hit_entry_id;
            end else if (vc_hit && vc_hit_slot_state == VC_SLOT_VALID) begin
                if (!s2_needs_unique) begin
                    s2_rsp_valid    = 1'b1;
                    rsp_from_vc = 1'b1;
                    if (mshr_can_allocate) begin
                        mshr_allocate = 1'b1;
                        mshr_allocate_swap  = 1'b1;
                        vc_swap_start = 1'b1;
                    end
                end else begin
                    s2_action_valid = 1'b1;
                    if (mshr_can_allocate) begin
                        mshr_allocate  = 1'b1;
                        mshr_allocate_swap   = 1'b1;
                        vc_swap_start  = 1'b1;
                        s2_action_code = ACTION_WAIT_MSHR;
                        s2_action_wait_id   = mshr_allocate_entry_id;
                    end else begin
                        s2_action_code = ACTION_WAIT_ANY_MSHR;
                    end
                end
            end else if (vc_hit && vc_hit_slot_state == VC_SLOT_WB_PEND) begin
                if (!s2_needs_unique) begin
                    s2_rsp_valid    = 1'b1;
                    rsp_from_vc = 1'b1;
                end else begin
                    s2_action_valid = 1'b1;
                    s2_action_code  = ACTION_WAIT_VC;
                    s2_action_wait_id    = vc_hit_slot;
                end
            end else if (vc_hit) begin
                s2_action_valid = 1'b1;
                s2_action_code  = ACTION_WAIT_ANY_MSHR;
            end else begin
                s2_action_valid = 1'b1;
                if (mshr_can_allocate) begin
                    mshr_allocate  = 1'b1;
                    if (s2_is_amo || s2_whole_line_access) begin
                        s2_action_code = ACTION_WAIT_MSHR;
                        s2_action_wait_id   = mshr_allocate_entry_id;
                    end else begin
                        s2_action_code = ACTION_OWNED;
                    end
                end else begin
                    s2_action_code = ACTION_WAIT_ANY_MSHR;
                end
            end
        end
    end
    wire store_hit_wr;
    assign store_hit_wr  = s2_live_copy[GRANULES + 1] && s2_hit && s2_store && !s2_is_amo && !ecc_data_scrub;
    assign s2_line_wr      = store_hit_wr || ecc_data_scrub;
    assign s2_tag_scrub_wr = ecc_tag_scrub_wr;
    assign s2_write_way  = ecc_tag_scrub_wr ? tag_scrub_way : s2_way;
    assign s2_write_way_onehot = ecc_tag_scrub_wr ? tag_scrub_way_onehot : s2_way_onehot_copy[WAY_COPY_CONTROL*WAYS +: WAYS];
    genvar write_granule_idx;
    generate
        for (write_granule_idx = 0; write_granule_idx < GRANULES; write_granule_idx = write_granule_idx + 1) begin : g_write_granule
            assign s2_scrub_granule_mask[write_granule_idx]   =
                   s2_live_copy[write_granule_idx] && s2_cacheable && s2_hit &&
                   (|(s2_scrub_way_sel[write_granule_idx*WAYS +: WAYS] & s2_data_way_correctable & ~s2_data_way_uncorrectable));
        end
    endgenerate
    integer store_byte_idx;
    integer keep_way_idx;
    always @* begin : store_or_refill_line_proc
        for (store_byte_idx = 0; store_byte_idx < LINE_BYTES; store_byte_idx = store_byte_idx + 1) begin
            s2_store_or_refill_line[store_byte_idx*8 +: 8] =
                ({8{s2_new_byte_sel[store_byte_idx]}}                         & s2_store_line_data[store_byte_idx*8 +: 8]) |
                ({8{~s2_live_copy[store_byte_idx / WRITE_DATA_BYTES]}}            & s2_install_line_data[store_byte_idx*8 +: 8]);
            for (keep_way_idx = 0; keep_way_idx < WAYS; keep_way_idx = keep_way_idx + 1)
                s2_store_or_refill_line[store_byte_idx*8 +: 8] = s2_store_or_refill_line[store_byte_idx*8 +: 8] |
                    ({8{s2_keep_byte_sel[store_byte_idx] & s2_keep_way_sel[(store_byte_idx / WRITE_DATA_BYTES)*WAYS + keep_way_idx]}} &
                     s2_lines[keep_way_idx*LINE_WIDTH + store_byte_idx*8 +: 8]);
        end
    end
    generate
        if (HAS_ECC != 0) begin : g_store_or_refill_ecc
            genvar check_granule_idx;
            genvar check_way_idx;
            for (check_granule_idx = 0; check_granule_idx < GRANULES; check_granule_idx = check_granule_idx + 1) begin : g_check_granule
                wire [GRANULE_DATA_WIDTH-1:0]   new_granule;
                wire [DATA_HAMMING_WIDTH:0]     new_check;
                wire [DATA_HAMMING_WIDTH:0]     install_check;
                wire [WAYS*(DATA_HAMMING_WIDTH+1)-1:0] keep_check;
                wire [DATA_HAMMING_WIDTH:0]     keep_check_picked;
                genvar new_byte_idx;
                for (new_byte_idx = 0; new_byte_idx < WRITE_DATA_BYTES; new_byte_idx = new_byte_idx + 1) begin : g_new_byte
                    assign new_granule[new_byte_idx*8 +: 8] = {8{s2_new_byte_sel[check_granule_idx*WRITE_DATA_BYTES + new_byte_idx]}} &
                                                              s2_store_line_data[(check_granule_idx*WRITE_DATA_BYTES + new_byte_idx)*8 +: 8];
                end
                l1d_ecc_enc #(.DATA_WIDTH(GRANULE_DATA_WIDTH), .HAMMING_WIDTH(DATA_HAMMING_WIDTH)) u_new_ecc_enc (
                    .data       (new_granule),
                    .check_bits (new_check)
                );
                l1d_ecc_enc #(.DATA_WIDTH(GRANULE_DATA_WIDTH), .HAMMING_WIDTH(DATA_HAMMING_WIDTH)) u_install_ecc_enc (
                    .data       (s2_install_line_data[check_granule_idx*GRANULE_DATA_WIDTH +: GRANULE_DATA_WIDTH]),
                    .check_bits (install_check)
                );
                for (check_way_idx = 0; check_way_idx < WAYS; check_way_idx = check_way_idx + 1) begin : g_keep_way
                    wire [GRANULE_DATA_WIDTH-1:0] keep_granule;
                    genvar keep_byte_idx;
                    for (keep_byte_idx = 0; keep_byte_idx < WRITE_DATA_BYTES; keep_byte_idx = keep_byte_idx + 1) begin : g_keep_byte
                        assign keep_granule[keep_byte_idx*8 +: 8] = {8{s2_keep_check_byte_sel[check_granule_idx*WRITE_DATA_BYTES + keep_byte_idx]}} &
                               s2_lines[check_way_idx*LINE_WIDTH + (check_granule_idx*WRITE_DATA_BYTES + keep_byte_idx)*8 +: 8];
                    end
                    l1d_ecc_enc #(.DATA_WIDTH(GRANULE_DATA_WIDTH), .HAMMING_WIDTH(DATA_HAMMING_WIDTH)) u_keep_ecc_enc (
                        .data       (keep_granule),
                        .check_bits (keep_check[check_way_idx*(DATA_HAMMING_WIDTH+1) +: DATA_HAMMING_WIDTH+1])
                    );
                end
                reg  [DATA_HAMMING_WIDTH:0]     keep_check_or;
                wire [DATA_HAMMING_WIDTH:0]     early_check;
                integer keep_pick_way_idx;
                always @* begin : keep_check_pick_proc
                    keep_check_or = {(DATA_HAMMING_WIDTH+1){1'b0}};
                    for (keep_pick_way_idx = 0; keep_pick_way_idx < WAYS; keep_pick_way_idx = keep_pick_way_idx + 1)
                        keep_check_or = keep_check_or |
                            ({(DATA_HAMMING_WIDTH+1){s2_keep_way_sel[check_granule_idx*WAYS + keep_pick_way_idx]}} &
                             keep_check[keep_pick_way_idx*(DATA_HAMMING_WIDTH+1) +: DATA_HAMMING_WIDTH+1]);
                end
                assign keep_check_picked = keep_check_or;
                assign early_check       = new_check ^ ({(DATA_HAMMING_WIDTH+1){~s2_live_copy[check_granule_idx]}} & install_check);
                assign s2_store_or_refill_check[check_granule_idx*(DATA_HAMMING_WIDTH+1) +: DATA_HAMMING_WIDTH+1] =
                       early_check ^ keep_check_picked;
            end
        end else begin : g_no_store_or_refill_ecc
            assign s2_store_or_refill_check = {SCRUB_CHECK_WIDTH{1'b0}};
        end
    endgenerate
    assign s2_write_tag  = ecc_tag_scrub_wr ? scrub_fixed_tag : s2_line_addr[LINE_ADDR_TAG_LSB +: TAG_WIDTH];
    wire [WRITE_DATA_WIDTH-1:0] s2_rsp_data;
    assign s2_rsp_data = rsp_sc_fail ? SC_FAIL_DATA_WORD :
                      rsp_zero   ? {WRITE_DATA_WIDTH{1'b0}} :
                      (s2_store && !s2_is_amo) ? {WRITE_DATA_WIDTH{1'b0}} :
                      (rsp_from_vc ? vc_load_data : hit_load_data);
    assign s2_rsp_packet = {s2_port, (s2_req[REQ_IS_WRITE_BIT] && !s2_is_amo), s2_access_size, s2_master_id, s2_rob_idx, s2_rsp_data};
    assign s2_line_answer    = rsp_from_vc ? vc_hit_line_data : s2_used_way_line;
    assign vector_release_valid = s2_cpu && s2_rsp_valid && s2_whole_line_access && s2_store;
    assign vector_release_slot  = s2_req[REQ_DATA_LSB +: VECTOR_SLOT_IDX_WIDTH];
    wire s2_cpu_done;
    assign s2_cpu_done = s2_cpu && (s2_rsp_valid || (s2_action_valid && s2_action_code == ACTION_OWNED));
    assign s2_lr_completed   = s2_cpu_done && s2_cacheable && s2_is_lr;
    assign s2_sc_completed   = s2_cpu_done && s2_is_sc;
    assign reservation_event_pulse = s2_lr_completed || s2_sc_completed;
    assign s2_write_completed   = s2_cpu_done && s2_cacheable && s2_store && !s2_is_sc;
    assign s2_amo_read_completed = 1'b0;
    assign s2_amo_write_completed = 1'b0;
    wire [WRITE_DATA_WIDTH-1:0] amo_new_word;
    wire [AMO_OPERATION_WIDTH-1:0] amo_operation_code;
    wire               amo_size_is64;
    wire               amo_is_add;
    wire               amo_is_xor;
    wire               amo_is_and;
    wire               amo_is_or;
    wire               amo_is_min_any;
    wire               amo_is_max_any;
    wire               amo_compare_signed;
    wire               amo_is_swap_or_other;
    wire               amo_is_add_or_xor;
    wire [WRITE_DATA_WIDTH-1:0] amo_add_xor_operand;
    wire [WRITE_DATA_WIDTH-1:0] amo_min_operand;
    wire [WRITE_DATA_WIDTH-1:0] amo_max_operand;
    assign amo_operation_code       = s2_req[REQ_AMO_OPERATION_LSB +: AMO_OPERATION_WIDTH];
    assign amo_size_is64     = (s2_access_size == 2'd3);
    assign amo_is_add        = (amo_operation_code == AMO_ADD);
    assign amo_is_xor        = (amo_operation_code == AMO_XOR);
    assign amo_is_and        = (amo_operation_code == AMO_AND);
    assign amo_is_or         = (amo_operation_code == AMO_OR);
    assign amo_is_min_any    = (amo_operation_code == AMO_MIN) | (amo_operation_code == AMO_MIN_UNSIGNED);
    assign amo_is_max_any    = (amo_operation_code == AMO_MAX) | (amo_operation_code == AMO_MAX_UNSIGNED);
    assign amo_compare_signed     = (amo_operation_code == AMO_MIN) | (amo_operation_code == AMO_MAX);
    assign amo_is_swap_or_other = ~(amo_is_add | amo_is_xor | amo_is_and | amo_is_or | amo_is_min_any | amo_is_max_any);
    assign amo_is_add_or_xor      = amo_is_add | amo_is_xor;
    assign amo_add_xor_operand = {WRITE_DATA_WIDTH{amo_is_add_or_xor}}   & s2_store_data;
    assign amo_min_operand   = {WRITE_DATA_WIDTH{amo_is_min_any}} & s2_store_data;
    assign amo_max_operand   = {WRITE_DATA_WIDTH{amo_is_max_any}} & s2_store_data;
    wire [WAYS*WRITE_DATA_WIDTH-1:0] amo_new_way;
    wire [WAYS*WRITE_DATA_WIDTH-1:0] amo_xor_way;
    wire [WAYS*WRITE_DATA_WIDTH-1:0] amo_sum_if_carry_way;
    wire [WAYS*WRITE_DATA_WIDTH-1:0] amo_carry_way;
    wire [WRITE_DATA_WIDTH-1:0]      amo_new_no_way;
    wire                             hit_way_none;
    generate
        genvar amo_way_idx;
        for (amo_way_idx = 0; amo_way_idx < WAYS; amo_way_idx = amo_way_idx + 1) begin : g_amo_way
            wire [WRITE_DATA_WIDTH-1:0] old_word;
            wire way_and;
            wire way_or;
            wire way_min;
            wire way_max;
            assign old_word  = s2_load_words[amo_way_idx*WRITE_DATA_WIDTH +: WRITE_DATA_WIDTH];
            assign way_and   = hit_way_onehot[amo_way_idx] & amo_is_and;
            assign way_or    = hit_way_onehot[amo_way_idx] & amo_is_or;
            assign way_min   = hit_way_onehot[amo_way_idx] & amo_is_min_any;
            assign way_max   = hit_way_onehot[amo_way_idx] & amo_is_max_any;
            wire [WRITE_DATA_WIDTH-1:0] compare_generate;
            wire [WRITE_DATA_WIDTH-1:0] compare_propagate;
            wire compare_generate_top;
            wire compare_propagate_top;
            wire compare_generate_half;
            wire compare_propagate_half;
            wire compare_upper_generate;
            wire compare_upper_propagate;
            wire compare_lower_generate;
            wire compare_early_generate;
            wire compare_early_upper;
            wire compare_early_lower;
            wire old_less;
            assign compare_generate         = ~old_word & s2_store_data;
            assign compare_propagate        = ~old_word | s2_store_data;
            assign compare_generate_top     = (amo_compare_signed & old_word[63] & ~s2_store_data[63]) | (~amo_compare_signed & compare_generate[63]);
            assign compare_propagate_top    = (amo_compare_signed & (old_word[63] | ~s2_store_data[63])) | (~amo_compare_signed & compare_propagate[63]);
            assign compare_generate_half    = (amo_compare_signed & old_word[31] & ~s2_store_data[31]) | (~amo_compare_signed & compare_generate[31]);
            assign compare_propagate_half   = (amo_compare_signed & (old_word[31] | ~s2_store_data[31])) | (~amo_compare_signed & compare_propagate[31]);
            assign compare_upper_generate   = ((((compare_generate[62] | compare_propagate[61] & (compare_generate[61] | compare_generate[60])) | &compare_propagate[61:59] & ((compare_generate[59] | compare_generate[58]) | &compare_propagate[58:57] & (compare_generate[57] | compare_generate[56]))) | &compare_propagate[61:55] & (((compare_generate[55] | compare_generate[54]) | &compare_propagate[54:53] & (compare_generate[53] | compare_generate[52])) | &compare_propagate[54:51] & ((compare_generate[51] | compare_generate[50]) | &compare_propagate[50:49] & (compare_generate[49] | compare_generate[48])))) | &compare_propagate[61:47] & ((((compare_generate[47] | compare_generate[46]) | &compare_propagate[46:45] & (compare_generate[45] | compare_generate[44])) | &compare_propagate[46:43] & ((compare_generate[43] | compare_generate[42]) | &compare_propagate[42:41] & (compare_generate[41] | compare_generate[40]))) | &compare_propagate[46:39] & (((compare_generate[39] | compare_generate[38]) | &compare_propagate[38:37] & (compare_generate[37] | compare_generate[36])) | &compare_propagate[38:35] & ((compare_generate[35] | compare_generate[34]) | &compare_propagate[34:33] & (compare_generate[33] | compare_generate[32])))));
            assign compare_upper_propagate  = &compare_propagate[62:32];
            assign compare_lower_generate   = ((((compare_generate[30] | compare_propagate[29] & (compare_generate[29] | compare_generate[28])) | &compare_propagate[29:27] & ((compare_generate[27] | compare_generate[26]) | &compare_propagate[26:25] & (compare_generate[25] | compare_generate[24]))) | &compare_propagate[29:23] & (((compare_generate[23] | compare_generate[22]) | &compare_propagate[22:21] & (compare_generate[21] | compare_generate[20])) | &compare_propagate[22:19] & ((compare_generate[19] | compare_generate[18]) | &compare_propagate[18:17] & (compare_generate[17] | compare_generate[16])))) | &compare_propagate[29:15] & ((((compare_generate[15] | compare_generate[14]) | &compare_propagate[14:13] & (compare_generate[13] | compare_generate[12])) | &compare_propagate[14:11] & ((compare_generate[11] | compare_generate[10]) | &compare_propagate[10:9] & (compare_generate[9] | compare_generate[8]))) | &compare_propagate[14:7] & (((compare_generate[7] | compare_generate[6]) | &compare_propagate[6:5] & (compare_generate[5] | compare_generate[4])) | &compare_propagate[6:3] & ((compare_generate[3] | compare_generate[2]) | &compare_propagate[2:1] & (compare_generate[1] | compare_generate[0])))));
            assign compare_early_generate   = (amo_size_is64 & compare_generate_top) | (amo_size_is64 & compare_propagate_top & compare_upper_propagate & compare_generate[31]) |
                                     (~amo_size_is64 & compare_generate_half);
            assign compare_early_upper = amo_size_is64 & compare_propagate_top & compare_propagate[62];
            assign compare_early_lower = (amo_size_is64 & compare_propagate_top & (&compare_propagate[62:30])) | (~amo_size_is64 & compare_propagate_half & compare_propagate[30]);
            assign old_less        = compare_early_generate | (compare_early_upper & compare_upper_generate) | (compare_early_lower & compare_lower_generate);
            wire [WRITE_DATA_WIDTH-1:0] add_bit_generate;
            wire [WRITE_DATA_WIDTH-1:0] add_bit_propagate;
            wire [WRITE_DATA_WIDTH-1:0] add_span2_generate;
            wire [WRITE_DATA_WIDTH-1:0] add_span2_propagate;
            wire [WRITE_DATA_WIDTH-1:0] add_span4_generate;
            wire [WRITE_DATA_WIDTH-1:0] add_span4_propagate;
            wire [WRITE_DATA_WIDTH-1:0] add_span8_generate;
            wire [WRITE_DATA_WIDTH-1:0] add_span8_propagate;
            wire [WRITE_DATA_WIDTH-1:0] add_span16_generate;
            wire [WRITE_DATA_WIDTH-1:0] add_span16_propagate;
            wire [WRITE_DATA_WIDTH-1:0] add_span32_generate;
            wire [WRITE_DATA_WIDTH-1:0] add_span32_propagate;
            wire [WRITE_DATA_WIDTH-1:0] old_xor_operand;
            assign add_bit_generate     = old_word & s2_store_data;
            assign add_bit_propagate    = old_word | s2_store_data;
            assign add_span2_generate   = add_bit_generate     | (add_bit_generate      << 1);
            assign add_span2_propagate  = (add_bit_propagate   << 1) & (add_bit_propagate << 2);
            assign add_span4_generate   = add_span2_generate   | (add_span2_propagate   & (add_span2_generate   << 2));
            assign add_span4_propagate  = add_span2_propagate  & (add_span2_propagate   << 2);
            assign add_span8_generate   = add_span4_generate   | (add_span4_propagate   & (add_span4_generate   << 4));
            assign add_span8_propagate  = add_span4_propagate  & (add_span4_propagate   << 4);
            assign add_span16_generate  = add_span8_generate   | (add_span8_propagate   & (add_span8_generate   << 8));
            assign add_span16_propagate = add_span8_propagate  & (add_span8_propagate   << 8);
            assign add_span32_generate  = add_span16_generate  | (add_span16_propagate  & (add_span16_generate  << 16));
            assign add_span32_propagate = add_span16_propagate & (add_span16_propagate  << 16);
            assign old_xor_operand = ({WRITE_DATA_WIDTH{amo_is_add_or_xor}} & old_word) ^ amo_add_xor_operand;
            assign amo_new_way[amo_way_idx*WRITE_DATA_WIDTH +: WRITE_DATA_WIDTH] =
                       ({WRITE_DATA_WIDTH{ old_less}} & (({WRITE_DATA_WIDTH{way_min}} & old_word) | ({WRITE_DATA_WIDTH{hit_way_onehot[amo_way_idx]}} & amo_max_operand)))
                     | ({WRITE_DATA_WIDTH{~old_less}} & (({WRITE_DATA_WIDTH{way_max}} & old_word) | ({WRITE_DATA_WIDTH{hit_way_onehot[amo_way_idx]}} & amo_min_operand)))
                     | ({WRITE_DATA_WIDTH{way_and}} & add_bit_generate)
                     | ({WRITE_DATA_WIDTH{way_or}}  & add_bit_propagate);
            assign amo_xor_way[amo_way_idx*WRITE_DATA_WIDTH +: WRITE_DATA_WIDTH] =
                       {WRITE_DATA_WIDTH{hit_way_onehot[amo_way_idx]}} & old_xor_operand;
            assign amo_sum_if_carry_way[amo_way_idx*WRITE_DATA_WIDTH +: WRITE_DATA_WIDTH] =
                       {WRITE_DATA_WIDTH{hit_way_onehot[amo_way_idx]}} & (old_xor_operand ^ (add_bit_propagate << 1));
            assign amo_carry_way[amo_way_idx*WRITE_DATA_WIDTH +: WRITE_DATA_WIDTH] =
                       ({WRITE_DATA_WIDTH{hit_way_onehot[amo_way_idx]}} & (add_span32_generate << 1))
                     | ({WRITE_DATA_WIDTH{hit_way_onehot[amo_way_idx]}} & (add_span32_propagate << 1) & (add_span32_generate << 33));
        end
        if (WAYS < (1 << WAY_WIDTH)) begin : g_amo_no_way
            l1d_amo_alu #(.DATA_WIDTH(WRITE_DATA_WIDTH), .ACCESS_SIZE_WIDTH(ACCESS_SIZE_WIDTH)) u_amo_no_way_alu (
                .amo_operation      (s2_req[REQ_AMO_OPERATION_LSB +: AMO_OPERATION_WIDTH]),
                .access_size (s2_access_size),
                .old_value   ({WRITE_DATA_WIDTH{1'b0}}),
                .operand     (s2_store_data),
                .new_value   (amo_new_no_way)
            );
            assign hit_way_none = ~|hit_way_onehot;
        end else begin : g_amo_all_ways
            assign amo_new_no_way = {WRITE_DATA_WIDTH{1'b0}};
            assign hit_way_none   = 1'b0;
        end
    endgenerate
    reg  [WRITE_DATA_WIDTH-1:0] amo_new_hit_way;
    reg  [WRITE_DATA_WIDTH-1:0] amo_xor_hit_way;
    reg  [WRITE_DATA_WIDTH-1:0] amo_sum_if_carry_hit_way;
    reg  [WRITE_DATA_WIDTH-1:0] amo_carry_hit_way;
    integer amo_or_way_idx;
    always @* begin
        amo_new_hit_way          = {WRITE_DATA_WIDTH{hit_way_none}} & amo_new_no_way;
        amo_xor_hit_way          = {WRITE_DATA_WIDTH{1'b0}};
        amo_sum_if_carry_hit_way = {WRITE_DATA_WIDTH{1'b0}};
        amo_carry_hit_way        = {WRITE_DATA_WIDTH{1'b0}};
        for (amo_or_way_idx = 0; amo_or_way_idx < WAYS; amo_or_way_idx = amo_or_way_idx + 1) begin
            amo_new_hit_way          = amo_new_hit_way          | amo_new_way[amo_or_way_idx*WRITE_DATA_WIDTH +: WRITE_DATA_WIDTH];
            amo_xor_hit_way          = amo_xor_hit_way          | amo_xor_way[amo_or_way_idx*WRITE_DATA_WIDTH +: WRITE_DATA_WIDTH];
            amo_sum_if_carry_hit_way = amo_sum_if_carry_hit_way | amo_sum_if_carry_way[amo_or_way_idx*WRITE_DATA_WIDTH +: WRITE_DATA_WIDTH];
            amo_carry_hit_way        = amo_carry_hit_way        | amo_carry_way[amo_or_way_idx*WRITE_DATA_WIDTH +: WRITE_DATA_WIDTH];
        end
    end
    assign amo_new_word = ({WRITE_DATA_WIDTH{amo_is_xor}}        & amo_xor_hit_way)
                   | ({WRITE_DATA_WIDTH{amo_is_swap_or_other}} & s2_store_data)
                   | (~amo_carry_hit_way & ({WRITE_DATA_WIDTH{amo_is_add}} & amo_xor_hit_way))
                   | ( amo_carry_hit_way & ({WRITE_DATA_WIDTH{amo_is_add}} & amo_sum_if_carry_hit_way))
                   | amo_new_hit_way;
    wire [LINE_BYTES*(WRITE_DATA_WIDTH/8)-1:0] amo_lane_sel;
    l1d_amo_lane_sel #(.LINE_BYTES(LINE_BYTES), .WORD_BYTES(WRITE_DATA_WIDTH/8), .OFFSET_WIDTH(OFFSET_WIDTH)) u_amo_lane_sel (
        .byte_en (s2_store_byte_en), .byte_offset (~s2_addr_lane_n), .lane_sel (amo_lane_sel)
    );
    always @(posedge clk) begin : s2_to_s3_proc
        if (rst) s3_amo_valid <= 1'b0;
        else     s3_amo_valid <= s2_live_copy[GRANULES + 1] && s2_hit && s2_is_amo && !ecc_data_scrub;
        s3_line_addr <= s2_line_addr;
        s3_way  <= s2_way;
        s3_old_line  <= s2_used_way_line;
        s3_amo_byte_en   <= s2_store_byte_en;
        s3_amo_lane_sel     <= amo_lane_sel;
        s3_amo_new_word  <= amo_new_word;
    end
    wire train_now;
    wire evict_now;
    wire [LINE_ADDR_WIDTH-1:0] evict_line_addr_now;
    assign train_now      = s2_live_copy[GRANULES + 1] && !s2_tag_blocked && !s2_seat_trained;
    assign s2_train_sent  = train_now;
    assign evict_now      = (s2_refill_install && s2_victim_valid) || (s2_snp && s2_snp_hit && s2_snp_inv) || (s2_maintenance_valid && !s2_token_held && s2_victim_valid);
    assign evict_line_addr_now = s2_snp ? s2_line_addr : s2_victim_line_addr;
    always @(posedge clk) begin : records_proc
        if (rst) begin
            train_valid       <= 1'b0;
            evict_valid       <= 1'b0;
            pf_feedback_valid       <= 1'b0;
            ecc_correctable   <= 1'b0;
            ecc_uncorrectable <= 1'b0;
        end else begin
            train_valid       <= train_now;
            evict_valid       <= evict_now;
            pf_feedback_valid       <= s2_lsu_pf;
            ecc_correctable   <= ecc_data_scrub || ecc_tag_scrub_wr;
            ecc_uncorrectable <= ecc_data_uncorrectable || ecc_tag_uncorrectable;
        end
        train_port      <= s2_port;
        train_pc        <= s2_seat_pc;
        train_addr      <= s2_addr;
        train_triple_offset <= s2_triple_offset;
        train_is_store  <= s2_store;
        train_miss      <= !s2_hit;
        train_pf_hit    <= s2_pf_hit;
        train_no_train  <= s2_is_atomic || !s2_cacheable || (s2_master_id != MASTER_ID_LSU);
        evict_line_addr <= evict_line_addr_now;
        pf_feedback_line_addr <= s2_line_addr;
        pf_feedback_result    <= pf_result;
    end
    reg  snp_rsp_push;
    reg  snp_present;
    reg  snp_dirty;
    reg  snp_from_vc;
    always @* begin
        snp_rsp_push      = 1'b0;
        snp_present   = 1'b0;
        snp_dirty     = 1'b0;
        snp_from_vc   = 1'b0;
        vc_snp_hit        = 1'b0;
        snp_action_valid = 1'b0;
        snp_action_code  = SNP_ACTION_DONE;
        snp_action_wait_id    = {WAIT_ID_WIDTH{1'b0}};
        if (s2_snp) begin
            snp_action_valid = 1'b1;
            if (s2_snp_hit) begin
                snp_rsp_push    = 1'b1;
                snp_present = 1'b1;
                snp_dirty   = s2_snp_hands_data;
            end else if (mshr_hit) begin
                if (mshr_hit_has_data) begin
                    snp_action_code = SNP_ACTION_WAIT_MSHR;
                    snp_action_wait_id   = mshr_hit_entry_id;
                end else begin
                    snp_rsp_push = 1'b1;
                end
            end else if (vc_hit && vc_hit_slot_state == VC_SLOT_VALID) begin
                snp_rsp_push    = 1'b1;
                snp_present = 1'b1;
                snp_dirty   = vc_hit_dirty;
                snp_from_vc = 1'b1;
                vc_snp_hit      = 1'b1;
            end else if (vc_hit && vc_hit_slot_state == VC_SLOT_WB_PEND) begin
                snp_action_code = SNP_ACTION_WAIT_VC;
                snp_action_wait_id   = vc_hit_slot;
            end else if (vc_hit) begin
                snp_action_code = SNP_ACTION_WAIT_MSHR;
                snp_action_wait_id   = mshr_hit_entry_id;
            end else begin
                snp_rsp_push = 1'b1;
            end
        end
    end
    assign snoop_response_valid  = snp_rsp_push;
    assign snoop_response_packet = {snp_present, snp_dirty, s2_line_addr, (snp_from_vc ? vc_hit_line_data : s2_used_way_line)};
    assign vc_insert = (s2_refill_install && s2_victim_valid) || (s2_maintenance_valid && !s2_token_held && s2_victim_valid);
    assign vc_release = s2_refill_install && s2_refill_is_swap && !s2_victim_valid;
endmodule
`default_nettype wire
`endif
