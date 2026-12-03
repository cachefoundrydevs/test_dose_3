`timescale 1ns/1ps
`default_nettype none
`include "l1d_defines.vh"
module tb_eq_s2_write #(`L1D_PARAMS) ();
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"
    localparam [WRITE_DATA_WIDTH-1:0] SC_FAIL_DATA_WORD = {{(WRITE_DATA_WIDTH-1){1'b0}}, SC_RESULT_FAIL};   // SC result word: 1 = fail, 64 bits
    localparam ALL_WAYS_SYNDROME_WIDTH  = WAYS * GRANULES * DATA_HAMMING_WIDTH;         // all data syndromes, 4*8*7 = 224 bits
    localparam HIT_WAY_SYNDROME_WIDTH = GRANULES * DATA_HAMMING_WIDTH;                // the syndromes of one way, 8*7 = 56 bits
    localparam ALL_WAYS_FIXABLE_WIDTH   = WAYS * GRANULES;                      // "correctable" per way and granule, 32 bits
    localparam ALL_TAG_SYNDROME_WIDTH = WAYS * TAG_HAMMING_WIDTH;                     // all tag syndromes, 4*6 = 24 bits
    localparam S2_WAY_COPIES = GRANULES + 4;                   // 12 (same value in l1d_bank_s1, l1d_bank)
    localparam WAY_COPY_LOAD_WORD     = GRANULES;                       // copy 8: the load word (hit_load_data); copies 0..7: s2_used_way_line granules
    localparam WAY_COPY_ECC      = GRANULES + 1;                   // copy 9: syndromes, fix flags and (CB-6) stored check bits of the hit way
    localparam WAY_COPY_CONTROL     = GRANULES + 2;                   // copy 10: ECC fix / UE decision, write way
    localparam WAY_COPY_AMO      = GRANULES + 3;                   // copy 11: the AMO arms (hit_way_onehot)
    localparam S2_LIVE_COPIES = GRANULES + 2;                  // 10 (same value in l1d_bank_s1, l1d_bank)
    localparam STORED_CHECK_WIDTH = WAYS * GRANULES * (DATA_HAMMING_WIDTH + 1);   // default 256 bits: all ways (same value in l1d_bank_s1, l1d_bank)
    localparam SCRUB_CHECK_WIDTH  = GRANULES * (DATA_HAMMING_WIDTH + 1);          // default 64 bits: one line (same value in l1d_bank_r, l1d_bank)
    reg  clk;
    reg  rst;
    reg  s2_valid;
    reg [1:0] s2_kind;
    reg [SEAT_IDX_WIDTH-1:0] s2_seat;
    reg [REQ_WIDTH-1:0] s2_req;
    reg [MSHR_ID_WIDTH-1:0] s2_mshr_id;
    reg [LINE_ADDR_WIDTH-1:0] s2_line_addr;
    reg  s2_snp_inv;
    reg  s2_hit;
    reg  s2_sc_fail;
    reg  s2_snp_hit;
    reg  s2_snp_hands_data;
    reg [WAY_WIDTH-1:0] s2_way;
    reg [S2_WAY_COPIES*WAYS-1:0] s2_way_onehot_copy;
    reg [LINE_BYTES-1:0] s2_new_byte_sel;
    reg [LINE_BYTES-1:0] s2_keep_byte_sel;
    reg [GRANULES*WAYS-1:0] s2_keep_way_sel;
    reg  s2_token_held;
    reg  s2_refill_is_swap;
    reg  s2_kill;
    reg [KIND_SNOOP:KIND_LSU] s2_kind_onehot_copy;
    reg [S2_LIVE_COPIES-1:0] s2_live_copy;
    reg [WAYS*WRITE_DATA_WIDTH-1:0] s2_load_words;
    reg [WAYS*LINE_WIDTH-1:0] s2_lines;
    reg [WAYS*TAG_WIDTH-1:0] s2_tags;
    reg [LINE_BYTES-1:0] s2_store_byte_en;
    reg [LINE_WIDTH-1:0] s2_store_line_data;
    reg  s2_victim_wb_pend;
    reg  s2_victim_valid;
    reg  s2_victim_dirty;
    reg  s2_victim_shared;
    reg [LINE_ADDR_WIDTH-1:0] s2_victim_line_addr;
    reg [VC_ID_WIDTH-1:0] s2_victim_vc_slot;
    reg  s2_tag_hit;
    reg  s2_pf_hit;
    reg  s2_tag_blocked;
    reg [ALL_WAYS_SYNDROME_WIDTH-1:0] s2_data_syndrome;
    reg [ALL_WAYS_FIXABLE_WIDTH-1:0] s2_data_granule_correctable;
    reg [WAYS-1:0] s2_data_way_correctable;
    reg [WAYS-1:0] s2_data_way_uncorrectable;
    reg [STORED_CHECK_WIDTH-1:0] s2_stored_check;
    reg [ALL_TAG_SYNDROME_WIDTH-1:0] s2_tag_syndrome;
    reg [WAYS-1:0] s2_tag_correctable;
    reg [WAYS-1:0] s2_tag_uncorrectable;
    reg  s2_seat_trained;
    reg [PC_WIDTH-1:0] s2_seat_pc;
    reg [LINE_WIDTH-1:0] s2_install_line_data;
    reg  mshr_hit;
    reg [MSHR_ID_WIDTH-1:0] mshr_hit_entry_id;
    reg  mshr_hit_has_data;
    reg  mshr_can_allocate;
    reg [MSHR_ID_WIDTH-1:0] mshr_allocate_entry_id;
    reg  prefetch_can_allocate;
    reg  vc_hit;
    reg [VC_ID_WIDTH-1:0] vc_hit_slot;
    reg [2:0] vc_hit_slot_state;
    reg [LINE_WIDTH-1:0] vc_hit_line_data;
    reg  vc_hit_dirty;
    reg  nc_can_allocate;
    wire  s2_refill_install;
    wire  gold_s2_refill_install;
    wire  s2_maintenance_valid;
    wire  gold_s2_maintenance_valid;
    wire  s2_line_wr;
    wire  gold_s2_line_wr;
    wire  s2_tag_scrub_wr;
    wire  gold_s2_tag_scrub_wr;
    wire [WAY_WIDTH-1:0] s2_write_way;
    wire [WAY_WIDTH-1:0] gold_s2_write_way;
    wire [WAYS-1:0] s2_write_way_onehot;
    wire [WAYS-1:0] gold_s2_write_way_onehot;
    wire [LINE_WIDTH-1:0] s2_store_or_refill_line;
    wire [LINE_WIDTH-1:0] gold_s2_store_or_refill_line;
    wire [SCRUB_CHECK_WIDTH-1:0] s2_store_or_refill_check;
    wire [LINE_WIDTH-1:0] s2_scrub_line;
    wire [LINE_WIDTH-1:0] gold_s2_scrub_line;
    wire [SCRUB_CHECK_WIDTH-1:0] s2_scrub_check;
    wire [SCRUB_CHECK_WIDTH-1:0] gold_s2_scrub_check;
    wire [GRANULES-1:0] s2_scrub_granule_mask;
    wire [GRANULES-1:0] gold_s2_scrub_granule_mask;
    wire [TAG_WIDTH-1:0] s2_write_tag;
    wire [TAG_WIDTH-1:0] gold_s2_write_tag;
    wire  s2_needs_unique;
    wire  gold_s2_needs_unique;
    wire  s2_is_amo;
    wire  gold_s2_is_amo;
    wire  s2_allocate_is_write;
    wire  gold_s2_allocate_is_write;
    wire  s2_allocate_no_response;
    wire  gold_s2_allocate_no_response;
    wire  s2_allocate_is_pf;
    wire  gold_s2_allocate_is_pf;
    wire [LINE_WIDTH-1:0] s2_line_answer;
    wire [LINE_WIDTH-1:0] gold_s2_line_answer;
    wire  vector_release_valid;
    wire  gold_vector_release_valid;
    wire [VECTOR_SLOT_IDX_WIDTH-1:0] vector_release_slot;
    wire [VECTOR_SLOT_IDX_WIDTH-1:0] gold_vector_release_slot;
    wire [LINE_WIDTH-1:0] s2_used_way_line;
    wire [LINE_WIDTH-1:0] gold_s2_used_way_line;
    wire  s2_action_valid;
    wire  gold_s2_action_valid;
    wire [2:0] s2_action_code;
    wire [2:0] gold_s2_action_code;
    wire [WAIT_ID_WIDTH-1:0] s2_action_wait_id;
    wire [WAIT_ID_WIDTH-1:0] gold_s2_action_wait_id;
    wire  s2_rsp_valid;
    wire  gold_s2_rsp_valid;
    wire [RSP_WIDTH-1:0] s2_rsp_packet;
    wire [RSP_WIDTH-1:0] gold_s2_rsp_packet;
    wire  mshr_allocate;
    wire  gold_mshr_allocate;
    wire  mshr_allocate_swap;
    wire  gold_mshr_allocate_swap;
    wire  vc_swap_start;
    wire  gold_vc_swap_start;
    wire  nc_allocate;
    wire  gold_nc_allocate;
    wire  s2_lr_completed;
    wire  gold_s2_lr_completed;
    wire  s2_sc_completed;
    wire  gold_s2_sc_completed;
    wire  s2_write_completed;
    wire  gold_s2_write_completed;
    wire  s2_amo_read_completed;
    wire  gold_s2_amo_read_completed;
    wire  s2_amo_write_completed;
    wire  gold_s2_amo_write_completed;
    wire  reservation_event_pulse;
    wire  gold_reservation_event_pulse;
    wire  snoop_response_valid;
    wire  gold_snoop_response_valid;
    wire [SNP_RSP_WIDTH-1:0] snoop_response_packet;
    wire [SNP_RSP_WIDTH-1:0] gold_snoop_response_packet;
    wire  snp_action_valid;
    wire  gold_snp_action_valid;
    wire [1:0] snp_action_code;
    wire [1:0] gold_snp_action_code;
    wire [WAIT_ID_WIDTH-1:0] snp_action_wait_id;
    wire [WAIT_ID_WIDTH-1:0] gold_snp_action_wait_id;
    wire  vc_snp_hit;
    wire  gold_vc_snp_hit;
    wire  vc_insert;
    wire  gold_vc_insert;
    wire  vc_release;
    wire  gold_vc_release;
    wire  s3_amo_valid;
    wire  gold_s3_amo_valid;
    wire [LINE_ADDR_WIDTH-1:0] s3_line_addr;
    wire [LINE_ADDR_WIDTH-1:0] gold_s3_line_addr;
    wire [WAY_WIDTH-1:0] s3_way;
    wire [WAY_WIDTH-1:0] gold_s3_way;
    wire [LINE_WIDTH-1:0] s3_old_line;
    wire [LINE_WIDTH-1:0] gold_s3_old_line;
    wire [LINE_BYTES-1:0] s3_amo_byte_en;
    wire [LINE_BYTES-1:0] gold_s3_amo_byte_en;
    wire [OFFSET_WIDTH-1:0] s3_amo_byte_offset;
    wire [OFFSET_WIDTH-1:0] gold_s3_amo_byte_offset;
    wire [WRITE_DATA_WIDTH-1:0] s3_amo_new_word;
    wire [WRITE_DATA_WIDTH-1:0] gold_s3_amo_new_word;
    wire  s2_train_sent;
    wire  gold_s2_train_sent;
    wire  train_valid;
    wire  gold_train_valid;
    wire [PORT_IDX_WIDTH-1:0] train_port;
    wire [PORT_IDX_WIDTH-1:0] gold_train_port;
    wire [PC_WIDTH-1:0] train_pc;
    wire [PC_WIDTH-1:0] gold_train_pc;
    wire [ADDR_WIDTH-1:0] train_addr;
    wire [ADDR_WIDTH-1:0] gold_train_addr;
    wire  train_is_store;
    wire  gold_train_is_store;
    wire  train_miss;
    wire  gold_train_miss;
    wire  train_pf_hit;
    wire  gold_train_pf_hit;
    wire  train_no_train;
    wire  gold_train_no_train;
    wire  evict_valid;
    wire  gold_evict_valid;
    wire [LINE_ADDR_WIDTH-1:0] evict_line_addr;
    wire [LINE_ADDR_WIDTH-1:0] gold_evict_line_addr;
    wire  pf_feedback_valid;
    wire  gold_pf_feedback_valid;
    wire [LINE_ADDR_WIDTH-1:0] pf_feedback_line_addr;
    wire [LINE_ADDR_WIDTH-1:0] gold_pf_feedback_line_addr;
    wire [1:0] pf_feedback_result;
    wire [1:0] gold_pf_feedback_result;
    wire  ecc_correctable;
    wire  gold_ecc_correctable;
    wire  ecc_uncorrectable;
    wire  gold_ecc_uncorrectable;
    l1d_bank_s2 #(`L1D_PARAMS_PASS) u_new (.*);
    l1d_bank_s2_gold #(`L1D_PARAMS_PASS) u_gold (
        .clk(clk),
        .rst(rst),
        .s2_valid(s2_valid),
        .s2_kind(s2_kind),
        .s2_seat(s2_seat),
        .s2_req(s2_req),
        .s2_mshr_id(s2_mshr_id),
        .s2_line_addr(s2_line_addr),
        .s2_snp_inv(s2_snp_inv),
        .s2_hit(s2_hit),
        .s2_sc_fail(s2_sc_fail),
        .s2_snp_hit(s2_snp_hit),
        .s2_snp_hands_data(s2_snp_hands_data),
        .s2_way(s2_way),
        .s2_way_onehot_copy(s2_way_onehot_copy),
        .s2_token_held(s2_token_held),
        .s2_refill_is_swap(s2_refill_is_swap),
        .s2_kill(s2_kill),
        .s2_kind_onehot_copy(s2_kind_onehot_copy),
        .s2_live_copy(s2_live_copy),
        .s2_load_words(s2_load_words),
        .s2_lines(s2_lines),
        .s2_tags(s2_tags),
        .s2_store_byte_en(s2_store_byte_en),
        .s2_store_line_data(s2_store_line_data),
        .s2_victim_wb_pend(s2_victim_wb_pend),
        .s2_victim_valid(s2_victim_valid),
        .s2_victim_dirty(s2_victim_dirty),
        .s2_victim_shared(s2_victim_shared),
        .s2_victim_line_addr(s2_victim_line_addr),
        .s2_victim_vc_slot(s2_victim_vc_slot),
        .s2_tag_hit(s2_tag_hit),
        .s2_pf_hit(s2_pf_hit),
        .s2_tag_blocked(s2_tag_blocked),
        .s2_data_syndrome(s2_data_syndrome),
        .s2_data_granule_correctable(s2_data_granule_correctable),
        .s2_data_way_correctable(s2_data_way_correctable),
        .s2_data_way_uncorrectable(s2_data_way_uncorrectable),
        .s2_stored_check(s2_stored_check),
        .s2_tag_syndrome(s2_tag_syndrome),
        .s2_tag_correctable(s2_tag_correctable),
        .s2_tag_uncorrectable(s2_tag_uncorrectable),
        .s2_seat_trained(s2_seat_trained),
        .s2_seat_pc(s2_seat_pc),
        .s2_install_line_data(s2_install_line_data),
        .mshr_hit(mshr_hit),
        .mshr_hit_entry_id(mshr_hit_entry_id),
        .mshr_hit_has_data(mshr_hit_has_data),
        .mshr_can_allocate(mshr_can_allocate),
        .mshr_allocate_entry_id(mshr_allocate_entry_id),
        .prefetch_can_allocate(prefetch_can_allocate),
        .vc_hit(vc_hit),
        .vc_hit_slot(vc_hit_slot),
        .vc_hit_slot_state(vc_hit_slot_state),
        .vc_hit_line_data(vc_hit_line_data),
        .vc_hit_dirty(vc_hit_dirty),
        .nc_can_allocate(nc_can_allocate),
        .s2_refill_install(gold_s2_refill_install),
        .s2_maintenance_valid(gold_s2_maintenance_valid),
        .s2_line_wr(gold_s2_line_wr),
        .s2_tag_scrub_wr(gold_s2_tag_scrub_wr),
        .s2_write_way(gold_s2_write_way),
        .s2_write_way_onehot(gold_s2_write_way_onehot),
        .s2_store_or_refill_line(gold_s2_store_or_refill_line),
        .s2_scrub_line(gold_s2_scrub_line),
        .s2_scrub_check(gold_s2_scrub_check),
        .s2_scrub_granule_mask(gold_s2_scrub_granule_mask),
        .s2_write_tag(gold_s2_write_tag),
        .s2_needs_unique(gold_s2_needs_unique),
        .s2_is_amo(gold_s2_is_amo),
        .s2_allocate_is_write(gold_s2_allocate_is_write),
        .s2_allocate_no_response(gold_s2_allocate_no_response),
        .s2_allocate_is_pf(gold_s2_allocate_is_pf),
        .s2_line_answer(gold_s2_line_answer),
        .vector_release_valid(gold_vector_release_valid),
        .vector_release_slot(gold_vector_release_slot),
        .s2_used_way_line(gold_s2_used_way_line),
        .s2_action_valid(gold_s2_action_valid),
        .s2_action_code(gold_s2_action_code),
        .s2_action_wait_id(gold_s2_action_wait_id),
        .s2_rsp_valid(gold_s2_rsp_valid),
        .s2_rsp_packet(gold_s2_rsp_packet),
        .mshr_allocate(gold_mshr_allocate),
        .mshr_allocate_swap(gold_mshr_allocate_swap),
        .vc_swap_start(gold_vc_swap_start),
        .nc_allocate(gold_nc_allocate),
        .s2_lr_completed(gold_s2_lr_completed),
        .s2_sc_completed(gold_s2_sc_completed),
        .s2_write_completed(gold_s2_write_completed),
        .s2_amo_read_completed(gold_s2_amo_read_completed),
        .s2_amo_write_completed(gold_s2_amo_write_completed),
        .reservation_event_pulse(gold_reservation_event_pulse),
        .snoop_response_valid(gold_snoop_response_valid),
        .snoop_response_packet(gold_snoop_response_packet),
        .snp_action_valid(gold_snp_action_valid),
        .snp_action_code(gold_snp_action_code),
        .snp_action_wait_id(gold_snp_action_wait_id),
        .vc_snp_hit(gold_vc_snp_hit),
        .vc_insert(gold_vc_insert),
        .vc_release(gold_vc_release),
        .s3_amo_valid(gold_s3_amo_valid),
        .s3_line_addr(gold_s3_line_addr),
        .s3_way(gold_s3_way),
        .s3_old_line(gold_s3_old_line),
        .s3_amo_byte_en(gold_s3_amo_byte_en),
        .s3_amo_byte_offset(gold_s3_amo_byte_offset),
        .s3_amo_new_word(gold_s3_amo_new_word),
        .s2_train_sent(gold_s2_train_sent),
        .train_valid(gold_train_valid),
        .train_port(gold_train_port),
        .train_pc(gold_train_pc),
        .train_addr(gold_train_addr),
        .train_is_store(gold_train_is_store),
        .train_miss(gold_train_miss),
        .train_pf_hit(gold_train_pf_hit),
        .train_no_train(gold_train_no_train),
        .evict_valid(gold_evict_valid),
        .evict_line_addr(gold_evict_line_addr),
        .pf_feedback_valid(gold_pf_feedback_valid),
        .pf_feedback_line_addr(gold_pf_feedback_line_addr),
        .pf_feedback_result(gold_pf_feedback_result),
        .ecc_correctable(gold_ecc_correctable),
        .ecc_uncorrectable(gold_ecc_uncorrectable));
    wire [SCRUB_CHECK_WIDTH-1:0] gold_check;
    wire [TAG_HAMMING_WIDTH:0] s2_write_tag_check;
    wire [TAG_HAMMING_WIDTH:0] gold_tag_check;
    l1d_ecc_enc #(.DATA_WIDTH(TAG_WIDTH), .HAMMING_WIDTH(TAG_HAMMING_WIDTH)) u_tag_enc (.data (gold_s2_write_tag), .check_bits (gold_tag_check));
    genvar gi;
    generate for (gi = 0; gi < GRANULES; gi = gi + 1) begin : g_enc
        l1d_ecc_enc #(.DATA_WIDTH(GRANULE_DATA_WIDTH), .HAMMING_WIDTH(DATA_HAMMING_WIDTH)) u_enc (
            .data (gold_s2_store_or_refill_line[gi*GRANULE_DATA_WIDTH +: GRANULE_DATA_WIDTH]),
            .check_bits (gold_check[gi*(DATA_HAMMING_WIDTH+1) +: DATA_HAMMING_WIDTH+1]));
    end endgenerate
    integer cyc, errors, k, w, g;
    reg live; reg [WAYS-1:0] way1h; reg [LINE_BYTES-1:0] be;
    task randomize_inputs; begin
        rst = {32{$random}};
        s2_valid = {32{$random}};
        s2_kind = {32{$random}};
        s2_seat = {32{$random}};
        s2_req = {32{$random}};
        s2_mshr_id = {32{$random}};
        s2_line_addr = {32{$random}};
        s2_snp_inv = {32{$random}};
        s2_hit = {32{$random}};
        s2_sc_fail = {32{$random}};
        s2_snp_hit = {32{$random}};
        s2_snp_hands_data = {32{$random}};
        s2_way = {32{$random}};
        s2_way_onehot_copy = {32{$random}};
        s2_new_byte_sel = {32{$random}};
        s2_keep_byte_sel = {32{$random}};
        s2_keep_way_sel = {32{$random}};
        s2_token_held = {32{$random}};
        s2_refill_is_swap = {32{$random}};
        s2_kill = {32{$random}};
        s2_kind_onehot_copy = {32{$random}};
        s2_live_copy = {32{$random}};
        s2_load_words = {32{$random}};
        s2_lines = {32{$random}};
        s2_tags = {32{$random}};
        s2_store_byte_en = {32{$random}};
        s2_store_line_data = {32{$random}};
        s2_victim_wb_pend = {32{$random}};
        s2_victim_valid = {32{$random}};
        s2_victim_dirty = {32{$random}};
        s2_victim_shared = {32{$random}};
        s2_victim_line_addr = {32{$random}};
        s2_victim_vc_slot = {32{$random}};
        s2_tag_hit = {32{$random}};
        s2_pf_hit = {32{$random}};
        s2_tag_blocked = {32{$random}};
        s2_data_syndrome = {32{$random}};
        s2_data_granule_correctable = {32{$random}};
        s2_data_way_correctable = {32{$random}};
        s2_data_way_uncorrectable = {32{$random}};
        s2_stored_check = {32{$random}};
        s2_tag_syndrome = {32{$random}};
        s2_tag_correctable = {32{$random}};
        s2_tag_uncorrectable = {32{$random}};
        s2_seat_trained = {32{$random}};
        s2_seat_pc = {32{$random}};
        s2_install_line_data = {32{$random}};
        mshr_hit = {32{$random}};
        mshr_hit_entry_id = {32{$random}};
        mshr_hit_has_data = {32{$random}};
        mshr_can_allocate = {32{$random}};
        mshr_allocate_entry_id = {32{$random}};
        prefetch_can_allocate = {32{$random}};
        vc_hit = {32{$random}};
        vc_hit_slot = {32{$random}};
        vc_hit_slot_state = {32{$random}};
        vc_hit_line_data = {32{$random}};
        vc_hit_dirty = {32{$random}};
        nc_can_allocate = {32{$random}};
        rst = 1'b0;
        live = $random; w = {$random} % WAYS; way1h = {WAYS{1'b0}}; way1h[w] = 1'b1;
        case ({$random} % 4)
          0: be = {LINE_BYTES{1'b1}};
          1: be = {LINE_BYTES{1'b0}};
          2: begin be = {LINE_BYTES{1'b0}}; be[({$random} % 8)*8 +: 8] = 8'hff; end
          default: be = {$random, $random};
        endcase
        s2_store_byte_en = be;
        s2_way_onehot_copy = {S2_WAY_COPIES{way1h}};
        s2_live_copy = {S2_LIVE_COPIES{live}};
        s2_new_byte_sel = {LINE_BYTES{live}} & be;
        s2_keep_byte_sel = {LINE_BYTES{live}} & ~be;
        for (g = 0; g < GRANULES; g = g + 1)
            s2_keep_way_sel[g*WAYS +: WAYS] = way1h & {WAYS{~&be[g*8 +: 8]}};
    end endtask
    initial begin
        errors = 0; clk = 0; rst = 1;
        for (cyc = 0; cyc < 20000; cyc = cyc + 1) begin
            randomize_inputs;
            #1;
            if (s2_store_or_refill_line !== gold_s2_store_or_refill_line) begin errors = errors + 1; if (errors < 5) $display("line mismatch cyc %0d", cyc); end
            if (HAS_ECC != 0 && s2_write_tag_check !== gold_tag_check) begin errors = errors + 1; if (errors < 5) $display("tag check mismatch cyc %0d", cyc); end
            if (HAS_ECC != 0 && s2_store_or_refill_check !== gold_check) begin errors = errors + 1; if (errors < 5) $display("check mismatch cyc %0d", cyc); end
            if (s2_refill_install !== gold_s2_refill_install) begin errors = errors + 1; if (errors < 5) $display("s2_refill_install mismatch cyc %0d", cyc); end
            if (s2_maintenance_valid !== gold_s2_maintenance_valid) begin errors = errors + 1; if (errors < 5) $display("s2_maintenance_valid mismatch cyc %0d", cyc); end
            if (s2_line_wr !== gold_s2_line_wr) begin errors = errors + 1; if (errors < 5) $display("s2_line_wr mismatch cyc %0d", cyc); end
            if (s2_tag_scrub_wr !== gold_s2_tag_scrub_wr) begin errors = errors + 1; if (errors < 5) $display("s2_tag_scrub_wr mismatch cyc %0d", cyc); end
            if (s2_write_way !== gold_s2_write_way) begin errors = errors + 1; if (errors < 5) $display("s2_write_way mismatch cyc %0d", cyc); end
            if (s2_write_way_onehot !== gold_s2_write_way_onehot) begin errors = errors + 1; if (errors < 5) $display("s2_write_way_onehot mismatch cyc %0d", cyc); end
            if (s2_store_or_refill_line !== gold_s2_store_or_refill_line) begin errors = errors + 1; if (errors < 5) $display("s2_store_or_refill_line mismatch cyc %0d", cyc); end
            if (s2_scrub_line !== gold_s2_scrub_line) begin errors = errors + 1; if (errors < 5) $display("s2_scrub_line mismatch cyc %0d", cyc); end
            if (s2_scrub_check !== gold_s2_scrub_check) begin errors = errors + 1; if (errors < 5) $display("s2_scrub_check mismatch cyc %0d", cyc); end
            if (s2_scrub_granule_mask !== gold_s2_scrub_granule_mask) begin errors = errors + 1; if (errors < 5) $display("s2_scrub_granule_mask mismatch cyc %0d", cyc); end
            if (s2_write_tag !== gold_s2_write_tag) begin errors = errors + 1; if (errors < 5) $display("s2_write_tag mismatch cyc %0d", cyc); end
            if (s2_needs_unique !== gold_s2_needs_unique) begin errors = errors + 1; if (errors < 5) $display("s2_needs_unique mismatch cyc %0d", cyc); end
            if (s2_is_amo !== gold_s2_is_amo) begin errors = errors + 1; if (errors < 5) $display("s2_is_amo mismatch cyc %0d", cyc); end
            if (s2_allocate_is_write !== gold_s2_allocate_is_write) begin errors = errors + 1; if (errors < 5) $display("s2_allocate_is_write mismatch cyc %0d", cyc); end
            if (s2_allocate_no_response !== gold_s2_allocate_no_response) begin errors = errors + 1; if (errors < 5) $display("s2_allocate_no_response mismatch cyc %0d", cyc); end
            if (s2_allocate_is_pf !== gold_s2_allocate_is_pf) begin errors = errors + 1; if (errors < 5) $display("s2_allocate_is_pf mismatch cyc %0d", cyc); end
            if (s2_line_answer !== gold_s2_line_answer) begin errors = errors + 1; if (errors < 5) $display("s2_line_answer mismatch cyc %0d", cyc); end
            if (vector_release_valid !== gold_vector_release_valid) begin errors = errors + 1; if (errors < 5) $display("vector_release_valid mismatch cyc %0d", cyc); end
            if (vector_release_slot !== gold_vector_release_slot) begin errors = errors + 1; if (errors < 5) $display("vector_release_slot mismatch cyc %0d", cyc); end
            if (s2_used_way_line !== gold_s2_used_way_line) begin errors = errors + 1; if (errors < 5) $display("s2_used_way_line mismatch cyc %0d", cyc); end
            if (s2_action_valid !== gold_s2_action_valid) begin errors = errors + 1; if (errors < 5) $display("s2_action_valid mismatch cyc %0d", cyc); end
            if (s2_action_code !== gold_s2_action_code) begin errors = errors + 1; if (errors < 5) $display("s2_action_code mismatch cyc %0d", cyc); end
            if (s2_action_wait_id !== gold_s2_action_wait_id) begin errors = errors + 1; if (errors < 5) $display("s2_action_wait_id mismatch cyc %0d", cyc); end
            if (s2_rsp_valid !== gold_s2_rsp_valid) begin errors = errors + 1; if (errors < 5) $display("s2_rsp_valid mismatch cyc %0d", cyc); end
            if (s2_rsp_packet !== gold_s2_rsp_packet) begin errors = errors + 1; if (errors < 5) $display("s2_rsp_packet mismatch cyc %0d", cyc); end
            if (mshr_allocate !== gold_mshr_allocate) begin errors = errors + 1; if (errors < 5) $display("mshr_allocate mismatch cyc %0d", cyc); end
            if (mshr_allocate_swap !== gold_mshr_allocate_swap) begin errors = errors + 1; if (errors < 5) $display("mshr_allocate_swap mismatch cyc %0d", cyc); end
            if (vc_swap_start !== gold_vc_swap_start) begin errors = errors + 1; if (errors < 5) $display("vc_swap_start mismatch cyc %0d", cyc); end
            if (nc_allocate !== gold_nc_allocate) begin errors = errors + 1; if (errors < 5) $display("nc_allocate mismatch cyc %0d", cyc); end
            if (s2_lr_completed !== gold_s2_lr_completed) begin errors = errors + 1; if (errors < 5) $display("s2_lr_completed mismatch cyc %0d", cyc); end
            if (s2_sc_completed !== gold_s2_sc_completed) begin errors = errors + 1; if (errors < 5) $display("s2_sc_completed mismatch cyc %0d", cyc); end
            if (s2_write_completed !== gold_s2_write_completed) begin errors = errors + 1; if (errors < 5) $display("s2_write_completed mismatch cyc %0d", cyc); end
            if (s2_amo_read_completed !== gold_s2_amo_read_completed) begin errors = errors + 1; if (errors < 5) $display("s2_amo_read_completed mismatch cyc %0d", cyc); end
            if (s2_amo_write_completed !== gold_s2_amo_write_completed) begin errors = errors + 1; if (errors < 5) $display("s2_amo_write_completed mismatch cyc %0d", cyc); end
            if (reservation_event_pulse !== gold_reservation_event_pulse) begin errors = errors + 1; if (errors < 5) $display("reservation_event_pulse mismatch cyc %0d", cyc); end
            if (snoop_response_valid !== gold_snoop_response_valid) begin errors = errors + 1; if (errors < 5) $display("snoop_response_valid mismatch cyc %0d", cyc); end
            if (snoop_response_packet !== gold_snoop_response_packet) begin errors = errors + 1; if (errors < 5) $display("snoop_response_packet mismatch cyc %0d", cyc); end
            if (snp_action_valid !== gold_snp_action_valid) begin errors = errors + 1; if (errors < 5) $display("snp_action_valid mismatch cyc %0d", cyc); end
            if (snp_action_code !== gold_snp_action_code) begin errors = errors + 1; if (errors < 5) $display("snp_action_code mismatch cyc %0d", cyc); end
            if (snp_action_wait_id !== gold_snp_action_wait_id) begin errors = errors + 1; if (errors < 5) $display("snp_action_wait_id mismatch cyc %0d", cyc); end
            if (vc_snp_hit !== gold_vc_snp_hit) begin errors = errors + 1; if (errors < 5) $display("vc_snp_hit mismatch cyc %0d", cyc); end
            if (vc_insert !== gold_vc_insert) begin errors = errors + 1; if (errors < 5) $display("vc_insert mismatch cyc %0d", cyc); end
            if (vc_release !== gold_vc_release) begin errors = errors + 1; if (errors < 5) $display("vc_release mismatch cyc %0d", cyc); end
            if (s3_amo_valid !== gold_s3_amo_valid) begin errors = errors + 1; if (errors < 5) $display("s3_amo_valid mismatch cyc %0d", cyc); end
            if (s3_line_addr !== gold_s3_line_addr) begin errors = errors + 1; if (errors < 5) $display("s3_line_addr mismatch cyc %0d", cyc); end
            if (s3_way !== gold_s3_way) begin errors = errors + 1; if (errors < 5) $display("s3_way mismatch cyc %0d", cyc); end
            if (s3_old_line !== gold_s3_old_line) begin errors = errors + 1; if (errors < 5) $display("s3_old_line mismatch cyc %0d", cyc); end
            if (s3_amo_byte_en !== gold_s3_amo_byte_en) begin errors = errors + 1; if (errors < 5) $display("s3_amo_byte_en mismatch cyc %0d", cyc); end
            if (s3_amo_byte_offset !== gold_s3_amo_byte_offset) begin errors = errors + 1; if (errors < 5) $display("s3_amo_byte_offset mismatch cyc %0d", cyc); end
            if (s3_amo_new_word !== gold_s3_amo_new_word) begin errors = errors + 1; if (errors < 5) $display("s3_amo_new_word mismatch cyc %0d", cyc); end
            if (s2_train_sent !== gold_s2_train_sent) begin errors = errors + 1; if (errors < 5) $display("s2_train_sent mismatch cyc %0d", cyc); end
            if (train_valid !== gold_train_valid) begin errors = errors + 1; if (errors < 5) $display("train_valid mismatch cyc %0d", cyc); end
            if (train_port !== gold_train_port) begin errors = errors + 1; if (errors < 5) $display("train_port mismatch cyc %0d", cyc); end
            if (train_pc !== gold_train_pc) begin errors = errors + 1; if (errors < 5) $display("train_pc mismatch cyc %0d", cyc); end
            if (train_addr !== gold_train_addr) begin errors = errors + 1; if (errors < 5) $display("train_addr mismatch cyc %0d", cyc); end
            if (train_is_store !== gold_train_is_store) begin errors = errors + 1; if (errors < 5) $display("train_is_store mismatch cyc %0d", cyc); end
            if (train_miss !== gold_train_miss) begin errors = errors + 1; if (errors < 5) $display("train_miss mismatch cyc %0d", cyc); end
            if (train_pf_hit !== gold_train_pf_hit) begin errors = errors + 1; if (errors < 5) $display("train_pf_hit mismatch cyc %0d", cyc); end
            if (train_no_train !== gold_train_no_train) begin errors = errors + 1; if (errors < 5) $display("train_no_train mismatch cyc %0d", cyc); end
            if (evict_valid !== gold_evict_valid) begin errors = errors + 1; if (errors < 5) $display("evict_valid mismatch cyc %0d", cyc); end
            if (evict_line_addr !== gold_evict_line_addr) begin errors = errors + 1; if (errors < 5) $display("evict_line_addr mismatch cyc %0d", cyc); end
            if (pf_feedback_valid !== gold_pf_feedback_valid) begin errors = errors + 1; if (errors < 5) $display("pf_feedback_valid mismatch cyc %0d", cyc); end
            if (pf_feedback_line_addr !== gold_pf_feedback_line_addr) begin errors = errors + 1; if (errors < 5) $display("pf_feedback_line_addr mismatch cyc %0d", cyc); end
            if (pf_feedback_result !== gold_pf_feedback_result) begin errors = errors + 1; if (errors < 5) $display("pf_feedback_result mismatch cyc %0d", cyc); end
            if (ecc_correctable !== gold_ecc_correctable) begin errors = errors + 1; if (errors < 5) $display("ecc_correctable mismatch cyc %0d", cyc); end
            if (ecc_uncorrectable !== gold_ecc_uncorrectable) begin errors = errors + 1; if (errors < 5) $display("ecc_uncorrectable mismatch cyc %0d", cyc); end
        end
        $display("cycles 20000, mismatches %0d", errors);
        if (errors == 0) $display("TEST PASSED"); else $display("TEST FAILED");
        $finish;
    end
endmodule
