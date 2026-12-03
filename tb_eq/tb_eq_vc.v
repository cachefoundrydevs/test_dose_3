`timescale 1ns/1ps
`default_nettype none
`include "l1d_defines.vh"
module tb_eq_vc #(`L1D_PARAMS) ();
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"
    localparam SLOTS = VC_SLOTS;
    localparam AGE_GROUPS = 4;     // AGE_GROUPS = 4 groups
    reg  clk;
    reg  rst;
    reg [LINE_ADDR_WIDTH-1:0] lookup_line_addr_next;
    reg [LINE_ADDR_WIDTH-1:0] lookup_line_addr;
    wire  lookup_hit;
    wire  gold_lookup_hit;
    wire [VC_ID_WIDTH-1:0] lookup_slot;
    wire [VC_ID_WIDTH-1:0] gold_lookup_slot;
    wire [2:0] lookup_slot_state;
    wire [2:0] gold_lookup_slot_state;
    wire [LINE_WIDTH-1:0] lookup_line_data;
    wire [LINE_WIDTH-1:0] gold_lookup_line_data;
    wire  lookup_dirty;
    wire  gold_lookup_dirty;
    wire  lookup_shared;
    wire  gold_lookup_shared;
    wire  victim_slot_available;
    wire  gold_victim_slot_available;
    wire [VC_ID_WIDTH-1:0] victim_slot_index;
    wire [VC_ID_WIDTH-1:0] gold_victim_slot_index;
    reg  insert_valid;
    reg [VC_ID_WIDTH-1:0] insert_slot;
    reg [LINE_ADDR_WIDTH-1:0] insert_line_addr;
    reg [LINE_WIDTH-1:0] insert_line_data;
    reg  insert_dirty;
    reg  insert_shared;
    reg  insert_as_writeback_pending;
    reg  swap_start_valid;
    reg [VC_ID_WIDTH-1:0] swap_start_slot;
    reg  release_valid;
    reg [VC_ID_WIDTH-1:0] release_slot;
    reg  snoop_hit_valid;
    reg [VC_ID_WIDTH-1:0] snoop_hit_slot;
    reg  snoop_invalidate;
    reg  drain_enable;
    wire  writeback_req_valid;
    wire  gold_writeback_req_valid;
    reg  writeback_req_ready;
    wire [LINE_ADDR_WIDTH-1:0] writeback_req_line_addr;
    wire [LINE_ADDR_WIDTH-1:0] gold_writeback_req_line_addr;
    wire [VC_ID_WIDTH-1:0] writeback_req_slot_id;
    wire [VC_ID_WIDTH-1:0] gold_writeback_req_slot_id;
    wire [LINE_WIDTH-1:0] writeback_req_data;
    wire [LINE_WIDTH-1:0] gold_writeback_req_data;
    reg  writeback_done_valid;
    reg [VC_ID_WIDTH-1:0] writeback_done_slot_id;
    wire  all_slots_free;
    wire  gold_all_slots_free;
    wire [SLOTS-1:0] slot_freed_pulses;
    wire [SLOTS-1:0] gold_slot_freed_pulses;
    wire [SLOTS-1:0] writeback_pending_mask;
    wire [SLOTS-1:0] gold_writeback_pending_mask;
    wire [SLOTS*LINE_ADDR_WIDTH-1:0] slot_line_addr_flat;
    wire [SLOTS*LINE_ADDR_WIDTH-1:0] gold_slot_line_addr_flat;
    l1d_victim_cache #(`L1D_PARAMS_PASS) u_new (.*);
    l1d_victim_cache_gold #(`L1D_PARAMS_PASS) u_gold (
        .clk(clk),
        .rst(rst),
        .lookup_line_addr_next(lookup_line_addr_next),
        .lookup_line_addr(lookup_line_addr),
        .lookup_hit(gold_lookup_hit),
        .lookup_slot(gold_lookup_slot),
        .lookup_slot_state(gold_lookup_slot_state),
        .lookup_line_data(gold_lookup_line_data),
        .lookup_dirty(gold_lookup_dirty),
        .lookup_shared(gold_lookup_shared),
        .victim_slot_available(gold_victim_slot_available),
        .victim_slot_index(gold_victim_slot_index),
        .insert_valid(insert_valid),
        .insert_slot(insert_slot),
        .insert_line_addr(insert_line_addr),
        .insert_line_data(insert_line_data),
        .insert_dirty(insert_dirty),
        .insert_shared(insert_shared),
        .insert_as_writeback_pending(insert_as_writeback_pending),
        .swap_start_valid(swap_start_valid),
        .swap_start_slot(swap_start_slot),
        .release_valid(release_valid),
        .release_slot(release_slot),
        .snoop_hit_valid(snoop_hit_valid),
        .snoop_hit_slot(snoop_hit_slot),
        .snoop_invalidate(snoop_invalidate),
        .drain_enable(drain_enable),
        .writeback_req_valid(gold_writeback_req_valid),
        .writeback_req_ready(writeback_req_ready),
        .writeback_req_line_addr(gold_writeback_req_line_addr),
        .writeback_req_slot_id(gold_writeback_req_slot_id),
        .writeback_req_data(gold_writeback_req_data),
        .writeback_done_valid(writeback_done_valid),
        .writeback_done_slot_id(writeback_done_slot_id),
        .all_slots_free(gold_all_slots_free),
        .slot_freed_pulses(gold_slot_freed_pulses),
        .writeback_pending_mask(gold_writeback_pending_mask),
        .slot_line_addr_flat(gold_slot_line_addr_flat));
    integer cyc, errors, hits;
    initial begin errors = 0; hits = 0; clk = 0; rst = 1;
        for (cyc = 0; cyc < 100000; cyc = cyc + 1) begin
            lookup_line_addr_next = {32{$random}};
            lookup_line_addr = {32{$random}};
            insert_valid = {32{$random}};
            insert_slot = {32{$random}};
            insert_line_addr = {32{$random}};
            insert_line_data = {32{$random}};
            insert_dirty = {32{$random}};
            insert_shared = {32{$random}};
            insert_as_writeback_pending = {32{$random}};
            swap_start_valid = {32{$random}};
            swap_start_slot = {32{$random}};
            release_valid = {32{$random}};
            release_slot = {32{$random}};
            snoop_hit_valid = {32{$random}};
            snoop_hit_slot = {32{$random}};
            snoop_invalidate = {32{$random}};
            drain_enable = {32{$random}};
            writeback_req_ready = {32{$random}};
            writeback_done_valid = {32{$random}};
            writeback_done_slot_id = {32{$random}};
            lookup_line_addr_next = {$random} % 4; insert_line_addr = {$random} % 4;
            rst = (cyc < 3);
            #1;
            if (!rst && lookup_hit !== gold_lookup_hit) begin errors = errors + 1; if (errors < 5) $display("lookup_hit mismatch cyc %0d", cyc); end
            if (!rst && lookup_slot !== gold_lookup_slot) begin errors = errors + 1; if (errors < 5) $display("lookup_slot mismatch cyc %0d", cyc); end
            if (!rst && lookup_slot_state !== gold_lookup_slot_state) begin errors = errors + 1; if (errors < 5) $display("lookup_slot_state mismatch cyc %0d", cyc); end
            if (!rst && lookup_dirty !== gold_lookup_dirty) begin errors = errors + 1; if (errors < 5) $display("lookup_dirty mismatch cyc %0d", cyc); end
            if (!rst && lookup_shared !== gold_lookup_shared) begin errors = errors + 1; if (errors < 5) $display("lookup_shared mismatch cyc %0d", cyc); end
            if (!rst && victim_slot_available !== gold_victim_slot_available) begin errors = errors + 1; if (errors < 5) $display("victim_slot_available mismatch cyc %0d", cyc); end
            if (!rst && victim_slot_index !== gold_victim_slot_index) begin errors = errors + 1; if (errors < 5) $display("victim_slot_index mismatch cyc %0d", cyc); end
            if (!rst && writeback_req_valid !== gold_writeback_req_valid) begin errors = errors + 1; if (errors < 5) $display("writeback_req_valid mismatch cyc %0d", cyc); end
            if (!rst && writeback_req_line_addr !== gold_writeback_req_line_addr) begin errors = errors + 1; if (errors < 5) $display("writeback_req_line_addr mismatch cyc %0d", cyc); end
            if (!rst && writeback_req_slot_id !== gold_writeback_req_slot_id) begin errors = errors + 1; if (errors < 5) $display("writeback_req_slot_id mismatch cyc %0d", cyc); end
            if (!rst && writeback_req_data !== gold_writeback_req_data) begin errors = errors + 1; if (errors < 5) $display("writeback_req_data mismatch cyc %0d", cyc); end
            if (!rst && all_slots_free !== gold_all_slots_free) begin errors = errors + 1; if (errors < 5) $display("all_slots_free mismatch cyc %0d", cyc); end
            if (!rst && slot_freed_pulses !== gold_slot_freed_pulses) begin errors = errors + 1; if (errors < 5) $display("slot_freed_pulses mismatch cyc %0d", cyc); end
            if (!rst && writeback_pending_mask !== gold_writeback_pending_mask) begin errors = errors + 1; if (errors < 5) $display("writeback_pending_mask mismatch cyc %0d", cyc); end
            if (!rst && slot_line_addr_flat !== gold_slot_line_addr_flat) begin errors = errors + 1; if (errors < 5) $display("slot_line_addr_flat mismatch cyc %0d", cyc); end
            if (!rst && lookup_hit && lookup_line_data !== gold_lookup_line_data) begin errors = errors + 1; if (errors < 5) $display("line mismatch cyc %0d", cyc); end
            if (!rst && lookup_hit) hits = hits + 1;
            #1 clk = 1; #1 clk = 0;
        end
        $display("cycles 100000, hits %0d, mismatches %0d", hits, errors);
        if (errors == 0 && hits > 100) $display("TEST PASSED"); else $display("TEST FAILED");
        $finish;
    end
endmodule
