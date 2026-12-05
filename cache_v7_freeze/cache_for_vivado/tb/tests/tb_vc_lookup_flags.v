`timescale 1ns/1ps
`default_nettype none
`include "l1d_defines.vh"
module tb_vc_lookup_flags #(`L1D_PARAMS) ();
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"
`ifdef SEED
    localparam SEED0 = `SEED;
`else
    localparam SEED0 = 1;
`endif
`ifdef NCYC
    localparam N_CYCLES = `NCYC;
`else
    localparam N_CYCLES = 20000;
`endif
    localparam N_SLOTS = VC_SLOTS;
    localparam N_LINES = 6;
    reg clk = 1'b0;
    reg rst = 1'b1;
    always #5 clk = ~clk;
    reg  [LINE_ADDR_WIDTH-1:0] lookup_line_addr_next = {LINE_ADDR_WIDTH{1'b0}};
    reg  [LINE_ADDR_WIDTH-1:0] lookup_line_addr      = {LINE_ADDR_WIDTH{1'b0}};
    reg                    insert_valid = 1'b0;
    reg  [VC_ID_WIDTH-1:0]     insert_slot = {VC_ID_WIDTH{1'b0}};
    reg  [LINE_ADDR_WIDTH-1:0] insert_line_addr = {LINE_ADDR_WIDTH{1'b0}};
    reg  [LINE_WIDTH-1:0]      insert_line_data = {LINE_WIDTH{1'b0}};
    reg                    insert_dirty = 1'b0;
    reg                    insert_shared = 1'b0;
    reg                    insert_as_wbpend = 1'b0;
    reg                    swap_start_valid = 1'b0;
    reg  [VC_ID_WIDTH-1:0]     swap_start_slot = {VC_ID_WIDTH{1'b0}};
    reg                    release_valid = 1'b0;
    reg  [VC_ID_WIDTH-1:0]     release_slot = {VC_ID_WIDTH{1'b0}};
    reg                    snoop_hit_valid = 1'b0;
    reg  [VC_ID_WIDTH-1:0]     snoop_hit_slot = {VC_ID_WIDTH{1'b0}};
    reg                    snoop_invalidate = 1'b0;
    reg                    drain_enable = 1'b0;
    reg                    writeback_req_ready = 1'b0;
    reg                    writeback_done_valid = 1'b0;
    reg  [VC_ID_WIDTH-1:0]     writeback_done_slot_id = {VC_ID_WIDTH{1'b0}};
    wire                   lookup_hit;
    wire [VC_ID_WIDTH-1:0]     lookup_slot;
    wire [2:0]             lookup_slot_state;
    wire                   lookup_hit_valid  = lookup_hit && (lookup_slot_state == VC_SLOT_VALID);
    wire                   lookup_hit_wbpend = lookup_hit && (lookup_slot_state == VC_SLOT_WB_PEND);
    wire                   victim_slot_available;
    wire [VC_ID_WIDTH-1:0]     victim_slot_index;
    wire                   writeback_req_valid;
    wire [N_SLOTS-1:0]     slot_freed_pulses;
    wire                   all_slots_free;
    l1d_victim_cache #(`L1D_PARAMS_PASS) u_vc (
        .clk (clk), .rst (rst),
        .lookup_line_addr_next (lookup_line_addr_next), .lookup_line_addr (lookup_line_addr),
        .lookup_hit (lookup_hit), .lookup_slot (lookup_slot), .lookup_slot_state (lookup_slot_state),
        .lookup_line_data (), .lookup_dirty (), .lookup_shared (),
        .victim_slot_available (victim_slot_available), .victim_slot_index (victim_slot_index),
        .insert_valid (insert_valid), .insert_slot (insert_slot), .insert_line_addr (insert_line_addr),
        .insert_line_data (insert_line_data), .insert_dirty (insert_dirty), .insert_shared (insert_shared),
        .insert_as_writeback_pending (insert_as_wbpend),
        .swap_start_valid (swap_start_valid), .swap_start_slot (swap_start_slot),
        .release_valid (release_valid), .release_slot (release_slot),
        .snoop_hit_valid (snoop_hit_valid), .snoop_hit_slot (snoop_hit_slot), .snoop_invalidate (snoop_invalidate),
        .drain_enable (drain_enable),
        .writeback_req_valid (writeback_req_valid), .writeback_req_ready (writeback_req_ready),
        .writeback_req_line_addr (), .writeback_req_slot_id (), .writeback_req_data (),
        .writeback_done_valid (writeback_done_valid), .writeback_done_slot_id (writeback_done_slot_id),
        .all_slots_free (all_slots_free), .slot_freed_pulses (slot_freed_pulses)
    );
    always @(posedge clk) begin : lookup_register_proc
        lookup_line_addr <= lookup_line_addr_next;
    end
    reg  [LINE_ADDR_WIDTH-1:0] line_table [0:N_LINES-1];
    integer seed;
    integer errors = 0;
    integer cycle_idx;
    integer slot_idx;
    integer line_idx;
    reg  [N_SLOTS-1:0]     reference_match;
    reg                    reference_seen;
    reg  [1:0]             reference_state;
    reg                    reference_valid;
    reg                    reference_wbpend;
    integer                match_count;
    integer corner_insert_forward = 0;
    integer corner_wb_on_lookup = 0;
    integer corner_swap_and_snoop = 0;
    integer corner_release_insert = 0;
    integer corner_multi_match = 0;
    integer count_hit_valid = 0;
    integer count_hit_wbpend = 0;
    integer count_hit_moving = 0;
    reg  [N_SLOTS-1:0]     valid_slots;
    reg  [N_SLOTS-1:0]     moving_slots;
    reg  [N_SLOTS-1:0]     handed_wbpend_slots;
    reg  [N_SLOTS-1:0]     state_valid_before;
    reg  [N_SLOTS-1:0]     match_before;
    integer                pick_tries;
    function integer random_slot_of;
        input [N_SLOTS-1:0] slot_mask;
        input integer       random_value;
        integer start_slot;
        integer try_slot;
        begin
            random_slot_of = -1;
            start_slot = random_value % N_SLOTS;
            for (try_slot = 0; try_slot < N_SLOTS; try_slot = try_slot + 1)
                if ((random_slot_of < 0) && slot_mask[(start_slot + try_slot) % N_SLOTS])
                    random_slot_of = (start_slot + try_slot) % N_SLOTS;
        end
    endfunction
    task build_reference;
        begin
            reference_match = {N_SLOTS{1'b0}};
            reference_seen  = 1'b0;
            reference_state = 2'd0;
            match_count     = 0;
            for (slot_idx = 0; slot_idx < N_SLOTS; slot_idx = slot_idx + 1)
                if ((u_vc.slot_state[slot_idx] != VC_SLOT_FREE[1:0]) && (u_vc.slot_line_addr[slot_idx] == lookup_line_addr)) begin
                    reference_match[slot_idx] = 1'b1;
                    match_count = match_count + 1;
                    if (!reference_seen) begin
                        reference_seen  = 1'b1;
                        reference_state = u_vc.slot_state[slot_idx];
                    end
                end
            reference_valid  = reference_seen && (reference_state == VC_SLOT_VALID[1:0]);
            reference_wbpend = reference_seen && (reference_state == VC_SLOT_WB_PEND[1:0]);
        end
    endtask
    task check_outputs;
        begin
            build_reference;
            if ((lookup_hit_valid !== reference_valid) || (lookup_hit_wbpend !== reference_wbpend)) begin
                errors = errors + 1;
                if (errors < 20)
                    $display("[%0t] ERROR: lookup_hit_valid %b / wbpend %b, reference %b / %b (match %b)",
                             $time, lookup_hit_valid, lookup_hit_wbpend, reference_valid, reference_wbpend, reference_match);
            end
            if ((lookup_hit_valid !== (lookup_hit && (lookup_slot_state == VC_SLOT_VALID))) ||
                (lookup_hit_wbpend !== (lookup_hit && (lookup_slot_state == VC_SLOT_WB_PEND)))) begin
                errors = errors + 1;
                if (errors < 20)
                    $display("[%0t] ERROR: lookup_hit_valid %b / wbpend %b, old form hit %b state %0d",
                             $time, lookup_hit_valid, lookup_hit_wbpend, lookup_hit, lookup_slot_state);
            end
            if (lookup_hit !== reference_seen) begin
                errors = errors + 1;
                if (errors < 20) $display("[%0t] ERROR: lookup_hit %b, reference %b", $time, lookup_hit, reference_seen);
            end
            if (match_count >= 2) corner_multi_match = corner_multi_match + 1;
            if (lookup_hit_valid)  count_hit_valid  = count_hit_valid + 1;
            if (lookup_hit_wbpend) count_hit_wbpend = count_hit_wbpend + 1;
            if (reference_seen && (reference_state == VC_SLOT_MOVING[1:0])) count_hit_moving = count_hit_moving + 1;
            for (slot_idx = 0; slot_idx < N_SLOTS; slot_idx = slot_idx + 1)
                if (state_valid_before[slot_idx] && match_before[slot_idx] && reference_match[slot_idx] &&
                    (u_vc.slot_state[slot_idx] == VC_SLOT_WB_PEND[1:0]))
                    corner_wb_on_lookup = corner_wb_on_lookup + 1;
        end
    endtask
    initial begin : stimulus_proc
        seed = SEED0;
        for (line_idx = 0; line_idx < N_LINES; line_idx = line_idx + 1)
            line_table[line_idx] = {$random(seed), $random(seed)};
        state_valid_before = {N_SLOTS{1'b0}};
        match_before       = {N_SLOTS{1'b0}};
        repeat (4) @(negedge clk);
        rst = 1'b0;
        for (cycle_idx = 0; cycle_idx < N_CYCLES; cycle_idx = cycle_idx + 1) begin
            @(negedge clk);
            check_outputs;
            valid_slots         = {N_SLOTS{1'b0}};
            moving_slots        = {N_SLOTS{1'b0}};
            handed_wbpend_slots = {N_SLOTS{1'b0}};
            for (slot_idx = 0; slot_idx < N_SLOTS; slot_idx = slot_idx + 1) begin
                valid_slots[slot_idx]         = (u_vc.slot_state[slot_idx] == VC_SLOT_VALID[1:0]);
                moving_slots[slot_idx]        = (u_vc.slot_state[slot_idx] == VC_SLOT_MOVING[1:0]);
                handed_wbpend_slots[slot_idx] = (u_vc.slot_state[slot_idx] == VC_SLOT_WB_PEND[1:0]) && u_vc.slot_wb_sent[slot_idx] &&
                                                !(u_vc.wb_active && (u_vc.wb_slot == slot_idx));
            end
            lookup_line_addr_next = line_table[{$random(seed)} % N_LINES];
            swap_start_valid = lookup_hit_valid && (({$random(seed)} % 100) < 40);
            swap_start_slot  = lookup_slot;
            pick_tries = random_slot_of(valid_slots & ~(swap_start_valid ? ({{(N_SLOTS-1){1'b0}}, 1'b1} << swap_start_slot)
                                                                         : {N_SLOTS{1'b0}}), {$random(seed)});
            snoop_hit_valid  = (pick_tries >= 0) && (({$random(seed)} % 100) < (swap_start_valid ? 40 : 15));
            snoop_hit_slot   = (pick_tries >= 0) ? pick_tries : 0;
            snoop_invalidate = {$random(seed)} % 2;
            pick_tries = random_slot_of(moving_slots, {$random(seed)});
            release_valid = (pick_tries >= 0) && (({$random(seed)} % 100) < 30);
            release_slot  = (pick_tries >= 0) ? pick_tries : 0;
            pick_tries = random_slot_of(handed_wbpend_slots, {$random(seed)});
            writeback_done_valid   = (pick_tries >= 0) && (({$random(seed)} % 100) < 30);
            writeback_done_slot_id = (pick_tries >= 0) ? pick_tries : 0;
            drain_enable           = (({$random(seed)} % 100) < 5);
            writeback_req_ready    = {$random(seed)} % 2;
            if (swap_start_valid && snoop_hit_valid) corner_swap_and_snoop = corner_swap_and_snoop + 1;
            #1;
            insert_valid = 1'b0;
            if (release_valid && (({$random(seed)} % 100) < 25)) begin
                insert_valid = 1'b1;
                insert_slot  = release_slot;
            end else begin
                pick_tries = random_slot_of(moving_slots & ~(release_valid ? ({{(N_SLOTS-1){1'b0}}, 1'b1} << release_slot)
                                                                           : {N_SLOTS{1'b0}}), {$random(seed)});
                if ((pick_tries >= 0) && (({$random(seed)} % 100) < 15)) begin
                    insert_valid = 1'b1;
                    insert_slot  = pick_tries;
                end else if (victim_slot_available && (({$random(seed)} % 100) < 45)) begin
                    insert_valid = 1'b1;
                    insert_slot  = victim_slot_index;
                end
            end
            insert_line_addr = ((({$random(seed)} % 100) < 30) ? lookup_line_addr_next : line_table[{$random(seed)} % N_LINES]);
            insert_as_wbpend = (({$random(seed)} % 100) < 15);
            insert_dirty     = insert_as_wbpend || ({$random(seed)} % 2);
            insert_shared    = !insert_dirty && ({$random(seed)} % 2);
            insert_line_data = {16{$random(seed)}};
            if (insert_valid && (insert_line_addr == lookup_line_addr_next)) corner_insert_forward = corner_insert_forward + 1;
            if (insert_valid && release_valid && (insert_slot == release_slot)) corner_release_insert = corner_release_insert + 1;
            for (slot_idx = 0; slot_idx < N_SLOTS; slot_idx = slot_idx + 1) begin
                state_valid_before[slot_idx] = (u_vc.slot_state[slot_idx] == VC_SLOT_VALID[1:0]) &&
                                               !(insert_valid && (insert_slot == slot_idx)) &&
                                               !(swap_start_valid && (swap_start_slot == slot_idx)) &&
                                               !(snoop_hit_valid && (snoop_hit_slot == slot_idx));
                match_before[slot_idx]       = (u_vc.slot_line_addr[slot_idx] == lookup_line_addr_next);
            end
        end
        @(negedge clk);
        check_outputs;
        $display("coverage: hit VALID %0d, hit WBPEND %0d, hit MOVING %0d cycles; corners (a) %0d (b) %0d (c) %0d (d) %0d (e) %0d",
                 count_hit_valid, count_hit_wbpend, count_hit_moving, corner_insert_forward, corner_wb_on_lookup,
                 corner_swap_and_snoop, corner_release_insert, corner_multi_match);
        if (count_hit_valid == 0 || count_hit_wbpend == 0 || corner_insert_forward == 0 || corner_wb_on_lookup == 0 ||
            corner_swap_and_snoop == 0 || corner_release_insert == 0 || corner_multi_match == 0) begin
            errors = errors + 1;
            $display("ERROR: a coverage counter is 0 (no empty pass)");
        end
        if (errors == 0) $display("TEST PASSED: tb_vc_lookup_flags (%0d cycles, seed %0d)", N_CYCLES, SEED0);
        else             $display("TEST FAILED: tb_vc_lookup_flags (%0d errors)", errors);
        $finish;
    end
endmodule
`default_nettype wire
