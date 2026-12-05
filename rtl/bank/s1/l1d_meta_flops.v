`ifndef L1D_META_FLOPS_V
`define L1D_META_FLOPS_V
`default_nettype none
`include "l1d_defines.vh"
module l1d_meta_flops #(
    parameter SETS    = 64,
    parameter WAYS    = 4,
    parameter INDEX_WIDTH = $clog2(SETS),
    parameter WAY_WIDTH   = $clog2(WAYS),
    parameter PLRU_NODES      = WAYS - 1,
    parameter READ_ONEHOT  = 0,
    parameter WRITE_ONEHOT = 0,
    parameter PLRU_ONEHOT  = 0,
    parameter WRITE_BEHIND = 0
) (
    input  wire               clk,
    input  wire               rst,
    input  wire [INDEX_WIDTH-1:0] read_set,
    input  wire [INDEX_WIDTH-1:0] read_set_next,
    output wire [2*WAYS-1:0]  read_way_states_flat,
    output wire [WAYS-1:0]    read_way_valid,
    output wire [PLRU_NODES-1:0]      read_plru_bits,
    output wire [WAYS-1:0]    read_pf_bits,
    output wire [WAYS-1:0]    read_first_invalid_onehot,
    output wire               read_any_invalid,
    input  wire               state_write_enable,
    input  wire [INDEX_WIDTH-1:0] state_write_set,
    input  wire [WAY_WIDTH-1:0]   state_write_way,
    input  wire [1:0]         state_write_value,
    input  wire [WAYS-1:0]    state_write_way_enable,
    input  wire [2*WAYS-1:0]  state_write_way_value,
    input  wire               plru_write_enable,
    input  wire [INDEX_WIDTH-1:0] plru_write_set,
    input  wire [PLRU_NODES-1:0]      plru_write_value,
    input  wire [WAYS-1:0]    plru_write_way_enable,
    input  wire [WAYS*PLRU_NODES-1:0] plru_write_way_value,
    input  wire               pf_write_enable,
    input  wire [INDEX_WIDTH-1:0] pf_write_set,
    input  wire [WAY_WIDTH-1:0]   pf_write_way,
    input  wire               pf_write_value,
    input  wire [WAYS-1:0]    pf_write_way_enable
);
    reg [2*WAYS-1:0] states [0:SETS-1];
    reg [PLRU_NODES-1:0]     plru   [0:SETS-1];
    reg [WAYS-1:0]   pf_bit [0:SETS-1];
    reg [2*WAYS-1:0]  states_held [0:SETS-1];
    reg [PLRU_NODES-1:0]      plru_held   [0:SETS-1];
    reg [WAYS-1:0]    pf_held     [0:SETS-1];
    reg [INDEX_WIDTH-1:0] pend_state_set;
    reg [WAYS-1:0]    pend_state_en;
    reg [2*WAYS-1:0]  pend_state_value;
    reg [INDEX_WIDTH-1:0] pend_plru_set;
    reg [WAYS-1:0]    pend_plru_en;
    reg [WAYS*PLRU_NODES-1:0] pend_plru_way_value;
    reg [INDEX_WIDTH-1:0] pend_pf_set;
    reg [WAYS-1:0]    pend_pf_en;
    reg               pend_pf_value;
    reg [PLRU_NODES-1:0]      pend_plru_bits;
    integer           effective_set_idx;
    integer           effective_way_idx;
    integer set_idx;
    integer write_way_idx;
    wire [SETS-1:0] read_set_onehot;
    wire [SETS-1:0] state_write_set_onehot;
    wire [SETS-1:0] plru_write_set_onehot;
    wire [SETS-1:0] pf_write_set_onehot;
    wire [SETS-1:0] pend_state_set_onehot;
    wire [SETS-1:0] pend_plru_set_onehot;
    wire [SETS-1:0] pend_pf_set_onehot;
    genvar decode_set_idx;
    generate
        for (decode_set_idx = 0; decode_set_idx < SETS; decode_set_idx = decode_set_idx + 1) begin : g_set_decode
            assign read_set_onehot[decode_set_idx]        = (read_set == decode_set_idx);
            assign state_write_set_onehot[decode_set_idx] = (state_write_set == decode_set_idx);
            assign plru_write_set_onehot[decode_set_idx]  = (plru_write_set == decode_set_idx);
            assign pf_write_set_onehot[decode_set_idx]    = (pf_write_set == decode_set_idx);
            assign pend_state_set_onehot[decode_set_idx]  = (pend_state_set == decode_set_idx);
            assign pend_plru_set_onehot[decode_set_idx]   = (pend_plru_set == decode_set_idx);
            assign pend_pf_set_onehot[decode_set_idx]     = (pend_pf_set == decode_set_idx);
        end
    endgenerate
    function [WAYS-1:0] find_first_invalid;
        input [WAYS-1:0] valid_bits;
        integer scan_way_idx;
        reg     invalid_found;
        begin
            find_first_invalid = {WAYS{1'b0}};
            invalid_found        = 1'b0;
            for (scan_way_idx = 0; scan_way_idx < WAYS; scan_way_idx = scan_way_idx + 1) begin
                find_first_invalid[scan_way_idx] = !valid_bits[scan_way_idx] && !invalid_found;
                invalid_found            = invalid_found || !valid_bits[scan_way_idx];
            end
        end
    endfunction
    generate
    if (WRITE_BEHIND == 0) begin : g_write_direct
    always @(posedge clk) begin : meta_write_proc
        if (rst) begin
            for (set_idx = 0; set_idx < SETS; set_idx = set_idx + 1) begin
                states[set_idx] <= {2*WAYS{1'b0}};
                plru[set_idx]   <= {PLRU_NODES{1'b0}};
                pf_bit[set_idx] <= {WAYS{1'b0}};
            end
        end else if (WRITE_ONEHOT != 0) begin
            for (set_idx = 0; set_idx < SETS; set_idx = set_idx + 1) begin
                for (write_way_idx = 0; write_way_idx < WAYS; write_way_idx = write_way_idx + 1) begin
                    if (state_write_set_onehot[set_idx] && state_write_way_enable[write_way_idx])
                        states[set_idx][2*write_way_idx +: 2] <= state_write_way_value[2*write_way_idx +: 2];
                    if (pf_write_set_onehot[set_idx] && pf_write_way_enable[write_way_idx])
                        pf_bit[set_idx][write_way_idx] <= pf_write_value;
                end
                if (PLRU_ONEHOT != 0) begin
                    for (write_way_idx = 0; write_way_idx < WAYS; write_way_idx = write_way_idx + 1)
                        if (plru_write_set_onehot[set_idx] && plru_write_way_enable[write_way_idx])
                            plru[set_idx] <= plru_write_way_value[write_way_idx*PLRU_NODES +: PLRU_NODES];
                end else if (plru_write_enable && plru_write_set_onehot[set_idx])
                    plru[set_idx] <= plru_write_value;
            end
        end else begin
            if (state_write_enable)
                states[state_write_set][2*state_write_way +: 2] <= state_write_value;
            if (plru_write_enable)
                plru[plru_write_set] <= plru_write_value;
            if (pf_write_enable)
                pf_bit[pf_write_set][pf_write_way] <= pf_write_value;
        end
    end
    end else begin : g_write_behind
    always @* begin : pend_plru_pick_proc
        pend_plru_bits = {PLRU_NODES{1'b0}};
        for (effective_way_idx = 0; effective_way_idx < WAYS; effective_way_idx = effective_way_idx + 1)
            if (pend_plru_en[effective_way_idx])
                pend_plru_bits = pend_plru_way_value[effective_way_idx*PLRU_NODES +: PLRU_NODES];
    end
    always @* begin : effective_proc
        for (effective_set_idx = 0; effective_set_idx < SETS; effective_set_idx = effective_set_idx + 1) begin
            states[effective_set_idx] = states_held[effective_set_idx];
            plru[effective_set_idx]   = plru_held[effective_set_idx];
            pf_bit[effective_set_idx] = pf_held[effective_set_idx];
            for (effective_way_idx = 0; effective_way_idx < WAYS; effective_way_idx = effective_way_idx + 1) begin
                if (pend_state_set_onehot[effective_set_idx] && pend_state_en[effective_way_idx])
                    states[effective_set_idx][2*effective_way_idx +: 2] = pend_state_value[2*effective_way_idx +: 2];
                if (pend_pf_set_onehot[effective_set_idx] && pend_pf_en[effective_way_idx])
                    pf_bit[effective_set_idx][effective_way_idx] = pend_pf_value;
            end
            if (pend_plru_set_onehot[effective_set_idx] && (|pend_plru_en))
                plru[effective_set_idx] = pend_plru_bits;
        end
    end
    always @(posedge clk) begin : meta_held_write_proc
        if (rst) begin
            for (set_idx = 0; set_idx < SETS; set_idx = set_idx + 1) begin
                states_held[set_idx] <= {2*WAYS{1'b0}};
                plru_held[set_idx]   <= {PLRU_NODES{1'b0}};
                pf_held[set_idx]     <= {WAYS{1'b0}};
            end
            pend_state_en <= {WAYS{1'b0}};
            pend_plru_en  <= {WAYS{1'b0}};
            pend_pf_en    <= {WAYS{1'b0}};
        end else begin
            for (set_idx = 0; set_idx < SETS; set_idx = set_idx + 1) begin
                states_held[set_idx] <= states[set_idx];
                plru_held[set_idx]   <= plru[set_idx];
                pf_held[set_idx]     <= pf_bit[set_idx];
            end
            pend_state_set <= state_write_set;
            pend_state_en  <= state_write_way_enable;
            pend_state_value <= state_write_way_value;
            pend_plru_set  <= plru_write_set;
            pend_plru_en   <= plru_write_way_enable;
            pend_plru_way_value <= plru_write_way_value;
            pend_pf_set    <= pf_write_set;
            pend_pf_en     <= pf_write_way_enable;
            pend_pf_value    <= pf_write_value;
        end
    end
    end
    endgenerate
    generate
        if (WRITE_BEHIND == 3) begin : g_read_early
            reg [2*WAYS-1:0]       early_states_next;
            reg [PLRU_NODES-1:0]   early_plru_next;
            reg [WAYS-1:0]         early_pf_next;
            reg [2*WAYS-1:0]       early_states_q;
            reg [PLRU_NODES-1:0]   early_plru_q;
            reg [WAYS-1:0]         early_pf_q;
            reg [WAYS-1:0]         early_valid_q;
            reg [WAYS-1:0]         early_state_fwd_q;
            reg                    early_plru_fwd_q;
            reg [WAYS-1:0]         early_pf_fwd_q;
            integer valid_way_idx;
            integer next_set_idx;
            always @* begin : early_read_proc
                early_states_next = {2*WAYS{1'b0}};
                early_plru_next   = {PLRU_NODES{1'b0}};
                early_pf_next     = {WAYS{1'b0}};
                for (next_set_idx = 0; next_set_idx < SETS; next_set_idx = next_set_idx + 1) begin
                    early_states_next = early_states_next | ({2*WAYS{read_set_next == next_set_idx}}   & states[next_set_idx]);
                    early_plru_next   = early_plru_next   | ({PLRU_NODES{read_set_next == next_set_idx}} & plru[next_set_idx]);
                    early_pf_next     = early_pf_next     | ({WAYS{read_set_next == next_set_idx}}     & pf_bit[next_set_idx]);
                end
            end
            always @(posedge clk) begin : early_read_reg_proc
                if (rst) begin
                    early_states_q <= {2*WAYS{1'b0}};
                    early_plru_q   <= {PLRU_NODES{1'b0}};
                    early_pf_q     <= {WAYS{1'b0}};
                    early_valid_q  <= {WAYS{1'b0}};
                    early_state_fwd_q <= {WAYS{1'b0}};
                    early_plru_fwd_q  <= 1'b0;
                    early_pf_fwd_q    <= {WAYS{1'b0}};
                end else begin
                    early_states_q <= early_states_next;
                    early_plru_q   <= early_plru_next;
                    early_pf_q     <= early_pf_next;
                    for (valid_way_idx = 0; valid_way_idx < WAYS; valid_way_idx = valid_way_idx + 1)
                        early_valid_q[valid_way_idx] <= |early_states_next[2*valid_way_idx +: 2];
                    early_state_fwd_q <= {WAYS{state_write_set == read_set_next}} & state_write_way_enable;
                    early_plru_fwd_q  <= (plru_write_set == read_set_next) && (|plru_write_way_enable);
                    early_pf_fwd_q    <= {WAYS{pf_write_set == read_set_next}} & pf_write_way_enable;
                end
            end
            genvar early_way_idx;
            for (early_way_idx = 0; early_way_idx < WAYS; early_way_idx = early_way_idx + 1) begin : g_early_forward
                assign read_way_states_flat[2*early_way_idx +: 2] = early_state_fwd_q[early_way_idx] ? pend_state_value[2*early_way_idx +: 2] :
                                                                                                        early_states_q[2*early_way_idx +: 2];
                assign read_way_valid[early_way_idx] = early_state_fwd_q[early_way_idx] ? (|pend_state_value[2*early_way_idx +: 2]) :
                                                                                           early_valid_q[early_way_idx];
                assign read_pf_bits[early_way_idx]   = early_pf_fwd_q[early_way_idx] ? pend_pf_value : early_pf_q[early_way_idx];
            end
            assign read_plru_bits   = early_plru_fwd_q ? pend_plru_bits : early_plru_q;
            assign read_first_invalid_onehot   = find_first_invalid(read_way_valid);
            assign read_any_invalid = !(&read_way_valid);
        end else if (WRITE_BEHIND == 1) begin : g_read_behind
            reg [2*WAYS-1:0] held_states_or;
            reg [WAYS-1:0]   held_valid_or;
            reg [PLRU_NODES-1:0]     held_plru_or;
            reg [WAYS-1:0]   held_pf_or;
            integer held_set_idx;
            integer held_way_idx;
            always @* begin
                held_states_or = {2*WAYS{1'b0}};
                held_valid_or  = {WAYS{1'b0}};
                held_plru_or   = {PLRU_NODES{1'b0}};
                held_pf_or     = {WAYS{1'b0}};
                for (held_set_idx = 0; held_set_idx < SETS; held_set_idx = held_set_idx + 1) begin
                    held_states_or = held_states_or | ({2*WAYS{read_set_onehot[held_set_idx]}} & states_held[held_set_idx]);
                    held_plru_or   = held_plru_or   | ({PLRU_NODES{read_set_onehot[held_set_idx]}}     & plru_held[held_set_idx]);
                    held_pf_or     = held_pf_or     | ({WAYS{read_set_onehot[held_set_idx]}}   & pf_held[held_set_idx]);
                    for (held_way_idx = 0; held_way_idx < WAYS; held_way_idx = held_way_idx + 1)
                        held_valid_or[held_way_idx] = held_valid_or[held_way_idx] | (read_set_onehot[held_set_idx] & (|states_held[held_set_idx][2*held_way_idx +: 2]));
                end
            end
            wire pend_state_here;
            wire pend_plru_here;
            wire pend_pf_here;
            assign pend_state_here = (pend_state_set == read_set);
            assign pend_plru_here  = (pend_plru_set == read_set) && (|pend_plru_en);
            assign pend_pf_here    = (pend_pf_set == read_set);
            genvar forward_way_idx;
            for (forward_way_idx = 0; forward_way_idx < WAYS; forward_way_idx = forward_way_idx + 1) begin : g_forward
                assign read_way_states_flat[2*forward_way_idx +: 2] = (pend_state_here && pend_state_en[forward_way_idx]) ? pend_state_value[2*forward_way_idx +: 2] :
                                                                                                  held_states_or[2*forward_way_idx +: 2];
                assign read_way_valid[forward_way_idx]  = (pend_state_here && pend_state_en[forward_way_idx]) ? (|pend_state_value[2*forward_way_idx +: 2]) :
                                                                                      held_valid_or[forward_way_idx];
                assign read_pf_bits[forward_way_idx]    = (pend_pf_here && pend_pf_en[forward_way_idx]) ? pend_pf_value : held_pf_or[forward_way_idx];
            end
            assign read_plru_bits   = pend_plru_here ? pend_plru_bits : held_plru_or;
            assign read_first_invalid_onehot   = find_first_invalid(read_way_valid);
            assign read_any_invalid = !(&read_way_valid);
        end else if (READ_ONEHOT != 0) begin : g_read_onehot
            reg [2*WAYS-1:0] read_states_or;
            reg [WAYS-1:0]   read_valid_or;
            reg [PLRU_NODES-1:0]     read_plru_or;
            reg [WAYS-1:0]   read_pf_or;
            reg [WAYS-1:0]   read_first_invalid_or;
            reg              read_any_invalid_or;
            reg [WAYS-1:0]   set_valid_bits;
            integer read_set_idx;
            integer read_way_idx;
            always @* begin
                read_states_or = {2*WAYS{1'b0}};
                read_valid_or  = {WAYS{1'b0}};
                read_plru_or   = {PLRU_NODES{1'b0}};
                read_pf_or     = {WAYS{1'b0}};
                read_first_invalid_or   = {WAYS{1'b0}};
                read_any_invalid_or = 1'b0;
                set_valid_bits      = {WAYS{1'b0}};
                for (read_set_idx = 0; read_set_idx < SETS; read_set_idx = read_set_idx + 1) begin
                    for (read_way_idx = 0; read_way_idx < WAYS; read_way_idx = read_way_idx + 1)
                        set_valid_bits[read_way_idx] = |states[read_set_idx][2*read_way_idx +: 2];
                    read_first_invalid_or   = read_first_invalid_or   | ({WAYS{read_set_onehot[read_set_idx]}} & find_first_invalid(set_valid_bits));
                    read_any_invalid_or = read_any_invalid_or | (read_set_onehot[read_set_idx] & !(&set_valid_bits));
                    read_states_or = read_states_or | ({2*WAYS{read_set_onehot[read_set_idx]}} & states[read_set_idx]);
                    read_plru_or   = read_plru_or   | ({PLRU_NODES{read_set_onehot[read_set_idx]}}     & plru[read_set_idx]);
                    read_pf_or     = read_pf_or     | ({WAYS{read_set_onehot[read_set_idx]}}   & pf_bit[read_set_idx]);
                    for (read_way_idx = 0; read_way_idx < WAYS; read_way_idx = read_way_idx + 1)
                        read_valid_or[read_way_idx] = read_valid_or[read_way_idx] | (read_set_onehot[read_set_idx] & (|states[read_set_idx][2*read_way_idx +: 2]));
                end
            end
            assign read_way_states_flat = read_states_or;
            assign read_way_valid       = read_valid_or;
            assign read_plru_bits       = read_plru_or;
            assign read_pf_bits         = read_pf_or;
            assign read_first_invalid_onehot       = read_first_invalid_or;
            assign read_any_invalid     = read_any_invalid_or;
        end else begin : g_read_binary
            genvar valid_way_idx;
            assign read_way_states_flat = states[read_set];
            assign read_plru_bits       = plru[read_set];
            assign read_pf_bits         = pf_bit[read_set];
            for (valid_way_idx = 0; valid_way_idx < WAYS; valid_way_idx = valid_way_idx + 1) begin : g_way_valid
                assign read_way_valid[valid_way_idx] = |read_way_states_flat[2*valid_way_idx +: 2];
            end
            assign read_first_invalid_onehot   = find_first_invalid(read_way_valid);
            assign read_any_invalid = !(&read_way_valid);
        end
    endgenerate
endmodule
`default_nettype wire
`endif
