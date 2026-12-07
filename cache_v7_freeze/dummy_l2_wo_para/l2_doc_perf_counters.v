`ifndef L2_DOC_PERF_COUNTERS_V
`define L2_DOC_PERF_COUNTERS_V
`default_nettype none
module l2_doc_perf_counters #(
    parameter STOP_AFTER_LOADS  = 0
) (
    input  wire                        clk,
    input  wire                        rst,
    input  wire                        valid_cpu,
    input  wire                        rd_wr_cpu,
    input  wire [2:0]                  idx_from_cpu,
    input  wire                        answer_valid,
    input  wire                        answer_is_write_ack,
    input  wire [2:0]                  answer_idx,
    input  wire [3:0]                        request_valid,
    input  wire [3:0]                        request_ready,
    input  wire [2351:0]                     request_packet,
    input  wire [3:0]                        request_nc,
    input  wire [3:0]                        response_valid,
    input  wire [3:0]                        response_ready,
    input  wire [2087:0]                     response_data,
    input  wire [3:0]                  pf_train_valid,
    input  wire [3:0]                  pf_hint_taken,
    output reg  [31:0]                 run_cycles,
    output reg  [31:0]                 loads_sent,
    output reg  [31:0]                 stores_sent,
    output reg  [31:0]                 loads_done,
    output reg  [31:0]                 stores_done,
    output reg  [31:0]                 loads_fast,
    output reg  [31:0]                 loads_slow,
    output reg  [31:0]                 load_latency_sum,
    output reg  [31:0]                 load_latency_max,
    output reg  [31:0]                 l2_reads,
    output reg  [31:0]                 l2_writes,
    output reg  [31:0]                 l2_nc_reads,
    output reg  [31:0]                 l2_lat_count,
    output reg  [31:0]                 l2_lat_min,
    output reg  [31:0]                 l2_lat_max,
    output reg  [31:0]                 l2_lat_sum,
    output reg  [31:0]                 pf_train_records,
    output reg  [31:0]                 pf_hints_taken,
    output reg                         frozen
);
    reg  [31:0]            cycle_count;
    reg  [31:0]            request_cycle [0:7];
    reg                    started;
    reg  [31:0]            first_request_cycle;
    reg  [31:0]            l2_request_cycle [0:255];
    reg  [255:0]           l2_request_line_read;
    reg  [31:0]            train_bits;
    reg  [31:0]            hint_bits;
    wire [31:0]            answer_age;
    reg                    request_is_write;
    reg  [5:0]             response_trid;
    reg  [31:0]            l2_age;
    reg  [31:0]            l2_reads_add;
    reg  [31:0]            l2_writes_add;
    reg  [31:0]            l2_nc_reads_add;
    reg  [31:0]            l2_lat_count_add;
    reg  [31:0]            l2_lat_sum_add;
    reg  [31:0]            l2_lat_min_next;
    reg  [31:0]            l2_lat_max_next;
    integer                port_idx;
    integer                request_port_idx;
    integer                bank_idx;
    integer                clear_idx;
    integer                trid_idx;
    always @* begin : activity_count_proc
        train_bits = {32{1'b0}};
        hint_bits  = {32{1'b0}};
        for (bank_idx = 0; bank_idx < 4; bank_idx = bank_idx + 1) begin
            train_bits = train_bits + pf_train_valid[bank_idx];
            hint_bits  = hint_bits  + pf_hint_taken[bank_idx];
        end
    end
    assign answer_age            = cycle_count - request_cycle[answer_idx];
    always @* begin : port_sum_proc
        l2_reads_add     = {32{1'b0}};
        l2_writes_add    = {32{1'b0}};
        l2_nc_reads_add  = {32{1'b0}};
        l2_lat_count_add = {32{1'b0}};
        l2_lat_sum_add   = {32{1'b0}};
        l2_lat_min_next  = l2_lat_min;
        l2_lat_max_next  = l2_lat_max;
        request_is_write = 1'b0;
        response_trid    = {6{1'b0}};
        l2_age           = {32{1'b0}};
        for (port_idx = 0; port_idx < 4; port_idx = port_idx + 1) begin
            request_is_write = request_packet[port_idx*588 + 523];
            if (request_valid[port_idx] && request_ready[port_idx]) begin
                if (request_is_write) begin
                    l2_writes_add = l2_writes_add + 1'b1;
                end else if (request_nc[port_idx]) begin
                    l2_nc_reads_add = l2_nc_reads_add + 1'b1;
                end else begin
                    l2_reads_add = l2_reads_add + 1'b1;
                end
            end
            response_trid = response_data[port_idx*522 + 514 +: 6];
            l2_age        = cycle_count - l2_request_cycle[port_idx*64 + response_trid];
            if (response_valid[port_idx] && response_ready[port_idx]
                && l2_request_line_read[port_idx*64 + response_trid]) begin
                l2_lat_count_add = l2_lat_count_add + 1'b1;
                l2_lat_sum_add   = l2_lat_sum_add + l2_age;
                if (l2_age < l2_lat_min_next) begin
                    l2_lat_min_next = l2_age;
                end
                if (l2_age > l2_lat_max_next) begin
                    l2_lat_max_next = l2_age;
                end
            end
        end
    end
    always @(posedge clk) begin : count_proc
        if (rst) begin
            frozen              <= 1'b0;
            cycle_count         <= {32{1'b0}};
            started             <= 1'b0;
            first_request_cycle <= {32{1'b0}};
            run_cycles          <= {32{1'b0}};
            loads_sent          <= {32{1'b0}};
            stores_sent         <= {32{1'b0}};
            loads_done          <= {32{1'b0}};
            stores_done         <= {32{1'b0}};
            loads_fast          <= {32{1'b0}};
            loads_slow          <= {32{1'b0}};
            load_latency_sum    <= {32{1'b0}};
            load_latency_max    <= {32{1'b0}};
            l2_reads            <= {32{1'b0}};
            l2_writes           <= {32{1'b0}};
            l2_nc_reads         <= {32{1'b0}};
            pf_train_records    <= {32{1'b0}};
            pf_hints_taken      <= {32{1'b0}};
            l2_lat_count        <= {32{1'b0}};
            l2_lat_min          <= {32{1'b1}};
            l2_lat_max          <= {32{1'b0}};
            l2_lat_sum          <= {32{1'b0}};
            l2_request_line_read <= {256{1'b0}};
            for (trid_idx = 0; trid_idx < 256; trid_idx = trid_idx + 1) begin
                l2_request_cycle[trid_idx] <= {32{1'b0}};
            end
            for (clear_idx = 0; clear_idx < 8; clear_idx = clear_idx + 1) begin
                request_cycle[clear_idx] <= {32{1'b0}};
            end
        end else if (!frozen) begin
            cycle_count <= cycle_count + 1'b1;
            if (valid_cpu) begin
                request_cycle[idx_from_cpu] <= cycle_count;
                if (!started) begin
                    started             <= 1'b1;
                    first_request_cycle <= cycle_count;
                end
                if (rd_wr_cpu) begin
                    stores_sent <= stores_sent + 1'b1;
                end else begin
                    loads_sent  <= loads_sent + 1'b1;
                end
            end
            if (answer_valid) begin
                run_cycles <= cycle_count - first_request_cycle + 1'b1;
                if (answer_is_write_ack) begin
                    stores_done <= stores_done + 1'b1;
                end else begin
                    loads_done <= loads_done + 1'b1;
                    if ((STOP_AFTER_LOADS != 0) && ((loads_done + 1'b1) == STOP_AFTER_LOADS)) begin
                        frozen <= 1'b1;
                    end
                    load_latency_sum <= load_latency_sum + answer_age;
                    if (answer_age > load_latency_max) begin
                        load_latency_max <= answer_age;
                    end
                    if (answer_age <= 8) begin
                        loads_fast <= loads_fast + 1'b1;
                    end else begin
                        loads_slow <= loads_slow + 1'b1;
                    end
                end
            end
            pf_train_records <= pf_train_records + train_bits;
            pf_hints_taken   <= pf_hints_taken + hint_bits;
            for (request_port_idx = 0; request_port_idx < 4; request_port_idx = request_port_idx + 1) begin
                if (request_valid[request_port_idx] && request_ready[request_port_idx]) begin
                    l2_request_cycle[request_port_idx*64
                                     + request_packet[request_port_idx*588 + 515 +: 6]]
                        <= cycle_count;
                    l2_request_line_read[request_port_idx*64
                                         + request_packet[request_port_idx*588 + 515 +: 6]]
                        <= !request_packet[request_port_idx*588 + 523] && !request_nc[request_port_idx];
                end
            end
            l2_reads     <= l2_reads + l2_reads_add;
            l2_writes    <= l2_writes + l2_writes_add;
            l2_nc_reads  <= l2_nc_reads + l2_nc_reads_add;
            l2_lat_count <= l2_lat_count + l2_lat_count_add;
            l2_lat_sum   <= l2_lat_sum + l2_lat_sum_add;
            l2_lat_min   <= l2_lat_min_next;
            l2_lat_max   <= l2_lat_max_next;
        end
    end
endmodule
`default_nettype wire
`endif
