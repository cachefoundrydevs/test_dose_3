`ifndef L2_DOC_PERF_COUNTERS_V
`define L2_DOC_PERF_COUNTERS_V
`default_nettype none
module l2_doc_perf_counters #(
    parameter HIT_MAX_LATENCY   = 8,
    parameter STOP_AFTER_LOADS  = 0,
    parameter IDX_BITS          = 3,
    parameter NUM_BANKS         = 4,
    parameter PORTS             = 4,
    parameter CYC_WIDTH         = 32,
    parameter COUNT_WIDTH       = 32,
    parameter LINE_BYTES        = 64,
    parameter PACKET_ADDR_WIDTH = 64,
    parameter MASTER_ID_WIDTH   = 2,
    parameter ID_WIDTH          = 6,
    parameter REQ_PACKET_WIDTH  = PACKET_ADDR_WIDTH + 1 + MASTER_ID_WIDTH + ID_WIDTH + LINE_BYTES*8 + 3,
    parameter RSP_PACKET_WIDTH  = MASTER_ID_WIDTH + ID_WIDTH + LINE_BYTES*8 + 2
) (
    input  wire                        clk,
    input  wire                        rst,
    input  wire                        valid_cpu,
    input  wire                        rd_wr_cpu,
    input  wire [IDX_BITS-1:0]         idx_from_cpu,
    input  wire                        answer_valid,
    input  wire                        answer_is_write_ack,
    input  wire [IDX_BITS-1:0]         answer_idx,
    input  wire [PORTS-1:0]                  request_valid,
    input  wire [PORTS-1:0]                  request_ready,
    input  wire [PORTS*REQ_PACKET_WIDTH-1:0] request_packet,
    input  wire [PORTS-1:0]                  request_nc,
    input  wire [PORTS-1:0]                  response_valid,
    input  wire [PORTS-1:0]                  response_ready,
    input  wire [PORTS*RSP_PACKET_WIDTH-1:0] response_data,
    input  wire [NUM_BANKS-1:0]        pf_train_valid,
    input  wire [NUM_BANKS-1:0]        pf_hint_taken,
    output reg  [CYC_WIDTH-1:0]        run_cycles,
    output reg  [COUNT_WIDTH-1:0]      loads_sent,
    output reg  [COUNT_WIDTH-1:0]      stores_sent,
    output reg  [COUNT_WIDTH-1:0]      loads_done,
    output reg  [COUNT_WIDTH-1:0]      stores_done,
    output reg  [COUNT_WIDTH-1:0]      loads_fast,
    output reg  [COUNT_WIDTH-1:0]      loads_slow,
    output reg  [CYC_WIDTH-1:0]        load_latency_sum,
    output reg  [CYC_WIDTH-1:0]        load_latency_max,
    output reg  [COUNT_WIDTH-1:0]      l2_reads,
    output reg  [COUNT_WIDTH-1:0]      l2_writes,
    output reg  [COUNT_WIDTH-1:0]      l2_nc_reads,
    output reg  [COUNT_WIDTH-1:0]      l2_lat_count,
    output reg  [CYC_WIDTH-1:0]        l2_lat_min,
    output reg  [CYC_WIDTH-1:0]        l2_lat_max,
    output reg  [CYC_WIDTH-1:0]        l2_lat_sum,
    output reg  [COUNT_WIDTH-1:0]      pf_train_records,
    output reg  [COUNT_WIDTH-1:0]      pf_hints_taken,
    output reg                         frozen
);
    localparam LINE_WIDTH   = LINE_BYTES * 8;
    localparam REQ_TRID_LSB = 3 + LINE_WIDTH;
    localparam REQ_RW_BIT   = REQ_TRID_LSB + ID_WIDTH + MASTER_ID_WIDTH;
    localparam RSP_TRID_LSB = 2 + LINE_WIDTH;
    localparam IDX_COUNT    = 1 << IDX_BITS;
    localparam ID_COUNT     = 1 << ID_WIDTH;
    localparam TABLE_SIZE   = PORTS * ID_COUNT;
    reg  [CYC_WIDTH-1:0]   cycle_count;
    reg  [CYC_WIDTH-1:0]   request_cycle [0:IDX_COUNT-1];
    reg                    started;
    reg  [CYC_WIDTH-1:0]   first_request_cycle;
    reg  [CYC_WIDTH-1:0]   l2_request_cycle [0:TABLE_SIZE-1];
    reg  [TABLE_SIZE-1:0]  l2_request_line_read;
    reg  [COUNT_WIDTH-1:0] train_bits;
    reg  [COUNT_WIDTH-1:0] hint_bits;
    wire [CYC_WIDTH-1:0]   answer_age;
    reg                    request_is_write;
    reg  [ID_WIDTH-1:0]    response_trid;
    reg  [CYC_WIDTH-1:0]   l2_age;
    reg  [COUNT_WIDTH-1:0] l2_reads_add;
    reg  [COUNT_WIDTH-1:0] l2_writes_add;
    reg  [COUNT_WIDTH-1:0] l2_nc_reads_add;
    reg  [COUNT_WIDTH-1:0] l2_lat_count_add;
    reg  [CYC_WIDTH-1:0]   l2_lat_sum_add;
    reg  [CYC_WIDTH-1:0]   l2_lat_min_next;
    reg  [CYC_WIDTH-1:0]   l2_lat_max_next;
    integer                port_idx;
    integer                request_port_idx;
    integer                bank_idx;
    integer                clear_idx;
    integer                trid_idx;
    always @* begin : activity_count_proc
        train_bits = {COUNT_WIDTH{1'b0}};
        hint_bits  = {COUNT_WIDTH{1'b0}};
        for (bank_idx = 0; bank_idx < NUM_BANKS; bank_idx = bank_idx + 1) begin
            train_bits = train_bits + pf_train_valid[bank_idx];
            hint_bits  = hint_bits  + pf_hint_taken[bank_idx];
        end
    end
    assign answer_age            = cycle_count - request_cycle[answer_idx];
    always @* begin : port_sum_proc
        l2_reads_add     = {COUNT_WIDTH{1'b0}};
        l2_writes_add    = {COUNT_WIDTH{1'b0}};
        l2_nc_reads_add  = {COUNT_WIDTH{1'b0}};
        l2_lat_count_add = {COUNT_WIDTH{1'b0}};
        l2_lat_sum_add   = {CYC_WIDTH{1'b0}};
        l2_lat_min_next  = l2_lat_min;
        l2_lat_max_next  = l2_lat_max;
        request_is_write = 1'b0;
        response_trid    = {ID_WIDTH{1'b0}};
        l2_age           = {CYC_WIDTH{1'b0}};
        for (port_idx = 0; port_idx < PORTS; port_idx = port_idx + 1) begin
            request_is_write = request_packet[port_idx*REQ_PACKET_WIDTH + REQ_RW_BIT];
            if (request_valid[port_idx] && request_ready[port_idx]) begin
                if (request_is_write) begin
                    l2_writes_add = l2_writes_add + 1'b1;
                end else if (request_nc[port_idx]) begin
                    l2_nc_reads_add = l2_nc_reads_add + 1'b1;
                end else begin
                    l2_reads_add = l2_reads_add + 1'b1;
                end
            end
            response_trid = response_data[port_idx*RSP_PACKET_WIDTH + RSP_TRID_LSB +: ID_WIDTH];
            l2_age        = cycle_count - l2_request_cycle[port_idx*ID_COUNT + response_trid];
            if (response_valid[port_idx] && response_ready[port_idx]
                && l2_request_line_read[port_idx*ID_COUNT + response_trid]) begin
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
            cycle_count         <= {CYC_WIDTH{1'b0}};
            started             <= 1'b0;
            first_request_cycle <= {CYC_WIDTH{1'b0}};
            run_cycles          <= {CYC_WIDTH{1'b0}};
            loads_sent          <= {COUNT_WIDTH{1'b0}};
            stores_sent         <= {COUNT_WIDTH{1'b0}};
            loads_done          <= {COUNT_WIDTH{1'b0}};
            stores_done         <= {COUNT_WIDTH{1'b0}};
            loads_fast          <= {COUNT_WIDTH{1'b0}};
            loads_slow          <= {COUNT_WIDTH{1'b0}};
            load_latency_sum    <= {CYC_WIDTH{1'b0}};
            load_latency_max    <= {CYC_WIDTH{1'b0}};
            l2_reads            <= {COUNT_WIDTH{1'b0}};
            l2_writes           <= {COUNT_WIDTH{1'b0}};
            l2_nc_reads         <= {COUNT_WIDTH{1'b0}};
            pf_train_records    <= {COUNT_WIDTH{1'b0}};
            pf_hints_taken      <= {COUNT_WIDTH{1'b0}};
            l2_lat_count        <= {COUNT_WIDTH{1'b0}};
            l2_lat_min          <= {CYC_WIDTH{1'b1}};
            l2_lat_max          <= {CYC_WIDTH{1'b0}};
            l2_lat_sum          <= {CYC_WIDTH{1'b0}};
            l2_request_line_read <= {TABLE_SIZE{1'b0}};
            for (trid_idx = 0; trid_idx < TABLE_SIZE; trid_idx = trid_idx + 1) begin
                l2_request_cycle[trid_idx] <= {CYC_WIDTH{1'b0}};
            end
            for (clear_idx = 0; clear_idx < IDX_COUNT; clear_idx = clear_idx + 1) begin
                request_cycle[clear_idx] <= {CYC_WIDTH{1'b0}};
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
                    if (answer_age <= HIT_MAX_LATENCY) begin
                        loads_fast <= loads_fast + 1'b1;
                    end else begin
                        loads_slow <= loads_slow + 1'b1;
                    end
                end
            end
            pf_train_records <= pf_train_records + train_bits;
            pf_hints_taken   <= pf_hints_taken + hint_bits;
            for (request_port_idx = 0; request_port_idx < PORTS; request_port_idx = request_port_idx + 1) begin
                if (request_valid[request_port_idx] && request_ready[request_port_idx]) begin
                    l2_request_cycle[request_port_idx*ID_COUNT
                                     + request_packet[request_port_idx*REQ_PACKET_WIDTH + REQ_TRID_LSB +: ID_WIDTH]]
                        <= cycle_count;
                    l2_request_line_read[request_port_idx*ID_COUNT
                                         + request_packet[request_port_idx*REQ_PACKET_WIDTH + REQ_TRID_LSB +: ID_WIDTH]]
                        <= !request_packet[request_port_idx*REQ_PACKET_WIDTH + REQ_RW_BIT] && !request_nc[request_port_idx];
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
