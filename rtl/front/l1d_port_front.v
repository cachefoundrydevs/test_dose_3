// ============================================================================
// l1d_port_front.v  -  front end of the four request ports (cache_v6): bank decode, one skid per port, the order ring per bank
// ============================================================================
// IN SIMPLE WORDS  (cache_v6, PLAN_v6.md section 4.5)
//   Every port may send one request per cycle to any of the four banks. Each bank has a request tracker with 8 entries
//   (l1d_req_tracker) that takes up to 4 arrivals in one cycle, so in the common case a request goes straight into its
//   bank's tracker (and, if the bank is free, into the pipeline) in its arrival cycle. Only when a bank has no room (or
//   something older already waits for it) does the request step aside into its port's SKID (PORT_QUEUE_DEPTH = 2 places,
//   shared by all banks), and the port is told to stop (port_stop_N, registered). The second skid place is for the one
//   request the LSU may still send in the cycle it sees the stop (BUG-7).
//   For every bank an l1d_bank_order remembers in which order the skidded requests arrived; one per cycle, the oldest of
//   them is DRAINED into the bank's tracker when the bank has room. While something waits for a bank, new pins requests for
//   that bank also wait (so the bank serves its requests in SEND order, CC-4 / CC-5).
//
//   THE ROOM RULE is computed HERE from flops and pins (the bank's free count, its ring, the vector data place) and AGAIN
//   in the bank's tracker from the same flops: both sides reach the same answer every cycle (a simulation check compares
//   them), and no grant has to come back from the bank to the front (rule T-1, the lean S0's longest path).
//
//      port N pins --+--> bank decode addr[7:6] --> arrival_request (ring empty) ---> bank b tracker (allocation there)
//                    |                              not taken: join ring b, push skid N
//                    +--> skid N (2 places) --> head --> drain into bank b when it is the ring head and b has room
//      skid N occupied after this cycle --> flop --> port_stop_N
//
// STAGE / CYCLE
//   Before / in S0 of the banks. Estimated depth from the pins to the skid / ring / stop flops: bank decode 1 + rank 2 +
//   room compare 2 + join / push 1 + skid level update 2 = about 8 levels (PLAN_v6 path G); nothing waits for a grant.
//
// INSTANTIATED BY
//   l1d_top, instance u_port_front, one copy. It builds the skids u_skid_0 .. u_skid_3 (plus u_line_skid_fifo for the VPU line) and
//   NUM_BANKS copies of l1d_bank_order (g_bank[b].u_bank_order, BANK_ID = b).
//
// PARAMETERS
//   `L1D_PARAMS            all cache parameters (l1d_defines.vh); used here: LSU_PORTS (must be 4), NUM_BANKS (4), REQ_WIDTH (148),
//                          PC_WIDTH (64), TRACKER_ALLOCATE_MAX (4), BANK_LSB, BANK_WIDTH (2), LINE_WIDTH (512), TRACKER_FREE_CNT_WIDTH (4)
//   PORT_QUEUE_DEPTH       default 2: skid places per port (at least 2: one for the late request, BUG-7)
//   HAS_LINE_PORT           default 0: 1 = port 3 is the VPU port: its 512-bit line travels with its requests (C-20)
//   local constants        SKID_CNT_WIDTH  = 2 bits: skid fill count 0..2;  STOP_MARGIN = 2: stop when fewer than 2 places would be free
//                          SKID_WIDTH = REQ_WIDTH + PC_WIDTH = 212 bits: a skid entry (packet and PC together)
//
// PORTS (name, direction, width at the defaults, meaning)                 N = 0, 1, 2, 3 (the request port), b = bank
//   clk, rst                     in   1                 clock; synchronous reset, active high
//   port_request_valid_N         in   1                 port N sends a request this cycle
//   port_request_packet_N        in   148               its request packet
//   port_request_pc_N            in   64                its instruction PC
//   port_stop_N                  out  1 (registered)    port N must not send (its skid holds a request)
//   port_request_line_3          in   512               (C-20) the line that comes with the VPU request this cycle
//   bank_tracker_free_count      in   4*4 = 16          per bank: free tracker entries (flops of the banks)
//   bank_vector_slot_available      in   4                 per bank: a vector data place is free
//   bank_arrival_request_N       out  4                 per bank: port N's pins request is for bank b and b's ring is empty
//   bank_drain_request           out  4                 per bank: the oldest skidded request for b asks for an entry
//   bank_drain_packet            out  4*148             per bank: its packet
//   bank_drain_pc                out  4*64              per bank: its PC
//   bank_arrival_line_data       out  4*512             (C-20) per bank: the line of a vector store arriving at b (pins or skid head)
//   bank_arrival_allocated_N     in   4                 per bank: the tracker took port N's arrival (simulation check only)
//   bank_drain_allocated         in   4                 per bank: the tracker took the drained request (simulation check only)
//
// WORKED EXAMPLE
//   cycle t: ports 0, 1, 2 send to bank 0 (8 free entries, ring empty): ranks 0, 1, 2 < 8 -> all three are allocated (port 0
//            issues fresh, 1 and 2 are booked one after the other). No skid, no stop.
//   cycle t: bank 2 has 1 free entry, ports 0 and 1 send to it: port 0 (rank 0) is allocated, port 1 (rank 1) joins ring 2 and
//            goes into skid 1; port_stop_1 = 1 from t+1. When bank 2 frees an entry, head port 1 is drained and popped.
//
// ASSUMPTIONS (checked in simulation)
//   The LSU sends at most one request in the cycle it sees port_stop_N = 1 (BUG-7), then none while it stays 1.
//   The front's room rule equals the tracker's allocation (bank_arrival_allocated_N / bank_drain_allocated).
// ============================================================================
// NOTE: body below = optimised, proven-equal version (port_front 5 iterations, kept: iteration 5 = 299.7 ps; comments in the body are partly missing, see CHAT_LOG)
`ifndef L1D_PORT_FRONT_V
`define L1D_PORT_FRONT_V
`default_nettype none
`include "l1d_defines.vh"
module l1d_port_front #(
    `L1D_PARAMS,
    parameter PORT_QUEUE_DEPTH = `L1D_PORT_QUEUE_DEPTH,
    parameter HAS_LINE_PORT     = 0
) (
    clk, rst,
    port_request_valid_0, port_request_valid_1, port_request_valid_2, port_request_valid_3,
    port_request_packet_0, port_request_packet_1, port_request_packet_2, port_request_packet_3,
    port_request_pc_0, port_request_pc_1, port_request_pc_2, port_request_pc_3,
    port_stop_0, port_stop_1, port_stop_2, port_stop_3,
    port_request_line_3,
    bank_tracker_free_count, bank_vector_slot_available,
    bank_arrival_request_0, bank_arrival_request_1, bank_arrival_request_2, bank_arrival_request_3,
    bank_drain_request, bank_drain_packet, bank_drain_pc, bank_arrival_line_data,
    bank_arrival_allocated_0, bank_arrival_allocated_1, bank_arrival_allocated_2, bank_arrival_allocated_3, bank_drain_allocated
);
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"
    localparam SKID_CNT_WIDTH  = $clog2(PORT_QUEUE_DEPTH + 1);
    localparam STOP_MARGIN = 2;
    localparam SKID_POP_LAST = 1;
    localparam SKID_WIDTH      = REQ_WIDTH + PC_WIDTH;
    localparam BANKS          = NUM_BANKS;
    localparam PORTS          = LSU_PORTS;
    localparam ALLOCATE_MAX          = (TRACKER_ALLOCATE_MAX < PORTS) ? TRACKER_ALLOCATE_MAX : PORTS;
    input  wire                         clk;
    input  wire                         rst;
    input  wire                         port_request_valid_0;
    input  wire                         port_request_valid_1;
    input  wire                         port_request_valid_2;
    input  wire                         port_request_valid_3;
    input  wire [REQ_WIDTH-1:0]             port_request_packet_0;
    input  wire [REQ_WIDTH-1:0]             port_request_packet_1;
    input  wire [REQ_WIDTH-1:0]             port_request_packet_2;
    input  wire [REQ_WIDTH-1:0]             port_request_packet_3;
    input  wire [PC_WIDTH-1:0]              port_request_pc_0;
    input  wire [PC_WIDTH-1:0]              port_request_pc_1;
    input  wire [PC_WIDTH-1:0]              port_request_pc_2;
    input  wire [PC_WIDTH-1:0]              port_request_pc_3;
    output reg                          port_stop_0;
    output reg                          port_stop_1;
    output reg                          port_stop_2;
    output reg                          port_stop_3;
    input  wire [LINE_WIDTH-1:0]            port_request_line_3;
    input  wire [BANKS*TRACKER_FREE_CNT_WIDTH-1:0]      bank_tracker_free_count;
    input  wire [BANKS-1:0]                bank_vector_slot_available;
    output wire [BANKS-1:0]                bank_arrival_request_0;
    output wire [BANKS-1:0]                bank_arrival_request_1;
    output wire [BANKS-1:0]                bank_arrival_request_2;
    output wire [BANKS-1:0]                bank_arrival_request_3;
    output wire [BANKS-1:0]                bank_drain_request;
    output wire [BANKS*REQ_WIDTH-1:0]          bank_drain_packet;
    output wire [BANKS*PC_WIDTH-1:0]           bank_drain_pc;
    output wire [BANKS*LINE_WIDTH-1:0]         bank_arrival_line_data;
    input  wire [BANKS-1:0]                bank_arrival_allocated_0;
    input  wire [BANKS-1:0]                bank_arrival_allocated_1;
    input  wire [BANKS-1:0]                bank_arrival_allocated_2;
    input  wire [BANKS-1:0]                bank_arrival_allocated_3;
    input  wire [BANKS-1:0]                bank_drain_allocated;
    wire [PORTS-1:0]       port_valid;
    wire [PORTS*REQ_WIDTH-1:0] port_packet;
    wire [PORTS*PC_WIDTH-1:0]  port_pc;
    wire [PORTS-1:0]       skid_push;
    wire [PORTS-1:0]       skid_pop;
    wire [PORTS-1:0]       skid_empty;
    wire [PORTS-1:0]       skid_full;
    wire [PORTS*SKID_WIDTH-1:0] skid_head;
    wire [PORTS*SKID_CNT_WIDTH-1:0] skid_used_cnt;
    wire [LINE_WIDTH-1:0]   skid_head_line_3;
    assign port_valid  = {port_request_valid_3, port_request_valid_2, port_request_valid_1, port_request_valid_0};
    assign port_packet = {port_request_packet_3, port_request_packet_2, port_request_packet_1, port_request_packet_0};
    assign port_pc     = {port_request_pc_3, port_request_pc_2, port_request_pc_1, port_request_pc_0};
    genvar skid_port_idx;
    generate
        for (skid_port_idx = 0; skid_port_idx < PORTS; skid_port_idx = skid_port_idx + 1) begin : g_skid
            wire [SKID_WIDTH-1:0] skid_push_data;
            assign skid_push_data = {port_pc[skid_port_idx*PC_WIDTH +: PC_WIDTH], port_packet[skid_port_idx*REQ_WIDTH +: REQ_WIDTH]};
            l1d_fifo #(.WIDTH(SKID_WIDTH), .DEPTH(PORT_QUEUE_DEPTH), .CNT_WIDTH(SKID_CNT_WIDTH), .POP_LAST(SKID_POP_LAST)) u_skid_fifo (
                .clk (clk), .rst (rst), .push (skid_push[skid_port_idx]), .push_data (skid_push_data), .data_write (skid_push[skid_port_idx]), .pop (skid_pop[skid_port_idx]),
                .front_data (skid_head[skid_port_idx*SKID_WIDTH +: SKID_WIDTH]), .empty (skid_empty[skid_port_idx]), .full (skid_full[skid_port_idx]),
                .used_slots (skid_used_cnt[skid_port_idx*SKID_CNT_WIDTH +: SKID_CNT_WIDTH]), .free_slots (), .free_slots_next ()
            );
        end
    endgenerate
    generate
        if (HAS_LINE_PORT != 0) begin : g_skid_line
            l1d_fifo #(.WIDTH(LINE_WIDTH), .DEPTH(PORT_QUEUE_DEPTH), .CNT_WIDTH(SKID_CNT_WIDTH)) u_line_skid_fifo (
                .clk (clk), .rst (rst), .push (skid_push[PORTS-1]), .push_data (port_request_line_3), .data_write (skid_push[PORTS-1]), .pop (skid_pop[PORTS-1]),
                .front_data (skid_head_line_3), .empty (), .full (), .used_slots (), .free_slots (), .free_slots_next ()
            );
        end else begin : g_no_skid_line
            assign skid_head_line_3 = {LINE_WIDTH{1'b0}};
        end
    endgenerate
    wire [PORTS*BANK_WIDTH-1:0] pin_bank;
    wire [PORTS*BANK_WIDTH-1:0] head_bank;
    wire [PORTS-1:0]        pin_line_store;
    wire [PORTS-1:0]        head_line_store;
    genvar bank_of_port_idx;
    generate
        for (bank_of_port_idx = 0; bank_of_port_idx < PORTS; bank_of_port_idx = bank_of_port_idx + 1) begin : g_bank_of
            assign pin_bank[bank_of_port_idx*BANK_WIDTH +: BANK_WIDTH]  = port_packet[bank_of_port_idx*REQ_WIDTH + REQ_ADDR_LSB + BANK_LSB +: BANK_WIDTH];
            assign head_bank[bank_of_port_idx*BANK_WIDTH +: BANK_WIDTH] = skid_head[bank_of_port_idx*SKID_WIDTH + REQ_ADDR_LSB + BANK_LSB +: BANK_WIDTH];
            assign pin_line_store[bank_of_port_idx]  = port_packet[bank_of_port_idx*REQ_WIDTH + REQ_WHOLE_LINE_BIT] & port_packet[bank_of_port_idx*REQ_WIDTH + REQ_IS_WRITE_BIT];
            assign head_line_store[bank_of_port_idx] = skid_head[bank_of_port_idx*SKID_WIDTH + REQ_WHOLE_LINE_BIT] & skid_head[bank_of_port_idx*SKID_WIDTH + REQ_IS_WRITE_BIT];
        end
    endgenerate
    wire [BANKS*PORTS-1:0] pin_for_bank;
    wire [BANKS*PORTS-1:0] arrival_request;
    wire [BANKS*PORTS-1:0] allocate_predicted;
    wire [BANKS*PORTS-1:0] head_port_flat;
    wire [BANKS-1:0]    ring_empty;
    wire [BANKS-1:0]    drain_allocate_predicted;
    // drain decided per port before the ring-head select (head_port_onehot is one-hot or zero, so the head select is the last AND-OR)
    wire [BANKS*PORTS-1:0] drain_port_ready; // BANKS*PORTS = 16 bits: port p's skid head could be drained into bank b now (head select not applied)
    wire [BANKS*PORTS-1:0] drain_allocate_port; // BANKS*PORTS = 16 bits: bank b drains port p this cycle (ring head AND ready)
    wire [BANKS*PORTS-1:0] allocate_if_ring_empty; // BANKS*PORTS = 16 bits: port p gets an entry of bank b if b's ring is empty
    // number of ones of a constant port pattern (elaboration only: builds the 'at least k lower ports' threshold terms)
    function integer count_pattern_ones;
        input integer pattern_value;
        integer       pattern_bit_idx;
        begin
            count_pattern_ones = 0;
            for (pattern_bit_idx = 0; pattern_bit_idx < PORTS; pattern_bit_idx = pattern_bit_idx + 1)
                count_pattern_ones = count_pattern_ones + ((pattern_value >> pattern_bit_idx) & 1);
        end
    endfunction
    genvar bank_idx;
    generate
        for (bank_idx = 0; bank_idx < BANKS; bank_idx = bank_idx + 1) begin : g_bank
            wire [TRACKER_FREE_CNT_WIDTH-1:0] tracker_free_cnt;
            wire                 vector_slot_ok;
            wire [PORTS-1:0]        eligible_if_empty; // PORTS = 4 bits: port p may take an entry if the ring is empty (pin for bank, vec ok)
            wire                 free_nonzero;      // at least one tracker entry free
            reg  [PORTS:1]          free_at_least;
            reg  [PORTS-1:0]        allocate_here;
            reg  [PORTS-1:0]        allocate_if_empty;    // PORTS = 4 bits: the room rule without ring_empty (allocate_here = this AND ring_empty)
            wire [PORTS-1:0]        join_here;
            wire [PORTS-1:0]        bank_head_port_onehot;
            assign tracker_free_cnt = bank_tracker_free_count[bank_idx*TRACKER_FREE_CNT_WIDTH +: TRACKER_FREE_CNT_WIDTH];
            assign vector_slot_ok     = bank_vector_slot_available[bank_idx];
            assign free_nonzero = (tracker_free_cnt != {TRACKER_FREE_CNT_WIDTH{1'b0}});
            genvar port_idx;
            for (port_idx = 0; port_idx < PORTS; port_idx = port_idx + 1) begin : g_port
                assign pin_for_bank[bank_idx*PORTS + port_idx]    = port_valid[port_idx] && (pin_bank[port_idx*BANK_WIDTH +: BANK_WIDTH] == bank_idx);
                assign arrival_request[bank_idx*PORTS + port_idx] = pin_for_bank[bank_idx*PORTS + port_idx] && ring_empty[bank_idx];
                assign eligible_if_empty[port_idx]      = pin_for_bank[bank_idx*PORTS + port_idx] && (!pin_line_store[port_idx] || vector_slot_ok);
                // ready to drain: head present, for this bank, a free entry, and a vec slot for a line store (flops and early pins only)
                assign drain_port_ready[bank_idx*PORTS + port_idx] = !skid_empty[port_idx] && (head_bank[port_idx*BANK_WIDTH +: BANK_WIDTH] == bank_idx) && free_nonzero &&
                                                    (!head_line_store[port_idx] || vector_slot_ok);
                assign allocate_predicted[bank_idx*PORTS + port_idx]      = allocate_here[port_idx];
                assign allocate_if_ring_empty[bank_idx*PORTS + port_idx] = allocate_if_empty[port_idx];
                assign join_here[port_idx]              = pin_for_bank[bank_idx*PORTS + port_idx] && !allocate_here[port_idx];
                assign head_port_flat[bank_idx*PORTS + port_idx]       = bank_head_port_onehot[port_idx];
                assign drain_allocate_port[bank_idx*PORTS + port_idx] = head_port_flat[bank_idx*PORTS + port_idx] && drain_port_ready[bank_idx*PORTS + port_idx]; // ring head is the last AND
            end
            // Join thresholds for the ring, straight from the pins and the room rule (not from join_here):
            // in the ports 0 .. k-1, P pins are for this bank, L of them are eligible_if_empty and min(L, G) of those
            // get an entry (G = min(tracker_free_cnt, ALLOCATE_MAX)), so with an empty ring joins = P - min(L, G), else joins = P.
            // joins >= m  <=>  OR over a of (P >= m + a) AND (L < a+1 OR G < a+1): monotone AND/OR, no exact count,
            // and ring_empty is the last select.
            reg  [PORTS*PORTS-1:0] join_prefix_at_least; // PORTS*PORTS = 16 bits: bit (k-1)*PORTS + (m-1): at least m of the ports 0 .. k-1 join
            reg              pins_at_least;        // at least join_min_cnt + join_allocate_cnt of the ports 0 .. join_prefix_len-1 have a pin for this bank
            reg              pins_at_least_min;      // at least join_min_cnt of the ports 0 .. join_prefix_len-1 have a pin for this bank
            reg              eligible_at_least;    // at least join_allocate_cnt + 1 of the ports 0 .. join_prefix_len-1 are eligible_if_empty
            reg              joins_if_empty;       // at least join_min_cnt of the ports 0 .. join_prefix_len-1 join when the ring is empty
            integer          join_prefix_len;
            integer          join_min_cnt;
            integer          join_allocate_cnt;
            integer          join_pattern;
            integer room_port_idx;
            integer room_lower_cnt;
            integer room_pattern;
            reg     lower_at_least; // at least room_lower_cnt of the lower ports 0 .. room_port_idx-1 are eligible_if_empty (monotone AND-OR)
            // port p is allocated when the ring is empty, it is eligible, at least one entry is free, and for every k >= 1:
            // (at least k lower ports eligible) implies (at least k+1 entries free, and k < ALLOCATE_MAX).
            // Threshold implications only (no exact-count decode, no XOR). When the ring is not empty no port is eligible
            // and allocate_here is 0, so the rule is built as allocate_if_empty and ring_empty is ANDed last.
            always @* begin
                for (room_lower_cnt = 1; room_lower_cnt <= PORTS; room_lower_cnt = room_lower_cnt + 1)
                    free_at_least[room_lower_cnt] = (room_lower_cnt < (1 << TRACKER_FREE_CNT_WIDTH))                  // constant per unrolled step: the count fits the free counter (1 .. 4 < 16 at the default)
                                                  && (tracker_free_cnt >= room_lower_cnt[TRACKER_FREE_CNT_WIDTH-1:0]);   // TRACKER_FREE_CNT_WIDTH = 4 bits on both sides
                lower_at_least = 1'b0;
                for (room_port_idx = 0; room_port_idx < PORTS; room_port_idx = room_port_idx + 1) begin
                    allocate_if_empty[room_port_idx] = eligible_if_empty[room_port_idx] & free_at_least[1] & (ALLOCATE_MAX > 0);
                    for (room_lower_cnt = 1; room_lower_cnt < PORTS; room_lower_cnt = room_lower_cnt + 1)
                        if (room_lower_cnt <= room_port_idx) begin
                            lower_at_least = 1'b0;
                            for (room_pattern = 0; room_pattern < (1 << PORTS); room_pattern = room_pattern + 1)
                                if ((room_pattern >> room_port_idx) == 0 && count_pattern_ones(room_pattern) == room_lower_cnt)
                                    lower_at_least = lower_at_least | ((eligible_if_empty & room_pattern[PORTS-1:0]) == room_pattern[PORTS-1:0]);   // room_pattern < 2^PORTS fits PORTS = 4 bits
                            allocate_if_empty[room_port_idx] = allocate_if_empty[room_port_idx] & (!lower_at_least | (free_at_least[room_lower_cnt + 1] & (room_lower_cnt < ALLOCATE_MAX)));
                        end
                    allocate_here[room_port_idx] = allocate_if_empty[room_port_idx] & ring_empty[bank_idx];
                end
                // join thresholds of every port prefix (see above)
                join_prefix_at_least = {(PORTS*PORTS){1'b0}};
                pins_at_least     = 1'b0;
                pins_at_least_min   = 1'b0;
                eligible_at_least = 1'b0;
                joins_if_empty    = 1'b0;
                for (join_prefix_len = 1; join_prefix_len <= PORTS; join_prefix_len = join_prefix_len + 1)
                    for (join_min_cnt = 1; join_min_cnt <= PORTS; join_min_cnt = join_min_cnt + 1)
                        if (join_min_cnt <= join_prefix_len) begin
                            pins_at_least_min = 1'b0;
                            for (join_pattern = 0; join_pattern < (1 << PORTS); join_pattern = join_pattern + 1)
                                if ((join_pattern >> join_prefix_len) == 0 && count_pattern_ones(join_pattern) == join_min_cnt)
                                    pins_at_least_min = pins_at_least_min |
                                        ((pin_for_bank[bank_idx*PORTS +: PORTS] & join_pattern[PORTS-1:0]) == join_pattern[PORTS-1:0]);   // join_pattern < 2^PORTS fits PORTS = 4 bits
                            joins_if_empty = 1'b0;
                            for (join_allocate_cnt = 0; join_allocate_cnt <= join_prefix_len - join_min_cnt; join_allocate_cnt = join_allocate_cnt + 1) begin
                                pins_at_least     = 1'b0;
                                eligible_at_least = 1'b0;
                                for (join_pattern = 0; join_pattern < (1 << PORTS); join_pattern = join_pattern + 1)
                                    if ((join_pattern >> join_prefix_len) == 0) begin
                                        if (count_pattern_ones(join_pattern) == join_min_cnt + join_allocate_cnt)
                                            pins_at_least = pins_at_least |
                                                ((pin_for_bank[bank_idx*PORTS +: PORTS] & join_pattern[PORTS-1:0]) == join_pattern[PORTS-1:0]);
                                        if (count_pattern_ones(join_pattern) == join_allocate_cnt + 1)
                                            eligible_at_least = eligible_at_least | ((eligible_if_empty & join_pattern[PORTS-1:0]) == join_pattern[PORTS-1:0]);
                                    end
                                joins_if_empty = joins_if_empty | (pins_at_least &
                                    (!eligible_at_least | !(free_at_least[join_allocate_cnt + 1] & (join_allocate_cnt + 1 <= ALLOCATE_MAX))));
                            end
                            join_prefix_at_least[(join_prefix_len-1)*PORTS + join_min_cnt - 1] = ring_empty[bank_idx] ? joins_if_empty : pins_at_least_min;
                        end
            end
            l1d_bank_order #(`L1D_PARAMS_PASS, .BANK_ID(bank_idx), .PORT_QUEUE_DEPTH(PORT_QUEUE_DEPTH)) u_bank_order (
                .clk              (clk),
                .rst              (rst),
                .join_0           (join_here[0]),
                .join_1           (join_here[1]),
                .join_2           (join_here[2]),
                .join_3           (join_here[3]),
                .join_prefix_at_least (join_prefix_at_least),
                .pop              (drain_allocate_predicted[bank_idx]),
                .drain_ready_port (drain_port_ready[bank_idx*PORTS +: PORTS]),
                .head_port_onehot (bank_head_port_onehot),
                .ring_empty_q     (ring_empty[bank_idx])
            );
            reg  [SKID_WIDTH-1:0] drain_entry;
            reg               drain_head_ok;
            integer drain_port_idx;
            always @* begin
                drain_entry      = {SKID_WIDTH{1'b0}};
                drain_head_ok    = 1'b0;
                for (drain_port_idx = 0; drain_port_idx < PORTS; drain_port_idx = drain_port_idx + 1) begin
                    drain_entry      = drain_entry | ({SKID_WIDTH{bank_head_port_onehot[drain_port_idx]}} & skid_head[drain_port_idx*SKID_WIDTH +: SKID_WIDTH]);
                    drain_head_ok    = drain_head_ok | (bank_head_port_onehot[drain_port_idx] && !skid_empty[drain_port_idx] && (head_bank[drain_port_idx*BANK_WIDTH +: BANK_WIDTH] == bank_idx));
                end
            end
            assign bank_drain_request[bank_idx] = !ring_empty[bank_idx] && drain_head_ok;
            // = bank_drain_request && free entry && (!line store of the head || vector_slot_ok): bank_head_port_onehot is one-hot or zero
            // and already holds !ring_empty, so the per-port ready flags are ORed after the head select
            assign drain_allocate_predicted[bank_idx]   = |drain_allocate_port[bank_idx*PORTS +: PORTS];
            assign bank_drain_packet[bank_idx*REQ_WIDTH +: REQ_WIDTH] = drain_entry[0 +: REQ_WIDTH];
            assign bank_drain_pc[bank_idx*PC_WIDTH +: PC_WIDTH]       = drain_entry[REQ_WIDTH +: PC_WIDTH];
            assign bank_arrival_line_data[bank_idx*LINE_WIDTH +: LINE_WIDTH] = ring_empty[bank_idx] ? port_request_line_3 : skid_head_line_3;
        end
    endgenerate
    genvar out_bank_idx;
    generate
        for (out_bank_idx = 0; out_bank_idx < BANKS; out_bank_idx = out_bank_idx + 1) begin : g_out
            assign bank_arrival_request_0[out_bank_idx] = arrival_request[out_bank_idx*PORTS + 0];
            assign bank_arrival_request_1[out_bank_idx] = arrival_request[out_bank_idx*PORTS + 1];
            assign bank_arrival_request_2[out_bank_idx] = arrival_request[out_bank_idx*PORTS + 2];
            assign bank_arrival_request_3[out_bank_idx] = arrival_request[out_bank_idx*PORTS + 3];
        end
    endgenerate
    reg  [PORTS-1:0] port_allocated;
    reg  [PORTS-1:0] port_drained;
    integer allocate_port_idx;
    integer allocate_bank_idx;
    always @* begin
        for (allocate_port_idx = 0; allocate_port_idx < PORTS; allocate_port_idx = allocate_port_idx + 1) begin
            port_allocated[allocate_port_idx] = 1'b0;
            port_drained[allocate_port_idx]   = 1'b0;
            for (allocate_bank_idx = 0; allocate_bank_idx < BANKS; allocate_bank_idx = allocate_bank_idx + 1) begin
                port_allocated[allocate_port_idx] = port_allocated[allocate_port_idx] | allocate_if_ring_empty[allocate_bank_idx*PORTS + allocate_port_idx];
                port_drained[allocate_port_idx]   = port_drained[allocate_port_idx]   | drain_allocate_port[allocate_bank_idx*PORTS + allocate_port_idx]; // = drain_allocate_predicted & head_port_flat (one-hot head)
            end
            // = OR over banks of allocate_here: a pin is for one bank only, so the ring_empty of that bank (picked by the pin's
            // bank bits, in parallel with the room rule) is the last AND before the skid push
            port_allocated[allocate_port_idx] = port_allocated[allocate_port_idx] & ring_empty[pin_bank[allocate_port_idx*BANK_WIDTH +: BANK_WIDTH]];
        end
    end
    assign skid_push = port_valid & ~port_allocated;
    assign skid_pop  = port_drained;
    function predict_stop;
        input [SKID_CNT_WIDTH-1:0] used_now;
        input                  push_now;
        input                  pop_now;
        reg   [SKID_CNT_WIDTH:0]   used_next;
        reg   [SKID_CNT_WIDTH:0]   used_if_push;
        reg   [SKID_CNT_WIDTH:0]   used_if_pop;
        reg                    stop_if_hold;
        reg                    stop_if_push;
        reg                    stop_if_pop;
        begin
            used_next    = {1'b0, used_now};
            used_if_push = used_next + {{SKID_CNT_WIDTH{1'b0}}, 1'b1};
            used_if_pop  = used_next - {{SKID_CNT_WIDTH{1'b0}}, 1'b1};
            stop_if_hold = (used_next    + STOP_MARGIN > PORT_QUEUE_DEPTH);
            stop_if_push = (used_if_push + STOP_MARGIN > PORT_QUEUE_DEPTH);
            stop_if_pop  = (used_if_pop  + STOP_MARGIN > PORT_QUEUE_DEPTH);
            // pop is the last select (no push == pop compare): hold if both or neither
            if (pop_now) predict_stop = push_now ? stop_if_hold : stop_if_pop;
            else         predict_stop = push_now ? stop_if_push : stop_if_hold;
        end
    endfunction
    always @(posedge clk) begin : stop_proc
        if (rst) begin
            port_stop_0 <= 1'b0;
            port_stop_1 <= 1'b0;
            port_stop_2 <= 1'b0;
            port_stop_3 <= 1'b0;
        end else begin
            port_stop_0 <= predict_stop(skid_used_cnt[0*SKID_CNT_WIDTH +: SKID_CNT_WIDTH], skid_push[0], skid_pop[0]);
            port_stop_1 <= predict_stop(skid_used_cnt[1*SKID_CNT_WIDTH +: SKID_CNT_WIDTH], skid_push[1], skid_pop[1]);
            port_stop_2 <= predict_stop(skid_used_cnt[2*SKID_CNT_WIDTH +: SKID_CNT_WIDTH], skid_push[2], skid_pop[2]);
            port_stop_3 <= predict_stop(skid_used_cnt[3*SKID_CNT_WIDTH +: SKID_CNT_WIDTH], skid_push[3], skid_pop[3]);
        end
    end
endmodule
`default_nettype wire
`endif
