// ==========================================================================
// l1d_pf3_train_queue.v - training records taken where the LSU hands its
//                         requests to the cache (port front), kept in
//                         program order, given to the prefetchers one
//                         per cycle; no record is dropped while there is room
// ==========================================================================
// IN SIMPLE WORDS : every load and store the cache accepts on ports 0..2
//   is noted here (its instruction PC, byte address and load / store),
//   in the order the LSU sent them. The banks are not involved, so a
//   busy bank can neither reorder nor hide a record (L1D_PF_TRAIN_FRONT,
//   2026-12-03). The prefetchers take one record per cycle; a cycle with
//   several records keeps the others here until their turn. Think of a
//   ticket roll at a counter: tickets are torn off in arrival order and
//   one customer is served per cycle.
//
//   Each record also carries 3 x its page offset (out_triple_offset),
//   the value the stride prefetcher needs (change 2g5-5: the stride does
//   not add it itself any more; in bank training the bank makes it).
//
// STAGE / CYCLE   :
//   c0      the request is on the port pins (cpu_request_valid_N)
//   c0+1    capture flops capture_* (the pins pass one flop only); the
//           3 x page offset of every captured lane is added here
//   c0+2    out_* register: the record is at the prefetch unit's S1
//           (the bank's record reaches S1 in c0+4: 2 cycles earlier)
//   A record that waits in the queue reaches out_* later, in order.
// INSTANTIATED BY : l1d_prefetch_unit, generate g_front, instance
//   u_train_queue, 1 copy (only when PF_TRAIN_FRONT = 1).
//
// PARAMETERS:
//   name        default unit     meaning
//   PORTS       3       ports    request ports with a PC (0, 1 loads; 2
//                                stores); the VPU port has no PC
//   PC_WIDTH    64      bits     instruction PC
//   ADDR_WIDTH  64      bits     byte address
//   DEPTH       8       records  queue places (power of two, >= PORTS)
//   PAGE_BYTES  4096    bytes    page of the stride prefetcher (the
//                                unit passes `L1D_PF_PAGE_BYTES = 4096)
//
// PORTS (default widths; p = port, slice [p*W +: W]):
//   clk, rst          in  1       clock; synchronous reset, high
//   pf_enable         in  1       0 = prefetch off: queue emptied, no
//                                 output
//   in_valid          in  3       port p gives a trainable record (pins,
//                                 cacheable, LSU master, not LR/SC/AMO)
//   in_pc             in  3x64    its instruction PC
//   in_addr           in  3x64    its byte address
//   in_store          in  3       1 = store (port 2)
//   out_valid         out 1       a record for the prefetchers (register)
//   out_pc            out 64      its PC (register)
//   out_addr          out 64      its byte address (register)
//   out_triple_offset out 14      3 x out_addr[11:0] (register), bit for
//                                 bit the bank's train_triple_offset
//   out_store         out 1       its store bit (register)
//
// WORKED EXAMPLE (single-port core: at most one record per cycle):
//   load at 0x1010 on port 0 in c0 -> capture_valid_q[0] = 1 in c0+1;
//   the queue is empty, so the record goes straight to out_* in c0+2,
//   with out_triple_offset = 3 x 0x010 = 0x030. The queue only fills
//   when two or three ports send in the same cycle: ports 0 and 2 in
//   c0 -> port 0's record in out_* in c0+2, port 2's in the queue, then
//   in out_* in c0+3.
//
// LOGIC LEVELS (T-9, estimates, all from flops; ~17-21 ps per level):
//   control: rank of a lane = count of the valid lanes below it 2;
//   place = write pointer + rank - bypass 4; place decode and room
//   compare 2; data AND-OR of PORTS lanes 2 = about 10 to the queue
//   places (critical path: capture_valid_q -> rank -> place -> place
//   write enable, about 10 levels, 170-210 ps + flop overhead).
//   3 x page offset: a 14-bit add per lane from the capture flops, in
//   parallel with the rank (fast adder about 6 levels). It is stored in
//   the queue places beside the record (record 129 -> 143 bits), so:
//     place data   = add 6 + lane AND-OR 2 = about 8 (control: 10)
//     out_* from a waiting record = DEPTH:1 select 3 + 2:1 1 = 4 (the
//                    triple is just 14 more bits of the same select)
//     out_* bypass = add 6 + first-lane AND-OR 2 + 2:1 1 = about 9
//                    (out_addr: rank 2 + AND-OR 2 + 2:1 1 = 5)
//   So the longest path of the queue stays the place write (about 10);
//   the new out_triple_offset bypass (about 9) is below it.
//
// ASSUMPTIONS (V-9.2): A1 DEPTH is a power of two and >= PORTS. A2 the
//   prefetchers take out_* in every cycle (stride and stream always do;
//   SMS has its own FIFO). A3 a record is lost only if more than DEPTH
//   records wait. In this synthesis version losses are NOT counted (the
//   loss counter and the L1D_DEBUG checks of PREFETCH_WORK are removed,
//   SYNTH_RULES S-5); the queue behaves the same otherwise. With one
//   request per cycle the queue never holds a record. A4 the page
//   offset (PAGE_BYTES) is narrower than ADDR_WIDTH.
// ==========================================================================
`ifndef L1D_PF3_TRAIN_QUEUE_V
`define L1D_PF3_TRAIN_QUEUE_V
`default_nettype none

module l1d_pf3_train_queue #(
    // ---- parameters first, each with its default (V-7.10) ----
    parameter PORTS      = 3,    // default 3 ports: 0, 1 loads, 2 stores
    parameter PC_WIDTH   = 64,   // default 64 bits: instruction PC
    parameter ADDR_WIDTH = 64,   // default 64 bits: byte address
    parameter DEPTH      = 8,    // default 8 records: queue places
    parameter PAGE_BYTES = 4096  // default 4096 bytes: stride page
) (
    // ---- clock and reset ----
    input  wire                        clk,        // clock, rising edge
    input  wire                        rst,        // sync reset, high
    input  wire                        pf_enable,  // 1 = prefetching on
    // ---- records from the port front (pins, cycle c0) ----
    // PORTS = 3: port p has a record
    input  wire [PORTS-1:0]            in_valid,
    // PORTS x PC_WIDTH = 3 x 64: instruction PC
    input  wire [PORTS*PC_WIDTH-1:0]   in_pc,
    // PORTS x ADDR_WIDTH = 3 x 64: byte address
    input  wire [PORTS*ADDR_WIDTH-1:0] in_addr,
    // PORTS = 3: 1 = store
    input  wire [PORTS-1:0]            in_store,
    // ---- record for the prefetchers (register, cycle c0+2) ----
    output reg                         out_valid,  // a record, registered
    // PC_WIDTH = 64 bits, registered
    output reg  [PC_WIDTH-1:0]         out_pc,
    // ADDR_WIDTH = 64 bits, registered
    output reg  [ADDR_WIDTH-1:0]       out_addr,
    // $clog2(PAGE_BYTES) + 2 = 14 bits, registered: 3 x page offset
    output reg  [$clog2(PAGE_BYTES)+1:0] out_triple_offset,
    output reg                         out_store   // store bit, registered
);

    // ---- local constants (value at the default) ----
    localparam PAGE_OFFSET_WIDTH = $clog2(PAGE_BYTES);    // 12 bits
    localparam TRIPLE_WIDTH  = PAGE_OFFSET_WIDTH + 2;     // 14 bits: 3 x
    //   page offset (3 x 4095 = 12285 < 16384)
    localparam CAPTURE_WIDTH = PC_WIDTH + ADDR_WIDTH + 1; // 129 bits:
    //   {store, pc, addr} as captured from the pins
    localparam RECORD_WIDTH  = TRIPLE_WIDTH + CAPTURE_WIDTH; // 143 bits:
    //   {triple, store, pc, addr} kept in a queue place
    localparam PTR_WIDTH     = $clog2(DEPTH);             // 3 bits
    localparam CNT_WIDTH     = $clog2(DEPTH + 1);         // 4 bits: 0..8
    localparam RANK_WIDTH    = $clog2(PORTS + 1);         // 2 bits: 0..3
    localparam [CNT_WIDTH-1:0] DEPTH_CNT = DEPTH;  // 8, CNT_WIDTH = 4 bits
    localparam [PTR_WIDTH-1:0] PTR_ONE   = 1;      // 1, PTR_WIDTH = 3 bits

    // ---- capture flops (c0+1): the pins pass one flop only ----
    reg  [PORTS-1:0]               capture_valid_q;  // 3: lane p captured
    // PORTS x CAPTURE_WIDTH = 3 x 129: {store, pc, addr} per lane
    reg  [PORTS*CAPTURE_WIDTH-1:0] capture_record_q;

    // ---- the queue (records waiting for their turn) ----
    // DEPTH x RECORD_WIDTH = 8 x 143: waiting records
    reg  [RECORD_WIDTH-1:0]  place_record_q [0:DEPTH-1];
    reg  [PTR_WIDTH-1:0]     rd_ptr_q;     // 3 bits: oldest waiting record
    reg  [PTR_WIDTH-1:0]     wr_ptr_q;     // 3 bits: next free place
    reg  [CNT_WIDTH-1:0]     wait_cnt_q;   // 4 bits: records waiting

    // ---- c0+1: decisions from the flops ----
    // PORTS x TRIPLE_WIDTH = 3 x 14: 3 x page offset of lane p
    reg  [PORTS*TRIPLE_WIDTH-1:0]  lane_triple_offset;
    // PORTS x RECORD_WIDTH = 3 x 143: full record of lane p
    reg  [PORTS*RECORD_WIDTH-1:0]  lane_record;
    // PORTS x RANK_WIDTH = 3 x 2: valid lanes below lane p
    reg  [PORTS*RANK_WIDTH-1:0]    lane_rank;
    reg  [RANK_WIDTH-1:0]    capture_cnt;  // 2 bits: lanes captured
    wire                     queue_busy;   // a record waits (goes first)
    wire                     bypass_first; // first lane goes straight out
    wire [CNT_WIDTH-1:0]     free_places;  // 4 bits: free after the pop
    reg  [PORTS-1:0]         lane_to_queue; // 3: lane p goes into the queue
    // PORTS x PTR_WIDTH = 3 x 3: place lane p writes
    reg  [PORTS*PTR_WIDTH-1:0] lane_place_idx;
    reg  [RANK_WIDTH-1:0]    queued_cnt;   // 2 bits: lanes written now
    reg  [DEPTH-1:0]         place_wr_en;  // 8: place s is written
    // DEPTH x RECORD_WIDTH = 8 x 143: data for place s
    reg  [DEPTH*RECORD_WIDTH-1:0] place_wr_data;
    reg  [RECORD_WIDTH-1:0]  first_record; // 143 bits: lowest captured lane
    wire [RECORD_WIDTH-1:0]  head_record;  // 143 bits: oldest waiting one
    wire [RECORD_WIDTH-1:0]  next_record;  // 143 bits: record for out_*
    wire                     next_valid;   // out_* gets a record

    // ======================================================================
    // c0 -> c0+1: capture the pins (valid gated by pf_enable)
    // ======================================================================
    always @(posedge clk) begin : capture_proc
        integer port_idx; // walks the ports
        if (rst) begin
            capture_valid_q <= {PORTS{1'b0}};
        end
        else begin
            // a record only while prefetching is on
            capture_valid_q <= in_valid & {PORTS{pf_enable}};
        end // else (rst)
        // wide data loads every cycle; capture_valid_q qualifies it
        for (port_idx = 0; port_idx < PORTS; port_idx = port_idx + 1) begin
            capture_record_q[port_idx*CAPTURE_WIDTH +: CAPTURE_WIDTH] <= {
                in_store[port_idx],
                in_pc[port_idx*PC_WIDTH +: PC_WIDTH],
                in_addr[port_idx*ADDR_WIDTH +: ADDR_WIDTH]};
        end // for port_idx
    end // always capture_proc

    // ======================================================================
    // c0+1: 3 x page offset of every captured lane (from the flops, in
    // parallel with the rank), the same add as the bank's 2g5-5 value
    // s2_triple_offset: {2'b00, lo} + {1'b0, lo, 1'b0}, lo = the low
    // PAGE_OFFSET_WIDTH = 12 bits of the address; then the full record
    // ======================================================================
    always @* begin : lane_triple_proc
        integer lane_idx; // walks the lanes
        // PAGE_OFFSET_WIDTH = 12 bits: page offset of this lane
        reg [PAGE_OFFSET_WIDTH-1:0] page_offset;
        lane_triple_offset = {(PORTS*TRIPLE_WIDTH){1'b0}};
        lane_record        = {(PORTS*RECORD_WIDTH){1'b0}};
        for (lane_idx = 0; lane_idx < PORTS; lane_idx = lane_idx + 1) begin
            // the address is the low ADDR_WIDTH bits of the lane's record
            page_offset = capture_record_q[lane_idx*CAPTURE_WIDTH
                                           +: PAGE_OFFSET_WIDTH];
            // offset + 2 x offset, TRIPLE_WIDTH = 14 bits (no overflow)
            lane_triple_offset[lane_idx*TRIPLE_WIDTH +: TRIPLE_WIDTH] =
                {2'b00, page_offset} + {1'b0, page_offset, 1'b0};
            // record kept in a place: {triple, store, pc, addr}
            lane_record[lane_idx*RECORD_WIDTH +: RECORD_WIDTH] = {
                lane_triple_offset[lane_idx*TRIPLE_WIDTH +: TRIPLE_WIDTH],
                capture_record_q[lane_idx*CAPTURE_WIDTH +: CAPTURE_WIDTH]};
        end // for lane_idx
    end // always lane_triple_proc

    // ======================================================================
    // c0+1: rank of each captured lane (port order = arrival order)
    // ======================================================================
    always @* begin : rank_proc
        integer lane_idx;              // walks the lanes
        reg [RANK_WIDTH-1:0] seen_cnt; // 2 bits: valid lanes seen below
        seen_cnt  = {RANK_WIDTH{1'b0}};
        lane_rank = {(PORTS*RANK_WIDTH){1'b0}};
        for (lane_idx = 0; lane_idx < PORTS; lane_idx = lane_idx + 1) begin
            // lane p's rank: how many valid lanes come before it
            lane_rank[lane_idx*RANK_WIDTH +: RANK_WIDTH] = seen_cnt;
            seen_cnt = seen_cnt
                + {{(RANK_WIDTH-1){1'b0}}, capture_valid_q[lane_idx]};
        end // for lane_idx
        capture_cnt = seen_cnt;
    end // always rank_proc

    // a waiting record is older than every captured one: it goes out
    // first, and every captured lane joins the queue behind it
    assign queue_busy   = (wait_cnt_q != {CNT_WIDTH{1'b0}});
    // with an empty queue the lowest captured lane goes straight out
    assign bypass_first = ~queue_busy;
    // places free once this cycle's pop (if any) is done
    assign free_places  = DEPTH_CNT - wait_cnt_q
                          + {{(CNT_WIDTH-1){1'b0}}, queue_busy};

    // ======================================================================
    // c0+1: which lane goes where (bypass, queue place, or lost)
    // ======================================================================
    always @* begin : place_proc
        integer lane_idx;                  // walks the lanes
        reg [RANK_WIDTH-1:0] rank_one;     // 2 bits: this lane's rank
        reg [RANK_WIDTH-1:0] order_idx;    // 2 bits: order among queued
        reg [CNT_WIDTH-1:0]  order_wide;   // 4 bits: the same, wide
        lane_to_queue  = {PORTS{1'b0}};
        lane_place_idx = {(PORTS*PTR_WIDTH){1'b0}};
        queued_cnt     = {RANK_WIDTH{1'b0}};
        for (lane_idx = 0; lane_idx < PORTS; lane_idx = lane_idx + 1) begin
            rank_one   = lane_rank[lane_idx*RANK_WIDTH +: RANK_WIDTH];
            // the bypassed lane (rank 0, empty queue) takes no place
            order_idx  = rank_one - {{(RANK_WIDTH-1){1'b0}}, bypass_first};
            order_wide = {{(CNT_WIDTH-RANK_WIDTH){1'b0}}, order_idx};
            if (capture_valid_q[lane_idx]
                && !(bypass_first && (rank_one == {RANK_WIDTH{1'b0}}))
                && (order_wide < free_places)) begin
                // a free place: lane joins the queue at its turn (a lane
                // with no free place is lost, A3, and not counted)
                lane_to_queue[lane_idx] = 1'b1;
                // order taken from the zero-extended order_wide: RANK_WIDTH
                // = 2 < PTR_WIDTH = 3, so order_idx[PTR_WIDTH-1:0] (as in
                // PREFETCH_WORK) would read an out-of-range bit (x in
                // simulation); the value meant is the zero-extended order
                lane_place_idx[lane_idx*PTR_WIDTH +: PTR_WIDTH] =
                    wr_ptr_q + order_wide[PTR_WIDTH-1:0];
                queued_cnt = queued_cnt + {{(RANK_WIDTH-1){1'b0}}, 1'b1};
            end // if (lane to queue)
        end // for lane_idx
    end // always place_proc

    // ---- write enable and data of every place (one-hot AND-OR) ----
    always @* begin : place_write_proc
        integer place_idx; // walks the queue places
        integer lane_idx;  // walks the lanes
        place_wr_en   = {DEPTH{1'b0}};
        place_wr_data = {(DEPTH*RECORD_WIDTH){1'b0}};
        for (place_idx = 0; place_idx < DEPTH; place_idx = place_idx + 1) begin
            for (lane_idx = 0; lane_idx < PORTS; lane_idx = lane_idx + 1) begin
                if (lane_to_queue[lane_idx]
                    && (lane_place_idx[lane_idx*PTR_WIDTH +: PTR_WIDTH]
                        == place_idx[PTR_WIDTH-1:0])) begin
                    // at most one lane writes a place (distinct places)
                    place_wr_en[place_idx] = 1'b1;
                    place_wr_data[place_idx*RECORD_WIDTH +: RECORD_WIDTH] =
                        place_wr_data[place_idx*RECORD_WIDTH +: RECORD_WIDTH]
                        | lane_record[lane_idx*RECORD_WIDTH +: RECORD_WIDTH];
                end // if (lane writes this place)
            end // for lane_idx
        end // for place_idx
    end // always place_write_proc

    // ---- the lowest captured lane (used when the queue is empty) ----
    always @* begin : first_proc
        integer lane_idx; // walks the lanes
        first_record = {RECORD_WIDTH{1'b0}};
        for (lane_idx = 0; lane_idx < PORTS; lane_idx = lane_idx + 1) begin
            // rank 0 marks the lowest valid lane (one-hot AND-OR)
            if (capture_valid_q[lane_idx]
                && (lane_rank[lane_idx*RANK_WIDTH +: RANK_WIDTH]
                    == {RANK_WIDTH{1'b0}})) begin
                first_record =
                    lane_record[lane_idx*RECORD_WIDTH +: RECORD_WIDTH];
            end // if (lowest lane)
        end // for lane_idx
    end // always first_proc

    // oldest waiting record first, else the lowest captured lane
    assign head_record = place_record_q[rd_ptr_q];
    assign next_record = queue_busy ? head_record : first_record;
    assign next_valid  = queue_busy | (capture_cnt != {RANK_WIDTH{1'b0}});

    // ======================================================================
    // c0+1 -> c0+2: queue places, pointers, output register
    // ======================================================================
    always @(posedge clk) begin : queue_control_proc
        if (rst || !pf_enable) begin
            // reset or prefetch off: empty queue, no record out
            rd_ptr_q   <= {PTR_WIDTH{1'b0}};
            wr_ptr_q   <= {PTR_WIDTH{1'b0}};
            wait_cnt_q <= {CNT_WIDTH{1'b0}};
            out_valid  <= 1'b0;
        end
        else begin
            // pop the oldest record if one waited (it goes to out_*)
            if (queue_busy) begin
                rd_ptr_q <= rd_ptr_q + PTR_ONE;
            end // if (queue_busy)
            // the queued lanes took consecutive places
            wr_ptr_q   <= wr_ptr_q
                          + {{(PTR_WIDTH-RANK_WIDTH){1'b0}}, queued_cnt};
            wait_cnt_q <= wait_cnt_q - {{(CNT_WIDTH-1){1'b0}}, queue_busy}
                          + {{(CNT_WIDTH-RANK_WIDTH){1'b0}}, queued_cnt};
            out_valid  <= next_valid;
        end // else (run)
    end // always queue_control_proc

    always @(posedge clk) begin : queue_data_proc
        integer place_idx; // walks the queue places
        for (place_idx = 0; place_idx < DEPTH; place_idx = place_idx + 1) begin
            if (place_wr_en[place_idx]) begin
                // a captured record takes its place
                place_record_q[place_idx] <=
                    place_wr_data[place_idx*RECORD_WIDTH +: RECORD_WIDTH];
            end // if (write)
        end // for place_idx
        // the record for the prefetchers; out_valid qualifies it
        // layout {triple 14, store 1, pc 64, addr 64}
        out_triple_offset <= next_record[CAPTURE_WIDTH +: TRIPLE_WIDTH];
        out_store         <= next_record[CAPTURE_WIDTH-1];
        out_pc            <= next_record[ADDR_WIDTH +: PC_WIDTH];
        out_addr          <= next_record[ADDR_WIDTH-1:0];
    end // always queue_data_proc

endmodule

`default_nettype wire
`endif // L1D_PF3_TRAIN_QUEUE_V
