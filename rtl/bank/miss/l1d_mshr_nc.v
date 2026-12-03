// ============================================================================
// l1d_mshr_nc.v  -  the NON-CACHEABLE entries of one bank
// ============================================================================
// IN SIMPLE WORDS
//   Some accesses must NOT use the cache: device registers, I/O (the CPU marks them cpu_request_cacheable = 0). Such a
//   request never looks at the cache arrays and never changes them. Stage 2 hands it to this unit, which performs it as
//   ONE single-beat AXI access and answers the CPU through an "MSHR response (2)":
//        load : AXI read (one beat, access size)               -> R beat  -> load data, bytes from bit 0
//        store: AXI write address + data (one beat, strobes = the bytes written) -> B response -> store acknowledge
//
//   The AXI address is the CPU address UNCHANGED (e.g. 0x29FF8) and AxSIZE is the access size (0..3 = 1/2/4/8 bytes).
//   The byte lane inside the beat comes from the low address bits (read: where to pick the data; write: the strobes).
//
// THE QUEUE  (question from an earlier session: "what is the FIFO in l1d_mshr_nc?")
//   Up to MSHR_NC_ENTRIES (2) requests wait in a small FIFO (l1d_fifo u_request_fifo). That FIFO IS the set of non-cacheable
//   entries: a request occupies one place from allocation until its answer is taken. The requests are done STRICTLY
//   ONE AT A TIME AND IN ORDER by the head state machine, so device accesses are never merged or reordered.
//   When the queue is full, can_allocate = 0 and Stage 2 makes the request's seat wait (seat state WNC) until the
//   queue pops (entry_freed_pulse).
//   The AXI id of such an access is { nc = 1, bank, 0 }.
//
// THE HEAD STATE MACHINE   (named states H_*)
//   HEAD_IDLE   nothing in progress                                  --queue not empty--> HEAD_ISSUE
//   HEAD_ISSUE  the AXI read, or write address + data, is offered     --axi_*_req_ready--> HEAD_WAIT
//   HEAD_WAIT   waiting for the R beat (load) or the B response (store) --> HEAD_RESPOND
//   HEAD_RESPOND   the answer is ready for Stage 3 (response_valid)      --response_taken--> HEAD_IDLE (queue pops)
//   It is a Moore machine (outputs depend on the state).
//
// LIMITS
//   A younger NC request that is already in the pipeline when the queue pops can take the freed place before an older
//   seat in WNC is granted again, so NC accesses may enter the queue out of arrival order. (Observation from code
//   reading, not simulated; for the user to decide whether the LSU's NC ordering makes it matter.)
//
// PORTS (new name, old name, meaning)
//   allocate_valid                       (was alloc)                    queue a non-cacheable request
//   allocate_seat                        (was a_seat)                   LSU seat of the request
//   allocate_is_write                    (was a_rd_wr)                  the request is a store
//   allocate_access_size                 (was a_size)                   request size
//   allocate_master_id                   (was a_mid)                    request master id
//   allocate_rob_index                   (was a_idx)                    request ROB index
//   allocate_port                        (new in A2)                    request port of the request (queued, sent back in the response)
//   allocate_addr                        (was port_a_addr)                   exact byte address
//   allocate_store_data                  (was port_a_wr_data)                  store data
//   can_allocate                         (was can_alloc)                the queue has a free place
//   axi_read_req_valid                   (was rd_valid)                 the head wants to send an AXI read
//   axi_read_req_ready                   (was rd_ready)                 the read channel takes it
//   axi_read_req_addr                    (was rd_addr)                  byte address
//   axi_read_req_size                    (was rd_size)                  AxSIZE
//   axi_read_beat_valid                  (was r_valid)                  the read beat arrived
//   axi_read_beat_data                   (was r_data)                   beat data
//   axi_read_beat_error                  (was r_err)                    error response
//   axi_write_req_valid                  (was wr_valid)                 the head wants to send an AXI write
//   axi_write_req_ready                  (was wr_ready)                 the write channel takes it
//   axi_write_req_addr                   (was wr_addr)                  byte address
//   axi_write_req_size                   (was wr_size)                  AxSIZE
//   axi_write_req_data                   (was wr_data)                  beat data (store data on its byte lanes)
//   axi_write_req_strobe                 (was wr_strb)                  byte strobes
//   axi_write_rsp_valid                 (was b_valid)                  the write response arrived
//   axi_write_rsp_error                 (was b_err)                    error response
//   response_valid                       (was resp_valid)               the head has a response for Stage 3
//   response_packet                      (was resp_pkt)                 the response packet
//   response_seat                        (was resp_seat)                LSU seat of the response
//   response_taken                       (was resp_ack)                 Stage 3 took the response
//   queue_empty                          (was empty)                    no non-cacheable request is queued
//   entry_freed_pulse                    (was freed)                    one-cycle pulse: a queue place became free
//
// VERILOG WORDS USED IN THIS FILE
//   {a, b, c}               glue the fields into one packet (queue entry: seat, rd_wr, size, master id, index, address, data)
//   fifo_head[QUEUE_ADDR_LSB +: ADDR_WIDTH]  the address field of the queue entry at the head
//   wdata_ext << {lane, 3'b000}   shift the store data to its byte lane (lane x 8 bits)
// ============================================================================

`default_nettype none
`include "l1d_defines.vh"

module l1d_mshr_nc #(`L1D_PARAMS) (
    clk, rst,
    allocate_valid, allocate_seat, allocate_is_write, allocate_access_size, allocate_master_id, allocate_rob_index, allocate_port, allocate_addr, allocate_store_data, can_allocate,
    axi_read_req_valid, axi_read_req_ready, axi_read_req_addr, axi_read_req_size,
    axi_read_beat_valid, axi_read_beat_data, axi_read_beat_error,
    axi_write_req_valid, axi_write_req_ready, axi_write_req_addr, axi_write_req_size, axi_write_req_data, axi_write_req_strobe,
    axi_write_rsp_valid, axi_write_rsp_error,
    response_valid, response_packet, response_seat, response_taken,
    queue_empty, entry_freed_pulse
);
    `include "l1d_encodings.vh"
    `include "l1d_fields.vh"

    // queue depth (at least 2 because l1d_fifo needs DEPTH >= 2)
    localparam QUEUE_DEPTH = (MSHR_NC_ENTRIES < 2) ? 2 : MSHR_NC_ENTRIES;
    // queued entry: | port | seat | rd_wr | size | master_id | idx | addr | wdata |
    // layout of one queue entry (highest field first): | port | seat | rd_wr | size | master_id | idx | addr | wdata |   (port added in A2)
    localparam QUEUE_STORE_DATA_LSB = 0;
    localparam QUEUE_ADDR_LSB  = QUEUE_STORE_DATA_LSB + WRITE_DATA_WIDTH;
    localparam QUEUE_ROB_IDX_LSB   = QUEUE_ADDR_LSB  + ADDR_WIDTH;
    localparam QUEUE_MASTER_ID_LSB   = QUEUE_ROB_IDX_LSB   + ROB_IDX_WIDTH;
    localparam QUEUE_SIZE_LSB  = QUEUE_MASTER_ID_LSB   + MASTER_ID_WIDTH;
    localparam QUEUE_IS_WRITE_BIT  = QUEUE_SIZE_LSB  + ACCESS_SIZE_WIDTH;
    localparam QUEUE_SEAT_LSB  = QUEUE_IS_WRITE_BIT  + 1;
    localparam QUEUE_PORT_LSB  = QUEUE_SEAT_LSB  + SEAT_IDX_WIDTH;               // first bit of the request port field
    localparam QUEUE_ENTRY_WIDTH     = QUEUE_PORT_LSB  + PORT_IDX_WIDTH;               // whole entry width (PORT_IDX_WIDTH = 2 bits added for the 4 request ports)

    input  wire                        clk;               // clock: all registers change on its rising edge
    input  wire                        rst;               // synchronous reset, active high (control state goes to its idle value)
    // allocation (Stage 2)
    input  wire                        allocate_valid;    // queue a non-cacheable request
    input  wire [SEAT_IDX_WIDTH-1:0]           allocate_seat;     // LSU seat of the request
    input  wire                        allocate_is_write; // the request is a store
    input  wire [ACCESS_SIZE_WIDTH-1:0]    allocate_access_size;  // request size
    input  wire [MASTER_ID_WIDTH-1:0]   allocate_master_id;  // request master id
    input  wire [ROB_IDX_WIDTH-1:0]         allocate_rob_index;  // request ROB index
    input  wire [PORT_IDX_WIDTH-1:0]           allocate_port;     // request port of the request, PORT_IDX_WIDTH = 2 bits (4 ports)
    input  wire [ADDR_WIDTH-1:0]           allocate_addr;     // exact byte address
    input  wire [WRITE_DATA_WIDTH-1:0] allocate_store_data;  // store data
    output wire                        can_allocate;      // the queue has a free place
    // AXI read (single beat)
    output wire                        axi_read_req_valid;  // the head wants to send an AXI read
    input  wire                        axi_read_req_ready;  // the read channel takes it
    output wire [ADDR_WIDTH-1:0]           axi_read_req_addr; // byte address
    output wire [2:0]                  axi_read_req_size; // AxSIZE
    input  wire                        axi_read_beat_valid;  // the read beat arrived
    input  wire [AXI_DATA_WIDTH-1:0]       axi_read_beat_data;  // beat data
    input  wire                        axi_read_beat_error;  // error response
    // AXI write (single beat)
    output wire                        axi_write_req_valid;  // the head wants to send an AXI write
    input  wire                        axi_write_req_ready;  // the write channel takes it
    output wire [ADDR_WIDTH-1:0]           axi_write_req_addr;  // byte address
    output wire [2:0]                  axi_write_req_size;  // AxSIZE
    output wire [AXI_DATA_WIDTH-1:0]       axi_write_req_data;  // beat data (store data on its byte lanes)
    output wire [AXI_STROBE_WIDTH-1:0]       axi_write_req_strobe;  // byte strobes
    input  wire                        axi_write_rsp_valid;  // the write response arrived
    input  wire                        axi_write_rsp_error;  // error response
    // response (2) to Stage 3
    output wire                        response_valid;    // the head has a response for Stage 3
    output wire [RSP_WIDTH-1:0]           response_packet;   // the response packet
    output wire [SEAT_IDX_WIDTH-1:0]           response_seat;     // LSU seat of the response
    input  wire                        response_taken;    // Stage 3 took the response
    // status
    output wire                        queue_empty;       // no non-cacheable request is queued
    output wire                        entry_freed_pulse; // one-cycle pulse: a queue place became free

    // ---------------- queue ----------------
    // ---- the queue of waiting non-cacheable requests ----
    wire [QUEUE_ENTRY_WIDTH-1:0] fifo_head;
    wire           fifo_empty, fifo_full;
    wire           fifo_pop;
    wire [$clog2(QUEUE_DEPTH + 1)-1:0] request_fifo_free_slots_next_unused;   // u_request_fifo free_slots_next, not read (can_allocate uses fifo_full / used_places_cnt), 2 bits at QUEUE_DEPTH = 2

    // push = allocation by Stage 2, pop = when the head's answer is taken; the head is visible on `head` without a read delay
    l1d_fifo #(.WIDTH(QUEUE_ENTRY_WIDTH), .DEPTH(QUEUE_DEPTH)) u_request_fifo (
        .clk        (clk),
        .rst        (rst),
        .push       (allocate_valid),
        .data_write (allocate_valid),
        .push_data  ({allocate_port, allocate_seat, allocate_is_write, allocate_access_size, allocate_master_id, allocate_rob_index, allocate_addr, allocate_store_data}),
        .pop        (fifo_pop),
        .front_data (fifo_head),
        .empty      (fifo_empty),
        .full       (fifo_full),
        .used_slots (),
        .free_slots (),
        .free_slots_next (request_fifo_free_slots_next_unused)
    );
    // MSHR_NC_ENTRIES = 1 still uses a 2-deep FIFO, so limit the count here
    reg [1:0] used_places_cnt;                                     // number of used places, counted separately because MSHR_NC_ENTRIES = 1 still uses a 2-deep FIFO
    assign can_allocate = (MSHR_NC_ENTRIES < 2) ? (used_places_cnt == 2'd0) : !fifo_full;

    // the fields of the HEAD entry (h_ = head): address, store data, size, direction, and the byte lane inside the AXI beat
    // TIMING OPT (N-2, session 41): the head entry is copied to a register in EVERY cycle (head_q), and the request outputs, the state
    // machine and the response read the copy, not the FIFO's front mux. The copy equals the head in every state except HEAD_IDLE: the head
    // is the same entry from the cycle before HEAD_ISSUE (HEAD_IDLE with the queue not empty) until it is popped in HEAD_RESPOND, and only a pop
    // changes the front of a non-empty FIFO. In HEAD_IDLE the request and response outputs are not valid, so nobody reads them.
    // The byte lane and the access size are also kept as one-hot / mask registers (lane_onehot_q, size_byte_mask_q), so the write strobe, the shifted
    // write data and the load data are AND-OR selects (no adder, compare or shifter behind the head).
    localparam STORE_WORD_BYTES = WRITE_DATA_WIDTH / 8;               // bytes of the CPU data, STORE_WORD_BYTES = 8
    reg  [QUEUE_ENTRY_WIDTH-1:0]              head_q;                     // copy of the head entry, QUEUE_ENTRY_WIDTH = 141 bits (139 + PORT_IDX_WIDTH = 2)
    reg  [AXI_STROBE_WIDTH-1:0]       lane_onehot_q;                  // one-hot byte lane of the head inside the beat, AXI_STROBE_WIDTH = 16 bits
    reg  [STORE_WORD_BYTES-1:0]           size_byte_mask_q;                      // size_byte_mask_q[k] = byte k is inside the access size of the head, STORE_WORD_BYTES = 8 bits
    wire [AXI_BYTE_OFFSET_WIDTH-1:0]        fifo_head_lane = fifo_head[QUEUE_ADDR_LSB +: AXI_BYTE_OFFSET_WIDTH];                  // byte lane of the FIFO head, AXI_BYTE_OFFSET_WIDTH = 4 bits
    wire [ACCESS_SIZE_WIDTH-1:0]    fifo_head_size = fifo_head[QUEUE_SIZE_LSB +: ACCESS_SIZE_WIDTH];              // access size of the FIFO head, ACCESS_SIZE_WIDTH = 2 bits
    integer head_byte_idx;
    always @(posedge clk) begin
        head_q <= fifo_head;
        for (head_byte_idx = 0; head_byte_idx < AXI_STROBE_WIDTH; head_byte_idx = head_byte_idx + 1)
            lane_onehot_q[head_byte_idx] <= (fifo_head_lane == head_byte_idx[AXI_BYTE_OFFSET_WIDTH-1:0]);   // head_byte_idx = 0 .. AXI_STROBE_WIDTH-1 = 0 .. 15 fits AXI_BYTE_OFFSET_WIDTH = 4 bits
        for (head_byte_idx = 0; head_byte_idx < STORE_WORD_BYTES; head_byte_idx = head_byte_idx + 1)
            size_byte_mask_q[head_byte_idx] <= (head_byte_idx < (1 << fifo_head_size));
    end
    wire [ADDR_WIDTH-1:0]           head_addr  = head_q[QUEUE_ADDR_LSB +: ADDR_WIDTH];
    wire [WRITE_DATA_WIDTH-1:0] head_store_data = head_q[QUEUE_STORE_DATA_LSB +: WRITE_DATA_WIDTH];
    wire [ACCESS_SIZE_WIDTH-1:0]    head_access_size  = head_q[QUEUE_SIZE_LSB +: ACCESS_SIZE_WIDTH];
    wire                        head_is_write = head_q[QUEUE_IS_WRITE_BIT];

    // ---------------- head state machine ----------------
    localparam [1:0] HEAD_IDLE  = 2'd0;   // nothing in progress
    localparam [1:0] HEAD_ISSUE = 2'd1;   // AR, or AW + W, offered
    localparam [1:0] HEAD_WAIT  = 2'd2;   // waiting for R or B
    localparam [1:0] HEAD_RESPOND  = 2'd3;   // answer ready for Stage 3

    reg [1:0]            head_state;                              // head state (H_*)
    reg [AXI_DATA_WIDTH-1:0] read_beat;                           // the data beat of a load, kept for the response
    reg                  head_error;                            // the R or B response of the head had an error

    // ---- the head state machine and the used-places counter (clocked) ----
    always @(posedge clk) begin
        if (rst) begin
            head_state     <= HEAD_IDLE;
            head_error   <= 1'b0;
            used_places_cnt <= 2'd0;
        end else begin
            case ({allocate_valid, fifo_pop})
                2'b10:   used_places_cnt <= used_places_cnt + 1'b1;
                2'b01:   used_places_cnt <= used_places_cnt - 1'b1;
                default: used_places_cnt <= used_places_cnt;
            endcase
            case (head_state)
                HEAD_IDLE:  if (!fifo_empty) head_state <= HEAD_ISSUE;
                HEAD_ISSUE: if ((head_is_write == OPERATION_READ) ? axi_read_req_ready : axi_write_req_ready) head_state <= HEAD_WAIT;
                HEAD_WAIT: begin
                    if (head_is_write == OPERATION_READ && axi_read_beat_valid) begin
                        read_beat <= axi_read_beat_data;
                        head_error  <= axi_read_beat_error;
                        head_state    <= HEAD_RESPOND;
                    end else if (head_is_write == OPERATION_WRITE && axi_write_rsp_valid) begin
                        head_error  <= axi_write_rsp_error;
                        head_state    <= HEAD_RESPOND;
                    end
                end
                HEAD_RESPOND:  if (response_taken) head_state <= HEAD_IDLE;
                default: head_state <= HEAD_IDLE;
            endcase
        end
    end

    // the queue pops (and an entry is freed) when the head's answer is taken by Stage 3
    assign fifo_pop = (head_state == HEAD_RESPOND) && response_taken;
    assign entry_freed_pulse = fifo_pop;
    assign queue_empty = fifo_empty;

    // ---------------- AXI requests ----------------
    // ---- AXI requests of the head: strobes = the bytes of the access on their lane ----
    // write strobe: byte i is written when i = lane + k for a byte k inside the access (the old (i >= lane) && (i < lane + nbytes));
    // write data: byte k of the CPU data goes to byte lane + k of the beat (the old wdata << {lane, 3'b000}); both cut at the beat end.
    integer beat_byte_idx, store_byte_idx;
    reg [AXI_STROBE_WIDTH-1:0] write_strobe;                              // AXI_STROBE_WIDTH = 16 bits
    reg [AXI_DATA_WIDTH-1:0] write_beat_data;                          // AXI_DATA_WIDTH = 128 bits
    always @* begin
        for (beat_byte_idx = 0; beat_byte_idx < AXI_STROBE_WIDTH; beat_byte_idx = beat_byte_idx + 1) begin
            write_strobe[beat_byte_idx]          = 1'b0;
            write_beat_data[beat_byte_idx*8 +: 8] = 8'h00;
            for (store_byte_idx = 0; store_byte_idx < STORE_WORD_BYTES; store_byte_idx = store_byte_idx + 1)
                if (beat_byte_idx - store_byte_idx >= 0) begin
                    write_strobe[beat_byte_idx]            = write_strobe[beat_byte_idx] | (lane_onehot_q[beat_byte_idx-store_byte_idx] & size_byte_mask_q[store_byte_idx]);
                    write_beat_data[beat_byte_idx*8 +: 8] = write_beat_data[beat_byte_idx*8 +: 8] | ({8{lane_onehot_q[beat_byte_idx-store_byte_idx]}} & head_store_data[store_byte_idx*8 +: 8]);
                end
        end
    end

    // the head offers an AXI read (load) or write (store) while in HEAD_ISSUE
    assign axi_read_req_valid = (head_state == HEAD_ISSUE) && (head_is_write == OPERATION_READ);
    // exact LSU address, LSU access size (1 / 2 / 4 / 8 bytes -> AxSIZE 0..3);
    // data and strobe sit on the byte lanes of that address
    wire [2:0] head_axi_size = {1'b0, head_access_size};                   // zero-extended: ACCESS_SIZE_WIDTH = 2 bits + 1 zero = 3-bit AXI size (0 .. 3)

    assign axi_read_req_addr  = head_addr;
    assign axi_read_req_size  = head_axi_size;
    assign axi_write_req_valid = (head_state == HEAD_ISSUE) && (head_is_write == OPERATION_WRITE);
    assign axi_write_req_addr  = head_addr;
    assign axi_write_req_size  = head_axi_size;
    assign axi_write_req_data  = write_beat_data;
    assign axi_write_req_strobe  = write_strobe;

    // ---------------- response ----------------
    // ---- response: pick the loaded bytes out of the data beat (l1d_resp_gen on ONE beat instead of a line) ----
    // load data (the function of l1d_resp_gen on the beat): byte k = beat byte lane + k when k is inside the access and lane + k is inside
    // the beat, else 0; as an AND-OR with the one-hot lane and the size mask
    reg [WRITE_DATA_WIDTH-1:0] load_data;                   // WRITE_DATA_WIDTH = 64 bits
    integer load_byte_idx, lane_idx;
    always @* begin
        for (load_byte_idx = 0; load_byte_idx < STORE_WORD_BYTES; load_byte_idx = load_byte_idx + 1) begin
            load_data[load_byte_idx*8 +: 8] = 8'h00;
            for (lane_idx = 0; lane_idx < AXI_STROBE_WIDTH; lane_idx = lane_idx + 1)
                if (lane_idx + load_byte_idx < AXI_STROBE_WIDTH)
                    load_data[load_byte_idx*8 +: 8] = load_data[load_byte_idx*8 +: 8] | ({8{size_byte_mask_q[load_byte_idx] & lane_onehot_q[lane_idx]}} & read_beat[(lane_idx+load_byte_idx)*8 +: 8]);
        end
    end

// ---- simulation-only trace: queue entries, head state changes, the AXI access, R / B, protocol checks and STUCK reports ----

    // ---- the answer for Stage 3: seat, packet (port, direction, size, master id, index, data) ----
    assign response_valid = (head_state == HEAD_RESPOND);
    assign response_seat  = head_q[QUEUE_SEAT_LSB +: SEAT_IDX_WIDTH];
    assign response_packet   = {head_q[QUEUE_PORT_LSB +: PORT_IDX_WIDTH], head_is_write, head_access_size, head_q[QUEUE_MASTER_ID_LSB +: MASTER_ID_WIDTH], head_q[QUEUE_ROB_IDX_LSB +: ROB_IDX_WIDTH],
                         (head_is_write == OPERATION_WRITE) ? {WRITE_DATA_WIDTH{1'b0}} : load_data};

endmodule

`default_nettype wire
