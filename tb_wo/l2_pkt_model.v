// ============================================================================
// l2_pkt_model.v  -  behavioural L2 for l1d_top of cache_v7/rtl_wo_wrapper_L2 (TESTBENCH ONLY, never synthesised)
// ============================================================================
// IN SIMPLE WORDS
//   A pretend L2 that speaks the four packets of the document "L2 <-> L1 Interface Packets" plus the three side pins
//   this cache adds (l1_dcache_req_nc, l1_dcache_req_mask, l1d_rsp_err). It holds a small memory of lines, answers every
//   request of the L1D after RSP_LATENCY cycles with the request's TRID, and can send snoop requests (tasks) and collect
//   the snoop answers. Every request and every answer is written into a log that the testbench reads to check them.
//   NEVER RUN: no simulator was available when this file was written (2026-12-03).
//
// CHANNELS (valid / data / ready; transfer when valid && ready; valid stays 1 and the data stable until the transfer)
//   L1 request   in : l1_dcache_req_valid, l1_dcache_req [587:0], side pins l1_dcache_req_nc, l1_dcache_req_mask [63:0]
//                out: s0_dcache_req_ready
//     [587:524] addr 64 | [523] RW | [522:521] MID | [520:515] TRID | [514:3] data 512 | [2] IS | [1] PD | [0] RU
//   L1 response  out: l1d_rsp_valid, l1d_rsp_data [521:0], side pin l1d_rsp_err      in: l1d_rsp_ready
//     [521:520] MID | [519:514] TRID | [513:2] data 512 | [1] IS | [0] PD
//   Snoop request out: l1d_snp_valid, l1d_snp_data [64:0]                             in: l1d_snp_ready
//     [64:5] address 60 (PA[59:0], low 6 bits 0) | [4:2] SID | [1:0] action (00 invalidate, 01 downgrade)
//   Snoop answer in : l1d_ans_valid, l1d_ans_data [515:0]                             out: l1d_ans_ready
//     [515:4] data 512 | [3] dirty | [2:0] SID
//
// BEHAVIOUR
//   Read (RW 0, nc 0)        : the line from memory. RU 1 -> UC (IS 0 PD 0). RU 0 -> UC, or SC (IS 1 PD 0) when
//                              GRANT_SHARED_ON_READ = 1. Hook force_grant_dirty: the NEXT line read gets UD (IS 0 PD 1).
//   NC read (RW 0, nc 1)     : the line with only the masked bytes kept (each at its place), other bytes 0, IS 0 PD 0.
//   Write-back (RW 1, nc 0)  : the whole line is stored; ack = data 0, IS 0, PD 0, same MID / TRID.
//   NC write (RW 1, nc 1)    : only the masked bytes are stored; ack as above.
//   Hook force_error_once    : the NEXT response sent carries l1d_rsp_err = 1.
//   Responses: in request order (OUT_OF_ORDER = 0) or a random ready one (OUT_OF_ORDER = 1), each no earlier than
//   RSP_LATENCY cycles after the request was taken. Rule kept from the cache README section 6 (2): a LINE READ response
//   for a line is held while a snoop on that line is open (offered and not yet answered). Write acks are never held.
//   A dirty snoop answer writes its data into the memory (the L2 takes the dirty line).
//
// MEMORY
//   2**MEM_ADDR_BITS bytes (default 20 = 1 MiB, 16384 lines), indexed by PA[MEM_ADDR_BITS-1:6]. Line L (L = PA[55:6])
//   starts as the pattern: word w (bytes 8w..8w+7) = {8'hA5, L[49:0], w[2:0], 3'b000}. An address outside the memory
//   prints an ERROR. (The task suggested 64 KiB; 1 MiB is used because the eviction tests need WAYS + VC_SLOTS + 4
//   lines of ONE set, and the set stride of the default cache is 16 KiB.)
//
// TASKS (called by the testbench with a hierarchical name, one caller at a time)
//   snoop_send(addr, sid, action)                     offer one snoop and return when it is taken
//   snoop_wait_next(sid, dirty, data)                 return the oldest snoop answer not yet read (timeout: ERROR)
//   snoop_invalidate(addr, sid, dirty, data, sid_out) send + wait, checks the answer SID equals sid
//   snoop_downgrade(addr, sid, dirty, data, sid_out)  same with action 01
//   force_grant_dirty / force_error_once              arm the hooks above
//
// CHECKS MADE BY THE MODEL (each prints a line with "ERROR" and counts model_errors)
//   request valid dropped or packet / side pins changed while not taken (only possible with REQ_READY_PCT < 100);
//   MID of a request not 01; IS = 1 in a request; RU = 1 with RW = 1; PD = 1 with nc = 1; address outside the memory;
//   no free pending place; snoop answer valid dropped or changed while not taken; an answer whose SID has no open snoop
//   (more than one answer per snoop, or a wrong SID); a snoop sent with a SID that is still open; timeouts in the tasks.
// ============================================================================
`timescale 1ns/1ps
`default_nettype none

module l2_pkt_model #(
    parameter RSP_LATENCY          = 10,   // default 10: cycles from taking a request to offering its response (>= 1)
    parameter MEM_ADDR_BITS        = 20,   // default 20: memory of 2**20 bytes = 1 MiB
    parameter GRANT_SHARED_ON_READ = 0,    // default 0: a Read (RU 0) is granted UC; 1 = granted SC (IS 1)
    parameter OUT_OF_ORDER         = 0,    // default 0: responses in request order; 1 = random order among ready ones
    parameter REQ_READY_PCT        = 100,  // default 100: percent of cycles s0_dcache_req_ready is 1
    parameter ANS_READY_PCT        = 100,  // default 100: percent of cycles l1d_ans_ready is 1
    parameter SEED                 = 1,    // default 1: seed of the random choices
    parameter LOG_DEPTH            = 1024, // default 1024: entries of the request log
    parameter ANS_LOG_DEPTH        = 256,  // default 256: entries of the snoop answer log
    parameter TASK_TIMEOUT         = 4000  // default 4000: cycles a task waits before it prints ERROR
) (
    input  wire         clk,                  // clock
    input  wire         rst,                  // synchronous reset, active high
    // L1 request channel (from l1d_top)
    input  wire         l1_dcache_req_valid,  // a request packet is offered
    input  wire [587:0] l1_dcache_req,        // the 588-bit request packet
    input  wire         l1_dcache_req_nc,     // side pin: non-cacheable
    input  wire [63:0]  l1_dcache_req_mask,   // side pin: byte mask
    output reg          s0_dcache_req_ready,  // the model takes the request
    // L1 response channel (to l1d_top)
    output reg          l1d_rsp_valid,        // a response packet is offered
    output reg  [521:0] l1d_rsp_data,         // the 522-bit response packet
    output reg          l1d_rsp_err,          // side pin: error response
    input  wire         l1d_rsp_ready,        // the cache takes the response
    // snoop request channel (to l1d_top)
    output reg          l1d_snp_valid,        // a snoop request is offered
    output reg  [64:0]  l1d_snp_data,         // the 65-bit snoop request
    input  wire         l1d_snp_ready,        // the cache takes the snoop
    // snoop answer channel (from l1d_top)
    input  wire         l1d_ans_valid,        // a snoop answer is offered
    input  wire [515:0] l1d_ans_data,         // the 516-bit snoop answer
    output reg          l1d_ans_ready         // the model takes the answer
);
    // ---- packet field positions (document) ----
    localparam REQ_ADDR_LSB = 524;            // [587:524] address 64
    localparam REQ_RW_BIT   = 523;            // [523] RW
    localparam REQ_MID_LSB  = 521;            // [522:521] MID
    localparam REQ_TRID_LSB = 515;            // [520:515] TRID
    localparam REQ_DATA_LSB = 3;              // [514:3] data 512
    localparam REQ_IS_BIT   = 2;              // [2] IS
    localparam REQ_PD_BIT   = 1;              // [1] PD
    localparam REQ_RU_BIT   = 0;              // [0] RU
    localparam MEM_LINES    = 1 << (MEM_ADDR_BITS - 6);   // 16384 lines at the default
    localparam PEND_DEPTH   = 64;             // one pending place per TRID (64 TRIDs)

    // ---- memory ----
    reg  [511:0] mem [0:MEM_LINES-1];         // line memory, byte k of a line at bits [8k +: 8]

    // ---- request log (read by the testbench) ----
    integer      log_count;                   // number of requests taken so far
    reg  [63:0]  log_addr     [0:LOG_DEPTH-1];   // packet address
    reg          log_rw       [0:LOG_DEPTH-1];   // RW
    reg  [1:0]   log_mid      [0:LOG_DEPTH-1];   // MID
    reg  [5:0]   log_trid     [0:LOG_DEPTH-1];   // TRID
    reg          log_is       [0:LOG_DEPTH-1];   // IS of the request
    reg          log_pd       [0:LOG_DEPTH-1];   // PD of the request
    reg          log_ru       [0:LOG_DEPTH-1];   // RU of the request
    reg          log_nc       [0:LOG_DEPTH-1];   // side pin nc
    reg  [63:0]  log_mask     [0:LOG_DEPTH-1];   // side pin mask
    reg  [511:0] log_data     [0:LOG_DEPTH-1];   // packet data (write-back / NC write)
    integer      log_time     [0:LOG_DEPTH-1];   // cycle the request was taken
    reg          log_answered [0:LOG_DEPTH-1];   // its response was taken by the cache
    reg          log_rsp_is   [0:LOG_DEPTH-1];   // IS sent in its response
    reg          log_rsp_pd   [0:LOG_DEPTH-1];   // PD sent in its response
    reg          log_rsp_err  [0:LOG_DEPTH-1];   // error pin sent with its response
    reg  [511:0] log_rsp_data [0:LOG_DEPTH-1];   // data sent in its response

    // ---- pending responses ----
    reg          pend_valid   [0:PEND_DEPTH-1];  // place holds a response not yet offered
    integer      pend_due     [0:PEND_DEPTH-1];  // first cycle it may be offered
    integer      pend_seq     [0:PEND_DEPTH-1];  // request number (= log index), for the in-order pick
    reg  [521:0] pend_packet  [0:PEND_DEPTH-1];  // the response packet
    reg          pend_line_read [0:PEND_DEPTH-1];// a cacheable line read (held by an open snoop on its line)
    reg  [49:0]  pend_line    [0:PEND_DEPTH-1];  // its line address PA[55:6]
    integer      pend_count;                     // places in use (pending, not yet offered)
    integer      rsp_log_index;                  // log index of the response being offered
    integer      rsp_count;                      // responses taken by the cache

    // ---- hooks ----
    reg          grant_dirty_armed;              // next line read is granted UD
    reg          error_armed;                    // next response carries l1d_rsp_err = 1

    // ---- snoops ----
    reg          snp_open      [0:7];            // per SID: a snoop was offered and is not answered yet
    reg  [49:0]  snp_open_line [0:7];            // per SID: its line address PA[55:6]
    integer      snp_sent_count;                 // snoops taken by the cache
    integer      ans_count;                      // answers taken by the model
    integer      ans_read;                       // answers already returned by snoop_wait_next
    reg  [2:0]   ans_sid   [0:ANS_LOG_DEPTH-1];  // SID of answer n
    reg          ans_dirty [0:ANS_LOG_DEPTH-1];  // dirty bit of answer n
    reg  [511:0] ans_data  [0:ANS_LOG_DEPTH-1];  // data of answer n

    integer      model_errors;                   // ERROR lines printed by the model
    integer      cycle;                          // cycle counter (after reset)
    integer      seed_state;                     // $random state

    // ---- stability checks (valid held, data stable until taken) ----
    reg          req_waiting_q;                  // last cycle: request offered and not taken
    reg  [587:0] req_prev_packet_q;              // its packet
    reg          req_prev_nc_q;                  // its nc pin
    reg  [63:0]  req_prev_mask_q;                // its mask pin
    reg          ans_waiting_q;                  // last cycle: answer offered and not taken
    reg  [515:0] ans_prev_data_q;                // its data

    // ======================================================================
    // pattern of a fresh line (the testbench has the same function)
    // ======================================================================
    function [511:0] pattern_line;
        input [49:0] line_addr;                  // PA[55:6]
        integer w;
        begin
            for (w = 0; w < 8; w = w + 1)
                pattern_line[w*64 +: 64] = {8'hA5, line_addr, w[2:0], 3'b000};
        end
    endfunction

    // memory index of a line address, with the range check
    function integer mem_index;
        input [49:0] line_addr;
        begin
            mem_index = line_addr[MEM_ADDR_BITS-7:0];
        end
    endfunction

    function in_range;
        input [63:0] addr;
        begin
            in_range = ((addr >> MEM_ADDR_BITS) == 64'd0);
        end
    endfunction

    // byte mask expanded to a 512-bit bit mask
    function [511:0] expand_mask;
        input [63:0] mask;
        integer k;
        begin
            for (k = 0; k < 64; k = k + 1)
                expand_mask[k*8 +: 8] = {8{mask[k]}};
        end
    endfunction

    integer init_idx;
    initial begin
        for (init_idx = 0; init_idx < MEM_LINES; init_idx = init_idx + 1)
            mem[init_idx] = pattern_line(init_idx);   // line index = PA[MEM_ADDR_BITS-1:6], upper PA bits 0
        log_count = 0; model_errors = 0; cycle = 0; seed_state = SEED;
        grant_dirty_armed = 1'b0; error_armed = 1'b0;
        snp_sent_count = 0; ans_count = 0; ans_read = 0;
        for (init_idx = 0; init_idx < 8; init_idx = init_idx + 1) begin
            snp_open[init_idx] = 1'b0; snp_open_line[init_idx] = 50'd0;
        end
        for (init_idx = 0; init_idx < PEND_DEPTH; init_idx = init_idx + 1)
            pend_valid[init_idx] = 1'b0;
        pend_count = 0; rsp_log_index = 0; rsp_count = 0;
        s0_dcache_req_ready = 1'b0;
        l1d_rsp_valid = 1'b0; l1d_rsp_data = 522'd0; l1d_rsp_err = 1'b0;
        l1d_snp_valid = 1'b0; l1d_snp_data = 65'd0;
        l1d_ans_ready = 1'b0;
        req_waiting_q = 1'b0; ans_waiting_q = 1'b0;
    end

    // ======================================================================
    // request side + response side (one process: the pending table has one writer)
    // ======================================================================
    reg  [63:0]  rq_addr;          // fields of the request taken this cycle (blocking temporaries)
    reg          rq_rw, rq_is, rq_pd, rq_ru;
    reg  [1:0]   rq_mid;
    reg  [5:0]   rq_trid;
    reg  [511:0] rq_data;
    reg  [511:0] rq_line;          // memory line of the address
    reg  [511:0] rp_data;          // response data
    reg          rp_is, rp_pd;     // response state bits
    integer      rq_index, place, pick, eligible_count, pick_rank, k, s;
    reg          blocked;

    always @(posedge clk) begin : req_rsp_proc
        if (rst) begin
            s0_dcache_req_ready <= 1'b0;
            l1d_rsp_valid       <= 1'b0;
            l1d_rsp_err         <= 1'b0;
            req_waiting_q       <= 1'b0;
        end else begin
            cycle = cycle + 1;
            // ---------------- stability of an offered, not taken request ----------------
            if (req_waiting_q) begin
                if (!l1_dcache_req_valid) begin
                    model_errors = model_errors + 1;
                    $display("ERROR %0t: l2_pkt_model: l1_dcache_req_valid dropped before the request was taken", $time);
                end else if (l1_dcache_req !== req_prev_packet_q || l1_dcache_req_nc !== req_prev_nc_q ||
                             l1_dcache_req_mask !== req_prev_mask_q) begin
                    model_errors = model_errors + 1;
                    $display("ERROR %0t: l2_pkt_model: request packet / side pins changed while waiting for ready", $time);
                end
            end
            req_waiting_q     <= l1_dcache_req_valid && !s0_dcache_req_ready;
            req_prev_packet_q <= l1_dcache_req;
            req_prev_nc_q     <= l1_dcache_req_nc;
            req_prev_mask_q   <= l1_dcache_req_mask;

            // ---------------- response taken by the cache ----------------
            if (l1d_rsp_valid && l1d_rsp_ready) begin
                log_answered[rsp_log_index] = 1'b1;
                rsp_count = rsp_count + 1;
            end

            // ---------------- request taken this cycle ----------------
            if (l1_dcache_req_valid && s0_dcache_req_ready) begin
                rq_addr = l1_dcache_req[REQ_ADDR_LSB +: 64];
                rq_rw   = l1_dcache_req[REQ_RW_BIT];
                rq_mid  = l1_dcache_req[REQ_MID_LSB +: 2];
                rq_trid = l1_dcache_req[REQ_TRID_LSB +: 6];
                rq_data = l1_dcache_req[REQ_DATA_LSB +: 512];
                rq_is   = l1_dcache_req[REQ_IS_BIT];
                rq_pd   = l1_dcache_req[REQ_PD_BIT];
                rq_ru   = l1_dcache_req[REQ_RU_BIT];
                rq_index = log_count;
                if (rq_index < LOG_DEPTH) begin
                    log_addr[rq_index] = rq_addr;   log_rw[rq_index] = rq_rw;     log_mid[rq_index] = rq_mid;
                    log_trid[rq_index] = rq_trid;   log_is[rq_index] = rq_is;     log_pd[rq_index] = rq_pd;
                    log_ru[rq_index]   = rq_ru;     log_nc[rq_index] = l1_dcache_req_nc;
                    log_mask[rq_index] = l1_dcache_req_mask;                      log_data[rq_index] = rq_data;
                    log_time[rq_index] = cycle;     log_answered[rq_index] = 1'b0;
                    log_rsp_is[rq_index] = 1'b0;    log_rsp_pd[rq_index] = 1'b0;  log_rsp_err[rq_index] = 1'b0;
                    log_rsp_data[rq_index] = 512'd0;
                end else begin
                    model_errors = model_errors + 1;
                    $display("ERROR %0t: l2_pkt_model: request log full (LOG_DEPTH = %0d)", $time, LOG_DEPTH);
                end
                log_count = log_count + 1;
                $display("%0t: l2_pkt_model: REQ #%0d %s%s addr=%h TRID=%0d RU=%0d IS=%0d PD=%0d nc=%0d mask=%h",
                         $time, rq_index, rq_rw ? "WRITE" : "READ ", l1_dcache_req_nc ? " NC" : "   ", rq_addr, rq_trid,
                         rq_ru, rq_is, rq_pd, l1_dcache_req_nc, l1_dcache_req_mask);
                // ---- rule checks on the packet ----
                if (rq_mid !== 2'b01) begin
                    model_errors = model_errors + 1;
                    $display("ERROR %0t: l2_pkt_model: request MID = %b, expected 01 (L1D)", $time, rq_mid);
                end
                if (rq_is !== 1'b0) begin
                    model_errors = model_errors + 1;
                    $display("ERROR %0t: l2_pkt_model: request with IS = 1 (the cache never sends it)", $time);
                end
                if (rq_rw && rq_ru) begin
                    model_errors = model_errors + 1;
                    $display("ERROR %0t: l2_pkt_model: write with RU = 1", $time);
                end
                if (l1_dcache_req_nc && rq_pd) begin
                    model_errors = model_errors + 1;
                    $display("ERROR %0t: l2_pkt_model: NC request with PD = 1", $time);
                end
                if (!in_range(rq_addr)) begin
                    model_errors = model_errors + 1;
                    $display("ERROR %0t: l2_pkt_model: address %h outside the %0d-byte memory", $time, rq_addr, 1 << MEM_ADDR_BITS);
                end
                // ---- serve it against the memory ----
                rq_line = mem[mem_index(rq_addr[55:6])];
                rp_is = 1'b0; rp_pd = 1'b0; rp_data = 512'd0;
                if (rq_rw) begin
                    if (l1_dcache_req_nc)
                        mem[mem_index(rq_addr[55:6])] = (rq_line & ~expand_mask(l1_dcache_req_mask)) |
                                                        (rq_data & expand_mask(l1_dcache_req_mask));   // NC write: masked bytes
                    else
                        mem[mem_index(rq_addr[55:6])] = rq_data;                                     // write-back: whole line
                end else if (l1_dcache_req_nc) begin
                    rp_data = rq_line & expand_mask(l1_dcache_req_mask);                             // NC read: bytes in place
                end else begin
                    rp_data = rq_line;                                                               // line read
                    if (grant_dirty_armed) begin
                        rp_pd = 1'b1; grant_dirty_armed = 1'b0;                                      // UD (hook, once)
                    end else if (!rq_ru && GRANT_SHARED_ON_READ != 0) begin
                        rp_is = 1'b1;                                                                // SC
                    end
                end
                // ---- put the response into a free pending place ----
                place = -1;
                for (k = PEND_DEPTH - 1; k >= 0; k = k - 1)
                    if (!pend_valid[k]) place = k;
                if (place < 0) begin
                    model_errors = model_errors + 1;
                    $display("ERROR %0t: l2_pkt_model: no free pending place (more than %0d requests open)", $time, PEND_DEPTH);
                end else begin
                    pend_valid[place]     = 1'b1;
                    pend_due[place]       = cycle + RSP_LATENCY;
                    pend_seq[place]       = rq_index;
                    pend_packet[place]    = {rq_mid, rq_trid, rp_data, rp_is, rp_pd};
                    pend_line_read[place] = !rq_rw && !l1_dcache_req_nc;
                    pend_line[place]      = rq_addr[55:6];
                    pend_count            = pend_count + 1;
                    if (rq_index < LOG_DEPTH) begin
                        log_rsp_is[rq_index] = rp_is; log_rsp_pd[rq_index] = rp_pd; log_rsp_data[rq_index] = rp_data;
                    end
                end
            end

            // ---------------- offer the next response ----------------
            if (!l1d_rsp_valid || l1d_rsp_ready) begin
                // eligible: due, and a line read is not held by an open snoop on its line
                eligible_count = 0;
                for (k = 0; k < PEND_DEPTH; k = k + 1) begin
                    blocked = 1'b0;
                    if (pend_valid[k] && pend_line_read[k])
                        for (s = 0; s < 8; s = s + 1)
                            if (snp_open[s] && snp_open_line[s] == pend_line[k]) blocked = 1'b1;
                    if (pend_valid[k] && pend_due[k] <= cycle && !blocked) eligible_count = eligible_count + 1;
                end
                pick = -1;
                if (eligible_count > 0) begin
                    pick_rank = (OUT_OF_ORDER != 0) ? ({$random(seed_state)} % eligible_count) : 0;
                    for (k = 0; k < PEND_DEPTH; k = k + 1) begin
                        blocked = 1'b0;
                        if (pend_valid[k] && pend_line_read[k])
                            for (s = 0; s < 8; s = s + 1)
                                if (snp_open[s] && snp_open_line[s] == pend_line[k]) blocked = 1'b1;
                        if (pend_valid[k] && pend_due[k] <= cycle && !blocked) begin
                            if (OUT_OF_ORDER != 0) begin
                                if (pick_rank == 0 && pick < 0) pick = k;
                                pick_rank = pick_rank - 1;
                            end else if (pick < 0 || pend_seq[k] < pend_seq[pick]) begin
                                pick = k;                                   // oldest eligible request
                            end
                        end
                    end
                end
                if (pick >= 0) begin
                    pend_valid[pick] = 1'b0;
                    pend_count       = pend_count - 1;
                    rsp_log_index    = pend_seq[pick];
                    l1d_rsp_valid   <= 1'b1;
                    l1d_rsp_data    <= pend_packet[pick];
                    l1d_rsp_err     <= error_armed;
                    if (pend_seq[pick] < LOG_DEPTH) log_rsp_err[pend_seq[pick]] = error_armed;
                    $display("%0t: l2_pkt_model: RSP for REQ #%0d TRID=%0d IS=%0d PD=%0d err=%0d", $time, pend_seq[pick],
                             pend_packet[pick][519:514], pend_packet[pick][1], pend_packet[pick][0], error_armed);
                    error_armed      = 1'b0;
                end else begin
                    l1d_rsp_valid   <= 1'b0;
                    l1d_rsp_err     <= 1'b0;
                end
            end

            // ---------------- request ready for the next cycle ----------------
            s0_dcache_req_ready <= (REQ_READY_PCT >= 100) ? 1'b1 : (({$random(seed_state)} % 100) < REQ_READY_PCT);
        end
    end

    // ======================================================================
    // snoop answer capture
    // ======================================================================
    reg [2:0] cap_sid;   // SID of the answer taken this cycle
    always @(posedge clk) begin : ans_proc
        if (rst) begin
            l1d_ans_ready <= 1'b0;
            ans_waiting_q <= 1'b0;
        end else begin
            if (ans_waiting_q) begin
                if (!l1d_ans_valid) begin
                    model_errors = model_errors + 1;
                    $display("ERROR %0t: l2_pkt_model: l1d_ans_valid dropped before the answer was taken", $time);
                end else if (l1d_ans_data !== ans_prev_data_q) begin
                    model_errors = model_errors + 1;
                    $display("ERROR %0t: l2_pkt_model: snoop answer data changed while waiting for ready", $time);
                end
            end
            ans_waiting_q   <= l1d_ans_valid && !l1d_ans_ready;
            ans_prev_data_q <= l1d_ans_data;
            if (l1d_ans_valid && l1d_ans_ready) begin
                cap_sid = l1d_ans_data[2:0];
                $display("%0t: l2_pkt_model: SNOOP ANSWER SID=%0d dirty=%0d", $time, cap_sid, l1d_ans_data[3]);
                if (!snp_open[cap_sid]) begin
                    model_errors = model_errors + 1;
                    $display("ERROR %0t: l2_pkt_model: snoop answer with SID %0d but no snoop with that SID is open (two answers for one snoop, or a wrong SID)",
                             $time, cap_sid);
                end else begin
                    if (l1d_ans_data[3])                                         // the L2 takes the dirty line
                        mem[mem_index(snp_open_line[cap_sid])] = l1d_ans_data[515:4];
                    snp_open[cap_sid] = 1'b0;
                end
                if (ans_count < ANS_LOG_DEPTH) begin
                    ans_sid[ans_count]   = cap_sid;
                    ans_dirty[ans_count] = l1d_ans_data[3];
                    ans_data[ans_count]  = l1d_ans_data[515:4];
                end else begin
                    model_errors = model_errors + 1;
                    $display("ERROR %0t: l2_pkt_model: snoop answer log full", $time);
                end
                ans_count = ans_count + 1;
            end
            l1d_ans_ready <= (ANS_READY_PCT >= 100) ? 1'b1 : (({$random(seed_state)} % 100) < ANS_READY_PCT);
        end
    end

    // ======================================================================
    // tasks for the testbench
    // ======================================================================
    task force_grant_dirty;                       // the next line read (RW 0, nc 0) is granted UD (IS 0, PD 1)
        begin
            grant_dirty_armed = 1'b1;
        end
    endtask

    task force_error_once;                        // the next response offered carries l1d_rsp_err = 1
        begin
            error_armed = 1'b1;
        end
    endtask

    // offer one snoop request; returns (at the next negedge) after the cache took it
    task snoop_send;
        input [63:0] addr;                        // any byte address of the line
        input [2:0]  sid;                         // snoop id
        input [1:0]  action;                      // 00 invalidate, 01 downgrade
        integer      waited;
        begin
            @(negedge clk);
            if (snp_open[sid]) begin
                model_errors = model_errors + 1;
                $display("ERROR %0t: l2_pkt_model: snoop_send with SID %0d that is still open", $time, sid);
            end
            snp_open[sid]      = 1'b1;
            snp_open_line[sid] = addr[55:6];
            l1d_snp_data       = {addr[59:6], 6'b000000, sid, action};
            l1d_snp_valid      = 1'b1;
            $display("%0t: l2_pkt_model: SNOOP %s addr=%h SID=%0d", $time, (action == 2'b00) ? "INVALIDATE" : "DOWNGRADE ",
                     {addr[63:6], 6'b0}, sid);
            waited = 0;
            @(posedge clk);                       // ready is read before this edge's updates (sampled value)
            while (!l1d_snp_ready && waited < TASK_TIMEOUT) begin
                @(posedge clk);
                waited = waited + 1;
            end
            if (!l1d_snp_ready) begin
                model_errors = model_errors + 1;
                $display("ERROR %0t: l2_pkt_model: snoop SID %0d not taken in %0d cycles (l1d_snp_ready stayed 0)",
                         $time, sid, TASK_TIMEOUT);
            end else begin
                snp_sent_count = snp_sent_count + 1;
            end
            @(negedge clk);
            l1d_snp_valid = 1'b0;
        end
    endtask

    // the oldest snoop answer not yet returned
    task snoop_wait_next;
        output [2:0]   sid;
        output         dirty;
        output [511:0] data;
        integer        waited;
        begin
            waited = 0;
            while (ans_read >= ans_count && waited < TASK_TIMEOUT) begin
                @(negedge clk);
                waited = waited + 1;
            end
            if (ans_read >= ans_count) begin
                model_errors = model_errors + 1;
                $display("ERROR %0t: l2_pkt_model: no snoop answer in %0d cycles", $time, TASK_TIMEOUT);
                sid = 3'bxxx; dirty = 1'bx; data = {512{1'bx}};
            end else begin
                sid   = ans_sid[ans_read];
                dirty = ans_dirty[ans_read];
                data  = ans_data[ans_read];
                ans_read = ans_read + 1;
            end
        end
    endtask

    task snoop_invalidate;
        input  [63:0]  addr;
        input  [2:0]   sid;
        output         dirty;
        output [511:0] data;
        output [2:0]   sid_out;
        begin
            snoop_send(addr, sid, 2'b00);
            snoop_wait_next(sid_out, dirty, data);
            if (sid_out !== sid) begin
                model_errors = model_errors + 1;
                $display("ERROR %0t: l2_pkt_model: invalidate SID %0d answered with SID %0d", $time, sid, sid_out);
            end
        end
    endtask

    task snoop_downgrade;
        input  [63:0]  addr;
        input  [2:0]   sid;
        output         dirty;
        output [511:0] data;
        output [2:0]   sid_out;
        begin
            snoop_send(addr, sid, 2'b01);
            snoop_wait_next(sid_out, dirty, data);
            if (sid_out !== sid) begin
                model_errors = model_errors + 1;
                $display("ERROR %0t: l2_pkt_model: downgrade SID %0d answered with SID %0d", $time, sid, sid_out);
            end
        end
    endtask
endmodule

`default_nettype wire
