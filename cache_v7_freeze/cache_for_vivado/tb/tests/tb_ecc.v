`timescale 1ns/1ps
`include "l1d_defines.vh"
`include "tb_top_select.vh"
module tb_ecc;
`ifdef RLAT
    localparam RLAT = `RLAT;
`else
    localparam RLAT = 10;
`endif
`ifdef BLAT
    localparam BLAT = `BLAT;
`else
    localparam BLAT = 6;
`endif
    localparam ADDR_WIDTH   = `L1D_ADDR_W;
    localparam WDW      = `L1D_WRITE_DATA_WIDTH;
    localparam ROB_IDX_WIDTH = `L1D_IDX_BITS;
    localparam NB       = `L1D_NUM_BANKS;
    localparam LINE     = `L1D_LINE_BYTES;
    localparam SETS     = `L1D_SETS;
    localparam VCS      = `L1D_VC_SLOTS;
    localparam AXI_DW   = `L1D_AXI_DATA_W;
    localparam AXI_AW   = `L1D_AXI_ADDR_W;
    localparam AXI_IDW  = 8;
    localparam BEATS    = LINE * 8 / AXI_DW;
    localparam PKT_LINE_EXTRA = 2 + BEATS;
    localparam PKT_NC_EXTRA   = 3;
    localparam OFF_W    = $clog2(LINE);
    localparam BANK_WIDTH   = $clog2(NB);
    localparam SET_W    = $clog2(SETS);
    localparam TAG_LSB  = OFF_W + BANK_WIDTH + SET_W;
    reg clk = 1'b0;
    reg rst = 1'b1;
    always #5 clk = ~clk;
    integer cyc = 0;
    always @(posedge clk) cyc <= cyc + 1;
    reg                 flush = 0, clean = 0;
    wire                flush_complete, clean_complete, mem_err;
    reg                 valid_cpu = 0, cacheable = 1, rd_wr_cpu = 0;
    reg  [1:0]          mem_size_cpu = 3;
    reg  [1:0]          master_id_from_cpu = 0;
    reg  [ROB_IDX_WIDTH-1:0] idx_from_cpu = 0;
    reg  [ADDR_WIDTH-1:0]   PC_from_cpu = 0;
    reg  [WDW-1:0]      data_from_cpu = 0;
    reg                 read_enable_from_lsu = 1;
    wire                r_valid, r_rdwr;
    wire [1:0]          r_size, r_mid;
    wire [ROB_IDX_WIDTH-1:0] r_idx;
    wire [WDW-1:0]      r_data;
    wire [AXI_IDW-1:0]  awid, arid;
    reg  [AXI_IDW-1:0]  bid, rid;
    wire [AXI_AW-1:0]   awaddr, araddr;
    wire [7:0]          awlen, arlen;
    wire [2:0]          awsize, arsize, awprot, arprot;
    wire [1:0]          awburst, arburst;
    wire [3:0]          awcache, arcache;
    wire                awvalid, wvalid, wlast, bready, arvalid, rready;
    reg                 bvalid = 0, rvalid = 0, rlast = 0;
    wire [AXI_DW-1:0]   wdata;
    reg  [AXI_DW-1:0]   rdata;
    wire [AXI_DW/8-1:0] wstrb;
    `L1D_TB_TOP #(.AXI_ID_W(AXI_IDW)) dut (
        .clk(clk), .rst(rst),
        .flush_request(flush), .clean_request(clean), .flush_complete(flush_complete), .clean_complete(clean_complete),
        .cpu_request_valid(valid_cpu), .cpu_request_cacheable(cacheable), .cpu_request_is_write(rd_wr_cpu), .cpu_request_size(mem_size_cpu),
        .cpu_request_master_id(master_id_from_cpu), .cpu_request_rob_index(idx_from_cpu),
        .cpu_request_addr(PC_from_cpu), .cpu_request_store_data(data_from_cpu),
        .cpu_request_is_atomic(1'b0), .cpu_request_atomic_is_amo(1'b0), .cpu_request_amo_op(4'd0),
        .snoop_request_valid(1'b0), .snoop_request_ready(), .snoop_request_addr({ADDR_WIDTH{1'b0}}), .snoop_request_invalidate(1'b0),
        .snoop_response_valid(), .snoop_response_ready(1'b1), .snoop_response_addr(), .snoop_response_present(), .snoop_response_dirty(), .snoop_response_data(),
        .amo_lock_timeout_sticky(),
        .lsu_response_read_enable(read_enable_from_lsu),
        .lsu_response_valid(r_valid), .lsu_response_is_write_ack(r_rdwr),
        .lsu_response_size(r_size), .lsu_response_master_id(r_mid),
        .lsu_response_rob_index(r_idx), .lsu_response_data(r_data),
        .axi_error_sticky(mem_err),
        .m_axi_awid(awid), .m_axi_awaddr(awaddr), .m_axi_awlen(awlen), .m_axi_awsize(awsize),
        .m_axi_awburst(awburst), .m_axi_awcache(awcache), .m_axi_awprot(awprot),
        .m_axi_awvalid(awvalid), .m_axi_awready(1'b1),
        .m_axi_wdata(wdata), .m_axi_wstrb(wstrb), .m_axi_wlast(wlast), .m_axi_wvalid(wvalid), .m_axi_wready(1'b1),
        .m_axi_bid(bid), .m_axi_bresp(2'b00), .m_axi_bvalid(bvalid), .m_axi_bready(bready),
        .m_axi_arid(arid), .m_axi_araddr(araddr), .m_axi_arlen(arlen), .m_axi_arsize(arsize),
        .m_axi_arburst(arburst), .m_axi_arcache(arcache), .m_axi_arprot(arprot),
        .m_axi_arvalid(arvalid), .m_axi_arready(1'b1), .m_axi_aruser(), .m_axi_ruser(1'b0),
        .m_axi_rid(rid), .m_axi_rdata(rdata), .m_axi_rresp(2'b00), .m_axi_rlast(rlast),
        .m_axi_rvalid(rvalid), .m_axi_rready(rready)
    );
    localparam QD = 16;
    reg [AXI_IDW-1:0] rq_id  [0:QD-1];
    reg [AXI_AW-1:0]  rq_ad  [0:QD-1];
    reg [7:0]         rq_len [0:QD-1];
    integer           rq_t   [0:QD-1];
    integer           rq_n = 0;
    integer           r_beat = 0;
    reg [AXI_IDW-1:0] bq_id  [0:QD-1];
    integer           bq_t   [0:QD-1];
    integer           bq_n = 0;
    reg [AXI_IDW-1:0] aw_id_r;
    integer k;
    always @(posedge clk) begin
        if (rst) begin
            rq_n <= 0; r_beat <= 0; bq_n <= 0;
            rvalid <= 1'b0; bvalid <= 1'b0;
        end else begin : mem_step
            integer n_r, n_b, beat;
            reg [63:0] rd_word;
            n_r  = rq_n;
            n_b  = bq_n;
            beat = r_beat;
            if (rvalid) begin
                if (rlast) begin
                    for (k = 0; k < QD - 1; k = k + 1) begin
                        rq_id[k] = rq_id[k+1]; rq_ad[k] = rq_ad[k+1];
                        rq_len[k] = rq_len[k+1]; rq_t[k] = rq_t[k+1];
                    end
                    n_r  = n_r - 1;
                    beat = 0;
                end else begin
                    beat = beat + 1;
                end
            end
            if (arvalid) begin
                rq_id[n_r] = arid; rq_ad[n_r] = araddr; rq_len[n_r] = arlen; rq_t[n_r] = cyc;
                n_r = n_r + 1;
            end
            rd_word = rq_ad[0] + beat * (AXI_DW / 8);
            if (n_r > 0 && (cyc + 1 >= rq_t[0] + RLAT)) begin
                rvalid <= 1'b1;
                rid    <= rq_id[0];
                rlast  <= (beat == rq_len[0]);
                rdata  <= {(AXI_DW/64){rd_word}};
            end else begin
                rvalid <= 1'b0;
            end
            if (bvalid) begin
                for (k = 0; k < QD - 1; k = k + 1) begin
                    bq_id[k] = bq_id[k+1]; bq_t[k] = bq_t[k+1];
                end
                n_b = n_b - 1;
            end
            if (awvalid) aw_id_r <= awid;
            if (wvalid && wlast) begin
                bq_id[n_b] = awvalid ? awid : aw_id_r;
                bq_t[n_b]  = cyc;
                n_b = n_b + 1;
            end
            if (n_b > 0 && (cyc + 1 >= bq_t[0] + BLAT)) begin
                bvalid <= 1'b1;
                bid    <= bq_id[0];
            end else begin
                bvalid <= 1'b0;
            end
            rq_n   <= n_r;
            bq_n   <= n_b;
            r_beat <= beat;
        end
    end
    integer c0 = 0;
    reg     trace = 0;
    integer t_issue [0:(1<<ROB_IDX_WIDTH)-1];
    integer t_resp  [0:(1<<ROB_IDX_WIDTH)-1];
    reg [WDW-1:0] d_resp [0:(1<<ROB_IDX_WIDTH)-1];
    reg     pend    [0:(1<<ROB_IDX_WIDTH)-1];
    integer errors = 0;
    integer next_idx = 0;
    always @(posedge clk) begin
        if (!rst && r_valid && read_enable_from_lsu) begin
            if (!pend[r_idx]) begin
                $display("ERROR: response for idle idx %0d", r_idx);
                errors = errors + 1;
            end
            pend[r_idx]   <= 1'b0;
            t_resp[r_idx] <= cyc;
            d_resp[r_idx] <= r_data;
        end
    end
    function [ADDR_WIDTH-1:0] mk;
        input integer tag, set, bank, off;
        begin
            mk = ({{(ADDR_WIDTH-32){1'b0}}, tag[31:0]} << TAG_LSB) | (set << (OFF_W + BANK_WIDTH)) |
                 (bank << OFF_W) | off;
        end
    endfunction
    task issue;
        input        wr;
        input        cach;
        input [ADDR_WIDTH-1:0] a;
        output integer id;
        begin
            id = next_idx;
            next_idx = (next_idx + 1) % (1 << ROB_IDX_WIDTH);
            valid_cpu    = 1'b1;
            rd_wr_cpu    = wr;
            cacheable    = cach;
            mem_size_cpu = 2'd3;
            idx_from_cpu = id;
            PC_from_cpu  = a;
            data_from_cpu = {a[31:0], 32'h5a5a_0000 | id};
            pend[id]     = 1'b1;
            t_issue[id]  = cyc;
            @(negedge clk);
        end
    endtask
    task idle;
        begin
            valid_cpu = 1'b0;
        end
    endtask
    task wait_done;
        input integer id;
        begin
            while (pend[id]) @(posedge clk);
            @(negedge clk);
        end
    endtask
    task settle;
        begin
            repeat (40) @(negedge clk);
        end
    endtask
    task check;
        input [8*40-1:0] name;
        input integer id;
        input integer want;
        integer got;
        begin
            got = t_resp[id] - t_issue[id];
            if (got == want)
                $display("  RESULT %0s: latency %0d cycles (expected %0d) OK", name, got, want);
            else begin
                $display("  RESULT %0s: latency %0d cycles, EXPECTED %0d  <-- MISMATCH", name, got, want);
                errors = errors + 1;
            end
        end
    endtask
    task begin_scn;
        input [8*100-1:0] title;
        begin
            $display("");
            $display("=== %0s ===", title);
            c0 = cyc;
            next_idx = 0;
            trace = 1;
        end
    endtask
    task vc_valid_line;
        output [ADDR_WIDTH-1:0] a;
        output integer      found;
        integer s;
        begin
            found = 0;
            a = 0;
            for (s = 0; s < VCS; s = s + 1)
                if (!found && dut.u_ports.u_dcache.g_bank[0].u_bank.u_victim_cache.slot_state[s] == 3'd1) begin
                    a = {dut.u_ports.u_dcache.g_bank[0].u_bank.u_victim_cache.slot_line_addr[s], {OFF_W{1'b0}}};
                    found = 1;
                end
        end
    endtask
    integer ce_pulses = 0;
    always @(posedge clk) if (!rst && dut.u_ports.u_dcache.ecc_correctable_pulse) ce_pulses = ce_pulses + 1;
    localparam CODED_LINE_WIDTH  = 576;
    localparam CODED_TAG_WIDTH  = 57;
    localparam TAG_BITS     = 50;
    localparam TAG_HAM_BITS = 6;
    localparam WAYS     = `L1D_WAYS;
    task flip_data_bit;
        input integer set;
        input integer bitpos;
        begin
            dut.u_ports.u_dcache.g_bank[0].u_bank.u_bank_r.u_data_array.g_way[0].u_way_line_sram.memory[set][bitpos] = ~dut.u_ports.u_dcache.g_bank[0].u_bank.u_bank_r.u_data_array.g_way[0].u_way_line_sram.memory[set][bitpos];
            dut.u_ports.u_dcache.g_bank[0].u_bank.u_bank_r.u_data_array.g_way[1].u_way_line_sram.memory[set][bitpos] = ~dut.u_ports.u_dcache.g_bank[0].u_bank.u_bank_r.u_data_array.g_way[1].u_way_line_sram.memory[set][bitpos];
            dut.u_ports.u_dcache.g_bank[0].u_bank.u_bank_r.u_data_array.g_way[2].u_way_line_sram.memory[set][bitpos] = ~dut.u_ports.u_dcache.g_bank[0].u_bank.u_bank_r.u_data_array.g_way[2].u_way_line_sram.memory[set][bitpos];
            dut.u_ports.u_dcache.g_bank[0].u_bank.u_bank_r.u_data_array.g_way[3].u_way_line_sram.memory[set][bitpos] = ~dut.u_ports.u_dcache.g_bank[0].u_bank.u_bank_r.u_data_array.g_way[3].u_way_line_sram.memory[set][bitpos];
        end
    endtask
    task flip_tag_bit;
        input integer set;
        input integer bitpos;
        begin
            dut.u_ports.u_dcache.g_bank[0].u_bank.u_bank_r.u_tag_array.g_way[0].u_way_tag_sram.memory[set][bitpos] = ~dut.u_ports.u_dcache.g_bank[0].u_bank.u_bank_r.u_tag_array.g_way[0].u_way_tag_sram.memory[set][bitpos];
            dut.u_ports.u_dcache.g_bank[0].u_bank.u_bank_r.u_tag_array.g_way[1].u_way_tag_sram.memory[set][bitpos] = ~dut.u_ports.u_dcache.g_bank[0].u_bank.u_bank_r.u_tag_array.g_way[1].u_way_tag_sram.memory[set][bitpos];
            dut.u_ports.u_dcache.g_bank[0].u_bank.u_bank_r.u_tag_array.g_way[2].u_way_tag_sram.memory[set][bitpos] = ~dut.u_ports.u_dcache.g_bank[0].u_bank.u_bank_r.u_tag_array.g_way[2].u_way_tag_sram.memory[set][bitpos];
            dut.u_ports.u_dcache.g_bank[0].u_bank.u_bank_r.u_tag_array.g_way[3].u_way_tag_sram.memory[set][bitpos] = ~dut.u_ports.u_dcache.g_bank[0].u_bank.u_bank_r.u_tag_array.g_way[3].u_way_tag_sram.memory[set][bitpos];
        end
    endtask
    function [CODED_LINE_WIDTH-1:0] data_word0;
        input integer set;
        data_word0 = dut.u_ports.u_dcache.g_bank[0].u_bank.u_bank_r.u_data_array.g_way[0].u_way_line_sram.memory[set];
    endfunction
    function [CODED_TAG_WIDTH-1:0] tag_word0;
        input integer set;
        tag_word0 = dut.u_ports.u_dcache.g_bank[0].u_bank.u_bank_r.u_tag_array.g_way[0].u_way_tag_sram.memory[set];
    endfunction
    task expect_true;
        input        cond;
        input [8*90-1:0] what;
        begin
            if (cond) $display("  CHECK %0s: OK", what);
            else begin $display("  CHECK %0s: FAILED", what); errors = errors + 1; end
        end
    endtask
    function [CODED_LINE_WIDTH-1:0] data_word;
        input integer set;
        input integer way;
        case (way)
            0: data_word = dut.u_ports.u_dcache.g_bank[0].u_bank.u_bank_r.u_data_array.g_way[0].u_way_line_sram.memory[set];
            1: data_word = dut.u_ports.u_dcache.g_bank[0].u_bank.u_bank_r.u_data_array.g_way[1].u_way_line_sram.memory[set];
            2: data_word = dut.u_ports.u_dcache.g_bank[0].u_bank.u_bank_r.u_data_array.g_way[2].u_way_line_sram.memory[set];
            default: data_word = dut.u_ports.u_dcache.g_bank[0].u_bank.u_bank_r.u_data_array.g_way[3].u_way_line_sram.memory[set];
        endcase
    endfunction
    function [CODED_TAG_WIDTH-1:0] tag_word;
        input integer set;
        input integer way;
        case (way)
            0: tag_word = dut.u_ports.u_dcache.g_bank[0].u_bank.u_bank_r.u_tag_array.g_way[0].u_way_tag_sram.memory[set];
            1: tag_word = dut.u_ports.u_dcache.g_bank[0].u_bank.u_bank_r.u_tag_array.g_way[1].u_way_tag_sram.memory[set];
            2: tag_word = dut.u_ports.u_dcache.g_bank[0].u_bank.u_bank_r.u_tag_array.g_way[2].u_way_tag_sram.memory[set];
            default: tag_word = dut.u_ports.u_dcache.g_bank[0].u_bank.u_bank_r.u_tag_array.g_way[3].u_way_tag_sram.memory[set];
        endcase
    endfunction
    task write_data_word;
        input integer set;
        input integer way;
        input [CODED_LINE_WIDTH-1:0] word;
        case (way)
            0: dut.u_ports.u_dcache.g_bank[0].u_bank.u_bank_r.u_data_array.g_way[0].u_way_line_sram.memory[set] = word;
            1: dut.u_ports.u_dcache.g_bank[0].u_bank.u_bank_r.u_data_array.g_way[1].u_way_line_sram.memory[set] = word;
            2: dut.u_ports.u_dcache.g_bank[0].u_bank.u_bank_r.u_data_array.g_way[2].u_way_line_sram.memory[set] = word;
            default: dut.u_ports.u_dcache.g_bank[0].u_bank.u_bank_r.u_data_array.g_way[3].u_way_line_sram.memory[set] = word;
        endcase
    endtask
    task flip_data_bit_way;
        input integer set;
        input integer way;
        input integer bitpos;
        reg [CODED_LINE_WIDTH-1:0] word;
        begin
            word = data_word(set, way);
            word[bitpos] = ~word[bitpos];
            write_data_word(set, way, word);
        end
    endtask
    function integer find_way;
        input integer set;
        input integer tag;
        integer w;
        reg [CODED_TAG_WIDTH-1:0] t;
        begin
            find_way = -1;
            for (w = WAYS - 1; w >= 0; w = w - 1) begin
                t = tag_word(set, w);
                if (t[31:0] === tag[31:0] && t[49:32] === 18'd0) find_way = w;
            end
        end
    endfunction
    localparam REF_GRANULES = 8;
    reg  [CODED_LINE_WIDTH-1:0] ref_in_word;
    wire [CODED_LINE_WIDTH-1:0] ref_out_word;
    genvar ref_granule;
    generate
        for (ref_granule = 0; ref_granule < REF_GRANULES; ref_granule = ref_granule + 1) begin : g_ref
            wire [6:0]  ref_synd;
            wire        ref_po, ref_corr, ref_unc;
            wire [63:0] ref_fixed;
            l1d_ecc_syn #(.DATA_WIDTH(64), .HAMMING_WIDTH(7)) u_ref_syn (
                .data (ref_in_word[ref_granule*64 +: 64]), .check_bits (ref_in_word[512 + ref_granule*8 +: 8]),
                .syndrome (ref_synd), .parity_odd (ref_po), .correctable (ref_corr), .uncorrectable (ref_unc));
            l1d_ecc_fix #(.DATA_WIDTH(64), .HAMMING_WIDTH(7)) u_ref_fix (
                .data (ref_in_word[ref_granule*64 +: 64]), .syndrome (ref_synd), .fix_enable (ref_corr), .fixed_data (ref_fixed));
            l1d_ecc_enc #(.DATA_WIDTH(64), .HAMMING_WIDTH(7)) u_ref_enc (
                .data (ref_fixed), .check_bits (ref_out_word[512 + ref_granule*8 +: 8]));
            assign ref_out_word[ref_granule*64 +: 64] = ref_fixed;
        end
    endgenerate
    reg [ADDR_WIDTH-1:0]  b_addr;
    reg [ADDR_WIDTH-1:0]  c_addr;
    reg [CODED_LINE_WIDTH-1:0] b_good_word;
    reg [CODED_LINE_WIDTH-1:0] set7_words [0:3];
    reg [CODED_TAG_WIDTH-1:0] way2_tag;
    integer           b_way;
    integer           way_idx;
    reg sticky_before_cb6 = 1'b0;
    integer           pulses_before;
    reg  [TAG_BITS-1:0]       ref_tag_in;
    wire [TAG_HAM_BITS:0]     ref_tag_check;
    l1d_ecc_enc #(.DATA_WIDTH(TAG_BITS), .HAMMING_WIDTH(TAG_HAM_BITS)) u_ref_tag_enc (.data (ref_tag_in), .check_bits (ref_tag_check));
    reg  [ADDR_WIDTH-1:0]         d_addr;
    reg  [CODED_TAG_WIDTH-1:0]        d_good_tag;
    reg  [CODED_TAG_WIDTH-1:0]        d_after_tag;
    integer                   d_way;
    task scrub_case;
        input [8*70-1:0]    name;
        input [CODED_LINE_WIDTH-1:0] err_mask;
        integer id;
        begin
            $display("=== %0s ===", name);
            write_data_word(6, b_way, b_good_word ^ err_mask);
            ref_in_word = b_good_word ^ err_mask;
            pulses_before = ce_pulses;
            begin_scn(name); trace = 0;
            issue(0, 1, b_addr, id); idle; wait_done(id);
            $display("  data %h (reference %h), latency %0d", d_resp[id], ref_out_word[127:64], t_resp[id] - t_issue[id]);
            expect_true(d_resp[id] == ref_out_word[127:64], "CB-6: the CPU gets the reference data of granule 1");
            expect_true(ce_pulses == pulses_before + 1, "CB-6: exactly one ecc_correctable_pulse");
            settle;
            expect_true(data_word(6, b_way) == ref_out_word, "CB-6: the scrubbed SRAM word equals the reference");
            if (data_word(6, b_way) != ref_out_word)
                $display("  SRAM %h\n  ref  %h", data_word(6, b_way), ref_out_word);
            expect_true(!dut.u_ports.u_dcache.ecc_uncorrectable_sticky || sticky_before_cb6, "CB-6: no new uncorrectable error");
        end
    endtask
    integer id0, id1;
    reg [ADDR_WIDTH-1:0]  a_addr;
    reg [WDW-1:0]     a_data;
    reg [CODED_LINE_WIDTH-1:0] good_data_word;
    reg [CODED_TAG_WIDTH-1:0] good_tag_word;
    initial begin
        for (k = 0; k < (1 << ROB_IDX_WIDTH); k = k + 1) pend[k] = 1'b0;
        repeat (4) @(negedge clk);
        rst = 1'b0;
        repeat (4) @(negedge clk);
        a_addr = mk(1, 5, 0, 8);
        a_data = {a_addr[ADDR_WIDTH-1:6], 6'd0};
        $display("=== 1. cold miss of A, then a hit ===");
        begin_scn("1"); trace = 0;
        issue(0, 1, a_addr, id0); idle; wait_done(id0);
        expect_true(d_resp[id0] == a_data, "1: miss returns the memory data");
        settle;
        begin_scn("1b"); trace = 0;
        issue(0, 1, a_addr, id0); idle; wait_done(id0);
        expect_true(d_resp[id0] == a_data, "1: hit returns the same data");
        expect_true(t_resp[id0] - t_issue[id0] == 4, "1: hit latency 4");
        expect_true(ce_pulses == 0, "1: no ECC event on clean lines");
        expect_true(!dut.u_ports.u_dcache.ecc_uncorrectable_sticky, "1: no uncorrectable error");
        good_data_word = data_word0(5);
        good_tag_word  = tag_word0(5);
        settle;
        $display("=== 2. one data bit flipped in A's granule (line bit 70) ===");
        flip_data_bit(5, 70);
        expect_true(data_word0(5) != good_data_word, "2: the SRAM word is now wrong");
        pulses_before = ce_pulses;
        begin_scn("2"); trace = 0;
        issue(0, 1, a_addr, id0); idle; wait_done(id0);
        $display("  load with a single-bit data error: data %h, latency %0d", d_resp[id0], t_resp[id0] - t_issue[id0]);
        expect_true(d_resp[id0] == a_data, "2: the CPU gets the corrected data");
        expect_true(t_resp[id0] - t_issue[id0] > 4, "2: the load took the scrub path (re-issued)");
        expect_true(ce_pulses == pulses_before + 1, "2: exactly one ecc_correctable_pulse");
        settle;
        expect_true(data_word0(5) == good_data_word, "2: the SRAM word was repaired (scrub written)");
        begin_scn("2b"); trace = 0;
        issue(0, 1, a_addr, id0); idle; wait_done(id0);
        expect_true(t_resp[id0] - t_issue[id0] == 4 && d_resp[id0] == a_data, "2: next load hits in 4 cycles, right data");
        expect_true(ce_pulses == pulses_before + 1, "2: no new pulse after the repair");
        settle;
        $display("=== 3. one CHECK bit flipped (data word bit 512 + 9: granule 1, check bit 1) ===");
        flip_data_bit(5, 512 + 9);
        pulses_before = ce_pulses;
        begin_scn("3"); trace = 0;
        issue(0, 1, a_addr, id0); idle; wait_done(id0);
        expect_true(d_resp[id0] == a_data, "3: the CPU gets the right data");
        expect_true(ce_pulses == pulses_before + 1, "3: one ecc_correctable_pulse");
        settle;
        expect_true(data_word0(5) == good_data_word, "3: the check bit was repaired");
        settle;
        $display("=== 4. one TAG bit flipped (tag bit 3) ===");
        flip_tag_bit(5, 3);
        expect_true(tag_word0(5) != good_tag_word, "4: the SRAM tag is now wrong");
        pulses_before = ce_pulses;
        begin_scn("4"); trace = 0;
        issue(0, 1, a_addr, id0); idle; wait_done(id0);
        $display("  load with a single-bit tag error: data %h, latency %0d", d_resp[id0], t_resp[id0] - t_issue[id0]);
        expect_true(d_resp[id0] == a_data, "4: the CPU gets A's data (no false miss / hit)");
        expect_true(ce_pulses >= pulses_before + 1, "4: an ecc_correctable_pulse for the tag scrub");
        settle;
        expect_true(tag_word0(5) == good_tag_word, "4: the SRAM tag was repaired");
        expect_true(!dut.u_ports.u_dcache.ecc_uncorrectable_sticky, "4: still no uncorrectable error");
        settle;
        $display("=== 4b. one tag HAMMING bit flipped (tag word bit 50 + 2: Hamming bit 2, syndrome 4, no data bit) ===");
        flip_tag_bit(5, TAG_BITS + 2);
        expect_true(tag_word0(5) != good_tag_word, "4b: the SRAM tag is now wrong");
        pulses_before = ce_pulses;
        begin_scn("4b"); trace = 0;
        issue(0, 1, a_addr, id0); idle; wait_done(id0);
        $display("  load with a tag Hamming bit error: data %h, latency %0d", d_resp[id0], t_resp[id0] - t_issue[id0]);
        expect_true(d_resp[id0] == a_data, "4b: the CPU gets A's data");
        expect_true(ce_pulses == pulses_before + 1, "4b: exactly one ecc_correctable_pulse");
        settle;
        expect_true(tag_word0(5) == good_tag_word, "4b: the SRAM tag word was repaired (check bit put right)");
        if (tag_word0(5) != good_tag_word) $display("  SRAM %h\n  good %h", tag_word0(5), good_tag_word);
        expect_true(!dut.u_ports.u_dcache.ecc_uncorrectable_sticky, "4b: still no uncorrectable error");
        settle;
        $display("=== 4c. the tag PARITY bit flipped (tag word bit 56: syndrome 0, odd) ===");
        flip_tag_bit(5, TAG_BITS + TAG_HAM_BITS);
        expect_true(tag_word0(5) != good_tag_word, "4c: the SRAM tag is now wrong");
        pulses_before = ce_pulses;
        begin_scn("4c"); trace = 0;
        issue(0, 1, a_addr, id0); idle; wait_done(id0);
        $display("  load with a tag parity bit error: data %h, latency %0d", d_resp[id0], t_resp[id0] - t_issue[id0]);
        expect_true(d_resp[id0] == a_data, "4c: the CPU gets A's data");
        expect_true(ce_pulses == pulses_before + 1, "4c: exactly one ecc_correctable_pulse");
        settle;
        expect_true(tag_word0(5) == good_tag_word, "4c: the SRAM tag word was repaired (parity bit put right)");
        if (tag_word0(5) != good_tag_word) $display("  SRAM %h\n  good %h", tag_word0(5), good_tag_word);
        expect_true(!dut.u_ports.u_dcache.ecc_uncorrectable_sticky, "4c: still no uncorrectable error");
        settle;
        $display("=== 5. store hit, then load: new data, new check bits, no ECC event ===");
        pulses_before = ce_pulses;
        begin_scn("5"); trace = 0;
        issue(1, 1, a_addr, id0); idle; wait_done(id0);
        issue(0, 1, a_addr, id1); idle; wait_done(id1);
        expect_true(d_resp[id1] == {a_addr[31:0], 32'h5a5a_0000}, "5: the load returns the stored data");
        expect_true(ce_pulses == pulses_before, "5: no ECC event (the store wrote good check bits)");
        settle;
        $display("=== 6. two data bits flipped in one granule (line bits 70 and 75) ===");
        flip_data_bit(5, 70);
        flip_data_bit(5, 75);
        begin_scn("6"); trace = 0;
        issue(0, 1, a_addr, id0); idle; wait_done(id0);
        $display("  load with a double-bit data error: data %h (not checked), latency %0d", d_resp[id0], t_resp[id0] - t_issue[id0]);
        expect_true(dut.u_ports.u_dcache.ecc_uncorrectable_sticky, "6: ecc_uncorrectable_sticky is set");
        settle;
        sticky_before_cb6 = dut.u_ports.u_dcache.ecc_uncorrectable_sticky;
        $display("=== CB-6 setup: line B (bank 0, set 6, offset 8) installed, its good SRAM word saved ===");
        b_addr = mk(1, 6, 0, 8);
        begin_scn("B"); trace = 0;
        issue(0, 1, b_addr, id0); idle; wait_done(id0);
        expect_true(d_resp[id0] == {b_addr[ADDR_WIDTH-1:6], 6'd0}, "B: miss returns the memory data");
        settle;
        b_way = find_way(6, 1);
        expect_true(b_way >= 0, "B: line B found in a way of set 6");
        if (b_way < 0) b_way = 0;
        b_good_word = data_word(6, b_way);
        scrub_case("7: overall parity bit of granule 1 (synd 0, odd)", (576'd1 << (512 + 8 + 7)));
        expect_true(ref_out_word == b_good_word, "7: the reference word is the good word");
        scrub_case("8: d0, d1, d4 of granule 1 (synd 15 = d10, miscorrected)",
                   (576'd1 << (64 + 0)) | (576'd1 << (64 + 1)) | (576'd1 << (64 + 4)));
        scrub_case("9: d0, d1, d3 of granule 1 (synd 1, a Hamming bit)",
                   (576'd1 << (64 + 0)) | (576'd1 << (64 + 1)) | (576'd1 << (64 + 3)));
        scrub_case("10: d0, d4, d62 of granule 1 (synd 76, no position)",
                   (576'd1 << (64 + 0)) | (576'd1 << (64 + 4)) | (576'd1 << (64 + 62)));
        scrub_case("11: d0, d1, d2 of granule 1 (synd 0, odd)",
                   (576'd1 << (64 + 0)) | (576'd1 << (64 + 1)) | (576'd1 << (64 + 2)));
        scrub_case("12: one data bit in granule 1 and one in granule 5",
                   (576'd1 << (64 + 20)) | (576'd1 << (5*64 + 33)));
        expect_true(ref_out_word == b_good_word, "12: the reference word is the good word (both granules repaired)");
        write_data_word(6, b_way, b_good_word);
        $display("=== 13. set 7 holds 4 lines; one data bit flipped in way 2 only ===");
        for (way_idx = 1; way_idx <= WAYS; way_idx = way_idx + 1) begin
            begin_scn("13 fill"); trace = 0;
            issue(0, 1, mk(way_idx, 7, 0, 8), id0); idle; wait_done(id0);
            settle;
        end
        way2_tag = tag_word(7, 2);
        c_addr   = mk(way2_tag[31:0], 7, 0, 8);
        expect_true(find_way(7, way2_tag[31:0]) == 2 && way2_tag[31:0] >= 1 && way2_tag[31:0] <= WAYS,
                    "13: way 2 of set 7 holds one of the 4 lines");
        for (way_idx = 0; way_idx < WAYS; way_idx = way_idx + 1) set7_words[way_idx] = data_word(7, way_idx);
        flip_data_bit_way(7, 2, 64 + 20);
        pulses_before = ce_pulses;
        begin_scn("13"); trace = 0;
        issue(0, 1, c_addr, id0); idle; wait_done(id0);
        expect_true(d_resp[id0] == {c_addr[ADDR_WIDTH-1:6], 6'd0}, "13: the CPU gets the corrected data of way 2's line");
        expect_true(ce_pulses == pulses_before + 1, "13: exactly one ecc_correctable_pulse");
        settle;
        expect_true(data_word(7, 2) == set7_words[2], "13: the way-2 word was repaired");
        expect_true(data_word(7, 0) == set7_words[0] && data_word(7, 1) == set7_words[1] && data_word(7, 3) == set7_words[3],
                    "13: ways 0, 1 and 3 are unchanged");
        $display("=== 14. after the scrub: a store to the same line, then a load ===");
        pulses_before = ce_pulses;
        begin_scn("14"); trace = 0;
        issue(1, 1, c_addr, id0); idle; wait_done(id0);
        issue(0, 1, c_addr, id1); idle; wait_done(id1);
        expect_true(d_resp[id1] == {c_addr[31:0], 32'h5a5a_0000 | id0}, "14: the load returns the stored data");
        expect_true(ce_pulses == pulses_before, "14: no new ECC pulse");
        settle;
        $display("=== 4d. tag bits d0, d1, d3 of line D (set 8) flipped (syndrome 1, a Hamming position: miscorrected) ===");
        d_addr = mk(1, 8, 0, 8);
        begin_scn("4d fill"); trace = 0;
        issue(0, 1, d_addr, id0); idle; wait_done(id0);
        settle;
        d_way = find_way(8, 1);
        expect_true(d_way >= 0, "4d: line D found in a way of set 8");
        if (d_way < 0) d_way = 0;
        d_good_tag = tag_word(8, d_way);
        flip_tag_bit(8, 0); flip_tag_bit(8, 1); flip_tag_bit(8, 3);
        ref_tag_in = d_good_tag[TAG_BITS-1:0] ^ {{(TAG_BITS-4){1'b0}}, 4'b1011};
        pulses_before = ce_pulses;
        begin_scn("4d"); trace = 0;
        issue(0, 1, d_addr, id0); idle; wait_done(id0);
        $display("  load with a miscorrected tag: data %h, latency %0d", d_resp[id0], t_resp[id0] - t_issue[id0]);
        expect_true(d_resp[id0] == {d_addr[ADDR_WIDTH-1:6], 6'd0}, "4d: the CPU gets D's data (re-issued, refilled)");
        expect_true(ce_pulses >= pulses_before + 1, "4d: an ecc_correctable_pulse for the tag scrub");
        settle;
        d_after_tag = tag_word(8, d_way);
        expect_true(d_after_tag == {ref_tag_check, ref_tag_in} || d_after_tag == d_good_tag,
                    "4d: D's old way holds {enc(D_err), D_err} (or D again after the refill)");
        if (!(d_after_tag == {ref_tag_check, ref_tag_in} || d_after_tag == d_good_tag))
            $display("  SRAM %h\n  ref  %h", d_after_tag, {ref_tag_check, ref_tag_in});
        expect_true(!dut.u_ports.u_dcache.ecc_uncorrectable_sticky || sticky_before_cb6, "4d: no new uncorrectable error");
        settle;
        if (errors == 0) $display("TEST PASSED: tb_ecc");
        else             $display("TEST FAILED: tb_ecc (%0d errors)", errors);
        $finish;
    end
    initial begin
        #2000000;
        $display("TEST FAILED: tb_ecc timeout");
        $finish;
    end
endmodule
