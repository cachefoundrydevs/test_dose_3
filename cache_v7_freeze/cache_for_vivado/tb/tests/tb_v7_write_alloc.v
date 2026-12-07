`timescale 1ns/1ps
module tb_v7_write_alloc;
`ifdef NOPS
    localparam N_OPS = `NOPS;
`else
    localparam N_OPS = 2000;
`endif
`ifdef SEED
    localparam SEED0 = `SEED;
`else
    localparam SEED0 = 1;
`endif
`ifdef L2LAT
    localparam L2_LAT = `L2LAT;
`else
    localparam L2_LAT = 7;
`endif
    localparam ADDR_WIDTH    = 64;
    localparam WDW           = 64;
    localparam LINE          = 64;
    localparam AXI_DW        = 128;
    localparam BEAT_B        = AXI_DW / 8;
    localparam ARLEN_W       = LINE / BEAT_B - 1;
    localparam RID_W         = 6;
    localparam WID_W         = 9;
    localparam ID_LIMIT_BITS = 8;
    localparam ROB_IDX_WIDTH = 3;
    localparam NIDX          = (1 << ROB_IDX_WIDTH);
    localparam MEM_BITS      = 20;
    localparam [ADDR_WIDTH-1:0] RANGE_LO = 64'h0002_0000;
    localparam [ADDR_WIDTH-1:0] RANGE_HI = 64'h0003_FFFF;
    localparam NB         = 4;
    localparam SETS_PB    = 64;
    localparam SET_STRIDE = NB * LINE;
    localparam TAG_STRIDE = NB * SETS_PB * LINE;
    localparam NT         = 7;
    localparam NS         = 2;
    localparam [ADDR_WIDTH-1:0] NC_BASE = 64'h0003_E000;
    localparam NC_LINES   = 4;
    reg clk = 1'b0;
    reg rst = 1'b1;
    always #5 clk = ~clk;
    reg                      valid_cpu = 0, cachable = 1, rd_wr_cpu = 0;
    reg  [1:0]               mem_size_cpu = 0;
    reg  [1:0]               master_id_from_cpu = 0;
    reg  [ROB_IDX_WIDTH-1:0] idx_from_cpu = 0;
    reg  [ADDR_WIDTH-1:0]    PC_from_cpu = 0;
    reg  [WDW-1:0]           data_from_cpu = 0;
    reg                      read_enable_from_lsu = 1;
    reg                      clean = 0, flush = 0;
    wire                     stop, clean_complete, flush_complete, mem_err;
    wire                     r_valid, r_rdwr;
    wire [1:0]               r_size, r_mid;
    wire [ROB_IDX_WIDTH-1:0] r_idx;
    wire [WDW-1:0]           r_data;
    wire                     axi_arvalid, axi_arready, axi_arlock, axi_rvalid, axi_rlast, axi_rready;
    wire [ADDR_WIDTH-1:0]    axi_araddr;
    wire [RID_W-1:0]         axi_arid, axi_rid;
    wire [ARLEN_W-1:0]       axi_arlen, axi_wr_arlen;
    wire [2:0]               axi_arsize, axi_arprot, axi_wr_arsize, axi_wr_arprot;
    wire [1:0]               axi_arburst, axi_wr_arburst, axi_rres, axi_wr_res_error_info;
    wire [3:0]               axi_arcache, axi_arqos, axi_wr_arcache, axi_wr_arqos;
    wire [AXI_DW-1:0]        axi_rdata, axi_wr_d_data;
    wire                     axi_wr_arvalid, axi_wr_arready, axi_wr_arlock, axi_wr_d_valid, axi_wr_d_last, axi_wr_d_ready;
    wire                     axi_wr_res_valid, axi_wr_res_ready;
    wire [ADDR_WIDTH-1:0]    axi_wr_araddr;
    wire [WID_W-1:0]         axi_wr_arid, axi_wr_d_id, axi_wr_res_addr_id;
    wire [BEAT_B-1:0]        axi_wr_strobe;
`ifdef PC_Z
    wire [63:0] inst_pc_pin = 64'bz;
`else
    wire [63:0] inst_pc_pin = 64'd0;
`endif
`ifdef L2_MODEL_ON
    localparam L2M = 1;
`else
    localparam L2M = 0;
`endif
    dcache_v7_v14_compat #(.L2_MODEL(L2M), .L2_LATENCY(L2_LAT)) dut (
        .clk(clk), .rst(rst), .flush(flush), .clean(clean),
        .valid_cpu(valid_cpu), .cachable(cachable), .rd_wr_cpu(rd_wr_cpu), .mem_size_cpu(mem_size_cpu),
        .master_id_from_cpu(master_id_from_cpu), .idx_from_cpu(idx_from_cpu), .PC_from_cpu(PC_from_cpu),
        .inst_pc_from_cpu(inst_pc_pin), .data_from_cpu(data_from_cpu),
        .axi_arvalid(axi_arvalid), .axi_araddr(axi_araddr), .axi_arid(axi_arid), .axi_arlen(axi_arlen),
        .axi_arsize(axi_arsize), .axi_arburst(axi_arburst), .axi_arlock(axi_arlock), .axi_arcache(axi_arcache),
        .axi_arprot(axi_arprot), .axi_arqos(axi_arqos), .axi_arready(axi_arready),
        .axi_rvalid(axi_rvalid), .axi_rdata(axi_rdata), .axi_rid(axi_rid), .axi_rres(axi_rres), .axi_rlast(axi_rlast),
        .axi_rready(axi_rready),
        .axi_wr_arvalid(axi_wr_arvalid), .axi_wr_araddr(axi_wr_araddr), .axi_wr_arid(axi_wr_arid), .axi_wr_arlen(axi_wr_arlen),
        .axi_wr_arsize(axi_wr_arsize), .axi_wr_arburst(axi_wr_arburst), .axi_wr_arlock(axi_wr_arlock),
        .axi_wr_arcache(axi_wr_arcache), .axi_wr_arprot(axi_wr_arprot), .axi_wr_arqos(axi_wr_arqos),
        .axi_wr_arready(axi_wr_arready),
        .axi_wr_d_valid(axi_wr_d_valid), .axi_wr_d_last(axi_wr_d_last), .axi_wr_d_data(axi_wr_d_data),
        .axi_wr_d_id(axi_wr_d_id), .axi_wr_strobe(axi_wr_strobe), .axi_wr_d_ready(axi_wr_d_ready),
        .axi_wr_res_valid(axi_wr_res_valid), .axi_wr_res_error_info(axi_wr_res_error_info),
        .axi_wr_res_addr_id(axi_wr_res_addr_id), .axi_wr_res_ready(axi_wr_res_ready),
        .stop(stop), .read_enable_from_lsu(read_enable_from_lsu), .clean_complete(clean_complete),
        .flush_complete(flush_complete), .mem_err(mem_err),
        .final_r_cache_hit_from_sheduler(r_valid), .final_r_hit_rd_wr_from_sheduler(r_rdwr),
        .final_r_mem_size_from_sheduler(r_size), .final_r_master_id_from_sheduler(r_mid),
        .final_r_idx_from_sheduler(r_idx), .final_r_data_from_sheduler(r_data)
    );
    wire [WID_W-1:0] mem_rid;
    assign axi_rid = mem_rid[RID_W-1:0];
    axi_mem_model #(.ID_W(WID_W), .ADDR_WIDTH(ADDR_WIDTH), .DATA_W(AXI_DW), .MEM_BITS(MEM_BITS), .LAT(8), .READY_PCT(70),
                    .SEED(SEED0 + 11), .SHARED_PCT(0), .LINE_BYTES(LINE), .HOLD_N(1)) u_mem (
        .clk(clk), .rst(rst),
        .awid(axi_wr_arid), .awaddr(axi_wr_araddr), .awlen({{(8-ARLEN_W){1'b0}}, axi_wr_arlen}), .awsize(axi_wr_arsize),
        .awvalid(axi_wr_arvalid), .awready(axi_wr_arready),
        .wdata(axi_wr_d_data), .wstrb(axi_wr_strobe), .wlast(axi_wr_d_last), .wvalid(axi_wr_d_valid), .wready(axi_wr_d_ready),
        .bid(axi_wr_res_addr_id), .bresp(axi_wr_res_error_info), .bvalid(axi_wr_res_valid), .bready(axi_wr_res_ready),
        .arid({{(WID_W-RID_W){1'b0}}, axi_arid}), .araddr(axi_araddr), .arlen({{(8-ARLEN_W){1'b0}}, axi_arlen}),
        .arsize(axi_arsize), .aruser(1'b0), .sh_mode(2'd1), .arvalid(axi_arvalid), .arready(axi_arready),
        .rid(mem_rid), .rdata(axi_rdata), .rresp(axi_rres), .rlast(axi_rlast), .ruser(), .rvalid(axi_rvalid),
        .rready(axi_rready),
        .hold_v(1'b0), .hold_a({ADDR_WIDTH{1'b0}}), .r_busy(), .r_line(),
        .bd_valid(1'b0), .bd_addr({ADDR_WIDTH{1'b0}}), .bd_data({(LINE*8){1'b0}}),
        .rdone_valid(), .rdone_line(), .rdone_unique()
    );
    integer cyc = 0, n_arv = 0, n_awv = 0, n_wv = 0, n_resp = 0, n_clean = 0;
    reg [ADDR_WIDTH-1:0] first_ar = 0;
    always @(posedge clk) begin
        cyc <= cyc + 1;
        if (rst !== 1'b1) begin
            if (axi_arvalid && axi_arready) begin
                n_arv = n_arv + 1; if (n_arv == 1) first_ar = axi_araddr;
                $display("[cyc %0d] AXI AR   addr=%h id=%h len=%0d size=%0d burst=%0d", cyc, axi_araddr, axi_arid, axi_arlen, axi_arsize, axi_arburst);
            end
            if (axi_rvalid && axi_rready) $display("[cyc %0d] AXI R    id=%h last=%b resp=%0d data=%h", cyc, axi_rid, axi_rlast, axi_rres, axi_rdata);
            if (axi_wr_arvalid && axi_wr_arready) begin
                n_awv = n_awv + 1;
                $display("[cyc %0d] AXI AW   addr=%h id=%h len=%0d size=%0d", cyc, axi_wr_araddr, axi_wr_arid, axi_wr_arlen, axi_wr_arsize);
            end
            if (axi_wr_d_valid && axi_wr_d_ready) begin
                n_wv = n_wv + 1;
                $display("[cyc %0d] AXI W    id=%h last=%b strb=%h data=%h", cyc, axi_wr_d_id, axi_wr_d_last, axi_wr_strobe, axi_wr_d_data);
            end
            if (axi_wr_res_valid && axi_wr_res_ready) $display("[cyc %0d] AXI B    id=%h resp=%0d", cyc, axi_wr_res_addr_id, axi_wr_res_error_info);
            if (r_valid) begin
                n_resp = n_resp + 1;
                $display("[cyc %0d] CPU RESP rdwr=%b size=%0d idx=%0d data=%h", cyc, r_rdwr, r_size, r_idx, r_data);
            end
            if (clean_complete) n_clean = n_clean + 1;
            if (mem_err) $display("[cyc %0d] mem_err = 1", cyc);
        end
    end
    integer n_l2req = 0;
    always @(posedge clk) if (rst !== 1'b1 && dut.g_l2_bank[0].u_l2_bank.l1_dcache_req_valid && dut.g_l2_bank[0].u_l2_bank.s0_dcache_req_ready) begin
        n_l2req = n_l2req + 1;
        $display("[cyc %0d] L2 bank 0 request taken (packet port of the cache, before the model / AXI bridge)", cyc);
    end
    integer errors = 0, w, ar_before;
    reg [63:0] got_word;
    initial begin
        repeat (5) @(negedge clk);
`ifdef RST_X
        rst = 1'bx;
`else
        rst = 1'b0;
`endif
        repeat (5) @(negedge clk);
`ifdef VALID_X
        valid_cpu = 1'bx; PC_from_cpu = 64'bx;
        @(negedge clk);
        valid_cpu = 1'b0; PC_from_cpu = 64'd0;
        repeat (3) @(negedge clk);
`endif
        $display("stop after reset = %b (must be 0 before the first request)", stop);
        $display("---- STORE 0x37000 <= 0x1 ----");
        @(negedge clk);
        valid_cpu = 1'b1; cachable = 1'b1; rd_wr_cpu = 1'b1; mem_size_cpu = 2'd3; master_id_from_cpu = 2'd0;
        idx_from_cpu = 3'd0; PC_from_cpu = 64'h0003_7000; data_from_cpu = 64'h1;
        w = 0; while (stop && w < 200) begin @(negedge clk); w = w + 1; end
        if (stop) begin $display("ERROR: stop stays 1, the store was never accepted"); errors = errors + 1; end
        @(negedge clk);
        valid_cpu = 1'b0;
        w = 0; while (n_resp == 0 && w < 2000) begin @(negedge clk); w = w + 1; end
        if (n_resp == 0) begin $display("ERROR: no CPU response to the store after %0d cycles", w); errors = errors + 1; end
        `ifdef L2_MODEL_ON
        if (n_l2req == 0) begin $display("ERROR: the cache sent no request to L2 bank 0 (no write allocate)"); errors = errors + 1; end
        else $display("OK: write allocate request reached the L2 bank (answered by the line model, AXI AR count = %0d)", n_arv);
`else
        if (n_arv == 0) begin $display("ERROR: no AXI read (write allocate) was started for the store to 0x37000"); errors = errors + 1; end
        else if (first_ar[63:6] !== 64'h0003_7000 >> 6) begin $display("ERROR: first AR address %h is not line 0x37000", first_ar); errors = errors + 1; end
        else $display("OK: write allocate started: first AR address %h", first_ar);
`endif
        repeat (50) @(negedge clk);
        $display("---- LOAD 0x37000 ----");
        ar_before = n_arv; n_resp = 0;
        @(negedge clk);
        valid_cpu = 1'b1; cachable = 1'b1; rd_wr_cpu = 1'b0; mem_size_cpu = 2'd3; idx_from_cpu = 3'd1; PC_from_cpu = 64'h0003_7000; data_from_cpu = 64'd0;
        @(negedge clk);
        valid_cpu = 1'b0;
        w = 0; while (n_resp == 0 && w < 2000) begin @(negedge clk); w = w + 1; end
        if (n_resp == 0) begin $display("ERROR: no CPU response to the load"); errors = errors + 1; end
        if (n_arv != ar_before) begin $display("ERROR: the load of the stored line started a new AXI read (not a hit)"); errors = errors + 1; end
        $display("---- CLEAN ----");
        @(negedge clk); clean = 1'b1; @(negedge clk); clean = 1'b0;
        w = 0; while (n_clean == 0 && w < 20000) begin @(negedge clk); w = w + 1; end
        if (n_clean == 0) begin $display("ERROR: clean_complete never came"); errors = errors + 1; end
        repeat (50) @(negedge clk);
        got_word = {u_mem.mem[20'h37007], u_mem.mem[20'h37006], u_mem.mem[20'h37005], u_mem.mem[20'h37004],
                    u_mem.mem[20'h37003], u_mem.mem[20'h37002], u_mem.mem[20'h37001], u_mem.mem[20'h37000]};
        $display("memory at 0x37000 after clean = %h", got_word);
`ifndef L2_MODEL_ON
        if (got_word !== 64'h1) begin $display("ERROR: memory at 0x37000 is not 1 after clean"); errors = errors + 1; end
`endif
        $display("summary: AR=%0d AW=%0d W beats=%0d responses seen, errors=%0d", n_arv, n_awv, n_wv, errors);
        if (errors == 0) $display("TEST PASSED"); else $display("TEST FAILED");
        $finish;
    end
    initial begin #50000000; $display("ERROR: global timeout"); $display("TEST FAILED"); $finish; end
endmodule
