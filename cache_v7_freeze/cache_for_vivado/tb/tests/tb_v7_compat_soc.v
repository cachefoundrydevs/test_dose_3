`timescale 1ns/1ps
module tb_v7_compat_soc;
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
    dcache_v7_v14_compat #(.L2_MODEL(0), .L2_LATENCY(L2_LAT)) dut (
        .clk(clk), .rst(rst), .flush(flush), .clean(clean),
        .valid_cpu(valid_cpu), .cachable(cachable), .rd_wr_cpu(rd_wr_cpu), .mem_size_cpu(mem_size_cpu),
        .master_id_from_cpu(master_id_from_cpu), .idx_from_cpu(idx_from_cpu), .PC_from_cpu(PC_from_cpu),
        .inst_pc_from_cpu(64'd0), .data_from_cpu(data_from_cpu),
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
    reg [7:0]            ref_mem  [0:(1<<MEM_BITS)-1];
    reg                  out_v    [0:NIDX-1];
    reg                  out_wr   [0:NIDX-1];
    reg [1:0]            out_size [0:NIDX-1];
    reg [WDW-1:0]        out_exp  [0:NIDX-1];
    reg [ADDR_WIDTH-1:0] out_addr [0:NIDX-1];
    integer seed, i, errors, issued, answered, n_out;
    integer n_ar, n_aw, n_w, n_ar1, n_aw1, n_stop;
    integer n_ar_bank [0:NB-1];
    function [7:0] pattern;
        input integer a;
        begin
            pattern = (a * 37) ^ (a >> 7) ^ 8'h5A;
        end
    endfunction
    function [ADDR_WIDTH-1:0] rand_addr;
        input        nc;
        input [1:0]  size;
        integer t, s, b, off;
        begin
            off = ({$random(seed)} % LINE) & ~((1 << size) - 1);
            if (nc) rand_addr = NC_BASE + ({$random(seed)} % NC_LINES) * LINE + off;
            else begin
                t = {$random(seed)} % NT; s = {$random(seed)} % NS; b = {$random(seed)} % NB;
                rand_addr = RANGE_LO + t * TAG_STRIDE + s * SET_STRIDE + b * LINE + off;
            end
        end
    endfunction
    function [WDW-1:0] ref_read;
        input [ADDR_WIDTH-1:0] a;
        input [1:0]            size;
        integer k;
        begin
            ref_read = {WDW{1'b0}};
            for (k = 0; k < (1 << size); k = k + 1) ref_read[k*8 +: 8] = ref_mem[a[MEM_BITS-1:0] + k];
        end
    endfunction
    task issue;
        input              nc;
        input              wr;
        input [1:0]        size;
        input [ADDR_WIDTH-1:0] a;
        input [WDW-1:0]    wd;
        integer f, k;
        begin
            f = -1;
            for (k = NIDX - 1; k >= 0; k = k - 1) if (!out_v[k]) f = k;
            valid_cpu = 1'b1; cachable = !nc; rd_wr_cpu = wr; mem_size_cpu = size; master_id_from_cpu = 2'd0;
            idx_from_cpu = f; PC_from_cpu = a; data_from_cpu = wd;
            out_v[f] = 1'b1; out_wr[f] = wr; out_size[f] = size; out_addr[f] = a;
            if (wr) begin
                for (k = 0; k < (1 << size); k = k + 1) ref_mem[a[MEM_BITS-1:0] + k] = wd[k*8 +: 8];
                out_exp[f] = {WDW{1'b0}};
            end else out_exp[f] = ref_read(a, size);
            issued = issued + 1; n_out = n_out + 1;
        end
    endtask
    task one_and_wait;
        input              nc;
        input              wr;
        input [1:0]        size;
        input [ADDR_WIDTH-1:0] a;
        input [WDW-1:0]    wd;
        integer t;
        begin
            @(negedge clk);
            t = 0;
            while ((stop || n_out >= NIDX) && t < 10000) begin @(negedge clk); t = t + 1; end
            issue(nc, wr, size, a, wd);
            @(negedge clk);
            valid_cpu = 1'b0;
            wait_drained;
        end
    endtask
    always @(posedge clk) begin
        if (!rst && r_valid && read_enable_from_lsu) begin
            answered = answered + 1;
            if (!out_v[r_idx]) begin
                errors = errors + 1;
                $display("ERROR %0t: response for idx %0d which is not outstanding", $time, r_idx);
            end else begin
                if (r_rdwr !== out_wr[r_idx] || r_size !== out_size[r_idx] || r_mid !== 2'd0) begin
                    errors = errors + 1;
                    $display("ERROR %0t: idx %0d wrong rd_wr / size / master_id (%0d/%0d/%0d)", $time, r_idx, r_rdwr, r_size, r_mid);
                end
                if (!out_wr[r_idx] && r_data !== out_exp[r_idx]) begin
                    errors = errors + 1;
                    $display("ERROR %0t: idx %0d load @%h size %0d: got %h expected %h", $time, r_idx,
                             out_addr[r_idx], out_size[r_idx], r_data, out_exp[r_idx]);
                end
                out_v[r_idx] = 1'b0;
                n_out = n_out - 1;
            end
        end
    end
    task check_addr;
        input [8*3-1:0]        ch;
        input [ADDR_WIDTH-1:0] a;
        input integer          len;
        input [2:0]            size;
        input [1:0]            burst;
        input                  lock;
        input [3:0]            qos;
        input integer          id_hi;
        integer bytes;
        begin
            if (len == 0) bytes = 1 << size; else bytes = (len + 1) * BEAT_B;
            if (a < RANGE_LO || a + bytes - 1 > RANGE_HI) begin
                errors = errors + 1; $display("ERROR %0t: %0s addr %h outside 0x20000-0x3FFFF", $time, ch, a);
            end
            if (a % bytes != 0) begin
                errors = errors + 1; $display("ERROR %0t: %0s addr %h not aligned to its access (%0d beats, %0d bytes)", $time, ch, a, len + 1, bytes);
            end
            if ((len == 0 ? (size > 3'd3) : (size !== 3'd4)) || burst !== 2'd1 || lock !== 1'b0 || qos !== 4'd0) begin
                errors = errors + 1;
                $display("ERROR %0t: %0s len/size/burst/lock/qos = %0d/%0d/%0d/%0d/%0d", $time, ch, len, size, burst, lock, qos);
            end
            if (id_hi != 0) begin
                errors = errors + 1; $display("ERROR %0t: %0s id has bits set above {bank, TRID}", $time, ch);
            end
        end
    endtask
    always @(posedge clk) begin
        if (!rst) begin
            if (stop) n_stop = n_stop + 1;
            if (axi_arvalid && axi_arready) begin
                n_ar = n_ar + 1;
                if (axi_arlen == 0) n_ar1 = n_ar1 + 1;
                else n_ar_bank[axi_araddr[7:6]] = n_ar_bank[axi_araddr[7:6]] + 1;
                check_addr("AR ", axi_araddr, axi_arlen, axi_arsize, axi_arburst, axi_arlock, axi_arqos, axi_arid >> ID_LIMIT_BITS);
            end
            if (axi_wr_arvalid && axi_wr_arready) begin
                n_aw = n_aw + 1;
                if (axi_wr_arlen == 0) n_aw1 = n_aw1 + 1;
                check_addr("AW ", axi_wr_araddr, axi_wr_arlen, axi_wr_arsize, axi_wr_arburst, axi_wr_arlock, axi_wr_arqos,
                           axi_wr_arid >> ID_LIMIT_BITS);
            end
            if (axi_wr_d_valid && axi_wr_d_ready) begin
                n_w = n_w + 1;
                if (axi_wr_d_id !== axi_wr_arid) begin
                    errors = errors + 1;
                    $display("ERROR %0t: W id %h differs from the write in progress %h", $time, axi_wr_d_id, axi_wr_arid);
                end
            end
        end
    end
    task wait_drained;
        integer t;
        begin
            t = 0;
            while (n_out != 0 && t < 200000) begin
                @(negedge clk);
                valid_cpu = 1'b0;
                read_enable_from_lsu = (({$random(seed)} % 100) < 70);
                t = t + 1;
            end
            read_enable_from_lsu = 1'b1;
            if (n_out != 0) begin
                errors = errors + 1; $display("ERROR %0t: %0d requests never answered", $time, n_out);
            end
        end
    endtask
    task random_traffic;
        input integer nops;
        reg nc, wr; reg [1:0] size; reg [WDW-1:0] wd;
        integer goal;
        begin
            goal = issued + nops;
            while (issued < goal) begin
                @(negedge clk);
                valid_cpu = 1'b0;
                read_enable_from_lsu = (({$random(seed)} % 100) < 80);
                if (n_out < NIDX && !stop && ({$random(seed)} % 100) < 60) begin
                    nc = (({$random(seed)} % 100) < 10); wr = (({$random(seed)} % 100) < 45);
                    size = {$random(seed)} % 4; wd = {$random(seed), $random(seed)};
                    issue(nc, wr, size, rand_addr(nc, size), wd);
                end
            end
            @(negedge clk);
            valid_cpu = 1'b0;
            wait_drained;
        end
    endtask
    task maintenance;
        input do_flush;
        integer t;
        reg seen;
        begin
            @(negedge clk);
            if (do_flush) flush = 1'b1; else clean = 1'b1;
            @(negedge clk);
            flush = 1'b0; clean = 1'b0;
            t = 0; seen = 1'b0;
            while (!seen && t < 200000) begin
                @(posedge clk);
                if (do_flush ? flush_complete : clean_complete) seen = 1'b1;
                t = t + 1;
            end
            if (!seen) begin
                errors = errors + 1; $display("ERROR: %0s never completed", do_flush ? "flush" : "clean");
            end
            repeat (20) @(negedge clk);
        end
    endtask
    task check_memory;
        input [8*6-1:0] after;
        integer a, bad;
        begin
            bad = 0;
            for (a = RANGE_LO; a <= RANGE_HI; a = a + 1)
                if (u_mem.mem[a] !== ref_mem[a]) begin
                    if (bad < 10) $display("ERROR: memory @%h = %h, expected %h (after %0s)", a, u_mem.mem[a], ref_mem[a], after);
                    bad = bad + 1;
                end
            if (bad != 0) begin
                errors = errors + 1; $display("ERROR: %0d bytes differ after %0s", bad, after);
            end else $display("CHECK memory equals the reference after %0s", after);
        end
    endtask
    integer b, sz, t, s;
    reg [ADDR_WIDTH-1:0] a;
    reg [15:0] tag16;
    reg [31:0] tag32;
    initial begin
        seed = SEED0;
        errors = 0; issued = 0; answered = 0; n_out = 0;
        n_ar = 0; n_aw = 0; n_w = 0; n_ar1 = 0; n_aw1 = 0; n_stop = 0;
        for (b = 0; b < NB; b = b + 1) n_ar_bank[b] = 0;
        for (i = 0; i < (1 << MEM_BITS); i = i + 1) ref_mem[i] = pattern(i);
        for (i = 0; i < NIDX; i = i + 1) out_v[i] = 1'b0;
        repeat (5) @(negedge clk);
        rst = 1'b0;
        repeat (5) @(negedge clk);
        $display("PART A: directed (4 L2 bank ports x 4 sizes, NC)");
        for (b = 0; b < NB; b = b + 1)
            for (sz = 0; sz < 4; sz = sz + 1) begin
                a = RANGE_LO + b * LINE + sz * 8;
                tag16 = 16'hB000 + b * 16 + sz; one_and_wait(1'b0, 1'b1, sz[1:0], a, {tag16, 48'h1234_5678_9ABC});
                one_and_wait(1'b0, 1'b0, sz[1:0], a, 64'd0);
                one_and_wait(1'b0, 1'b0, 2'd3, RANGE_LO + TAG_STRIDE + b * LINE, 64'd0);
            end
        for (b = 0; b < NB; b = b + 1)
            one_and_wait(1'b0, 1'b0, 2'd3, RANGE_LO + ((b + 1) % NB) * LINE, 64'd0);
        for (sz = 0; sz < 4; sz = sz + 1) begin
            a = NC_BASE + sz * LINE + 8;
            tag32 = 32'hC0DE_0000 + sz; one_and_wait(1'b1, 1'b1, sz[1:0], a, {tag32, 32'h5555_AAAA});
            one_and_wait(1'b1, 1'b0, sz[1:0], a, 64'd0);
        end
        one_and_wait(1'b1, 1'b0, 2'd3, NC_BASE + 6 * LINE, 64'd0);
        $display("PART B: %0d random operations", N_OPS);
        random_traffic(N_OPS);
        $display("PART C: clean");
        maintenance(1'b0);
        check_memory("clean");
        $display("PART D: %0d random operations, then flush", N_OPS / 2);
        random_traffic(N_OPS / 2);
        maintenance(1'b1);
        check_memory("flush");
        $display("PART E: reload after the flush");
        for (t = 0; t < NT; t = t + 1)
            for (s = 0; s < NS; s = s + 1)
                for (b = 0; b < NB; b = b + 1)
                    one_and_wait(1'b0, 1'b0, 2'd3, RANGE_LO + t * TAG_STRIDE + s * SET_STRIDE + b * LINE + 8 * ((t + s + b) % 8), 64'd0);
        if (mem_err) begin errors = errors + 1; $display("ERROR: mem_err is set"); end
        if (n_ar1 == 0 || n_aw1 == 0 || n_ar == n_ar1 || n_aw == n_aw1) begin
            errors = errors + 1;
            $display("ERROR: coverage: one-beat AR %0d / AW %0d, line AR %0d / AW %0d (each must be > 0)", n_ar1, n_aw1, n_ar - n_ar1, n_aw - n_aw1);
        end
        for (b = 0; b < NB; b = b + 1) begin
            $display("COVER line reads through L2 bank port %0d: %0d", b, n_ar_bank[b]);
            if (n_ar_bank[b] == 0) begin errors = errors + 1; $display("ERROR: coverage: no line read through L2 bank port %0d", b); end
        end
        $display("RESULT issued %0d, answered %0d; AR %0d (one-beat %0d), AW %0d (one-beat %0d), W beats %0d; stop cycles %0d",
                 issued, answered, n_ar, n_ar1, n_aw, n_aw1, n_w, n_stop);
        if (errors == 0) $display("TEST PASSED");
        else             $display("TEST FAILED (%0d errors)", errors);
        $finish;
    end
    initial begin
        #(64'd200_000_000);
        $display("ERROR: watchdog (200 ms simulated)");
        $display("TEST FAILED (watchdog)");
        $finish;
    end
endmodule
