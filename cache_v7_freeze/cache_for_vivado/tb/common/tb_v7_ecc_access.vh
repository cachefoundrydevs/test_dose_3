    localparam CODED_LINE_W = 576;
    localparam CODED_TAG_W  = 57;
    function [CODED_LINE_W-1:0] sram_data_get;
        input integer bank;
        input integer way;
        input integer set;
        begin
            case (bank * 4 + way)
                0: sram_data_get = dut.u_dcache.g_bank[0].u_bank.u_bank_r.u_data_array.g_way[0].u_way_line_sram.memory[set];
                1: sram_data_get = dut.u_dcache.g_bank[0].u_bank.u_bank_r.u_data_array.g_way[1].u_way_line_sram.memory[set];
`ifndef TINY
                2: sram_data_get = dut.u_dcache.g_bank[0].u_bank.u_bank_r.u_data_array.g_way[2].u_way_line_sram.memory[set];
                3: sram_data_get = dut.u_dcache.g_bank[0].u_bank.u_bank_r.u_data_array.g_way[3].u_way_line_sram.memory[set];
`endif
                4: sram_data_get = dut.u_dcache.g_bank[1].u_bank.u_bank_r.u_data_array.g_way[0].u_way_line_sram.memory[set];
                5: sram_data_get = dut.u_dcache.g_bank[1].u_bank.u_bank_r.u_data_array.g_way[1].u_way_line_sram.memory[set];
`ifndef TINY
                6: sram_data_get = dut.u_dcache.g_bank[1].u_bank.u_bank_r.u_data_array.g_way[2].u_way_line_sram.memory[set];
                7: sram_data_get = dut.u_dcache.g_bank[1].u_bank.u_bank_r.u_data_array.g_way[3].u_way_line_sram.memory[set];
`endif
                8: sram_data_get = dut.u_dcache.g_bank[2].u_bank.u_bank_r.u_data_array.g_way[0].u_way_line_sram.memory[set];
                9: sram_data_get = dut.u_dcache.g_bank[2].u_bank.u_bank_r.u_data_array.g_way[1].u_way_line_sram.memory[set];
`ifndef TINY
                10: sram_data_get = dut.u_dcache.g_bank[2].u_bank.u_bank_r.u_data_array.g_way[2].u_way_line_sram.memory[set];
                11: sram_data_get = dut.u_dcache.g_bank[2].u_bank.u_bank_r.u_data_array.g_way[3].u_way_line_sram.memory[set];
`endif
                12: sram_data_get = dut.u_dcache.g_bank[3].u_bank.u_bank_r.u_data_array.g_way[0].u_way_line_sram.memory[set];
                13: sram_data_get = dut.u_dcache.g_bank[3].u_bank.u_bank_r.u_data_array.g_way[1].u_way_line_sram.memory[set];
`ifndef TINY
                14: sram_data_get = dut.u_dcache.g_bank[3].u_bank.u_bank_r.u_data_array.g_way[2].u_way_line_sram.memory[set];
                15: sram_data_get = dut.u_dcache.g_bank[3].u_bank.u_bank_r.u_data_array.g_way[3].u_way_line_sram.memory[set];
`endif
                default: sram_data_get = {CODED_LINE_W{1'bx}};
            endcase
        end
    endfunction
    task sram_data_put;
        input integer bank;
        input integer way;
        input integer set;
        input [CODED_LINE_W-1:0] word;
        begin
            case (bank * 4 + way)
                0: dut.u_dcache.g_bank[0].u_bank.u_bank_r.u_data_array.g_way[0].u_way_line_sram.memory[set] = word;
                1: dut.u_dcache.g_bank[0].u_bank.u_bank_r.u_data_array.g_way[1].u_way_line_sram.memory[set] = word;
`ifndef TINY
                2: dut.u_dcache.g_bank[0].u_bank.u_bank_r.u_data_array.g_way[2].u_way_line_sram.memory[set] = word;
                3: dut.u_dcache.g_bank[0].u_bank.u_bank_r.u_data_array.g_way[3].u_way_line_sram.memory[set] = word;
`endif
                4: dut.u_dcache.g_bank[1].u_bank.u_bank_r.u_data_array.g_way[0].u_way_line_sram.memory[set] = word;
                5: dut.u_dcache.g_bank[1].u_bank.u_bank_r.u_data_array.g_way[1].u_way_line_sram.memory[set] = word;
`ifndef TINY
                6: dut.u_dcache.g_bank[1].u_bank.u_bank_r.u_data_array.g_way[2].u_way_line_sram.memory[set] = word;
                7: dut.u_dcache.g_bank[1].u_bank.u_bank_r.u_data_array.g_way[3].u_way_line_sram.memory[set] = word;
`endif
                8: dut.u_dcache.g_bank[2].u_bank.u_bank_r.u_data_array.g_way[0].u_way_line_sram.memory[set] = word;
                9: dut.u_dcache.g_bank[2].u_bank.u_bank_r.u_data_array.g_way[1].u_way_line_sram.memory[set] = word;
`ifndef TINY
                10: dut.u_dcache.g_bank[2].u_bank.u_bank_r.u_data_array.g_way[2].u_way_line_sram.memory[set] = word;
                11: dut.u_dcache.g_bank[2].u_bank.u_bank_r.u_data_array.g_way[3].u_way_line_sram.memory[set] = word;
`endif
                12: dut.u_dcache.g_bank[3].u_bank.u_bank_r.u_data_array.g_way[0].u_way_line_sram.memory[set] = word;
                13: dut.u_dcache.g_bank[3].u_bank.u_bank_r.u_data_array.g_way[1].u_way_line_sram.memory[set] = word;
`ifndef TINY
                14: dut.u_dcache.g_bank[3].u_bank.u_bank_r.u_data_array.g_way[2].u_way_line_sram.memory[set] = word;
                15: dut.u_dcache.g_bank[3].u_bank.u_bank_r.u_data_array.g_way[3].u_way_line_sram.memory[set] = word;
`endif
                default: ;
            endcase
        end
    endtask
    function [CODED_TAG_W-1:0] sram_tag_get;
        input integer bank;
        input integer way;
        input integer set;
        begin
            case (bank * 4 + way)
                0: sram_tag_get = dut.u_dcache.g_bank[0].u_bank.u_bank_r.u_tag_array.g_way[0].u_way_tag_sram.memory[set];
                1: sram_tag_get = dut.u_dcache.g_bank[0].u_bank.u_bank_r.u_tag_array.g_way[1].u_way_tag_sram.memory[set];
`ifndef TINY
                2: sram_tag_get = dut.u_dcache.g_bank[0].u_bank.u_bank_r.u_tag_array.g_way[2].u_way_tag_sram.memory[set];
                3: sram_tag_get = dut.u_dcache.g_bank[0].u_bank.u_bank_r.u_tag_array.g_way[3].u_way_tag_sram.memory[set];
`endif
                4: sram_tag_get = dut.u_dcache.g_bank[1].u_bank.u_bank_r.u_tag_array.g_way[0].u_way_tag_sram.memory[set];
                5: sram_tag_get = dut.u_dcache.g_bank[1].u_bank.u_bank_r.u_tag_array.g_way[1].u_way_tag_sram.memory[set];
`ifndef TINY
                6: sram_tag_get = dut.u_dcache.g_bank[1].u_bank.u_bank_r.u_tag_array.g_way[2].u_way_tag_sram.memory[set];
                7: sram_tag_get = dut.u_dcache.g_bank[1].u_bank.u_bank_r.u_tag_array.g_way[3].u_way_tag_sram.memory[set];
`endif
                8: sram_tag_get = dut.u_dcache.g_bank[2].u_bank.u_bank_r.u_tag_array.g_way[0].u_way_tag_sram.memory[set];
                9: sram_tag_get = dut.u_dcache.g_bank[2].u_bank.u_bank_r.u_tag_array.g_way[1].u_way_tag_sram.memory[set];
`ifndef TINY
                10: sram_tag_get = dut.u_dcache.g_bank[2].u_bank.u_bank_r.u_tag_array.g_way[2].u_way_tag_sram.memory[set];
                11: sram_tag_get = dut.u_dcache.g_bank[2].u_bank.u_bank_r.u_tag_array.g_way[3].u_way_tag_sram.memory[set];
`endif
                12: sram_tag_get = dut.u_dcache.g_bank[3].u_bank.u_bank_r.u_tag_array.g_way[0].u_way_tag_sram.memory[set];
                13: sram_tag_get = dut.u_dcache.g_bank[3].u_bank.u_bank_r.u_tag_array.g_way[1].u_way_tag_sram.memory[set];
`ifndef TINY
                14: sram_tag_get = dut.u_dcache.g_bank[3].u_bank.u_bank_r.u_tag_array.g_way[2].u_way_tag_sram.memory[set];
                15: sram_tag_get = dut.u_dcache.g_bank[3].u_bank.u_bank_r.u_tag_array.g_way[3].u_way_tag_sram.memory[set];
`endif
                default: sram_tag_get = {CODED_TAG_W{1'bx}};
            endcase
        end
    endfunction
    task sram_tag_put;
        input integer bank;
        input integer way;
        input integer set;
        input [CODED_TAG_W-1:0] word;
        begin
            case (bank * 4 + way)
                0: dut.u_dcache.g_bank[0].u_bank.u_bank_r.u_tag_array.g_way[0].u_way_tag_sram.memory[set] = word;
                1: dut.u_dcache.g_bank[0].u_bank.u_bank_r.u_tag_array.g_way[1].u_way_tag_sram.memory[set] = word;
`ifndef TINY
                2: dut.u_dcache.g_bank[0].u_bank.u_bank_r.u_tag_array.g_way[2].u_way_tag_sram.memory[set] = word;
                3: dut.u_dcache.g_bank[0].u_bank.u_bank_r.u_tag_array.g_way[3].u_way_tag_sram.memory[set] = word;
`endif
                4: dut.u_dcache.g_bank[1].u_bank.u_bank_r.u_tag_array.g_way[0].u_way_tag_sram.memory[set] = word;
                5: dut.u_dcache.g_bank[1].u_bank.u_bank_r.u_tag_array.g_way[1].u_way_tag_sram.memory[set] = word;
`ifndef TINY
                6: dut.u_dcache.g_bank[1].u_bank.u_bank_r.u_tag_array.g_way[2].u_way_tag_sram.memory[set] = word;
                7: dut.u_dcache.g_bank[1].u_bank.u_bank_r.u_tag_array.g_way[3].u_way_tag_sram.memory[set] = word;
`endif
                8: dut.u_dcache.g_bank[2].u_bank.u_bank_r.u_tag_array.g_way[0].u_way_tag_sram.memory[set] = word;
                9: dut.u_dcache.g_bank[2].u_bank.u_bank_r.u_tag_array.g_way[1].u_way_tag_sram.memory[set] = word;
`ifndef TINY
                10: dut.u_dcache.g_bank[2].u_bank.u_bank_r.u_tag_array.g_way[2].u_way_tag_sram.memory[set] = word;
                11: dut.u_dcache.g_bank[2].u_bank.u_bank_r.u_tag_array.g_way[3].u_way_tag_sram.memory[set] = word;
`endif
                12: dut.u_dcache.g_bank[3].u_bank.u_bank_r.u_tag_array.g_way[0].u_way_tag_sram.memory[set] = word;
                13: dut.u_dcache.g_bank[3].u_bank.u_bank_r.u_tag_array.g_way[1].u_way_tag_sram.memory[set] = word;
`ifndef TINY
                14: dut.u_dcache.g_bank[3].u_bank.u_bank_r.u_tag_array.g_way[2].u_way_tag_sram.memory[set] = word;
                15: dut.u_dcache.g_bank[3].u_bank.u_bank_r.u_tag_array.g_way[3].u_way_tag_sram.memory[set] = word;
`endif
                default: ;
            endcase
        end
    endtask
    task flip_data_way;
        input integer bank;
        input integer way;
        input integer set;
        input integer bitpos;
        reg [CODED_LINE_W-1:0] word;
        begin
            word = sram_data_get(bank, way, set);
            word[bitpos] = ~word[bitpos];
            sram_data_put(bank, way, set, word);
        end
    endtask
    task flip_tag_way;
        input integer bank;
        input integer way;
        input integer set;
        input integer bitpos;
        reg [CODED_TAG_W-1:0] word;
        begin
            word = sram_tag_get(bank, way, set);
            word[bitpos] = ~word[bitpos];
            sram_tag_put(bank, way, set, word);
        end
    endtask
    task flip_data_all_ways;
        input integer bank;
        input integer set;
        input integer bitpos;
        integer way_i;
        begin
            for (way_i = 0; way_i < WAYS; way_i = way_i + 1) flip_data_way(bank, way_i, set, bitpos);
        end
    endtask
    task flip_tag_all_ways;
        input integer bank;
        input integer set;
        input integer bitpos;
        integer way_i;
        begin
            for (way_i = 0; way_i < WAYS; way_i = way_i + 1) flip_tag_way(bank, way_i, set, bitpos);
        end
    endtask
