// ============================================================================
// l1d_fields.vh  -  widths and bit positions DERIVED from the settings
// ============================================================================
// IN SIMPLE WORDS
//   l1d_defines.vh holds the settings (SETS = 64, WAYS = 4 ...). This file turns them
//   into the numbers the modules really need: how many bits is a tag? where does the
//   set number sit inside an address? how wide is a request packet? Nothing here is
//   typed twice - change a setting and every width follows.
//
// HOW TO USE IT
//   Include it INSIDE a module body, once, after the parameter list:
//       module l1d_xxx #(`L1D_PARAMS) ( ... );
//           `include "l1d_encodings.vh"
//           `include "l1d_fields.vh"
//   It only declares localparams (named constants), so it creates no hardware.
//   It has no include guard on purpose: every module needs its own copy of the
//   constants (a guard would hide the file from every module after the first one).
//   The including module must declare the parameters of `L1D_PARAMS.
//   Constraints: NUM_BANKS, SETS, WAYS, LINE_BYTES, MSHR_ENTRIES and VC_SLOTS are
//   powers of two and at least 2.
//
// THE ADDRESS, WITH A WORKED EXAMPLE (defaults: 64-bit address, 64-byte line, 4 banks, 64 sets)
//
//        63                          14 13      8 7    6 5          0
//       +------------------------------+---------+------+------------+
//       |            tag               |   set   | bank |   offset   |      TAG_WIDTH = 50, INDEX_WIDTH = 6,
//       +------------------------------+---------+------+------------+      BANK_WIDTH = 2, OFFSET_WIDTH = 6
//
//   Address 0x8000_1A48:  offset = 0x08 (byte 8 of the line)   bank = 1   set = 26   tag = 0x20000
//   - offset  picks the byte inside the 64-byte line
//   - bank    picks one of the 4 banks (so neighbouring lines go to different banks)
//   - set     picks the row inside the bank's arrays (tag RAM, state flops, PLRU bits)
//   - tag     is stored in the tag RAM and compared to see whether the line is the right one
//   A "line address" is the address WITHOUT the offset: {tag, set, bank} = 58 bits.
//
// THE PACKETS (several fields packed into one bus; the first field named is the highest bit)
//   Request packet  REQ_WIDTH = 146 bits:  | port | amo_operation | seq | amo | rd_wr | cacheable | size | master_id | idx | addr | data |
//                                        2       4      1     1      1        1        2        2        3     64     64
//        port   = request port number (0..LSU_PORTS-1), set by l1d_top; it comes back in the response (A2)
//        amo / seq: 1/0 = LR (load-reserved, rd_wr = 0) or SC (store-conditional, rd_wr = 1)
//                   1/1 = AMO read (rd_wr = 0) or AMO write (rd_wr = 1)        0/x = plain load / store
//        idx = the CPU's ROB index; it travels with the request and comes back with the response
//   Response packet RSP_WIDTH = 74 bits:  | port | rd_wr | size | master_id | idx | data |   (port = where the answer goes)
//   Snoop answer    SNP_RSP_WIDTH = 572 bits: | present | dirty | line address | line data |
// ============================================================================
// BANK_WIDTH/OFFSET_WIDTH/INDEX_WIDTH are bit counts ($clog2(n) = the number of bits needed to count n things);
// TAG_WIDTH is what is left of the address. *_LSB is the number of the lowest bit of that field.
localparam OFFSET_WIDTH    = $clog2(LINE_BYTES);
localparam BANK_WIDTH      = $clog2(NUM_BANKS);
localparam INDEX_WIDTH     = $clog2(SETS);
localparam TAG_WIDTH       = ADDR_WIDTH - INDEX_WIDTH - BANK_WIDTH - OFFSET_WIDTH;
localparam OFFSET_LSB  = 0;
localparam BANK_LSB    = OFFSET_WIDTH;
localparam INDEX_LSB   = OFFSET_WIDTH + BANK_WIDTH;
localparam TAG_LSB     = OFFSET_WIDTH + BANK_WIDTH + INDEX_WIDTH;
localparam LINE_ADDR_WIDTH = ADDR_WIDTH - OFFSET_WIDTH;           // address of a line (tag, index, bank)
// The same fields inside a line address (line = addr[ADDR_WIDTH-1:OFFSET_WIDTH]):
// Where the same fields sit inside a LINE address (the address without its 6 offset bits): the bank
// is now the lowest field, because the offset is gone.
localparam LINE_ADDR_BANK_LSB = 0;
localparam LINE_ADDR_SET_LSB  = BANK_WIDTH;
localparam LINE_ADDR_TAG_LSB  = BANK_WIDTH + INDEX_WIDTH;

// Line and data
// LINE_WIDTH = bits in a line (512). WRITE_DATA_BYTES = bytes of the CPU store data (8). GRANULES = how many such
// words fit in one line (8). WAY_WIDTH = bits needed to number the ways.
localparam LINE_WIDTH      = LINE_BYTES * 8;
localparam WAY_WIDTH       = $clog2(WAYS);
localparam WRITE_DATA_BYTES = WRITE_DATA_WIDTH / 8;
localparam GRANULES    = LINE_BYTES / WRITE_DATA_BYTES;    // 64-bit words per line
localparam GRANULE_IDX_WIDTH      = $clog2(GRANULES);
localparam GRANULE_IDX_LSB    = $clog2(WRITE_DATA_BYTES);          // address bit where the word number starts

// Request packet (input queue -> bank selector -> bank), LSB first:
//   | line | port | amo_operation | seq | amo | rd_wr | cacheable | size | master_id | idx | addr | data |
//   line (cache_v5 C-20): 1 = a whole-line VPU access (load or store of 64 bytes, address aligned). For a vector STORE the
//   data field carries the number of the per-bank vector data place that holds its 512 bits (set at the bank door).
//   amo / seq: 1/0 = LR (read) or SC (write); 1/1 = AMO (cache_v2_bank_pipe: ONE request, computed in the cache:
//   read in S1, AMO unit in S2, write in S3; amo_operation says which AMO; operand in data; the old value is answered).
// The fields are packed from the lowest bit up: data first, then addr, idx, ... The address of a request
// packet p is p[REQ_ADDR_LSB +: ADDR_WIDTH]  ("ADDR_WIDTH bits starting at bit REQ_ADDR_LSB").
localparam REQ_DATA_LSB  = 0;
localparam REQ_ADDR_LSB  = REQ_DATA_LSB + WRITE_DATA_WIDTH;
localparam REQ_ROB_IDX_LSB   = REQ_ADDR_LSB + ADDR_WIDTH;
localparam REQ_MASTER_ID_LSB   = REQ_ROB_IDX_LSB  + ROB_IDX_WIDTH;
localparam REQ_SIZE_LSB  = REQ_MASTER_ID_LSB  + MASTER_ID_WIDTH;
localparam REQ_CACHEABLE_BIT = REQ_SIZE_LSB + ACCESS_SIZE_WIDTH;
localparam REQ_IS_WRITE_BIT  = REQ_CACHEABLE_BIT + 1;
localparam REQ_AMO_BIT   = REQ_IS_WRITE_BIT + 1;
localparam REQ_READ_MODIFY_WRITE_BIT   = REQ_AMO_BIT + 1;
localparam REQ_AMO_OPERATION_LSB = REQ_READ_MODIFY_WRITE_BIT + 1;         // cache_v2_bank_pipe: AMO operation (4 bits, AMO_* in l1d_encodings.vh)
localparam AMO_OPERATION_WIDTH      = 4;                           // AMO_OPERATION_WIDTH = 4 bits
// A2: the request port number is the top field; PORT_IDX_WIDTH = 2 bits (LSU_PORTS = 4), 1 bit when there is only one port
localparam PORT_IDX_WIDTH        = (LSU_PORTS > 1) ? $clog2(LSU_PORTS) : 1;   // PORT_IDX_WIDTH = 2 bits
localparam REQ_PORT_LSB  = REQ_AMO_OPERATION_LSB + AMO_OPERATION_WIDTH;                    // lowest bit of the port field
localparam REQ_WHOLE_LINE_BIT  = REQ_PORT_LSB + PORT_IDX_WIDTH;                      // cache_v5 C-20: 1 = whole-line VPU access
// cache_v6 prefetch: a prefetch runs the pipeline as a tagged load (no answer, no tracker entry). REQ_PF_BIT = 1 marks it,
// REQ_PF_UNIQUE_BIT = 1 asks for the line unique (ReadUnique, store-line prefetch). Never carried in the rd_wr bit.
localparam REQ_PF_BIT    = REQ_WHOLE_LINE_BIT + 1;                           // 1 = prefetch operation
localparam REQ_PF_UNIQUE_BIT   = REQ_PF_BIT + 1;                             // 1 = prefetch wants the line unique
localparam REQ_WIDTH         = REQ_PF_UNIQUE_BIT + 1;                            // REQ_WIDTH = 148 bits
// cache_v5 C-20: vector store data places per bank (l1d_vec_store_buf) and the width of a place number
localparam VECTOR_STORE_SLOTS     = `L1D_VEC_SLOTS;                              // VECTOR_STORE_SLOTS = 2 places
localparam VECTOR_SLOT_IDX_WIDTH    = (VECTOR_STORE_SLOTS > 1) ? $clog2(VECTOR_STORE_SLOTS) : 1;    // VECTOR_SLOT_IDX_WIDTH = 1 bit

// Response packet (bank -> response merger -> final_r_*), LSB first:
//   | port | rd_wr | size | master_id | idx | data |   (port added in A2)
// Same idea for the response: p[RSP_ROB_IDX_LSB +: ROB_IDX_WIDTH] is the ROB index of the answered request.
localparam RSP_DATA_LSB = 0;
localparam RSP_ROB_IDX_LSB  = RSP_DATA_LSB + WRITE_DATA_WIDTH;
localparam RSP_MASTER_ID_LSB  = RSP_ROB_IDX_LSB  + ROB_IDX_WIDTH;
localparam RSP_SIZE_LSB = RSP_MASTER_ID_LSB  + MASTER_ID_WIDTH;
localparam RSP_IS_WRITE_BIT = RSP_SIZE_LSB + ACCESS_SIZE_WIDTH;
localparam RSP_PORT_LSB = RSP_IS_WRITE_BIT + 1;                          // lowest bit of the port field: l1d_top routes on it
localparam RSP_WIDTH        = RSP_PORT_LSB + PORT_IDX_WIDTH;                     // RSP_WIDTH = 74 bits

// Snoop response packet (bank -> l1d_snoop_ctrl -> snpr_*), LSB first:
//   | present | dirty | line address | line data |
localparam SNP_RSP_DATA_LSB  = 0;
localparam SNP_RSP_LINE_ADDR_LSB  = SNP_RSP_DATA_LSB + LINE_WIDTH;
localparam SNP_RSP_DIRTY_BIT = SNP_RSP_LINE_ADDR_LSB + LINE_ADDR_WIDTH;
localparam SNP_RSP_PRESENT_BIT  = SNP_RSP_DIRTY_BIT + 1;
localparam SNP_RSP_WIDTH         = SNP_RSP_PRESENT_BIT + 1;
localparam SNP_RSP_FREE_CNT_WIDTH     = $clog2(SNP_RSP_FIFO_DEPTH + 1);     // snoop response FIFO free count
localparam SNP_BUF_IDX_WIDTH       = (SNP_BUF_DEPTH > 2) ? $clog2(SNP_BUF_DEPTH) : 1;  // snoop buffer entry number

// MSHR, victim cache and AXI ids
// Widths of the numbers that name an MSHR entry, a victim-cache slot, a non-cacheable entry.
// AXI id = { non-cacheable flag, bank number, sub id }. The sub id is the MSHR entry (cacheable read), the
// victim-cache slot (writeback) or 0 (non-cacheable). The memory returns the id with R / B, which is how a
// data beat finds its way back to the right bank and entry.
localparam MSHR_ID_WIDTH   = $clog2(MSHR_ENTRIES);
localparam VC_ID_WIDTH     = $clog2(VC_SLOTS);
localparam NC_ID_WIDTH     = (MSHR_NC_ENTRIES > 1) ? $clog2(MSHR_NC_ENTRIES) : 1;
localparam AXI_SUB_ID_WIDTH = (MSHR_ID_WIDTH >= VC_ID_WIDTH)
                         ? ((MSHR_ID_WIDTH >= NC_ID_WIDTH) ? MSHR_ID_WIDTH : NC_ID_WIDTH)
                         : ((VC_ID_WIDTH   >= NC_ID_WIDTH) ? VC_ID_WIDTH   : NC_ID_WIDTH);
// AXI id = { nc, bank, sub-id }; l1d_top's AXI_ID_W parameter must be at least this.
localparam AXI_ID_MIN_WIDTH = 1 + BANK_WIDTH + AXI_SUB_ID_WIDTH;

// Per-bank bookkeeping
// SEAT_IDX_WIDTH = bits to number the seats; RSP_FREE_CNT_WIDTH = bits of the response-FIFO free count; WAIT_ID_WIDTH = width of "the thing
// a waiting seat waits on" (an MSHR entry number or a victim-cache slot number, whichever is wider).
// cache_v6: the "seat" of a CPU request is its entry in the bank's request tracker (l1d_req_tracker, TRACKER_ENTRIES = 8 per bank)
localparam SEAT_IDX_WIDTH      = (TRACKER_ENTRIES > 1) ? $clog2(TRACKER_ENTRIES) : 1;      // tracker entry number, SEAT_IDX_WIDTH = 3 bits
localparam TRACKER_FREE_CNT_WIDTH   = $clog2(TRACKER_ENTRIES + 1);                           // tracker free count 0..8, TRACKER_FREE_CNT_WIDTH = 4 bits
localparam RSP_FREE_CNT_WIDTH      = $clog2(RSP_FIFO_DEPTH + 1);                       // response FIFO free count
localparam WAIT_ID_WIDTH       = (MSHR_ID_WIDTH >= VC_ID_WIDTH) ? MSHR_ID_WIDTH : VC_ID_WIDTH;     // id a waiting seat waits on
localparam SET_WAY_WIDTH   = INDEX_WIDTH + WAY_WIDTH;                                   // data array address {set, way}

// cache_v6 ECC (SECDED): the data array stores every 8-byte granule with DATA_ECC_WIDTH check bits, the tag array stores the tag
// with TAG_ECC_WIDTH check bits. Hamming SECDED needs p + 1 check bits where 2**p >= k + p + 1 for k data bits: k = 64 -> p = 7,
// 8 check bits (72,64); k = 50 -> p = 6, 7 check bits (57,50). With HAS_ECC = 0 both widths are 0 (the old 512 / 50-bit words).
localparam GRANULE_DATA_WIDTH   = WRITE_DATA_BYTES * 8;                                   // bits of one ECC granule, 64
localparam DATA_HAMMING_WIDTH  = (GRANULE_DATA_WIDTH <= 4)   ? 3 : (GRANULE_DATA_WIDTH <= 11)  ? 4 : (GRANULE_DATA_WIDTH <= 26) ? 5 :
                         (GRANULE_DATA_WIDTH <= 57)  ? 6 : (GRANULE_DATA_WIDTH <= 120) ? 7 : 8;                    // Hamming bits of a granule, 7
localparam TAG_HAMMING_WIDTH   = (TAG_WIDTH <= 4)   ? 3 : (TAG_WIDTH <= 11)  ? 4 : (TAG_WIDTH <= 26) ? 5 :
                         (TAG_WIDTH <= 57)  ? 6 : (TAG_WIDTH <= 120) ? 7 : 8;                            // Hamming bits of a tag, 6
localparam DATA_ECC_WIDTH  = (HAS_ECC != 0) ? (DATA_HAMMING_WIDTH + 1) : 0;             // check bits per granule, 8 (0 without ECC)
localparam TAG_ECC_WIDTH   = (HAS_ECC != 0) ? (TAG_HAMMING_WIDTH + 1) : 0;              // check bits per tag, 7 (0 without ECC)
localparam CODED_GRANULE_WIDTH     = GRANULE_DATA_WIDTH + DATA_ECC_WIDTH;                            // one coded granule, 72 bits
localparam CODED_LINE_WIDTH     = GRANULES * CODED_GRANULE_WIDTH;                                // one coded line (the data array word), 576 bits
localparam LINE_ECC_WIDTH  = GRANULES * DATA_ECC_WIDTH;                             // check bits of a whole line, 64
localparam CODED_TAG_WIDTH     = TAG_WIDTH + TAG_ECC_WIDTH;                                 // one coded tag (the tag array word), 57 bits

// AXI bursts
// Burst arithmetic: a 64-byte line over a 128-bit (16-byte) bus = 4 beats; ARLEN/AWLEN = beats - 1 = 3.
localparam AXI_STROBE_WIDTH  = AXI_DATA_WIDTH / 8;
localparam AXI_BEATS   = LINE_WIDTH / AXI_DATA_WIDTH;          // beats per line (4 at 128 bits)
localparam AXI_BURST_LEN     = AXI_BEATS - 1;                // ARLEN / AWLEN for a line
localparam AXI_BURST_SIZE    = $clog2(AXI_STROBE_WIDTH);           // ARSIZE / AWSIZE for a full beat
localparam BEAT_IDX_WIDTH      = (AXI_BEATS > 1) ? $clog2(AXI_BEATS) : 1;
localparam AXI_BYTE_OFFSET_WIDTH   = $clog2(AXI_STROBE_WIDTH);           // byte lane bits inside one AXI beat
