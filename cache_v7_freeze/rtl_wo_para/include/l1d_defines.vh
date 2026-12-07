`ifndef L1D_DEFINES_VH
`define L1D_DEFINES_VH
`define L1D_ADDR_W            64
`define L1D_LINE_BYTES        64
`define L1D_NUM_BANKS         4
`define L1D_SETS              64
`define L1D_WAYS              4
`define L1D_WRITE_DATA_WIDTH  64
`define L1D_MEM_SIZE_BITS     2
`define L1D_MASTER_ID_BITS    2
`define L1D_IDX_BITS          3
`define L1D_LSU_BUF_DEPTH     8
`define L1D_TRK_ENTRIES       8
`define L1D_TRK_ALLOC_MAX     4
`define L1D_TRK_REFILL_RSV    2
`define L1D_PC_W              64
`define L1D_MSHR_ENTRIES      8
`define L1D_MSHR_NC_ENTRIES   2
`define L1D_VC_SLOTS          8
`define L1D_RESP_FIFO_DEPTH   5
`define L1D_REFILL_SKIP       2
`define L1D_SNP_BUF_DEPTH     2
`define L1D_SNP_RESP_DEPTH    2
`define L1D_PF_FIFO_DEPTH     4
`define L1D_PF_MSHR_MAX       2
`define L1D_PF_PAGE_BYTES     4096
`define L1D_PF_HOLD_MAX       2
`ifndef L1D_PF_TRAIN_FRONT
`define L1D_PF_TRAIN_FRONT    0
`endif
`define L1D_SNP_STARVE        8
`define L1D_LOCK_TIMEOUT      1024
`define L1D_RSV_CLR_ON_EVICT  1
`define L1D_AXI_DATA_W        128
`define L1D_AXI_ADDR_W        64
`define L1D_LSU_PORTS         4
`define L1D_PORT_QUEUE_DEPTH  2
`ifndef L1D_HAS_VPU
`define L1D_HAS_VPU           1
`endif
`define L1D_VEC_SLOTS         2
`define L1D_HAS_MISS          1
`define L1D_HAS_VC            1
`define L1D_HAS_NC            1
`define L1D_HAS_SNOOP         1
`define L1D_HAS_AMO           1
`ifndef L1D_HAS_PF
`define L1D_HAS_PF            1
`endif
`ifndef L1D_HAS_ECC
`define L1D_HAS_ECC           1
`endif
`ifndef L1D_DBG_WD
`define L1D_DBG_WD 500
`endif
`define L1D_PARAMS \
    parameter ADDR_WIDTH           = `L1D_ADDR_W, \
    parameter LINE_BYTES       = `L1D_LINE_BYTES, \
    parameter NUM_BANKS        = `L1D_NUM_BANKS, \
    parameter SETS             = `L1D_SETS, \
    parameter WAYS             = `L1D_WAYS, \
    parameter WRITE_DATA_WIDTH = `L1D_WRITE_DATA_WIDTH, \
    parameter ACCESS_SIZE_WIDTH    = `L1D_MEM_SIZE_BITS, \
    parameter MASTER_ID_WIDTH   = `L1D_MASTER_ID_BITS, \
    parameter ROB_IDX_WIDTH         = `L1D_IDX_BITS, \
    parameter LSU_BUF_DEPTH    = `L1D_LSU_BUF_DEPTH, \
    parameter TRACKER_ENTRIES      = `L1D_TRK_ENTRIES, \
    parameter TRACKER_REFILL_RESERVED   = `L1D_TRK_REFILL_RSV, \
    parameter MSHR_ENTRIES     = `L1D_MSHR_ENTRIES, \
    parameter MSHR_NC_ENTRIES  = `L1D_MSHR_NC_ENTRIES, \
    parameter VC_SLOTS         = `L1D_VC_SLOTS, \
    parameter RSP_FIFO_DEPTH  = `L1D_RESP_FIFO_DEPTH, \
    parameter REFILL_SKIP_CYCLES      = `L1D_REFILL_SKIP, \
    parameter SNP_BUF_DEPTH    = `L1D_SNP_BUF_DEPTH, \
    parameter SNP_RSP_FIFO_DEPTH   = `L1D_SNP_RESP_DEPTH, \
    parameter PF_FIFO_DEPTH    = `L1D_PF_FIFO_DEPTH, \
    parameter REFILL_SNP_LOSS_MAX       = `L1D_SNP_STARVE, \
    parameter AMO_LOCK_TIMEOUT     = `L1D_LOCK_TIMEOUT, \
    parameter RESERVATION_CLEAR_ON_EVICT = `L1D_RSV_CLR_ON_EVICT, \
    parameter HAS_SNOOP        = `L1D_HAS_SNOOP, \
    parameter HAS_AMO          = `L1D_HAS_AMO, \
    parameter AXI_DATA_WIDTH       = `L1D_AXI_DATA_W, \
    parameter AXI_ADDR_WIDTH       = `L1D_AXI_ADDR_W, \
    parameter LSU_PORTS        = `L1D_LSU_PORTS, \
    parameter PC_WIDTH             = `L1D_PC_W, \
    parameter TRACKER_ALLOCATE_MAX    = `L1D_TRK_ALLOC_MAX, \
    parameter PF_MSHR_MAX      = `L1D_PF_MSHR_MAX, \
    parameter HAS_ECC          = `L1D_HAS_ECC, \
    parameter HAS_PF           = `L1D_HAS_PF
`define L1D_PARAMS_PASS \
    .ADDR_WIDTH(ADDR_WIDTH), \
    .LINE_BYTES(LINE_BYTES), \
    .NUM_BANKS(NUM_BANKS), \
    .SETS(SETS), \
    .WAYS(WAYS), \
    .WRITE_DATA_WIDTH(WRITE_DATA_WIDTH), \
    .ACCESS_SIZE_WIDTH(ACCESS_SIZE_WIDTH), \
    .MASTER_ID_WIDTH(MASTER_ID_WIDTH), \
    .ROB_IDX_WIDTH(ROB_IDX_WIDTH), \
    .LSU_BUF_DEPTH(LSU_BUF_DEPTH), \
    .TRACKER_ENTRIES(TRACKER_ENTRIES), \
    .TRACKER_REFILL_RESERVED(TRACKER_REFILL_RESERVED), \
    .MSHR_ENTRIES(MSHR_ENTRIES), \
    .MSHR_NC_ENTRIES(MSHR_NC_ENTRIES), \
    .VC_SLOTS(VC_SLOTS), \
    .RSP_FIFO_DEPTH(RSP_FIFO_DEPTH), \
    .REFILL_SKIP_CYCLES(REFILL_SKIP_CYCLES), \
    .SNP_BUF_DEPTH(SNP_BUF_DEPTH), \
    .SNP_RSP_FIFO_DEPTH(SNP_RSP_FIFO_DEPTH), \
    .PF_FIFO_DEPTH(PF_FIFO_DEPTH), \
    .REFILL_SNP_LOSS_MAX(REFILL_SNP_LOSS_MAX), \
    .AMO_LOCK_TIMEOUT(AMO_LOCK_TIMEOUT), \
    .RESERVATION_CLEAR_ON_EVICT(RESERVATION_CLEAR_ON_EVICT), \
    .HAS_SNOOP(HAS_SNOOP), \
    .HAS_AMO(HAS_AMO), \
    .AXI_DATA_WIDTH(AXI_DATA_WIDTH), \
    .AXI_ADDR_WIDTH (AXI_ADDR_WIDTH), \
    .LSU_PORTS(LSU_PORTS), \
    .PC_WIDTH(PC_WIDTH), \
    .TRACKER_ALLOCATE_MAX(TRACKER_ALLOCATE_MAX), \
    .PF_MSHR_MAX(PF_MSHR_MAX), \
    .HAS_ECC(HAS_ECC), \
    .HAS_PF(HAS_PF)
`endif
