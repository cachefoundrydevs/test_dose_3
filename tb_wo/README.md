# tb_wo_wrapper_L2: smoke testbench for `rtl_wo_wrapper_L2` (document L2 packets)

**NEVER RUN.** Written on 2026-12-03 on a machine with no simulator (no Icarus, Verilator or Vivado). Checked only by
reading and by `check_ports.pl` (below). Expect first-run fixes in the testbench before its results mean anything.

## Files
| File | What it is |
|---|---|
| `l2_pkt_model.v` | behavioural L2 (testbench only): the four channels of the document plus the side pins `l1_dcache_req_nc`, `l1_dcache_req_mask`, `l1d_rsp_err`; 1 MiB line memory; request log; snoop tasks |
| `tb_smoke_wo_wrapper_L2.v` | top `tb_smoke_wo_wrapper_L2`: `l1d_top` at its DEFAULT parameters + the model, directed tests (a) to (g) |
| `run_iverilog.sh` | compile + run with Icarus (`iverilog -g2012`), from `cache_v7/` (the script changes there itself); exit 0 only with `TEST PASSED` and no `ERROR` |
| `check_ports.pl` | static check: every port of the `l1d_top` and `l2_pkt_model` instances is connected once, no unknown port, widths equal at the defaults (`perl tb_wo_wrapper_L2/check_ports.pl` from `cache_v7/`) |

Run: `sh tb_wo_wrapper_L2/run_iverilog.sh` (log in `cache_v7/build/smoke.log`).
Output rules (CI style): every check prints `PASS: ...` or `ERROR FAIL: ...`; the model prints `ERROR ...` on a
protocol fault; the last line is `TEST PASSED` only when the error count of testbench + model is 0.

## The L2 model (`l2_pkt_model.v`)
- Parameters: `RSP_LATENCY` (10), `MEM_ADDR_BITS` (20 = 1 MiB; the task suggested 64 KiB, but the eviction tests need
  20 lines of one set and the set stride is 16 KiB), `GRANT_SHARED_ON_READ` (0), `OUT_OF_ORDER` (0), `REQ_READY_PCT`
  and `ANS_READY_PCT` (100; lower values exercise the "valid held, data stable" rule, which the model checks).
- Memory pattern: word w of line L (L = PA[55:6]) = `{8'hA5, L[49:0], w[2:0], 3'b000}`.
- Read: line, UC (or SC with `GRANT_SHARED_ON_READ`); ReadUnique: UC; hook `force_grant_dirty` = next line read UD.
  NC read: only the masked bytes, in place. Write-back: whole line stored, ack (data 0, IS 0, PD 0, same MID / TRID).
  NC write: masked bytes stored, ack. Hook `force_error_once` = next response with `l1d_rsp_err = 1`.
- Rule of the cache README section 6 (2) kept: a line-read response is held while a snoop on that line is open. Acks
  are never held. A dirty snoop answer is written into the memory.
- Log per request: address, RW, MID, TRID, IS, PD, RU, nc, mask, data, cycle, answered, IS / PD / err / data sent back.
- Snoop tasks: `snoop_send`, `snoop_wait_next`, `snoop_invalidate`, `snoop_downgrade` (packet `{PA[59:6], 6'b0, SID,
  action}`); the model flags an answer whose SID has no open snoop (= two answers for one snoop or a wrong SID).

## What the smoke test checks (CPU port 0 / 1 loads, port 2 stores, port 3 VPU tied off, `pf_enable = 0`)
| Test | Checks |
|---|---|
| (a) | load miss on port 0 -> exactly one L2 request, RW 0 RU 0 PD 0 IS 0, nc 0, mask all ones, MID 01; data = pattern; second load (port 0) and a 4-byte load (port 1) hit: right data, no new L2 request |
| (b) | store miss on port 2 -> exactly one request, ReadUnique (RU 1), granted UC; load on port 0 returns the stored value, the neighbour word keeps the pattern, no new L2 request |
| (c) | dirty line, then WAYS + VC_SLOTS + 4 = 16 loads to the same bank and set -> write-back RW 1 PD 1 IS 0 RU 0 nc 0 mask all ones, data = the dirty line, acked by the model; model memory = stored value; only one request for that line |
| (d) | invalidate clean line: Dirty 0 + SID, the next load misses (new L2 read); invalidate dirty line: Dirty 1 + data + SID, next load misses and gets the value back from the L2; downgrade dirty line: Dirty 1 + data + SID, next load (port 1) hits with the stored value; snoop to a line never cached: Dirty 0 + SID; two snoops in flight (banks 0 and 3, SIDs 5 and 2): one answer each with its own SID; answers = snoops |
| (e) | NC load (4 bytes): nc 1, RW 0, RU 0, mask = the 4 bytes, data right; NC store (8 bytes): RW 1, nc 1, PD 0, IS 0, mask = the 8 bytes, data in place, model memory changed only in those bytes; NC load of it returns the value |
| (f) | `force_grant_dirty`: the read is granted UD; 16 loads to its set -> write-back RW 1 PD 1 (the line was installed Modified), data = the line |
| (g) | `l2_error_sticky` 0 before, `force_error_once` on a load miss (port 1) -> `l2_error_sticky` = 1 |
| end | no response pending, every request answered once, one snoop answer per snoop, no uncorrectable ECC error, `amo_lock_timeout_sticky` = 0, watchdog (400 us) |
| always | no duplicate CPU answer per (port, ROB index), port 3 never answers; model protocol checks (MID 01, IS 0 in requests, no RU on writes, no PD on NC, address range, stability while not ready) |

## What is NOT tested
- LR / SC / AMO (port 0 / 1 `is_lr`, port 2 `is_sc` / `is_amo`), the reservation and its clear by snoops.
- VPU port 3 (vector line load / store).
- `flush_request` / `clean_request`, `flush_complete` / `clean_complete`, the R2 "clean window" and the WBPEND snoop hold
  (a snoop that hits a line whose write-back is not yet acked).
- SC grant (`GRANT_SHARED_ON_READ = 1`), a store to an S line (upgrade), IS 1 PD 1 responses.
- Out-of-order responses (`OUT_OF_ORDER = 1`), back-pressure (`REQ_READY_PCT` / `ANS_READY_PCT` < 100), TRID exhaustion
  (more than 64 requests out), several requests in flight on one port, same-cycle requests on several ports.
- Snoop vs refill races (snoop while the line is in an MSHR, the refill hand-over hold, a snoop hitting a VC slot),
  snoop buffer full / head-of-line blocking, reserved actions 10 / 11.
- Victim-cache swap back (a load hitting a VC slot), error response with a UD grant, error on a write ack or NC answer.
- Prefetchers (`pf_enable = 0` throughout), ECC errors / scrubbing, the hit latency in cycles.
- Request packet address of NC accesses (only printed as INFO; the line address and the mask are checked).

## Assumptions (CPU pins, from the `l1d_top` header PORT RULES)
- Inputs change only on the falling edge; a request is valid for exactly one rising edge; it is sent only when
  `cpu_request_stop_N = 0` at that falling edge.
- `lsu_response_read_enable_N` is held 1, so an answer is taken at the first rising edge it is valid.
- Load data is the requested bytes from bit 0, upper bits 0; a store answer has `lsu_response_is_write_ack_2 = 1`.
- A dirty victim is written back only when its bank's victim cache has no free slot (`l1d_victim_cache.v` header), so
  the eviction tests fill one set with WAYS + VC_SLOTS + 4 lines.
- The model MIRRORS the RTL's reading of the document where the document is open (`rtl_wo_wrapper_L2/README.md`
  section 5, items 1 to 4): snoop address field = PA[59:0] with the low 6 bits 0, actions 00 / 01 only, response MID
  copied from the request, IS 1 PD 1 never sent. So this test cannot find a disagreement between the RTL and the L2
  team on these points.

## Could not verify (nothing was compiled or run)
- Icarus acceptance of: hierarchical reads of `u_l2.*` arrays inside testbench functions, hierarchical task calls
  into the model (`u_l2.snoop_invalidate(...)`), string arguments to the `check` task.
- 4-state X: the SRAMs (`common/l1d_sram_tdp.v`) have no `initial` block, so unwritten words read X. By reading, the
  ECC flags are gated (tag UE "AND the way is valid", `l1d_bank_s2.v` line 294; data UE by the hit-way one-hot, line
  524), so X should not reach `ecc_uncorrectable_sticky`; if it does, or the pipeline hangs on X, try
  `EXTRA_DEFS="-DL1D_HAS_ECC=0" sh tb_wo_wrapper_L2/run_iverilog.sh` as a diagnostic.
- Whether the two snoops of (d5) are really in flight together (a NOTE is printed if the first was answered before the
  second was sent).
- `run_iverilog.sh` writes `build/smoke.vvp` and `build/smoke.log` in `cache_v7/build/` (outside this folder).
