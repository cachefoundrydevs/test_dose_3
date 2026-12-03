# tb_wo: testbench for rtl/ (cache_v7 without the single-port wrapper, L1-L2 document packets)

Placeholder. The files used by `.github/workflows/sim_wo_wrapper.yml` will be added here:

- `l2_pkt_model.v`: L2 model that speaks the four L1-L2 packets of `l1d_top`
- `tb_smoke_wo_wrapper_L2.v`: smoke test, top module `tb_smoke_wo_wrapper_L2`
- `run_iverilog.sh`: local compile and run script

Start the workflow by changing `request/sim_wo_wrapper_request.txt` in a push, or by hand (workflow_dispatch).
