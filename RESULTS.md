# ASAP7 synthesis + place and route

Ideal-wire assumptions removed: placement, clock tree and routing are done. SRAM macros are ESTIMATES
(no ASAP7 memory compiler). I/O delay 0, clock uncertainty 5 %. Fmax = 1000 / (period - worst setup slack).

| top | corner | period ps | synth | pnr | last stage | setup WS ps | TNS ps | hold WS ps | area um2 | Fmax GHz |
|---|---|---|---|---|---|---|---|---|---|---|
| l1d_bank | BC | 500 | 0 | 2 | 5_1_grt.json | -471.855 | -930469 | -384.344 | 51046.1 | 1.029 |
| l1d_bank | TC | 333 | 0 | 2 | 5_1_grt.json | -988.235 | -7102310.0 | -432.77 | 52723.8 | 0.757 |
| l1d_bank | TC | 500 | 0 | 2 | 5_1_grt.json | -882.806 | -3806460.0 | -401.746 | 52093.7 | 0.723 |
| l1d_top | BC | 333 | 0 | 2 | 3_5_place_dp.json | -906.142 | -60316900.0 | -1.66664 | 244174 | 0.807 |
| l1d_top | BC | 500 | 0 | 2 | 4_1_cts.json | -816.109 | -26167200.0 | -930.847 | 245493 | 0.76 |
| l1d_top | TC | 333 | 0 | 2 | 4_1_cts.json | -1300.64 | -71733300.0 | -1079.99 | 258190 | 0.612 |
| l1d_top | TC | 500 | 0 | 2 | 4_1_cts.json | -1118.38 | -51768400.0 | -1026.46 | 251586 | 0.618 |

Exit code 0 = stage finished; na = not started. Per-stage slacks:

- l1d_bank BC 500 ps: 2_1_floorplan [25.3], 3_3_place_gp [-204.3], 3_4_place_resized [-204.3], 3_5_place_dp [-201.9], 4_1_cts [-513.5], 5_1_grt [-471.9]
- l1d_bank TC 333 ps: 2_1_floorplan [-263.7], 3_3_place_gp [-598.1], 3_4_place_resized [-598.1], 3_5_place_dp [-596.7], 4_1_cts [-1048.5], 5_1_grt [-988.2]
- l1d_bank TC 500 ps: 2_1_floorplan [-105.0], 3_3_place_gp [-525.4], 3_4_place_resized [-514.1], 3_5_place_dp [-513.8], 4_1_cts [-944.5], 5_1_grt [-882.8]
- l1d_top BC 333 ps: 2_1_floorplan [-133.2], 3_3_place_gp [-911.7], 3_4_place_resized [-911.7], 3_5_place_dp [-906.1]
- l1d_top BC 500 ps: 2_1_floorplan [4.5], 3_3_place_gp [-649.1], 3_4_place_resized [-649.1], 3_5_place_dp [-642.9], 4_1_cts [-816.1]
- l1d_top TC 333 ps: 2_1_floorplan [-302.5], 3_3_place_gp [-1334.4], 3_4_place_resized [-1334.4], 3_5_place_dp [-1327.5], 4_1_cts [-1300.6]
- l1d_top TC 500 ps: 2_1_floorplan [-143.8], 3_3_place_gp [-1183.9], 3_4_place_resized [-1183.9], 3_5_place_dp [-1179.7], 4_1_cts [-1118.4]
