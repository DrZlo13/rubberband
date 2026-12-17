# Test boards

KiCad boards for testing the router: through vias only, no fine-pitch BGA, each exports cleanly
with `kicad/export_board.py`. Full metadata (stack, rules, human reference layout, published
baselines of other routers, pinned upstream sources and git blob hashes) is in `manifest.json`.

- **Bundled** boards are in this directory, each with its upstream `LICENSE`.
- **Extended** boards are too large to bundle or not licensed for redistribution. Fetch them
  from their upstream repositories at the pinned commit (verified by git blob hash):

      python3 tools/fetch_test_data.py            # → test_data/extended/<id>/
      python3 tools/fetch_test_data.py bm9 video  # only some
      python3 tools/fetch_test_data.py --verify   # also re-check the bundled files

Categories:

- `1layer/`: Topola unilayer tests, unrouted; 2 layers in the file, meant to be routed on `F.Cu` alone.
- `2layer/`: real 2-layer boards routed by a human, plus unrouted Topola two-layer tests.
- `multilayer_signal/`: 4 signal layers, no zones.
- `multilayer_planes/`: 4 and 6 layers with inner planes. Most keep `In1.Cu`/`In2.Cu` typed
  `signal` and pour GND or a supply over them, so a plane must be detected by a large inner zone,
  not only by the layer type.
- `cypress/`: the NVlabs Cypress placement benchmarks `small-1…10` (unrouted, SMD on both sides),
  renamed `s1…s10`, with a board outline added by `kicad/add_outline.py`.

`intent/<board>.kicad_dru`: the designer's intent a board's own rules leave out (which nets are
differential pairs, with their width and gap from the board's net classes), as KiCad rules that
`export_board.py` appends to the board's (`tools/remote.sh` and `tools/bench.sh` pass them).

Re-audit (KiCad's Python):

    "$PY" tools/audit_boards.py test_data --json out/audit.json

The boards are third-party work under their own licences, not under the rubberband licence.

| Board | | Layers | Nets | Conn. | Vias (human) | Licence | Author | Source |
|---|---|---:|---:|---:|---:|---|---|---|
| `1layer/triangle_problem` | bundled | 2 | 3 | 3 | — | MIT | Topola contributors | [link](https://codeberg.org/topola/topola/src/commit/2d92f8d9231f4ed96f8e80936d4cc69a828d3d97/tests/unilayer/triangle_problem) |
| `1layer/short_squeeze_through_under_bends` | bundled | 2 | 5 | 5 | — | MIT | Topola contributors | [link](https://codeberg.org/topola/topola/src/commit/2d92f8d9231f4ed96f8e80936d4cc69a828d3d97/tests/unilayer/short_squeeze_through_under_bends) |
| `1layer/smd_non_rectangular_buck_converter` | bundled | 2 | 3 | 5 | — | MIT | Topola contributors | [link](https://codeberg.org/topola/topola/src/commit/2d92f8d9231f4ed96f8e80936d4cc69a828d3d97/tests/unilayer/smd_non_rectangular_buck_converter) |
| `1layer/tht_db25_to_tht_db25` | bundled | 2 | 25 | 25 | — | MIT | Topola contributors | [link](https://codeberg.org/topola/topola/src/commit/2d92f8d9231f4ed96f8e80936d4cc69a828d3d97/tests/unilayer/tht_db25_to_tht_db25) |
| `1layer/vga_dac_breakout` | bundled | 2 | 17 | 29 | — | MIT | Topola contributors | [link](https://codeberg.org/topola/topola/src/commit/2d92f8d9231f4ed96f8e80936d4cc69a828d3d97/tests/unilayer/vga_dac_breakout) |
| `1layer/4x4_1206_led_matrix_breakout` | bundled | 2 | 12 | 36 | — | MIT | Topola contributors | [link](https://codeberg.org/topola/topola/src/commit/2d92f8d9231f4ed96f8e80936d4cc69a828d3d97/tests/unilayer/4x4_1206_led_matrix_breakout) |
| `2layer/prerouted_lm317_breakout` | bundled | 2 | 4 | 15 | 0 | MIT | Topola contributors | [link](https://codeberg.org/topola/topola/src/commit/2d92f8d9231f4ed96f8e80936d4cc69a828d3d97/tests/multilayer/prerouted_lm317_breakout) |
| `2layer/astable_multivibrator` | bundled | 2 | 8 | 16 | — | MIT | Topola contributors | [link](https://codeberg.org/topola/topola/src/commit/2d92f8d9231f4ed96f8e80936d4cc69a828d3d97/tests/multilayer/astable_multivibrator) |
| `2layer/ecc83` | bundled | 2 | 9 | 20 | 0 | CC-BY-SA-4.0 | KiCad contributors | [link](https://gitlab.com/kicad/code/kicad/-/tree/10.0.4/demos/ecc83) |
| `2layer/water-level-monitor` | bundled | 2 | 20 | 52 | 24 | MIT | Srushti D | [link](https://github.com/Srushti-D-Hebbar/arduino-water-level-monitor/tree/7b47f46949e99d8075590de0c5a08a550d646d84) |
| `2layer/3x4_tactswitch_ir_remote` | bundled | 2 | 17 | 74 | — | MIT | Topola contributors | [link](https://codeberg.org/topola/topola/src/commit/2d92f8d9231f4ed96f8e80936d4cc69a828d3d97/tests/multilayer/3x4_tactswitch_ir_remote) |
| `2layer/5x5_1206_led_matrix` | bundled | 2 | 26 | 91 | — | MIT | Topola contributors | [link](https://codeberg.org/topola/topola/src/commit/2d92f8d9231f4ed96f8e80936d4cc69a828d3d97/tests/multilayer/5x5_1206_led_matrix) |
| `2layer/complex_hierarchy` | bundled | 2 | 50 | 112 | 0 | CC-BY-SA-4.0 | KiCad contributors | [link](https://gitlab.com/kicad/code/kicad/-/tree/10.0.4/demos/complex_hierarchy) |
| `2layer/pic-programmer` | bundled | 2 | 34 | 125 | 6 | CC-BY-SA-4.0 | KiCad contributors | [link](https://gitlab.com/kicad/code/kicad/-/tree/10.0.4/demos/pic_programmer) |
| `2layer/ender3-loadcell` | bundled | 2 | 43 | 157 | 55 | MIT | Lakshminarayanan | [link](https://github.com/jujojujo2003/Ender-3-3DPrinter-Load-Cell-Bed-Leveling-Sensor/tree/eae5c6f3e67d0b7f83a500bfb3d1aef38cb69b0b) |
| `2layer/rp2040-minimal` | bundled | 2 | 51 | 163 | 28 | MIT | Raspberry Pi Ltd | [link](https://datasheets.raspberrypi.com/rp2040/Minimal-KiCAD.zip) |
| `2layer/bm7` | extended | 2 | 9 | 25 | 0 | NOASSERTION | unknown (ASP-DAC 2021 benchmarks) | [link](https://github.com/aspdac-submission-pcb-layout/PCBBenchmarks/tree/4fc65cdbcfc8ffed76dddd2caf23add2ed5c02a0/bm7) |
| `2layer/bm6` | extended | 2 | 51 | 86 | 30 | NOASSERTION | unknown (ASP-DAC 2021 benchmarks) | [link](https://github.com/aspdac-submission-pcb-layout/PCBBenchmarks/tree/4fc65cdbcfc8ffed76dddd2caf23add2ed5c02a0/bm6) |
| `2layer/bm4` | extended | 2 | 47 | 107 | 37 | NOASSERTION | unknown (ASP-DAC 2021 benchmarks) | [link](https://github.com/aspdac-submission-pcb-layout/PCBBenchmarks/tree/4fc65cdbcfc8ffed76dddd2caf23add2ed5c02a0/bm4) |
| `2layer/bm8` | extended | 2 | 58 | 116 | 0 | NOASSERTION | unknown (ASP-DAC 2021 benchmarks) | [link](https://github.com/aspdac-submission-pcb-layout/PCBBenchmarks/tree/4fc65cdbcfc8ffed76dddd2caf23add2ed5c02a0/bm8) |
| `2layer/bm3` | extended | 2 | 44 | 143 | 44 | NOASSERTION | unknown (ASP-DAC 2021 benchmarks) | [link](https://github.com/aspdac-submission-pcb-layout/PCBBenchmarks/tree/4fc65cdbcfc8ffed76dddd2caf23add2ed5c02a0/bm3) |
| `2layer/bm1` | extended | 2 | 99 | 195 | 129 | NOASSERTION | Arduino (adapted by T.-C. Lin et al., UCSD, ASP-DAC 2021) | [link](https://github.com/aspdac-submission-pcb-layout/PCBBenchmarks/tree/4fc65cdbcfc8ffed76dddd2caf23add2ed5c02a0/bm1) |
| `2layer/stickhub` | extended | 2 | 45 | 226 | 87 | CC-BY-NC-SA-4.0 + exemption | Stefan Hamminga (rbts.co) / KiCad demos | [link](https://gitlab.com/kicad/code/kicad/-/tree/10.0.4/demos/stickhub) |
| `2layer/discretesim-hwtest` | extended | 2 | 161 | 582 | 354 | MIT | cnlohr | [link](https://github.com/cnlohr/discretesim/tree/f7a169ee07b18b6c857d23582474b8ba20185436) |
| `multilayer_signal/bm10` | extended | 4 | 35 | 160 | 37 | NOASSERTION | unknown (ASP-DAC 2021 benchmarks) | [link](https://github.com/aspdac-submission-pcb-layout/PCBBenchmarks/tree/4fc65cdbcfc8ffed76dddd2caf23add2ed5c02a0/bm10) |
| `multilayer_signal/bm9` | extended | 4 | 63 | 199 | 166 | NOASSERTION | unknown (ASP-DAC 2021 benchmarks) | [link](https://github.com/aspdac-submission-pcb-layout/PCBBenchmarks/tree/4fc65cdbcfc8ffed76dddd2caf23add2ed5c02a0/bm9) |
| `multilayer_planes/dual-ipex-csi-interposer` | bundled | 4 | 41 | 85 | 107 | Apache-2.0 | Antmicro | [link](https://github.com/antmicro/dual-ipex-csi-interposer/tree/6b6bd0af5aafe13c02377d534a23a6373922f350) |
| `multilayer_planes/trellis-core` | bundled | 4 | 43 | 208 | 80 | CERN-OHL-P-2.0 | Protolux Electronics SARL-S | [link](https://github.com/protolux-electronics/trellis_core/tree/db4fe71623c14bcea47d7457d0db4c99d3899124) |
| `multilayer_planes/ftdi-jtag-programmer` | bundled | 4 | 63 | 264 | 123 | CERN-OHL-P-2.0 | Anthony Bernaert | [link](https://github.com/anthony-bernaert/ftdi-jtag-programmer/tree/c33005ef528526c137ba8fd1e9cf4e8ceab63a1f) |
| `multilayer_planes/cvbs-mipi-bridge` | extended | 4 | 63 | 211 | 295 | Apache-2.0 | Antmicro | [link](https://github.com/antmicro/cvbs-mipi-bridge/tree/7cbcec2bceaf6e1efd25cce1d73ff4989dfcfe02) |
| `multilayer_planes/argos-demo` | extended | 4 | 74 | 234 | 252 | CERN-OHL-S-2.0 | CNES | [link](https://github.com/CNES/argos-demo-board/tree/1eccb3f20cb9004c046dba82b72bf85c500efcaa) |
| `multilayer_planes/rp2350-pico2-bb48` | extended | 4 | 85 | 269 | 126 | MIT | Olimex Ltd | [link](https://github.com/OLIMEX/RP2350-PICO2-BB48/tree/74b030363ca03eea5bfa6dac59cbcd9e4277e910) |
| `multilayer_planes/xerxes` | extended | 6 | 100 | 314 | 328 | Apache-2.0 | Rapid Analysis | [link](https://github.com/rapidanalysis/xerxes/tree/43abf5730d092358bc6d10e9faa7233818b5412e) |
| `multilayer_planes/cm4-lvds-adapter` | extended | 6 | 106 | 377 | 254 | Apache-2.0 | Antmicro | [link](https://github.com/antmicro/cm4-baseboard-lvds-adapter/tree/4af945ed558e58e4b8aea6fe909fc33d78b63f6f) |
| `multilayer_planes/coldfire` | extended | 4 | 209 | 538 | 253 | CC-BY-SA-4.0 | KiCad contributors | [link](https://gitlab.com/kicad/code/kicad/-/tree/10.0.4/demos/kit-dev-coldfire-xilinx_5213) |
| `multilayer_planes/emberone` | extended | 6 | 225 | 1125 | 1010 | CERN-OHL-S-2.0 | 256 Foundation | [link](https://github.com/256foundation/emberone00-pcb/tree/b21b32ca49710b99cb75f86406b0df5190c9beb4) |
| `multilayer_planes/video` | extended | 4 | 371 | 1458 | 808 | CC-BY-SA-4.0 | KiCad contributors | [link](https://gitlab.com/kicad/code/kicad/-/tree/10.0.4/demos/video) |
| `cypress/s4` | bundled | 2 | 39 | 47 | — | Apache-2.0 | NVIDIA (NVlabs/Cypress) | [link](https://github.com/NVlabs/Cypress/tree/743b07c4e33dc52a00584d55d2e67f38f70957f5/artifacts/kicad) |
| `cypress/s5` | bundled | 2 | 29 | 56 | — | Apache-2.0 | NVIDIA (NVlabs/Cypress) | [link](https://github.com/NVlabs/Cypress/tree/743b07c4e33dc52a00584d55d2e67f38f70957f5/artifacts/kicad) |
| `cypress/s7` | bundled | 2 | 44 | 58 | — | Apache-2.0 | NVIDIA (NVlabs/Cypress) | [link](https://github.com/NVlabs/Cypress/tree/743b07c4e33dc52a00584d55d2e67f38f70957f5/artifacts/kicad) |
| `cypress/s6` | bundled | 2 | 22 | 59 | — | Apache-2.0 | NVIDIA (NVlabs/Cypress) | [link](https://github.com/NVlabs/Cypress/tree/743b07c4e33dc52a00584d55d2e67f38f70957f5/artifacts/kicad) |
| `cypress/s1` | bundled | 2 | 35 | 72 | — | Apache-2.0 | NVIDIA (NVlabs/Cypress) | [link](https://github.com/NVlabs/Cypress/tree/743b07c4e33dc52a00584d55d2e67f38f70957f5/artifacts/kicad) |
| `cypress/s3` | bundled | 2 | 26 | 105 | — | Apache-2.0 | NVIDIA (NVlabs/Cypress) | [link](https://github.com/NVlabs/Cypress/tree/743b07c4e33dc52a00584d55d2e67f38f70957f5/artifacts/kicad) |
| `cypress/s8` | bundled | 2 | 84 | 135 | — | Apache-2.0 | NVIDIA (NVlabs/Cypress) | [link](https://github.com/NVlabs/Cypress/tree/743b07c4e33dc52a00584d55d2e67f38f70957f5/artifacts/kicad) |
| `cypress/s10` | bundled | 2 | 93 | 174 | — | Apache-2.0 | NVIDIA (NVlabs/Cypress) | [link](https://github.com/NVlabs/Cypress/tree/743b07c4e33dc52a00584d55d2e67f38f70957f5/artifacts/kicad) |
| `cypress/s2` | bundled | 2 | 88 | 428 | — | Apache-2.0 | NVIDIA (NVlabs/Cypress) | [link](https://github.com/NVlabs/Cypress/tree/743b07c4e33dc52a00584d55d2e67f38f70957f5/artifacts/kicad) |
| `cypress/s9` | bundled | 2 | 253 | 699 | — | Apache-2.0 | NVIDIA (NVlabs/Cypress) | [link](https://github.com/NVlabs/Cypress/tree/743b07c4e33dc52a00584d55d2e67f38f70957f5/artifacts/kicad) |
| `2layer/hubble-lens` | extended | 2 | 40 | 152 | 67 | NOASSERTION | Winterbloom / Alethea Katherine Flowers | [link](https://github.com/wntrblm/Castor_and_Pollux/tree/652b28c950ed04ca41f0d8aa98d9b1be2f310f76/hardware/hubble-lens) |
| `multilayer_planes/castor-mainboard` | extended | 4 | 126 | 443 | 358 | CERN-OHL-P-2.0 | Winterbloom / Alethea Katherine Flowers | [link](https://github.com/wntrblm/Castor_and_Pollux/tree/652b28c950ed04ca41f0d8aa98d9b1be2f310f76/hardware/mainboard) |
| `2layer/corne-cherry` | extended | 2 | 152 | 490 | 452 | MIT OR CC-BY-4.0 | foostan | [link](https://github.com/foostan/crkbd/tree/63366fb7f51cf2a796462fdd90527e99dd126055/pcbs/corne-cherry/hotswap) |
| `2layer/lily58-pro-v2` | extended | 2 | 212 | 608 | 497 | MIT | Naoki Katahira | [link](https://github.com/kata0510/Lily58/tree/58c649797c185b7b32b9928d4546665153cfacfd/Pro_V2) |
| `2layer/esp32-poe-e` | extended | 2 | 95 | 333 | 234 | Apache-2.0 | Olimex Ltd | [link](https://github.com/OLIMEX/ESP32-POE/tree/deb38a377d50eadb04ddc7118a17a5ae58b1ee53/HARDWARE/ESP32-PoE-hardware-revision-E) |
| `multilayer_planes/esp32-poe-l` | extended | 4 | 103 | 355 | 221 | Apache-2.0 | Olimex Ltd | [link](https://github.com/OLIMEX/ESP32-POE/tree/deb38a377d50eadb04ddc7118a17a5ae58b1ee53/HARDWARE/ESP32-PoE-hardware-revision-L) |
| `2layer/sweep-bling-lp` | extended | 2 | 46 | 90 | 18 | SHL-2.1 | David Barr | [link](https://github.com/davidphilipbarr/Sweep/tree/8ba72a256d627567660ecc0b6f51bb18fa8badb5/Sweep%20Bling%20LP/pcb) |
| `2layer/lumenpnp-ftp` | extended | 2 | 42 | 120 | 0 | NOASSERTION | Opulo | [link](https://github.com/opulo-inc/lumenpnp/tree/64cf68d5b7980f095ef11913065e7f45a1e3e447/src/PCB/ftp) |
| `multilayer_planes/lumenpnp-mobo` | extended | 4 | 206 | 875 | 1010 | NOASSERTION | Opulo | [link](https://github.com/opulo-inc/lumenpnp/tree/64cf68d5b7980f095ef11913065e7f45a1e3e447/src/PCB/mobo) |
| `multilayer_planes/operacake` | extended | 4 | 63 | 598 | 182 | GPL-2.0 | Great Scott Gadgets | [link](https://github.com/greatscottgadgets/hackrf/tree/3a63b29953a3b763f428821e02110def9fb1cade/hardware/operacake) |
| `2layer/interf_u` | extended | 2 | 110 | 200 | 84 | CC-BY-SA-4.0 | KiCad contributors | [link](https://gitlab.com/kicad/code/kicad/-/tree/10.0.4/demos/interf_u) |
| `2layer/multichannel-mixer` | extended | 2 | 79 | 200 | 29 | CC-BY-SA-4.0 | KiCad contributors | [link](https://gitlab.com/kicad/code/kicad/-/tree/10.0.4/demos/multichannel) |
| `2layer/sonde-xilinx` | extended | 2 | 26 | 66 | 3 | CC-BY-SA-4.0 | KiCad contributors | [link](https://gitlab.com/kicad/code/kicad/-/tree/10.0.4/demos/sonde%20xilinx) |
| `multilayer_planes/cm5-minima` | extended | 6 | 95 | 391 | 444 | CERN-OHL-S-2.0 | KiCad contributors | [link](https://gitlab.com/kicad/code/kicad/-/tree/10.0.4/demos/cm5_minima) |
| `multilayer_planes/openair-max` | extended | 4 | 120 | 492 | 410 | CC-BY-SA-4.0 | KiCad contributors | [link](https://gitlab.com/kicad/code/kicad/-/tree/10.0.4/demos/openair-max) |
| `multilayer_planes/tinytapeout-demo` | extended | 4 | 108 | 636 | 405 | Apache-2.0 | KiCad contributors | [link](https://gitlab.com/kicad/code/kicad/-/tree/10.0.4/demos/tiny_tapeout) |

`NOASSERTION`: the ASP-DAC 2021 benchmark repository (`bm*`) stripped licences and authors for
blind review, so these boards are fetched for local use only; `hubble-lens` and the LumenPnP boards
sit in directories their repository's licence notice does not name. `stickhub` is non-commercial.
The boards from WeaveEngine's sweep list (castor, crkbd, lily58, ESP32-PoE, Sweep, LumenPnP, Opera Cake and
more KiCad demos) are fetched like the rest, never bundled.
