LR20xx module (shared working branch)
=====================================

Branch `lr20xx-sim` of ipmgroup/ns-3-dev-git is the one ns-3 source for every project that
simulates an LR20xx link. It is the upstream merge requests (ns-3 !3161
`SmoothEarthPropagationLossModel`, !3163 `lr20xx`: LoRa, FLRC and FSK) plus project examples in one
extra commit. The model is documented in `doc/lr20xx.rst`; only the examples are project-specific
and are not part of the merge requests. Model changes go into the MR commit first, then this branch
is rebuilt on top of it.

Examples:

* `lr20xx-range-example` (upstream): PER over distance, ground to air.
* `horizon-link`: HORIZON-Video-Link slot schedule (255-byte packets, command slot every 64,
  RS(253,237) repair of 8 bytes, block FEC K+M with interleaving D), one CSV row per distance;
  `--trace FILE` writes every slot for `sim/ns3/video_sim.py`. LoRa modes given as `lora:SF:BW` get
  the HORIZON firmware settings (implicit header, 12-symbol preamble); give
  `lora:SF:BW:CR:PRE:explicit` to override.
* `mlrs-link`: mLRS RC/telemetry link (uplink and downlink frame per period, frequency hopping,
  receiver connect and failsafe) for every mLRS mode on the LR20xx.

Path loss `--prop`: `fspl`, `tworay-rician` (flat earth), `smoothearth`, `smoothearth-rician`
(`SmoothEarthPropagationLossModel`, k = 4/3, ITU-R P.526-16).

Tests: `./test.py -s lr20xx` and `./test.py -s smooth-earth-propagation-loss-model`.
