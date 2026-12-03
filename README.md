# LP-Timer-IC v1 — Tiny Tapeout Sky130A Shuttle Repository

Ready-to-push Tiny Tapeout repository for **LP-Timer-IC v1** (`tt_um_lp_timer_ic`).

## How to Run the Sky130A Cloud GDSII Build (No PC Required)
1. Create a new GitHub repository and upload the contents of this archive.
2. Open the **Actions** tab on GitHub and run the **gds** workflow (`.github/workflows/gds.yaml`).
3. Tiny Tapeout's official Sky130A OpenLane/LibreLane flow will automatically synthesize using hard `sky130_fd_sc_hd__dlclkp_1` clock gating, run CTS + hold-buffer closure, perform Sky130A Magic DRC & Netgen transistor-level LVS, and publish the shuttle-ready Sky130A GDSII artifact.
