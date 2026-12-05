# GP32 MiSTer FPGA Core — Workspace Agent Rules

These rules apply automatically to every conversation in `GP32_MiSTer`.

## 1. Source of Truth & Mandatory Workflow
- Read `ARCHITECTURE.md` and `PROGRESS.md` before writing or modifying any RTL or testbench.
- Follow all port interfaces, register maps, and timing contracts in `ARCHITECTURE.md` strictly.
- **Immutable `sys/`:** Never read, modify, or patch files under `sys/`.
- **Directory Layout:** All synthesizable RTL goes in `rtl/`; all self-checking testbenches go in `sim/`.
- **Cyclone V Synthesis Guardrails:**
  - Single master clock domain (`clk_sys = 66.67 MHz`) with synchronous `ce_*` strobes. No gated clocks, no ripple clocks, no runtime PLL reconfiguration.
  - Strictly separate `always_ff` and `always_comb`; assign default values at the top of every `always_comb` block to guarantee zero inferred latches.
- **Verification Gate:** Never mark a milestone complete in `PROGRESS.md` until its self-checking testbench in `sim/` exits `0` with `PASS` and zero latch warnings.
- **Living Hardware Gap Log:** After finishing any milestone or discovering any discrepancy against real Game Park GP32 / Samsung S3C2400X01 hardware, update **Section 3 (Living Hardware Accuracy & Gap Tracker)** in `PROGRESS.md` (and `ARCHITECTURE.md` §9 if architectural assumptions changed).

## 2. Automatic Model Routing & Escalation Policy
When acting as the top-level coordinator (especially on a frontier/high-effort model such as Gemini 4 Neon or Pro), **do not burn top-tier tokens on routine RTL coding or iterative simulation loops.** Automatically delegate work via `invoke_subagent` with explicit `Model` selection:

| Task Type / Milestone | Subagent `Model` | When to Use |
|---|---|---|
| **Trivial chores** (file scans, log grep, boilerplate, `PROGRESS.md` updates) | `"flash_lite"` | Mechanical lookups or short edits. |
| **Standard RTL + Testbenches** (**Milestones 1, 3, 4, 6**: `gp32_clkgen`, `s3c2400_bus`, `s3c2400_lcd`, `s3c2400_gpio`, `s3c2400_dma`, `s3c2400_iis`, `gp32_top`, `emu.sv`, and their `sim/tb_*.sv`) | `"flash"` | Delegate each sub-task or module+testbench pair to a `self` subagent (`Model: "flash"`) with a focused prompt referencing the exact section of `ARCHITECTURE.md`. |
| **High-Complexity Hardware & Surgical Patches** (**Milestone 2**: `gba_cpu.vhd` VHDL 32-bit/FIQ/CP15 patches + GHDL co-sim; **Milestone 5**: SmartMedia NAND FSM + streaming SSFDC Hamming ECC/OOB; **Quartus timing closure**) | `"inherit"` or `"pro"` | Handle directly in the coordinator or delegate to a `self` subagent with `Model: "pro"` / `"inherit"`. |

### Automatic Escalation Rules
1. **2-Strike Escalation:** If a `"flash"` subagent fails to compile or pass its self-checking testbench after **2 fix iterations**, do **not** keep looping on `"flash"`. Stop the retry loop and escalate the exact failing waveform/assertion to `"pro"` / `"inherit"` (the coordinator) to diagnose and fix the root cause.
2. **Concise Handoff:** Instruct subagents to return only: (a) files created/modified, (b) exact simulator command & `PASS`/`FAIL` result, and (c) any newly discovered hardware gaps for `PROGRESS.md` Section 3.
3. **Review Gate:** After a `"flash"` subagent reports `PASS`, the coordinator briefly checks port compliance against `ARCHITECTURE.md` and updates `PROGRESS.md` before launching the next milestone.
