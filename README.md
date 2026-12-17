# ApexRT (`qcrit4`) — Mixed-Criticality Runtime Degradation Framework for QNX 8.0

**ApexRT** is an in-process mixed-criticality runtime degradation framework for **QNX Neutrino RTOS 8.0** (`x86_64` 4-vCPU Bound Multiprocessing). Applications register periodic real-time tasks through the public [qcrit.h](qcrit4/src/qcrit.h) API; ApexRT manages thread creation, core affinity, execution measurement, formal Response-Time Analysis (RTA), CUSUM/EWMA change detection, root-cause attribution, and graceful degradation across four modes (`FULL`, `REDUCED`, `MINIMAL`, and `SUSPENDED`) to keep safety-critical tasks at **zero deadline misses**.

---

## Table of Contents
1. [Why ApexRT?](#1-why-apexrt)
2. [System Architecture & 4-Core BMP Partitioning](#2-system-architecture--4-core-bmp-partitioning)
3. [How ApexRT Works End-to-End](#3-how-apexrt-works-end-to-end)
4. [Mathematical Formulation](#4-mathematical-formulation)
5. [Task Sets & Dependency Rules (`f1` and `adas`)](#5-task-sets--dependency-rules-f1-and-adas)
6. [Repository Layout](#6-repository-layout)
7. [Build, Deploy & Run (QNX SDP 8.0)](#7-build-deploy--run-qnx-sdp-80)
8. [Verification & Scope](#8-verification--scope)

---

## 1. Why ApexRT?

In modern automotive and motorsport ECUs (Formula 1 power-unit/chassis control or Road Car ADAS), hard safety loops share multi-core hardware with perception, strategy, logging, and telemetry workloads. Static RTOS priorities (`SCHED_FIFO`) alone are insufficient under contention:

- **Cross-core memory interference:** Background memory-heavy threads running on Core 2 still contend on shared memory bandwidth and slow down safety threads running on Core 0.
- **Dynamic workload surges:** Gradual ramps or sudden spikes in execution time can push lower-priority or coupled safety tasks past their deadlines unless non-critical work is shed predictably.
- **Governor failure safety:** If a high-level adaptive controller stalls or freezes, an independent lower-layer safety guard must still contain runaway threads and protect safety deadlines.

ApexRT solves all three by combining **Kernel & Watchdog Enforcement (L1)**, **Formal Per-Core RTA & Mode Solving (L2)**, and **Predictive Change Detection & Canary Attribution (L3)** over wait-free single-writer communication primitives.

---

## 2. System Architecture & 4-Core BMP Partitioning

ApexRT runs as a single multi-threaded QNX process with **15 real-time/management threads** (+ `main`) pinned across 4 vCPUs using `ThreadCtl(_NTO_TCTL_RUNMASK_GET_AND_SET_INHERIT, ...)` (with automatic `core % ncpu` fallback if fewer cores are present):

```text
+-----------------------------------------------------------------------------------+
|                        REAL-TIME EXECUTION PLANE (CORES 0–2)                      |
|      Wait-Free Only: NO malloc(), NO printf(), NO fopen(), NO pthread_mutex()     |
|                                                                                   |
|  CORE 0 (Safety + Shared)       CORE 1 (High)          CORE 2 (Low & Background)  |
|  - T0: SAFETY  (FIFO P63)       - T3: HIGH (SPOR P44)  - T5: LOW (SPOR P25)       |
|  - T1: SAFETY  (FIFO P62)       - T4: HIGH (SPOR P43)  - T6: LOW (SPOR P24, MEM)  |
|  - T2: HIGH    (SPOR P45)         [WORK_MEMORY 4 MiB]  - T7: LOW (SPOR P23, MEM)  |
|  - Canary (ID 10, FIFO P5,                             - T8: BG  (SPOR P12, MEM)  |
|    100 ms, 16 MiB DRAM sweep)                          - T9: BG  (SPOR P11, MEM)  |
+-------------------+-----------------------+-----------------------+---------------+
                    |                       |                       |
   11 Lock-Free SPSC JobRec Rings (256 slots) + Single-Writer Atomics (Up & Down)
                    |                       |                       |
+-------------------v-----------------------v-----------------------v---------------+
|                        MANAGEMENT PLANE (CORE 3 = ncpu - 1)                       |
|                                                                                   |
|  +---------------------------+   +---------------------------------------------+  |
|  | L1: Enforcer (FIFO P60)   |   | L2 / L3: Governor (FIFO P50, 50 ms)         |  |
|  | - Period: 20 ms           |   | - Drains 11 SPSC rings                      |  |
|  | - Gov stall check (>150ms)|   | - 4s calibration + CUSUM/EWMA detectors     |  |
|  | - Hang / 3x overrun hold  |   | - Canary kappa_est + 16-job demand window   |  |
|  | - >=2 safety misses in 1s |   | - Per-core RTA + deterministic mode solver  |  |
|  |   -> 5s Safe Latch        |   | - 1s dwell/quiet hysteresis recovery        |  |
|  +---------------------------+   +----------------------+----------------------+  |
|                                                         |                         |
|  +---------------------------+   +----------------------v----------------------+  |
|  | UI / Scenarios (FIFO P15) |   | Buffered Logger (FIFO P10, 500 ms)          |  |
|  | - 100 ms ANSI TUI refresh |   | - 4096-slot mutex ring                      |  |
|  | - Rain / Stress timelines |   | - Writes jobs, decisions, events, summary   |  |
|  +---------------------------+   +---------------------------------------------+  |
+-----------------------------------------------------------------------------------+
```

---

## 3. How ApexRT Works End-to-End

1. **Startup Calibration (`0–4 s`):**
   - `hw_calibrate()` calibrates compute loop speed and `4 MiB` memory-sweep speed, and runs a 20-sample startup baseline on the Core-0 `16 MiB` Canary buffer.
   - During `CALIB_MS = 4000 ms`, tasks run at `MODE_FULL` while the governor learns each task's nominal mean $\mu_i$ and clamped standard deviation $\sigma_i$.
2. **Wait-Free Job Execution (Cores `0–2`):**
   - At each job release boundary, task $i$ reads its effective mode $m_{i,\text{eff}} = \max(m_{i,\text{cmd}}, m_{i,\text{ovr}})$ atomically so in-flight jobs never change budget mid-execution.
   - Execution CPU time is measured via `CLOCK_THREAD_CPUTIME_ID` (`hw_cpu_time_ns()`), response time is recorded via `CLOCK_MONOTONIC`, and a `JobRec` record is pushed into the task's lock-free SPSC ring (`ring_push`).
3. **Root-Cause Attribution (`L3`, `50 ms` Governor Loop):**
   - The governor drains all 11 SPSC rings (`10` tasks + `1` Canary) and updates CUSUM (or EWMA in the `--arm ewma` comparison arm).
   - **If the Canary probe flags cross-core contention:** the governor raises $\hat{\kappa}$ (`CAUSE_INTERFERENCE` / `CAUSE_BOTH`) and resets per-task workload inflation (`elev = 1.0`), directing the solver to shed `WORK_MEMORY` tasks on other cores rather than blaming victim tasks on Core 0.
   - **If a task's CUSUM alarms without Canary interference:** the governor uses the second-max over a 16-job window to set `elev[i]` (`CAUSE_WORKLOAD`), ignoring single-sample VM outliers.
4. **Formal Verification & Ordered Degradation (`L2` Solver):**
   - `solve_config()` searches for the lowest-QoS-loss mode vector passing `rta_check()` across all cores: `ALL FULL` $\to$ shed `BG` $\to$ `LOW` $\to$ `HIGH` (respecting `max_mode` and propagating task dependencies via `cfg_normalize()`), then greedily restores higher-tier tasks (`relax_one()`) that stay feasible.
   - If even shedding all `HIGH`/`LOW`/`BG` tasks cannot satisfy safety deadlines, it enters `SOLVE_SAFE` (suspends `T2–T9`, keeps `T0–T1` `FULL`).
   - Whenever `T4` (`tire_monitor` / `lidar_fusion`) is degraded below `FULL`, `T0` (`traction_ctrl` / `aeb_ctrl`) activates deterministic fallback (`fallback = 1`).
5. **Anti-Flapping Hysteresis Recovery:**
   - Degradation is applied immediately (with `BLANK_JOBS = 3` blanked samples after a switch so the mode transition itself never false-alarms CUSUM).
   - Recovery requires **zero active alarms**, **`1.0 s` alarm-quiet**, and **`1.0 s` dwell** since the last switch, then restores **one task** (highest tier first) by **one mode step**.
6. **Independent Safety Containment (`L1` Enforcer + `SCHED_SPORADIC`):**
   - Non-safety tasks (`tier < TIER_SAFETY`) run under QNX `SCHED_SPORADIC` (`3 * base_ns` budget, low priority `3`, max replenishments `4`); safety tasks (`T0–T1`) remain pure `SCHED_FIFO`.
   - Every `20 ms`, the priority-60 Enforcer checks:
     - **Governor stall (`> 150 ms`):** sets `g_gov_stalled = 1` and Red LED; existing safety overrides stay active.
     - **Task hang (`> 3 * T_i + 50 ms`) or `>= 3` consecutive overruns (`> 3 * design_ns`):** forces `MODE_SUSPENDED` for `5 s` and increments `g_abort_epoch[i]` to abort spinning kernels cleanly.
     - **`>= 2` safety misses within `1 s`:** latches **`SAFE LATCH`** (`5 s`), overriding all non-safety tasks (`T2–T9`) to `MODE_SUSPENDED`.

---

## 4. Mathematical Formulation

### A. Cross-Core Interference & Workload Model
For any core $c$, the cross-core memory pressure $M_{\text{other}}(c)$ sums the memory intensity of all non-suspended tasks executing on other cores:

$$M_{\text{other}}(c) = \sum_{\substack{j \in \text{Tasks} \\ \text{core}(j) \neq c,\; m_j \neq \text{SUSPENDED}}} \text{mem\_intensity}[j][m_j]$$

In the emulated platform (`tasks.c`), real memory coupling is $\kappa_{\text{real}} = (20 + \kappa_{\text{event}}) / 1000$, giving the core slowdown factor and per-job synthetic work ($s_i(m_i) \in \{1.0, 0.5, 0.25, 0.0\}$ for `FULL`, `REDUCED`, `MINIMAL`, `SUSPENDED`):

$$\text{infl}_c = 1 + \kappa_{\text{real}} \cdot M_{\text{other}}(c)$$

$$W_i = \left(B_{i,\text{base}} + \text{inject}_i\right) \cdot s_i(m_i) \cdot \text{infl}_{\text{core}(i)}$$

In the governor's analytical model (`rta.c` and `governor.c`), the design budget and predicted interference factor are:

$$C_{i,\text{design}} = B_{i,\text{base}} \cdot s_i(m_i), \qquad f_c = 1 + \kappa \cdot M_{\text{other}}(c), \qquad \kappa \in [0.020,\; 0.200]$$

### B. Normalized Ratio & Calibration
Each completed non-suspended job produces a dimensionless normalized execution ratio:

$$r_i = \frac{\text{exec}_i}{C_{i,\text{design}} \cdot f_{\text{core}(i)}}$$

After `CALIB_MS = 4000 ms`, sample mean $\mu_i$ and clamped standard deviation $\sigma_i$ are locked:

$$\sigma_i = \text{clip}\!\left(\sqrt{\frac{1}{N}\sum_{k=1}^{N} r_{i,k}^2 - \mu_i^2},\;\; 0.05,\;\; 0.30\right)$$

### C. Change Detectors: CUSUM (`governor`) vs. EWMA (`ewma`)
- **Clamped One-Sided Upper CUSUM** ($K = 0.5$, $Z_{\text{clamp}} = 4.0$, default $h = 5.0$):

$$z_t = \text{clip}\!\left(\frac{r_t - \mu_i}{\sigma_i},\;\; -4.0,\;\; +4.0\right)$$

$$G_t = \text{clip}\!\left(G_{t-1} + z_t - K,\;\; 0,\;\; 2h\right), \qquad \text{alarm}_i = \mathbb{I}(G_t > h)$$

- **Shewhart EWMA Baseline** ($\lambda = 0.25$, $L = 3.0$):

$$Z_t = \lambda r_t + (1 - \lambda) Z_{t-1}, \qquad Z_0 = \mu_i$$

$$\text{UCL}_i = \mu_i + L \cdot \sigma_i \sqrt{\frac{\lambda}{2 - \lambda}}, \qquad \text{alarm}_i = \mathbb{I}(Z_t > \text{UCL}_i)$$

### D. Canary Interference Estimation & Demand Elevation
On Core 0, let $\rho_{\text{canary}} = \text{median}_5(\text{canary\_exec}) / \text{canary\_baseline}$ and $\rho_{\text{exp}} = 1 + 0.020 \cdot M_{\text{other}}(0)$. If Canary calibration noise $\sigma_{\text{can}} \le 0.10$ and $M_{\text{other}}(0) \ge 3$:

$$\text{interf\_active} \iff \rho_{\text{canary}} > \rho_{\text{exp}} + 0.100$$

$$\hat{\kappa} = \text{clip}\!\left(\frac{\rho_{\text{canary}} - 1}{M_{\text{other}}(0)},\;\; 0.020,\;\; 0.200\right)$$

When $\text{interf\_active} = 0$, let $r_i^{(2)}$ denote the second-largest ratio over the last `WIN_JOBS = 16` samples:

$$\text{elev}_i = \begin{cases} \min\!\left(4.0,\; 1.15 \cdot r_i^{(2)}\right), & \text{if } \text{alarm}_i \land r_i^{(2)} > 1.10 \\ 1.0, & \text{if } r_i^{(2)} \le 1.05 \end{cases}$$

### E. Fixed-Priority Response-Time Analysis (RTA) & QoS Loss
For each task $i$ on core $c$ (`B = 0.2 ms`, `J = 1.0 ms`, `RTA_MAX_ITER = 64`), the worst-case inflated execution time and fixed-point response time recurrence are:

$$C_i' = C_{i,\text{design}} \cdot \text{elev}_i \cdot \left(1 + \kappa \cdot M_{\text{other}}(c)\right)$$

$$R_i^{(n+1)} = B + C_i' + \sum_{j \in hp(i)} \left\lceil \frac{R_i^{(n)} + J}{T_j} \right\rceil C_j', \qquad R_i^{(0)} = B + C_i'$$

A configuration is certified feasible if every non-suspended task meets its deadline $D_i \le T_i$ with its tier slack margin ($\alpha_i = 0.15$ for `SAFETY`, $0.05$ for `HIGH`/`LOW`/`BG`):

$$D_i - (R_i + J) \ge \alpha_i D_i$$

Total QoS loss percentage displayed in the dashboard and `decisions.csv` is:

$$\text{Loss\%} = \left\lfloor \frac{100 \sum_{i \notin \text{SAFETY}} L_i(m_i)}{\sum_{i \notin \text{SAFETY}} L_{i,\max}} \right\rfloor$$

---

## 5. Task Sets & Dependency Rules (`f1` and `adas`)

Both scenarios share identical timing and dependency topologies (with `SCN_TIME_SCALE = 8` in `scenarios.c` to absorb VirtualBox timer wakeup jitter; base unscaled values shown below):

| ID | F1 Task | ADAS Task | Tier | Prio | Core | Base $T / D / C$ (ms) | Work Type | Max Mode | Dependency |
| :-: | :--- | :--- | :--- | :-: | :-: | :--- | :--- | :--- | :--- |
| `0` | `traction_ctrl` | `aeb_ctrl` | `SAFETY` | `63` | `0` | `20 / 12 / 2.5` | `COMPUTE` | `FULL` | `dep = 4` (triggers `fallback=1`) |
| `1` | `brake_wire` | `steer_torque` | `SAFETY` | `62` | `0` | `20 / 12 / 2.5` | `COMPUTE` | `FULL` | `—` |
| `2` | `susp_active` | `lane_keep` | `HIGH` | `45` | `0` | `40 / 15 / 4.0` | `COMPUTE` | `MINIMAL` | `—` |
| `3` | `drs_ctrl` | `acc_planner` | `HIGH` | `44` | `1` | `50 / 30 / 8.0` | `COMPUTE` | `MINIMAL` | `—` |
| `4` | `tire_monitor` | `lidar_fusion` | `HIGH` | `43` | `1` | `60 / 45 / 12.0` | `MEMORY` | `MINIMAL` | `—` |
| `5` | `driver_display` | `hud_overlay` | `LOW` | `25` | `2` | `80 / 80 / 10.0` | `COMPUTE` | `SUSPENDED` | `dep = 2` (`mode[5] >= mode[2]`) |
| `6` | `race_strategy` | `nav_routing` | `LOW` | `24` | `2` | `100 / 100 / 12.0` | `MEMORY` | `SUSPENDED` | `—` |
| `7` | `radio_comm` | `v2x_comm` | `LOW` | `23` | `2` | `120 / 120 / 10.0` | `MEMORY` | `SUSPENDED` | `—` |
| `8` | `data_logger` | `dashcam_rec` | `BG` | `12` | `2` | `200 / 200 / 20.0` | `MEMORY` | `SUSPENDED` | `—` |
| `9` | `telemetry_up` | `cloud_sync` | `BG` | `11` | `2` | `200 / 200 / 20.0` | `MEMORY` | `SUSPENDED` | `—` |

---

## 6. Repository Layout

```text
qcrit4/
  Makefile          # QNX SDP 8.0 x86_64 build rules (-std=gnu11 -Wall -Wextra -Wshadow -lm)
  deploy.bat        # Windows SSH/SCP deployment helper
  README.md         # Module technical notes, CLI reference & deviations
  src/
    qcrit.h         # Public framework API (demo files include only this)
    types.h         # Shared constants, structs, single-writer atomics
    ring.h          # Wait-free lockless SPSC JobRec ring buffer
    hardware.c/.h   # QNX time, RUNMASK affinity, SCHED_SPORADIC/FIFO, burn kernels
    rta.c/.h        # L2 fixed-priority RTA & deterministic mode solver
    governor.c/.h   # L3 predictive governor (CUSUM/EWMA + Core-0 canary)
    enforcer.c/.h   # L1 independent watchdog (20 ms, stall/overrun/latch)
    tasks.c/.h      # Periodic task threads, canary probe, registry
    logger.c/.h     # Buffered CSV telemetry writer (jobs/decisions/events/summary)
    scenarios.c/.h  # F1 ECU & Road Car ADAS task tables + fault timelines
    dashboard.c/.h  # 80x24 color ANSI terminal dashboard & hotkeys
    main.c          # CLI entrypoint & lifecycle management
```

---

## 7. Build, Deploy & Run (QNX SDP 8.0)

### Cross-Compile (Windows Host with QNX SDP 8.0)
```bat
call C:\Users\<user>\qnx800\qnxsdp-env.bat
cd qcrit4
make clean && make
```
Output binary: `qcrit4/build/x86_64-debug/qcrit4`

### Deploy to QNX 8.0 VirtualBox VM
```bat
pscp qcrit4\build\x86_64-debug\qcrit4 root@<VM_IP>:/tmp/qcrit4
```
*(Or configure `TARGET_IP` in `qcrit4/deploy.bat` and run `deploy.bat`.)*

### Run on QNX 8.0 Target (PuTTY / SSH as `root`)
```sh
cd /tmp
chmod +x qcrit4

# 1. Built-in self-tests (RTA, solver, CUSUM, burn accuracy, cputime, ring, noise floor)
./qcrit4 --selftest

# 2. Live interactive dashboard (F1 ECU or Road ADAS)
./qcrit4 --scenario f1 --arm governor
./qcrit4 --scenario adas --arm governor

# 3. Stress timeline or headless comparison arms
./qcrit4 --scenario f1 --arm governor --timeline stress
./qcrit4 --scenario f1 --arm native --no-dashboard --duration 30
./qcrit4 --scenario f1 --arm ewma   --no-dashboard --duration 30
```

### Interactive Dashboard Keys
- `1`–`7`: Inject step surge (`1`), ramp (`2`), memory contention (`3`), task runaway (`4`), governor stall (`5`), safety overload (`6`), or `T4` sensor drop (`7`)
- `a`: Toggle `AUTO` timeline / `MANUAL` control
- `r`: Replay automated timeline from `t = 0`
- `c`: Clear all injected faults
- `p`: Pause / resume timeline
- `q`: Quit cleanly and flush CSV logs to `/tmp/qcrit3/` (`jobs.csv`, `decisions.csv`, `events.csv`, `summary.csv`)

---

## 8. Verification & Scope

- **Verified On QNX 8.0 VM (`./qcrit4 --selftest`):** `0 failure(s)` across RTA known-answer vectors (`K1–K3`), solver policy (`S1–S5`), CUSUM step/clear dynamics (`D1–D3`), `hw_burn` `20 ms` accuracy (`20.37 ms`), `CLOCK_THREAD_CPUTIME_ID` check (`19.51 ms` vs `20.12 ms`), and lock-free SPSC ring test (`256` accepted, `44` dropped).
- **VM Noise Scaling Note:** Because the VirtualBox host exhibited `10.17 ms` mean / `44.91 ms` p99 sleep wakeup jitter, `SCN_TIME_SCALE` in `scenarios.c` is set to `8` so `T0`/`T1` keep adequate slack above VM timer jitter while preserving all RTA/fallback/safe-state mechanics.
- **Honest Scope & Non-Claims:** Target environment is a **4-vCPU `x86_64` QNX Neutrino 8.0 VirtualBox guest** where cross-core memory contention is emulated in `tasks.c`. ApexRT proves end-to-end CUSUM vs. EWMA detection, formal RTA mode selection, dependency fallback, hysteresis recovery, and L1 watchdog survival; it does **not** claim bare-metal DRAM characterization, WCET bounds, multi-kernel AMP, hypervisor isolation, or formal safety certification.
