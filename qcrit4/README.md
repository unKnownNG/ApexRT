# ApexRT (`qcrit4`) — Mixed-Criticality Degradation Framework (QNX Neutrino 8.0)

## Positioning
**ApexRT** (implemented in `qcrit4/`) is an in-process mixed-criticality degradation framework for **QNX Neutrino 8.0**: a policy and safety control layer on top of QNX's native priorities, Bound Multiprocessing affinity (`RUNMASK`), and `SCHED_SPORADIC` scheduling. Applications register periodic tasks via [qcrit.h](src/qcrit.h); ApexRT owns thread creation, core affinity, CPU-time measurement, Response-Time Analysis (RTA), CUSUM/EWMA change detection, and non-critical degradation across `FULL`, `REDUCED`, `MINIMAL`, and `SUSPENDED`.

---

## Architecture & How It Works

ApexRT isolates **10 periodic task threads + 1 Core-0 Canary probe** (Cores `0–2`) from **4 management threads** (Core `3 = ncpu - 1`) using wait-free single-writer SPSC rings (`RING_CAP = 256`) and single-writer atomics:

- **L1 Enforcement (`enforcer.c`, `hardware.c`, `20 ms`, Prio `60`):** Non-safety threads (`tier < TIER_SAFETY`) run under `SCHED_SPORADIC` (`3 * base_ns` budget, low priority `3`, max replenishments `4`); safety tasks (`T0, T1`) are strictly `SCHED_FIFO` (`P63, P62`). The priority-60 Enforcer detects governor stalls (`> 150 ms`), task hangs (`> 3 * T_i + 50 ms`) or `>= 3` consecutive overruns (`5 s` hold + `g_abort_epoch`), and `>= 2` safety misses within `1 s` (`5 s` Safe Latch). Effective mode at job release is $m_{i,\text{eff}} = \max(m_{i,\text{cmd}}, m_{i,\text{ovr}})$.
- **L2 Formal RTA & Solver (`rta.c`):** Per-core fixed-priority RTA ($B = 0.2\text{ ms}$, $J = 1.0\text{ ms}$, `15%` safety / `5%` other slack margin, `RTA_MAX_ITER = 64`) drives `solve_config()` (`ALL FULL` $\to$ shed `BG` $\to$ `LOW` $\to$ `HIGH` with dependency cascading via `cfg_normalize()` $\to$ greedy `relax_one()` $\to$ `SOLVE_SAFE`).
- **L3 Predictive Governor (`governor.c`, `50 ms`, Prio `50`):** Drains all `11` SPSC `JobRec` rings, calibrates $(\mu_i, \sigma_i)$ for `4 s`, runs clamped upper CUSUM (or EWMA comparison arm), separates cross-core memory contention via the Core-0 `16 MiB` Canary probe ($\hat{\kappa}$) from single-task surges (`WIN_JOBS = 16` second-max elevation), and recovers step-by-step after `1 s` alarm-quiet and `1 s` mode dwell.

---

## Core Mathematical Equations

- **Cross-Core Memory Pressure & Interference:**
  $$M_{\text{other}}(c) = \sum_{j:\,\text{core}(j)\neq c,\; m_j \neq \text{SUSP}} \text{mem\_intensity}[j][m_j], \qquad f_c = 1 + \kappa \cdot M_{\text{other}}(c)$$
- **Normalized Execution Ratio & Clamped CUSUM ($K = 0.5$, $h = 5.0$, $Z_{\text{clamp}} = 4.0$):**
  $$r_i = \frac{\text{exec}_i}{C_{i,\text{design}} \cdot f_{\text{core}(i)}}, \qquad z_t = \text{clip}\!\left(\frac{r_t - \mu_i}{\sigma_i}, -4, 4\right), \qquad G_t = \text{clip}(G_{t-1} + z_t - K,\; 0,\; 2h)$$
- **EWMA Comparison Arm ($\lambda = 0.25$, $L = 3.0$):**
  $$Z_t = \lambda r_t + (1 - \lambda) Z_{t-1}, \qquad \text{UCL}_i = \mu_i + L\,\sigma_i \sqrt{\frac{\lambda}{2 - \lambda}}$$
- **Canary Interference Coupling ($\rho = \text{med}_5(\text{canary}) / \text{baseline}$):**
  $$\hat{\kappa} = \text{clip}\!\left(\frac{\rho - 1}{M_{\text{other}}(0)},\; 0.020,\; 0.200\right) \quad \text{when } \rho > 1 + 0.020\,M_{\text{other}}(0) + 0.100$$
- **Fixed-Priority Response-Time Recurrence ($D_i \le T_i$):**
  $$R_i^{(n+1)} = B + C_i' + \sum_{j \in hp(i)} \left\lceil \frac{R_i^{(n)} + J}{T_j} \right\rceil C_j', \qquad D_i - (R_i + J) \ge \alpha_i D_i \quad (\alpha_{\text{SAFETY}} = 0.15,\; \alpha_{\text{OTHER}} = 0.05)$$

---

## Build & Deploy (Windows + QNX SDP 8.0 / Momentics)
```bat
call C:\Users\<user>\qnx800\qnxsdp-env.bat
cd qcrit4
make clean && make
deploy.bat
```
Output binary: `build/x86_64-debug/qcrit4`

## CLI Flags
- `--scenario f1|adas` (default `f1`)
- `--timeline rain|stress` (default `rain`)
- `--arm native|governor|ewma` (default `governor`)
- `--duration <sec>` (default `0` = until `q` or `SIGINT`)
- `--no-dashboard` (headless mode, prints 1 status line/sec)
- `--selftest` (runs `rta_selftest`, `governor_selftest`, `hw_selftest` and exits with failure count)
- `--log-dir <dir>` (default `/tmp/qcrit3`)
- `--h <val>` (CUSUM threshold, default `5.0`)

## Interactive Key Bindings
- `1`: Step surge on task `0` (`+2.0 ms * SCN_TIME_SCALE`)
- `2`: Ramp surge on task `0` (`0` to `+2.0 ms * SCN_TIME_SCALE` over `6 s`)
- `3`: Cross-core memory contention (`kappa_event +40`)
- `4`: Runaway spin on task `5` (`2 s` $\to$ L1 Enforcer suspend/abort)
- `5`: Governor stall (`3000 ms` $\to$ L1 watchdog takeover)
- `6`: Heavy overload on task `0` (`+4.5 ms * SCN_TIME_SCALE` $\to$ `SAFE STATE`)
- `7`: Sensor overload on task `4` (`+20 ms * SCN_TIME_SCALE` $\to$ `T0` `FBACK` fallback)
- `a`: Toggle `AUTO` timeline / `MANUAL` control
- `r`: Replay automated timeline from `t = 0`
- `c`: Clear all injections
- `p`: Pause or resume timeline
- `q`: Quit cleanly (restores terminal & flushes logs)

## What ApexRT Is Not
- Not a hard real-time certified system, WCET prover, multi-kernel AMP system, hypervisor, or APS replacement.
- Does not claim real bare-metal hardware interference magnitudes or deadline-miss probabilities.

## Validity & Verified Facts
- Target environment is a 4-vCPU `x86_64` QNX 8.0 VirtualBox guest (`vm10`) where cross-core memory contention is emulated in `tasks.c`; VM memory sweeps are non-representative of bare-metal DRAM hardware contention.
- `./qcrit4 --selftest` passed on QNX 8.0 target (`0 failure(s)` across `K1–K3`, `S1–S5`, `D1–D3`, `hw burn 20ms: 20.37 ms`, `hw cputime: 19.51 ms vs 20.12 ms`, and `R1` ring test), measuring `[NOISE] 100 samples @ 10ms: min=89 us, mean=10170 us, p99=44910 us`.

## Deviations
- `SCN_TIME_SCALE` in `scenarios.c` is set to `8` (per `V7`) to absorb the VirtualBox VM's `10.17 ms` mean / `44.91 ms` p99 `clock_nanosleep` wakeup jitter.
- `dashboard.c` uses a compact `<= 79`-column × `23`-line layout with `\033[K` line-clearing, per-task deadline-load bars, and `AUTO`/`MANUAL` + `[r]` replay controls in `scenarios.c`.
- `scenarios.c` retains registered task display metadata (`scn_task_name/tier/core/prio/deadline_ns`) so `dashboard.c` stays isolated to `qcrit.h` + `scenarios.h`.
- `qcrit.h` includes `qcrit_request_stop()`, `qcrit_selftest()`, and optional `scenario_name`/`timeline_name` fields in `qcrit_config_t` so `main.c` obeys the `qcrit.h`-only layering rule while running `--selftest` and writing `summary.csv`.
