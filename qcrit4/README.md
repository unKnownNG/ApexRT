# QCrit 3.0 — Mixed-Criticality Degradation Framework (QNX Neutrino 8.0)

## Positioning
QCrit is an in-process mixed-criticality degradation framework for **QNX Neutrino 8.0**: a policy layer on top of QNX's native priorities, affinity (`RUNMASK`), and `SCHED_SPORADIC` scheduling. Applications register periodic tasks via [qcrit.h](src/qcrit.h); QCrit owns thread creation, core affinity, execution measurement, Response-Time Analysis (RTA), CUSUM/EWMA change detection, and non-critical degradation across `FULL`, `REDUCED`, `MINIMAL`, and `SUSPENDED`.

## Architecture Summary
- **L1 Enforcement (`enforcer.c`, `hardware.c`)**: Non-safety threads (`tier < TIER_SAFETY`) run under `SCHED_SPORADIC`; a priority-60 Enforcer (`20 ms`) detects governor stalls (`150 ms`), task hangs/overruns (`5 s` hold + `g_abort_epoch`), and 1-second safety-miss latching. Safety tasks (`0, 1`) are strictly `SCHED_FIFO` and never throttled, suspended, or degraded.
- **L2 Analysis (`rta.c`)**: Fixed-priority RTA per core (`B = 0.2 ms`, `J = 1.0 ms`, `15%` safety margin / `5%` other) with deterministic solver `solve_config()` protecting `HIGH` tasks until shedding `BG`/`LOW` is insufficient.
- **L3 Governor (`governor.c`)**: `50 ms` control loop draining 11 wait-free SPSC `JobRec` rings (`10` tasks + `1` Core-0 memory canary), `4 s` calibration, CUSUM (or EWMA baseline), canary `kappa_est`, `WIN_JOBS=16` demand window, and hysteresis recovery (`1 s` dwell).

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
- `--no-dashboard` (headless mode, runs timeline and prints 1 status line/sec)
- `--selftest` (runs `rta_selftest`, `governor_selftest`, `hw_selftest` and exits with failure count)
- `--log-dir <dir>` (default `/tmp/qcrit3`)
- `--h <val>` (CUSUM threshold, default `5.0`)

## Interactive Key Bindings
- `1`: Step `+2.0 ms` on task `0`
- `2`: Ramp task `0` from `0` to `+2.0 ms` over `6 s`
- `3`: Interference `kappa_event +40`
- `4`: Runaway on task `5` (`2 s`)
- `5`: Governor stall (`3000 ms`)
- `6`: Overload `+4.5 ms` on task `0`
- `7`: Step `+20 ms` on task `4`
- `c`: Clear all injections
- `p`: Pause or resume timeline
- `q`: Quit (restores terminal)

## What QCrit Is Not
- Not a hard real-time certified system, WCET prover, multi-kernel AMP system, hypervisor, or APS replacement.
- Does not claim real hardware interference magnitudes or deadline-miss probabilities.

## Validity
- Target environment is a 4-vCPU `x86_64` QNX 8.0 VirtualBox guest where cross-core memory contention is emulated in `tasks.c`; VM memory sweeps are non-representative of bare-metal DRAM hardware contention.

## Verified Facts (Phase 0 `V1–V11`)
- *(Pending VM configuration and Phase 0 execution in Milestone 0/1.)*

## Deviations
- `scenarios.c` retains registered task display metadata (`scn_task_name/tier/core/prio/deadline_ns`) so `dashboard.c` stays isolated to `qcrit.h` + `scenarios.h`.
- `qcrit.h` includes `qcrit_request_stop()`, `qcrit_selftest()`, and optional `scenario_name`/`timeline_name` fields in `qcrit_config_t` so `main.c` obeys the `qcrit.h`-only layering rule while running `--selftest` and writing `summary.csv`.
