# ApexRT (`qcrit4`) — Mixed-Criticality Runtime Degradation Framework for QNX 8.0

**ApexRT** is an in-process mixed-criticality runtime degradation framework for **QNX Neutrino RTOS 8.0** (`x86_64` 4-vCPU Bound Multiprocessing). Applications register periodic tasks through the public [qcrit.h](qcrit4/src/qcrit.h) API; ApexRT manages thread creation, core affinity, execution measurement, Response-Time Analysis (RTA), CUSUM/EWMA change detection, and non-critical degradation across `FULL`, `REDUCED`, `MINIMAL`, and `SUSPENDED`.

---

## Repository Layout

```text
qcrit4/
  Makefile          # QNX SDP 8.0 x86_64 build rules
  deploy.bat        # Windows SSH/SCP deployment helper
  README.md         # Detailed technical notes & VM caveats
  src/
    qcrit.h         # Public framework API (demo files include only this)
    types.h         # Shared constants, structs, single-writer atomics
    ring.h          # Wait-free lockless SPSC JobRec ring buffer
    hardware.c/.h   # QNX time, affinity, SCHED_SPORADIC/FIFO, burn kernels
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

## Architecture Summary

- **L3 — Predictive Governor (`50 ms`, Prio `50`):** `4 s` calibration, CUSUM (`--arm governor`) vs. Shewhart EWMA (`--arm ewma`) surge detection, and a Core-0 `16 MiB` Canary probe to separate cross-core memory contention from single-task CPU surges.
- **L2 — Formal RTA & Solver:** Per-core constrained-deadline fixed-priority RTA (`15%` safety margin, `5%` others) that sheds `BG → LOW → HIGH` while cascading task dependencies and recovering step-by-step with hysteresis.
- **L1 — Kernel & Watchdog (`20 ms`, Prio `60`):** Non-safety threads (`T2–T9`) run under `SCHED_SPORADIC`; safety threads (`T0–T1`) run strictly under `SCHED_FIFO`. An independent priority-60 Enforcer detects governor stalls (`> 150 ms`), task hangs/overruns (`5 s` suspend), and repeated safety misses (`5 s` Safe Latch).
- **Wait-Free Real-Time Isolation:** Real-time threads on Cores `0–2` use zero `malloc()`, `printf()`, or mutexes during execution, communicating with Core `3` via single-writer SPSC rings and atomics.

---

## Build & Deploy (Windows + QNX SDP 8.0)

```bat
call C:\Users\<user>\qnx800\qnxsdp-env.bat
cd qcrit4
make clean && make
```

Output binary: `qcrit4/build/x86_64-debug/qcrit4`

Deploy to your QNX 8.0 VM (using `deploy.bat` or PuTTY `pscp`):
```bat
pscp qcrit4\build\x86_64-debug\qcrit4 root@<VM_IP>:/tmp/qcrit4
```

---

## Running on QNX 8.0

```sh
cd /tmp
chmod +x qcrit4

# Run built-in deterministic self-tests (RTA, solver, CUSUM, burn, cputime, ring, noise floor)
./qcrit4 --selftest

# Live F1 ECU or Road ADAS dashboard
./qcrit4 --scenario f1 --arm governor
./qcrit4 --scenario adas --arm governor

# Stress timeline or headless benchmark arms
./qcrit4 --scenario f1 --arm governor --timeline stress
./qcrit4 --scenario f1 --arm native --no-dashboard --duration 30
./qcrit4 --scenario f1 --arm ewma --no-dashboard --duration 30
```

### Interactive Dashboard Keys
- `1`–`7`: Inject step surge (`1`), ramp (`2`), memory contention (`3`), task runaway (`4`), governor stall (`5`), safety overload (`6`), or `T4` sensor drop (`7`)
- `a`: Toggle `AUTO` timeline / `MANUAL` control
- `r`: Replay automated timeline from `t = 0`
- `c`: Clear all injected faults
- `p`: Pause / resume timeline
- `q`: Quit cleanly (flushes `/tmp/qcrit3/summary.csv`)

---

## Scope & Validity

- Target environment is a **4-vCPU `x86_64` QNX Neutrino 8.0 VirtualBox guest** with software-emulated cross-core memory contention (`tasks.c`).
- Proves end-to-end CUSUM vs. EWMA detection, per-core RTA mode selection, dependency fallback, hysteresis recovery, and L1 watchdog containment under governor stalls.
- Does **not** claim bare-metal DRAM interference characterization, WCET proof, multi-kernel AMP, hypervisor isolation, or formal safety certification.
