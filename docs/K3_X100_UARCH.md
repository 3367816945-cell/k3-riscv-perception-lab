# SpacemiT K3 (X100) Hardware Micro-Characterization

Measured directly on **SpacemiT K3 CoM260 IFX** (Bianbu 4.0.8, Linux kernel, `g++ 15.2.0`) using [tools/k3_uarch_probe.cpp](../tools/k3_uarch_probe.cpp) and `/sys/devices/system/cpu/`. All measurements below are real-board data with zero simulated or extrapolated figures.

---

## 1. Core, ISA, and Cache Topology

- **X100 Performance Cores (`cpu0–cpu7`)**:
  - **ISA**: `rv64imafdcvh` + `zba`, `zbb`, `zbc`, `zbs`, `zfa`, `zfh`, `zvfh`, `zicond`, `zihintpause`, `zicbom`, `zicbop`, `zicboz`, `vlenb = 32` (`VLEN = 256-bit`)
  - **Frequency**: `2.00 GHz` (`max = 2.15 GHz`, `governor = userspace`)
  - **Cluster Topology**: Dual 4-core clusters:
    - **Cluster 0 (`cpu0–3`)**: Per-core `64 KB` L1I (4-way, 64 B line) + `64 KB` L1D (4-way, 64 B line); shared **`4 MB` L2** (16-way, 64 B line)
    - **Cluster 1 (`cpu4–7`)**: Per-core `64 KB` L1I + `64 KB` L1D; shared **`4 MB` L2** (16-way, 64 B line)
- **A100 Vector/AI Cores (`cpu8–cpu15`)**:
  - `1.80 GHz`, per-core `32 KB` L1D (4-way), two 4-core clusters each sharing `1 MB` L2 (`VLEN = 1024-bit`, gated by `/proc/set_ai_thread`).

---

## 2. Memory Hierarchy Latency Ladder (`cpu0`, 64 B Random Pointer Chasing)

| Working Set | Latency (ns) | Cycles (@ 2.00 GHz) | Regime |
| --- | ---: | ---: | --- |
| 4 KB – 64 KB | **2.00 – 2.02 ns** | **4.0 cycles** | L1D Cache (64 KB) |
| 96 KB – 2 MB | **11.02 – 13.03 ns** | **22.0 – 26.1 cycles** | L2 Cache (effective sweet spot ≤ 2–3 MB) |
| 3 MB | 25.92 ns | 51.8 cycles | L2/DDR Transition |
| 4 MB | 78.11 ns | 156.2 cycles | L2 Spillover |
| 6 MB – 32 MB | **156.58 – 172.67 ns** | **313.2 – 345.3 cycles** | External DDR (~80× L1D, ~13× L2) |

**Engineering takeaway**: Every random cache miss to DDR costs ~320 cycles (~160 ns). For an 81k-voxel 6 cm map (~13 MB total), preserving 3D spatial locality (spatial-slab partitioning rather than random hash bucketing) directly determines L1/L2 hit rate.

---

## 3. Memory Read Bandwidth

| Configuration | Working Set | Measured Read Bandwidth |
| --- | --- | ---: |
| 1 Thread (`cpu0`) | 32 KB (L1D) | **31.32 GB/s** |
| 1 Thread (`cpu0`) | 1 MB (L2) | **18.78 GB/s** |
| 1 Thread (`cpu0`) | 16 MB (DDR) | **6.11 GB/s** |
| 4 Threads (Cluster 0, `cpu0–3`) | 64 MB (DDR) | **10.06 GB/s** |
| 8 Threads (Cluster 0+1, `cpu0–7`) | 128 MB (DDR) | **16.95 GB/s** (1.68× over 1 cluster) |

---

## 4. Inter-Core Coherency & Barrier Synchronization

| Microbenchmark | Measured Latency | Notes |
| --- | ---: | --- |
| Intra-cluster atomic ping-pong (`cpu0 ↔ cpu1`) | **232.2 ns RTT** (116.1 ns one-way) | Shared 4 MB L2 |
| Inter-cluster atomic ping-pong (`cpu0 ↔ cpu4`) | **414.9 ns RTT** (207.4 ns one-way) | Cross-cluster coherency (1.79× intra) |
| 4T barrier: `std::condition_variable` (`futex`) | 17.70 µs/barrier | Kernel syscall wakeup |
| 4T barrier: `Zihintpause` user-space spin | **0.54 µs/barrier** | **32.8× faster** than `futex` |
| 8T barrier: `std::condition_variable` (`futex`) | 33.18 µs/barrier | Cross-cluster kernel wakeup |
| 8T barrier: `Zihintpause` user-space spin | **0.83 µs/barrier** | **40.0× faster** than `futex` |

---

## 5. RVV 1.0 Instruction Throughput (`cpu0`, `VLEN = 256`, 2.00 GHz)

| Instruction & Configuration | Cycles / Inst | Sustained Throughput |
| --- | ---: | ---: |
| `vfmacc.vv` (`e64m1`, `vl=4` FP64) | 1.25 cyc/inst | 12.75 GFLOP/s |
| `vfmacc.vv` (`e64m2`, `vl=8` FP64) | 2.01 cyc/inst | **15.95 GFLOP/s** (+25% vs `m1`) |
| `vfmacc.vv` (`e32m1`, `vl=8` FP32) | 1.00 cyc/inst | **31.94 GFLOP/s** (2.0× FP64 peak) |
| `vfrdiv.vf` (`e64m1`, `vl=4` FP64 div) | **66.15 cyc/inst** | Avoid in inner loops when avoidable |
| `vfredusum.vs` (`e64m1`, `vl=4` FP64 sum) | 10.01 cyc/inst | Cheap end-of-chunk horizontal reduction |

---

## 6. Impact of RVA23 ISA Extensions & Thread Scaling on LIO (`vgicp_probe`)

Compiling with `-march=rv64gcv_zba_zbb_zbc_zbs_zfa_zicond` (vs `-march=rv64gcv`) emits hardware `fround.d` (`18` sites, eliminating all `libm` `floor()` calls), `sh1add/sh2add/sh3add` (`433` sites), and `czero` (`14` sites).

Combined with a **Hybrid `Zihintpause` Spin-then-Park Barrier** (`WorkerPool`, `seq_cst` ordering for RVWMO safety; zero idle CPU burn when parked between frames):

| Workload (8T X100) | `-march=rv64gcv` + `futex` | **RVA23 + `Zihintpause` Barrier** | Speedup / Real-Time |
| --- | ---: | ---: | --- |
| `live_10s` HP-10Hz (6 cm, 81k vox) | P50 `5.74 ms` (`571.4 ms` tot) | **P50 `4.88 ms` (`485.7 ms` tot)** | **20.6× real-time** |
| `live_10s` IEKF-10Hz (6 cm, 81k vox) | P50 `5.75 ms` (`564.1 ms` tot) | **P50 `5.07 ms` (`505.9 ms` tot)** | **19.8× real-time** |
| `live_10s` HP-5Hz (6 cm, 81k vox) | P50 `9.37 ms` (`459.0 ms` tot) | **P50 `8.67 ms` (`429.9 ms` tot)** | **23.3× real-time** |
| `live_10s` IEKF-5Hz (6 cm, 81k vox) | P50 `9.93 ms` (`486.3 ms` tot) | **P50 `8.83 ms` (`433.3 ms` tot)** | **23.1× real-time** |
| `calib_25s` IEKF-10Hz (8 cm, 250 fr) | P50 `1.80 ms` (`458.1 ms` tot) | **P50 `1.50 ms` (`386.9 ms` tot)** | **64.6× real-time** |

### Reproduce on K3
```bash
g++ -O3 -std=c++17 -march=rv64gcv_zba_zbb_zbc_zbs_zfa_zicond -pthread \
  tools/k3_uarch_probe.cpp -o /tmp/k3_uarch_probe
/tmp/k3_uarch_probe
```
