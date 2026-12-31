# SpacemiT K1 (X60) vs SpacemiT K3 (X100) Micro-Characterization

Measured directly on real hardware using [tools/k3_uarch_probe.cpp](../tools/k3_uarch_probe.cpp) and `/sys/devices/system/cpu/`.

- **SpacemiT K1**: MUSE Pi Pro, 8× X60 (`1.60 GHz`, in-order dual-issue, Bianbu 2.3.5, Linux 6.6.63, `g++ 13.2.0`, 8 GB LPDDR4X).
- **SpacemiT K3**: CoM260 IFX, 8× X100 (`2.00 GHz`, out-of-order, Bianbu 4.0.8, `g++ 15.2.0`, 16 GB LPDDR5).

---

## 1. Core, ISA, and Cache Topology

| Parameter | SpacemiT K1 (X60) | SpacemiT K3 (X100) |
| --- | --- | --- |
| Performance Cores | 8× X60 (dual 4-core clusters, `cpu0–3` / `cpu4–7`) | 8× X100 (dual 4-core clusters, `cpu0–3` / `cpu4–7`) |
| Pipeline & Max Clock | In-order dual-issue, `1.60 GHz` | Out-of-order, `2.00 GHz` (`max 2.15 GHz`) |
| Vector Engine | RVV 1.0, `VLEN = 256-bit` (`vlenb = 32`) | RVV 1.0, `VLEN = 256-bit` (`vlenb = 32`) |
| Scalar/Bitmanip ISA | `rv64gcv_zba_zbb_zbc_zbs_zicond` + `zihintpause` | `rv64gcv_zba_zbb_zbc_zbs_zfa_zicond` + `zihintpause` |
| L1I / L1D per Core | `32 KB` / `32 KB` | `64 KB` / `64 KB` |
| L2 per 4-Core Cluster | **`512 KB`** (1 MB total, no L3) | **`4 MB`** (8 MB total) |

---

## 2. Memory Hierarchy Latency (64 B Random Pointer Chasing, `cpu0`)

| Working Set | K1 (X60 @ 1.60 GHz) | K3 (X100 @ 2.00 GHz) | Notes |
| --- | ---: | ---: | --- |
| `4 KB – 32 KB` | **2.51 – 2.53 ns** (`4.0 cyc`) | **2.00 – 2.02 ns** (`4.0 cyc`) | L1D hit on both |
| `64 KB` | 18.00 ns (`28.8 cyc`) | **2.02 ns** (`4.0 cyc`) | K1 spills to L2; K3 stays in 64 KB L1D |
| `256 KB` | **25.06 ns** (`40.1 cyc`) | 11.1 ns (`22.2 cyc`) | L2 hit on both |
| `512 KB` | **147.63 ns** (`236.2 cyc`) | 11.5 ns (`23.0 cyc`) | **K1 L2 cliff at 512 KB** |
| `1 MB – 4 MB` | **209.96 – 211.75 ns** (`336 – 339 cyc`) | 12.0 – 78.1 ns | K1 in DDR; K3 in 4 MB L2 |
| `16 MB – 32 MB` | **243.90 – 254.74 ns** (`390 – 408 cyc`) | 165 – 172.7 ns | External DDR + TLB |

---

## 3. Bandwidth, Coherency, Barriers, and RVV 1.0 Throughput

| Microbenchmark | K1 (X60 @ 1.60 GHz) | K3 (X100 @ 2.00 GHz) |
| --- | ---: | ---: |
| `1T` L1D Read Bandwidth (32 KB) | 7.18 GB/s | 31.32 GB/s |
| `1T` L2 Read Bandwidth (256 KB / 1 MB) | 4.64 / 4.71 GB/s | — / 18.78 GB/s |
| `8T` Dual-Cluster DDR Read Bandwidth | **8.42 GB/s** | **16.95 GB/s** |
| Intra-Cluster Ping-Pong (`cpu0 ↔ cpu1`) | 269.0 ns RTT | 232.2 ns RTT |
| Inter-Cluster Ping-Pong (`cpu0 ↔ cpu4`) | 451.8 ns RTT | 414.9 ns RTT |
| `4T` Barrier (`futex` vs `Zihintpause` spin) | 29.21 µs → **0.67 µs** (`43.6×`) | 17.70 µs → **0.54 µs** (`32.8×`) |
| `8T` Barrier (`futex` vs `Zihintpause` spin) | 46.72 µs → **0.89 µs** (`52.5×`) | 33.18 µs → **0.83 µs** (`40.0×`) |
| RVV `e64m1 vfmacc.vv` (`vl=4` FP64) | 1.51 cyc/inst (`8.49 GFLOP/s`) | 1.25 cyc/inst (`12.75 GFLOP/s`) |
| RVV `e64m2 vfmacc.vv` (`vl=8` FP64) | 2.01 cyc/inst (**`12.76 GFLOP/s`**, +50%) | 2.01 cyc/inst (**`15.95 GFLOP/s`**, +25%) |
| RVV `e32m1 vfmacc.vv` (`vl=8` FP32) | 1.25 cyc/inst (**`20.43 GFLOP/s`**) | 1.00 cyc/inst (**`31.94 GFLOP/s`**) |
| RVV `e64m1 vfrdiv.vf` (`vl=4` FP64 div) | 40.06 cyc/inst | 66.15 cyc/inst |
| RVV `e64m1 vfredusum.vs` (`vl=4` FP64) | 9.02 cyc/inst | 10.01 cyc/inst |

---

## 4. Hardware-Driven Optimizations Unlocked by K1 Characterization

The K1 probe exposed two bottlenecks that were masked by K3's out-of-order core, 4 MB L2, and `Zfa` extension:

1. **Eliminating `floor@plt` calls (`fast_floor_i32` in `include/k3_lio/math_types.hpp`)**:
   - K1 X60 lacks `Zfa` (`fround.d`), so `std::floor` emitted 37 `call floor@plt` jumps into `libm` across `O1`, `O4`, and `O9`.
   - Replacing it with a branchless `fcvt.w.d` + `flt.d` + `subw` helper when `!defined(__riscv_zfa)` preserves K3's 1-instruction `Zfa` path while removing all hot-loop `libm` calls on K1 (`O4` dropped `5.51 ms → 4.82 ms`).
2. **8-Core Lock-Free Spatial-Slab Parallel `O9` Map Integration (`integrate_map_block_parallel`)**:
   - On K1's `512 KB` L2 and `210 ns` DDR latency, single-threaded `O9` map updates consumed **`3.91 ms`** (`32.6%` of 10 Hz compute) and **`6.92 ms`** at 5 Hz.
   - Partitioning transformed voxels by `(bkey.x & 7)` across 8 disjoint 4×4×4-block slabs after a tiny single-thread new-block pre-allocation pass hides DDR latency across 8 cores with **100% bit-exact merge ordering**.
   - Result on K1 (`live_10s`, 6 cm 10 Hz, 80,971 voxels): `O9` dropped **`3.91 ms → 0.97 ms` (4.03× speedup)**, total compute P50 dropped **`11.99 ms → 8.48 ms` (11.8× real-time)**, with identical **`0.87 mm`** 10 s drift and **`33.0 MB`** peak RSS.
