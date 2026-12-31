// K3 SpacemiT X100 Hardware Micro-Characterization Probe
// Measures real cache hierarchy latency (pointer chasing), memory bandwidth,
// intra/inter-cluster cache-line ping-pong, futex vs spin barrier latency,
// and RVV 1.0 FP64/FP32 instruction throughput on real K3 silicon.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <numeric>
#include <random>
#include <sched.h>
#include <thread>
#include <vector>

#if defined(__riscv_v)
#include <riscv_vector.h>
#endif

namespace {

inline std::uint64_t now_ns() {
  struct timespec ts {};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<std::uint64_t>(ts.tv_sec) * 1000000000ULL +
         static_cast<std::uint64_t>(ts.tv_nsec);
}

void pin_to_cpu(int cpu_id) {
  cpu_set_t set;
  CPU_ZERO(&set);
  CPU_SET(cpu_id, &set);
  sched_setaffinity(0, sizeof(set), &set);
}

inline void cpu_pause() {
#if defined(__riscv)
  // RISC-V Zihintpause encoding (0x0100000f), works as NOP on older cores
  asm volatile(".word 0x0100000f" ::: "memory");
#else
  asm volatile("" ::: "memory");
#endif
}

double detect_cpu_ghz() {
  FILE* fp = std::fopen("/sys/devices/system/cpu/cpu0/cpufreq/scaling_max_freq", "r");
  if (!fp) {
    fp = std::fopen("/sys/devices/system/cpu/cpu0/cpufreq/cpuinfo_max_freq", "r");
  }
  if (!fp) return 2.0;
  long khz = 0;
  const int n = std::fscanf(fp, "%ld", &khz);
  std::fclose(fp);
  if (n == 1 && khz > 100000) {
    return static_cast<double>(khz) / 1.0e6;
  }
  return 2.0;
}

// 1. Pointer-chasing cache latency ladder (defeats hardware prefetcher)
void bench_cache_latency(double cpu_ghz) {
  std::printf("\n=== 1. CACHE & DDR LATENCY LADDER (CPU 0, 64B stride pointer chasing, %.2f GHz) ===\n",
              cpu_ghz);
  std::printf("%-10s %10s %12s\n", "Size(KB)", "Latency(ns)", "Cycles");
  const std::size_t sizes_kb[] = {4,   8,    16,   32,   48,   64,   96,
                                  128, 256,  512,  1024, 2048, 3072, 4096,
                                  6144, 8192, 16384, 32768};
  pin_to_cpu(0);
  std::mt19937_64 rng(42);
  for (std::size_t kb : sizes_kb) {
    const std::size_t bytes = kb * 1024U;
    const std::size_t n_nodes = bytes / 64U;
    std::vector<std::uint32_t> order(n_nodes);
    std::iota(order.begin(), order.end(), 0U);
    std::shuffle(order.begin(), order.end(), rng);

    std::vector<std::uint64_t> buf(n_nodes * 8U, 0U);
    for (std::size_t i = 0; i < n_nodes; ++i) {
      const std::uint32_t cur = order[i];
      const std::uint32_t nxt = order[(i + 1U) % n_nodes];
      buf[cur * 8U] = nxt * 8U;
    }

    // Warmup
    std::uint64_t idx = 0;
    for (std::size_t i = 0; i < n_nodes * 2U; ++i) idx = buf[idx];

    const std::size_t steps = kb <= 512 ? 4000000U : (kb <= 4096 ? 2000000U : 1000000U);
    const std::uint64_t t0 = now_ns();
    for (std::size_t i = 0; i < steps; ++i) {
      idx = buf[idx];
    }
    const std::uint64_t t1 = now_ns();
    volatile std::uint64_t sink = idx;
    (void)sink;
    const double ns = static_cast<double>(t1 - t0) / static_cast<double>(steps);
    std::printf("%-10zu %10.2f %12.1f\n", kb, ns, ns * cpu_ghz);
  }
}

// 2. Intra-cluster vs Inter-cluster atomic cache-line ping-pong
void bench_ping_pong(int cpu_a, int cpu_b, const char* label) {
  alignas(64) std::atomic<int> flag{0};
  constexpr int kIters = 200000;
  std::atomic<bool> ready{false};

  std::thread t2([&]() {
    pin_to_cpu(cpu_b);
    ready.store(true, std::memory_order_release);
    for (int i = 0; i < kIters; ++i) {
      while (flag.load(std::memory_order_acquire) != 1) cpu_pause();
      flag.store(0, std::memory_order_release);
    }
  });

  pin_to_cpu(cpu_a);
  while (!ready.load(std::memory_order_acquire)) cpu_pause();
  const std::uint64_t t0 = now_ns();
  for (int i = 0; i < kIters; ++i) {
    flag.store(1, std::memory_order_release);
    while (flag.load(std::memory_order_acquire) != 0) cpu_pause();
  }
  const std::uint64_t t1 = now_ns();
  t2.join();
  const double rtt_ns = static_cast<double>(t1 - t0) / static_cast<double>(kIters);
  std::printf("%-28s RTT = %7.1f ns  (one-way = %6.1f ns)\n", label, rtt_ns,
              rtt_ns * 0.5);
}

// 3. Barrier wakeup latency: mutex+cv (futex) vs atomic spin barrier
void bench_barriers(int n_threads, const char* label) {
  constexpr int kRounds = 5000;
  // A) mutex + condition_variable (matches current WorkerPool)
  {
    std::mutex mtx;
    std::condition_variable cv_start, cv_done;
    std::uint64_t gen = 0;
    int done_cnt = 0;
    bool stop = false;
    std::vector<std::thread> workers;
    for (int t = 1; t < n_threads; ++t) {
      workers.emplace_back([&, t]() {
        pin_to_cpu(t);
        std::uint64_t seen = 0;
        while (true) {
          std::unique_lock<std::mutex> lk(mtx);
          cv_start.wait(lk, [&] { return stop || gen != seen; });
          if (stop) return;
          seen = gen;
          lk.unlock();
          lk.lock();
          if (++done_cnt == n_threads - 1) cv_done.notify_one();
        }
      });
    }
    pin_to_cpu(0);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    const std::uint64_t t0 = now_ns();
    for (int r = 0; r < kRounds; ++r) {
      {
        std::lock_guard<std::mutex> lk(mtx);
        done_cnt = 0;
        ++gen;
      }
      cv_start.notify_all();
      std::unique_lock<std::mutex> lk(mtx);
      cv_done.wait(lk, [&] { return done_cnt == n_threads - 1; });
    }
    const std::uint64_t t1 = now_ns();
    {
      std::lock_guard<std::mutex> lk(mtx);
      stop = true;
    }
    cv_start.notify_all();
    for (auto& w : workers) w.join();
    const double us =
        static_cast<double>(t1 - t0) / (1000.0 * static_cast<double>(kRounds));
    std::printf("%-24s futex(cv) = %7.2f us/barrier", label, us);
  }

  // B) atomic spin barrier with Zihintpause
  {
    alignas(64) std::atomic<std::uint64_t> gen{0};
    alignas(64) std::atomic<int> done_cnt{0};
    alignas(64) std::atomic<bool> stop{false};
    std::vector<std::thread> workers;
    for (int t = 1; t < n_threads; ++t) {
      workers.emplace_back([&, t]() {
        pin_to_cpu(t);
        std::uint64_t seen = 0;
        while (true) {
          while (gen.load(std::memory_order_acquire) == seen) {
            if (stop.load(std::memory_order_relaxed)) return;
            cpu_pause();
          }
          seen = gen.load(std::memory_order_relaxed);
          done_cnt.fetch_add(1, std::memory_order_release);
        }
      });
    }
    pin_to_cpu(0);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    const std::uint64_t t0 = now_ns();
    for (int r = 0; r < kRounds; ++r) {
      done_cnt.store(0, std::memory_order_relaxed);
      gen.fetch_add(1, std::memory_order_release);
      while (done_cnt.load(std::memory_order_acquire) < n_threads - 1) {
        cpu_pause();
      }
    }
    const std::uint64_t t1 = now_ns();
    stop.store(true, std::memory_order_release);
    for (auto& w : workers) w.join();
    const double us =
        static_cast<double>(t1 - t0) / (1000.0 * static_cast<double>(kRounds));
    std::printf(" | spin(pause) = %6.2f us/barrier\n", us);
  }
}

// 4. Memory read bandwidth (1T / 4T Cluster0 / 8T Cluster0+1)
void bench_bandwidth(int n_threads, std::size_t bytes_per_thread,
                     const char* label) {
  const std::size_t n_u64 = bytes_per_thread / sizeof(std::uint64_t);
  std::vector<std::vector<std::uint64_t>> bufs(n_threads,
                                               std::vector<std::uint64_t>(n_u64, 1U));
  const int passes = bytes_per_thread <= 65536 ? 4000 : (bytes_per_thread <= 1048576 ? 400 : 30);
  std::atomic<int> ready{0};
  std::atomic<bool> go{false};
  std::vector<std::uint64_t> sinks(n_threads, 0);
  std::vector<std::thread> threads;
  for (int t = 0; t < n_threads; ++t) {
    threads.emplace_back([&, t]() {
      pin_to_cpu(t);
      const std::uint64_t* p = bufs[t].data();
      ready.fetch_add(1, std::memory_order_release);
      while (!go.load(std::memory_order_acquire)) cpu_pause();
      std::uint64_t s0 = 0, s1 = 0, s2 = 0, s3 = 0;
      for (int k = 0; k < passes; ++k) {
        for (std::size_t i = 0; i + 3 < n_u64; i += 4) {
          s0 += p[i];
          s1 += p[i + 1];
          s2 += p[i + 2];
          s3 += p[i + 3];
        }
      }
      sinks[t] = s0 + s1 + s2 + s3;
    });
  }
  while (ready.load(std::memory_order_acquire) < n_threads) cpu_pause();
  const std::uint64_t t0 = now_ns();
  go.store(true, std::memory_order_release);
  for (auto& th : threads) th.join();
  const std::uint64_t t1 = now_ns();
  volatile std::uint64_t sink = sinks[0];
  (void)sink;
  const double total_gb = static_cast<double>(n_threads) *
                          static_cast<double>(bytes_per_thread) *
                          static_cast<double>(passes) / 1.0e9;
  const double sec = static_cast<double>(t1 - t0) / 1.0e9;
  std::printf("%-30s %7.2f GB/s\n", label, total_gb / sec);
}

// 5. RVV 1.0 FP64 vs FP32 throughput (m1 / m2 / m4) & vfrdiv / vfredusum
void bench_rvv_throughput(double cpu_ghz) {
  std::printf("\n=== 5. RVV 1.0 INSTRUCTION THROUGHPUT (CPU 0, VLEN=256, %.2f GHz) ===\n",
              cpu_ghz);
#if defined(__riscv_v)
  pin_to_cpu(0);
  constexpr int kIters = 10000000;
  // FP64 m1 vfmacc (4 independent accumulators to saturate issue width)
  {
    const std::size_t vl = __riscv_vsetvlmax_e64m1();
    vfloat64m1_t a0 = __riscv_vfmv_v_f_f64m1(1.0001, vl);
    vfloat64m1_t a1 = __riscv_vfmv_v_f_f64m1(1.0002, vl);
    vfloat64m1_t a2 = __riscv_vfmv_v_f_f64m1(1.0003, vl);
    vfloat64m1_t a3 = __riscv_vfmv_v_f_f64m1(1.0004, vl);
    const vfloat64m1_t x = __riscv_vfmv_v_f_f64m1(0.99999, vl);
    const vfloat64m1_t y = __riscv_vfmv_v_f_f64m1(0.00001, vl);
    const std::uint64_t t0 = now_ns();
    for (int i = 0; i < kIters; ++i) {
      a0 = __riscv_vfmacc_vv_f64m1(a0, x, y, vl);
      a1 = __riscv_vfmacc_vv_f64m1(a1, x, y, vl);
      a2 = __riscv_vfmacc_vv_f64m1(a2, x, y, vl);
      a3 = __riscv_vfmacc_vv_f64m1(a3, x, y, vl);
    }
    const std::uint64_t t1 = now_ns();
    volatile double sink = __riscv_vfmv_f_s_f64m1_f64(
        __riscv_vfadd_vv_f64m1(__riscv_vfadd_vv_f64m1(a0, a1, vl),
                               __riscv_vfadd_vv_f64m1(a2, a3, vl), vl));
    (void)sink;
    const double ops = 4.0 * static_cast<double>(kIters);
    const double cyc_per_op = (static_cast<double>(t1 - t0) * cpu_ghz) / ops;
    const double gflops = (ops * static_cast<double>(vl) * 2.0) / static_cast<double>(t1 - t0);
    std::printf("FP64 e64m1 vfmacc.vv (vl=%zu):  %.2f cyc/inst  | %.2f GFLOP/s\n",
                vl, cyc_per_op, gflops);
  }
  // FP64 m2 vfmacc
  {
    const std::size_t vl = __riscv_vsetvlmax_e64m2();
    vfloat64m2_t a0 = __riscv_vfmv_v_f_f64m2(1.0001, vl);
    vfloat64m2_t a1 = __riscv_vfmv_v_f_f64m2(1.0002, vl);
    vfloat64m2_t a2 = __riscv_vfmv_v_f_f64m2(1.0003, vl);
    vfloat64m2_t a3 = __riscv_vfmv_v_f_f64m2(1.0004, vl);
    const vfloat64m2_t x = __riscv_vfmv_v_f_f64m2(0.99999, vl);
    const vfloat64m2_t y = __riscv_vfmv_v_f_f64m2(0.00001, vl);
    const std::uint64_t t0 = now_ns();
    for (int i = 0; i < kIters; ++i) {
      a0 = __riscv_vfmacc_vv_f64m2(a0, x, y, vl);
      a1 = __riscv_vfmacc_vv_f64m2(a1, x, y, vl);
      a2 = __riscv_vfmacc_vv_f64m2(a2, x, y, vl);
      a3 = __riscv_vfmacc_vv_f64m2(a3, x, y, vl);
    }
    const std::uint64_t t1 = now_ns();
    volatile double sink = __riscv_vfmv_f_s_f64m1_f64(
        __riscv_vfredusum_vs_f64m2_f64m1(
            __riscv_vfadd_vv_f64m2(__riscv_vfadd_vv_f64m2(a0, a1, vl),
                                   __riscv_vfadd_vv_f64m2(a2, a3, vl), vl),
            __riscv_vfmv_s_f_f64m1(0.0, 1), vl));
    (void)sink;
    const double ops = 4.0 * static_cast<double>(kIters);
    const double cyc_per_op = (static_cast<double>(t1 - t0) * cpu_ghz) / ops;
    const double gflops = (ops * static_cast<double>(vl) * 2.0) / static_cast<double>(t1 - t0);
    std::printf("FP64 e64m2 vfmacc.vv (vl=%zu):  %.2f cyc/inst  | %.2f GFLOP/s\n",
                vl, cyc_per_op, gflops);
  }
  // FP32 m1 vfmacc
  {
    const std::size_t vl = __riscv_vsetvlmax_e32m1();
    vfloat32m1_t a0 = __riscv_vfmv_v_f_f32m1(1.0001f, vl);
    vfloat32m1_t a1 = __riscv_vfmv_v_f_f32m1(1.0002f, vl);
    vfloat32m1_t a2 = __riscv_vfmv_v_f_f32m1(1.0003f, vl);
    vfloat32m1_t a3 = __riscv_vfmv_v_f_f32m1(1.0004f, vl);
    const vfloat32m1_t x = __riscv_vfmv_v_f_f32m1(0.99999f, vl);
    const vfloat32m1_t y = __riscv_vfmv_v_f_f32m1(0.00001f, vl);
    const std::uint64_t t0 = now_ns();
    for (int i = 0; i < kIters; ++i) {
      a0 = __riscv_vfmacc_vv_f32m1(a0, x, y, vl);
      a1 = __riscv_vfmacc_vv_f32m1(a1, x, y, vl);
      a2 = __riscv_vfmacc_vv_f32m1(a2, x, y, vl);
      a3 = __riscv_vfmacc_vv_f32m1(a3, x, y, vl);
    }
    const std::uint64_t t1 = now_ns();
    volatile float sink = __riscv_vfmv_f_s_f32m1_f32(
        __riscv_vfadd_vv_f32m1(__riscv_vfadd_vv_f32m1(a0, a1, vl),
                               __riscv_vfadd_vv_f32m1(a2, a3, vl), vl));
    (void)sink;
    const double ops = 4.0 * static_cast<double>(kIters);
    const double cyc_per_op = (static_cast<double>(t1 - t0) * cpu_ghz) / ops;
    const double gflops = (ops * static_cast<double>(vl) * 2.0) / static_cast<double>(t1 - t0);
    std::printf("FP32 e32m1 vfmacc.vv (vl=%zu):  %.2f cyc/inst  | %.2f GFLOP/s\n",
                vl, cyc_per_op, gflops);
  }
  // FP64 m1 vfrdiv.vf (vector division throughput)
  {
    const std::size_t vl = __riscv_vsetvlmax_e64m1();
    vfloat64m1_t a0 = __riscv_vfmv_v_f_f64m1(3.841, vl);
    vfloat64m1_t a1 = __riscv_vfmv_v_f_f64m1(4.123, vl);
    const std::uint64_t t0 = now_ns();
    for (int i = 0; i < kIters / 4; ++i) {
      a0 = __riscv_vfrdiv_vf_f64m1(a0, 3.841, vl);
      a1 = __riscv_vfrdiv_vf_f64m1(a1, 4.123, vl);
    }
    const std::uint64_t t1 = now_ns();
    volatile double sink = __riscv_vfmv_f_s_f64m1_f64(__riscv_vfadd_vv_f64m1(a0, a1, vl));
    (void)sink;
    const double ops = 2.0 * static_cast<double>(kIters / 4);
    const double cyc_per_op = (static_cast<double>(t1 - t0) * cpu_ghz) / ops;
    std::printf("FP64 e64m1 vfrdiv.vf (vl=%zu):  %.2f cyc/inst\n", vl, cyc_per_op);
  }
  // FP64 m1 vfredusum.vs
  {
    const std::size_t vl = __riscv_vsetvlmax_e64m1();
    const vfloat64m1_t x = __riscv_vfmv_v_f_f64m1(1.2345, vl);
    vfloat64m1_t s = __riscv_vfmv_s_f_f64m1(0.0, 1);
    const std::uint64_t t0 = now_ns();
    for (int i = 0; i < kIters / 2; ++i) {
      s = __riscv_vfredusum_vs_f64m1_f64m1(x, s, vl);
    }
    const std::uint64_t t1 = now_ns();
    volatile double sink = __riscv_vfmv_f_s_f64m1_f64(s);
    (void)sink;
    const double cyc_per_op = (static_cast<double>(t1 - t0) * cpu_ghz) / static_cast<double>(kIters / 2);
    std::printf("FP64 e64m1 vfredusum (vl=%zu):  %.2f cyc/inst\n", vl, cyc_per_op);
  }
#endif
}

}  // namespace

int main() {
  const double cpu_ghz = detect_cpu_ghz();
  bench_cache_latency(cpu_ghz);

  std::printf("\n=== 2. INTRA-CLUSTER vs INTER-CLUSTER CACHE-LINE PING-PONG ===\n");
  bench_ping_pong(0, 1, "Intra-Cluster (cpu0 <-> cpu1)");
  bench_ping_pong(0, 4, "Inter-Cluster (cpu0 <-> cpu4)");

  std::printf("\n=== 3. BARRIER WAKEUP LATENCY (futex vs Zihintpause spin) ===\n");
  bench_barriers(4, "4T (Cluster 0: cpu0-3)");
  bench_barriers(8, "8T (Cluster 0+1: cpu0-7)");

  std::printf("\n=== 4. MEMORY READ BANDWIDTH (L1 / L2 / DDR) ===\n");
  bench_bandwidth(1, 32 * 1024, "1T L1D (32 KB)");
  bench_bandwidth(1, 256 * 1024, "1T L2  (256 KB)");
  bench_bandwidth(1, 1024 * 1024, "1T L2  (1 MB)");
  bench_bandwidth(1, 16 * 1024 * 1024, "1T DDR (16 MB)");
  bench_bandwidth(4, 16 * 1024 * 1024, "4T Cluster0 DDR (64 MB)");
  bench_bandwidth(8, 16 * 1024 * 1024, "8T Dual-Clu DDR (128 MB)");

  bench_rvv_throughput(cpu_ghz);
  return 0;
}
