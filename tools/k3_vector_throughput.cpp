#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <riscv_vector.h>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;

unsigned long read_vlenb() {
  unsigned long value = 0;
  asm volatile("csrr %0, 0xc22" : "=r"(value));
  return value;
}

double seconds_since(Clock::time_point start) {
  return std::chrono::duration<double>(Clock::now() - start).count();
}

double reduce_f64(vfloat64m2_t value, std::size_t vl) {
  const vfloat64m1_t sum =
      __riscv_vfredusum_vs_f64m2_f64m1(
          value, __riscv_vfmv_s_f_f64m1(0.0, vl), vl);
  return __riscv_vfmv_f_s_f64m1_f64(sum);
}

double reduce_f32(vfloat32m2_t value, std::size_t vl) {
  const vfloat32m1_t sum =
      __riscv_vfredusum_vs_f32m2_f32m1(
          value, __riscv_vfmv_s_f_f32m1(0.0F, vl), vl);
  return static_cast<double>(__riscv_vfmv_f_s_f32m1_f32(sum));
}

void bench_f64(int repetitions) {
  constexpr std::size_t kCount = 4096;
  std::vector<double> a(kCount);
  std::vector<double> b(kCount);
  std::vector<double> c(kCount);
  for (std::size_t index = 0; index < kCount; ++index) {
    a[index] = static_cast<double>(index % 17) * 1.0e-4;
    b[index] = static_cast<double>(index % 13) * 1.0e-3;
    c[index] = 1.0 + static_cast<double>(index % 7) * 1.0e-6;
  }

  const std::size_t vl = __riscv_vsetvl_e64m2(kCount);
  volatile double sink = 0.0;
  const auto start = Clock::now();
  for (std::size_t offset = 0; offset < kCount; offset += vl) {
    vfloat64m2_t acc0 = __riscv_vle64_v_f64m2(a.data() + offset, vl);
    vfloat64m2_t acc1 = acc0;
    vfloat64m2_t acc2 = acc0;
    vfloat64m2_t acc3 = acc0;
    const vfloat64m2_t vb = __riscv_vle64_v_f64m2(b.data() + offset, vl);
    const vfloat64m2_t vc = __riscv_vle64_v_f64m2(c.data() + offset, vl);
    for (int repetition = 0; repetition < repetitions; ++repetition) {
      acc0 = __riscv_vfmacc_vv_f64m2(acc0, vb, vc, vl);
      acc1 = __riscv_vfmacc_vv_f64m2(acc1, vb, vc, vl);
      acc2 = __riscv_vfmacc_vv_f64m2(acc2, vb, vc, vl);
      acc3 = __riscv_vfmacc_vv_f64m2(acc3, vb, vc, vl);
    }
    sink += reduce_f64(acc0, vl) + reduce_f64(acc1, vl) +
            reduce_f64(acc2, vl) + reduce_f64(acc3, vl);
  }
  const double elapsed = seconds_since(start);
  const double operations =
      static_cast<double>(kCount) * static_cast<double>(repetitions) * 8.0;
  std::printf("f64m2 vl=%zu updates=%.3f M/s flops=%.3f GFLOP/s sink=%.9g\n",
              vl, operations / elapsed / 1.0e6,
              operations / elapsed / 1.0e9, static_cast<double>(sink));
}

void bench_f32(int repetitions) {
  constexpr std::size_t kCount = 4096;
  std::vector<float> a(kCount);
  std::vector<float> b(kCount);
  std::vector<float> c(kCount);
  for (std::size_t index = 0; index < kCount; ++index) {
    a[index] = static_cast<float>(index % 17) * 1.0e-4F;
    b[index] = static_cast<float>(index % 13) * 1.0e-3F;
    c[index] = 1.0F + static_cast<float>(index % 7) * 1.0e-6F;
  }

  const std::size_t vl = __riscv_vsetvl_e32m2(kCount);
  volatile float sink = 0.0F;
  const auto start = Clock::now();
  for (std::size_t offset = 0; offset < kCount; offset += vl) {
    vfloat32m2_t acc0 = __riscv_vle32_v_f32m2(a.data() + offset, vl);
    vfloat32m2_t acc1 = acc0;
    vfloat32m2_t acc2 = acc0;
    vfloat32m2_t acc3 = acc0;
    const vfloat32m2_t vb = __riscv_vle32_v_f32m2(b.data() + offset, vl);
    const vfloat32m2_t vc = __riscv_vle32_v_f32m2(c.data() + offset, vl);
    for (int repetition = 0; repetition < repetitions; ++repetition) {
      acc0 = __riscv_vfmacc_vv_f32m2(acc0, vb, vc, vl);
      acc1 = __riscv_vfmacc_vv_f32m2(acc1, vb, vc, vl);
      acc2 = __riscv_vfmacc_vv_f32m2(acc2, vb, vc, vl);
      acc3 = __riscv_vfmacc_vv_f32m2(acc3, vb, vc, vl);
    }
    sink += static_cast<float>(
        reduce_f32(acc0, vl) + reduce_f32(acc1, vl) +
        reduce_f32(acc2, vl) + reduce_f32(acc3, vl));
  }
  const double elapsed = seconds_since(start);
  const double operations =
      static_cast<double>(kCount) * static_cast<double>(repetitions) * 8.0;
  std::printf("f32m2 vl=%zu updates=%.3f M/s flops=%.3f GFLOP/s sink=%.9g\n",
              vl, operations / elapsed / 1.0e6,
              operations / elapsed / 1.0e9,
              static_cast<double>(sink));
}

void bench_sequential_memory() {
  constexpr std::size_t kCount = 32U * 1024U * 1024U;
  std::vector<std::uint64_t> source(kCount, 0x9e3779b97f4a7c15ULL);
  std::vector<std::uint64_t> destination(kCount, 0);
  const auto start = Clock::now();
  std::memcpy(destination.data(), source.data(), kCount * sizeof(std::uint64_t));
  const double elapsed = seconds_since(start);
  volatile std::uint64_t sink = destination[kCount - 1];
  const double bytes = static_cast<double>(kCount * sizeof(std::uint64_t));
  std::printf("memcpy effective=%.3f GiB/s sink=%llu\n",
              bytes / elapsed / (1024.0 * 1024.0 * 1024.0),
              static_cast<unsigned long long>(sink));
}

}  // namespace

int main(int argc, char** argv) {
  int repetitions = 4096;
  if (argc == 2) repetitions = std::max(1, std::atoi(argv[1]));
  std::printf("vlenb=%lu\n", read_vlenb());
  bench_f64(repetitions);
  bench_f32(repetitions);
  bench_sequential_memory();
  return 0;
}
