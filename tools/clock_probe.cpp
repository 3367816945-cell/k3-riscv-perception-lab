#include <chrono>
#include <cstdint>
#include <cstdio>
#include <thread>
#include <time.h>

std::uint64_t read_clock(clockid_t clock_id) {
  timespec value{};
  if (clock_gettime(clock_id, &value) != 0) return 0;
  return static_cast<std::uint64_t>(value.tv_sec) * 1000000000ULL +
         static_cast<std::uint64_t>(value.tv_nsec);
}

void report(const char* label, clockid_t clock_id) {
  const auto start = read_clock(clock_id);
  std::this_thread::sleep_for(std::chrono::milliseconds(1000));
  const auto end = read_clock(clock_id);
  std::printf("%s_sleep_1s=%llu_ns\n", label,
              static_cast<unsigned long long>(end - start));
}

int main() {
  const auto start_real = read_clock(CLOCK_REALTIME);
  const auto start_mono = read_clock(CLOCK_MONOTONIC);
  const auto start_raw = read_clock(CLOCK_MONOTONIC_RAW);
  const auto start_steady = read_clock(CLOCK_MONOTONIC);
  report("realtime", CLOCK_REALTIME);
  report("monotonic", CLOCK_MONOTONIC);
  report("monotonic_raw", CLOCK_MONOTONIC_RAW);
  const auto steady_start = std::chrono::steady_clock::now();
  std::this_thread::sleep_for(std::chrono::milliseconds(1000));
  const auto steady_end = std::chrono::steady_clock::now();
  std::printf(
      "steady_clock_sleep_1s=%lld_ns\n",
      static_cast<long long>(
          std::chrono::duration_cast<std::chrono::nanoseconds>(steady_end -
                                                               steady_start)
              .count()));
  const auto end_real = read_clock(CLOCK_REALTIME);
  const auto end_mono = read_clock(CLOCK_MONOTONIC);
  const auto end_raw = read_clock(CLOCK_MONOTONIC_RAW);
  std::printf("total_realtime=%llu_ns\n",
              static_cast<unsigned long long>(end_real - start_real));
  std::printf("total_monotonic=%llu_ns\n",
              static_cast<unsigned long long>(end_mono - start_mono));
  std::printf("total_monotonic_raw=%llu_ns\n",
              static_cast<unsigned long long>(end_raw - start_raw));
  (void)start_steady;
  return 0;
}
