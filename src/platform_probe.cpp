#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <random>
#include <sstream>
#include <string>
#include <sys/statvfs.h>
#include <sys/sysinfo.h>
#include <sys/utsname.h>
#include <thread>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;

std::string read_first_line(const std::string& path) {
  std::ifstream input(path);
  std::string line;
  std::getline(input, line);
  return line;
}

std::string json_escape(const std::string& value) {
  std::ostringstream out;
  for (const unsigned char ch : value) {
    switch (ch) {
      case '"': out << "\\\""; break;
      case '\\': out << "\\\\"; break;
      case '\b': out << "\\b"; break;
      case '\f': out << "\\f"; break;
      case '\n': out << "\\n"; break;
      case '\r': out << "\\r"; break;
      case '\t': out << "\\t"; break;
      default:
        if (ch < 0x20) {
          out << "\\u" << std::hex << std::setw(4) << std::setfill('0')
              << static_cast<int>(ch) << std::dec;
        } else {
          out << ch;
        }
    }
  }
  return out.str();
}

std::string utc_timestamp() {
  const auto now = std::chrono::system_clock::now();
  const std::time_t raw = std::chrono::system_clock::to_time_t(now);
  std::tm tm{};
#if defined(_WIN32)
  gmtime_s(&tm, &raw);
#else
  gmtime_r(&raw, &tm);
#endif
  std::ostringstream out;
  out << std::put_time(&tm, "%Y-%m-%dT%H:%M:%SZ");
  return out.str();
}

std::string target_arch() {
#if defined(__riscv)
  return "riscv64";
#elif defined(__x86_64__) || defined(_M_X64)
  return "x86_64";
#elif defined(__aarch64__)
  return "aarch64";
#else
  return "unknown";
#endif
}

std::string compile_isa() {
#if defined(__riscv)
  std::ostringstream out;
  out << "rv" << __riscv_xlen;
  const auto add = [&out](bool enabled, const char* name) {
    if (enabled) out << '_' << name;
  };
  add(__riscv_atomic, "a");
#if defined(__riscv_flen)
  add(__riscv_flen >= 32, "f");
  add(__riscv_flen >= 64, "d");
#endif
  add(__riscv_compressed, "c");
#if defined(__riscv_v)
  out << "_v";
#endif
  return out.str();
#else
  return target_arch();
#endif
}

#if defined(__riscv_v)
__attribute__((noinline)) void rvv_copy(const float* source, float* destination,
                                        std::size_t count) {
  while (count > 0) {
    std::size_t vector_length = 0;
    asm volatile(
        "vsetvli %0, %1, e32, m1, ta, ma\n\t"
        "vle32.v v0, (%2)\n\t"
        "vse32.v v0, (%3)"
        : "=&r"(vector_length)
        : "r"(count), "r"(source), "r"(destination)
        : "memory");
    source += vector_length;
    destination += vector_length;
    count -= vector_length;
  }
}

int rvv_smoke_test() {
  constexpr std::size_t count = 1U << 18U;
  std::vector<float> source(count);
  std::vector<float> destination(count, 0.0F);
  for (std::size_t index = 0; index < count; ++index) {
    source[index] = static_cast<float>(index % 251U) * 0.25F;
  }
  rvv_copy(source.data(), destination.data(), count);
  for (std::size_t index = 0; index < count; ++index) {
    if (destination[index] != source[index]) return 2;
  }
  return 0;
}
#endif

std::string cpu_model() {
  std::ifstream input("/proc/cpuinfo");
  std::string line;
  while (std::getline(input, line)) {
    if (line.rfind("model name", 0) == 0 || line.rfind("uarch", 0) == 0 ||
        line.rfind("Processor", 0) == 0) {
      const auto colon = line.find(':');
      if (colon != std::string::npos) {
        std::string value = line.substr(colon + 1);
        value.erase(0, value.find_first_not_of(" \t"));
        return value;
      }
    }
  }
  return "unknown";
}

std::string kernel_isa() {
  std::ifstream input("/proc/cpuinfo");
  std::string line;
  while (std::getline(input, line)) {
    if (line.rfind("isa", 0) == 0) {
      const auto colon = line.find(':');
      if (colon != std::string::npos) {
        return line.substr(colon + 1);
      }
    }
  }
  return "unavailable";
}

double sequential_memory_gib_s() {
  constexpr std::size_t bytes = 16U * 1024U * 1024U;
  std::vector<std::uint64_t> data(bytes / sizeof(std::uint64_t));
  std::mt19937_64 random(0xC0FFEEULL);
  for (auto& value : data) value = random();

  volatile std::uint64_t sink = 0;
  constexpr int repetitions = 8;
  const auto start = Clock::now();
  for (int repeat = 0; repeat < repetitions; ++repeat) {
    std::uint64_t sum = 0;
    for (std::size_t i = 0; i < data.size(); i += 8) {
      sum += data[i];
      sum += data[i + 1];
      sum += data[i + 2];
      sum += data[i + 3];
      sum += data[i + 4];
      sum += data[i + 5];
      sum += data[i + 6];
      sum += data[i + 7];
    }
    sink = sink + sum;
  }
  const double seconds =
      std::chrono::duration<double>(Clock::now() - start).count();
  const double gib = static_cast<double>(bytes) * repetitions /
                     (1024.0 * 1024.0 * 1024.0);
  return gib / seconds;
}

double random_probe_mops() {
  constexpr std::size_t table_size = 1U << 22U;
  constexpr std::size_t accesses = 2U * 1000U * 1000U;
  std::vector<std::uint32_t> table(table_size);
  for (std::size_t i = 0; i < table.size(); ++i) {
    table[i] = static_cast<std::uint32_t>(i * 2654435761U);
  }

  std::uint32_t index = 1;
  volatile std::uint32_t sink = 0;
  const auto start = Clock::now();
  for (std::size_t i = 0; i < accesses; ++i) {
    index = (index + table[index & (table_size - 1)]) & (table_size - 1);
    sink = sink + index;
  }
  const double seconds =
      std::chrono::duration<double>(Clock::now() - start).count();
  return static_cast<double>(accesses) / seconds / 1.0e6;
}

struct Point {
  float x;
  float y;
  float z;
  float intensity;
};

double pointcloud_proxy_fps() {
  constexpr std::size_t point_count = 50000;
  constexpr int repetitions = 4;
  std::vector<Point> points(point_count);
  std::mt19937 random(42);
  std::uniform_real_distribution<float> distribution(-30.0F, 30.0F);
  for (auto& point : points) {
    point = {distribution(random), distribution(random), distribution(random),
             distribution(random)};
  }

  const auto start = Clock::now();
  volatile double sink = 0.0;
  for (int repeat = 0; repeat < repetitions; ++repeat) {
    double weight = 0.0;
    for (const auto& point : points) {
      const auto x = static_cast<std::int32_t>(std::floor((point.x + 30.0F) / 2.0F));
      const auto y = static_cast<std::int32_t>(std::floor((point.y + 30.0F) / 2.0F));
      const auto z = static_cast<std::int32_t>(std::floor((point.z + 30.0F) / 2.0F));
      const std::uint32_t hash = static_cast<std::uint32_t>(x * 73856093) ^
                                 static_cast<std::uint32_t>(y * 19349663) ^
                                 static_cast<std::uint32_t>(z * 83492791);
      weight += static_cast<double>(hash & 0xFFFFU) * point.intensity;
    }
    sink = sink + weight;
  }
  const double seconds =
      std::chrono::duration<double>(Clock::now() - start).count();
  return repetitions / seconds;
}

}  // namespace

int main(int argc, char** argv) {
#if defined(__riscv_v)
  for (int index = 1; index < argc; ++index) {
    if (std::string(argv[index]) == "--rvv") {
      const int result = rvv_smoke_test();
      std::cout << "{\"rvv_execution\": \""
                << (result == 0 ? "PASS" : "FAIL") << "\"}\n";
      return result;
    }
  }
#endif
  const bool quick = argc > 1 && std::string(argv[1]) == "--quick";

  utsname system_info{};
  uname(&system_info);
  struct sysinfo memory_info {};
  sysinfo(&memory_info);
  struct statvfs disk_info {};
  statvfs(std::filesystem::current_path().c_str(), &disk_info);

  const double total_ram_gib =
      static_cast<double>(memory_info.totalram) * memory_info.mem_unit /
      (1024.0 * 1024.0 * 1024.0);
  const double free_disk_gib =
      static_cast<double>(disk_info.f_bavail) * disk_info.f_frsize /
      (1024.0 * 1024.0 * 1024.0);

  double memory_bandwidth = 0.0;
  double random_mops = 0.0;
  double pointcloud_fps = 0.0;
  if (!quick) {
    memory_bandwidth = sequential_memory_gib_s();
    random_mops = random_probe_mops();
    pointcloud_fps = pointcloud_proxy_fps();
  }

  std::cout << std::fixed << std::setprecision(3);
  std::cout << "{\n";
  std::cout << "  \"timestamp_utc\": \"" << utc_timestamp() << "\",\n";
  std::cout << "  \"hostname\": \"" << json_escape(system_info.nodename) << "\",\n";
  std::cout << "  \"os\": \"" << json_escape(system_info.sysname) << " "
            << json_escape(system_info.release) << "\",\n";
  std::cout << "  \"machine\": \"" << json_escape(system_info.machine) << "\",\n";
  std::cout << "  \"architecture\": \"" << target_arch() << "\",\n";
  std::cout << "  \"compile_isa\": \"" << compile_isa() << "\",\n";
  std::cout << "  \"kernel_isa\": \"" << json_escape(kernel_isa()) << "\",\n";
  std::cout << "  \"cpu_model\": \"" << json_escape(cpu_model()) << "\",\n";
  std::cout << "  \"hardware_threads\": " << std::thread::hardware_concurrency() << ",\n";
  std::cout << "  \"pointer_bits\": " << sizeof(void*) * 8 << ",\n";
  std::cout << "  \"total_ram_gib\": " << total_ram_gib << ",\n";
  std::cout << "  \"free_disk_gib_at_cwd\": " << free_disk_gib << ",\n";
  std::cout << "  \"quick_mode\": " << (quick ? "true" : "false") << ",\n";
  std::cout << "  \"benchmarks\": {\n";
  std::cout << "    \"sequential_memory_gib_s\": " << memory_bandwidth << ",\n";
  std::cout << "    \"dependent_random_access_mops\": " << random_mops << ",\n";
  std::cout << "    \"pointcloud_proxy_fps\": " << pointcloud_fps << "\n";
  std::cout << "  }\n";
  std::cout << "}\n";
  return 0;
}

