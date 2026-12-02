#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <pthread.h>
#include <sched.h>
#include <thread>
#include <unistd.h>
#include <vector>

namespace {

struct ThreadInfo {
  int worker{-1};
  int register_result{-1};
  int affinity_result{-1};
  int cpu{-1};
  unsigned long vlenb{0};
  unsigned long long allowed{0};
};

unsigned long long read_cpu_mask() {
  cpu_set_t set;
  CPU_ZERO(&set);
  if (sched_getaffinity(0, sizeof(set), &set) != 0) return 0;
  unsigned long long mask = 0;
  for (int cpu = 0; cpu < CPU_SETSIZE; ++cpu) {
    if (CPU_ISSET(cpu, &set)) mask |= (1ULL << cpu);
  }
  return mask;
}

int register_current_thread_as_ai() {
  const int fd = open("/proc/set_ai_thread", O_WRONLY);
  if (fd < 0) return -errno;
  const char value = '0';
  const ssize_t written = write(fd, &value, 1);
  const int saved_errno = errno;
  close(fd);
  return written == 1 ? 0 : -saved_errno;
}

int set_current_affinity(int cpu) {
  cpu_set_t set;
  CPU_ZERO(&set);
  CPU_SET(cpu, &set);
  return pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
}

unsigned long read_vlenb() {
#if defined(__riscv)
  unsigned long value = 0;
  asm volatile("csrr %0, 0xc22" : "=r"(value));
  return value;
#else
  return 0;
#endif
}

ThreadInfo inspect(int worker, bool register_worker, int cpu) {
  ThreadInfo info;
  info.worker = worker;
  if (register_worker) info.register_result = register_current_thread_as_ai();
  if (cpu >= 0) info.affinity_result = set_current_affinity(cpu);
  info.cpu = sched_getcpu();
  info.vlenb = read_vlenb();
  info.allowed = read_cpu_mask();
  return info;
}

void print_info(const char* label, const ThreadInfo& info) {
  std::printf(
      "%s worker=%d register_rc=%d affinity_rc=%d cpu=%d vlenb=%lu "
      "allowed=0x%llx\n",
      label, info.worker, info.register_result, info.affinity_result, info.cpu,
      info.vlenb, info.allowed);
  std::fflush(stdout);
}

}  // namespace

int main(int argc, char** argv) {
  bool register_main = false;
  bool register_workers = false;
  int workers = 1;
  int worker_cpu_base = 8;
  for (int index = 1; index < argc; ++index) {
    if (std::strcmp(argv[index], "--register-main") == 0) {
      register_main = true;
    } else if (std::strcmp(argv[index], "--register-workers") == 0) {
      register_workers = true;
    } else if (std::strcmp(argv[index], "--workers") == 0 && index + 1 < argc) {
      workers = std::atoi(argv[++index]);
    } else if (std::strcmp(argv[index], "--worker-cpu-base") == 0 &&
               index + 1 < argc) {
      worker_cpu_base = std::atoi(argv[++index]);
    } else {
      std::fprintf(stderr, "unknown argument: %s\n", argv[index]);
      return 2;
    }
  }
  if (workers <= 0) {
    std::fprintf(stderr, "--workers must be positive\n");
    return 2;
  }

  ThreadInfo main_before{-1, -1, -1, -1, 0, 0};
  main_before.cpu = sched_getcpu();
  main_before.vlenb = read_vlenb();
  main_before.allowed = read_cpu_mask();
  print_info("before", main_before);

  if (register_main) {
    const int result = register_current_thread_as_ai();
    std::printf("main_register_rc=%d\n", result);
    std::fflush(stdout);
  }

  ThreadInfo main_after{-1, -1, -1, -1, 0, 0};
  main_after.cpu = sched_getcpu();
  main_after.vlenb = read_vlenb();
  main_after.allowed = read_cpu_mask();
  print_info("after", main_after);

  std::vector<ThreadInfo> results(static_cast<std::size_t>(workers));
  std::vector<std::thread> threads;
  threads.reserve(static_cast<std::size_t>(workers));
  for (int worker = 0; worker < workers; ++worker) {
    threads.emplace_back([&, worker] {
      results[static_cast<std::size_t>(worker)] =
          inspect(worker, register_workers, worker_cpu_base + worker);
    });
  }
  for (auto& thread : threads) thread.join();
  for (const auto& result : results) print_info("child", result);
  return 0;
}
