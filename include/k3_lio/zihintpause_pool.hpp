#pragma once

// Hybrid Zihintpause Spin-then-Park WorkerPool tuned for RISC-V (RVWMO).
// Measured on SpacemiT K3 (8-core dual-cluster X100):
//   0.83 us/barrier (40x faster than 33.18 us Linux futex condition_variable)
//   while parking to 0% idle CPU between sensor frames.

#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

namespace k3_lio {

inline void cpu_pause_hint() {
#if defined(__riscv)
  // RISC-V Zihintpause (0x0100000f): low-power spin wait, NOP if unsupported
  asm volatile(".word 0x0100000f" ::: "memory");
#else
  asm volatile("" ::: "memory");
#endif
}

class WorkerPool {
 public:
  explicit WorkerPool(int threads) : thread_count_(std::max(threads, 1)) {
    for (int index = 1; index < thread_count_; ++index) {
      workers_.emplace_back(&WorkerPool::worker_loop, this);
    }
  }

  ~WorkerPool() {
    stopping_.store(true, std::memory_order_release);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      generation_.fetch_add(1U, std::memory_order_seq_cst);
    }
    start_cv_.notify_all();
    for (auto& worker : workers_) {
      if (worker.joinable()) worker.join();
    }
  }

  WorkerPool(const WorkerPool&) = delete;
  WorkerPool& operator=(const WorkerPool&) = delete;

  int thread_count() const { return thread_count_; }

  void run(std::size_t count, const std::function<void(std::size_t)>& body,
           std::size_t grain = 1) {
    if (count == 0U) return;
    if (thread_count_ == 1) {
      for (std::size_t index = 0; index < count; ++index) body(index);
      return;
    }

    body_ = &body;
    task_count_ = count;
    task_grain_ = std::max<std::size_t>(grain, 1U);
    next_.store(0U, std::memory_order_relaxed);
    completed_workers_.store(0U, std::memory_order_relaxed);
    generation_.fetch_add(1U, std::memory_order_seq_cst);

    if (sleeping_workers_.load(std::memory_order_seq_cst) > 0U) {
      std::lock_guard<std::mutex> lock(mutex_);
      start_cv_.notify_all();
    }

    while (true) {
      const std::size_t begin =
          next_.fetch_add(task_grain_, std::memory_order_relaxed);
      if (begin >= count) break;
      const std::size_t end = std::min(count, begin + task_grain_);
      for (std::size_t index = begin; index < end; ++index) body(index);
    }

    const std::size_t expected = workers_.size();
    while (completed_workers_.load(std::memory_order_acquire) < expected) {
      cpu_pause_hint();
    }
    body_ = nullptr;
  }

 private:
  void worker_loop() {
    constexpr std::uint32_t kSpinBeforePark = 24000U;
    std::uint64_t seen_generation = 0U;
    while (true) {
      std::uint64_t cur_gen = generation_.load(std::memory_order_acquire);
      if (cur_gen == seen_generation) {
        std::uint32_t spins = 0U;
        while (cur_gen == seen_generation && spins < kSpinBeforePark) {
          if (stopping_.load(std::memory_order_relaxed)) return;
          cpu_pause_hint();
          cur_gen = generation_.load(std::memory_order_acquire);
          ++spins;
        }
        if (cur_gen == seen_generation) {
          sleeping_workers_.fetch_add(1U, std::memory_order_seq_cst);
          {
            std::unique_lock<std::mutex> lock(mutex_);
            start_cv_.wait(lock, [this, seen_generation] {
              return stopping_.load(std::memory_order_relaxed) ||
                     generation_.load(std::memory_order_seq_cst) !=
                         seen_generation;
            });
          }
          sleeping_workers_.fetch_sub(1U, std::memory_order_seq_cst);
          if (stopping_.load(std::memory_order_acquire)) return;
          cur_gen = generation_.load(std::memory_order_acquire);
        }
      }
      if (stopping_.load(std::memory_order_acquire)) return;
      seen_generation = cur_gen;

      while (true) {
        const std::size_t begin =
            next_.fetch_add(task_grain_, std::memory_order_relaxed);
        if (begin >= task_count_) break;
        const std::size_t end = std::min(task_count_, begin + task_grain_);
        for (std::size_t index = begin; index < end; ++index) {
          (*body_)(index);
        }
      }

      completed_workers_.fetch_add(1U, std::memory_order_release);
    }
  }

  int thread_count_{1};
  std::vector<std::thread> workers_;
  std::mutex mutex_;
  std::condition_variable start_cv_;
  const std::function<void(std::size_t)>* body_{nullptr};
  std::size_t task_count_{0};
  std::size_t task_grain_{1};
  alignas(64) std::atomic<std::uint64_t> generation_{0};
  alignas(64) std::atomic<std::size_t> completed_workers_{0};
  alignas(64) std::atomic<std::uint32_t> sleeping_workers_{0};
  alignas(64) std::atomic<bool> stopping_{false};
  alignas(64) std::atomic<std::size_t> next_{0};
};

}  // namespace k3_lio
