#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <thread>

#include "livox_lidar_api.h"
#include "livox_lidar_def.h"

namespace {

std::atomic<std::uint64_t> point_packets{0};
std::atomic<std::uint64_t> point_samples{0};
std::atomic<std::uint64_t> point_bytes{0};
std::atomic<std::uint64_t> imu_packets{0};
std::atomic<std::uint64_t> imu_samples{0};

void work_mode_callback(livox_status, std::uint32_t, LivoxLidarAsyncControlResponse*,
                        void*) {}
void pcl_type_callback(livox_status, std::uint32_t, LivoxLidarAsyncControlResponse*,
                       void*) {}
void esc_mode_callback(livox_status, std::uint32_t, LivoxLidarAsyncControlResponse*,
                       void*) {}
void pcl_freq_callback(livox_status, std::uint32_t, LivoxLidarAsyncControlResponse*,
                       void*) {}
void time_filter_callback(livox_status, std::uint32_t,
                          LivoxLidarAsyncControlResponse*, void*) {}

void point_cloud_callback(std::uint32_t, std::uint8_t,
                          LivoxLidarEthernetPacket* packet, void*) {
  if (packet == nullptr) return;
  point_packets.fetch_add(1, std::memory_order_relaxed);
  point_samples.fetch_add(packet->dot_num, std::memory_order_relaxed);
  point_bytes.fetch_add(packet->length, std::memory_order_relaxed);
}

void imu_callback(std::uint32_t, std::uint8_t, LivoxLidarEthernetPacket* packet,
                  void*) {
  if (packet == nullptr) return;
  imu_packets.fetch_add(1, std::memory_order_relaxed);
  imu_samples.fetch_add(packet->dot_num, std::memory_order_relaxed);
}

void info_change_callback(std::uint32_t handle, const LivoxLidarInfo* info,
                          void*) {
  if (info == nullptr) return;
  std::printf("LIDAR sn=%s handle=%u\n", info->sn, handle);
  std::fflush(stdout);
  SetLivoxLidarWorkMode(handle, kLivoxLidarNormal, work_mode_callback, nullptr);
  SetLivoxLidarPclDataType(handle, kLivoxLidarDoubleEchoData, pcl_type_callback,
                           nullptr);
  SetLivoxLidarEscMode(handle, kLivoxEscSpeedNormal, esc_mode_callback, nullptr);
  SetLivoxLidarPclFreqMod(handle, kLivoxLidarPclFreq100k, pcl_freq_callback,
                          nullptr);
  SetLivoxLidarTimeFilterMode(handle, kLivoxLidarTimeFilterSpec,
                              time_filter_callback, nullptr);
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::fprintf(stderr, "usage: %s CONFIG [SECONDS]\n", argv[0]);
    return 2;
  }
  const int seconds = argc > 2 ? std::atoi(argv[2]) : 20;
  if (seconds <= 0) return 2;

  if (!LivoxLidarSdkInit(argv[1])) {
    std::fprintf(stderr, "LivoxLidarSdkInit failed\n");
    LivoxLidarSdkUninit();
    return 3;
  }
  SetLivoxLidarPointCloudCallBack(point_cloud_callback, nullptr);
  SetLivoxLidarImuDataCallback(imu_callback, nullptr);
  SetLivoxLidarInfoChangeCallback(info_change_callback, nullptr);

  std::uint64_t previous_points = 0;
  std::uint64_t previous_imu = 0;
  for (int second = 0; second < seconds; ++second) {
    std::this_thread::sleep_for(std::chrono::seconds(1));
    const std::uint64_t points =
        point_samples.load(std::memory_order_relaxed);
    const std::uint64_t imu = imu_samples.load(std::memory_order_relaxed);
    std::printf(
        "SECOND=%d point_packets=%llu point_samples=%llu point_rate=%llu "
        "imu_packets=%llu imu_samples=%llu imu_rate=%llu\n",
        second + 1,
        static_cast<unsigned long long>(
            point_packets.load(std::memory_order_relaxed)),
        static_cast<unsigned long long>(points),
        static_cast<unsigned long long>(points - previous_points),
        static_cast<unsigned long long>(
            imu_packets.load(std::memory_order_relaxed)),
        static_cast<unsigned long long>(imu),
        static_cast<unsigned long long>(imu - previous_imu));
    std::fflush(stdout);
    previous_points = points;
    previous_imu = imu;
  }

  LivoxLidarSdkUninit();
  const std::uint64_t total_points =
      point_samples.load(std::memory_order_relaxed);
  const std::uint64_t total_imu = imu_samples.load(std::memory_order_relaxed);
  std::printf(
      "SUMMARY point_packets=%llu point_samples=%llu point_bytes=%llu "
      "imu_packets=%llu imu_samples=%llu seconds=%d\n",
      static_cast<unsigned long long>(
          point_packets.load(std::memory_order_relaxed)),
      static_cast<unsigned long long>(total_points),
      static_cast<unsigned long long>(point_bytes.load(std::memory_order_relaxed)),
      static_cast<unsigned long long>(
          imu_packets.load(std::memory_order_relaxed)),
      static_cast<unsigned long long>(total_imu), seconds);
  return total_points > 0 ? 0 : 4;
}

