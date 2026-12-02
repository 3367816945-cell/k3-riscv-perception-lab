#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <mutex>
#include <thread>
#include <vector>

#include "livox_lidar_api.h"
#include "livox_lidar_def.h"

namespace {

struct Point {
  float x;
  float y;
  float z;
  float intensity;
};

std::mutex cloud_mutex;
std::vector<Point> cloud;
std::chrono::steady_clock::time_point capture_start;
std::chrono::steady_clock::time_point capture_end;
int capture_seconds = 2;
bool capture_started = false;

void control_callback(livox_status, std::uint32_t, LivoxLidarAsyncControlResponse*,
                      void*) {}

void point_cloud_callback(std::uint32_t, std::uint8_t,
                          LivoxLidarEthernetPacket* packet, void*) {
  if (packet == nullptr) return;
  std::lock_guard<std::mutex> lock(cloud_mutex);
  const auto now = std::chrono::steady_clock::now();
  if (!capture_started) {
    capture_started = true;
    capture_start = now;
    capture_end = now + std::chrono::seconds(capture_seconds);
  }
  if (now >= capture_end) return;

  if (packet->data_type == kLivoxLidarCartesianCoordinateHighData) {
    const auto* raw =
        reinterpret_cast<const LivoxLidarCartesianHighRawPoint*>(packet->data);
    for (std::uint32_t index = 0; index < packet->dot_num; ++index) {
      cloud.push_back({raw[index].x / 1000.0F, raw[index].y / 1000.0F,
                       raw[index].z / 1000.0F,
                       static_cast<float>(raw[index].reflectivity)});
    }
  } else if (packet->data_type == kLivoxLidarDoubleEchoData) {
    const auto* raw =
        reinterpret_cast<const LivoxLidarDoubleEchoRawPoint*>(packet->data);
    for (std::uint32_t index = 0; index < packet->dot_num; ++index) {
      cloud.push_back({raw[index].x1 / 1000.0F, raw[index].y1 / 1000.0F,
                       raw[index].z1 / 1000.0F,
                       static_cast<float>(raw[index].reflectivity1)});
    }
  }
}

void info_change_callback(std::uint32_t handle, const LivoxLidarInfo* info,
                          void*) {
  if (info == nullptr) return;
  std::printf("CAPTURE_LIDAR sn=%s\n", info->sn);
  std::fflush(stdout);
  SetLivoxLidarWorkMode(handle, kLivoxLidarNormal, control_callback, nullptr);
  SetLivoxLidarPclDataType(handle, kLivoxLidarCartesianCoordinateHighData,
                           control_callback, nullptr);
  SetLivoxLidarEscMode(handle, kLivoxEscSpeedNormal, control_callback, nullptr);
  SetLivoxLidarPclFreqMod(handle, kLivoxLidarPclFreq100k, control_callback,
                          nullptr);
}

void write_pcd(const std::string& path) {
  std::ofstream output(path, std::ios::binary);
  if (!output) throw std::runtime_error("could not open output PCD");
  output << "# .PCD v0.7 - Point Cloud Data file format\n"
            "VERSION 0.7\n"
            "FIELDS x y z intensity\n"
            "SIZE 4 4 4 4\n"
            "TYPE F F F F\n"
            "COUNT 1 1 1 1\n"
            "WIDTH "
         << cloud.size()
         << "\nHEIGHT 1\n"
            "VIEWPOINT 0 0 0 1 0 0 0\n"
            "POINTS "
         << cloud.size()
         << "\nDATA binary\n";
  output.write(reinterpret_cast<const char*>(cloud.data()),
               static_cast<std::streamsize>(cloud.size() * sizeof(Point)));
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 3) {
    std::fprintf(stderr, "usage: %s CONFIG OUTPUT.pcd [SECONDS]\n", argv[0]);
    return 2;
  }
  capture_seconds = argc > 3 ? std::atoi(argv[3]) : 2;
  if (capture_seconds <= 0) return 2;

  if (!LivoxLidarSdkInit(argv[1])) {
    std::fprintf(stderr, "LivoxLidarSdkInit failed\n");
    LivoxLidarSdkUninit();
    return 3;
  }
  SetLivoxLidarPointCloudCallBack(point_cloud_callback, nullptr);
  SetLivoxLidarInfoChangeCallback(info_change_callback, nullptr);

  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(capture_seconds + 8);
  while (std::chrono::steady_clock::now() < deadline) {
    {
      std::lock_guard<std::mutex> lock(cloud_mutex);
      if (capture_started && std::chrono::steady_clock::now() >= capture_end) break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }

  LivoxLidarSdkUninit();
  std::lock_guard<std::mutex> lock(cloud_mutex);
  if (cloud.empty()) {
    std::fprintf(stderr, "no point cloud received\n");
    return 4;
  }
  write_pcd(argv[2]);
  std::printf("CAPTURE_PCD points=%zu file=%s\n", cloud.size(), argv[2]);
  return 0;
}

