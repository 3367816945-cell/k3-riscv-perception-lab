#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "livox_lidar_api.h"
#include "livox_lidar_def.h"
#include "livox_record_format.h"

namespace {

using Clock = std::chrono::steady_clock;
using Record = livox_record::PacketRecordHeader;

constexpr std::uint32_t kLivoxPacketHeaderBytes = 36U;
constexpr std::size_t kMaxPayloadBytes = 4096U;
constexpr std::size_t kMaxRecordBytes =
    sizeof(Record) + kMaxPayloadBytes;

std::string utc_timestamp(std::int64_t unix_ns) {
  const auto seconds =
      std::chrono::seconds(unix_ns / 1000000000LL);
  const std::time_t raw = static_cast<std::time_t>(seconds.count());
  std::tm tm{};
#if defined(_WIN32)
  gmtime_s(&tm, &raw);
#else
  gmtime_r(&raw, &tm);
#endif
  std::ostringstream output;
  output << std::put_time(&tm, "%Y-%m-%dT%H:%M:%SZ");
  return output.str();
}

std::string json_escape(const std::string& value) {
  std::ostringstream output;
  for (const unsigned char ch : value) {
    switch (ch) {
      case '"':
        output << "\\\"";
        break;
      case '\\':
        output << "\\\\";
        break;
      case '\n':
        output << "\\n";
        break;
      case '\r':
        output << "\\r";
        break;
      case '\t':
        output << "\\t";
        break;
      default:
        output << ch;
        break;
    }
  }
  return output.str();
}

std::uint32_t expected_payload_size(std::uint8_t data_type,
                                    std::uint16_t dot_num) {
  switch (data_type) {
    case kLivoxLidarImuData:
      return static_cast<std::uint32_t>(sizeof(LivoxLidarImuRawPoint)) *
             std::max<std::uint16_t>(dot_num, static_cast<std::uint16_t>(1U));
    case kLivoxLidarCartesianCoordinateHighData:
      return static_cast<std::uint32_t>(
                 sizeof(LivoxLidarCartesianHighRawPoint)) *
             dot_num;
    case kLivoxLidarCartesianCoordinateLowData:
      return static_cast<std::uint32_t>(
                 sizeof(LivoxLidarCartesianLowRawPoint)) *
             dot_num;
    case kLivoxLidarSphericalCoordinateData:
      return static_cast<std::uint32_t>(sizeof(LivoxLidarSpherPoint)) *
             dot_num;
    case kLivoxLidarDoubleEchoData:
      return static_cast<std::uint32_t>(sizeof(LivoxLidarDoubleEchoRawPoint)) *
             dot_num;
    default:
      return 0;
  }
}

struct StreamCounters {
  std::uint64_t packets{0};
  std::uint64_t samples{0};
  std::uint64_t payload_bytes{0};
  std::uint64_t hardware_timestamps{0};
  std::uint64_t payload_mismatches{0};
  std::uint64_t dropped_packets{0};
  std::uint64_t first_sensor_ns{0};
  std::uint64_t last_sensor_ns{0};
  std::uint64_t first_receive_steady_ns{0};
  std::uint64_t last_receive_steady_ns{0};
  std::uint64_t timestamp_regressions{0};
  std::uint64_t max_receive_gap_ns{0};
  std::uint64_t max_receive_gap_previous_ns{0};
  std::uint64_t max_receive_gap_current_ns{0};
};

struct LidarInfo {
  std::uint32_t handle{0};
  std::uint8_t dev_type{0};
  std::string serial;
  std::string ip;
};

class AsyncStreamWriter {
 public:
  AsyncStreamWriter(std::filesystem::path path, std::uint64_t start_unix_ns,
                    std::uint64_t start_steady_ns, std::size_t capacity)
      : path_(std::move(path)),
        start_unix_ns_(start_unix_ns),
        start_steady_ns_(start_steady_ns),
        slots_(capacity) {}

  ~AsyncStreamWriter() { Stop(); }

  bool Open() {
    file_ = std::fopen(path_.string().c_str(), "wb");
    if (file_ == nullptr) {
      std::cerr << "could not open " << path_ << '\n';
      return false;
    }
    std::setvbuf(file_, nullptr, _IOFBF, 8U * 1024U * 1024U);

    livox_record::StreamHeader header{};
    std::memcpy(header.magic, livox_record::kStreamMagic,
                sizeof(header.magic));
    header.version = livox_record::kFormatVersion;
    header.header_size = sizeof(header);
    header.start_unix_ns = start_unix_ns_;
    header.start_steady_ns = start_steady_ns_;
    if (std::fwrite(&header, sizeof(header), 1, file_) != 1U) {
      std::cerr << "could not write " << path_ << " header\n";
      return false;
    }
    writer_ = std::thread(&AsyncStreamWriter::WriterLoop, this);
    return true;
  }

  bool Enqueue(const Record& header, const std::uint8_t* payload) {
    const std::size_t record_bytes =
        sizeof(header) + static_cast<std::size_t>(header.payload_size);
    if (record_bytes > kMaxRecordBytes) return false;

    bool notify = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (count_ == slots_.size()) return false;
      auto& slot = slots_[tail_];
      std::memcpy(slot.data.data(), &header, sizeof(header));
      if (header.payload_size != 0U) {
        std::memcpy(slot.data.data() + sizeof(header), payload,
                    header.payload_size);
      }
      slot.size = static_cast<std::uint32_t>(record_bytes);
      tail_ = (tail_ + 1U) % slots_.size();
      ++count_;
      notify = count_ == 1U;
    }
    if (notify) ready_.notify_one();
    return true;
  }

  void Stop() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopping_ = true;
    }
    ready_.notify_all();
    if (writer_.joinable()) writer_.join();

    if (file_ != nullptr) {
      std::fflush(file_);
      const auto offset =
          static_cast<long>(offsetof(livox_record::StreamHeader, record_count));
      if (std::fseek(file_, offset, SEEK_SET) == 0) {
        std::fwrite(&written_records_, sizeof(written_records_), 1U, file_);
      } else {
        write_error_ = true;
      }
      if (std::fclose(file_) != 0) write_error_ = true;
      file_ = nullptr;
    }
  }

  std::uint64_t written_records() const { return written_records_; }
  bool write_error() const { return write_error_; }
  std::size_t capacity() const { return slots_.size(); }

 private:
  struct Slot {
    std::array<char, kMaxRecordBytes> data{};
    std::uint32_t size{0};
  };

  void WriterLoop() {
    std::array<char, kMaxRecordBytes> record_buffer{};
    while (true) {
      std::uint32_t record_bytes = 0;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        ready_.wait(lock, [this] { return stopping_ || count_ != 0U; });
        if (count_ == 0U && stopping_) break;
        const auto& slot = slots_[head_];
        record_bytes = slot.size;
        std::memcpy(record_buffer.data(), slot.data.data(), record_bytes);
        head_ = (head_ + 1U) % slots_.size();
        --count_;
      }

      if (record_bytes == 0U) continue;
      if (!write_error_ &&
          std::fwrite(record_buffer.data(), 1U, record_bytes, file_) !=
              record_bytes) {
        write_error_ = true;
      } else if (!write_error_) {
        ++written_records_;
      }
    }
  }

  std::filesystem::path path_;
  std::uint64_t start_unix_ns_{0};
  std::uint64_t start_steady_ns_{0};
  FILE* file_{nullptr};
  std::vector<Slot> slots_;
  std::size_t head_{0};
  std::size_t tail_{0};
  std::size_t count_{0};
  std::uint32_t written_records_{0};
  bool stopping_{false};
  bool write_error_{false};
  std::mutex mutex_;
  std::condition_variable ready_;
  std::thread writer_;
};

class Recorder {
 public:
  Recorder(std::filesystem::path output_dir, std::string config_path,
           std::string clock_contract_path)
      : output_dir_(std::move(output_dir)),
        config_path_(std::move(config_path)),
        clock_contract_path_(std::move(clock_contract_path)) {}

  bool Open() {
    std::error_code error;
    std::filesystem::create_directories(output_dir_, error);
    if (error) {
      std::cerr << "create output directory failed: " << error.message()
                << '\n';
      return false;
    }

    start_unix_ns_ = unix_now_ns();
    start_steady_ns_ = steady_now_ns();
    points_ = std::make_unique<AsyncStreamWriter>(
        output_dir_ / "points.bin", start_unix_ns_, start_steady_ns_, 16384U);
    imu_ = std::make_unique<AsyncStreamWriter>(
        output_dir_ / "imu.bin", start_unix_ns_, start_steady_ns_, 4096U);
    if (!points_->Open() || !imu_->Open()) return false;

    if (!config_path_.empty()) {
      std::filesystem::copy_file(
          config_path_, output_dir_ / "config.json",
          std::filesystem::copy_options::overwrite_existing, error);
      if (error) {
        std::cerr << "copy config failed: " << error.message() << '\n';
      }
    }
    if (!clock_contract_path_.empty()) {
      std::filesystem::copy_file(
          clock_contract_path_, output_dir_ / "sensor_clock_contract.json",
          std::filesystem::copy_options::overwrite_existing, error);
      if (error) {
        std::cerr << "copy sensor clock contract failed: "
                  << error.message() << '\n';
        return false;
      }
    }
    return true;
  }

  void OnInfo(std::uint32_t handle, const LivoxLidarInfo* info) {
    if (info == nullptr) return;
    {
      std::lock_guard<std::mutex> lock(info_mutex_);
      bool found = false;
      for (auto& item : lidars_) {
        if (item.handle == handle) {
          item.dev_type = info->dev_type;
          item.serial = info->sn;
          item.ip = info->lidar_ip;
          found = true;
          break;
        }
      }
      if (!found) {
        lidars_.push_back(
            {handle, info->dev_type, std::string(info->sn),
             std::string(info->lidar_ip)});
      }
    }
    std::cerr << "lidar handle=" << handle << " sn=" << info->sn
              << " ip=" << info->lidar_ip << '\n';
  }

  void OnPacket(std::uint32_t handle, std::uint8_t dev_type,
                LivoxLidarEthernetPacket* packet) {
    if (packet == nullptr) return;

    const auto receive_unix_ns = unix_now_ns();
    const auto receive_steady_ns = steady_now_ns();
    const bool is_imu = packet->data_type == kLivoxLidarImuData;
    auto& mutex = is_imu ? imu_mutex_ : point_mutex_;
    auto& writer = is_imu ? *imu_ : *points_;
    auto& counters = is_imu ? imu_counters_ : point_counters_;

    std::uint64_t sensor_timestamp_ns = receive_steady_ns;
    if (packet->time_type != 0) {
      std::memcpy(&sensor_timestamp_ns, packet->timestamp,
                  sizeof(packet->timestamp));
    }

    std::uint32_t payload_size =
        packet->length > kLivoxPacketHeaderBytes
            ? static_cast<std::uint32_t>(packet->length -
                                         kLivoxPacketHeaderBytes)
            : 0U;
    const std::uint32_t expected =
        expected_payload_size(packet->data_type, packet->dot_num);
    std::uint8_t flags = 0U;

    Record header{};
    std::memcpy(header.magic, livox_record::kRecordMagic, sizeof(header.magic));
    header.version = livox_record::kRecordVersion;
    header.header_size = sizeof(Record);
    header.record_bytes = sizeof(Record) + payload_size;
    header.handle = handle;
    header.dev_type = dev_type;
    header.packet_version = packet->version;
    header.data_type = packet->data_type;
    header.time_type = packet->time_type;
    header.frame_count = packet->frame_cnt;
    header.dot_num = packet->dot_num;
    header.udp_count = packet->udp_cnt;
    header.time_interval = packet->time_interval;
    header.packet_length = packet->length;
    header.crc32 = packet->crc32;
    header.payload_size = payload_size;
    header.sensor_timestamp_ns = sensor_timestamp_ns;
    header.receive_steady_ns = receive_steady_ns;
    header.receive_unix_ns = receive_unix_ns;

    std::lock_guard<std::mutex> lock(mutex);
    if (packet->time_type != 0) {
      flags |= livox_record::kFlagHardwareTimestamp;
      ++counters.hardware_timestamps;
    }
    if (expected != 0U && payload_size != expected) {
      flags |= livox_record::kFlagPayloadLengthMismatch;
      ++counters.payload_mismatches;
    }
    if (payload_size == 0U && expected != 0U) payload_size = expected;
    header.payload_size = payload_size;
    header.record_bytes = sizeof(Record) + payload_size;
    header.flags = flags;

    ++counters.packets;
    counters.samples += packet->dot_num;
    counters.payload_bytes += payload_size;
    if (!writer.Enqueue(header, packet->data)) {
      ++counters.dropped_packets;
    }
    if (counters.first_receive_steady_ns == 0U) {
      counters.first_receive_steady_ns = receive_steady_ns;
      counters.first_sensor_ns = sensor_timestamp_ns;
    } else {
      const auto gap = receive_steady_ns - counters.last_receive_steady_ns;
      if (gap > counters.max_receive_gap_ns) {
        counters.max_receive_gap_ns = gap;
        counters.max_receive_gap_previous_ns =
            counters.last_receive_steady_ns;
        counters.max_receive_gap_current_ns = receive_steady_ns;
      }
      if (sensor_timestamp_ns < counters.last_sensor_ns) {
        ++counters.timestamp_regressions;
      }
    }
    counters.last_receive_steady_ns = receive_steady_ns;
    counters.last_sensor_ns = sensor_timestamp_ns;
  }

  int Finish(int requested_seconds) {
    points_->Stop();
    imu_->Stop();
    const auto end_unix_ns = unix_now_ns();
    const auto end_steady_ns = steady_now_ns();

    std::ofstream summary(output_dir_ / "summary.json");
    if (!summary) {
      std::cerr << "could not write summary.json\n";
      return 5;
    }
    summary << "{\n"
            << "  \"schema\": \"livox-record-v1\",\n"
            << "  \"created_utc\": \"" << utc_timestamp(start_unix_ns_)
            << "\",\n"
            << "  \"requested_seconds\": " << requested_seconds << ",\n"
            << "  \"actual_seconds\": "
            << static_cast<double>(end_steady_ns - start_steady_ns_) / 1.0e9
            << ",\n"
            << "  \"start_unix_ns\": " << start_unix_ns_ << ",\n"
            << "  \"end_unix_ns\": " << end_unix_ns << ",\n"
            << "  \"start_steady_ns\": " << start_steady_ns_ << ",\n"
            << "  \"end_steady_ns\": " << end_steady_ns << ",\n"
            << "  \"config_source\": \""
            << json_escape(config_path_) << "\",\n"
            << "  \"clock_contract_source\": \""
            << json_escape(clock_contract_path_) << "\",\n"
            << "  \"points\": ";
    WriteCounters(summary, point_counters_, *points_);
    summary << ",\n  \"imu\": ";
    WriteCounters(summary, imu_counters_, *imu_);
    summary << ",\n  \"lidars\": [";
    {
      std::lock_guard<std::mutex> lock(info_mutex_);
      for (std::size_t index = 0; index < lidars_.size(); ++index) {
        const auto& lidar = lidars_[index];
        if (index != 0U) summary << ", ";
        summary << "{\"handle\": " << lidar.handle
                << ", \"dev_type\": "
                << static_cast<unsigned>(lidar.dev_type)
                << ", \"serial\": \"" << json_escape(lidar.serial)
                << "\", \"ip\": \"" << json_escape(lidar.ip) << "\"}";
      }
    }
    summary << "]\n}\n";

    std::cout << "RECORD_DONE output=" << output_dir_.string()
              << " point_packets=" << point_counters_.packets
              << " point_written=" << points_->written_records()
              << " point_dropped=" << point_counters_.dropped_packets
              << " point_samples=" << point_counters_.samples
              << " imu_packets=" << imu_counters_.packets
              << " imu_written=" << imu_->written_records()
              << " imu_dropped=" << imu_counters_.dropped_packets
              << " imu_samples=" << imu_counters_.samples << '\n';

    if (point_counters_.packets == 0U) return 4;
    if (point_counters_.dropped_packets != 0U ||
        imu_counters_.dropped_packets != 0U ||
        points_->write_error() || imu_->write_error()) {
      return 6;
    }
    return 0;
  }

 private:
  static std::uint64_t unix_now_ns() {
    return static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::system_clock::now().time_since_epoch())
            .count());
  }

  static std::uint64_t steady_now_ns() {
    return static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            Clock::now().time_since_epoch())
            .count());
  }

  static void WriteCounters(std::ostream& output,
                            const StreamCounters& counters,
                            const AsyncStreamWriter& writer) {
    output << "{\"packets\": " << counters.packets
           << ", \"written_packets\": " << writer.written_records()
           << ", \"dropped_packets\": " << counters.dropped_packets
           << ", \"queue_capacity\": " << writer.capacity()
           << ", \"samples\": " << counters.samples
           << ", \"payload_bytes\": " << counters.payload_bytes
           << ", \"hardware_timestamps\": "
           << counters.hardware_timestamps
           << ", \"payload_mismatches\": "
           << counters.payload_mismatches
           << ", \"timestamp_regressions\": "
           << counters.timestamp_regressions
           << ", \"max_receive_gap_ns\": "
           << counters.max_receive_gap_ns
           << ", \"max_receive_gap_previous_ns\": "
           << counters.max_receive_gap_previous_ns
           << ", \"max_receive_gap_current_ns\": "
           << counters.max_receive_gap_current_ns
           << ", \"first_sensor_ns\": " << counters.first_sensor_ns
           << ", \"last_sensor_ns\": " << counters.last_sensor_ns
           << ", \"first_receive_steady_ns\": "
           << counters.first_receive_steady_ns
           << ", \"last_receive_steady_ns\": "
           << counters.last_receive_steady_ns << "}";
  }

  std::filesystem::path output_dir_;
  std::string config_path_;
  std::string clock_contract_path_;
  std::uint64_t start_unix_ns_{0};
  std::uint64_t start_steady_ns_{0};
  std::unique_ptr<AsyncStreamWriter> points_;
  std::unique_ptr<AsyncStreamWriter> imu_;
  std::mutex point_mutex_;
  std::mutex imu_mutex_;
  std::mutex info_mutex_;
  StreamCounters point_counters_;
  StreamCounters imu_counters_;
  std::vector<LidarInfo> lidars_;
};

void control_callback(livox_status, std::uint32_t,
                      LivoxLidarAsyncControlResponse*, void*) {}

void point_cloud_callback(std::uint32_t handle, std::uint8_t dev_type,
                          LivoxLidarEthernetPacket* packet, void* client_data) {
  static_cast<Recorder*>(client_data)->OnPacket(handle, dev_type, packet);
}

void imu_callback(std::uint32_t handle, std::uint8_t dev_type,
                  LivoxLidarEthernetPacket* packet, void* client_data) {
  static_cast<Recorder*>(client_data)->OnPacket(handle, dev_type, packet);
}

void info_change_callback(std::uint32_t handle, const LivoxLidarInfo* info,
                          void* client_data) {
  if (info == nullptr) return;
  static_cast<Recorder*>(client_data)->OnInfo(handle, info);
  SetLivoxLidarWorkMode(handle, kLivoxLidarNormal, control_callback, nullptr);
  SetLivoxLidarPclDataType(handle, kLivoxLidarCartesianCoordinateHighData,
                           control_callback, nullptr);
  SetLivoxLidarPclFreqMod(handle, kLivoxLidarPclFreq100k,
                          control_callback, nullptr);
  SetLivoxLidarTimeFilterMode(handle, kLivoxLidarTimeFilterSpec,
                              control_callback, nullptr);
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 4) {
    std::fprintf(stderr,
                 "usage: %s CONFIG OUTPUT_DIR SECONDS\n"
                 "example: %s /opt/livox-sdk2/config/k1_mid360_config.json "
                 "/root/datasets/static_room 60\n"
                 "optional: SENSOR_CLOCK_CONTRACT=/path/to/contract.json\n",
                 argv[0], argv[0]);
    return 2;
  }

  const std::filesystem::path output_dir = argv[2];
  const int seconds = std::atoi(argv[3]);
  if (seconds <= 0) {
    std::fprintf(stderr, "SECONDS must be positive\n");
    return 2;
  }

  const char* contract_environment = std::getenv("SENSOR_CLOCK_CONTRACT");
  const std::string contract_path =
      contract_environment == nullptr ? "" : contract_environment;
  if (!contract_path.empty() &&
      !std::filesystem::is_regular_file(contract_path)) {
    std::fprintf(stderr, "SENSOR_CLOCK_CONTRACT is not a regular file: %s\n",
                 contract_path.c_str());
    return 2;
  }

  Recorder recorder(output_dir, argv[1], contract_path);
  if (!recorder.Open()) return 3;
  DisableLivoxSdkConsoleLogger();
  if (!LivoxLidarSdkInit(argv[1])) {
    std::fprintf(stderr, "LivoxLidarSdkInit failed\n");
    LivoxLidarSdkUninit();
    return 3;
  }
  SetLivoxLidarPointCloudCallBack(point_cloud_callback, &recorder);
  SetLivoxLidarImuDataCallback(imu_callback, &recorder);
  SetLivoxLidarInfoChangeCallback(info_change_callback, &recorder);

  for (int second = 0; second < seconds; ++second) {
    std::this_thread::sleep_for(std::chrono::seconds(1));
    std::cout << "RECORDING second=" << second + 1 << "/" << seconds << '\n';
    std::cout.flush();
  }
  LivoxLidarSdkUninit();
  return recorder.Finish(seconds);
}
