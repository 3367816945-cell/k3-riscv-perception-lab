#include <array>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

#include "livox_record_format.h"

namespace {

struct StreamStats {
  std::string path;
  std::uint64_t file_bytes{0};
  std::uint32_t declared_records{0};
  std::uint64_t packets{0};
  std::uint64_t samples{0};
  std::uint64_t payload_bytes{0};
  std::uint64_t hardware_timestamps{0};
  std::uint64_t payload_mismatches{0};
  std::uint64_t timestamp_regressions{0};
  std::uint64_t max_receive_gap_ns{0};
  std::uint64_t first_sensor_ns{0};
  std::uint64_t last_sensor_ns{0};
  std::uint64_t first_receive_steady_ns{0};
  std::uint64_t last_receive_steady_ns{0};
  std::uint64_t start_unix_ns{0};
  std::uint64_t start_steady_ns{0};
  std::uint64_t malformed_records{0};
  std::uint64_t data_type_mask{0};
  bool valid{true};
};

StreamStats inspect(const std::filesystem::path& path) {
  StreamStats stats;
  stats.path = path.string();
  std::ifstream input(path, std::ios::binary);
  if (!input) {
    stats.valid = false;
    stats.malformed_records = 1;
    return stats;
  }
  stats.file_bytes = std::filesystem::file_size(path);

  livox_record::StreamHeader stream{};
  input.read(reinterpret_cast<char*>(&stream), sizeof(stream));
  if (!input ||
      std::memcmp(stream.magic, livox_record::kStreamMagic,
                  sizeof(stream.magic)) != 0 ||
      stream.version != livox_record::kFormatVersion ||
      stream.header_size != sizeof(stream)) {
    stats.valid = false;
    stats.malformed_records = 1;
    return stats;
  }
  stats.declared_records = stream.record_count;
  stats.start_unix_ns = stream.start_unix_ns;
  stats.start_steady_ns = stream.start_steady_ns;

  std::uint64_t last_sensor_ns = 0;
  std::uint64_t min_sensor_ns = std::numeric_limits<std::uint64_t>::max();
  std::uint64_t max_sensor_ns = 0;
  while (true) {
    livox_record::PacketRecordHeader record{};
    input.read(reinterpret_cast<char*>(&record), sizeof(record));
    if (input.gcount() == 0) break;
    if (input.gcount() != static_cast<std::streamsize>(sizeof(record)) ||
        std::memcmp(record.magic, livox_record::kRecordMagic,
                    sizeof(record.magic)) != 0 ||
        record.version != livox_record::kRecordVersion ||
        record.header_size != sizeof(record) ||
        record.record_bytes < sizeof(record) ||
        record.payload_size != record.record_bytes - sizeof(record)) {
      ++stats.malformed_records;
      break;
    }

    const auto remaining =
        static_cast<std::uint64_t>(input.tellg()) + record.payload_size;
    if (remaining > stats.file_bytes) {
      ++stats.malformed_records;
      break;
    }

    ++stats.packets;
    stats.samples += record.dot_num;
    stats.payload_bytes += record.payload_size;
    if ((record.flags & livox_record::kFlagHardwareTimestamp) != 0U) {
      ++stats.hardware_timestamps;
    }
    if ((record.flags & livox_record::kFlagPayloadLengthMismatch) != 0U) {
      ++stats.payload_mismatches;
    }
    if (record.data_type < 64U) {
      stats.data_type_mask |= (std::uint64_t{1} << record.data_type);
    }

    if (stats.first_sensor_ns == 0U) {
      stats.first_sensor_ns = record.sensor_timestamp_ns;
      stats.first_receive_steady_ns = record.receive_steady_ns;
    } else {
      if (record.sensor_timestamp_ns < last_sensor_ns) {
        ++stats.timestamp_regressions;
      }
      if (record.receive_steady_ns >= stats.last_receive_steady_ns) {
        stats.max_receive_gap_ns =
            std::max(stats.max_receive_gap_ns,
                     record.receive_steady_ns -
                         stats.last_receive_steady_ns);
      }
    }
    min_sensor_ns = std::min(min_sensor_ns, record.sensor_timestamp_ns);
    max_sensor_ns = std::max(max_sensor_ns, record.sensor_timestamp_ns);
    last_sensor_ns = record.sensor_timestamp_ns;
    stats.last_sensor_ns = record.sensor_timestamp_ns;
    stats.last_receive_steady_ns = record.receive_steady_ns;

    input.seekg(static_cast<std::streamoff>(record.payload_size),
                std::ios::cur);
  }
  if (min_sensor_ns != std::numeric_limits<std::uint64_t>::max()) {
    stats.first_sensor_ns = min_sensor_ns;
    stats.last_sensor_ns = max_sensor_ns;
  }
  if (stats.declared_records != stats.packets) stats.valid = false;
  return stats;
}

void write_stats(const StreamStats& stats) {
  std::cout << "{\"path\": \"" << stats.path << "\""
            << ", \"valid\": " << (stats.valid ? "true" : "false")
            << ", \"file_bytes\": " << stats.file_bytes
            << ", \"declared_records\": " << stats.declared_records
            << ", \"packets\": " << stats.packets
            << ", \"samples\": " << stats.samples
            << ", \"payload_bytes\": " << stats.payload_bytes
            << ", \"hardware_timestamps\": " << stats.hardware_timestamps
            << ", \"payload_mismatches\": " << stats.payload_mismatches
            << ", \"timestamp_regressions\": "
            << stats.timestamp_regressions
            << ", \"max_receive_gap_ns\": " << stats.max_receive_gap_ns
            << ", \"first_sensor_ns\": " << stats.first_sensor_ns
            << ", \"last_sensor_ns\": " << stats.last_sensor_ns
            << ", \"first_receive_steady_ns\": "
            << stats.first_receive_steady_ns
            << ", \"last_receive_steady_ns\": "
            << stats.last_receive_steady_ns
            << ", \"start_unix_ns\": " << stats.start_unix_ns
            << ", \"start_steady_ns\": " << stats.start_steady_ns
            << ", \"malformed_records\": " << stats.malformed_records
            << ", \"data_type_mask\": " << stats.data_type_mask << "}";
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::cerr << "usage: " << argv[0] << " STREAM.bin [STREAM.bin ...]\n";
    return 2;
  }

  std::vector<StreamStats> streams;
  bool all_valid = true;
  for (int index = 1; index < argc; ++index) {
    streams.push_back(inspect(argv[index]));
    all_valid = all_valid && streams.back().valid &&
                streams.back().malformed_records == 0U;
  }

  std::cout << "{\n  \"schema\": \"livox-record-inspect-v1\",\n"
            << "  \"valid\": " << (all_valid ? "true" : "false")
            << ",\n  \"streams\": [\n";
  for (std::size_t index = 0; index < streams.size(); ++index) {
    std::cout << "    ";
    write_stats(streams[index]);
    std::cout << (index + 1U == streams.size() ? "\n" : ",\n");
  }
  std::cout << "  ]\n}\n";
  return all_valid ? 0 : 4;
}
