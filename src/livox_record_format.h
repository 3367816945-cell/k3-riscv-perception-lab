#ifndef LIVOX_RECORD_FORMAT_H_
#define LIVOX_RECORD_FORMAT_H_

#include <cstddef>
#include <cstdint>

namespace livox_record {

constexpr char kStreamMagic[8] = {'L', 'I', 'V', 'O', 'X', 'R', 'C', '1'};
constexpr char kRecordMagic[4] = {'L', 'X', 'P', '1'};
constexpr std::uint32_t kFormatVersion = 1;
constexpr std::uint16_t kRecordVersion = 1;

enum RecordFlags : std::uint8_t {
  kFlagHardwareTimestamp = 1U << 0U,
  kFlagPayloadLengthMismatch = 1U << 1U,
};

#pragma pack(push, 1)

struct StreamHeader {
  char magic[8];
  std::uint32_t version;
  std::uint32_t header_size;
  std::uint64_t start_unix_ns;
  std::uint64_t start_steady_ns;
  std::uint32_t record_count;
  std::uint32_t reserved;
};

struct PacketRecordHeader {
  char magic[4];
  std::uint16_t version;
  std::uint16_t header_size;
  std::uint32_t record_bytes;
  std::uint32_t handle;
  std::uint8_t dev_type;
  std::uint8_t packet_version;
  std::uint8_t data_type;
  std::uint8_t time_type;
  std::uint8_t frame_count;
  std::uint8_t flags;
  std::uint16_t dot_num;
  std::uint16_t udp_count;
  std::uint16_t time_interval;
  std::uint16_t packet_length;
  std::uint16_t reserved;
  std::uint32_t crc32;
  std::uint32_t payload_size;
  std::uint64_t sensor_timestamp_ns;
  std::uint64_t receive_steady_ns;
  std::uint64_t receive_unix_ns;
};

#pragma pack(pop)

static_assert(sizeof(StreamHeader) == 40, "unexpected stream header size");
static_assert(sizeof(PacketRecordHeader) == 64,
              "unexpected packet record header size");

}  // namespace livox_record

#endif  // LIVOX_RECORD_FORMAT_H_
