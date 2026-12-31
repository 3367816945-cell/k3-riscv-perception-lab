#pragma once

// 4x4x4 Dense Voxel Block Hash Map with 64-bit Occupancy Bitmask and
// 44-byte symmetric float32 voxel storage (promoted to float64 during
// origin-shifted one-pass neighborhood covariance aggregation).

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include "k3_lio/math_types.hpp"

namespace k3_lio {

struct CompactMapVoxel {
  float mx{0.0f};
  float my{0.0f};
  float mz{0.0f};
  float c00{0.0f};
  float c01{0.0f};
  float c02{0.0f};
  float c11{0.0f};
  float c12{0.0f};
  float c22{0.0f};
  float weight{0.0f};
  float intensity{0.0f};
};

struct VoxelBlock {
  std::uint64_t occ_mask{0ULL};
  CompactMapVoxel cells[64];
};

class VoxelBlockMap {
 public:
  bool empty() const { return voxel_count_ == 0U; }
  std::size_t size() const { return voxel_count_; }
  std::size_t block_count() const { return blocks_.size(); }

  void clear() {
    slots_.clear();
    blocks_.clear();
    voxel_count_ = 0U;
  }

  void reserve_blocks(std::size_t expected_blocks) {
    if (expected_blocks == 0U) return;
    blocks_.reserve(expected_blocks);
    std::size_t cap = 64U;
    while (cap < expected_blocks * 2U) cap <<= 1U;
    if (cap > slots_.size()) rehash(cap);
  }

  static inline VoxelKey block_key_of(const VoxelKey& k) {
    return {k.x >> 2, k.y >> 2, k.z >> 2};
  }

  static inline std::uint32_t local_index_of(const VoxelKey& k) {
    return static_cast<std::uint32_t>(((k.x & 3) << 4) | ((k.y & 3) << 2) |
                                      (k.z & 3));
  }

  static constexpr std::uint32_t kEmptyBlock =
      std::numeric_limits<std::uint32_t>::max();

  std::uint32_t find_block_index(const VoxelKey& bkey) const {
    if (slots_.empty()) return kEmptyBlock;
    const std::size_t mask = slots_.size() - 1U;
    std::size_t index = VoxelHash{}(bkey) & mask;
    while (slots_[index].block_index != kEmpty) {
      if (slots_[index].key == bkey) return slots_[index].block_index;
      index = (index + 1U) & mask;
    }
    return kEmptyBlock;
  }

  std::uint32_t find_or_create_block_index(const VoxelKey& bkey) {
    if (slots_.empty() || (blocks_.size() + 1U) * 2U > slots_.size()) {
      rehash(slots_.empty() ? 64U : slots_.size() * 2U);
    }
    const std::size_t mask = slots_.size() - 1U;
    std::size_t index = VoxelHash{}(bkey) & mask;
    while (slots_[index].block_index != kEmpty) {
      if (slots_[index].key == bkey) return slots_[index].block_index;
      index = (index + 1U) & mask;
    }
    const std::uint32_t bidx = static_cast<std::uint32_t>(blocks_.size());
    blocks_.emplace_back();
    slots_[index].key = bkey;
    slots_[index].block_index = bidx;
    return bidx;
  }

  VoxelBlock& block_at(std::uint32_t idx) { return blocks_[idx]; }
  const VoxelBlock& block_at(std::uint32_t idx) const { return blocks_[idx]; }
  void add_voxel_count(std::size_t delta) { voxel_count_ += delta; }

  const VoxelBlock* find_block(const VoxelKey& bkey) const {
    const std::uint32_t idx = find_block_index(bkey);
    return (idx == kEmptyBlock) ? nullptr : &blocks_[idx];
  }

  VoxelBlock* find_or_create_block(const VoxelKey& bkey) {
    return &blocks_[find_or_create_block_index(bkey)];
  }

  const CompactMapVoxel* find(const VoxelKey& key) const {
    const VoxelBlock* blk = find_block(block_key_of(key));
    if (blk == nullptr) return nullptr;
    const std::uint32_t li = local_index_of(key);
    return (blk->occ_mask & (1ULL << li)) ? &blk->cells[li] : nullptr;
  }

  bool find_or_insert(const VoxelKey& key, const CompactMapVoxel& init_val,
                      CompactMapVoxel*& out_ptr) {
    VoxelBlock* blk = find_or_create_block(block_key_of(key));
    const std::uint32_t li = local_index_of(key);
    const std::uint64_t bit = 1ULL << li;
    if ((blk->occ_mask & bit) == 0ULL) {
      blk->occ_mask |= bit;
      blk->cells[li] = init_val;
      ++voxel_count_;
      out_ptr = &blk->cells[li];
      return true;
    }
    out_ptr = &blk->cells[li];
    return false;
  }

  template <typename Function>
  void for_each(Function&& function) const {
    for (const auto& slot : slots_) {
      if (slot.block_index == kEmpty) continue;
      const VoxelKey& bk = slot.key;
      const VoxelBlock& blk = blocks_[slot.block_index];
      std::uint64_t m = blk.occ_mask;
      while (m != 0ULL) {
        const unsigned bit = static_cast<unsigned>(__builtin_ctzll(m));
        m &= (m - 1ULL);
        const VoxelKey vk{
            (bk.x << 2) | static_cast<std::int32_t>((bit >> 4) & 3U),
            (bk.y << 2) | static_cast<std::int32_t>((bit >> 2) & 3U),
            (bk.z << 2) | static_cast<std::int32_t>(bit & 3U)};
        function(vk, blk.cells[bit]);
      }
    }
  }

 private:
  static constexpr std::uint32_t kEmpty =
      std::numeric_limits<std::uint32_t>::max();

  struct Slot {
    VoxelKey key{};
    std::uint32_t block_index{kEmpty};
  };

  static void insert_slot(std::vector<Slot>& slots, const VoxelKey& key,
                          std::uint32_t block_index) {
    const std::size_t mask = slots.size() - 1U;
    std::size_t index = VoxelHash{}(key) & mask;
    while (slots[index].block_index != kEmpty) {
      index = (index + 1U) & mask;
    }
    slots[index].key = key;
    slots[index].block_index = block_index;
  }

  void rehash(std::size_t capacity) {
    std::vector<Slot> replacement(capacity);
    for (const auto& slot : slots_) {
      if (slot.block_index != kEmpty) {
        insert_slot(replacement, slot.key, slot.block_index);
      }
    }
    slots_.swap(replacement);
  }

  std::vector<Slot> slots_;
  std::vector<VoxelBlock> blocks_;
  std::size_t voxel_count_{0};
};

inline TargetAggregate query_and_aggregate_p2p(
    const VoxelBlockMap& map, const Vec3& world_source, double leaf,
    double inv_leaf, int neighbors, double cov_regularization = 1.0e-5) {
  const VoxelKey base = voxel_key_inv(world_source, inv_leaf);
  const std::int32_t x0 = base.x - 1, x1 = base.x + 1;
  const std::int32_t y0 = base.y - 1, y1 = base.y + 1;
  const std::int32_t z0 = base.z - 1, z1 = base.z + 1;
  const std::int32_t bx0 = x0 >> 2, bx1 = x1 >> 2;
  const std::int32_t by0 = y0 >> 2, by1 = y1 >> 2;
  const std::int32_t bz0 = z0 >> 2, bz1 = z1 >> 2;

  const CompactMapVoxel* ptrs[27];
  VoxelKey keys[27];
  std::size_t count = 0;

  for (std::int32_t bx = bx0; bx <= bx1; ++bx) {
    const std::int32_t bx_base = bx << 2;
    const int lx0 = std::max(0, static_cast<int>(x0 - bx_base));
    const int lx1 = std::min(3, static_cast<int>(x1 - bx_base));
    std::uint64_t mask_x = 0ULL;
    for (int lx = lx0; lx <= lx1; ++lx) mask_x |= (0xFFFFULL << (lx * 16));

    for (std::int32_t by = by0; by <= by1; ++by) {
      const std::int32_t by_base = by << 2;
      const int ly0 = std::max(0, static_cast<int>(y0 - by_base));
      const int ly1 = std::min(3, static_cast<int>(y1 - by_base));
      std::uint64_t y16 = 0ULL;
      for (int ly = ly0; ly <= ly1; ++ly) y16 |= (0xFULL << (ly * 4));
      const std::uint64_t mask_xy = mask_x & (0x0001000100010001ULL * y16);

      for (std::int32_t bz = bz0; bz <= bz1; ++bz) {
        const VoxelBlock* blk = map.find_block({bx, by, bz});
        if (blk == nullptr) continue;
        const std::int32_t bz_base = bz << 2;
        const int lz0 = std::max(0, static_cast<int>(z0 - bz_base));
        const int lz1 = std::min(3, static_cast<int>(z1 - bz_base));
        const std::uint64_t z_bits =
            ((1ULL << (lz1 - lz0 + 1)) - 1ULL) << lz0;
        const std::uint64_t sub_mask =
            mask_xy & (0x1111111111111111ULL * z_bits);

        std::uint64_t hits = blk->occ_mask & sub_mask;
        while (hits != 0ULL) {
          const unsigned bit = static_cast<unsigned>(__builtin_ctzll(hits));
          hits &= (hits - 1ULL);
          ptrs[count] = &blk->cells[bit];
          keys[count] = {
              bx_base | static_cast<std::int32_t>((bit >> 4) & 3U),
              by_base | static_cast<std::int32_t>((bit >> 2) & 3U),
              bz_base | static_cast<std::int32_t>(bit & 3U)};
          ++count;
        }
      }
    }
  }
  if (count < 3U) {
    return {{false}, {}, {}, static_cast<std::uint32_t>(count), 0U};
  }
  const std::size_t selected =
      std::min<std::size_t>(static_cast<std::size_t>(neighbors), count);
  const CompactMapVoxel* chosen_buf[27];
  const CompactMapVoxel* const* __restrict__ chosen = ptrs;
  if (count > selected) {
    struct DistIdx {
      double dist_sq;
      const CompactMapVoxel* voxel;
    };
    DistIdx items[27];
    for (std::size_t i = 0; i < count; ++i) {
      const double cx =
          (static_cast<double>(keys[i].x) + 0.5) * leaf - world_source.x;
      const double cy =
          (static_cast<double>(keys[i].y) + 0.5) * leaf - world_source.y;
      const double cz =
          (static_cast<double>(keys[i].z) + 0.5) * leaf - world_source.z;
      items[i] = {cx * cx + cy * cy + cz * cz, ptrs[i]};
    }
    std::nth_element(items, items + selected, items + count,
                     [](const DistIdx& a, const DistIdx& b) {
                       return a.dist_sq < b.dist_sq;
                     });
    for (std::size_t i = 0; i < selected; ++i) {
      chosen_buf[i] = items[i].voxel;
    }
    chosen = chosen_buf;
  }

  const double p0x = static_cast<double>(chosen[0]->mx);
  const double p0y = static_cast<double>(chosen[0]->my);
  const double p0z = static_cast<double>(chosen[0]->mz);
  double total_weight = 0.0;
  double sx = 0.0, sy = 0.0, sz = 0.0;
  double m00 = 0.0, m01 = 0.0, m02 = 0.0, m11 = 0.0, m12 = 0.0, m22 = 0.0;
  for (std::size_t i = 0; i < selected; ++i) {
    const CompactMapVoxel* __restrict__ v = chosen[i];
    const double w = static_cast<double>(v->weight);
    const double dx = static_cast<double>(v->mx) - p0x;
    const double dy = static_cast<double>(v->my) - p0y;
    const double dz = static_cast<double>(v->mz) - p0z;
    total_weight += w;
    sx += w * dx;
    sy += w * dy;
    sz += w * dz;
    m00 += w * (static_cast<double>(v->c00) + dx * dx);
    m01 += w * (static_cast<double>(v->c01) + dx * dy);
    m02 += w * (static_cast<double>(v->c02) + dx * dz);
    m11 += w * (static_cast<double>(v->c11) + dy * dy);
    m12 += w * (static_cast<double>(v->c12) + dy * dz);
    m22 += w * (static_cast<double>(v->c22) + dz * dz);
  }
  if (total_weight <= 0.0) return {{false}, {}, {}, 0U, 0U};
  const double inv_w = 1.0 / total_weight;
  const double dmx = sx * inv_w;
  const double dmy = sy * inv_w;
  const double dmz = sz * inv_w;
  Mat3 covariance{};
  covariance.value[0][0] = m00 * inv_w - dmx * dmx + cov_regularization;
  covariance.value[0][1] = m01 * inv_w - dmx * dmy;
  covariance.value[0][2] = m02 * inv_w - dmx * dmz;
  covariance.value[1][0] = covariance.value[0][1];
  covariance.value[1][1] = m11 * inv_w - dmy * dmy + cov_regularization;
  covariance.value[1][2] = m12 * inv_w - dmy * dmz;
  covariance.value[2][0] = covariance.value[0][2];
  covariance.value[2][1] = covariance.value[1][2];
  covariance.value[2][2] = m22 * inv_w - dmz * dmz + cov_regularization;
  return {true, {p0x + dmx, p0y + dmy, p0z + dmz}, covariance,
          static_cast<std::uint32_t>(count),
          static_cast<std::uint32_t>(selected)};
}

}  // namespace k3_lio
