#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <numeric>
#include <queue>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;

struct Point {
  float x;
  float y;
  float z;
  float intensity;
};

struct Arguments {
  std::string input;
  int frames{30};
  float leaf{0.15F};
  int queries{2000};
  int k{10};
};

Arguments parse_arguments(int argc, char** argv) {
  Arguments args;
  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index];
    const auto value = [&]() -> std::string {
      if (++index >= argc) throw std::runtime_error("missing value");
      return argv[index];
    };
    if (argument == "--input") {
      args.input = value();
    } else if (argument == "--frames") {
      args.frames = std::stoi(value());
    } else if (argument == "--leaf") {
      args.leaf = std::stof(value());
    } else if (argument == "--queries") {
      args.queries = std::stoi(value());
    } else if (argument == "--k") {
      args.k = std::stoi(value());
    } else {
      throw std::runtime_error("unknown argument: " + argument);
    }
  }
  if (args.input.empty()) throw std::runtime_error("--input is required");
  if (args.frames <= 0 || args.queries <= 0 || args.k < 2 || args.leaf <= 0) {
    throw std::runtime_error("invalid numeric argument");
  }
  return args;
}

std::vector<Point> load_pcd(const std::string& path) {
  std::ifstream input(path, std::ios::binary);
  if (!input) throw std::runtime_error("could not open " + path);
  std::size_t count = 0;
  std::string line;
  while (std::getline(input, line)) {
    if (line.rfind("POINTS ", 0) == 0) {
      count = static_cast<std::size_t>(std::stoull(line.substr(7)));
    }
    if (line == "DATA binary") break;
  }
  if (count == 0) throw std::runtime_error("PCD contains no points");
  std::vector<Point> points(count);
  input.read(reinterpret_cast<char*>(points.data()),
             static_cast<std::streamsize>(sizeof(Point) * points.size()));
  if (!input) throw std::runtime_error("truncated PCD");
  return points;
}

struct VoxelKey {
  std::int32_t x;
  std::int32_t y;
  std::int32_t z;
  bool operator==(const VoxelKey& other) const {
    return x == other.x && y == other.y && z == other.z;
  }
};

struct VoxelHash {
  std::size_t operator()(const VoxelKey& key) const {
    std::uint64_t hash = static_cast<std::uint32_t>(key.x);
    hash = hash * 0x9E3779B185EBCA87ULL ^ static_cast<std::uint32_t>(key.y);
    hash = hash * 0x9E3779B185EBCA87ULL ^ static_cast<std::uint32_t>(key.z);
    return static_cast<std::size_t>(hash ^ (hash >> 32U));
  }
};

struct VoxelCell {
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double intensity{0.0};
  std::uint32_t count{0};
};

VoxelKey voxel_key(const Point& point, float leaf) {
  return {
      static_cast<std::int32_t>(std::floor(point.x / leaf)),
      static_cast<std::int32_t>(std::floor(point.y / leaf)),
      static_cast<std::int32_t>(std::floor(point.z / leaf)),
  };
}

std::vector<Point> voxel_downsample(const std::vector<Point>& points,
                                    float leaf) {
  std::unordered_map<VoxelKey, VoxelCell, VoxelHash> cells;
  cells.reserve(points.size() / 3 + 1);
  for (const auto& point : points) {
    auto& cell = cells[voxel_key(point, leaf)];
    cell.x += point.x;
    cell.y += point.y;
    cell.z += point.z;
    cell.intensity += point.intensity;
    ++cell.count;
  }
  std::vector<Point> result;
  result.reserve(cells.size());
  for (const auto& [key, cell] : cells) {
    (void)key;
    const float inverse = 1.0F / static_cast<float>(cell.count);
    result.push_back(
        {static_cast<float>(cell.x) * inverse,
         static_cast<float>(cell.y) * inverse,
         static_cast<float>(cell.z) * inverse,
         static_cast<float>(cell.intensity) * inverse});
  }
  return result;
}

float coordinate(const Point& point, int axis) {
  if (axis == 0) return point.x;
  if (axis == 1) return point.y;
  return point.z;
}

float squared_distance(const Point& left, const Point& right) {
  const float dx = left.x - right.x;
  const float dy = left.y - right.y;
  const float dz = left.z - right.z;
  return dx * dx + dy * dy + dz * dz;
}

class KdTree {
 public:
  explicit KdTree(const std::vector<Point>& points) : points_(points) {
    indices_.resize(points.size());
    std::iota(indices_.begin(), indices_.end(), 0);
    nodes_.reserve(points.size());
    root_ = build(0, static_cast<int>(indices_.size()), 0);
  }

  std::vector<std::pair<float, int>> nearest(const Point& query, int k) const {
    std::priority_queue<std::pair<float, int>> heap;
    search(root_, query, k, heap);
    std::vector<std::pair<float, int>> result;
    result.reserve(heap.size());
    while (!heap.empty()) {
      result.push_back(heap.top());
      heap.pop();
    }
    std::reverse(result.begin(), result.end());
    return result;
  }

 private:
  struct Node {
    int point_index{-1};
    int axis{0};
    int left{-1};
    int right{-1};
  };

  int build(int begin, int end, int depth) {
    if (begin >= end) return -1;
    const int axis = depth % 3;
    const int middle = begin + (end - begin) / 2;
    std::nth_element(
        indices_.begin() + begin, indices_.begin() + middle,
        indices_.begin() + end, [&](int left, int right) {
          return coordinate(points_[left], axis) <
                 coordinate(points_[right], axis);
        });
    const int node_index = static_cast<int>(nodes_.size());
    nodes_.push_back({indices_[middle], axis, -1, -1});
    const int left = build(begin, middle, depth + 1);
    const int right = build(middle + 1, end, depth + 1);
    nodes_[node_index].left = left;
    nodes_[node_index].right = right;
    return node_index;
  }

  void search(int node_index, const Point& query, int k,
              std::priority_queue<std::pair<float, int>>& heap) const {
    if (node_index < 0) return;
    const Node& node = nodes_[node_index];
    const int point_index = node.point_index;
    const float distance = squared_distance(query, points_[point_index]);
    if (static_cast<int>(heap.size()) < k) {
      heap.emplace(distance, point_index);
    } else if (distance < heap.top().first) {
      heap.pop();
      heap.emplace(distance, point_index);
    }

    const float difference =
        coordinate(query, node.axis) - coordinate(points_[point_index], node.axis);
    const int near = difference <= 0.0F ? node.left : node.right;
    const int far = difference <= 0.0F ? node.right : node.left;
    search(near, query, k, heap);
    const float worst =
        static_cast<int>(heap.size()) < k
            ? std::numeric_limits<float>::infinity()
            : heap.top().first;
    if (difference * difference < worst) search(far, query, k, heap);
  }

  const std::vector<Point>& points_;
  std::vector<int> indices_;
  std::vector<Node> nodes_;
  int root_{-1};
};

double percentile(std::vector<double> values, double fraction) {
  std::sort(values.begin(), values.end());
  return values[static_cast<std::size_t>(
      std::min<double>(values.size() - 1, fraction * values.size()))];
}

double mean(const std::vector<double>& values) {
  return std::accumulate(values.begin(), values.end(), 0.0) / values.size();
}

double resident_memory_mib() {
  std::ifstream status("/proc/self/status");
  std::string key;
  while (status >> key) {
    if (key == "VmRSS:") {
      double kib = 0.0;
      status >> kib;
      return kib / 1024.0;
    }
    std::string rest;
    std::getline(status, rest);
  }
  return 0.0;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const Arguments args = parse_arguments(argc, argv);
    const std::vector<Point> source = load_pcd(args.input);
    std::vector<Point> map;
    std::vector<double> frame_ms;
    std::vector<double> filter_ms;
    std::vector<double> knn_ms;
    std::vector<double> normals_ms;
    std::size_t filtered_size = 0;

    for (int frame = 0; frame < args.frames; ++frame) {
      const auto frame_start = Clock::now();
      const auto filter_start = Clock::now();
      std::vector<Point> filtered = voxel_downsample(source, args.leaf);
      filter_ms.push_back(
          std::chrono::duration<double, std::milli>(Clock::now() - filter_start)
              .count());
      filtered_size = filtered.size();

      const KdTree tree(filtered);
      const auto knn_start = Clock::now();
      std::size_t checks = 0;
      for (int query = 0; query < args.queries; ++query) {
        const std::size_t index =
            (static_cast<std::size_t>(query) * 2654435761U) % filtered.size();
        checks += tree.nearest(filtered[index], args.k).size();
      }
      if (checks == 0) throw std::runtime_error("kNN produced no result");
      knn_ms.push_back(
          std::chrono::duration<double, std::milli>(Clock::now() - knn_start)
              .count());

      const auto normals_start = Clock::now();
      for (const auto& query : filtered) {
        volatile float accumulated = 0.0F;
        const auto neighbours = tree.nearest(query, args.k);
        for (const auto& neighbour : neighbours) {
          accumulated += neighbour.first;
        }
      }
      normals_ms.push_back(
          std::chrono::duration<double, std::milli>(Clock::now() - normals_start)
              .count());

      map.insert(map.end(), filtered.begin(), filtered.end());
      map = voxel_downsample(map, args.leaf * 0.8F);
      frame_ms.push_back(
          std::chrono::duration<double, std::milli>(Clock::now() - frame_start)
              .count());
    }

    std::cout << std::fixed << std::setprecision(3);
    std::cout << "{\n";
    std::cout << "  \"implementation\": \"portable-kdtree\",\n";
    std::cout << "  \"source_points\": " << source.size() << ",\n";
    std::cout << "  \"filtered_points\": " << filtered_size << ",\n";
    std::cout << "  \"map_points\": " << map.size() << ",\n";
    std::cout << "  \"frames\": " << args.frames << ",\n";
    std::cout << "  \"frame_ms\": {\"mean\": " << mean(frame_ms)
              << ", \"p50\": " << percentile(frame_ms, 0.50)
              << ", \"p95\": " << percentile(frame_ms, 0.95)
              << ", \"max\": " << percentile(frame_ms, 1.0) << "},\n";
    std::cout << "  \"filter_ms\": {\"mean\": " << mean(filter_ms)
              << ", \"p95\": " << percentile(filter_ms, 0.95) << "},\n";
    std::cout << "  \"knn_ms\": {\"mean\": " << mean(knn_ms)
              << ", \"p95\": " << percentile(knn_ms, 0.95) << "},\n";
    std::cout << "  \"normals_ms\": {\"mean\": " << mean(normals_ms)
              << ", \"p95\": " << percentile(normals_ms, 0.95) << "},\n";
    std::cout << "  \"resident_memory_mib\": " << resident_memory_mib() << "\n";
    std::cout << "}\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "pointcloud_core: " << error.what() << "\n";
    return 1;
  }
}

