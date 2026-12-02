#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <stdexcept>
#include <string>
#include <vector>

#include <pcl/features/normal_3d.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/search/kdtree.h>

namespace {

using Clock = std::chrono::steady_clock;
using Point = pcl::PointXYZI;

struct Arguments {
  std::string input;
  std::string output;
  int frames{30};
  float leaf{0.15F};
  int knn_queries{5000};
  int k{10};
};

struct PcdPoint {
  float x;
  float y;
  float z;
  float intensity;
};

pcl::PointCloud<Point>::Ptr load_binary_xyz_intensity_pcd(
    const std::string& path) {
  std::ifstream input(path, std::ios::binary);
  if (!input) throw std::runtime_error("could not open " + path);

  std::size_t point_count = 0;
  std::string line;
  bool binary = false;
  while (std::getline(input, line)) {
    if (line.rfind("POINTS ", 0) == 0) {
      point_count = static_cast<std::size_t>(std::stoull(line.substr(7)));
    }
    if (line == "DATA binary") {
      binary = true;
      break;
    }
    if (line.rfind("DATA ", 0) == 0 && line != "DATA binary") {
      throw std::runtime_error("only binary PCD data is supported");
    }
  }
  if (!binary || point_count == 0) {
    throw std::runtime_error("invalid or empty binary PCD: " + path);
  }

  std::vector<PcdPoint> raw(point_count);
  input.read(reinterpret_cast<char*>(raw.data()),
             static_cast<std::streamsize>(raw.size() * sizeof(PcdPoint)));
  if (!input) throw std::runtime_error("truncated PCD payload: " + path);

  pcl::PointCloud<Point>::Ptr cloud(new pcl::PointCloud<Point>);
  cloud->resize(point_count);
  for (std::size_t index = 0; index < point_count; ++index) {
    (*cloud)[index].x = raw[index].x;
    (*cloud)[index].y = raw[index].y;
    (*cloud)[index].z = raw[index].z;
    (*cloud)[index].intensity = raw[index].intensity;
  }
  return cloud;
}

Arguments parse_arguments(int argc, char** argv) {
  Arguments args;
  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index];
    const auto require_value = [&]() -> std::string {
      if (++index >= argc) {
        throw std::runtime_error("missing value after " + argument);
      }
      return argv[index];
    };
    if (argument == "--input") {
      args.input = require_value();
    } else if (argument == "--output") {
      args.output = require_value();
    } else if (argument == "--frames") {
      args.frames = std::stoi(require_value());
    } else if (argument == "--leaf") {
      args.leaf = std::stof(require_value());
    } else if (argument == "--knn-queries") {
      args.knn_queries = std::stoi(require_value());
    } else if (argument == "--k") {
      args.k = std::stoi(require_value());
    } else {
      throw std::runtime_error("unknown argument: " + argument);
    }
  }
  if (args.input.empty()) throw std::runtime_error("--input is required");
  if (args.frames <= 0 || args.leaf <= 0.0F || args.knn_queries <= 0 ||
      args.k <= 1) {
    throw std::runtime_error("frames, leaf and kNN settings must be positive");
  }
  return args;
}

double percentile(std::vector<double> values, double fraction) {
  if (values.empty()) return 0.0;
  std::sort(values.begin(), values.end());
  const std::size_t index = static_cast<std::size_t>(
      std::min<double>(values.size() - 1, fraction * values.size()));
  return values[index];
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

    pcl::PointCloud<Point>::Ptr source =
        load_binary_xyz_intensity_pcd(args.input);
    if (source->empty()) throw std::runtime_error("input cloud is empty");

    pcl::PointCloud<Point>::Ptr map(new pcl::PointCloud<Point>);
    std::vector<double> frame_ms;
    std::vector<double> filter_ms;
    std::vector<double> normals_ms;
    std::vector<double> knn_ms;
    std::size_t filtered_points = 0;
    std::size_t normal_points = 0;

    for (int frame = 0; frame < args.frames; ++frame) {
      const auto frame_start = Clock::now();

      const auto filter_start = Clock::now();
      pcl::PointCloud<Point>::Ptr filtered(new pcl::PointCloud<Point>);
      pcl::VoxelGrid<Point> voxel;
      voxel.setInputCloud(source);
      voxel.setLeafSize(args.leaf, args.leaf, args.leaf);
      voxel.filter(*filtered);
      filtered_points = filtered->size();
      filter_ms.push_back(
          std::chrono::duration<double, std::milli>(
              Clock::now() - filter_start)
              .count());

      pcl::KdTreeFLANN<Point> tree;
      tree.setInputCloud(filtered);
      const auto knn_start = Clock::now();
      const std::size_t query_count =
          std::min<std::size_t>(args.knn_queries, filtered->size());
      std::vector<int> indices(args.k);
      std::vector<float> distances(args.k);
      std::size_t neighbour_checks = 0;
      for (std::size_t sample = 0; sample < query_count; ++sample) {
        const std::size_t point_index =
            (sample * 2654435761U) % filtered->size();
        neighbour_checks += tree.nearestKSearch(
            point_index, args.k, indices, distances);
      }
      knn_ms.push_back(
          std::chrono::duration<double, std::milli>(Clock::now() - knn_start)
              .count());

      const auto normals_start = Clock::now();
      pcl::PointCloud<pcl::Normal>::Ptr normals(
          new pcl::PointCloud<pcl::Normal>);
      pcl::NormalEstimation<Point, pcl::Normal> normal_estimator;
      normal_estimator.setInputCloud(filtered);
      pcl::search::KdTree<Point>::Ptr normal_tree(
          new pcl::search::KdTree<Point>);
      normal_estimator.setSearchMethod(normal_tree);
      normal_estimator.setRadiusSearch(1.0);
      normal_estimator.setKSearch(0);
      normal_estimator.compute(*normals);
      normal_points = normals->size();
      normals_ms.push_back(
          std::chrono::duration<double, std::milli>(
              Clock::now() - normals_start)
              .count());

      *map += *filtered;
      pcl::PointCloud<Point>::Ptr reduced_map(new pcl::PointCloud<Point>);
      pcl::VoxelGrid<Point> map_voxel;
      map_voxel.setInputCloud(map);
      map_voxel.setLeafSize(args.leaf * 0.8F, args.leaf * 0.8F,
                            args.leaf * 0.8F);
      map_voxel.filter(*reduced_map);
      map.swap(reduced_map);

      frame_ms.push_back(
          std::chrono::duration<double, std::milli>(Clock::now() - frame_start)
              .count());

      if (neighbour_checks == 0) {
        throw std::runtime_error("kNN workload produced no results");
      }
    }

    const double mean_frame =
        std::accumulate(frame_ms.begin(), frame_ms.end(), 0.0) / frame_ms.size();
    std::cout << std::fixed << std::setprecision(3);
    std::cout << "{\n";
    std::cout << "  \"input\": \"" << args.input << "\",\n";
    std::cout << "  \"source_points\": " << source->size() << ",\n";
    std::cout << "  \"filtered_points\": " << filtered_points << ",\n";
    std::cout << "  \"normal_points\": " << normal_points << ",\n";
    std::cout << "  \"map_points\": " << map->size() << ",\n";
    std::cout << "  \"frames\": " << args.frames << ",\n";
    std::cout << "  \"voxel_leaf_m\": " << args.leaf << ",\n";
    std::cout << "  \"frame_ms\": {\"mean\": " << mean_frame
              << ", \"p50\": " << percentile(frame_ms, 0.50)
              << ", \"p95\": " << percentile(frame_ms, 0.95)
              << ", \"max\": " << percentile(frame_ms, 1.0) << "},\n";
    std::cout << "  \"filter_ms\": {\"mean\": "
              << std::accumulate(filter_ms.begin(), filter_ms.end(), 0.0) /
                     filter_ms.size()
              << ", \"p95\": " << percentile(filter_ms, 0.95) << "},\n";
    std::cout << "  \"knn_ms\": {\"mean\": "
              << std::accumulate(knn_ms.begin(), knn_ms.end(), 0.0) /
                     knn_ms.size()
              << ", \"p95\": " << percentile(knn_ms, 0.95) << "},\n";
    std::cout << "  \"normals_ms\": {\"mean\": "
              << std::accumulate(normals_ms.begin(), normals_ms.end(), 0.0) /
                     normals_ms.size()
              << ", \"p95\": " << percentile(normals_ms, 0.95) << "},\n";
    std::cout << "  \"resident_memory_mib\": " << resident_memory_mib() << "\n";
    std::cout << "}\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "pointcloud_pipeline: " << error.what() << "\n";
    return 1;
  }
}

