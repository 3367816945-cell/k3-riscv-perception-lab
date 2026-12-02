#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include <pcl/filters/extract_indices.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/common/centroid.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/search/kdtree.h>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace {

using Point = pcl::PointXYZI;

struct RawPoint {
  float x;
  float y;
  float z;
  float intensity;
};

struct Arguments {
  std::string input;
  std::string output_json;
  std::string output_pcd;
  float leaf{0.08F};
  float ground_threshold{0.06F};
  float clearance{0.10F};
  float cluster_tolerance{0.25F};
  int min_points{30};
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
    } else if (argument == "--json") {
      args.output_json = value();
    } else if (argument == "--pcd") {
      args.output_pcd = value();
    } else if (argument == "--leaf") {
      args.leaf = std::stof(value());
    } else if (argument == "--ground-threshold") {
      args.ground_threshold = std::stof(value());
    } else if (argument == "--clearance") {
      args.clearance = std::stof(value());
    } else if (argument == "--cluster-tolerance") {
      args.cluster_tolerance = std::stof(value());
    } else if (argument == "--min-points") {
      args.min_points = std::stoi(value());
    } else {
      throw std::runtime_error("unknown argument: " + argument);
    }
  }
  if (args.input.empty() || args.output_json.empty() || args.output_pcd.empty()) {
    throw std::runtime_error("--input, --json and --pcd are required");
  }
  return args;
}

pcl::PointCloud<Point>::Ptr load_pcd(const std::string& path) {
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
  if (count == 0) throw std::runtime_error("invalid PCD");
  std::vector<RawPoint> raw(count);
  input.read(reinterpret_cast<char*>(raw.data()),
             static_cast<std::streamsize>(raw.size() * sizeof(RawPoint)));
  if (!input) throw std::runtime_error("truncated PCD");
  pcl::PointCloud<Point>::Ptr cloud(new pcl::PointCloud<Point>);
  cloud->resize(count);
  for (std::size_t index = 0; index < count; ++index) {
    (*cloud)[index].x = raw[index].x;
    (*cloud)[index].y = raw[index].y;
    (*cloud)[index].z = raw[index].z;
    (*cloud)[index].intensity = raw[index].intensity;
  }
  return cloud;
}

void write_pcd(const std::string& path, const pcl::PointCloud<Point>& cloud) {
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
  for (const auto& point : cloud) {
    const RawPoint raw{point.x, point.y, point.z, point.intensity};
    output.write(reinterpret_cast<const char*>(&raw), sizeof(raw));
  }
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const Arguments args = parse_arguments(argc, argv);
    pcl::PointCloud<Point>::Ptr source = load_pcd(args.input);

    pcl::PointCloud<Point>::Ptr reduced(new pcl::PointCloud<Point>);
    pcl::VoxelGrid<Point> voxel;
    voxel.setInputCloud(source);
    voxel.setLeafSize(args.leaf, args.leaf, args.leaf);
    voxel.filter(*reduced);

    pcl::PointCloud<Point>::Ptr ground_candidates(new pcl::PointCloud<Point>);
    ground_candidates->reserve(reduced->size() / 2);
    for (const auto& point : *reduced) {
      // The sensor is mounted above the support surface. Restricting plane
      // fitting below the sensor prevents a ceiling or tabletop from being
      // selected as the floor.
      if (point.z <= -0.05F) ground_candidates->push_back(point);
    }

    pcl::SACSegmentation<Point> plane_segmentation;
    plane_segmentation.setOptimizeCoefficients(true);
    plane_segmentation.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);
    plane_segmentation.setMethodType(pcl::SAC_RANSAC);
    plane_segmentation.setAxis(Eigen::Vector3f(0.0F, 0.0F, 1.0F));
    plane_segmentation.setEpsAngle(10.0F * 3.14159265358979323846F / 180.0F);
    plane_segmentation.setDistanceThreshold(args.ground_threshold);
    plane_segmentation.setMaxIterations(1000);

    pcl::PointIndices::Ptr ground_inliers(new pcl::PointIndices);
    pcl::ModelCoefficients::Ptr plane_coefficients(new pcl::ModelCoefficients);
    plane_segmentation.setInputCloud(ground_candidates);
    plane_segmentation.segment(*ground_inliers, *plane_coefficients);
    if (ground_inliers->indices.empty()) {
      throw std::runtime_error("ground plane fitting failed");
    }

    const float a = plane_coefficients->values[0];
    const float b = plane_coefficients->values[1];
    const float c = plane_coefficients->values[2];
    const float d = plane_coefficients->values[3];
    if (std::abs(c) < 0.8F) {
      throw std::runtime_error("fitted plane is not horizontal");
    }
    const float ground_height = -d / c;

    pcl::PointCloud<Point>::Ptr obstacles(new pcl::PointCloud<Point>);
    obstacles->reserve(reduced->size());
    for (const auto& point : *reduced) {
      const float normalized_plane =
          (a * point.x + b * point.y + c * point.z + d) / std::abs(c);
      if (std::abs(normalized_plane) > args.clearance) {
        obstacles->push_back(point);
      }
    }
    if (obstacles->empty()) throw std::runtime_error("no obstacles above ground");

    pcl::search::KdTree<Point>::Ptr tree(new pcl::search::KdTree<Point>);
    tree->setInputCloud(obstacles);
    std::vector<pcl::PointIndices> cluster_indices;
    pcl::EuclideanClusterExtraction<Point> clustering;
    clustering.setInputCloud(obstacles);
    clustering.setSearchMethod(tree);
    clustering.setClusterTolerance(args.cluster_tolerance);
    clustering.setMinClusterSize(args.min_points);
    clustering.setMaxClusterSize(1000000);
    clustering.extract(cluster_indices);

    std::sort(cluster_indices.begin(), cluster_indices.end(),
              [](const auto& left, const auto& right) {
                return left.indices.size() > right.indices.size();
              });

    std::ofstream json(args.output_json);
    if (!json) throw std::runtime_error("could not open JSON output");
    json << std::fixed << std::setprecision(4);
    json << "{\n";
    json << "  \"input_points\": " << source->size() << ",\n";
    json << "  \"voxel_points\": " << reduced->size() << ",\n";
    json << "  \"obstacle_points\": " << obstacles->size() << ",\n";
    json << "  \"ground_plane\": {\"a\": " << a << ", \"b\": " << b
         << ", \"c\": " << c << ", \"d\": " << d
         << ", \"height_m\": " << ground_height << "},\n";
    json << "  \"cluster_count\": " << cluster_indices.size() << ",\n";
    json << "  \"clusters\": [\n";
    for (std::size_t cluster_id = 0; cluster_id < cluster_indices.size();
         ++cluster_id) {
      const auto& indices = cluster_indices[cluster_id].indices;
      Point minimum{std::numeric_limits<float>::max(),
                    std::numeric_limits<float>::max(),
                    std::numeric_limits<float>::max(),
                    0.0F};
      Point maximum{std::numeric_limits<float>::lowest(),
                    std::numeric_limits<float>::lowest(),
                    std::numeric_limits<float>::lowest(),
                    0.0F};
      Eigen::Vector4f centroid;
      pcl::compute3DCentroid(*obstacles, indices, centroid);
      for (const int index : indices) {
        const auto& point = (*obstacles)[index];
        minimum.x = std::min(minimum.x, point.x);
        minimum.y = std::min(minimum.y, point.y);
        minimum.z = std::min(minimum.z, point.z);
        maximum.x = std::max(maximum.x, point.x);
        maximum.y = std::max(maximum.y, point.y);
        maximum.z = std::max(maximum.z, point.z);
      }
      json << "    {\"id\": " << cluster_id << ", \"points\": "
           << indices.size() << ", \"center\": [" << centroid[0] << ", "
           << centroid[1] << ", " << centroid[2] << "], \"minimum\": ["
           << minimum.x << ", " << minimum.y << ", " << minimum.z
           << "], \"maximum\": [" << maximum.x << ", " << maximum.y << ", "
           << maximum.z << "], \"size\": [" << (maximum.x - minimum.x)
           << ", " << (maximum.y - minimum.y) << ", "
           << (maximum.z - minimum.z) << "]}";
      if (cluster_id + 1 != cluster_indices.size()) json << ",";
      json << "\n";
    }
    json << "  ]\n}\n";
    write_pcd(args.output_pcd, *obstacles);
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "obstacle_segmenter: " << error.what() << "\n";
    return 1;
  }
}

