#pragma once

#include <cstddef>

namespace vex {
class brain;
}

namespace lemlib {

constexpr std::size_t kMaxPathPoints = 256;
constexpr std::size_t kMaxPathFileBytes = 24576;

struct PathAsset {
  const char* name;
  const char* fileName;

  constexpr PathAsset(const char* assetName, const char* assetFile)
      : name(assetName), fileName(assetFile) {}
};

#define PATH_ASSET(name, file_name) const ::lemlib::PathAsset name{#name, file_name}

struct PathPoint {
  double x;
  double y;
  double speed;
  double heading;
  bool hasHeading;

  PathPoint() : x(0.0), y(0.0), speed(1.0), heading(0.0), hasHeading(false) {}
};

struct PathData {
  PathPoint points[kMaxPathPoints];
  std::size_t size;
  bool valid;
  char error[96];

  void clear();
};

bool loadPathAsset(const PathAsset& asset, PathData& output, vex::brain& brain);

}  // namespace lemlib
