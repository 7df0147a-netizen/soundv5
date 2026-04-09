#include "lemlib/path.h"

#include "v5_cpp.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "lemlib/pose.h"

namespace lemlib {

namespace {

void setPathError(PathData& output, const char* message) {
  output.valid = false;
  ::snprintf(output.error, sizeof(output.error), "%s", message);
}

double normalizeSpeedValue(double rawSpeed) {
  if (rawSpeed <= 0.0) return 0.0;
  if (rawSpeed <= 1.0) return rawSpeed;
  if (rawSpeed <= 100.0) return clamp(rawSpeed / 100.0, 0.0, 1.0);
  return clamp(rawSpeed / 127.0, 0.0, 1.0);
}

bool parseLine(const char* line, PathPoint& point) {
  if (line == nullptr) return false;

  while (*line == ' ' || *line == '\t') ++line;
  if (*line == '\0' || *line == '#') return false;
  if (*line == '{' || *line == '[' || *line == '"') return false;
  if (std::strstr(line, "metadata") != nullptr || std::strstr(line, "robot") != nullptr) return false;

  char sanitized[256];
  std::size_t writeIndex = 0;
  for (const char* cursor = line; *cursor != '\0' && writeIndex + 1 < sizeof(sanitized); ++cursor) {
    const char current = *cursor;
    if (current == ',' || current == ';' || current == '\t') {
      sanitized[writeIndex++] = ' ';
      continue;
    }

    if ((current >= '0' && current <= '9') || current == ' ' || current == '-' || current == '+' || current == '.' || current == 'e' || current == 'E') {
      sanitized[writeIndex++] = current;
    } else if (current == '{' || current == '[' || current == '"') {
      return false;
    }
  }
  sanitized[writeIndex] = '\0';

  double values[4];
  int count = 0;
  char* cursor = sanitized;
  while (*cursor != '\0' && count < 4) {
    char* end = nullptr;
    const double parsed = std::strtod(cursor, &end);
    if (end == cursor) {
      ++cursor;
      continue;
    }
    values[count++] = parsed;
    cursor = end;
  }

  if (count < 2) return false;

  point.x = values[0];
  point.y = values[1];
  point.speed = count >= 3 ? normalizeSpeedValue(values[2]) : 1.0;
  point.heading = count >= 4 ? values[3] : 0.0;
  point.hasHeading = count >= 4;
  return true;
}

bool parsePathBuffer(const char* buffer, PathData& output) {
  output.clear();
  if (buffer == nullptr || *buffer == '\0') {
    setPathError(output, "Path file was empty.");
    return false;
  }

  char mutableBuffer[kMaxPathFileBytes + 1];
  ::snprintf(mutableBuffer, sizeof(mutableBuffer), "%s", buffer);

  char* savePtr = nullptr;
  char* line = ::strtok_r(mutableBuffer, "\r\n", &savePtr);
  while (line != nullptr) {
    if (*line == '{' || *line == '[' || std::strchr(line, '"') != nullptr) break;

    PathPoint point;
    if (parseLine(line, point)) {
      if (output.size >= kMaxPathPoints) {
        setPathError(output, "Path exceeded fixed point capacity.");
        return false;
      }
      output.points[output.size++] = point;
    }

    line = ::strtok_r(nullptr, "\r\n", &savePtr);
  }

  if (output.size < 2) {
    setPathError(output, "Path requires at least two waypoints.");
    return false;
  }

  output.valid = true;
  output.error[0] = '\0';
  return true;
}

bool tryLoadLocalFile(const PathAsset& asset, PathData& output) {
  FILE* file = std::fopen(asset.fileName, "rb");
  if (file == nullptr) return false;

  static char buffer[kMaxPathFileBytes + 1];
  const std::size_t bytesRead = std::fread(buffer, 1, kMaxPathFileBytes, file);
  std::fclose(file);

  buffer[bytesRead] = '\0';
  return parsePathBuffer(buffer, output);
}

}  // namespace

void PathData::clear() {
  size = 0;
  valid = false;
  error[0] = '\0';
}

bool loadPathAsset(const PathAsset& asset, PathData& output, vex::brain& brain) {
  output.clear();

  static unsigned char buffer[kMaxPathFileBytes + 1];

  if (brain.SDcard.isInserted() && brain.SDcard.exists(asset.fileName)) {
    const int bytesRead = brain.SDcard.loadfile(asset.fileName, buffer, static_cast<int>(kMaxPathFileBytes));
    if (bytesRead <= 0) {
      setPathError(output, "SD card path file could not be read.");
      return false;
    }

    buffer[bytesRead] = '\0';
    return parsePathBuffer(reinterpret_cast<const char*>(buffer), output);
  }

  if (tryLoadLocalFile(asset, output)) {
    return true;
  }

  setPathError(output, "Path file was not found on the SD card.");
  return false;
}

}  // namespace lemlib
