#include "ExperimentLogger.h"
#include <ctime>
#include <iomanip>
#include <sstream>

namespace ORB_SLAM2 {

std::string FrameInfo::toCsvRow() const {
  std::stringstream stream; 
  stream << frameNum << "," << timestamp << "," << processingTime << "," << numKeypointsLeft << ",";
  stream << numKeypointsRight << "," << numMatches << "," << isKeyframe << "," << loopClosureDetected << ",";
  stream << trackingState << "," << isBad << "," << totalNumKeyframes << "," << numMapMatches << ",";
  stream << totalNumMapPoints;
  return stream.str();
}

ExperimentLogger::ExperimentLogger(const std::string& name) {
    auto t = std::time(nullptr);
    std::tm tm{};
    localtime_r(&t, &tm);
    std::ostringstream oss;
    oss << std::setfill('0')
        << std::setw(2) << tm.tm_mday << "_"
        << std::setw(2) << (tm.tm_mon + 1) << "_"
        << (tm.tm_year + 1900) << "__"
        << std::setw(2) << tm.tm_hour << "_"
        << std::setw(2) << tm.tm_min << "_"
        << std::setw(2) << tm.tm_sec;
    _name = name + "_" + oss.str();
}

ExperimentLogger::ExperimentLogger() : ExperimentLogger("experiment") {
}

std::ostream& operator<<(std::ostream &stream, const ExperimentLogger &logger) {
  stream << FrameInfo::csvHeader() << std::endl;
  for (const auto &info : logger._frames) {
    stream << info.toCsvRow() << std::endl;
  }
  return stream;
}

void ExperimentLogger::setBad(int id, bool bad) {
  auto it = findFrameById(id);
  if (it != _frames.end()) {
    (*it).isBad = bad;
  }
}

void ExperimentLogger::setLoopClosureDetected(int id, bool detected) {
  auto it = findFrameById(id);
  if (it != _frames.end()) {
    (*it).loopClosureDetected = detected;
  }
}

}  // namespace ORB_SLAM2
