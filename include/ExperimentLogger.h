#ifndef EXPERIMENT_LOGGER_H_
#define EXPERIMENT_LOGGER_H_

#include <string>
#include <ostream>
#include <vector>
#include <algorithm>

namespace ORB_SLAM2 {

struct FrameInfo {
public:
  size_t frameNum = 0;
  double timestamp = 0.0;
  double processingTime = 0.0;
  size_t numKeypointsLeft = 0;
  size_t numKeypointsRight = 0;
  size_t numMatches = 0;
  bool isKeyframe = false;
  bool loopClosureDetected = false;
  int trackingState = 2; // OK
  bool isBad = false;
  size_t totalNumKeyframes = 0;
  size_t numMapMatches = 0;
  size_t totalNumMapPoints = 0;

  /**
   * @brief Returns the csv file header line, without a newline.
   * 
   * @return std::string 
   */
  inline static std::string csvHeader() {
    return "frame_number,timestamp,processing_time,num_keypoints_left,num_keypoints_right,num_matches,is_keyframe,loop_closure_detected,tracking_state,is_bad,total_num_keyframes,num_map_matches,total_num_map_points";
  };

  /**
   * @brief Convert the instance to a CSV file row, without a newline.
   * 
   * @return std::string 
   */
  std::string toCsvRow() const;
};

class ExperimentLogger {
public:
  ExperimentLogger(const std::string &name);
  /**
   * @brief Sets the name of the experiment to a datetime stamp
   * 
   */
  ExperimentLogger();

  /**
   * @brief Writes the instance to a stream in CSV format.
   * 
   * @param stream 
   * @param logger 
   */
  friend std::ostream& operator<<(std::ostream& stream, const ExperimentLogger &logger);

  /**
   * @brief Returns the number of rows that would be written to a csv file excluding the header.
   * 
   * @return const size_t 
   */
  const inline size_t numRows() const {
    return _frames.size();
  }

  inline void log(const FrameInfo& frameInfo) {
    _frames.push_back(frameInfo);
  }

  inline const std::string& name() const {
    return _name;
  }


  void setBad(int id, bool bad);
  void setLoopClosureDetected(int id, bool detected);

private:
  std::vector<FrameInfo> _frames;
  std::string _name;

  inline std::vector<FrameInfo>::iterator findFrameById(int id) {
      auto it = std::find_if(
        _frames.begin(),
        _frames.end(),
        [id](const FrameInfo& frame) {
          return frame.frameNum == id;
        }
    );
    return it;
  }
};

}  // namespace ORB_SLAM2

#endif  // EXPERIMENT_LOGGER_H_