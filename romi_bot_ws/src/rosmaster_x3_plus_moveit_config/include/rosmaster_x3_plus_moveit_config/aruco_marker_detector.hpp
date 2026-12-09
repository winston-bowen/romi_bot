#pragma once

#include "rosmaster_x3_plus_moveit_config/i_marker_detector.hpp"

#include <opencv2/aruco.hpp>

#include <vector>

namespace rosmaster_x3_plus_moveit_config
{

// OpenCV's ArUco detector, for the AprilTag 36h11 family.
class ArucoMarkerDetector final : public IMarkerDetector
{
public:
  ArucoMarkerDetector();

  std::vector<Marker> detect(const cv::Mat & image) override;

private:
  cv::Ptr<cv::aruco::Dictionary> dictionary_;
  cv::Ptr<cv::aruco::DetectorParameters> parameters_;
};

}  // namespace rosmaster_x3_plus_moveit_config
