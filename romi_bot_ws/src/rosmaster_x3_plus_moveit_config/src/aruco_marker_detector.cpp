#include "rosmaster_x3_plus_moveit_config/aruco_marker_detector.hpp"

namespace rosmaster_x3_plus_moveit_config
{

ArucoMarkerDetector::ArucoMarkerDetector()
: dictionary_{cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11)},
  parameters_{cv::aruco::DetectorParameters::create()}
{
  // the tag is about 6 pixels a cell at the viewing distance: the corners of its contour are too
  // coarse to decode it
  parameters_->cornerRefinementMethod = cv::aruco::CORNER_REFINE_APRILTAG;
}

std::vector<Marker> ArucoMarkerDetector::detect(const cv::Mat & image)
{
  std::vector<std::vector<cv::Point2f>> corners;
  std::vector<int> ids;
  cv::aruco::detectMarkers(image, dictionary_, corners, ids, parameters_);
  std::vector<Marker> markers;
  for (std::size_t i = 0; i < ids.size(); ++i) {
    markers.push_back({ids[i], {corners[i][0], corners[i][1], corners[i][2], corners[i][3]}});
  }
  return markers;
}

}  // namespace rosmaster_x3_plus_moveit_config
