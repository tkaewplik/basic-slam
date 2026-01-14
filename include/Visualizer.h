#ifndef VISUALIZER_H
#define VISUALIZER_H

#include "MapBuilder.h"
#include <memory>
#include <opencv2/opencv.hpp>
#include <string>

#ifdef USE_PANGOLIN
#include <pangolin/pangolin.h>
#endif

namespace slam {

/**
 * @brief Visualizer handles 3D visualization of the map and camera trajectory
 *
 * This class provides visualization capabilities using Pangolin (if available)
 * or simple OpenCV-based 2D projection as fallback.
 */
class Visualizer {
public:
  /**
   * @brief Construct a new Visualizer object
   * @param windowName Name of the visualization window
   */
  explicit Visualizer(const std::string &windowName = "SLAM Visualization");

  /**
   * @brief Destroy the Visualizer object
   */
  ~Visualizer();

  /**
   * @brief Initialize the visualizer
   * @return true if successful
   */
  bool initialize();

  /**
   * @brief Update visualization with current map state
   * @param mapPoints 3D points to visualize
   * @param trajectory Camera trajectory to visualize
   */
  void update(const std::vector<Point3D> &mapPoints,
              const std::vector<CameraPose> &trajectory);

  /**
   * @brief Draw current frame with features
   * @param frame Current video frame
   * @param keypoints Detected keypoints
   */
  void drawFrame(const cv::Mat &frame,
                 const std::vector<cv::KeyPoint> &keypoints);

  /**
   * @brief Check if visualization window should close
   * @return true if window should close
   */
  bool shouldClose() const;

  /**
   * @brief Save current visualization as image
   * @param filename Output filename
   * @return true if successful
   */
  bool saveVisualization(const std::string &filename) const;

  /**
   * @brief Enable/disable auto-rotation of 3D view
   * @param enable True to enable, false to disable
   */
  void setAutoRotation(bool enable);

private:
  std::string windowName_;
  bool usePangolin_;
  bool autoRotation_;

#ifdef USE_PANGOLIN
  std::unique_ptr<pangolin::OpenGlRenderState> s_cam_;
  std::unique_ptr<pangolin::View> d_cam_;

  // Pangolin-specific rendering
  void renderWithPangolin(const std::vector<Point3D> &mapPoints,
                          const std::vector<CameraPose> &trajectory);
  void drawCamera(const CameraPose &pose, float size = 0.1f);
#endif

  // OpenCV-based 2D projection fallback
  void renderWithOpenCV(const std::vector<Point3D> &mapPoints,
                        const std::vector<CameraPose> &trajectory);

  // Project 3D point to 2D for simple visualization
  cv::Point2f project3Dto2D(const Eigen::Vector3d &point,
                            const Eigen::Matrix3d &R,
                            const Eigen::Vector3d &t) const;

  // Current frame window
  void showFrameWindow(const cv::Mat &frame,
                       const std::vector<cv::KeyPoint> &keypoints);
};

} // namespace slam

#endif // VISUALIZER_H
