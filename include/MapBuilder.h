#ifndef MAP_BUILDER_H
#define MAP_BUILDER_H

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <memory>
#include <opencv2/opencv.hpp>
#include <vector>

namespace slam {

/**
 * @brief Point3D represents a 3D point in the map
 */
struct Point3D {
  Eigen::Vector3d position;
  cv::Scalar color;
  int observations; // Number of times this point has been observed

  Point3D() : position(0, 0, 0), color(255, 255, 255), observations(0) {}
  Point3D(const Eigen::Vector3d &pos,
          const cv::Scalar &col = cv::Scalar(255, 255, 255))
      : position(pos), color(col), observations(1) {}
};

/**
 * @brief CameraPose represents camera position and orientation
 */
struct CameraPose {
  Eigen::Matrix3d rotation;
  Eigen::Vector3d translation;

  CameraPose()
      : rotation(Eigen::Matrix3d::Identity()),
        translation(Eigen::Vector3d::Zero()) {}

  CameraPose(const Eigen::Matrix3d &R, const Eigen::Vector3d &t)
      : rotation(R), translation(t) {}

  // Get transformation matrix
  Eigen::Matrix4d getTransformationMatrix() const {
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    T.block<3, 3>(0, 0) = rotation;
    T.block<3, 1>(0, 3) = translation;
    return T;
  }
};

/**
 * @brief MapBuilder constructs and maintains the 3D map
 *
 * This class triangulates 3D points from 2D feature correspondences
 * and maintains the map along with camera trajectory.
 */
class MapBuilder {
public:
  /**
   * @brief Construct a new Map Builder object
   */
  MapBuilder();

  /**
   * @brief Destroy the Map Builder object
   */
  ~MapBuilder();

  /**
   * @brief Initialize map with first frame
   * @param cameraMatrix Camera intrinsic matrix
   */
  void initialize(const cv::Mat &cameraMatrix);

  /**
   * @brief Add a new camera pose to trajectory
   * @param R Rotation matrix
   * @param t Translation vector
   */
  void addCameraPose(const cv::Mat &R, const cv::Mat &t);

  /**
   * @brief Triangulate 3D points from 2D correspondences
   * @param points1 2D points in first frame
   * @param points2 2D points in second frame
   * @param R Rotation from frame 1 to frame 2
   * @param t Translation from frame 1 to frame 2
   * @param colors Color values for the points (optional)
   */
  void triangulatePoints(const std::vector<cv::Point2f> &points1,
                         const std::vector<cv::Point2f> &points2,
                         const cv::Mat &R, const cv::Mat &t,
                         const std::vector<cv::Scalar> &colors = {});

  /**
   * @brief Get all 3D points in the map
   * @return Vector of 3D points
   */
  const std::vector<Point3D> &getMapPoints() const;

  /**
   * @brief Get camera trajectory
   * @return Vector of camera poses
   */
  const std::vector<CameraPose> &getCameraTrajectory() const;

  /**
   * @brief Get number of map points
   * @return Number of points
   */
  size_t getMapSize() const;

  /**
   * @brief Clear the map
   */
  void clear();

  /**
   * @brief Get current camera pose
   * @return Current camera pose
   */
  CameraPose getCurrentPose() const;

  /**
   * @brief Save map to file
   * @param filename Output filename
   * @return true if successful
   */
  bool saveMap(const std::string &filename) const;

private:
  std::vector<Point3D> mapPoints_;
  std::vector<CameraPose> cameraTrajectory_;
  cv::Mat cameraMatrix_;
  Eigen::Matrix3d K_; // Camera matrix in Eigen format

  // Convert OpenCV matrix to Eigen
  Eigen::Matrix3d cvMatToEigen3d(const cv::Mat &mat) const;
  Eigen::Vector3d cvMatToEigen3dVec(const cv::Mat &mat) const;

  // Check if triangulated point is valid
  bool isValidPoint(const Eigen::Vector3d &point) const;
};

} // namespace slam

#endif // MAP_BUILDER_H
