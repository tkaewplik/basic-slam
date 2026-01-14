#include "MapBuilder.h"
#include <algorithm>
#include <fstream>
#include <iostream>

namespace slam {

MapBuilder::MapBuilder() {
  cameraMatrix_ = cv::Mat::eye(3, 3, CV_64F);
  K_ = Eigen::Matrix3d::Identity();
}

MapBuilder::~MapBuilder() {}

void MapBuilder::initialize(const cv::Mat &cameraMatrix) {
  cameraMatrix.copyTo(cameraMatrix_);
  K_ = cvMatToEigen3d(cameraMatrix_);

  // Add initial camera pose at origin
  CameraPose initialPose;
  cameraTrajectory_.push_back(initialPose);

  std::cout << "MapBuilder initialized with camera matrix:" << std::endl;
  std::cout << K_ << std::endl;
}

void MapBuilder::addCameraPose(const cv::Mat &R, const cv::Mat &t) {
  Eigen::Matrix3d R_eigen = cvMatToEigen3d(R);
  Eigen::Vector3d t_eigen = cvMatToEigen3dVec(t);

  // Compose with previous pose to get absolute pose
  if (!cameraTrajectory_.empty()) {
    const CameraPose &prevPose = cameraTrajectory_.back();

    // New absolute rotation and translation
    Eigen::Matrix3d R_abs = prevPose.rotation * R_eigen;
    Eigen::Vector3d t_abs = prevPose.rotation * t_eigen + prevPose.translation;

    cameraTrajectory_.push_back(CameraPose(R_abs, t_abs));
  } else {
    cameraTrajectory_.push_back(CameraPose(R_eigen, t_eigen));
  }

  std::cout << "Added camera pose #" << cameraTrajectory_.size()
            << ", position: ["
            << cameraTrajectory_.back().translation.transpose() << "]"
            << std::endl;
}

void MapBuilder::triangulatePoints(const std::vector<cv::Point2f> &points1,
                                   const std::vector<cv::Point2f> &points2,
                                   const cv::Mat &R, const cv::Mat &t,
                                   const std::vector<cv::Scalar> &colors) {
  if (points1.size() != points2.size() || points1.empty()) {
    std::cerr << "Error: Invalid point correspondences for triangulation"
              << std::endl;
    return;
  }

  // Create projection matrices
  cv::Mat P1 = cv::Mat::eye(3, 4, CV_64F);
  cv::Mat P2 = cv::Mat::eye(3, 4, CV_64F);

  // P1 = K * [I | 0]
  cameraMatrix_.copyTo(P1(cv::Rect(0, 0, 3, 3)));

  // P2 = K * [R | t]
  cv::Mat RT;
  cv::hconcat(R, t, RT);
  P2 = cameraMatrix_ * RT;

  // Triangulate points
  cv::Mat points4D;
  cv::triangulatePoints(P1, P2, points1, points2, points4D);

  // Convert to 3D and add to map
  int validPoints = 0;
  for (int i = 0; i < points4D.cols; i++) {
    // Convert from homogeneous to 3D
    cv::Mat point = points4D.col(i);
    Eigen::Vector3d point3D(point.at<float>(0) / point.at<float>(3),
                            point.at<float>(1) / point.at<float>(3),
                            point.at<float>(2) / point.at<float>(3));

    // Check if point is valid (in front of camera, reasonable depth)
    if (isValidPoint(point3D)) {
      cv::Scalar color =
          colors.empty()
              ? cv::Scalar(255, 255, 255)
              : (i < colors.size() ? colors[i] : cv::Scalar(255, 255, 255));
      mapPoints_.push_back(Point3D(point3D, color));
      validPoints++;
    }
  }

  std::cout << "Triangulated " << validPoints
            << " valid points (total map: " << mapPoints_.size() << " points)"
            << std::endl;
}

const std::vector<Point3D> &MapBuilder::getMapPoints() const {
  return mapPoints_;
}

const std::vector<CameraPose> &MapBuilder::getCameraTrajectory() const {
  return cameraTrajectory_;
}

size_t MapBuilder::getMapSize() const { return mapPoints_.size(); }

void MapBuilder::clear() {
  mapPoints_.clear();
  cameraTrajectory_.clear();
}

CameraPose MapBuilder::getCurrentPose() const {
  if (cameraTrajectory_.empty()) {
    return CameraPose();
  }
  return cameraTrajectory_.back();
}

bool MapBuilder::saveMap(const std::string &filename) const {
  std::ofstream file(filename);
  if (!file.is_open()) {
    std::cerr << "Error: Cannot open file for writing: " << filename
              << std::endl;
    return false;
  }

  // Save map points in PLY format
  file << "ply\n";
  file << "format ascii 1.0\n";
  file << "element vertex " << mapPoints_.size() << "\n";
  file << "property float x\n";
  file << "property float y\n";
  file << "property float z\n";
  file << "property uchar red\n";
  file << "property uchar green\n";
  file << "property uchar blue\n";
  file << "end_header\n";

  for (const auto &point : mapPoints_) {
    file << point.position.x() << " " << point.position.y() << " "
         << point.position.z() << " " << static_cast<int>(point.color[2]) << " "
         << static_cast<int>(point.color[1]) << " "
         << static_cast<int>(point.color[0]) << "\n";
  }

  file.close();
  std::cout << "Map saved to: " << filename << std::endl;
  return true;
}

Eigen::Matrix3d MapBuilder::cvMatToEigen3d(const cv::Mat &mat) const {
  Eigen::Matrix3d eigenMat;
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      eigenMat(i, j) = mat.at<double>(i, j);
    }
  }
  return eigenMat;
}

Eigen::Vector3d MapBuilder::cvMatToEigen3dVec(const cv::Mat &mat) const {
  return Eigen::Vector3d(mat.at<double>(0), mat.at<double>(1),
                         mat.at<double>(2));
}

bool MapBuilder::isValidPoint(const Eigen::Vector3d &point) const {
  // Check if point is in front of camera (positive Z)
  if (point.z() < 0.1) {
    return false;
  }

  // Check if point is within reasonable depth range
  if (point.z() > 100.0) {
    return false;
  }

  // Check for NaN or infinite values
  if (!point.allFinite()) {
    return false;
  }

  return true;
}

} // namespace slam
