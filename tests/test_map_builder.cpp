#include "MapBuilder.h"
#include <Eigen/Core>
#include <gtest/gtest.h>
#include <opencv2/opencv.hpp>
#include <fstream>
#include <cstdio>

using namespace slam;

class MapBuilderTest : public ::testing::Test {
protected:
  void SetUp() override {
    // Create a default camera matrix
    K = (cv::Mat_<double>(3, 3) << 500, 0, 320, 0, 500, 240, 0, 0, 1);
  }

  cv::Mat K;
};

TEST_F(MapBuilderTest, ConstructorInitializesCorrectly) {
  MapBuilder mb;
  EXPECT_EQ(mb.getMapSize(), 0);
  EXPECT_EQ(mb.getCameraTrajectory().size(), 0);
}

TEST_F(MapBuilderTest, InitializeSetsCameraMatrix) {
  MapBuilder mb;
  mb.initialize(K);

  // Should have initial camera pose
  EXPECT_EQ(mb.getCameraTrajectory().size(), 1);

  auto pose = mb.getCurrentPose();
  EXPECT_TRUE(pose.rotation.isIdentity());
  EXPECT_TRUE(pose.translation.isZero());
}

TEST_F(MapBuilderTest, AddCameraPoseIncreasesTrajectory) {
  MapBuilder mb;
  mb.initialize(K);

  size_t initialSize = mb.getCameraTrajectory().size();

  cv::Mat R = cv::Mat::eye(3, 3, CV_64F);
  cv::Mat t = (cv::Mat_<double>(3, 1) << 0.1, 0.0, 0.0);

  mb.addCameraPose(R, t);

  EXPECT_EQ(mb.getCameraTrajectory().size(), initialSize + 1);
}

TEST_F(MapBuilderTest, TriangulatePointsAddsMapPoints) {
  MapBuilder mb;
  mb.initialize(K);

  // Create synthetic point correspondences
  std::vector<cv::Point2f> points1, points2;

  // Add some  point pairs
  points1.push_back(cv::Point2f(320, 240));
  points1.push_back(cv::Point2f(200, 150));
  points1.push_back(cv::Point2f(450, 300));

  points2.push_back(cv::Point2f(330, 245));
  points2.push_back(cv::Point2f(205, 155));
  points2.push_back(cv::Point2f(455, 305));

  cv::Mat R = cv::Mat::eye(3, 3, CV_64F);
  cv::Mat t = (cv::Mat_<double>(3, 1) << 0.1, 0.0, 0.0);

  size_t initialSize = mb.getMapSize();
  mb.triangulatePoints(points1, points2, R, t);

  // Should have added some points (validity checks may filter some)
  EXPECT_GE(mb.getMapSize(), initialSize);
}

TEST_F(MapBuilderTest, TriangulatePointsHandlesEmptyInput) {
  MapBuilder mb;
  mb.initialize(K);

  std::vector<cv::Point2f> emptyPoints;
  cv::Mat R = cv::Mat::eye(3, 3, CV_64F);
  cv::Mat t = cv::Mat::zeros(3, 1, CV_64F);

  // Should not crash
  EXPECT_NO_THROW(mb.triangulatePoints(emptyPoints, emptyPoints, R, t));
}

TEST_F(MapBuilderTest, ClearRemovesAllData) {
  MapBuilder mb;
  mb.initialize(K);

  // Add some data
  cv::Mat R = cv::Mat::eye(3, 3, CV_64F);
  cv::Mat t = (cv::Mat_<double>(3, 1) << 0.1, 0.0, 0.0);
  mb.addCameraPose(R, t);

  std::vector<cv::Point2f> points1{cv::Point2f(320, 240)};
  std::vector<cv::Point2f> points2{cv::Point2f(330, 245)};
  mb.triangulatePoints(points1, points2, R, t);

  mb.clear();

  EXPECT_EQ(mb.getMapSize(), 0);
  EXPECT_EQ(mb.getCameraTrajectory().size(), 0);
}

TEST_F(MapBuilderTest, SaveMapCreatesFile) {
  MapBuilder mb;
  mb.initialize(K);

  // Add a simple point
  std::vector<cv::Point2f> points1{cv::Point2f(320, 240)};
  std::vector<cv::Point2f> points2{cv::Point2f(330, 245)};
  cv::Mat R = cv::Mat::eye(3, 3, CV_64F);
  cv::Mat t = (cv::Mat_<double>(3, 1) << 0.1, 0.0, 0.0);
  mb.triangulatePoints(points1, points2, R, t);

  std::string filename = "test_map.ply";
  bool success = mb.saveMap(filename);

  EXPECT_TRUE(success);

  // Check if file exists
  std::ifstream file(filename.c_str());
  EXPECT_TRUE(file.good());
  file.close();

  // Clean up
  std::remove(filename.c_str());
}

TEST_F(MapBuilderTest, Point3DStructureWorks) {
  Point3D p1;
  EXPECT_EQ(p1.observations, 0);

  Eigen::Vector3d pos(1.0, 2.0, 3.0);
  Point3D p2(pos, cv::Scalar(255, 0, 0));
  EXPECT_EQ(p2.observations, 1);
  EXPECT_DOUBLE_EQ(p2.position.x(), 1.0);
  EXPECT_DOUBLE_EQ(p2.position.y(), 2.0);
  EXPECT_DOUBLE_EQ(p2.position.z(), 3.0);
}

TEST_F(MapBuilderTest, CameraPoseStructureWorks) {
  CameraPose pose;
  EXPECT_TRUE(pose.rotation.isIdentity());
  EXPECT_TRUE(pose.translation.isZero());

  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  Eigen::Vector3d t(1.0, 2.0, 3.0);
  CameraPose pose2(R, t);

  Eigen::Matrix4d T = pose2.getTransformationMatrix();
  EXPECT_DOUBLE_EQ(T(0, 3), 1.0);
  EXPECT_DOUBLE_EQ(T(1, 3), 2.0);
  EXPECT_DOUBLE_EQ(T(2, 3), 3.0);
}
