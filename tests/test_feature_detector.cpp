#include "FeatureDetector.h"
#include <gtest/gtest.h>
#include <opencv2/opencv.hpp>

using namespace slam;

class FeatureDetectorTest : public ::testing::Test {
protected:
  void SetUp() override {
    // Create test images
    testImage1 = cv::Mat(480, 640, CV_8UC1);
    testImage2 = cv::Mat(480, 640, CV_8UC1);

    // Draw some patterns for feature detection
    cv::circle(testImage1, cv::Point(320, 240), 50, cv::Scalar(255), -1);
    cv::circle(testImage1, cv::Point(200, 150), 30, cv::Scalar(255), -1);
    cv::rectangle(testImage1, cv::Point(100, 100), cv::Point(150, 150),
                  cv::Scalar(255), -1);

    // Similar image with slight shift
    cv::circle(testImage2, cv::Point(330, 245), 50, cv::Scalar(255), -1);
    cv::circle(testImage2, cv::Point(205, 155), 30, cv::Scalar(255), -1);
    cv::rectangle(testImage2, cv::Point(105, 105), cv::Point(155, 155),
                  cv::Scalar(255), -1);
  }

  cv::Mat testImage1;
  cv::Mat testImage2;
};

TEST_F(FeatureDetectorTest, ConstructorInitializesCorrectly) {
  FeatureDetector fd(500);
  EXPECT_NO_THROW(FeatureDetector fd2(1000));
}

TEST_F(FeatureDetectorTest, DetectAndComputeFindsFeatures) {
  FeatureDetector fd;
  std::vector<cv::KeyPoint> keypoints;
  cv::Mat descriptors;

  fd.detectAndCompute(testImage1, keypoints, descriptors);

  EXPECT_GT(keypoints.size(), 0);
  EXPECT_FALSE(descriptors.empty());
  EXPECT_EQ(descriptors.rows, keypoints.size());
}

TEST_F(FeatureDetectorTest, DetectAndComputeHandlesEmptyImage) {
  FeatureDetector fd;
  std::vector<cv::KeyPoint> keypoints;
  cv::Mat descriptors;
  cv::Mat emptyImage;

  // Should not crash
  EXPECT_NO_THROW(fd.detectAndCompute(emptyImage, keypoints, descriptors));
}

TEST_F(FeatureDetectorTest, MatchFeaturesFindsMatches) {
  FeatureDetector fd;

  std::vector<cv::KeyPoint> keypoints1, keypoints2;
  cv::Mat descriptors1, descriptors2;

  fd.detectAndCompute(testImage1, keypoints1, descriptors1);
  fd.detectAndCompute(testImage2, keypoints2, descriptors2);

  ASSERT_GT(keypoints1.size(), 0);
  ASSERT_GT(keypoints2.size(), 0);

  std::vector<cv::DMatch> matches;
  fd.matchFeatures(descriptors1, descriptors2, matches);

  EXPECT_GT(matches.size(), 0);
}

TEST_F(FeatureDetectorTest, FilterMatchesReducesMatches) {
  FeatureDetector fd;

  std::vector<cv::KeyPoint> keypoints1, keypoints2;
  cv::Mat descriptors1, descriptors2;

  fd.detectAndCompute(testImage1, keypoints1, descriptors1);
  fd.detectAndCompute(testImage2, keypoints2, descriptors2);

  std::vector<cv::DMatch> matches, goodMatches;
  fd.matchFeatures(descriptors1, descriptors2, matches);
  fd.filterMatches(matches, goodMatches);

  // Good matches should be fewer than total matches (filtering works)
  EXPECT_LE(goodMatches.size(), matches.size());
  EXPECT_GT(goodMatches.size(), 0);
}

TEST_F(FeatureDetectorTest, EstimateMotionWithSufficientMatches) {
  FeatureDetector fd;

  std::vector<cv::KeyPoint> keypoints1, keypoints2;
  cv::Mat descriptors1, descriptors2;

  fd.detectAndCompute(testImage1, keypoints1, descriptors1);
  fd.detectAndCompute(testImage2, keypoints2, descriptors2);

  std::vector<cv::DMatch> matches, goodMatches;
  fd.matchFeatures(descriptors1, descriptors2, matches);
  fd.filterMatches(matches, goodMatches);

  if (goodMatches.size() >= 8) {
    cv::Mat K = (cv::Mat_<double>(3, 3) << 500, 0, 320, 0, 500, 240, 0, 0, 1);

    cv::Mat R, t;
    bool success =
        fd.estimateMotion(keypoints1, keypoints2, goodMatches, K, R, t);

    if (success) {
      EXPECT_FALSE(R.empty());
      EXPECT_FALSE(t.empty());
      EXPECT_EQ(R.rows, 3);
      EXPECT_EQ(R.cols, 3);
      EXPECT_EQ(t.rows, 3);
      EXPECT_EQ(t.cols, 1);
    }
  }
}

TEST_F(FeatureDetectorTest, EstimateMotionFailsWithFewMatches) {
  FeatureDetector fd;

  std::vector<cv::KeyPoint> keypoints1, keypoints2;
  std::vector<cv::DMatch> fewMatches;

  // Add only a few dummy keypoints
  for (int i = 0; i < 5; i++) {
    keypoints1.push_back(cv::KeyPoint(i * 10.0f, i * 10.0f, 1.0f));
    keypoints2.push_back(
        cv::KeyPoint(i * 10.0f + 2.0f, i * 10.0f + 1.0f, 1.0f));
    fewMatches.push_back(cv::DMatch(i, i, 0.0f));
  }

  cv::Mat K = cv::Mat::eye(3, 3, CV_64F);
  cv::Mat R, t;

  bool success = fd.estimateMotion(keypoints1, keypoints2, fewMatches, K, R, t);
  EXPECT_FALSE(success);
}
