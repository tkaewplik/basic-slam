#include "FeatureDetector.h"
#include <algorithm>
#include <iostream>

namespace slam {

FeatureDetector::FeatureDetector(int numFeatures) : numFeatures_(numFeatures) {
  // Create ORB detector with specified parameters
  // Similar to ORB_SLAM2 configuration
  orb_ = cv::ORB::create(numFeatures,           // Number of features
                         1.2f,                  // Scale factor
                         8,                     // Number of pyramid levels
                         31,                    // Edge threshold
                         0,                     // First pyramid level
                         2,                     // WTA_K (2 for BRIEF)
                         cv::ORB::HARRIS_SCORE, // Score type
                         31,                    // Patch size
                         20                     // Fast threshold
  );

  // Create Brute Force matcher for binary descriptors
  matcher_ = cv::BFMatcher::create(cv::NORM_HAMMING, true);
}

FeatureDetector::~FeatureDetector() {}

void FeatureDetector::detectAndCompute(const cv::Mat &image,
                                       std::vector<cv::KeyPoint> &keypoints,
                                       cv::Mat &descriptors) {
  if (image.empty()) {
    std::cerr << "Error: Empty image in detectAndCompute" << std::endl;
    return;
  }

  // Convert to grayscale if needed
  cv::Mat gray;
  if (image.channels() == 3) {
    cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
  } else {
    gray = image;
  }

  // Detect ORB features and compute descriptors
  orb_->detectAndCompute(gray, cv::noArray(), keypoints, descriptors);

  std::cout << "  Detected " << keypoints.size() << " features" << std::endl;
}

void FeatureDetector::matchFeatures(const cv::Mat &descriptors1,
                                    const cv::Mat &descriptors2,
                                    std::vector<cv::DMatch> &matches) {
  if (descriptors1.empty() || descriptors2.empty()) {
    std::cerr << "Error: Empty descriptors in matchFeatures" << std::endl;
    return;
  }

  // Match features using brute force matcher
  matcher_->match(descriptors1, descriptors2, matches);
}

void FeatureDetector::filterMatches(const std::vector<cv::DMatch> &matches,
                                    std::vector<cv::DMatch> &goodMatches,
                                    float ratioThreshold) {
  if (matches.empty()) {
    return;
  }

  // Sort matches by distance
  std::vector<cv::DMatch> sortedMatches = matches;
  std::sort(sortedMatches.begin(), sortedMatches.end(),
            [](const cv::DMatch &a, const cv::DMatch &b) {
              return a.distance < b.distance;
            });

  // Keep only good matches (distance-based filtering)
  // Take top matches with distance less than threshold
  float maxDist = 0;
  float minDist = sortedMatches[0].distance;

  for (const auto &match : sortedMatches) {
    if (match.distance > maxDist)
      maxDist = match.distance;
  }

  float threshold = std::max(2.0f * minDist, 30.0f);

  goodMatches.clear();
  for (const auto &match : sortedMatches) {
    if (match.distance < threshold) {
      goodMatches.push_back(match);
    }
  }

  std::cout << "  Filtered matches: " << matches.size() << " -> "
            << goodMatches.size() << std::endl;
}

bool FeatureDetector::estimateMotion(
    const std::vector<cv::KeyPoint> &keypoints1,
    const std::vector<cv::KeyPoint> &keypoints2,
    const std::vector<cv::DMatch> &matches, const cv::Mat &cameraMatrix,
    cv::Mat &R, cv::Mat &t) {
  if (matches.size() < 8) {
    std::cerr
        << "Error: Not enough matches for motion estimation (need at least 8)"
        << std::endl;
    return false;
  }

  // Convert keypoints to points
  std::vector<cv::Point2f> points1, points2;
  keypointsToPoints(keypoints1, matches, points1, points2);

  // Compute essential matrix
  cv::Mat mask;
  cv::Mat E = cv::findEssentialMat(points1, points2, cameraMatrix, cv::RANSAC,
                                   0.999, 1.0, mask);

  if (E.empty()) {
    std::cerr << "Error: Failed to compute essential matrix" << std::endl;
    return false;
  }

  // Recover pose from essential matrix
  int inliers = cv::recoverPose(E, points1, points2, cameraMatrix, R, t, mask);

  std::cout << "  Motion estimation: " << inliers << " inliers" << std::endl;

  return inliers > 10; // Require at least 10 inliers for valid pose
}

void FeatureDetector::drawMatches(const cv::Mat &img1,
                                  const std::vector<cv::KeyPoint> &keypoints1,
                                  const cv::Mat &img2,
                                  const std::vector<cv::KeyPoint> &keypoints2,
                                  const std::vector<cv::DMatch> &matches,
                                  cv::Mat &outImg) const {
  cv::drawMatches(img1, keypoints1, img2, keypoints2, matches, outImg,
                  cv::Scalar::all(-1), cv::Scalar::all(-1), std::vector<char>(),
                  cv::DrawMatchesFlags::NOT_DRAW_SINGLE_POINTS);
}

void FeatureDetector::keypointsToPoints(
    const std::vector<cv::KeyPoint> &keypoints,
    const std::vector<cv::DMatch> &matches, std::vector<cv::Point2f> &points1,
    std::vector<cv::Point2f> &points2) const {
  points1.clear();
  points2.clear();

  for (const auto &match : matches) {
    points1.push_back(keypoints[match.queryIdx].pt);
    points2.push_back(keypoints[match.trainIdx].pt);
  }
}

} // namespace slam
