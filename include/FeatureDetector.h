#ifndef FEATURE_DETECTOR_H
#define FEATURE_DETECTOR_H

#include <memory>
#include <opencv2/features2d.hpp>
#include <opencv2/opencv.hpp>
#include <vector>

namespace slam {

/**
 * @brief FeatureDetector handles feature detection, extraction, and matching
 *
 * This class uses ORB (Oriented FAST and Rotated BRIEF) features,
 * similar to ORB_SLAM2, for robust feature detection and tracking.
 */
class FeatureDetector {
public:
  /**
   * @brief Construct a new Feature Detector object
   * @param numFeatures Maximum number of features to detect (default: 1000)
   */
  explicit FeatureDetector(int numFeatures = 1000);

  /**
   * @brief Destroy the Feature Detector object
   */
  ~FeatureDetector();

  /**
   * @brief Detect and compute features in an image
   * @param image Input image (grayscale)
   * @param keypoints Output detected keypoints
   * @param descriptors Output feature descriptors
   */
  void detectAndCompute(const cv::Mat &image,
                        std::vector<cv::KeyPoint> &keypoints,
                        cv::Mat &descriptors);

  /**
   * @brief Match features between two frames
   * @param descriptors1 Descriptors from first frame
   * @param descriptors2 Descriptors from second frame
   * @param matches Output matches
   */
  void matchFeatures(const cv::Mat &descriptors1, const cv::Mat &descriptors2,
                     std::vector<cv::DMatch> &matches);

  /**
   * @brief Filter matches using ratio test and cross-check
   * @param matches Input matches
   * @param goodMatches Output filtered matches
   * @param ratioThreshold Lowe's ratio test threshold (default: 0.7)
   */
  void filterMatches(const std::vector<cv::DMatch> &matches,
                     std::vector<cv::DMatch> &goodMatches,
                     float ratioThreshold = 0.7f);

  /**
   * @brief Estimate camera motion using essential matrix
   * @param keypoints1 Keypoints from first frame
   * @param keypoints2 Keypoints from second frame
   * @param matches Good matches between frames
   * @param cameraMatrix Camera intrinsic matrix
   * @param R Output rotation matrix
   * @param t Output translation vector
   * @return true if motion estimation successful
   */
  bool estimateMotion(const std::vector<cv::KeyPoint> &keypoints1,
                      const std::vector<cv::KeyPoint> &keypoints2,
                      const std::vector<cv::DMatch> &matches,
                      const cv::Mat &cameraMatrix, cv::Mat &R, cv::Mat &t);

  /**
   * @brief Draw matches on image for visualization
   * @param img1 First image
   * @param keypoints1 Keypoints from first image
   * @param img2 Second image
   * @param keypoints2 Keypoints from second image
   * @param matches Matches to draw
   * @param outImg Output image with drawn matches
   */
  void
  drawMatches(const cv::Mat &img1, const std::vector<cv::KeyPoint> &keypoints1,
              const cv::Mat &img2, const std::vector<cv::KeyPoint> &keypoints2,
              const std::vector<cv::DMatch> &matches, cv::Mat &outImg) const;

private:
  cv::Ptr<cv::ORB> orb_;
  cv::Ptr<cv::BFMatcher> matcher_;
  int numFeatures_;

  // Helper function to convert keypoints to points
  void keypointsToPoints(const std::vector<cv::KeyPoint> &keypoints,
                         const std::vector<cv::DMatch> &matches,
                         std::vector<cv::Point2f> &points1,
                         std::vector<cv::Point2f> &points2) const;
};

} // namespace slam

#endif // FEATURE_DETECTOR_H
