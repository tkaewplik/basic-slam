#include "VideoProcessor.h"
#include <iostream>

namespace slam {

VideoProcessor::VideoProcessor(const std::string &videoPath)
    : videoPath_(videoPath), currentFrameIndex_(0) {
  initializeDefaultCameraMatrix();
}

VideoProcessor::~VideoProcessor() {
  if (capture_.isOpened()) {
    capture_.release();
  }
}

bool VideoProcessor::open() {
  capture_.open(videoPath_);
  if (!capture_.isOpened()) {
    std::cerr << "Error: Cannot open video file: " << videoPath_ << std::endl;
    return false;
  }
  currentFrameIndex_ = 0;
  std::cout << "Video opened successfully: " << videoPath_ << std::endl;
  std::cout << "  Resolution: " << getFrameWidth() << "x" << getFrameHeight()
            << std::endl;
  std::cout << "  FPS: " << getFPS() << std::endl;
  std::cout << "  Total frames: " << getFrameCount() << std::endl;
  return true;
}

bool VideoProcessor::isOpened() const { return capture_.isOpened(); }

bool VideoProcessor::getNextFrame(cv::Mat &frame) {
  if (!capture_.isOpened()) {
    return false;
  }

  bool success = capture_.read(frame);
  if (success) {
    currentFrameIndex_++;
  }
  return success;
}

int VideoProcessor::getFrameCount() const {
  if (!capture_.isOpened()) {
    return 0;
  }
  return static_cast<int>(capture_.get(cv::CAP_PROP_FRAME_COUNT));
}

int VideoProcessor::getCurrentFrameIndex() const { return currentFrameIndex_; }

double VideoProcessor::getFPS() const {
  if (!capture_.isOpened()) {
    return 0.0;
  }
  return capture_.get(cv::CAP_PROP_FPS);
}

int VideoProcessor::getFrameWidth() const {
  if (!capture_.isOpened()) {
    return 0;
  }
  return static_cast<int>(capture_.get(cv::CAP_PROP_FRAME_WIDTH));
}

int VideoProcessor::getFrameHeight() const {
  if (!capture_.isOpened()) {
    return 0;
  }
  return static_cast<int>(capture_.get(cv::CAP_PROP_FRAME_HEIGHT));
}

void VideoProcessor::setCameraMatrix(const cv::Mat &K) {
  K.copyTo(cameraMatrix_);
}

cv::Mat VideoProcessor::getCameraMatrix() const {
  return cameraMatrix_.clone();
}

void VideoProcessor::reset() {
  if (capture_.isOpened()) {
    capture_.set(cv::CAP_PROP_POS_FRAMES, 0);
    currentFrameIndex_ = 0;
  }
}

void VideoProcessor::initializeDefaultCameraMatrix() {
  // Default camera matrix (will work reasonably for many videos)
  // Assumes principal point at center and focal length based on image diagonal
  // Users should provide actual calibration for better results
  cameraMatrix_ = (cv::Mat_<double>(3, 3) << 718.856, 0, 607.1928, 0, 718.856,
                   185.2157, 0, 0, 1);
}

} // namespace slam
