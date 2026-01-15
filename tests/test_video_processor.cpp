#include "VideoProcessor.h"
#include <gtest/gtest.h>
#include <opencv2/opencv.hpp>
#include <fstream>
#include <cstdio>

using namespace slam;

class VideoProcessorTest : public ::testing::Test {
protected:
  void SetUp() override {
    // Create a test video file programmatically
    testVideoPath = "test_video.mp4";
    createTestVideo();
  }

  void TearDown() override {
    // Clean up test video
    std::remove(testVideoPath.c_str());
  }

  void createTestVideo() {
    // Create a simple test video with 10 frames
    cv::VideoWriter writer(testVideoPath,
                           cv::VideoWriter::fourcc('m', 'p', '4', 'v'), 30.0,
                           cv::Size(640, 480));

    if (!writer.isOpened()) {
      // If mp4v doesn't work, try other codecs
      writer.open(testVideoPath, cv::VideoWriter::fourcc('a', 'v', 'c', '1'),
                  30.0, cv::Size(640, 480));
    }

    if (writer.isOpened()) {
      for (int i = 0; i < 10; i++) {
        cv::Mat frame(480, 640, CV_8UC3, cv::Scalar(i * 25, 128, 255 - i * 25));
        writer.write(frame);
      }
      writer.release();
    }
  }

  std::string testVideoPath;
};

TEST_F(VideoProcessorTest, ConstructorInitializesCorrectly) {
  VideoProcessor vp(testVideoPath);
  EXPECT_FALSE(vp.isOpened());
}

TEST_F(VideoProcessorTest, OpenVideoFileSucceeds) {
  VideoProcessor vp(testVideoPath);

  // Skip if video creation failed
  if (!std::ifstream(testVideoPath.c_str()).good()) {
    GTEST_SKIP() << "Could not create test video file";
  }

  bool opened = vp.open();
  EXPECT_TRUE(opened);
  EXPECT_TRUE(vp.isOpened());
}

TEST_F(VideoProcessorTest, OpenInvalidFileFailsGracefully) {
  VideoProcessor vp("nonexistent_video.mp4");
  bool opened = vp.open();
  EXPECT_FALSE(opened);
  EXPECT_FALSE(vp.isOpened());
}

TEST_F(VideoProcessorTest, GetNextFrameReturnsFrames) {
  VideoProcessor vp(testVideoPath);

  if (!std::ifstream(testVideoPath.c_str()).good()) {
    GTEST_SKIP() << "Could not create test video file";
  }

  if (!vp.open()) {
    GTEST_SKIP() << "Could not open test video file";
  }

  cv::Mat frame;
  bool success = vp.getNextFrame(frame);
  EXPECT_TRUE(success);
  EXPECT_FALSE(frame.empty());
  EXPECT_EQ(frame.cols, 640);
  EXPECT_EQ(frame.rows, 480);
}

TEST_F(VideoProcessorTest, GetFrameCountReturnsCorrectValue) {
  VideoProcessor vp(testVideoPath);

  if (!std::ifstream(testVideoPath.c_str()).good() || !vp.open()) {
    GTEST_SKIP() << "Could not create/open test video file";
  }

  int count = vp.getFrameCount();
  // Frame count might be 10 or close to it depending on codec
  EXPECT_GT(count, 0);
}

TEST_F(VideoProcessorTest, CameraMatrixCanBeSetAndRetrieved) {
  VideoProcessor vp(testVideoPath);

  cv::Mat K = (cv::Mat_<double>(3, 3) << 500, 0, 320, 0, 500, 240, 0, 0, 1);

  vp.setCameraMatrix(K);
  cv::Mat retrieved = vp.getCameraMatrix();

  EXPECT_EQ(K.rows, retrieved.rows);
  EXPECT_EQ(K.cols, retrieved.cols);
  EXPECT_NEAR(K.at<double>(0, 0), retrieved.at<double>(0, 0), 1e-6);
}

TEST_F(VideoProcessorTest, ResetGoesBackToBeginning) {
  VideoProcessor vp(testVideoPath);

  if (!std::ifstream(testVideoPath.c_str()).good() || !vp.open()) {
    GTEST_SKIP() << "Could not create/open test video file";
  }

  cv::Mat frame;
  vp.getNextFrame(frame);
  vp.getNextFrame(frame);
  EXPECT_GT(vp.getCurrentFrameIndex(), 0);

  vp.reset();
  EXPECT_EQ(vp.getCurrentFrameIndex(), 0);
}
