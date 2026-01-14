#include "FeatureDetector.h"
#include "MapBuilder.h"
#include "VideoProcessor.h"
#include "Visualizer.h"
#include <iostream>
#include <memory>
#include <string>

using namespace slam;

void printUsage(const char *programName) {
  std::cout << "Usage: " << programName << " <video_file> [options]"
            << std::endl;
  std::cout << "Options:" << std::endl;
  std::cout << "  --help, -h              Show this help message" << std::endl;
  std::cout << "  --output, -o <file>     Save map to PLY file" << std::endl;
  std::cout << "  --features <num>        Number of features to detect "
               "(default: 1000)"
            << std::endl;
  std::cout << std::endl;
  std::cout << "Example:" << std::endl;
  std::cout << "  " << programName << " data/video.mp4 --output map.ply"
            << std::endl;
}

int main(int argc, char **argv) {
  std::cout << "========================================" << std::endl;
  std::cout << "   Simple SLAM System - Inspired by ORB_SLAM2" << std::endl;
  std::cout << "========================================" << std::endl;
  std::cout << std::endl;

  // Parse command line arguments
  if (argc < 2) {
    printUsage(argv[0]);
    return 1;
  }

  std::string videoPath;
  std::string outputFile;
  int numFeatures = 1000;

  for (int i = 1; i < argc; i++) {
    std::string arg = argv[i];

    if (arg == "--help" || arg == "-h") {
      printUsage(argv[0]);
      return 0;
    } else if (arg == "--output" || arg == "-o") {
      if (i + 1 < argc) {
        outputFile = argv[++i];
      }
    } else if (arg == "--features") {
      if (i + 1 < argc) {
        numFeatures = std::stoi(argv[++i]);
      }
    } else if (videoPath.empty()) {
      videoPath = arg;
    }
  }

  if (videoPath.empty()) {
    std::cerr << "Error: No video file specified" << std::endl;
    printUsage(argv[0]);
    return 1;
  }

  std::cout << "Configuration:" << std::endl;
  std::cout << "  Video: " << videoPath << std::endl;
  std::cout << "  Features: " << numFeatures << std::endl;
  if (!outputFile.empty()) {
    std::cout << "  Output: " << outputFile << std::endl;
  }
  std::cout << std::endl;

  // Initialize components
  std::cout << "Initializing SLAM system..." << std::endl;

  VideoProcessor videoProcessor(videoPath);
  if (!videoProcessor.open()) {
    std::cerr << "Error: Failed to open video file" << std::endl;
    return 1;
  }

  FeatureDetector featureDetector(numFeatures);
  MapBuilder mapBuilder;
  mapBuilder.initialize(videoProcessor.getCameraMatrix());

  Visualizer visualizer;
  if (!visualizer.initialize()) {
    std::cerr << "Warning: Visualization initialization failed" << std::endl;
  }

  std::cout << std::endl;
  std::cout << "Starting SLAM pipeline..." << std::endl;
  std::cout << "Press ESC to stop" << std::endl;
  std::cout << std::endl;

  // SLAM main loop
  cv::Mat currentFrame, previousFrame;
  cv::Mat currentDescriptors, previousDescriptors;
  std::vector<cv::KeyPoint> currentKeypoints, previousKeypoints;

  int frameCount = 0;
  bool isFirstFrame = true;

  while (videoProcessor.getNextFrame(currentFrame)) {
    frameCount++;
    std::cout << "Processing frame " << frameCount << "..." << std::endl;

    // Detect features in current frame
    featureDetector.detectAndCompute(currentFrame, currentKeypoints,
                                     currentDescriptors);

    if (!isFirstFrame && !previousDescriptors.empty()) {
      // Match features with previous frame
      std::vector<cv::DMatch> matches, goodMatches;
      featureDetector.matchFeatures(previousDescriptors, currentDescriptors,
                                    matches);
      featureDetector.filterMatches(matches, goodMatches);

      if (goodMatches.size() >= 8) {
        // Estimate camera motion
        cv::Mat R, t;
        bool success = featureDetector.estimateMotion(
            previousKeypoints, currentKeypoints, goodMatches,
            videoProcessor.getCameraMatrix(), R, t);

        if (success) {
          // Add camera pose
          mapBuilder.addCameraPose(R, t);

          // Triangulate new map points
          std::vector<cv::Point2f> points1, points2;
          for (const auto &match : goodMatches) {
            points1.push_back(previousKeypoints[match.queryIdx].pt);
            points2.push_back(currentKeypoints[match.trainIdx].pt);
          }

          mapBuilder.triangulatePoints(points1, points2, R, t);
        }
      }
    }

    // Update visualization
    visualizer.drawFrame(currentFrame, currentKeypoints);
    visualizer.update(mapBuilder.getMapPoints(),
                      mapBuilder.getCameraTrajectory());

    // Store current frame data for next iteration
    currentFrame.copyTo(previousFrame);
    currentDescriptors.copyTo(previousDescriptors);
    previousKeypoints = currentKeypoints;
    isFirstFrame = false;

    // Check if user wants to quit
    if (visualizer.shouldClose()) {
      std::cout << "User requested stop" << std::endl;
      break;
    }

    // Process every Nth frame for efficiency (optional)
    // Skip frames if needed to speed up processing
    // for (int i = 0; i < 0; i++) {
    //     cv::Mat dummy;
    //     videoProcessor.getNextFrame(dummy);
    // }
  }

  std::cout << std::endl;
  std::cout << "========================================" << std::endl;
  std::cout << "SLAM Pipeline Complete!" << std::endl;
  std::cout << "========================================" << std::endl;
  std::cout << "Statistics:" << std::endl;
  std::cout << "  Total frames processed: " << frameCount << std::endl;
  std::cout << "  Map points: " << mapBuilder.getMapSize() << std::endl;
  std::cout << "  Camera poses: " << mapBuilder.getCameraTrajectory().size()
            << std::endl;
  std::cout << std::endl;

  // Save map if requested
  if (!outputFile.empty()) {
    std::cout << "Saving map to: " << outputFile << std::endl;
    if (mapBuilder.saveMap(outputFile)) {
      std::cout << "Map saved successfully!" << std::endl;
    } else {
      std::cerr << "Failed to save map" << std::endl;
    }
  }

  std::cout << "Press any key to exit..." << std::endl;
  cv::waitKey(0);

  return 0;
}
