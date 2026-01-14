#ifndef VIDEO_PROCESSOR_H
#define VIDEO_PROCESSOR_H

#include <opencv2/opencv.hpp>
#include <string>
#include <memory>

namespace slam {

/**
 * @brief VideoProcessor handles video input and frame extraction
 * 
 * This class provides functionality to open video files, extract frames,
 * and access camera intrinsics parameters.
 */
class VideoProcessor {
public:
    /**
     * @brief Construct a new Video Processor object
     * @param videoPath Path to the video file
     */
    explicit VideoProcessor(const std::string& videoPath);
    
    /**
     * @brief Destroy the Video Processor object
     */
    ~VideoProcessor();
    
    /**
     * @brief Open video file
     * @return true if successful, false otherwise
     */
    bool open();
    
    /**
     * @brief Check if video is opened
     * @return true if opened, false otherwise
     */
    bool isOpened() const;
    
    /**
     * @brief Get the next frame from video
     * @param frame Output frame
     * @return true if frame was successfully retrieved, false if end of video
     */
    bool getNextFrame(cv::Mat& frame);
    
    /**
     * @brief Get the total number of frames
     * @return Total frame count
     */
    int getFrameCount() const;
    
    /**
     * @brief Get the current frame index
     * @return Current frame index
     */
    int getCurrentFrameIndex() const;
    
    /**
     * @brief Get the frames per second (FPS)
     * @return FPS value
     */
    double getFPS() const;
    
    /**
     * @brief Get frame width
     * @return Frame width in pixels
     */
    int getFrameWidth() const;
    
    /**
     * @brief Get frame height
     * @return Frame height in pixels
     */
    int getFrameHeight() const;
    
    /**
     * @brief Set camera intrinsic matrix
     * @param K 3x3 camera matrix
     */
    void setCameraMatrix(const cv::Mat& K);
    
    /**
     * @brief Get camera intrinsic matrix
     * @return 3x3 camera matrix
     */
    cv::Mat getCameraMatrix() const;
    
    /**
     * @brief Reset video to beginning
     */
    void reset();

private:
    std::string videoPath_;
    cv::VideoCapture capture_;
    int currentFrameIndex_;
    cv::Mat cameraMatrix_;
    
    // Default camera matrix (will be replaced if actual calibration is provided)
    void initializeDefaultCameraMatrix();
};

} // namespace slam

#endif // VIDEO_PROCESSOR_H
