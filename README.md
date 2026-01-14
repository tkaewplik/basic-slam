# Simple SLAM System

A simplified C++ SLAM (Simultaneous Localization and Mapping) project inspired by [ORB_SLAM2](https://github.com/raulmur/ORB_SLAM2). This project processes video input, detects and tracks ORB features, builds a 3D point cloud map, and visualizes the results in real-time.

## Features

- **Video Processing**: Support for various video formats via OpenCV
- **ORB Feature Detection**: Robust feature detection and matching similar to ORB_SLAM2
- **3D Mapping**: Triangulation-based 3D point cloud construction
- **Visualization**: 3D visualization with Pangolin (or 2D fallback with OpenCV)
- **Camera Tracking**: Estimates camera motion and trajectory
- **Map Export**: Save 3D maps in PLY format
- **CMake Build System**: Modern C++17 with CMake
- **Unit Tests**: Comprehensive testing with Google Test
- **Docker Support**: Containerized deployment

## Project Structure

```
slam-project/
├── CMakeLists.txt          # Main CMake configuration
├── Dockerfile              # Docker container setup
├── docker-compose.yml      # Docker Compose configuration
├── README.md              # This file
├── include/               # Header files
│   ├── VideoProcessor.h
│   ├── FeatureDetector.h
│   ├── MapBuilder.h
│   └── Visualizer.h
├── src/                   # Implementation files
│   ├── VideoProcessor.cpp
│   ├── FeatureDetector.cpp
│   ├── MapBuilder.cpp
│   ├── Visualizer.cpp
│   └── main.cpp
├── tests/                 # Unit tests
│   ├── test_video_processor.cpp
│   ├── test_feature_detector.cpp
│   └── test_map_builder.cpp
└── data/                  # Sample data directory
```

## Prerequisites

### System Dependencies

- **C++17 Compiler**: GCC 7+ or Clang 5+
- **CMake**: Version 3.15 or higher
- **OpenCV**: Version 4.x (with contrib modules)
- **Eigen3**: Version 3.3 or higher
- **Pangolin** (optional): For 3D visualization
- **Docker** (optional): For containerized deployment

### Installing Dependencies on Ubuntu/Debian

```bash
sudo apt-get update
sudo apt-get install -y \
    build-essential \
    cmake \
    git \
    libeigen3-dev \
    libopencv-dev \
    libopencv-contrib-dev
```

### Installing Pangolin (Optional but Recommended)

```bash
git clone --recursive https://github.com/stevenlovegrove/Pangolin.git
cd Pangolin
mkdir build && cd build
cmake ..
make -j$(nproc)
sudo make install
```

### Installing Dependencies on macOS

```bash
brew install cmake eigen opencv
# For Pangolin
brew install glew pkg-config
git clone --recursive https://github.com/stevenlovegrove/Pangolin.git
cd Pangolin && mkdir build && cd build
cmake .. && make -j$(sysctl -n hw.ncpu) && sudo make install
```

## Building the Project

### Local Build

```bash
# Clone or navigate to project directory
cd /Users/thanakorn/.gemini/antigravity/playground/gravitic-planck

# Create build directory
mkdir -p build && cd build

# Configure with CMake
cmake ..

# Build
make -j$(nproc)

# The executable will be in build/bin/slam_project
```

### Build and Run Tests

```bash
cd build
ctest --output-on-failure

# Or run tests directly
./bin/slam_tests
```

## Usage

### Basic Usage

```bash
./build/bin/slam_project <video_file>
```

### With Options

```bash
# Specify number of features and save map
./build/bin/slam_project data/video.mp4 --features 1500 --output map.ply

# Show help
./build/bin/slam_project --help
```

### Command-Line Options

- `--help, -h`: Show help message
- `--output, -o <file>`: Save the 3D map to a PLY file
- `--features <num>`: Number of ORB features to detect (default: 1000)

### Example

```bash
# Download a sample video (or use your own)
# Place it in the data/ directory

./build/bin/slam_project data/sample_video.mp4 --features 2000 --output output_map.ply
```

## Docker Usage

### Build Docker Image

```bash
docker-compose build slam
```

### Run with Docker

```bash
# Allow X11 forwarding (for visualization on Linux)
xhost +local:docker

# Run SLAM on a video file
docker-compose run --rm slam /data/video.mp4 --output /data/map.ply

# The video should be placed in the data/ folder
# Output will also be saved to data/
```

### Development Container

```bash
# Start development container with source mounted
docker-compose up -d slam-dev

# Enter the container
docker-compose exec slam-dev bash

# Build inside container
cd /app/build
cmake .. && make -j$(nproc)
```

## Architecture Overview

### Core Components

1. **VideoProcessor**: Handles video file I/O and frame extraction
   - Opens video files using OpenCV VideoCapture
   - Provides sequential frame access
   - Manages camera intrinsic parameters

2. **FeatureDetector**: ORB feature detection and matching
   - Detects ORB features (similar to ORB_SLAM2)
   - Matches features between consecutive frames
   - Estimates camera motion via essential matrix decomposition

3. **MapBuilder**: 3D map construction
   - Triangulates 3D points from 2D feature correspondences
   - Maintains point cloud map
   - Tracks camera trajectory
   - Exports maps in PLY format

4. **Visualizer**: Real-time visualization
   - 3D visualization using Pangolin (if available)
   - 2D fallback visualization using OpenCV
   - Displays map points, camera trajectory, and current frame

### SLAM Pipeline

```
Video Input → Frame Extraction → Feature Detection → 
Feature Matching → Motion Estimation → Point Triangulation → 
Map Update → Visualization
```

## Testing

The project includes comprehensive unit tests using Google Test:

```bash
cd build
ctest --verbose

# Or run specific tests
./bin/slam_tests --gtest_filter=VideoProcessorTest.*
./bin/slam_tests --gtest_filter=FeatureDetectorTest.*
./bin/slam_tests --gtest_filter=MapBuilderTest.*
```

## Limitations and Future Work

This is a **simplified SLAM system** for educational and prototyping purposes. Compared to full ORB_SLAM2, it lacks:

- Loop closure detection
- Relocalization
- Bundle adjustment optimization
- Multi-threading
- Stereo and RGB-D camera support
- Map reuse and saving/loading

### Potential Improvements

- [ ] Add loop closure detection using DBoW2
- [ ] Implement bundle adjustment with g2o
- [ ] Add multi-threading for tracking and mapping
- [ ] Support stereo and RGB-D cameras
- [ ] Implement relocalization
- [ ] Add GUI controls for visualization

## Troubleshooting

### Visualization Not Working

- **Pangolin not found**: The system will fall back to OpenCV 2D visualization
- **X11 issues in Docker**: Make sure to run `xhost +local:docker` on the host

### Build Errors

- **OpenCV not found**: Ensure OpenCV 4.x is installed with contrib modules
- **Eigen3 not found**: Install libeigen3-dev (Ubuntu) or eigen (macOS)
- **C++17 errors**: Ensure your compiler supports C++17

### Runtime Issues

- **Video file not opening**: Check that OpenCV is built with video codec support
- **Segmentation fault**: Ensure video file exists and is readable

## References

- **ORB_SLAM2**: [https://github.com/raulmur/ORB_SLAM2](https://github.com/raulmur/ORB_SLAM2)
- **ORB Features**: Rublee et al., "ORB: An efficient alternative to SIFT or SURF"
- **Pangolin**: [https://github.com/stevenlovegrove/Pangolin](https://github.com/stevenlovegrove/Pangolin)
- **OpenCV**: [https://opencv.org](https://opencv.org)
- **Eigen**: [https://eigen.tuxfamily.org](https://eigen.tuxfamily.org)

## License

This project is provided for educational purposes. Please check the licenses of the dependencies (OpenCV, Eigen, Pangolin) for their respective terms.

## Acknowledgments

Inspired by the excellent work of Raul Mur-Artal and Juan D. Tardós on ORB_SLAM2.
