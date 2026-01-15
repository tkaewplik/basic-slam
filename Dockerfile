# Multi-stage Docker build for SLAM project

# Stage 1: Build dependencies
FROM ubuntu:22.04 AS dependencies

ENV DEBIAN_FRONTEND=noninteractive

# Install build tools and dependencies
RUN apt-get update && apt-get install -y \
    build-essential \
    cmake \
    git \
    wget \
    pkg-config \
    libeigen3-dev \
    libopencv-dev \
    libopencv-contrib-dev \
    libglew-dev \
    libepoxy-dev \
    libx11-dev \
    libgl1-mesa-dev \
    libxkbcommon-dev \
    libwayland-dev \
    libxrandr-dev \
    libxi-dev \
    libpython3-dev \
    python3-numpy \
    && rm -rf /var/lib/apt/lists/*

# Install Pangolin (optional, for 3D visualization)
WORKDIR /tmp
RUN git clone --recursive https://github.com/stevenlovegrove/Pangolin.git && \
    cd Pangolin && \
    mkdir build && cd build && \
    cmake -DBUILD_PANGOLIN_PYTHON=OFF .. && \
    make -j$(nproc) && \
    make install && \
    cd /tmp && rm -rf Pangolin

# Stage 2: Build SLAM application
FROM dependencies AS builder

WORKDIR /app

# Copy source code
COPY CMakeLists.txt ./
COPY include/ ./include/
COPY src/ ./src/
COPY tests/ ./tests/

# Build the project
RUN mkdir -p build && cd build && \
    cmake -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF .. && \
    make -j$(nproc)

# Stage 3: Runtime image
FROM ubuntu:22.04

ENV DEBIAN_FRONTEND=noninteractive

# Install runtime dependencies only
RUN apt-get update && apt-get install -y \
    libopencv-core4.5d \
    libopencv-imgproc4.5d \
    libopencv-highgui4.5d \
    libopencv-features2d4.5d \
    libopencv-calib3d4.5d \
    libopencv-video4.5d \
    libopencv-videoio4.5d \
    libeigen3-dev \
    libglew2.2 \
    libpython3.10 \
    && rm -rf /var/lib/apt/lists/*

# Copy Pangolin libraries from builder
COPY --from=builder /usr/local/lib/libpango* /usr/local/lib/
COPY --from=builder /usr/local/include/pangolin /usr/local/include/pangolin

# Copy built application
COPY --from=builder /app/build/bin/slam_project /usr/local/bin/
COPY --from=builder /app/build/lib/libslam_lib.so /usr/local/lib/

# Update library cache
RUN ldconfig

# Create data directory
WORKDIR /data

# Set display for X11 forwarding (optional)
ENV DISPLAY=:0

# Entry point
ENTRYPOINT ["slam_project"]
CMD ["--help"]
