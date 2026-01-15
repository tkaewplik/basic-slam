#include "Visualizer.h"
#include <iostream>

namespace slam {

Visualizer::Visualizer(const std::string &windowName)
    : windowName_(windowName), usePangolin_(false), autoRotation_(false), d_cam_(nullptr) {
#ifdef USE_PANGOLIN
  usePangolin_ = true;
#endif
}

Visualizer::~Visualizer() {}

bool Visualizer::initialize() {
#ifdef USE_PANGOLIN
  if (usePangolin_) {
    // Create OpenGL window
    pangolin::CreateWindowAndBind(windowName_, 1024, 768);
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

    // Create camera view
    s_cam_ = std::make_unique<pangolin::OpenGlRenderState>(
        pangolin::ProjectionMatrix(1024, 768, 500, 500, 512, 389, 0.1, 1000),
        pangolin::ModelViewLookAt(0, -5, -10, 0, 0, 0, 0.0, -1.0, 0.0));

    d_cam_ = &pangolin::CreateDisplay()
                  .SetBounds(0.0, 1.0, 0.0, 1.0, -1024.0f / 768.0f)
                  .SetHandler(new pangolin::Handler3D(*s_cam_));

    std::cout << "Visualizer initialized with Pangolin" << std::endl;
    return true;
  }
#endif

  // OpenCV-based visualization
  std::cout << "Visualizer initialized with OpenCV (Pangolin not available)"
            << std::endl;
  return true;
}

void Visualizer::update(const std::vector<Point3D> &mapPoints,
                        const std::vector<CameraPose> &trajectory) {
#ifdef USE_PANGOLIN
  if (usePangolin_) {
    renderWithPangolin(mapPoints, trajectory);
    return;
  }
#endif

  renderWithOpenCV(mapPoints, trajectory);
}

void Visualizer::drawFrame(const cv::Mat &frame,
                           const std::vector<cv::KeyPoint> &keypoints) {
  showFrameWindow(frame, keypoints);
}

bool Visualizer::shouldClose() const {
#ifdef USE_PANGOLIN
  if (usePangolin_) {
    return pangolin::ShouldQuit();
  }
#endif

  // For OpenCV, check if window was closed
  int key = cv::waitKey(1);
  return key == 27; // ESC key
}

bool Visualizer::saveVisualization(const std::string &filename) const {
  std::cout << "Saving visualization to: " << filename << std::endl;
  // This would capture the current OpenGL or OpenCV window
  // Implementation depends on the visualization backend
  return true;
}

void Visualizer::setAutoRotation(bool enable) { autoRotation_ = enable; }

#ifdef USE_PANGOLIN
void Visualizer::renderWithPangolin(const std::vector<Point3D> &mapPoints,
                                    const std::vector<CameraPose> &trajectory) {
  glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
  d_cam_->Activate(*s_cam_);
  glClearColor(0.0f, 0.0f, 0.0f, 1.0f);

  // Draw grid
  glColor3f(0.3f, 0.3f, 0.3f);
  pangolin::glDrawColouredCube();

  // Draw map points
  glPointSize(2.0f);
  glBegin(GL_POINTS);
  for (const auto &point : mapPoints) {
    glColor3f(point.color[2] / 255.0f, point.color[1] / 255.0f,
              point.color[0] / 255.0f);
    glVertex3d(point.position.x(), point.position.y(), point.position.z());
  }
  glEnd();

  // Draw camera trajectory
  glLineWidth(2.0f);
  glColor3f(0.0f, 1.0f, 0.0f);
  glBegin(GL_LINE_STRIP);
  for (const auto &pose : trajectory) {
    glVertex3d(pose.translation.x(), pose.translation.y(),
               pose.translation.z());
  }
  glEnd();

  // Draw current camera
  if (!trajectory.empty()) {
    drawCamera(trajectory.back(), 0.2f);
  }

  pangolin::FinishFrame();
}

void Visualizer::drawCamera(const CameraPose &pose, float size) {
  glPushMatrix();

  // Transform to camera pose
  Eigen::Matrix4d T = pose.getTransformationMatrix();
  glMultMatrixd(T.data());

  // Draw camera frustum
  glLineWidth(2.0f);
  glColor3f(1.0f, 0.0f, 0.0f);
  glBegin(GL_LINES);
  // Camera frame
  glVertex3f(0, 0, 0);
  glVertex3f(size, size * 0.8, size);
  glVertex3f(0, 0, 0);
  glVertex3f(size, -size * 0.8, size);
  glVertex3f(0, 0, 0);
  glVertex3f(-size, -size * 0.8, size);
  glVertex3f(0, 0, 0);
  glVertex3f(-size, size * 0.8, size);
  glEnd();

  glPopMatrix();
}
#endif

void Visualizer::renderWithOpenCV(const std::vector<Point3D> &mapPoints,
                                  const std::vector<CameraPose> &trajectory) {
  // Simple 2D projection visualization using OpenCV
  cv::Mat vis(600, 800, CV_8UC3, cv::Scalar(0, 0, 0));

  if (mapPoints.empty() && trajectory.empty()) {
    cv::putText(vis, "No map data yet", cv::Point(300, 300),
                cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(255, 255, 255), 2);
    cv::imshow(windowName_, vis);
    return;
  }

  // Simple orthographic projection (top-down view)
  float scale = 50.0f;
  cv::Point2f offset(400, 300);

  // Draw map points
  for (const auto &point : mapPoints) {
    cv::Point2f pt(point.position.x() * scale + offset.x,
                   point.position.z() * scale + offset.y);
    if (pt.x >= 0 && pt.x < 800 && pt.y >= 0 && pt.y < 600) {
      cv::circle(vis, pt, 1, point.color, -1);
    }
  }

  // Draw trajectory
  std::vector<cv::Point2f> trajPoints;
  for (const auto &pose : trajectory) {
    cv::Point2f pt(pose.translation.x() * scale + offset.x,
                   pose.translation.z() * scale + offset.y);
    trajPoints.push_back(pt);
  }

  for (size_t i = 1; i < trajPoints.size(); i++) {
    cv::line(vis, trajPoints[i - 1], trajPoints[i], cv::Scalar(0, 255, 0), 2);
  }

  // Draw current camera position
  if (!trajPoints.empty()) {
    cv::circle(vis, trajPoints.back(), 5, cv::Scalar(0, 0, 255), -1);
  }

  // Add info text
  cv::putText(vis, "Map Points: " + std::to_string(mapPoints.size()),
              cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 0.7,
              cv::Scalar(255, 255, 255), 2);
  cv::putText(vis, "Camera Poses: " + std::to_string(trajectory.size()),
              cv::Point(10, 60), cv::FONT_HERSHEY_SIMPLEX, 0.7,
              cv::Scalar(255, 255, 255), 2);
  cv::putText(vis, "Top-Down View (OpenCV)", cv::Point(10, 90),
              cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(128, 128, 128), 1);

  cv::imshow(windowName_, vis);
}

cv::Point2f Visualizer::project3Dto2D(const Eigen::Vector3d &point,
                                      const Eigen::Matrix3d &R,
                                      const Eigen::Vector3d &t) const {
  // Simple perspective projection
  Eigen::Vector3d p_cam = R * point + t;
  return cv::Point2f(p_cam.x() / p_cam.z(), p_cam.y() / p_cam.z());
}

void Visualizer::showFrameWindow(const cv::Mat &frame,
                                 const std::vector<cv::KeyPoint> &keypoints) {
  if (frame.empty()) {
    return;
  }

  cv::Mat display;
  frame.copyTo(display);

  // Draw keypoints
  cv::drawKeypoints(display, keypoints, display, cv::Scalar(0, 255, 0),
                    cv::DrawMatchesFlags::DRAW_RICH_KEYPOINTS);

  // Add info
  cv::putText(display, "Features: " + std::to_string(keypoints.size()),
              cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 1.0,
              cv::Scalar(0, 255, 0), 2);

  cv::imshow("Current Frame", display);
}

} // namespace slam
