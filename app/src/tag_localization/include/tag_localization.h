#pragma once

#include "opencv2/opencv.hpp"
#include <Eigen/Core>
// #include <Eigen/Dense>
#include <Eigen/Geometry>

extern "C" {
#include "apriltag.h"
#include "apriltag_pose.h"
#include "tag36h11.h"
// #include "tag25h9.h"
// #include "tag16h5.h"
// #include "tagCircle21h7.h"
// #include "tagCircle49h12.h"
// #include "tagCustom48h12.h"
// #include "tagStandard41h12.h"
// #include "tagStandard52h13.h"
// #include "common/getopt.h"
}

using namespace cv;

namespace wx {

using Vector2d = Eigen::Vector2d;
using Vector3d = Eigen::Vector3d;
using Matrix3d = Eigen::Matrix3d;    

struct TTagLocalization {
public:
    TTagLocalization() noexcept;
    ~TTagLocalization() noexcept;
    void detect(const Mat &image);

private:
    void generateUndistortMaps();
    void dsUndistort(const Mat &image, Mat &undistorted);

    // 根据单个标签用 PnP 求解相机的位姿
    bool SolveCamPoseWithPnP(const apriltag_detection_t *det,
                             apriltag_detection_info_t &info,
                             Eigen::Affine3d &T_cam_tag_out) const;

private:
    const char *famname_ = "tag36h11";
    apriltag_family_t *tf_ { NULL };
    apriltag_detector_t *td_ { nullptr };
    // apriltag_family_t *tf1_ = NULL;
    // apriltag_detector_t *td1_ { nullptr };

private:
    apriltag_detection_info_t info_;

    // camera extrinsics
    Vector3d translation_;
    Matrix3d rotation_;

    // map for ds camera undistortion
    Mat map_undistort_cam0_x;
    Mat map_undistort_cam0_y;

    // 图像尺寸
    const int image_width = 640;
    const int image_height = 480;
    // ds cam0
    double fx0 = 162.1787841838773;
    double fy0 = 162.0114418876066;
    double cx0 = 318.2047203548739;
    double cy0 = 238.6834374875208;
    double xi0 = -0.2726463351564458;
    double alpha0 = 0.5635784569984378;
};

}// namespace wx