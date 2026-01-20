
#include "tag_localization.h"

// #include <string>
// using std::string;
#include <sstream>
using std::stringstream;

namespace wx {

TTagLocalization::TTagLocalization() noexcept
{
    // const char *famname = "tag36h11";
    if (!strcmp(famname_, "tag36h11")) {
        tf_ = tag36h11_create();
    }

    td_ = apriltag_detector_create();
    apriltag_detector_add_family(td_, tf_);

    td_->quad_decimate = 2.0;
    td_->quad_sigma = 0.0;
    td_->nthreads = 1;
    td_->debug = 0;
    td_->refine_edges = 1;

    // Set up the apriltag_detection_info_t structure
    // Set camera parameters and tag size
    // apriltag_detection_info_t info;
    // info.det = det;
    info_.tagsize = 0.10; // Assume tag size is 10cm
    info_.fx = fx0;     // Assume focal length
    info_.fy = fy0;
    info_.cx = cx0;  // Assume optical center is at image center
    info_.cy = cy0;

    generateUndistortMaps();
    translation_ = Vector3d::Zero();
    rotation_ = Matrix3d::Identity();
}

TTagLocalization::~TTagLocalization() noexcept
{
    apriltag_detector_destroy(td_);
    if (!strcmp(famname_, "tag36h11")) {
        tag36h11_destroy(tf_);
    }
}

void TTagLocalization::generateUndistortMaps()
{
    // Mat map_undistort_cam0_x(cv::Size(image_width, image_height), CV_32FC1);
    // Mat map_undistort_cam0_y(cv::Size(image_width, image_height), CV_32FC1);
    
    Mat cameraMatrixL = (Mat_<double>(3,3) << fx0, 0, cx0, 0, fy0, cy0, 0, 0, 1);
    
    map_undistort_cam0_x.create(image_height, image_width, CV_32FC1);
    map_undistort_cam0_y.create(image_height, image_width, CV_32FC1);

    for (int v = 0; v < image_height; ++v) {
        for (int u = 0; u < image_width; ++u) {
            // ------------------------------
            // Step 1: 计算无畸变坐标系的3D射线（针孔模型）
            // ------------------------------
            double x = (u - cameraMatrixL.at<double>(0, 2)) / cameraMatrixL.at<double>(0, 0);  // 归一化x坐标
            double y = (v - cameraMatrixL.at<double>(1, 2)) / cameraMatrixL.at<double>(1, 1);  // 归一化y坐标
            double z = 1.0;            // 假设深度为1

            // ------------------------------
            // Step 2: 应用双球模型正向投影（公式40-45）
            // ------------------------------
            // 公式41: 计算d1
            double d1 = sqrt(x*x + y*y + z*z);

            // 公式43-45: 检查有效投影区域
            double w1 = (alpha0 <= 0.5) ? (alpha0/(1-alpha0)) : ((1-alpha0)/alpha0);
            double w2 = (w1 + xi0)/sqrt(2*w1*xi0 + xi0*xi0 + 1);
            if (z <= -w2*d1) {
                map_undistort_cam0_x.at<float>(v, u) = -1;
                map_undistort_cam0_y.at<float>(v, u) = -1;
                continue;
            }

            // 公式42: 计算d2
            double term_z = xi0*d1 + z;
            double d2 = sqrt(x*x + y*y + term_z*term_z);

            // 公式40: 计算畸变坐标
            double denominator = alpha0*d2 + (1-alpha0)*term_z;
            if (fabs(denominator) < 1e-9) {
                map_undistort_cam0_x.at<float>(v, u) = -1;
                map_undistort_cam0_y.at<float>(v, u) = -1;
                continue;
            }

            double u_dist = fx0*(x/denominator) + cx0;
            double v_dist = fy0*(y/denominator) + cy0;

            // ------------------------------
            // Step 3: 建立映射关系
            // ------------------------------
            // 注意这里映射方向是 undistorted -> distorted
            map_undistort_cam0_x.at<float>(v, u) = static_cast<float>(u_dist);
            map_undistort_cam0_y.at<float>(v, u) = static_cast<float>(v_dist);

        }
    }
}

void TTagLocalization::dsUndistort(const Mat &image, Mat &undistorted)
{
    cv::remap(image, undistorted, map_undistort_cam0_x, map_undistort_cam0_y, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0));
}

void TTagLocalization::detect(const Mat &image)
{
    Mat frame;
    Mat gray;
    dsUndistort(image, frame);
    if (frame.channels() == 3)
    {
        // cvtColor(frame, gray, COLOR_BGR2GRAY);
        cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);
    }
    else
    {
        gray = frame;
    }

    // Make an image_u8_t header for the Mat data
    image_u8_t im = {gray.cols, gray.rows, gray.cols, gray.data};

    zarray_t *detections = apriltag_detector_detect(td_, &im);

    if (errno == EAGAIN) {
        // printf("Unable to create the %d threads requested.\n",td_->nthreads);
        // exit(-1);
    }

    // Perform pose estimation test for each detection
    int num_detections = zarray_size(detections);
    int pose_estimation_success = 0;
    std::cout << "Detected " << num_detections << " tags" << std::endl;
    if(0 == num_detections){
        std::cout << "    last translation: " << translation_.transpose() << std::endl;
    }

    // Draw detection outlines
    for (int i = 0; i < num_detections; i++) {
        apriltag_detection_t *det;
        zarray_get(detections, i, &det);

        // printf("Processing detection %d: tag ID %d\n", i, det->id);

        info_.det = det;

    #if 0
        Eigen::Affine3d T_cam_tag;
        bool bl = SolveCamPoseWithPnP(det, info_, T_cam_tag);
        std::cout << std::boolalpha << bl << ", tag ID " << det->id
                  << ", translation: " << T_cam_tag.translation().transpose() << std::endl;
    #endif

        // Perform pose estimation
        apriltag_pose_t pose;
        double err = estimate_tag_pose(&info_, &pose);

        // printf("  Estimated pose for tag %d:\n", det->id);
        printf("    Translation: [%f, %f, %f]\n", 
               MATD_EL(pose.t, 0, 0), 
               MATD_EL(pose.t, 1, 0), 
               MATD_EL(pose.t, 2, 0));
        translation_ = Vector3d(MATD_EL(pose.t, 0, 0), 
                                MATD_EL(pose.t, 1, 0), 
                                MATD_EL(pose.t, 2, 0));    
    #if 0           
        printf("    Rotation matrix:\n");
        printf("      [%f, %f, %f]\n", 
               MATD_EL(pose.R, 0, 0), MATD_EL(pose.R, 0, 1), MATD_EL(pose.R, 0, 2));
        printf("      [%f, %f, %f]\n", 
               MATD_EL(pose.R, 1, 0), MATD_EL(pose.R, 1, 1), MATD_EL(pose.R, 1, 2));
        printf("      [%f, %f, %f]\n", 
               MATD_EL(pose.R, 2, 0), MATD_EL(pose.R, 2, 1), MATD_EL(pose.R, 2, 2));
        printf("    Reprojection error: %f\n", err);
    #endif    

        // Check if pose estimation was successful
        if (pose.R != NULL && pose.t != NULL && err < 1.0) { // Assume error less than 1.0 means success
            pose_estimation_success++;
        }

        // Free pose memory
        if (pose.R) matd_destroy(pose.R);
        if (pose.t) matd_destroy(pose.t);

    #if 1//defined(SHOW_DETECTIONS)
        cvtColor(frame, frame, COLOR_GRAY2BGR);
        line(frame, Point(det->p[0][0], det->p[0][1]),
                    Point(det->p[1][0], det->p[1][1]),
                    Scalar(0, 0xff, 0), 2);
        line(frame, Point(det->p[0][0], det->p[0][1]),
                    Point(det->p[3][0], det->p[3][1]),
                    Scalar(0, 0, 0xff), 2);
        line(frame, Point(det->p[1][0], det->p[1][1]),
                    Point(det->p[2][0], det->p[2][1]),
                    Scalar(0xff, 0, 0), 2);
        line(frame, Point(det->p[2][0], det->p[2][1]),
                    Point(det->p[3][0], det->p[3][1]),
                    Scalar(0xff, 0, 0), 2);

        stringstream ss;
        ss << det->id;
        String text = ss.str();
        int fontface = FONT_HERSHEY_SCRIPT_SIMPLEX;
        double fontscale = 1.0;
        int baseline;
        Size textsize = getTextSize(text, fontface, fontscale, 2,
                                        &baseline);
        putText(frame, text, Point(det->c[0]-textsize.width/2,
                                    det->c[1]+textsize.height/2),
                fontface, fontscale, Scalar(0xff, 0x99, 0), 2);
    #endif            
    }
    apriltag_detections_destroy(detections);

#if 0    
    // Output test results
    printf("\nPose estimation test results:\n");
    printf("  Successful pose estimations: %d/%d\n", pose_estimation_success, num_detections);

    if (pose_estimation_success == num_detections && num_detections > 0) {
        printf("  All pose estimations successful!\n");
    } else if (num_detections > 0) {
        printf("  Some pose estimations failed.\n");
    } else {
        printf("  No detections found in image.\n");
    }
#endif    

    imshow("Tag Detections", frame);
    cv::waitKey(30);
    // if (waitKey(30) >= 0)
    //     break;

}

// 使用 IPPE PnP 求解标签在相机坐标系下的位姿，选取解算前向朝向最合理的一组解
bool TTagLocalization::SolveCamPoseWithPnP(const apriltag_detection_t *det,
                                           apriltag_detection_info_t &info,
                                           Eigen::Affine3d &T_cam_tag_out) const
{
    const double tag_size = info.tagsize;
    if (!det || info.fx <= 0 || info.fy <= 0 || tag_size <= 0)
    {
        return false;
    }

    const double half_size = tag_size / 2.0;
    std::vector<cv::Point3d> object_pts{
        {-half_size, half_size, 0.0},
        {half_size, half_size, 0.0},
        {half_size, -half_size, 0.0},
        {-half_size, -half_size, 0.0}};
    std::vector<cv::Point2d> image_pts{
        {det->p[0][0], det->p[0][1]},
        {det->p[1][0], det->p[1][1]},
        {det->p[2][0], det->p[2][1]},
        {det->p[3][0], det->p[3][1]}};

    cv::Mat K = (cv::Mat_<double>(3, 3) << info.fx, 0, info.cx,
                 0, info.fy, info.cy,
                 0, 0, 1);
    cv::Mat dist_coeffs = cv::Mat::zeros(4, 1, CV_64F);

    std::vector<cv::Mat> rvecs, tvecs;
    if (!cv::solvePnPGeneric(object_pts, image_pts, K, dist_coeffs,
                             rvecs, tvecs, false, cv::SOLVEPNP_IPPE_SQUARE))
    {
        return false;
    }

    int best_idx = 0;
    double best_score = -1e9;
    for (int i = 0; i < static_cast<int>(rvecs.size()); ++i)
    {
        cv::Mat R_cv;
        cv::Rodrigues(rvecs[i], R_cv);
        Eigen::Matrix3d R;
        for (int r = 0; r < 3; ++r)
        {
            for (int c = 0; c < 3; ++c)
            {
                R(r, c) = R_cv.at<double>(r, c);
            }
        }

        Eigen::Vector3d t_cam_tag(tvecs[i].at<double>(0), tvecs[i].at<double>(1), tvecs[i].at<double>(2));
        double score = t_cam_tag.dot(R.col(2));
        if (score > best_score)
        {
            best_score = score;
            best_idx = i;
        }
    }

    cv::Mat R_cv_best;
    cv::Rodrigues(rvecs[best_idx], R_cv_best);
    Eigen::Matrix3d R_best;
    for (int r = 0; r < 3; ++r)
    {
        for (int c = 0; c < 3; ++c)
        {
            R_best(r, c) = R_cv_best.at<double>(r, c);
        }
    }
    Eigen::Vector3d t_cam_tag_best(tvecs[best_idx].at<double>(0), tvecs[best_idx].at<double>(1), tvecs[best_idx].at<double>(2));

    T_cam_tag_out = Eigen::Affine3d::Identity();
    T_cam_tag_out.linear() = R_best;
    T_cam_tag_out.translation() = t_cam_tag_best;
    return true;
}

} // namespace wx