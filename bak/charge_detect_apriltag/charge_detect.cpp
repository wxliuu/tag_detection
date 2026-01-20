#include "planner/charge_detect.h"
#include "Eigen/src/Geometry/Transform.h"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <thread>

// 构造函数：创建三路相机的 AprilTag 检测器、保存相机外参与标签配置
ChargeDetect::ChargeDetect(const std::vector<ChargeTagParam> &tag_params,
                           const Eigen::Affine3d &T_left_vehicle,
                           const Eigen::Affine3d &T_rgb_vehicle,
                           const Eigen::Affine3d &T_right_vehicle)
{
#ifdef Tag_tagCustom48h12
    tf_tag_ = tagCustom48h12_create();
#else
    tf_tag_ = tag36h11_create();
#endif

    td_left_ = apriltag_detector_create();
    td_left_->nthreads = 2;
    td_left_->quad_decimate = 1.0;
    apriltag_detector_add_family(td_left_, tf_tag_);

    td_rgb_ = apriltag_detector_create();
    td_rgb_->nthreads = 2;
    td_rgb_->quad_decimate = 1.0;
    apriltag_detector_add_family(td_rgb_, tf_tag_);

    td_right_ = apriltag_detector_create();
    td_right_->nthreads = 2;
    td_right_->quad_decimate = 1.0;
    apriltag_detector_add_family(td_right_, tf_tag_);

    info_tag_left_.tagsize = 0.0;
    info_tag_rgb_.tagsize = 0.0;
    info_tag_right_.tagsize = 0.0;

    info_tag_left_.fx = 0.0;

    T_left_vehicle_ = T_left_vehicle;
    T_rgb_vehicle_ = T_rgb_vehicle;
    T_right_vehicle_ = T_right_vehicle;

    tag_params_ = tag_params;
    for (const auto &param : tag_params_)
    {
        tag_param_map_[param.id] = param;
    }
}

// 析构：销毁检测器并清理上一次检测的 zarray 内存
ChargeDetect::~ChargeDetect()
{
    DestroyDetections();
    apriltag_detector_destroy(td_left_);
    apriltag_detector_destroy(td_rgb_);
    apriltag_detector_destroy(td_right_);
#ifdef Tag_tagCustom48h12
    tagCustom48h12_destroy(tf_tag_);
#else
    tag36h11_destroy(tf_tag_);
#endif
}

// 释放三路相机上一次检测结果，避免内存泄漏
void ChargeDetect::DestroyDetections()
{
    if (last_left_.raw_array != nullptr)
    {
        apriltag_detections_destroy(last_left_.raw_array);
        last_left_.raw_array = nullptr;
    }
    if (last_rgb_.raw_array != nullptr)
    {
        apriltag_detections_destroy(last_rgb_.raw_array);
        last_rgb_.raw_array = nullptr;
    }
    if (last_right_.raw_array != nullptr)
    {
        apriltag_detections_destroy(last_right_.raw_array);
        last_right_.raw_array = nullptr;
    }
}

// 配置双目相机内参（左右共用），baseline 目前仅作为接口保留
void ChargeDetect::SetStereoCamInfo(const double &fx, const double &fy, const double &cx, const double &cy, const double &base_line)
{
    info_tag_left_.fx = fx;
    info_tag_left_.fy = fy;
    info_tag_left_.cx = cx;
    info_tag_left_.cy = cy;
    info_tag_right_.fx = fx;
    info_tag_right_.fy = fy;
    info_tag_right_.cx = cx;
    info_tag_right_.cy = cy;
}
// 配置 RGB 相机内参
void ChargeDetect::SetRGBCamInfo(const double &fx, const double &fy, const double &cx, const double &cy){
    info_tag_rgb_.fx = fx;
    info_tag_rgb_.fy = fy;
    info_tag_rgb_.cx = cx;
    info_tag_rgb_.cy = cy;
}

// 同步检测三路相机图像，融合得到充电桩相对车体的位姿
bool ChargeDetect::Detect(const cv::Mat &image_left, const cv::Mat &image_rgb, const cv::Mat &image_right)
{
    std::lock_guard<std::mutex> lock(mutex_);
    DestroyDetections();
    last_left_ = CameraDetections();
    last_rgb_ = CameraDetections();
    last_right_ = CameraDetections();
    has_pose_ = false;
    last_source_ = -1;
    last_tag_id_ = -1;

    bool left_detect = false;
    bool rgb_detect = false;
    bool right_detect = false;

    std::vector<TagObservation> all_obs;

    std::thread left_thread([&]()
                            { left_detect = DetectSingleCamera(image_left, td_left_, info_tag_left_, T_left_vehicle_, 0, last_left_, false); });
    std::thread rgb_thread([&]()
                           { rgb_detect = DetectSingleCamera(image_rgb, td_rgb_, info_tag_rgb_, T_rgb_vehicle_, 1, last_rgb_, true); });
    std::thread right_thread([&]()
                             { right_detect = DetectSingleCamera(image_right, td_right_, info_tag_right_, T_right_vehicle_, 2, last_right_, false); });

    left_thread.join();
    rgb_thread.join();
    right_thread.join();

    if (left_detect)
    {
        all_obs.insert(all_obs.end(), last_left_.observations.begin(), last_left_.observations.end());
    }
    if (rgb_detect)
    {
        all_obs.insert(all_obs.end(), last_rgb_.observations.begin(), last_rgb_.observations.end());
    }
    if (right_detect)
    {
        all_obs.insert(all_obs.end(), last_right_.observations.begin(), last_right_.observations.end());
    }

    last_left_valid_ = left_detect;
    last_rgb_valid_ = rgb_detect;
    last_right_valid_ = right_detect;

    int cam_count = (left_detect ? 1 : 0) + (rgb_detect ? 1 : 0) + (right_detect ? 1 : 0);
    if (cam_count == 1)
    {
        if (left_detect)
        {
            last_source_ = 0;
        }
        else if (rgb_detect)
        {
            last_source_ = 1;
        }
        else
        {
            last_source_ = 2;
        }
    }
    else if (cam_count == 2)
    {
        last_source_ = 3;
    }
    else if (cam_count == 3)
    {
        last_source_ = 4;
    }

    if (all_obs.empty())
    {
        return false;
    }

    last_best_obs_ = SelectNearest(all_obs);
    last_tag_id_ = last_best_obs_.tag_id;

    return FuseChargerPose(all_obs);
}

// 在全部观测中选择距离相机最近的那一个标签
ChargeDetect::TagObservation ChargeDetect::SelectNearest(const std::vector<TagObservation> &obs) const
{
    if (obs.empty())
    {
        return TagObservation();
    }
    auto cmp = [](const TagObservation &a, const TagObservation &b)
    { return a.T_cam_tag.translation().norm() < b.T_cam_tag.translation().norm(); };
    return *std::min_element(obs.begin(), obs.end(), cmp);
}

// 单路相机检测并解算标签位姿；可选预处理提升 RGB 图像的边缘对比
bool ChargeDetect::DetectSingleCamera(const cv::Mat &image,
                                      apriltag_detector_t *detector,
                                      apriltag_detection_info_t &info_template,
                                      const Eigen::Affine3d &T_cam_vehicle,
                                      const int cam_id,
                                      CameraDetections &result,
                                      const bool use_preprocess)
{
    if (image.empty())
    {
        return false;
    }

    cv::Mat gray;
    if (image.channels() == 3)
    {
        cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
    }
    else
    {
        gray = image;
    }

    if (use_preprocess)
    {
        cv::Mat tmp;
        cv::adaptiveThreshold(gray, tmp, 255, cv::ADAPTIVE_THRESH_GAUSSIAN_C, cv::THRESH_BINARY, 15, 5);
        gray = tmp;
    }

    image_u8_t im = {.width = gray.cols,
                     .height = gray.rows,
                     .stride = gray.cols,
                     .buf = gray.data};

    result.raw_array = apriltag_detector_detect(detector, &im);

    bool detected = false;
    for (int i = 0; i < zarray_size(result.raw_array); ++i)
    {
        apriltag_detection_t *det;
        zarray_get(result.raw_array, i, &det);
        const int tag_id = det->id;
        auto iter = tag_param_map_.find(tag_id);
        if (iter == tag_param_map_.end())
        {
            continue;
        }

        const double tag_size = iter->second.size;
        info_template.det = det;
        Eigen::Affine3d T_cam_tag;
        if (!SolveTagPoseWithPnP(det, info_template, tag_size, T_cam_tag)) {
          continue;
        }

        TagObservation obs;
        obs.tag_id = tag_id;
        obs.cam_id = cam_id;
        obs.T_cam_tag = T_cam_tag;
        // obs.T_vehicle_tag = (T_cam_tag.inverse() * T_cam_vehicle).inverse(); // T_vehicle_tag
        obs.T_vehicle_tag = T_cam_vehicle.inverse() * T_cam_tag; // T_vehicle_tag
        obs.raw_detection = det;
        result.observations.push_back(obs);
        detected = true;
    }

    return detected;
}

// 使用 IPPE PnP 求解标签在相机坐标系下的位姿，选取解算前向朝向最合理的一组解
bool ChargeDetect::SolveTagPoseWithPnP(const apriltag_detection_t *det,
                                       apriltag_detection_info_t &info,
                                       const double tag_size,
                                       Eigen::Affine3d &T_cam_tag_out) const
{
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

// 融合全部观测，求充电桩在车体坐标系下的最终位姿
bool ChargeDetect::FuseChargerPose(const std::vector<TagObservation> &all_obs)
{
    // 功能：将所有相机/标签的观测融合为 charger 在 vehicle 坐标系下的位姿。
    // 输入：all_obs 包含每个观测的 T_cam_tag 与 T_vehicle_tag。
    // 产出：成员变量 T_vehicle_charger_ / T_charger_vehicle_ 与 has_pose_。
    // 坐标系：
    //   - vehicle：x 前、y 左、z 上（前左上）。
    //   - charger / tag：x 右、y 下、z 前（右下前，与 OpenCV/AprilTag 默认一致）。
    //   - 为保证多标签平面拟合的一致性，需要先把 charger/tag 点转换到 vehicle 坐标系再做求解。
    if (all_obs.empty())
    {
        return false;
    }

    // 1) 对同一 tag 只保留最近的那次观测，避免重复点拉偏结果
    std::unordered_map<int, TagObservation> best_obs_map;
    for (const auto &obs : all_obs)
    {
        auto iter = best_obs_map.find(obs.tag_id);
        if (iter == best_obs_map.end() || obs.T_cam_tag.translation().norm() < iter->second.T_cam_tag.translation().norm())
        {
            best_obs_map[obs.tag_id] = obs;
        }
    }

    // 2) 收集：charger 坐标系下的标签位置 & vehicle 坐标系下的对应位置
    const std::size_t n = best_obs_map.size();
    std::vector<Eigen::Vector3d> charger_pts;          // 原始：charger 右下前
    std::vector<Eigen::Vector3d> charger_pts_vehicle;  // 已转换到 vehicle 前左上
    std::vector<Eigen::Vector3d> vehicle_pts;          // 观测：vehicle 前左上
    charger_pts.reserve(n);
    charger_pts_vehicle.reserve(n);
    vehicle_pts.reserve(n);

    // 固定轴变换：charger(右、下、前) -> vehicle(前、左、上)
    //   e_x(c) = 右  -> -y(v)
    //   e_y(c) = 下  -> -z(v)
    //   e_z(c) = 前  ->  x(v)
    static const Eigen::Matrix3d R_vehicle_charger_frame =
        (Eigen::Matrix3d() << 0, 0, 1,
                              -1, 0, 0,
                               0, -1, 0)
            .finished();

    for (const auto &kv : best_obs_map)
    {
        const auto &obs = kv.second;
        auto iter = tag_param_map_.find(obs.tag_id);
        if (iter == tag_param_map_.end())
        {
            continue;
        }
        Eigen::Vector3d p_charger = iter->second.T_tag_charger.translation();
        charger_pts.push_back(p_charger);
        charger_pts_vehicle.push_back(R_vehicle_charger_frame * p_charger);
        vehicle_pts.push_back(obs.T_vehicle_tag.translation());
    }
    // std::cout << "charger_pts (charger frame RDF):\n";
    // for (const auto &pt : charger_pts){
    //     std::cout <<"\t"<<pt.transpose()<<std::endl;
    // }

    // std::cout << "\ncharger_pts_vehicle (converted to vehicle frame FLU):\n";
    // for (const auto &pt : charger_pts_vehicle){
    //     std::cout <<"\t"<<pt.transpose()<<std::endl;
    // }

    // std::cout << "\nvehicle_pts :\n";
    // for (const auto &pt : vehicle_pts){
    //     std::cout <<"\t"<<pt.transpose()<<std::endl;
    // }
    std::cout << std::endl;

    if (charger_pts.empty())
    {
        return false;
    }

    // 3) 计算两组点的质心，为平面对齐做准备
    Eigen::Vector3d charger_mean = Eigen::Vector3d::Zero();
    Eigen::Vector3d vehicle_mean = Eigen::Vector3d::Zero();
    for (std::size_t i = 0; i < charger_pts_vehicle.size(); ++i)
    {
        charger_mean += charger_pts_vehicle[i];
        vehicle_mean += vehicle_pts[i];
    }
    charger_mean /= static_cast<double>(charger_pts_vehicle.size());
    vehicle_mean /= static_cast<double>(vehicle_pts.size());

    // std::cout << "charger_mean:" << charger_mean.transpose() << std::endl;
    // std::cout << "vehicle_mean:" << vehicle_mean.transpose() << std::endl;

    Eigen::Affine3d T_vehicle_charger = Eigen::Affine3d::Identity();

    if (charger_pts_vehicle.size() >= 2)
    {
        // 4a) 两个及以上标签：只在 x-z 平面最小二乘估计 yaw，忽略高度误差
        double a = 0.0;
        double b = 0.0;
        for (std::size_t i = 0; i < charger_pts_vehicle.size(); ++i)
        {
            double dx_c = charger_pts_vehicle[i].x() - charger_mean.x();
            double dy_c = charger_pts_vehicle[i].y() - charger_mean.y();
            double dx_v = vehicle_pts[i].x() - vehicle_mean.x();
            double dy_v = vehicle_pts[i].y() - vehicle_mean.y();
            a += dx_c * dx_v + dy_c * dy_v;
            b += dx_c * dy_v - dy_c * dx_v;
        }

        double yaw = std::atan2(b, a);
        Eigen::Matrix3d R_yaw = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        Eigen::Matrix3d R = R_yaw * R_vehicle_charger_frame; // 总旋转：先固定位姿变换，再估计的 yaw
        Eigen::Vector3d t_xy = vehicle_mean - R_yaw * charger_mean;
        double t_z = 0.0;
        for (std::size_t i = 0; i < charger_pts_vehicle.size(); ++i)
        {
            t_z += vehicle_pts[i].z() - charger_pts_vehicle[i].z();
        }
        t_z /= static_cast<double>(charger_pts_vehicle.size());
        T_vehicle_charger.linear() = R;
        T_vehicle_charger.translation() = Eigen::Vector3d(t_xy.x(), t_xy.y(), t_z);
    }
    else
    {
        // 4b) 仅有一个标签：直接用观测 pose 与配置的 tag->charger 关系求解
        const TagObservation &obs = all_obs.front();
        auto iter = tag_param_map_.find(obs.tag_id);
        if (iter == tag_param_map_.end())
        {
            return false;
        }
        T_vehicle_charger = obs.T_vehicle_tag * iter->second.T_tag_charger.inverse();
        T_vehicle_charger.linear() = T_vehicle_charger.linear();
    }

    T_vehicle_charger_ = T_vehicle_charger;
    T_charger_vehicle_ = T_vehicle_charger_.inverse();
    has_pose_ = true;
    return true;
}

// 读取最近一次融合结果（车体 <-> 充电桩位姿），无结果返回 false
bool ChargeDetect::GetLastPose(Eigen::Affine3d &T_charger_vehicle_out, Eigen::Affine3d &T_vehicle_charger_out) const
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (!has_pose_)
    {
        return false;
    }
    T_charger_vehicle_out = T_charger_vehicle_;
    T_vehicle_charger_out = T_vehicle_charger_;
    return true;
}

// 获取最近一次“最近标签”的相机-标签位姿与来源信息
bool ChargeDetect::GetLastCamTagPose(Eigen::Affine3d &T_cam_tag_out, int &source_out, int &tag_id_out) const
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (!has_pose_ || last_source_ < 0)
    {
        return false;
    }
    source_out = last_source_;
    tag_id_out = last_tag_id_;
    T_cam_tag_out = last_best_obs_.T_cam_tag;
    return true;
}

// 返回三路相机的原始 detection 指针及有效性，用于可视化/调试
void ChargeDetect::GetLastDetections(apriltag_detection_t *&left, apriltag_detection_t *&rgb, apriltag_detection_t *&right,
                                     bool &left_valid, bool &rgb_valid, bool &right_valid) const
{
    std::lock_guard<std::mutex> lock(mutex_);
    left_valid = last_left_valid_;
    rgb_valid = last_rgb_valid_;
    right_valid = last_right_valid_;
    left = (last_left_valid_ && !last_left_.observations.empty()) ? last_left_.observations.front().raw_detection : nullptr;
    rgb = (last_rgb_valid_ && !last_rgb_.observations.empty()) ? last_rgb_.observations.front().raw_detection : nullptr;
    right = (last_right_valid_ && !last_right_.observations.empty()) ? last_right_.observations.front().raw_detection : nullptr;
}

// 获取指定相机最近距离的标签位姿及 ID
bool ChargeDetect::GetCamTagPose(const int cam_id, Eigen::Affine3d &T_cam_tag_out, int &tag_id_out) const
{
    std::lock_guard<std::mutex> lock(mutex_);
    const std::vector<TagObservation> *vec = nullptr;
    if (cam_id == 0)
    {
        vec = &last_left_.observations;
    }
    else if (cam_id == 1)
    {
        vec = &last_rgb_.observations;
    }
    else if (cam_id == 2)
    {
        vec = &last_right_.observations;
    }
    else
    {
        return false;
    }

    if (vec->empty())
    {
        return false;
    }

    TagObservation best = SelectNearest(*vec);
    T_cam_tag_out = best.T_cam_tag;
    tag_id_out = best.tag_id;
    return true;
}

// 获取指定相机的所有原始 detection 指针列表
void ChargeDetect::GetLastRawDetections(const int cam_id, std::vector<apriltag_detection_t *> &dets_out) const
{
    std::lock_guard<std::mutex> lock(mutex_);
    const std::vector<TagObservation> *vec = nullptr;
    if (cam_id == 0)
    {
        vec = &last_left_.observations;
    }
    else if (cam_id == 1)
    {
        vec = &last_rgb_.observations;
    }
    else if (cam_id == 2)
    {
        vec = &last_right_.observations;
    }
    else
    {
        return;
    }
    for (const auto &obs : *vec)
    {
        if (obs.raw_detection)
        {
            dets_out.push_back(obs.raw_detection);
        }
    }
}

// 获取标签在车体坐标系下的位置列表，可选单相机或全部
void ChargeDetect::GetLastTagPositionsVehicle(const int cam_id, std::vector<Eigen::Vector3d> &positions_out, std::vector<int> &ids_out) const
{
    std::lock_guard<std::mutex> lock(mutex_);
    const std::vector<TagObservation> *vec = nullptr;
    if (cam_id == 0)
    {
        vec = &last_left_.observations;
    }
    else if (cam_id == 1)
    {
        vec = &last_rgb_.observations;
    }
    else if (cam_id == 2)
    {
        vec = &last_right_.observations;
    }
    else if (cam_id < 0)
    {
        // gather all
        std::vector<const std::vector<TagObservation> *> all = {&last_left_.observations, &last_rgb_.observations, &last_right_.observations};
        for (auto v : all)
        {
            for (const auto &obs : *v)
            {
              positions_out.push_back(obs.T_vehicle_tag.translation());
              ids_out.push_back(obs.tag_id);
            }
        }
        return;
    }
    else
    {
        return;
    }
    for (const auto &obs : *vec)
    {
      positions_out.push_back(obs.T_vehicle_tag.translation());
        ids_out.push_back(obs.tag_id);
    }
}

// 获取标签在车体坐标系下的位姿列表及来源相机，可选单相机或全部
void ChargeDetect::GetLastTagPosesVehicle(const int cam_id, std::vector<Eigen::Affine3d> &poses_out, std::vector<int> &ids_out, std::vector<int> &sources_out) const
{
    std::lock_guard<std::mutex> lock(mutex_);
    auto collect = [&](const std::vector<TagObservation> &vec)
    {
        for (const auto &obs : vec)
        {
          poses_out.push_back(obs.T_vehicle_tag);
          ids_out.push_back(obs.tag_id);
          sources_out.push_back(obs.cam_id);
        }
    };

    if (cam_id == 0)
    {
        collect(last_left_.observations);
    }
    else if (cam_id == 1)
    {
        collect(last_rgb_.observations);
    }
    else if (cam_id == 2)
    {
        collect(last_right_.observations);
    }
    else if (cam_id < 0)
    {
        collect(last_left_.observations);
        collect(last_rgb_.observations);
        collect(last_right_.observations);
    }
}

// 读取标签配置文件（YAML），解析 id/size/位姿
bool ChargeDetect::LoadTagConfig(const std::string &file_path, std::vector<ChargeTagParam> &params_out, std::string &error_msg)
{
    try
    {
        YAML::Node config = YAML::LoadFile(file_path);
        if (!config["tags"] || !config["tags"].IsSequence())
        {
            error_msg = "tag_config.yaml 缺少 tags 列表";
            return false;
        }

        params_out.clear();
        for (const auto &node : config["tags"])
        {
            if (!node["id"] || !node["size"] || !node["pose"])
            {
                continue;
            }
            ChargeTagParam param;
            param.id = node["id"].as<int>();
            param.size = node["size"].as<double>();

            Eigen::Vector3d trans = Eigen::Vector3d::Zero();
            Eigen::Vector3d rpy = Eigen::Vector3d::Zero();

            if (node["pose"]["xyz"] && node["pose"]["xyz"].IsSequence() && node["pose"]["xyz"].size() == 3)
            {
                trans.x() = node["pose"]["xyz"][0].as<double>();
                trans.y() = node["pose"]["xyz"][1].as<double>();
                trans.z() = node["pose"]["xyz"][2].as<double>();
            }

            if (node["pose"]["rpy"] && node["pose"]["rpy"].IsSequence() && node["pose"]["rpy"].size() == 3)
            {
                rpy.x() = node["pose"]["rpy"][0].as<double>();
                rpy.y() = node["pose"]["rpy"][1].as<double>();
                rpy.z() = node["pose"]["rpy"][2].as<double>();
            }

            Eigen::Affine3d T = Eigen::Affine3d::Identity();
            Eigen::Matrix3d R = (Eigen::AngleAxisd(rpy.x(), Eigen::Vector3d::UnitX()) *
                                 Eigen::AngleAxisd(rpy.y(), Eigen::Vector3d::UnitY()) *
                                 Eigen::AngleAxisd(rpy.z(), Eigen::Vector3d::UnitZ()))
                                    .toRotationMatrix();
            T.linear() = R;
            T.translation() = trans;
            param.T_tag_charger = T;
            params_out.push_back(param);
        }

        if (params_out.empty())
        {
            error_msg = "tag_config.yaml 未解析到有效标签配置";
            return false;
        }
        return true;
    }
    catch (const YAML::Exception &e)
    {
        error_msg = e.what();
        return false;
    }
}
