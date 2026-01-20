#pragma once

#include "apriltag3/tag36h11.h"
#include "apriltag3/tagCustom48h12.h"
#include "apriltag3/apriltag_pose.h"
#include <eigen3/Eigen/Dense>
#include <eigen3/Eigen/Geometry>
#include <opencv2/opencv.hpp>
#include <yaml-cpp/yaml.h>
#include <mutex>
#include <unordered_map>
#include <vector>

// 单个 AprilTag 的配置参数：ID、边长以及标签坐标系到充电桩坐标系的变换
struct ChargeTagParam
{
    int id{0};
    double size{0.0};
    Eigen::Affine3d T_tag_charger{Eigen::Affine3d::Identity()};
};

class ChargeDetect
{
public:
    // 构造：输入标签参数及左右、RGB 相机到车体的外参
    ChargeDetect(const std::vector<ChargeTagParam> &tag_params,
                 const Eigen::Affine3d &T_left_vehicle,
                 const Eigen::Affine3d &T_rgb_vehicle,
                 const Eigen::Affine3d &T_right_vehicle);

    // 析构：释放 AprilTag 检测器与上一次检测内存
    ~ChargeDetect();

    // 设置双目相机内参（左右共用），baseline 仅为占位暂未使用
    void SetStereoCamInfo(const double &fx, const double &fy, const double &cx, const double &cy, const double &base_line);
    // 设置 RGB 相机内参
    void SetRGBCamInfo(const double &fx, const double &fy, const double &cx, const double &cy);

    // 同步处理三路图像，返回是否检测到至少一个标签并完成位姿融合
    bool Detect(const cv::Mat &image_left, const cv::Mat &image_rgb, const cv::Mat &image_right);

    // 获取最近一次融合出的充电桩位姿（车体坐标系 <-> 充电桩坐标系）
    bool GetLastPose(Eigen::Affine3d &T_charger_vehicle_out, Eigen::Affine3d &T_vehicle_charger_out) const;
    // 获取最近一次最近距离的相机-标签位姿，以及来源相机/标签 ID
    bool GetLastCamTagPose(Eigen::Affine3d &T_cam_tag_out, int &source_out, int &tag_id_out) const;
    // 获取三路相机的原始检测指针及有效性标志（用于可视化或调试）
    void GetLastDetections(apriltag_detection_t *&left, apriltag_detection_t *&rgb, apriltag_detection_t *&right,
                           bool &left_valid, bool &rgb_valid, bool &right_valid) const;
    // 查询指定相机最近一次最近的标签位姿与 ID
    bool GetCamTagPose(const int cam_id, Eigen::Affine3d &T_cam_tag_out, int &tag_id_out) const;
    // 取回指定相机的原始 detection 列表指针
    void GetLastRawDetections(const int cam_id, std::vector<apriltag_detection_t *> &dets_out) const;
    // 取回指定相机（或全部）标签在车体坐标系下的位置集合
    void GetLastTagPositionsVehicle(const int cam_id, std::vector<Eigen::Vector3d> &positions_out, std::vector<int> &ids_out) const;
    // 取回指定相机（或全部）标签在车体坐标系下的位姿集合及来源相机
    void GetLastTagPosesVehicle(const int cam_id, std::vector<Eigen::Affine3d> &poses_out, std::vector<int> &ids_out, std::vector<int> &sources_out) const;

    // 从 YAML 文件加载标签配置（id/size/相对充电桩位姿）
    static bool LoadTagConfig(const std::string &file_path, std::vector<ChargeTagParam> &params_out, std::string &error_msg);

private:
    // 单个观测信息：相机 ID、标签 ID、相机/车体系下的标签位姿及原始 detection 指针
    struct TagObservation
    {
        int tag_id{0};
        int cam_id{0}; // 0-left,1-rgb,2-right
        Eigen::Affine3d T_cam_tag{Eigen::Affine3d::Identity()};     // tag -> cam
        Eigen::Affine3d T_vehicle_tag{Eigen::Affine3d::Identity()}; // tag -> vehicle（标签在车体坐标系下的位姿）
        apriltag_detection_t *raw_detection{nullptr};
    };

    // 相机检测结果：所有观测与原始 detection 数组（用于销毁）
    struct CameraDetections
    {
        std::vector<TagObservation> observations;
        zarray_t *raw_array{nullptr};
    };

    // 清理上一次检测的 zarray_t，防止内存泄漏
    void DestroyDetections();
    // 单路相机检测 AprilTag，输出观测集合及标志，可选预处理（二值化）
    bool DetectSingleCamera(const cv::Mat &image,
                            apriltag_detector_t *detector,
                            apriltag_detection_info_t &info_template,
                            const Eigen::Affine3d &T_cam_vehicle,
                            const int cam_id,
                            CameraDetections &result,
                            const bool use_preprocess);
    // 用 PnP 求解单个标签在相机坐标系下的位姿
    bool SolveTagPoseWithPnP(const apriltag_detection_t *det,
                             apriltag_detection_info_t &info,
                             const double tag_size,
                             Eigen::Affine3d &T_cam_tag_out) const;
    // 融合多标签/多相机观测，求出 charger 在车体坐标系下的位姿
    bool FuseChargerPose(const std::vector<TagObservation> &all_obs);
    // 在一组观测里选距离最近的标签
    TagObservation SelectNearest(const std::vector<TagObservation> &obs) const;

private:
    apriltag_family_t *tf_tag_;
    apriltag_detector_t *td_left_;
    apriltag_detector_t *td_rgb_;
    apriltag_detector_t *td_right_;

    apriltag_detection_info_t info_tag_left_;
    apriltag_detection_info_t info_tag_rgb_;
    apriltag_detection_info_t info_tag_right_;

    Eigen::Affine3d T_left_vehicle_;
    Eigen::Affine3d T_rgb_vehicle_;
    Eigen::Affine3d T_right_vehicle_;

    CameraDetections last_left_;
    CameraDetections last_rgb_;
    CameraDetections last_right_;

    bool last_left_valid_{false};
    bool last_rgb_valid_{false};
    bool last_right_valid_{false};
    int last_source_{-1}; // 0 left,1 rgb,2 right,3 fused2,4 fused3
    int last_tag_id_{-1};
    TagObservation last_best_obs_;

    Eigen::Affine3d T_vehicle_charger_{Eigen::Affine3d::Identity()};
    Eigen::Affine3d T_charger_vehicle_{Eigen::Affine3d::Identity()};
    bool has_pose_{false};

    std::unordered_map<int, ChargeTagParam> tag_param_map_;
    std::vector<ChargeTagParam> tag_params_;

    mutable std::mutex mutex_;
};
