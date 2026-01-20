#pragma once

#include "opencv2/opencv.hpp"

#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/CompressedImage.h>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
//#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/time_synchronizer.h>


namespace wx {

namespace cb = cv_bridge;
namespace sm = sensor_msgs;
namespace mf = message_filters;    
    
struct TRosComm {
public:
    TRosComm(const ros::NodeHandle& pnh) noexcept;
    // virtual ~TRosComm() noexcept = default;
    ~TRosComm() noexcept = default;

    void StereoCb(const sm::ImageConstPtr& image0_ptr,
        const sm::ImageConstPtr& image1_ptr);

    void StereoCbCompressed(const sm::CompressedImageConstPtr& image0_ptr,
        const sensor_msgs::CompressedImageConstPtr& image1_ptr);    

public:
    std::function<void(const cv::Mat &)> detect_;        
private:
    std::string image0_topic { "/baton/image_left" };
    std::string image1_topic { "/baton/image_right" };
    ros::NodeHandle pnh_;
    mf::Subscriber<sm::Image> sub_image0_;
    mf::Subscriber<sm::Image> sub_image1_;

    /*
    * 如果直接定义sync_stereo_，需要构造TRosComm时，提前构造之，因为其没有缺省的构造函数
    * sync_stereo_(sub_image0_, sub_image1_, sub_image0_info_, sub_image1_info_, 10)
    * 另一个方法是借助std::optional
        mf::TimeSynchronizer<sensor_msgs::msg::Image, sensor_msgs::msg::Image,
            sensor_pub::msg::ImageInfo, sensor_pub::msg::ImageInfo> sync_stereo_; // method 1
    */
    using SyncStereo = mf::TimeSynchronizer<sensor_msgs::Image, sensor_msgs::Image>;
    std::optional<SyncStereo> sync_stereo_; // method 2

    mf::Subscriber<sensor_msgs::CompressedImage> sub_compressed_image0_;
    mf::Subscriber<sm::CompressedImage> sub_compressed_image1_;
    using SyncStereoCompressed = mf::TimeSynchronizer<sensor_msgs::CompressedImage, sensor_msgs::CompressedImage>;
    std::optional<SyncStereoCompressed> sync_stereo_compressed_;
};

} // namespace wx