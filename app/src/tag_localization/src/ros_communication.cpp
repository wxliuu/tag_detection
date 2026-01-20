
#include "ros_communication.h"
#include <opencv2/highgui.hpp>

namespace wx {
TRosComm::TRosComm(const ros::NodeHandle& pnh) noexcept
    : pnh_(pnh)
    , sub_image0_(pnh_, image0_topic, 5)
    , sub_image1_(pnh_, image1_topic, 5)
    // , sync_stereo_(sub_image0_, sub_image1_, sub_image0_info_, sub_image1_info_, 10) // method 1  
{
    sync_stereo_.emplace(sub_image0_, sub_image1_, 5); // method 2
    sync_stereo_->registerCallback(&TRosComm::StereoCb, this);

    std::string cam0_topic = image0_topic;
    std::string cam1_topic = image1_topic;
    cam0_topic += std::string("/compressed");
    cam1_topic += std::string("/compressed");
    sub_compressed_image0_.subscribe(pnh_, cam0_topic,5);
    sub_compressed_image1_.subscribe(pnh_, cam1_topic,5);

    sync_stereo_compressed_.emplace(sub_compressed_image0_, sub_compressed_image1_, 5);
    sync_stereo_compressed_->registerCallback(&TRosComm::StereoCbCompressed, this);
}

void TRosComm::StereoCb(const sm::ImageConstPtr& image0_ptr,
                       const sm::ImageConstPtr& image1_ptr) {
    //
    u_int64_t t_ns =
      image0_ptr->header.stamp.nsec + image0_ptr->header.stamp.sec * 1e9;
    
    // cv::Mat image0, image1;
    // auto image0 = cv_bridge::toCvShare(image0_ptr, "mono8")->image;
    // auto image1 = cv_bridge::toCvShare(image1_ptr, "mono8")->image;
    auto image0 = cb::toCvShare(image0_ptr)->image;  // cv::Mat类型
    auto image1 = cb::toCvShare(image1_ptr)->image;
    detect_(image0);

#if 0
    const uint8_t* data_in0 = nullptr;
    const uint8_t* data_in1 = nullptr;
    
    data_in0 = image0.ptr();
    data_in1 = image1.ptr();
    // data_in0 = (const uint8_t*)image0_ptr->data.data();
    // data_in1 = (const uint8_t*)image1_ptr->data.data();

    cv::imshow("image0", image0);
    cv::waitKey(0);
#endif    

}

void TRosComm::StereoCbCompressed(const sm::CompressedImageConstPtr& image0_ptr,
    const sensor_msgs::CompressedImageConstPtr& image1_ptr)
{
    auto image0 = cv_bridge::toCvCopy(image0_ptr)->image; 
    auto image1 = cv_bridge::toCvCopy(image1_ptr)->image;

    // cv::Mat img0 = cv::imdecode(
    //     cv::Mat(image0_ptr->data), cv::IMREAD_GRAYSCALE);
    // cv::Mat img1 = cv::imdecode(
    //     cv::Mat(image1_ptr->data), cv::IMREAD_GRAYSCALE);

    detect_(image0);
}


} // namespace wx