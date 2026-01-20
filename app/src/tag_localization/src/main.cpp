#include "ros_communication.h"
#include "tag_localization.h"
using namespace wx;

int main(int argc, char** argv) {
    //
    ros::init(argc, argv, "tag_localizaton_node");  // node name
    ros::MultiThreadedSpinner spinner(6);  // use 6 threads
    ros::NodeHandle n("~");
    TRosComm rc(n);

    TTagLocalization localizer;
    rc.detect_ = std::bind(&TTagLocalization::detect, &localizer, std::placeholders::_1);

    // ros::spin();
    spinner.spin();

    return 0;
}