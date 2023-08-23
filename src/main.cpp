
#include "vision_odom_fusion.h"
#include <brclcpp/time/rate.h>

int main(int argc, char *argv[])
{
    brclcpp::Init(argc, argv);
	
	auto node = brclcpp::CreateNode("vision_odom_fusion");
	
    printf("Start Vision Adapter.\n");
	
	auto vof = std::make_shared<VisionOdomFusion>(node);
	vof->init();
	
	brclcpp::Rate rate((double)MAIN_LOOP_RATE_HZ);
	while (brclcpp::Ok())
	{
		brclcpp::SpinSome(node);
		vof->publish_vision_request();
		vof->compute_fusion();
		rate.Sleep();
	}
	
    brclcpp::Shutdown();
    printf("Stop Vision Adapter.\n");
	
    return 0;
}

