
#include <brclcpp/time/rate.h>
#include "vision_odom_fusion.h"

int main(int argc, char *argv[])
{
	fprintf(stderr, "=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=\n");
	fprintf(stderr, "vision_odom_fusion VERSION: %s, TIMESTAMP: %s, BRANCH: %s \n", DEBIAN_VERSION, TIMESTAMP, BRANCH);
	fprintf(stderr, "=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=\n");
	
    brclcpp::Init(argc, argv);
	
	auto node = brclcpp::CreateNode("vision_odom_fusion");
	
    BRCLCPP_INFO(node->GetLogger(), "Start Fusion Adapter.");
	
	auto vof = std::make_shared<VisionOdomFusion>(node);
	vof->init();
	
	brclcpp::Rate rate((double)MAIN_LOOP_RATE_HZ);
	while (brclcpp::Ok())
	{
		brclcpp::SpinSome(node);
		vof->spinOnce();
		rate.Sleep();
	}
	
	BRCLCPP_INFO(node->GetLogger(), "Stop Fusion Adapter.");
	brclcpp::Shutdown();
	
	return 0;
}

