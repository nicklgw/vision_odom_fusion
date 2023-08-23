
#ifndef __VISION_ODOM_FUSION_H__
#define __VISION_ODOM_FUSION_H__

#include <brclcpp/brclcpp.h>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include "Odometry.pb.h"
#include "FollowLine.pb.h"
#include "FloorTileVision.pb.h"
#include "DistanceMotion.pb.h"

#define SUB_TOPIC_ODOM                     	"/odom"						// 轮式里程计
#define PUB_TOPIC_FOLLOW_LINE				"/FollowLine"
#define SUB_TOPIC_VISION_REQUEST			"/visionCallRequest"
#define PUB_TOPIC_VISION_RESPONSE			"/visionAnswerResponse"
#define SUB_TOPIC_MOTION_DISTANCE			"/motion_distance"
#define SUB_TOPIC_MOTION_DISTANCE_STATE		"/motion_distance_state"

#define MAIN_LOOP_RATE_HZ 					(20)

// 左前方相机
#define WW_LF 									(0.208)
#define LL_LF 									(0.329)


class VisionOdomFusion 
{
  public:
	VisionOdomFusion(const std::shared_ptr<brclcpp::Node> &nh);
	
	void init(void);
	
  public:
	void publish_vision_request();	
	void compute_fusion();
	
  private:
  	
	void odom_callback(const std::shared_ptr<bros::nav_msgs::Odometry>& msg);	
	void vision_callback(const std::shared_ptr<visionAnswer>& msg);
	
	void distance_motion_callback(const std::shared_ptr<DistanceMotion>& msg);	
	void motion_distance_state_callback(const std::shared_ptr<DistanceMotionState>& msg);
	
	void publish_follow_line(double odomX, double odomY, double odomR);
	
  private:
	std::shared_ptr<brclcpp::Node> nh_;
	
	std::shared_ptr<bros::nav_msgs::Odometry> odom_;
	std::mutex odom_mutex_;
	
	std::shared_ptr<visionAnswer> vision_;
	std::mutex vision_mutex_;
	
	std::shared_ptr<brclcpp::Subscriber<bros::nav_msgs::Odometry>> odom_sub_;	
	std::shared_ptr<brclcpp::Publisher<Msg_FollowLine>> follow_line_pub_;
	
	std::shared_ptr<brclcpp::Subscriber<visionAnswer>> vision_response_sub_;
	std::shared_ptr<brclcpp::Publisher<visionCall>> vision_request_pub_;
	
	std::shared_ptr<brclcpp::Subscriber<DistanceMotion>> distance_motion_sub_;	
	std::shared_ptr<brclcpp::Subscriber<DistanceMotionState>> distance_motion_state_sub_;
	
	double startX_, startY_, startR_;
	double aimX_, aimY_, aimR_;
	std::mutex start_aim_mutex_;
	
	std::shared_ptr<DistanceMotion> distance_motion_accepted_;
	bool fusion_run_;
};

#endif // __VISION_ODOM_FUSION_H__

