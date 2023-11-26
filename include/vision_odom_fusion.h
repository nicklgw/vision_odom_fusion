
#ifndef __VISION_ODOM_FUSION_H__
#define __VISION_ODOM_FUSION_H__

#include <brclcpp/brclcpp.h>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include "Odometry.pb.h"
#include "FollowLine.pb.h"
#include "FloorTileVision.pb.h"
#include "DistanceMotion.pb.h"
#include "VisualCorrection.pb.h"
#include "visionNodeManager.pb.h"

#define SUB_TOPIC_ODOM                     	"/odom"						// 轮式里程计
#define PUB_TOPIC_FOLLOW_LINE				"/FollowLine"
#define PUB_TOPIC_VISION_REQUEST			"/CameraChassisRequst"
#define SUB_TOPIC_VISION_RESPONSE			"/CameraChassisResponse"

#define SUB_TOPIC_MOTION_DISTANCE_FL		"/motion_distance_fl"		// 订阅需要使用FollowLine的定距移动请求
#define PUB_TOPIC_MOTION_DISTANCE			"/motion_distance"
#define SUB_TOPIC_MOTION_DISTANCE_STATE		"/motion_distance_state"

#define SUB_VISUAL_CORRECTION				"/VisualCorrection"			// 选择某路相机生效，并携带请求参数

#define DELAY_PERIOD_COMMAND 				(2)							// 延迟2个周期，再发送定距移动任务请求

#define MAIN_LOOP_RATE_HZ 					(33)

// 左前方相机在车体中心的位置
#define WW_LF 								(0.355)
#define LL_LF 								(0.352)

// 右前方相机在车体中心的位置
#define WW_RF 								(0.355)
#define LL_RF 								(0.352)

/*
 * 1.在Web上，打开FollowLine功能开关
 * 2.手动任务请求后，先发送FollowLine
 * 3.延迟几个周期后，再发送真正的定距移动任务
 */

class VisionOdomFusion 
{
  public:	
	struct Pose
	{
		double X = 0.0;
		double Y = 0.0;
		double R = 0.0;
	};
	
	struct FusionInput
	{
		// 输入参数
		Pose start, aim;
		std::shared_ptr<bros::nav_msgs::Odometry> odom;
		std::shared_ptr<CameraChassisResponse> vision;
		
		// 输出 更新后的odom(X,Y,R)值
		//Pose updated_odom; 
	};
	
  public:
	VisionOdomFusion(const std::shared_ptr<brclcpp::Node> &nh);
	
	void init(void);
	
  public:  	
	void spinOnce(void);	
	
  private:
	void compute_fusion();
	void publish_vision_request();	
	void publish_follow_line(const Pose &updated_odom);	
	void publish_real_distance();
	
	void odom_callback(const std::shared_ptr<bros::nav_msgs::Odometry>& msg);	
	void vision_callback(const std::shared_ptr<CameraChassisResponse>& msg);
	
	void distance_fl_callback(const std::shared_ptr<DistanceMotion>& msg);
	void distance_state_callback(const std::shared_ptr<DistanceMotionState>& msg);
	
	void visual_correction_callback(const std::shared_ptr<VisualCorrection>& msg);
	
	int compute_fusion(const std::shared_ptr<VisualCorrection> &visual_correction, const FusionInput &fusion_input, Pose &updated_odom);
	
  private:
	std::shared_ptr<brclcpp::Node> nh_;
	
	std::shared_ptr<bros::nav_msgs::Odometry> odom_;
	std::mutex odom_mutex_;
	
	std::shared_ptr<CameraChassisResponse> vision_;
	std::mutex vision_mutex_;
	
	std::shared_ptr<VisualCorrection> visual_correction_;
	std::mutex visual_correction_mutex_;
	
	std::shared_ptr<brclcpp::Subscriber<VisualCorrection>> visual_correction_sub_;
	
	std::shared_ptr<brclcpp::Subscriber<bros::nav_msgs::Odometry>> odom_sub_;	
	std::shared_ptr<brclcpp::Publisher<Msg_FollowLine>> follow_line_pub_;
		
	std::shared_ptr<brclcpp::Subscriber<CameraChassisResponse>> vision_response_sub_;
	std::shared_ptr<brclcpp::Publisher<CameraChassisRequst>> vision_request_pub_;
	
	std::shared_ptr<brclcpp::Publisher<DistanceMotion>> distance_pub_;
	std::shared_ptr<brclcpp::Subscriber<DistanceMotionState>> distance_state_sub_;
	std::shared_ptr<brclcpp::Subscriber<DistanceMotion>> distance_fl_sub_;
	
	Pose start_, aim_;
	std::mutex start_aim_mutex_;
	
	std::shared_ptr<DistanceMotion> distance_accepted_;
	bool fusion_run_;
	int count_follow_line_published_; // 收到任务后，发送了几次FolloLine
};

#endif // __VISION_ODOM_FUSION_H__

