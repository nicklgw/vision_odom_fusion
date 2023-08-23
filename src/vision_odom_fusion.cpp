
#include "vision_odom_fusion.h"
#include <cmath>

static inline double getYaw(const bros::geometry_msgs::Quaternion &q)
{
	// yaw (z-axis rotation)
	double siny_cosp = 2 * (q.w() * q.z() + q.x() * q.y());
	double cosy_cosp = 1 - 2 * (q.y() * q.y() + q.z() * q.z());

	return std::atan2(siny_cosp, cosy_cosp);
}

static inline double normlizeAngle(double theta)
{
	return atan2(sin(theta), cos(theta));
}

static inline double TwistDeltaToCenter(double DeltaY, double DeltaR, double L)
{
	if(DeltaR == 0)
		return DeltaY;
	
	double newDeltaY = DeltaY+L * cos(DeltaR)-L;
	
	return newDeltaY;
}

VisionOdomFusion::VisionOdomFusion(const std::shared_ptr<brclcpp::Node> &nh)
{
	nh_ = nh;
	
	startX = 0;
	startY = 0; 
	startR = 0;
	aimX = 0; 
	aimY = 0; 
	aimR = 0;
}

void VisionOdomFusion::init(void)
{
	follow_line_pub_ = nh_->CreatePublisher<Msg_FollowLine>(PUB_TOPIC_FOLLOW_LINE, 10);
	
	vision_request_pub_ = nh_->CreatePublisher<visionCall>(SUB_TOPIC_VISION_REQUEST, 10);
	
	distance_motion_sub_ = nh_->CreateSubscriber<DistanceMotion>(SUB_TOPIC_MOTION_DISTANCE, 10, std::bind(&VisionOdomFusion::distance_motion_callback, this, std::placeholders::_1));
	
	static message_filters::Subscriber<bros::nav_msgs::Odometry> odom_sub(nh_, SUB_TOPIC_ODOM);
	static message_filters::Subscriber<visionAnswer> vision_response_sub(nh_, PUB_TOPIC_VISION_RESPONSE);
	static message_filters::TimeSynchronizer<bros::nav_msgs::Odometry, visionAnswer> sync(odom_sub, vision_response_sub, 10);
	sync.registerCallback(std::bind(&VisionOdomFusion::odom_vision_callback, this, std::placeholders::_1, std::placeholders::_2));
}

void VisionOdomFusion::publish_vision_request()
{
	static int msg_id = 100;
	
	auto msg = std::make_shared<visionCall>();
	msg->set_msgid(msg_id++);
	msg->set_rtol(0);
	msg->set_word("");
	
	vision_request_pub_->Publish(msg);
}

void VisionOdomFusion::odom_callback(const std::shared_ptr<bros::nav_msgs::Odometry>& msg)
{
	std::lock_guard<std::mutex> lockGuard(odom_mutex_);
	odom_ = msg;
}

void VisionOdomFusion::distance_motion_callback(const std::shared_ptr<DistanceMotion>& msg)
{
	std::lock_guard<std::mutex> lockGuard(distance_motion_mutex_);
	distance_motion_ = msg;
	
	printf("DistanceMotion id: %d, s: %d, x: %f, y: %f, r: %f \n", 
		msg->id(), msg->s(), msg->x(), msg->y(), msg->r());
	
	// 获取里程计当前值作为起点
	std::shared_ptr<bros::nav_msgs::Odometry> odom;
	{
		std::lock_guard<std::mutex> lockGuard(odom_mutex_);
		odom = odom_;
	}
	
	double deltaX = distance_motion_->x() / 1000.0;
	double deltaY = distance_motion_->y() / 1000.0;
	double deltaR = distance_motion_->r() * M_PI / 180.0;
	
	startX = odom->pose().pose().position().x();
	startY = odom->pose().pose().position().y();
	startR = getYaw(odom->pose().pose().orientation());
	
	aimX = startX + deltaY * cos(startR) - deltaY * sin(startR);
	aimY = startY + deltaX * sin(startR) + deltaY * cos(startR);
	aimR = startR + deltaR;	
}

void VisionOdomFusion::odom_vision_callback(const std::shared_ptr<const bros::nav_msgs::Odometry>& odom, const std::shared_ptr<const visionAnswer>& vision)
{
	printf("vision msgId: %d, offset_x: %f, offset_y: %f, angle: %f, status: %d, word: %s \n", 
		vision->msgid(), vision->offset_x(), vision->offset_y(), vision->angle(), vision->status(), vision->word().c_str());
	
	// 收到视觉偏差值
	double deltaY = vision->offset_y() / 1000.0;
	double deltaR = vision->angle() * M_PI / 180.0;
	deltaY = deltaY + WW_LF * sin(deltaR); // 将视觉反馈偏差,转换到车体Y轴上
	
	// 当前点
	double curX = odom->pose().pose().position().x();
	double curY = odom->pose().pose().position().y();	
	double curR = getYaw(odom->pose().pose().orientation());
	
	printf("odom X: %f, Y: %f, R: %f \n",curX, curY, curR);
	
	double A = curX - startX;
	double B = curY - startY;
	double C = aimX - startX;
	double D = aimY - startY;
	
	double K = (A * C + B * D) / (C * C + D * D);  //这个比例系数K 应也要做一定的限制 区间为[0 1]
	
	double AC = K * hypot(fabs(C), fabs(D));
	
	// 车体当前位置的在AB线上的 投影点C(odomX1,odomY1, curR)
	double odomX1 = startX + AC * cos(startR);
	double odomY1 = startY + AC * sin(startR);
		
	double odomR = normlizeAngle(normlizeAngle(startR)-normlizeAngle(deltaR));
	
	deltaY = TwistDeltaToCenter(deltaY, deltaR, LL_LF);
	
	double odomX = odomX1 + deltaY * sin(startR);
	double odomY = odomY1 + deltaY * cos(startR);
	
	// 发布融合后的里程计值
	{
		static uint32_t header_seq = 1;
		
		auto msg = std::make_shared<Msg_FollowLine>();
		
		auto header = msg->mutable_header();
		header->set_seq(header_seq++);
		header->set_stamp(brclcpp::Time::Now().ToNanosecond());		
		header->set_frame_id("odom");
		
		msg->set_is_use_ext_pose(true);
		msg->set_deltax(odomX);
		msg->set_deltay(odomY);
		msg->set_deltar(odomR);
		follow_line_pub_->Publish(msg);
		
		printf("vision_odom_fusion odom X: %f, Y: %f, R: %f \n", odomX, odomY, odomR);
	}
}

