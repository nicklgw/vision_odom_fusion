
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
	if (DeltaR == 0)
		return DeltaY;
	
	double newDeltaY = DeltaY + L * cos(DeltaR) - L;
	
	return newDeltaY;
}

VisionOdomFusion::VisionOdomFusion(const std::shared_ptr<brclcpp::Node> &nh)
{
	nh_ = nh;
	
	startX_= 0;
	startY_= 0; 
	startR_= 0;
	aimX_= 0; 
	aimY_= 0; 
	aimR_= 0;
	
	fusion_run_= false;
	
	visual_correction_ = std::make_shared<VisualCorrection>();
	visual_correction_->set_msgid(100);
	visual_correction_->set_view_type(3); // 视觉引导方式 1，左后，2右后，3左前，4右前
	visual_correction_->set_offset_left(150); // 左边保持的偏移量 单位mm
}

void VisionOdomFusion::spinOnce()
{
	publish_vision_request();
	compute_fusion();	
}

void VisionOdomFusion::init(void)
{
	visual_correction_sub_ = nh_->CreateSubscriber<VisualCorrection>(SUB_VISUAL_CORRECTION, 10, std::bind(&VisionOdomFusion::visual_correction_callback, this, std::placeholders::_1));
	
	odom_sub_ = nh_->CreateSubscriber<bros::nav_msgs::Odometry>(SUB_TOPIC_ODOM, 10, std::bind(&VisionOdomFusion::odom_callback, this, std::placeholders::_1));
	
	follow_line_pub_ = nh_->CreatePublisher<Msg_FollowLine>(PUB_TOPIC_FOLLOW_LINE, 10);
	
	vision_request_pub_ = nh_->CreatePublisher<visionCall>(PUB_TOPIC_VISION_REQUEST, 10);
	
	brclcpp::QoS qos1(1);
	qos1.GetQosProfile().m_durability = brdds::DURABILITY_POLICY_VOLATILE;
	vision_response_sub_ = nh_->CreateSubscriber<visionAnswer>(SUB_TOPIC_VISION_RESPONSE, qos1, std::bind(&VisionOdomFusion::vision_callback, this, std::placeholders::_1));
	
	brclcpp::QoS qos(10);
	qos.GetQosProfile().m_durability = brdds::DURABILITY_POLICY_VOLATILE;	
	distance_fl_sub_ = nh_->CreateSubscriber<DistanceMotion>(SUB_TOPIC_MOTION_DISTANCE_FL, qos, std::bind(&VisionOdomFusion::distance_fl_callback, this, std::placeholders::_1));
	distance_pub_ = nh_->CreatePublisher<DistanceMotion>(PUB_TOPIC_MOTION_DISTANCE, qos);
	distance_state_sub_ = nh_->CreateSubscriber<DistanceMotionState>(SUB_TOPIC_MOTION_DISTANCE_STATE, qos, std::bind(&VisionOdomFusion::distance_state_callback, this, std::placeholders::_1));
}

void VisionOdomFusion::publish_vision_request()
{
	static int msg_id = 100;
	
	auto msg = std::make_shared<visionCall>();
	msg->set_msgid(msg_id++);
	msg->set_rtol(0); // 右前相机
	msg->set_word("");
	
	vision_request_pub_->Publish(msg);
}

void VisionOdomFusion::publish_follow_line(double odomX, double odomY, double odomR)
{
	static uint32_t header_seq = 10;
	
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
	BRCLCPP_INFO(nh_->GetLogger(), "CF FUSION ODOM X: %.3f, Y: %.3f, R: %.3f, count: %d ", odomX, odomY, odomR, count_follow_line_published_);
	
	if (count_follow_line_published_ == DELAY_PERIOD_COMMAND)
		publish_real_distance();
	
	count_follow_line_published_++;
}

void VisionOdomFusion::publish_real_distance()
{
	if (distance_accepted_)
	{
		distance_pub_->Publish(distance_accepted_);
		BRCLCPP_INFO(nh_->GetLogger(), "Really send the distance task. count: %d", count_follow_line_published_);
	}
}

void VisionOdomFusion::odom_callback(const std::shared_ptr<bros::nav_msgs::Odometry>& msg)
{
	std::lock_guard<std::mutex> lockGuard(odom_mutex_);
	odom_ = msg;
	
	BRCLCPP_INFO(nh_->GetLogger(), "ODOM X: %.3fm, Y: %.3fm, R: %.3frad ", 
		odom_->pose().pose().position().x(), 
		odom_->pose().pose().position().y(), 
		getYaw(odom_->pose().pose().orientation()));
}

void VisionOdomFusion::vision_callback(const std::shared_ptr<visionAnswer>& msg)
{
	std::lock_guard<std::mutex> lockGuard(vision_mutex_);
	vision_ = msg;
	
	BRCLCPP_INFO(nh_->GetLogger(), "VISION msgId: %d, [offset_x]: %.3fmm, offset_y: %.3f, [angle]: %.3f°, status: %d, word: %s \n", 
		vision_->msgid(), vision_->offset_x(), vision_->offset_y(), vision_->angle(), vision_->status(), vision_->word().c_str());		
}

void VisionOdomFusion::distance_fl_callback(const std::shared_ptr<DistanceMotion>& msg)
{
	BRCLCPP_INFO(nh_->GetLogger(), "Receive a task. id: %d, s: %d, x: %.3f, y: %.3f, r: %.3f \n", 
		msg->id(), msg->s(), msg->x(), msg->y(), msg->r());
	
	// 计算起点终点 start aim
	if (msg->s() == 1) // 0 未定义, 1 开始, 2 取消, 3 暂停, 4 恢复
	{
		std::shared_ptr<bros::nav_msgs::Odometry> odom;
		{
			std::lock_guard<std::mutex> lockGuard(odom_mutex_);
			odom = odom_;
		}
		
		std::lock_guard<std::mutex> lockGuard(start_aim_mutex_);
		
		double deltaX = msg->x() / 1000.0;
		double deltaY = msg->y() / 1000.0;
		double deltaR = msg->r() * M_PI / 180.0;
		BRCLCPP_INFO(nh_->GetLogger(), "distance_fl deltaX: %.3f, deltaY: %.3f, deltaR: %.3f", deltaX, deltaY, deltaR);
		
		// 获取里程计当前值作为起点
		startX_ = odom->pose().pose().position().x();
		startY_ = odom->pose().pose().position().y();
		startR_ = getYaw(odom->pose().pose().orientation());
		BRCLCPP_INFO(nh_->GetLogger(), "distance_fl startX_: %.3f, startY_: %.3f, startR_: %.3f", startX_, startY_, startR_);		
		
		// 计算终点，在odom坐标系下
		aimX_ = startX_ + deltaX * cos(startR_) - deltaY * sin(startR_);
		aimY_ = startY_ + deltaX * sin(startR_) + deltaY * cos(startR_);
		aimR_ = startR_ + deltaR;
		BRCLCPP_INFO(nh_->GetLogger(), "distance_fl aimX_: %.3f, aimY_: %.3f, aimR_: %.3f", aimX_, aimY_, aimR_);
		
		distance_accepted_ = msg;
		fusion_run_ = true;
		count_follow_line_published_ = 0; // FollowLine计算器清零
	}
	else
	{
		distance_pub_->Publish(msg);
		BRCLCPP_INFO(nh_->GetLogger(), "Perfect forward the distance task.");
	}
}

void VisionOdomFusion::distance_state_callback(const std::shared_ptr<DistanceMotionState>& msg)
{
	if(distance_accepted_ == nullptr)
	{
		//BRCLCPP_INFO(nh_->GetLogger(), "distance_accepted_== nullptr");
		return;
	}
	
	BRCLCPP_INFO(nh_->GetLogger(), "DistanceMotionState id: %d, status: %d, remainx: %.3f, remainy: %.3f, remainr: %.3f ", 
		msg->id(), msg->status(), msg->remainx(), msg->remainy(), msg->remainr());
	
	if ((msg->id() == distance_accepted_->id())
	&& (msg->status()==2 || msg->status()==4 || msg->status()==5)) //  0 未定义, 1 已接受, 2 已拒绝, 3 执行中, 4 成功, 5 失败
	{
		fusion_run_ = false; // 定距移动结束了，不用在融合计算了
	}
}

void VisionOdomFusion::visual_correction_callback(const std::shared_ptr<VisualCorrection>& msg)
{
	std::lock_guard<std::mutex> lockGuard(visual_correction_mutex_);
	visual_correction_ = msg;
	
	BRCLCPP_INFO(nh_->GetLogger(), "VisualCorrection msgId: %d, View_Type: %d, offset_left: %.3f, offset_right: %.3f, camera_data: %.3f, first_over_data: %.3f", 
		msg->msgid(), msg->view_type(), msg->offset_left(), msg->offset_right(), msg->camera_data(), msg->first_over_data());
}

void VisionOdomFusion::compute_fusion()
{
	if(!fusion_run_) // 不需要融合的情况
		return;	
	
	BRCLCPP_INFO(nh_->GetLogger(), "compute_fusion");
	
	// 获取里程计数据
	std::shared_ptr<bros::nav_msgs::Odometry> odom;
	{
		std::lock_guard<std::mutex> lockGuard(odom_mutex_);
		odom = odom_;
	}
	
	// 获取视觉偏差数据
	std::shared_ptr<visionAnswer> vision;
	{
		std::lock_guard<std::mutex> lockGuard(vision_mutex_);
		vision = vision_;		
	}
	
	// 获取起点终点数据
	double startX = 0.0, startY = 0.0, startR = 0.0;
	double aimX = 0.0, aimY = 0.0, aimR = 0.0;
	{
		std::lock_guard<std::mutex> lockGuard(start_aim_mutex_);
		
		startX = startX_; startY = startY_; startR = startR_;		
		aimX = aimX_; aimY = aimY_; aimR = aimR_; 
	}
	
	//////////////////////////////////////////////////////////////////////////////
	//////////////////////////////////////////////////////////////////////////////
	
	// 收到视觉偏差值
	double deltaY = (-vision->offset_x() - MARGIN) / 1000.0; // 取反
	double deltaR = vision->angle() * M_PI / 180.0;
	deltaY = deltaY - WW_RF * sin(deltaR); // 将视觉反馈偏差,转换到车体Y轴上
	BRCLCPP_INFO(nh_->GetLogger(), "CF VISION deltaY: %.3fm, deltaR: %.3frad converted to base.Y", deltaY, deltaR);
	BRCLCPP_INFO(nh_->GetLogger(), "CF ODOM X: %.3fm, Y: %.3fm, R: %.3frad ", 
		odom->pose().pose().position().x(), 
		odom->pose().pose().position().y(), 
		getYaw(odom->pose().pose().orientation()));
	BRCLCPP_INFO(nh_->GetLogger(), "CF start(X: %.3fm, Y: %.3fm, R: %.3frad), aim(X: %.3fm, Y: %.3fm, R: %.3frad) ", 
		startX, startY, startR, aimX, aimY, aimR);
	
	// 当前点
	double curX = startX;//odom->pose().pose().position().x();
	double curY = startY;//odom->pose().pose().position().y();	
	double curR = startR;//getYaw(odom->pose().pose().orientation());
	
	double A = curX - startX;
	double B = curY - startY;
	double C = aimX - startX;
	double D = aimY - startY;
	
	double K = (A * C + B * D) / (C * C + D * D);  //这个比例系数K 应也要做一定的限制 区间为[0 1]
	
	double AB = hypot(fabs(C), fabs(D));
	double AC = K * AB;
	BRCLCPP_INFO(nh_->GetLogger(), "CF subpoint AC: %.3fm, K: %.3fm, AB: %.3fm", AC, K, AB);
	
	// 车体当前位置的在AB线上的 投影点C(odomX1,odomY1, curR)
	double odomX1 = startX+ AC * cos(startR);
	double odomY1 = startY+ AC * sin(startR);
	BRCLCPP_INFO(nh_->GetLogger(), "CF subpoint odomX1: %.3fm, odomY1: %.3fm", odomX1, odomY1);
	
	double odomR = normlizeAngle(normlizeAngle(startR) + normlizeAngle(deltaR)); // 这个符号得确认一下
	BRCLCPP_INFO(nh_->GetLogger(), "CF odomR: %.3frad, startR: %.3frad, deltaR: %.3frad)", odomR, startR, deltaR);
	
	deltaY = TwistDeltaToCenter(deltaY, deltaR, LL_RF);
	BRCLCPP_INFO(nh_->GetLogger(), "CF deltaY: %.3fm", deltaY);
	
	double odomX = odomX1 + deltaY * sin(startR);
	double odomY = odomY1 + deltaY * cos(startR);
	
	publish_follow_line(odomX, odomY, odomR);
}


