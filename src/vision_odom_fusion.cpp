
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
	
	fusion_run_= false;

#if 1	
	// 默认值为 View_Type:3左前, 左边保持的偏移量offset_left:15mm
	visual_correction_ = std::make_shared<VisualCorrection>();
	visual_correction_->set_msgid(100);
	visual_correction_->set_view_type(3); // 视觉引导方式 1，左后，2右后，3左前，4右前
	visual_correction_->set_offset_left(45); // 左边保持的偏移量 单位mm
#else
	visual_correction_ = std::make_shared<VisualCorrection>();
	visual_correction_->set_msgid(100);
	visual_correction_->set_view_type(4); // 视觉引导方式 1，左后，2右后，3左前，4右前
	visual_correction_->set_offset_right(45); // 左边保持的偏移量 单位mm
#endif	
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
	
	vision_request_pub_ = nh_->CreatePublisher<CameraChassisRequst>(PUB_TOPIC_VISION_REQUEST, 10);
	
	brclcpp::QoS qos1(1);
	qos1.GetQosProfile().m_durability = brdds::DURABILITY_POLICY_VOLATILE;
	vision_response_sub_ = nh_->CreateSubscriber<CameraChassisResponse>(SUB_TOPIC_VISION_RESPONSE, qos1, std::bind(&VisionOdomFusion::vision_callback, this, std::placeholders::_1));
	
	brclcpp::QoS qos(10);
	qos.GetQosProfile().m_durability = brdds::DURABILITY_POLICY_VOLATILE;	
	distance_fl_sub_ = nh_->CreateSubscriber<DistanceMotion>(SUB_TOPIC_MOTION_DISTANCE_FL, qos, std::bind(&VisionOdomFusion::distance_fl_callback, this, std::placeholders::_1));
	distance_pub_ = nh_->CreatePublisher<DistanceMotion>(PUB_TOPIC_MOTION_DISTANCE, qos);
	distance_state_sub_ = nh_->CreateSubscriber<DistanceMotionState>(SUB_TOPIC_MOTION_DISTANCE_STATE, qos, std::bind(&VisionOdomFusion::distance_state_callback, this, std::placeholders::_1));
}

void VisionOdomFusion::publish_vision_request()
{
	auto requst = std::make_shared<CameraChassisRequst>();
	static int i = 100;
	requst->set_control_word(0);
	requst->set_direction_word(0);
	requst->set_id_word(i++);	
	
	std::shared_ptr<VisualCorrection> visual_correction;
	{// 获取上装选择的相机，上装可动态配置
		std::lock_guard<std::mutex> lockGuard(visual_correction_mutex_);
		visual_correction = visual_correction_;
	}
	
	if (3 == visual_correction->view_type()) // 视觉引导方式 1，左后，2右后，3左前，4右前
	{
		requst->set_direction_word(0); // 0.左相机   
	}
	else if(4 == visual_correction->view_type()) // 视觉引导方式 1，左后，2右后，3左前，4右前
	{
		requst->set_direction_word(1); // 1.右相机
	}
	
	if ((i % 4) == 0) // 33/4 = 8hz
	{
		vision_request_pub_->Publish(requst);
	}
}

void VisionOdomFusion::publish_follow_line(const Pose &updated_odom)
{
	static uint32_t header_seq = 10;
	
	auto msg = std::make_shared<Msg_FollowLine>();
	
	auto header = msg->mutable_header();
	header->set_seq(header_seq++);
	header->set_stamp(brclcpp::Time::Now().ToNanosecond());		
	header->set_frame_id("odom");
	
	msg->set_is_use_ext_pose(true);
	msg->set_deltax(updated_odom.X);
	msg->set_deltay(updated_odom.Y);
	msg->set_deltar(updated_odom.R);
	follow_line_pub_->Publish(msg);
	BRCLCPP_INFO(nh_->GetLogger(), "CF FUSION ODOM X: %.3f, Y: %.3f, R: %.3f, count: %d ", updated_odom.X, updated_odom.Y, updated_odom.R, count_follow_line_published_);
	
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

void VisionOdomFusion::vision_callback(const std::shared_ptr<CameraChassisResponse>& msg)
{
	std::lock_guard<std::mutex> lockGuard(vision_mutex_);
	vision_ = msg;
	
	BRCLCPP_INFO(nh_->GetLogger(), "VISION msgId: %d, control_status: %d, [delta_x]: %.3fmm, [delta_w]: %.3f°\n", 
		vision_->id(), vision_->control_status(), vision_->delta_x(), vision_->delta_w());	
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
		
		Pose delta;
		delta.X = msg->x() / 1000.0;
		delta.Y = msg->y() / 1000.0;
		delta.R = msg->r() * M_PI / 180.0;
		BRCLCPP_INFO(nh_->GetLogger(), "distance_fl delta(X:%.3f, Y:%.3f, R:%.3f)", delta.X, delta.Y, delta.R);
		
		// 获取里程计当前值作为起点
		start_.X = odom->pose().pose().position().x();
		start_.Y = odom->pose().pose().position().y();
		start_.R = getYaw(odom->pose().pose().orientation());
		BRCLCPP_INFO(nh_->GetLogger(), "distance_fl start(X:%.3f, Y:%.3f, R:%.3f)", start_.X, start_.Y, start_.R);
		
		// 计算终点，在odom坐标系下
		aim_.X = start_.X + delta.X * cos(start_.R) - delta.Y * sin(start_.R);
		aim_.Y = start_.Y + delta.X * sin(start_.R) + delta.Y * cos(start_.R);
		aim_.R = start_.R + delta.R;
		BRCLCPP_INFO(nh_->GetLogger(), "distance_fl aim(X:%.3f, Y:%.3f, R:%.3f)", aim_.X, aim_.Y, aim_.R);
		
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
	
	std::shared_ptr<VisualCorrection> visual_correction;
	{// 获取上装选择的相机，上装可动态配置
		std::lock_guard<std::mutex> lockGuard(visual_correction_mutex_);
		visual_correction = visual_correction_;
	}
	
	FusionInput fusion_input; // 设置参数
	{// 获取起点终点数据
		std::lock_guard<std::mutex> lockGuard(start_aim_mutex_);
		fusion_input.start = start_;
		fusion_input.aim = aim_;
	}
	{// 获取里程计数据
		std::lock_guard<std::mutex> lockGuard(odom_mutex_);
		fusion_input.odom = odom_;
	}
	{// 获取视觉偏差数据
		std::lock_guard<std::mutex> lockGuard(vision_mutex_);
		fusion_input.vision = vision_;
	}
	
	Pose updated_odom; // 输出更新后的里程计坐标
	
	compute_fusion(visual_correction, fusion_input, updated_odom);
	
	publish_follow_line(updated_odom);
}

int VisionOdomFusion::compute_fusion(const std::shared_ptr<VisualCorrection> &visual_correction, const FusionInput &fusion_input, Pose &updated_odom)
{
	BRCLCPP_INFO(nh_->GetLogger(), "compute_fusion(a,b,c)");
	
	double deltaY = 0.0;
	double deltaR = 0.0;
	
	if (3 == visual_correction->view_type()) // 视觉引导方式 1，左后，2右后，3左前，4右前
	{
		double MARGIN = visual_correction->offset_left();
		double vision_delta_x = fusion_input.vision->delta_x();
		double vision_delta_w = fusion_input.vision->delta_w();
		BRCLCPP_INFO(nh_->GetLogger(), "CF3 MARGIN: %.3f, vision_delta_x: %.3f, vision_delta_w: %.3f", MARGIN, vision_delta_x, vision_delta_w);
		
		vision_delta_x = -vision_delta_x;
		
		deltaY = -(vision_delta_x - MARGIN) / 1000.0; // 取反
		deltaR = vision_delta_w * M_PI / 180.0;
		deltaY = deltaY + WW_LF * sin(deltaR); // 将视觉反馈偏差,转换到车体Y轴上
		
		BRCLCPP_INFO(nh_->GetLogger(), "CF3 VISION deltaY: %.3fm, deltaR: %.3frad converted to base.Y", deltaY, deltaR);
		
		deltaY = TwistDeltaToCenter(deltaY, deltaR, LL_LF);
		BRCLCPP_INFO(nh_->GetLogger(), "CF3 updated deltaY: %.3fm", deltaY);
	}
	else if(4 == visual_correction->view_type())
	{
		double MARGIN = visual_correction->offset_right();
		double vision_delta_x = fusion_input.vision->delta_x();
		double vision_delta_w = fusion_input.vision->delta_w();
		BRCLCPP_INFO(nh_->GetLogger(), "CF4 MARGIN: %.3f, vision_delta_x: %.3f, vision_delta_w: %.3f", MARGIN, vision_delta_x, vision_delta_w);
		
		// 收到视觉偏差值
		deltaY = (fusion_input.vision->delta_x() - visual_correction->offset_right()) / 1000.0; // 取反
		deltaR = fusion_input.vision->delta_w() * M_PI / 180.0;
		deltaY = deltaY - WW_RF * sin(deltaR); // 将视觉反馈偏差,转换到车体Y轴上
		
		BRCLCPP_INFO(nh_->GetLogger(), "CF4 VISION deltaY: %.3fm, deltaR: %.3frad converted to base.Y", deltaY, deltaR);
		
		deltaY = TwistDeltaToCenter(deltaY, deltaR, LL_RF);
		BRCLCPP_INFO(nh_->GetLogger(), "CF4 updated deltaY: %.3fm", deltaY);
	}
	else
	{
		BRCLCPP_INFO(nh_->GetLogger(), "compute_fusion(a,b,c) ERROR.");
		return -1;
	}
	
	if (fusion_input.vision->control_status() != 0)
	{
		BRCLCPP_INFO(nh_->GetLogger(), "control_status: %d ERROR. Set deltaY/deltaR as 0.0", fusion_input.vision->control_status());
		deltaY = 0.0;
		deltaR = 0.0;
	}
	
	BRCLCPP_INFO(nh_->GetLogger(), "CF ODOM X: %.3fm, Y: %.3fm, R: %.3frad ", 
		fusion_input.odom->pose().pose().position().x(), 
		fusion_input.odom->pose().pose().position().y(), 
		getYaw(fusion_input.odom->pose().pose().orientation()));
	BRCLCPP_INFO(nh_->GetLogger(), "CF start(X: %.3fm, Y: %.3fm, R: %.3frad), aim(X: %.3fm, Y: %.3fm, R: %.3frad) ", 
		fusion_input.start.X, fusion_input.start.Y, fusion_input.start.R, 
		fusion_input.aim.X, fusion_input.aim.Y, fusion_input.aim.R);
	
	// 当前点
	double curX = fusion_input.odom->pose().pose().position().x();
	double curY = fusion_input.odom->pose().pose().position().y();	
	double curR = getYaw(fusion_input.odom->pose().pose().orientation());
	
	double A = curX - fusion_input.start.X;
	double B = curY - fusion_input.start.Y;
	double C = fusion_input.aim.X - fusion_input.start.X;
	double D = fusion_input.aim.Y - fusion_input.start.Y;
	
	double K = (A * C + B * D) / (C * C + D * D);  //这个比例系数K 应也要做一定的限制 区间为[0 1]
	
	double AB = hypot(fabs(C), fabs(D));
	double AC = K * AB;
	BRCLCPP_INFO(nh_->GetLogger(), "CF subpoint AC: %.3fm, K: %.3fm, AB: %.3fm", AC, K, AB);
	
	// 车体当前位置的在AB线上的 投影点C(odomX1,odomY1, curR)
	double odomX1 = fusion_input.start.X + AC * (C / AB);
	double odomY1 = fusion_input.start.Y + AC * (D / AB);
	BRCLCPP_INFO(nh_->GetLogger(), "CF subpoint odomX1: %.3fm, odomY1: %.3fm", odomX1, odomY1);
	
	double odomR = normlizeAngle(fusion_input.start.R + deltaR);
	BRCLCPP_INFO(nh_->GetLogger(), "CF odomR: %.3frad, startR: %.3frad, deltaR: %.3frad)", odomR, fusion_input.start.R, deltaR);
	
	double odomX = odomX1 + deltaY * sin(fusion_input.start.R);
	double odomY = odomY1 + deltaY * cos(fusion_input.start.R);
	
	updated_odom.X = odomX;
	updated_odom.Y = odomY;
	updated_odom.R = odomR; 	
	
	return 0;
}

