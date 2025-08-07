#include <functional> // Required for std::bind
#include <memory>     // Required for std::make_shared

// ROS 2: Main C++ library
#include "rclcpp/rclcpp.hpp"

// ROS 2: Message headers are now in 'msg' sub-directory with '.hpp' extension
#include "std_msgs/msg/string.hpp"
#include "marvelmind_nav/msg/hedge_pos.hpp"
#include "marvelmind_nav/msg/hedge_pos_a.hpp"
#include "marvelmind_nav/msg/hedge_pos_ang.hpp"
#include "marvelmind_nav/msg/beacon_pos_a.hpp"
#include "marvelmind_nav/msg/hedge_imu_raw.hpp"
#include "marvelmind_nav/msg/hedge_imu_fusion.hpp"
#include "marvelmind_nav/msg/beacon_distance.hpp"
#include "visualization_msgs/msg/marker.hpp"


// These topic name constants remain the same
#define HEDGE_POSITION_TOPIC_NAME "/hedge_pos"
#define HEDGE_POSITION_ADDRESSED_TOPIC_NAME "/hedge_pos_a"
#define HEDGE_POSITION_WITH_ANGLE_TOPIC_NAME "/hedge_pos_ang"
#define BEACONS_POSITION_ADDRESSED_TOPIC_NAME "/beacons_pos_a"
#define HEDGE_IMU_RAW_TOPIC_NAME "/hedge_imu_raw"
#define HEDGE_IMU_FUSION_TOPIC_NAME "/hedge_imu_fusion"
#define BEACON_RAW_DISTANCE_TOPIC_NAME "/beacon_raw_distance"

#define SCALE_HEDGE 3.0

// An enum to differentiate between object types for visualization
typedef enum {objHedge, objBeacon} DrawObjectType;

// ROS 2: The node logic is encapsulated in a class that inherits from rclcpp::Node
class SubscriberTestNode : public rclcpp::Node
{
public:
    SubscriberTestNode() : Node("subscriber_test")
    {
        // Define Quality of Service settings for subscriptions
        auto qos = rclcpp::QoS(rclcpp::KeepLast(1000));

        // ROS 2: Create subscribers using the node's create_subscription method.
        // The callback function is bound to the class instance using std::bind.
        subHedgeWithAngle_ = this->create_subscription<marvelmind_nav::msg::HedgePosAng>(
            HEDGE_POSITION_WITH_ANGLE_TOPIC_NAME, qos, 
            std::bind(&SubscriberTestNode::hedgePosAngCallback, this, std::placeholders::_1));

        subBeacons_ = this->create_subscription<marvelmind_nav::msg::BeaconPosA>(
            BEACONS_POSITION_ADDRESSED_TOPIC_NAME, qos, 
            std::bind(&SubscriberTestNode::beaconsPosCallback, this, std::placeholders::_1));

        subIMURaw_ = this->create_subscription<marvelmind_nav::msg::HedgeImuRaw>(
            HEDGE_IMU_RAW_TOPIC_NAME, qos, 
            std::bind(&SubscriberTestNode::IMURawCallback, this, std::placeholders::_1));

        subIMUFusion_ = this->create_subscription<marvelmind_nav::msg::HedgeImuFusion>(
            HEDGE_IMU_FUSION_TOPIC_NAME, qos, 
            std::bind(&SubscriberTestNode::IMUFusionCallback, this, std::placeholders::_1));

        subRawDistance_ = this->create_subscription<marvelmind_nav::msg::BeaconDistance>(
            BEACON_RAW_DISTANCE_TOPIC_NAME, qos, 
            std::bind(&SubscriberTestNode::RawDistanceCallback, this, std::placeholders::_1));
        
        // ROS 2: Create the publisher for RViz markers
        rviz_marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("visualization_marker", 10);
        
        // Set the initial shape type
        rviz_shape_ = visualization_msgs::msg::Marker::CUBE;
    }

private:
    // ROS 2: All callback functions are now member functions of the class.
    // They take a smart pointer to the message as an argument.
    void hedgePosAngCallback(const marvelmind_nav::msg::HedgePosAng::SharedPtr msg)
    {
        RCLCPP_INFO(this->get_logger(), "Hedgehog data: Address= %d, timestamp= %d, X=%.3f  Y= %.3f  Z=%.3f  Angle: %.1f  flags=%d",   
            (int) msg->address, 
            (int) msg->timestamp_ms, 
            (float) msg->x_m, (float) msg->y_m, (float) msg->z_m,
            (float) msg->angle,  
            (int) msg->flags);
            
        if ((msg->flags & (1 << 0)) == 0)
        {       
            showRvizObject(msg->address, msg->x_m, msg->y_m, msg->z_m, objHedge);
        }  
    }

    void beaconsPosCallback(const marvelmind_nav::msg::BeaconPosA::SharedPtr msg)
    {
        RCLCPP_INFO(this->get_logger(), "Stationary beacon data: Address= %d, X=%.3f  Y= %.3f  Z=%.3f",  
            (int) msg->address, 
            (float) msg->x_m, (float) msg->y_m, (float) msg->z_m);
            
        showRvizObject(msg->address, msg->x_m, msg->y_m, msg->z_m, objBeacon);
    }

    void IMURawCallback(const marvelmind_nav::msg::HedgeImuRaw::SharedPtr msg)
    {
        RCLCPP_INFO(this->get_logger(), "Raw IMU: Timestamp: %d, aX=%d, aY=%d, ...",   
            (int) msg->timestamp_ms,
            (int) msg->acc_x, (int) msg->acc_y);
    }

    void IMUFusionCallback(const marvelmind_nav::msg::HedgeImuFusion::SharedPtr msg)
    {
        RCLCPP_INFO(this->get_logger(), "IMU fusion: Timestamp: %d, X=%.3f, Y=%.3f, Z=%.3f, ...",  
            (int) msg->timestamp_ms,
            (float) msg->x_m, (float) msg->y_m, (float) msg->z_m);
            
        orientation_qx_ = msg->qx;
        orientation_qy_ = msg->qy;
        orientation_qz_ = msg->qz;
        orientation_qw_ = msg->qw;
    }

    void RawDistanceCallback(const marvelmind_nav::msg::BeaconDistance::SharedPtr msg)
    {
        RCLCPP_INFO(this->get_logger(), "Raw distance: %d ==> %d,  Distance= %.3f ",   
            (int) msg->address_hedge,
            (int) msg->address_beacon,
            (float) msg->distance_m);
    }

    void showRvizObject(uint8_t address, float x, float y, float z, DrawObjectType obj) 
    {
        if (rviz_marker_pub_->get_subscription_count() < 1) return;
        
        visualization_msgs::msg::Marker marker;
        // ROS 2: Set frame ID and timestamp from the node's clock
        marker.header.frame_id = "/my_frame";
        marker.header.stamp = this->get_clock()->now();

        marker.ns = "basic_shapes";
        marker.id = address;
        marker.type = rviz_shape_;
        marker.action = visualization_msgs::msg::Marker::ADD;

        marker.pose.position.x = x;
        marker.pose.position.y = y;
        marker.pose.position.z = z;
        if (obj == objHedge)
        {
            marker.pose.orientation.x = orientation_qx_;
            marker.pose.orientation.y = orientation_qy_;
            marker.pose.orientation.z = orientation_qz_;
            marker.pose.orientation.w = orientation_qw_;
        }
        else
        {
            marker.pose.orientation.x = 0.0;
            marker.pose.orientation.y = 0.0;
            marker.pose.orientation.z = 0.0;
            marker.pose.orientation.w = 1.0;
        }   

        marker.scale.x = 0.05 * SCALE_HEDGE;
        marker.scale.y = 0.05 * SCALE_HEDGE;
        marker.scale.z = 0.02 * SCALE_HEDGE;
        
        if (obj == objHedge)
        {
            marker.color.r = 0.0f;
            marker.color.g = 0.0f;
            marker.color.b = 1.0f;
        }
        else
        {
            marker.color.r = 0.0f;
            marker.color.g = 1.0f;
            marker.color.b = 0.0f;
        }   
        marker.color.a = 1.0;

        uint8_t lifeTime = (obj == objHedge) ? 5 : 25;
        // ROS 2: Use rclcpp::Duration for lifetime
        marker.lifetime = rclcpp::Duration::from_seconds(lifeTime);
        
        rviz_marker_pub_->publish(marker);
    }

    // Member variables for publishers, subscribers, and node state
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr rviz_marker_pub_;
    rclcpp::Subscription<marvelmind_nav::msg::HedgePosAng>::SharedPtr subHedgeWithAngle_;
    rclcpp::Subscription<marvelmind_nav::msg::BeaconPosA>::SharedPtr subBeacons_;
    rclcpp::Subscription<marvelmind_nav::msg::HedgeImuRaw>::SharedPtr subIMURaw_;
    rclcpp::Subscription<marvelmind_nav::msg::HedgeImuFusion>::SharedPtr subIMUFusion_;
    rclcpp::Subscription<marvelmind_nav::msg::BeaconDistance>::SharedPtr subRawDistance_;
    
    uint32_t rviz_shape_;
    float orientation_qx_ = 0.0;
    float orientation_qy_ = 0.0;
    float orientation_qz_ = 0.0;
    float orientation_qw_ = 1.0;
};

/**
 * Main function to create and run the ROS 2 node
 */
int main(int argc, char **argv)
{
    // Initialize ROS 2
    rclcpp::init(argc, argv);
    
    // Create the node and spin it to process callbacks
    rclcpp::spin(std::make_shared<SubscriberTestNode>());
    
    // Shut down ROS 2
    rclcpp::shutdown();
    
    return 0;
}
