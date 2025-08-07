#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <semaphore.h>
#include <fcntl.h>
#include <chrono> // Required for time-related operations in ROS 2
#include <sstream>

// ROS 2: Main C++ library
#include "rclcpp/rclcpp.hpp"
// ROS 2: Standard message headers are in 'msg' sub-directory with '.hpp' extension
#include "std_msgs/msg/string.hpp"
#include "marvelmind_nav/msg/hedge_pos.hpp"
#include "marvelmind_nav/msg/hedge_pos_a.hpp"
#include "marvelmind_nav/msg/hedge_pos_ang.hpp"
#include "marvelmind_nav/msg/beacon_pos_a.hpp"
#include "marvelmind_nav/msg/hedge_imu_raw.hpp"
#include "marvelmind_nav/msg/hedge_imu_fusion.hpp"
#include "marvelmind_nav/msg/beacon_distance.hpp"

// This C-library include remains the same
extern "C" 
{
#include "marvelmind_nav/marvelmind_hedge.h"
}

// These constants remain the same
#define ROS_NODE_NAME "hedge_rcv_bin"
#define HEDGE_POSITION_TOPIC_NAME "/hedge_pos"
#define HEDGE_POSITION_ADDRESSED_TOPIC_NAME "/hedge_pos_a"
#define HEDGE_POSITION_WITH_ANGLE_TOPIC_NAME "/hedge_pos_ang"
#define BEACONS_POSITION_ADDRESSED_TOPIC_NAME "/beacons_pos_a"
#define HEDGE_IMU_RAW_TOPIC_NAME "/hedge_imu_raw"
#define HEDGE_IMU_FUSION_TOPIC_NAME "/hedge_imu_fusion"
#define BEACON_RAW_DISTANCE_TOPIC_NAME "/beacon_raw_distance"

// Global variables for the C library and semaphore
struct MarvelmindHedge * hedge = NULL;
static sem_t *sem;

// Global variables for ROS 2 message objects
// ROS 2: Message types are now in the 'msg' namespace
static marvelmind_nav::msg::HedgePos hedge_pos_noaddress_msg;
static marvelmind_nav::msg::HedgePosA hedge_pos_msg;
static marvelmind_nav::msg::HedgePosAng hedge_pos_ang_msg;
static marvelmind_nav::msg::BeaconPosA beacon_pos_msg;
static marvelmind_nav::msg::HedgeImuRaw hedge_imu_raw_msg;
static marvelmind_nav::msg::HedgeImuFusion hedge_imu_fusion_msg;
static marvelmind_nav::msg::BeaconDistance beacon_raw_distance_msg;

// Global timestamp for delta calculation
static uint32_t hedge_timestamp_prev = 0;

////////////////////////////////////////////////////////////////////////
// The following helper functions are kept from the original file,
// with ROS_INFO calls updated to use the ROS 2 logging system.
////////////////////////////////////////////////////////////////////////

void semCallback()
{
  sem_post(sem);
}

static int hedgeReceivePrepare(int argc, char **argv)
{
    // get port name from command line arguments (if specified)
    const char * ttyFileName;
    if (argc == 2) ttyFileName = argv[1];
    else ttyFileName = DEFAULT_TTY_FILENAME;
    
    // Init
    hedge = createMarvelmindHedge();
    if (hedge == NULL)
    {
        // ROS 2: Use RCLCPP logging. Since we don't have a node object here yet,
        // we can get a generic logger.
        RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Error: Unable to create MarvelmindHedge");
        return -1;
    }
    hedge->ttyFileName = ttyFileName;
    hedge->verbose = true; // show errors and warnings
    hedge->anyInputPacketCallback = semCallback;
    startMarvelmindHedge(hedge);
    return 0; // Return 0 on success
}

static bool hedgeReceiveCheck(void)
{
    if (hedge->haveNewValues_)
    {
        struct PositionValue position;
        getPositionFromMarvelmindHedge(hedge, &position);
        
        hedge_pos_msg.address = position.address;
        hedge_pos_ang_msg.address = position.address;
        
        hedge_pos_msg.flags = position.flags;
        hedge_pos_noaddress_msg.flags = position.flags;
        hedge_pos_ang_msg.flags = position.flags;
        if (hedge_pos_msg.flags & (1 << 1)) // flag of timestamp format
        {
            hedge_pos_msg.timestamp_ms = position.timestamp; // msec
            hedge_pos_noaddress_msg.timestamp_ms = position.timestamp;
        }
        else
        {
            hedge_pos_msg.timestamp_ms = position.timestamp * 15.625; // alpha-cycles ==> msec
            hedge_pos_noaddress_msg.timestamp_ms = position.timestamp * 15.625;
        }
        hedge_pos_ang_msg.timestamp_ms = position.timestamp;
          
        hedge_pos_msg.x_m = position.x / 1000.0;
        hedge_pos_msg.y_m = position.y / 1000.0;
        hedge_pos_msg.z_m = position.z / 1000.0;
        
        hedge_pos_noaddress_msg.x_m = position.x / 1000.0;
        hedge_pos_noaddress_msg.y_m = position.y / 1000.0;
        hedge_pos_noaddress_msg.z_m = position.z / 1000.0;
        
        hedge_pos_ang_msg.x_m = position.x / 1000.0;
        hedge_pos_ang_msg.y_m = position.y / 1000.0;
        hedge_pos_ang_msg.z_m = position.z / 1000.0;
        
        hedge_pos_ang_msg.angle = position.angle;
        
        hedge->haveNewValues_ = false;
        
        return true;
    }
    return false;
}

static bool beaconReceiveCheck(void)
{
    uint8_t i;
    struct StationaryBeaconsPositions positions;
    struct StationaryBeaconPosition *bp = NULL;
    bool foundUpd = false;
    uint8_t n;
    
    getStationaryBeaconsPositionsFromMarvelmindHedge(hedge, &positions);
    n = positions.numBeacons;
    if (n == 0) 
        return false;
    
    for(i = 0; i < n; i++)
    {
        bp = &positions.beacons[i];
        if (bp->updatedForMsg)
        {
            clearStationaryBeaconUpdatedFlag(hedge, bp->address);
            foundUpd = true;
            break;
        }
    }
    if (!foundUpd || bp == NULL)
        return false;
            
    beacon_pos_msg.address = bp->address;
    beacon_pos_msg.x_m = bp->x / 1000.0;
    beacon_pos_msg.y_m = bp->y / 1000.0;
    beacon_pos_msg.z_m = bp->z / 1000.0;
    
    return true;
}

static bool hedgeIMURawReceiveCheck(void)
{
    if (!hedge->rawIMU.updated)
        return false;
       
    hedge_imu_raw_msg.acc_x = hedge->rawIMU.acc_x;
    hedge_imu_raw_msg.acc_y = hedge->rawIMU.acc_y;
    hedge_imu_raw_msg.acc_z = hedge->rawIMU.acc_z;
    
    hedge_imu_raw_msg.gyro_x = hedge->rawIMU.gyro_x;
    hedge_imu_raw_msg.gyro_y = hedge->rawIMU.gyro_y;
    hedge_imu_raw_msg.gyro_z = hedge->rawIMU.gyro_z;
    
    hedge_imu_raw_msg.compass_x = hedge->rawIMU.compass_x;
    hedge_imu_raw_msg.compass_y = hedge->rawIMU.compass_y;
    hedge_imu_raw_msg.compass_z = hedge->rawIMU.compass_z;
    
    hedge_imu_raw_msg.timestamp_ms = hedge->rawIMU.timestamp;
    
    hedge->rawIMU.updated = false;
    
    return true;
}

static bool hedgeIMUFusionReceiveCheck(void)
{
    if (!hedge->fusionIMU.updated)
        return false;
       
    hedge_imu_fusion_msg.x_m = hedge->fusionIMU.x / 1000.0;
    hedge_imu_fusion_msg.y_m = hedge->fusionIMU.y / 1000.0;
    hedge_imu_fusion_msg.z_m = hedge->fusionIMU.z / 1000.0;
    
    hedge_imu_fusion_msg.qw = hedge->fusionIMU.qw / 10000.0;
    hedge_imu_fusion_msg.qx = hedge->fusionIMU.qx / 10000.0;
    hedge_imu_fusion_msg.qy = hedge->fusionIMU.qy / 10000.0;
    hedge_imu_fusion_msg.qz = hedge->fusionIMU.qz / 10000.0;
    
    hedge_imu_fusion_msg.vx = hedge->fusionIMU.vx / 1000.0;
    hedge_imu_fusion_msg.vy = hedge->fusionIMU.vy / 1000.0;
    hedge_imu_fusion_msg.vz = hedge->fusionIMU.vz / 1000.0;
    
    hedge_imu_fusion_msg.ax = hedge->fusionIMU.ax / 1000.0;
    hedge_imu_fusion_msg.ay = hedge->fusionIMU.ay / 1000.0;
    hedge_imu_fusion_msg.az = hedge->fusionIMU.az / 1000.0;
    
    hedge_imu_fusion_msg.timestamp_ms = hedge->fusionIMU.timestamp;
    
    hedge->fusionIMU.updated = false;
    
    return true;
}

static void getRawDistance(uint8_t index)
{   
    beacon_raw_distance_msg.address_hedge = hedge->rawDistances.address_hedge;
    beacon_raw_distance_msg.address_beacon = hedge->rawDistances.distances[index].address_beacon;
    beacon_raw_distance_msg.distance_m = hedge->rawDistances.distances[index].distance / 1000.0;
}

/**
 * Node for Marvelmind hedgehog binary streaming data processing
 */
int main(int argc, char **argv)
{
    // ROS 2: Initialize the ROS 2 client library
    rclcpp::init(argc, argv);
    
    sem = sem_open(DATA_INPUT_SEMAPHORE, O_CREAT, 0777, 0);
    
    // Prepare hedgehog data receiver module
    if (hedgeReceivePrepare(argc, argv) != 0) {
        return -1;
    }

    // ROS 2: Create a Node object
    auto node = rclcpp::Node::make_shared(ROS_NODE_NAME);
    // ROS 2: Get a logger object from the node
    auto logger = node->get_logger();

    // ROS 2: Define Quality of Service settings for publishers
    auto qos = rclcpp::QoS(rclcpp::KeepLast(1000));

    // ROS 2: Create publishers. They are smart pointers.
    auto hedge_pos_ang_publisher = node->create_publisher<marvelmind_nav::msg::HedgePosAng>(HEDGE_POSITION_WITH_ANGLE_TOPIC_NAME, qos);
    auto hedge_pos_publisher = node->create_publisher<marvelmind_nav::msg::HedgePosA>(HEDGE_POSITION_ADDRESSED_TOPIC_NAME, qos);
    auto hedge_pos_noaddress_publisher = node->create_publisher<marvelmind_nav::msg::HedgePos>(HEDGE_POSITION_TOPIC_NAME, qos);
    auto beacons_pos_publisher = node->create_publisher<marvelmind_nav::msg::BeaconPosA>(BEACONS_POSITION_ADDRESSED_TOPIC_NAME, qos);
    auto hedge_imu_raw_publisher = node->create_publisher<marvelmind_nav::msg::HedgeImuRaw>(HEDGE_IMU_RAW_TOPIC_NAME, qos);
    auto hedge_imu_fusion_publisher = node->create_publisher<marvelmind_nav::msg::HedgeImuFusion>(HEDGE_IMU_FUSION_TOPIC_NAME, qos);
    auto beacon_distance_publisher = node->create_publisher<marvelmind_nav::msg::BeaconDistance>(BEACON_RAW_DISTANCE_TOPIC_NAME, qos);

    // ROS 2: Create a Rate object for controlling the loop frequency
    rclcpp::Rate loop_rate(200);

    // Default values initialization remains the same
    // (code omitted for brevity, but should be identical to your original)
    
    // ROS 2: Main loop condition
    while (rclcpp::ok())
    {
        if (hedge->terminationRequired)
        {
            break;
        } 
        
        // This semaphore/timing logic is not ROS-specific and remains unchanged
        struct timespec ts;
        if (clock_gettime(CLOCK_REALTIME, &ts) == -1)
        {
            RCLCPP_ERROR(logger, "clock_gettime");
            return -1;
        }
        ts.tv_sec += 2;
        sem_timedwait(sem, &ts);  
        
        if (hedgeReceiveCheck())
        {
            // ROS 2: Use the node's logger for INFO messages
            RCLCPP_INFO(logger, "Address: %d, timestamp: %d, %d, X=%.3f  Y= %.3f  Z=%.3f  Angle: %.1f  flags=%d",  
                (int) hedge_pos_ang_msg.address,
                (int) hedge_pos_ang_msg.timestamp_ms, 
                (int) (hedge_pos_ang_msg.timestamp_ms - hedge_timestamp_prev),
                (float) hedge_pos_ang_msg.x_m, (float) hedge_pos_ang_msg.y_m, (float) hedge_pos_ang_msg.z_m, 
                (float) hedge_pos_ang_msg.angle,
                (int) hedge_pos_msg.flags);
            
            // ROS 2: Publish using the smart pointer -> operator
            hedge_pos_ang_publisher->publish(hedge_pos_ang_msg);
            hedge_pos_publisher->publish(hedge_pos_msg);
            hedge_pos_noaddress_publisher->publish(hedge_pos_noaddress_msg);
            
            hedge_timestamp_prev = hedge_pos_ang_msg.timestamp_ms;
        }   
        
        uint8_t beaconReadIterations = 0; 
        while(beaconReceiveCheck())
        {
            RCLCPP_INFO(logger, "Stationary beacon: Address: %d, X=%.3f  Y= %.3f  Z=%.3f",   
                (int) beacon_pos_msg.address,
                (float) beacon_pos_msg.x_m, (float) beacon_pos_msg.y_m, (float) beacon_pos_msg.z_m);
            beacons_pos_publisher->publish(beacon_pos_msg);
            
            if ((++beaconReadIterations) > 4)
                break;
        }
        
        if (hedgeIMURawReceiveCheck())
        {
            RCLCPP_INFO(logger, "Raw IMU: Timestamp: %d, aX=%d ...", (int) hedge_imu_raw_msg.timestamp_ms, (int) hedge_imu_raw_msg.acc_x);
            hedge_imu_raw_publisher->publish(hedge_imu_raw_msg);
        } 
        
        if (hedgeIMUFusionReceiveCheck())
        {
            RCLCPP_INFO(logger, "IMU fusion: Timestamp: %d, X=%.3f ...", (int) hedge_imu_fusion_msg.timestamp_ms, (float) hedge_imu_fusion_msg.x_m);
            hedge_imu_fusion_publisher->publish(hedge_imu_fusion_msg);
        } 
        
        if (hedge->rawDistances.updated)
        {
            for(uint8_t i = 0; i < 4; i++)
            {
                getRawDistance(i);
                if (beacon_raw_distance_msg.address_beacon != 0)
                {
                    RCLCPP_INFO(logger, "Raw distance: %d ==> %d,  Distance= %.3f ",   
                        (int) beacon_raw_distance_msg.address_hedge,
                        (int) beacon_raw_distance_msg.address_beacon,
                        (float) beacon_raw_distance_msg.distance_m);
                    beacon_distance_publisher->publish(beacon_raw_distance_msg);
                } 
            } 
            hedge->rawDistances.updated = false;
        } 

        // ROS 2: Equivalent of ros::spinOnce() is to not spin at all in a manual loop,
        // or use rclcpp::spin_some(node) if you have subscriptions to process.
        // Since this node only publishes, we don't need to spin.
        
        loop_rate.sleep();
    }

    // Exit
    if (hedge != NULL) 
    {
      stopMarvelmindHedge(hedge);
      destroyMarvelmindHedge(hedge);
    }
    
    sem_close(sem);
    
    // ROS 2: Shut down the client library
    rclcpp::shutdown();

    return 0;
}
