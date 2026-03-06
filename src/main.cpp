#include <Arduino.h>
#include <M5Unified.h>
#include <Wire.h>
#include <SparkFun_Qwiic_OTOS_Arduino_Library.h>

#include <micro_ros_platformio.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <nav_msgs/msg/odometry.h>

QwiicOTOS otos;

// micro-ROS objects
rcl_publisher_t publisher;
nav_msgs__msg__Odometry msg;
rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rcl_timer_t timer;

// Error checking macros
#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){error_loop();}}
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){}}

void error_loop(){
    while(1){
        M5.Display.fillScreen(TFT_RED);
        delay(100);
    }
}

// This callback fires every time the timer ticks (e.g., 50Hz)
void timer_callback(rcl_timer_t * timer, int64_t last_call_time)
{
    RCLC_UNUSED(last_call_time);
    if (timer != NULL) {
        // 1. Read the OTOS
        sfe_otos_pose2d_t pose;
        otos.getPosition(pose);

        // 2. Populate the ROS 2 Odometry message
        // Note: For a real robot, you would also populate the timestamp and covariance matrices
        msg.header.frame_id.data = (char*)"odom";
        msg.header.frame_id.size = strlen(msg.header.frame_id.data);
        msg.child_frame_id.data = (char*)"base_link";
        msg.child_frame_id.size = strlen(msg.child_frame_id.data);

        // Linear Position
        msg.pose.pose.position.x = pose.x;
        msg.pose.pose.position.y = pose.y;
        msg.pose.pose.position.z = 0.0;

        // Convert 2D heading to ROS Quaternion directly on the ESP32
        msg.pose.pose.orientation.x = 0.0;
        msg.pose.pose.orientation.y = 0.0;
        msg.pose.pose.orientation.z = sin(pose.h / 2.0);
        msg.pose.pose.orientation.w = cos(pose.h / 2.0);

        // 3. Publish the message
        RCSOFTCHECK(rcl_publish(&publisher, &msg, NULL));
    }
}

void setup() {
    // 1. Initialize M5 hardware
    auto cfg = M5.config();
    M5.begin(cfg);
    M5.Display.setTextSize(2);

    // 2. Initialize I2C and OTOS
    Wire.begin(M5.Ex_I2C.getSDA(), M5.Ex_I2C.getSCL());
    if (!otos.begin()) {
        M5.Display.println("OTOS Missing!");
        while (1);
    }

    // 3. Bind micro-ROS to the standard USB Serial port
    set_microros_serial_transports(Serial);
    delay(2000); // Give the Jetson a moment to detect the USB connection

    // 4. Setup micro-ROS Architecture
    allocator = rcl_get_default_allocator();

    // Create init_options
    RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));

    // Create a ROS 2 node
    RCCHECK(rclc_node_init_default(&node, "m5stack_odom_node", "", &support));

    // Create a publisher on the /tab5/odom topic
    RCCHECK(rclc_publisher_init_default(
        &publisher,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry),
        "tab5/odom"));

    // Create a timer to publish at 50Hz (20ms)
    const unsigned int timer_timeout = 20;
    RCCHECK(rclc_timer_init_default(
        &timer,
        &support,
        RCL_MS_TO_NS(timer_timeout),
        timer_callback));

    // Create an executor to handle the timer
    RCCHECK(rclc_executor_init(&executor, &support.context, 1, &allocator));
    RCCHECK(rclc_executor_add_timer(&executor, &timer));
    
    M5.Display.fillScreen(TFT_DARKGREEN);
    M5.Display.setCursor(0,0);
    M5.Display.println("micro-ROS Active");
}

void loop() {
    // Spin the executor to fire the timer callbacks
    RCSOFTCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10)));
}