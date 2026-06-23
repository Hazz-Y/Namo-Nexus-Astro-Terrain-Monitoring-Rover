/**
 * ============================================================================
 *  NAMO — Nexus Astro-Terrain Monitoring Rover: Motor Driver Firmware
 * ============================================================================
 *  Platform: Arduino Mega 2560
 *  Description:
 *    Interfaces with the RMCS-2303 DC Servo Drive motor controller to control
 *    the rover's Rocker-Bogie drive system.
 *    - Subscribes to ROS "cmd_vel" topic (geometry_msgs/Twist) for locomotion.
 *    - Computes inverse kinematics for the 6-motor drive train.
 *    - Maps target linear & angular velocities to motor PWM outputs.
 *    - Publishes encoder ticks (std_msgs/Int32) to "left_ticks" and "right_ticks"
 *      for odometry calculation.
 *
 *  Hardware Connections:
 *    - Serial2 of Arduino Mega (TX2 Pin 16, RX2 Pin 17) -> RMCS-2303 Serial Interface
 *    - Serial (USB) -> Jetson Nano (ROS node communication)
 *
 *  Author: Harsh Yadav
 *  Project: NAMO — Nexus Astro-Terrain Monitoring Rover
 * ============================================================================
 */

#include <ros.h>
#include <RMCS2303drive.h>
#include <geometry_msgs/Twist.h>
#include <std_msgs/Int32.h>
#include "MapFloat.h"

// ─── Configuration ──────────────────────────────────────────────
const byte SLAVE_ID_FL = 1;  // Front Left Motor
const byte SLAVE_ID_RL = 2;  // Rear Left Motor
const byte SLAVE_ID_FR = 3;  // Front Right Motor
const byte SLAVE_ID_RR = 4;  // Rear Right Motor

const double WHEEL_RADIUS      = 0.0625;  // Wheel radius in meters (6.25 cm)
const double WHEEL_SEPARATION  = 0.3000;  // Wheel base separation in meters (30.0 cm)

// Max and min allowable velocities (ROS commands)
const float MAX_LINEAR_VEL     = 1.0;
const float MIN_LINEAR_VEL     = -1.0;
const float MAX_ANGULAR_VEL    = 1.0;
const float MIN_ANGULAR_VEL    = -1.0;

// Motor PWM limits
const float MOTOR_MIN_PWM      = 1500.0;
const float MOTOR_MAX_PWM      = 17200.0;
const float MOTOR_MAX_SPEED_RAD = 18.0;

// ─── Global Variables ───────────────────────────────────────────
RMCS2303 rmcs;  // Motor driver shield communications object

ros::NodeHandle nh;        // ROS Node Handler
geometry_msgs::Twist msg;  // Message container for cmd_vel

std_msgs::Int32 lwheel;    // Left encoder message value container
std_msgs::Int32 rwheel;    // Right encoder message value container

double w_r = 0.0;          // Right wheel target angular velocity (rad/s)
double w_l = 0.0;          // Left wheel target angular velocity (rad/s)
double rightPWM = 0.0;     // PWM value for right motors
double leftPWM = 0.0;      // PWM value for left motors

// ─── ROS Publisher Setup ────────────────────────────────────────
ros::Publisher left_ticks("left_ticks", &lwheel);
ros::Publisher right_ticks("right_ticks", &rwheel);

// ─── Locomotion Control Function ────────────────────────────────
void messageCb(const geometry_msgs::Twist& msg) {
  // Constrain incoming speed requests to safe physical thresholds
  double speed_lin = max(min(msg.linear.x, MAX_LINEAR_VEL), MIN_LINEAR_VEL);
  double speed_ang = max(min(msg.angular.z, MAX_ANGULAR_VEL), MIN_ANGULAR_VEL);

  // Kinematic calculations for right and left velocities
  w_r = (speed_lin / WHEEL_RADIUS) + ((speed_ang * WHEEL_SEPARATION) / (2.0 * WHEEL_RADIUS));
  w_l = (speed_lin / WHEEL_RADIUS) - ((speed_ang * WHEEL_SEPARATION) / (2.0 * WHEEL_RADIUS));

  // --- Right Side Motors (Slave IDs 1 and 2) ---
  if (w_r == 0.0) {
    rightPWM = 0.0;
    rmcs.Disable_Digital_Mode(SLAVE_ID_FL, 0);
    rmcs.Disable_Digital_Mode(SLAVE_ID_RL, 0);
  } else {
    rightPWM = mapFloat(fabs(w_r), 0.0, MOTOR_MAX_SPEED_RAD, MOTOR_MIN_PWM, MOTOR_MAX_PWM);
  }

  // --- Left Side Motors (Slave IDs 3 and 4) ---
  if (w_l == 0.0) {
    leftPWM = 0.0;
    rmcs.Disable_Digital_Mode(SLAVE_ID_FR, 0);
    rmcs.Disable_Digital_Mode(SLAVE_ID_RR, 0);
  } else {
    leftPWM = mapFloat(fabs(w_l), 0.0, MOTOR_MAX_SPEED_RAD, MOTOR_MIN_PWM, MOTOR_MAX_PWM);
  }

  // Send speeds to motor controller channels
  rmcs.Speed(SLAVE_ID_FL, rightPWM);
  rmcs.Speed(SLAVE_ID_RL, rightPWM);
  rmcs.Speed(SLAVE_ID_FR, leftPWM);
  rmcs.Speed(SLAVE_ID_RR, leftPWM);

  // Direction control logic
  if (w_r > 0.0 && w_l > 0.0) {
    // Forward direction
    rmcs.Enable_Digital_Mode(SLAVE_ID_FL, 1);
    rmcs.Enable_Digital_Mode(SLAVE_ID_RL, 1);
    rmcs.Enable_Digital_Mode(SLAVE_ID_FR, 0);
    rmcs.Enable_Digital_Mode(SLAVE_ID_RR, 0);
  } 
  else if (w_r < 0.0 && w_l < 0.0) {
    // Backward direction
    rmcs.Enable_Digital_Mode(SLAVE_ID_FL, 0);
    rmcs.Enable_Digital_Mode(SLAVE_ID_RL, 0);
    rmcs.Enable_Digital_Mode(SLAVE_ID_FR, 1);
    rmcs.Enable_Digital_Mode(SLAVE_ID_RR, 1);
  } 
  else if (w_r > 0.0 && w_l < 0.0) {
    // Left rotation (differential tank steer)
    rmcs.Enable_Digital_Mode(SLAVE_ID_FL, 1);
    rmcs.Enable_Digital_Mode(SLAVE_ID_RL, 1);
    rmcs.Enable_Digital_Mode(SLAVE_ID_FR, 1);
    rmcs.Enable_Digital_Mode(SLAVE_ID_RR, 1);
  } 
  else if (w_r < 0.0 && w_l > 0.0) {
    // Right rotation (differential tank steer)
    rmcs.Enable_Digital_Mode(SLAVE_ID_FL, 0);
    rmcs.Enable_Digital_Mode(SLAVE_ID_RL, 0);
    rmcs.Enable_Digital_Mode(SLAVE_ID_FR, 0);
    rmcs.Enable_Digital_Mode(SLAVE_ID_RR, 0);
  } 
  else {
    // Apply brakes to stop moving
    rmcs.Brake_Motor(SLAVE_ID_FL, 0);
    rmcs.Brake_Motor(SLAVE_ID_RL, 0);
    rmcs.Brake_Motor(SLAVE_ID_FR, 0);
    rmcs.Brake_Motor(SLAVE_ID_RR, 0);
    rmcs.Brake_Motor(SLAVE_ID_FL, 1);
    rmcs.Brake_Motor(SLAVE_ID_RL, 1);
    rmcs.Brake_Motor(SLAVE_ID_FR, 1);
    rmcs.Brake_Motor(SLAVE_ID_RR, 1);
  }
}

// ─── ROS Subscriber Setup ────────────────────────────────────────
ros::Subscriber<geometry_msgs::Twist> sub("cmd_vel", &messageCb);

// ─── Setup ───────────────────────────────────────────────────────
void setup() {
  rmcs.Serial_selection(0);  // Select Hardware serial for driver tx1/rx1
  rmcs.Serial0(9600);
  rmcs.begin(&Serial2, 9600);  // Serial communication with RMCS driver

  nh.initNode();      // Initialize ROS node
  nh.subscribe(sub);  // Attach Subscriber node for cmd_vel

  nh.advertise(left_ticks);   // Register left ticks publisher
  nh.advertise(right_ticks);  // Register right ticks publisher
}

// ─── Main Loop ───────────────────────────────────────────────────
void loop() {
  // Retrieve feedback ticks (negative value on right side to match forward kinematic direction)
  lwheel.data = rmcs.Position_Feedback(SLAVE_ID_RR);
  rwheel.data = -rmcs.Position_Feedback(SLAVE_ID_RL);

  left_ticks.publish(&lwheel);
  right_ticks.publish(&rwheel);
  
  nh.spinOnce();
}
