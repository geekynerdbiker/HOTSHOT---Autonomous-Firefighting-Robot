#include <Arduino.h>
#include <geometry_msgs/Twist.h>
#include <ros.h>
#include <std_msgs/Float64.h>

#define ACTUATOR_PWM_PIN 10
#define RIGHT_PWM_PIN 5
#define LEFT_PWM_PIN 6
#define RIGHT_DIR_PIN 7
#define LEFT_DIR_PIN 8

ros::NodeHandle nh;

struct DetectionState {
  float x_cm = 0.0f;
  float y_cm = 0.0f;
  float avg_cm = 0.0f;
  bool x_updated = false;
  bool y_updated = false;
  bool job_pending = false;
  bool actuator_running = false;
  unsigned long actuator_started_ms = 0;
};

DetectionState detection;

const unsigned long ACTUATOR_ON_TIME_MS = 3000;
const float WHEEL_PWM_SCALE = 255.0f;
const float MAX_CMD_COMPONENT = 1.0f;

float clampf(float value, float low, float high) {
  if (value < low) return low;
  if (value > high) return high;
  return value;
}

int signedCommandToPwm(float value) {
  value = clampf(value, -MAX_CMD_COMPONENT, MAX_CMD_COMPONENT);
  return (int)(fabs(value) * WHEEL_PWM_SCALE);
}

void applyWheelCommand(int pwmPin, int dirPin, float command) {
  command = clampf(command, -MAX_CMD_COMPONENT, MAX_CMD_COMPONENT);
  int pwm = signedCommandToPwm(command);
  digitalWrite(dirPin, command >= 0.0f ? HIGH : LOW);
  analogWrite(pwmPin, pwm);
}

float interpolateVoltage(float distanceCm) {
  const float x[] = {100, 108, 115, 121, 128, 135, 144, 151, 158, 165, 171, 178, 183, 190, 196, 203, 208, 212, 216, 223, 230, 235, 237, 244, 250, 256, 262, 274, 283, 300, 310, 315, 322, 328, 335, 340};
  const float y[] = {80, 85, 90, 95, 100, 105, 110, 115, 120, 125, 130, 135, 140, 145, 150, 155, 160, 165, 170, 175, 180, 185, 190, 195, 200, 205, 210, 215, 220, 225, 230, 235, 240, 245, 250, 255};
  const int len = sizeof(x) / sizeof(x[0]);

  if (distanceCm <= x[0]) return y[0];
  if (distanceCm >= x[len - 1]) return y[len - 1];

  for (int i = 0; i < len - 1; ++i) {
    if (x[i] <= distanceCm && distanceCm < x[i + 1]) {
      return (y[i + 1] * (distanceCm - x[i]) - y[i] * (distanceCm - x[i + 1])) / (x[i + 1] - x[i]);
    }
  }

  return y[len - 1];
}

void scheduleActuatorJobIfReady() {
  if (detection.x_updated && detection.y_updated) {
    float avg = (detection.x_cm + detection.y_cm) * 0.5f;
    detection.avg_cm = (detection.avg_cm == 0.0f) ? avg : ((detection.avg_cm + avg) * 0.5f);
    detection.job_pending = true;
    detection.x_updated = false;
    detection.y_updated = false;
  }
}

void MotorCbX(const std_msgs::Float64& msg) {
  if (msg.data < 0.0) {
    detection.job_pending = false;
    return;
  }

  detection.x_cm = (float)msg.data * 100.0f;
  detection.x_updated = true;
  scheduleActuatorJobIfReady();
}

void MotorCbY(const std_msgs::Float64& msg) {
  if (msg.data < 0.0) {
    detection.job_pending = false;
    return;
  }

  detection.y_cm = (float)msg.data * 100.0f;
  detection.y_updated = true;
  scheduleActuatorJobIfReady();
}

void twistCb(const geometry_msgs::Twist& twist) {
  const float linear = (float)twist.linear.x;
  const float angular = (float)twist.angular.z;

  float right = linear - angular;
  float left = linear + angular;

  applyWheelCommand(RIGHT_PWM_PIN, RIGHT_DIR_PIN, right);
  applyWheelCommand(LEFT_PWM_PIN, LEFT_DIR_PIN, left);
}

ros::Subscriber<std_msgs::Float64> subX("dis_x", &MotorCbX);
ros::Subscriber<std_msgs::Float64> subY("dis_y", &MotorCbY);
ros::Subscriber<geometry_msgs::Twist> subT("/cmd_vel", &twistCb);

void setup() {
  pinMode(ACTUATOR_PWM_PIN, OUTPUT);
  pinMode(RIGHT_PWM_PIN, OUTPUT);
  pinMode(LEFT_PWM_PIN, OUTPUT);
  pinMode(RIGHT_DIR_PIN, OUTPUT);
  pinMode(LEFT_DIR_PIN, OUTPUT);

  analogWrite(ACTUATOR_PWM_PIN, 0);
  analogWrite(RIGHT_PWM_PIN, 0);
  analogWrite(LEFT_PWM_PIN, 0);

  nh.initNode();
  nh.subscribe(subX);
  nh.subscribe(subY);
  nh.subscribe(subT);
}

void loop() {
  nh.spinOnce();

  if (detection.job_pending && !detection.actuator_running) {
    int pwm = (int)interpolateVoltage(detection.avg_cm * 1.15f);
    analogWrite(ACTUATOR_PWM_PIN, pwm);
    detection.actuator_started_ms = millis();
    detection.actuator_running = true;
    detection.job_pending = false;
  }

  if (detection.actuator_running && millis() - detection.actuator_started_ms >= ACTUATOR_ON_TIME_MS) {
    analogWrite(ACTUATOR_PWM_PIN, 0);
    detection.actuator_running = false;
  }

  delay(5);
}
