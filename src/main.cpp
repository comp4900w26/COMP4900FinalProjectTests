#include <Arduino.h>
#include <micro_ros_platformio.h>
#include <Wire.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <TFLI2C.h>

#include <std_msgs/msg/int32.h>
#include <std_msgs/msg/string.h>

#define LED_PIN 2

int run_type = 1;

int run_LED = 0;

int32_t lidarTime;
int32_t motorTime;

rcl_publisher_t publisher;
std_msgs__msg__Int32 msg;

rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rcl_timer_t timer;

#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){error_loop();}}
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){}}

// Declare task handle
//TaskHandle_t BlinkTaskHandle = NULL;
TaskHandle_t RosTaskHandle = NULL;

// =========================
// LIDAR
// =========================
TFLI2C tflI2C;

int16_t tfDist = 0;

#define I2C_SDA 16
#define I2C_SCL 17
#define TF_LUNA_ADDR 0x10

// =========================
// MOTOR PINS
// Based on your working test
// =========================
#define MOTOR1_PIN1 27
#define MOTOR1_PIN2 26
#define MOTOR2_PIN1 25
#define MOTOR2_PIN2 33
#define ENABLE1_PIN 14
#define ENABLE2_PIN 32

// =========================
// PWM SETTINGS
// =========================
const int PWM_FREQ = 1000;
const int PWM_CHANNEL_1 = 0;
const int PWM_CHANNEL_2 = 1;
const int PWM_RESOLUTION = 8;
const int MOTOR_SPEED = 200;   // 0-255

// =========================
// SETTINGS
// =========================
#define WALL_THRESHOLD_CM 15
#define LED_PIN 2

// =========================
// SHARED STATE
// =========================
volatile int16_t currentDistance = 999;
volatile bool obstacleDetected = false;

enum RobotState {
  STATE_FORWARD,
  STATE_STOP,
  STATE_BACKUP,
  STATE_TURN_LEFT,
  STATE_TURN_RIGHT
};

volatile RobotState robotState = STATE_STOP;

// =========================
// TASK HANDLES
// =========================
TaskHandle_t LidarTaskHandle = NULL;
TaskHandle_t ControlTaskHandle = NULL;
TaskHandle_t BlinkTaskHandle = NULL;

// =========================
// MOTOR FUNCTIONS
// =========================
void setMotorSpeed(int speedValue) {
  ledcWrite(ENABLE1_PIN, speedValue);
  ledcWrite(ENABLE2_PIN, speedValue);
}

void stopMotors() {
  digitalWrite(MOTOR1_PIN1, LOW);
  digitalWrite(MOTOR1_PIN2, LOW);
  digitalWrite(MOTOR2_PIN1, LOW);
  digitalWrite(MOTOR2_PIN2, LOW);
  setMotorSpeed(0);
}

void moveForward() {
  setMotorSpeed(MOTOR_SPEED);

  digitalWrite(MOTOR1_PIN1, LOW);
  digitalWrite(MOTOR1_PIN2, HIGH);

  digitalWrite(MOTOR2_PIN1, HIGH);
  digitalWrite(MOTOR2_PIN2, LOW);
}

void moveBackward() {
  setMotorSpeed(MOTOR_SPEED);

  digitalWrite(MOTOR1_PIN1, HIGH);
  digitalWrite(MOTOR1_PIN2, LOW);

  digitalWrite(MOTOR2_PIN1, LOW);
  digitalWrite(MOTOR2_PIN2, HIGH);
}

void turnLeft() {
  setMotorSpeed(MOTOR_SPEED);

  digitalWrite(MOTOR1_PIN1, HIGH);
  digitalWrite(MOTOR1_PIN2, LOW);

  digitalWrite(MOTOR2_PIN1, HIGH);
  digitalWrite(MOTOR2_PIN2, LOW);
}

void turnRight() {
  setMotorSpeed(MOTOR_SPEED);

  digitalWrite(MOTOR1_PIN1, LOW);
  digitalWrite(MOTOR1_PIN2, HIGH);

  digitalWrite(MOTOR2_PIN1, LOW);
  digitalWrite(MOTOR2_PIN2, HIGH);
}

// =========================
// LIDAR READ
// =========================
int16_t readLidarDistanceCm() {
  if (tflI2C.getData(tfDist, TF_LUNA_ADDR)) {
    return tfDist;
  } else {
    Serial.println("LiDAR read error");
    return 999;
  }
}

// =========================
// TASK 1: LIDAR TASK
// =========================
void LidarTask(void *parameter) {
  for (;;) {
    int16_t distance = readLidarDistanceCm();
    currentDistance = distance;

    Serial.print("[LiDAR] Distance: ");
    Serial.print(distance);
    Serial.println(" cm");

    obstacleDetected = (distance <= WALL_THRESHOLD_CM);
    if (obstacleDetected) {
    	lidarTime = millis();
    }

    vTaskDelay(100 / portTICK_PERIOD_MS);
  }
}

// =========================
// TASK 2: CONTROL TASK
// =========================
void ControlTask(void *parameter) {
  for (;;) {
    if (obstacleDetected) {
      Serial.println("[Control] Obstacle detected -> stop, back up, turn");

      robotState = STATE_STOP;
      stopMotors();
      motorTime = millis();
      msg.data = motorTime - lidarTime;
      RCSOFTCHECK(rcl_publish(&publisher, &msg, NULL));
      vTaskDelay(300 / portTICK_PERIOD_MS);

      robotState = STATE_BACKUP;
      moveBackward();
      vTaskDelay(500 / portTICK_PERIOD_MS);

      robotState = STATE_STOP;
      stopMotors();
      vTaskDelay(200 / portTICK_PERIOD_MS);

      robotState = STATE_TURN_RIGHT;
      turnRight();
      vTaskDelay(250 / portTICK_PERIOD_MS);

      robotState = STATE_STOP;
      stopMotors();
      vTaskDelay(200 / portTICK_PERIOD_MS);
    } else {
      robotState = STATE_FORWARD;
      moveForward();
      Serial.println("[Control] Path clear -> moving forward");
      vTaskDelay(100 / portTICK_PERIOD_MS);
    }
  }
}

void RosTask(void *parameter) {
  for (;;) {
    run_LED = 1;
    delay(100);
    RCSOFTCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100)));
  }
}

// Error handle loop
void error_loop() {
  while(1) {
    delay(100);
  }
}

void timer_callback(rcl_timer_t * timer, int64_t last_call_time) {
  RCLC_UNUSED(last_call_time);
}

void setup() {
  // Configure serial transport
  Serial.begin(115200);
  IPAddress agent_ip(10, 213, 141, 73);
  size_t agent_port = 8888;

  char ssid[] = "SM-A520W5855";
  char psk[] = "12345678";

  set_microros_wifi_transports(ssid, psk, agent_ip, agent_port);

  //set_microros_serial_transports(Serial);
  delay(2000);

  Wire.begin(I2C_SDA, I2C_SCL);
  Serial.println("I2C initialized");

  pinMode(MOTOR1_PIN1, OUTPUT);
  pinMode(MOTOR1_PIN2, OUTPUT);
  pinMode(MOTOR2_PIN1, OUTPUT);
  pinMode(MOTOR2_PIN2, OUTPUT);
  pinMode(LED_PIN, OUTPUT);

  // ESP32 Arduino core 3.x PWM setup
  ledcAttachChannel(ENABLE1_PIN, PWM_FREQ, PWM_RESOLUTION, PWM_CHANNEL_1);
  ledcAttachChannel(ENABLE2_PIN, PWM_FREQ, PWM_RESOLUTION, PWM_CHANNEL_2);

  stopMotors();

  if (run_type == 0){
    xTaskCreatePinnedToCore(
      LidarTask,
      "LidarTask",
      4096,
      NULL,
      2,
      &LidarTaskHandle,
      1
    );

    xTaskCreatePinnedToCore(
      ControlTask,
      "ControlTask",
      4096,
      NULL,
      1,
      &ControlTaskHandle,
      0
    );
  }

  pinMode(LED_PIN, OUTPUT);

  allocator = rcl_get_default_allocator();

  //create init_options
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));

  // create node
  RCCHECK(rclc_node_init_default(&node, "micro_ros_platformio_node", "", &support));

  // create publisher
  RCCHECK(rclc_publisher_init_default(
    &publisher,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32),
    "micro_ros_platformio_node_publisher"));

  // create timer,
  const unsigned int timer_timeout = 1000;
  RCCHECK(rclc_timer_init_default(
    &timer,
    &support,
    RCL_MS_TO_NS(timer_timeout),
    timer_callback));

  // create executor
  RCCHECK(rclc_executor_init(&executor, &support.context, 1, &allocator));
  RCCHECK(rclc_executor_add_timer(&executor, &timer));

  msg.data = 0;

  xTaskCreatePinnedToCore(
    RosTask,         // Task function
    "RosTask",       // Task name
    10000,             // Stack size (bytes)
    NULL,              // Parameters
    1,                 // Priority
    &RosTaskHandle,  // Task handle
    0                  // Core 0
  );

}

void loop() {
  if(run_type == 1) {
    // LiDAR Task
    int16_t distance = readLidarDistanceCm();
    currentDistance = distance;

    Serial.print("[LiDAR] Distance: ");
    Serial.print(distance);
    Serial.println(" cm");

    obstacleDetected = (distance <= WALL_THRESHOLD_CM);
    if (obstacleDetected) {
        lidarTime = millis();
    }

    vTaskDelay(100 / portTICK_PERIOD_MS);

    // Motor Control
    if (obstacleDetected) {
      Serial.println("[Control] Obstacle detected -> stop, back up, turn");

      robotState = STATE_STOP;
      stopMotors();
      motorTime = millis();
      msg.data = motorTime - lidarTime;
      RCSOFTCHECK(rcl_publish(&publisher, &msg, NULL));
      vTaskDelay(300 / portTICK_PERIOD_MS);

      robotState = STATE_BACKUP;
      moveBackward();
      vTaskDelay(500 / portTICK_PERIOD_MS);

      robotState = STATE_STOP;
      stopMotors();
      vTaskDelay(200 / portTICK_PERIOD_MS);

      robotState = STATE_TURN_RIGHT;
      turnRight();
      vTaskDelay(250 / portTICK_PERIOD_MS);

      robotState = STATE_STOP;
      stopMotors();
      vTaskDelay(200 / portTICK_PERIOD_MS);
    } else {
      robotState = STATE_FORWARD;
      moveForward();
      Serial.println("[Control] Path clear -> moving forward");
      vTaskDelay(100 / portTICK_PERIOD_MS);
    }
  }
}

