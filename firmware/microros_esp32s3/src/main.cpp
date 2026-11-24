// micro-ROS firmware for the four-motor finger (ESP32-S3 N16R8).
//
// Contract (see README.md):
//   /finger/imu/link1..4        sensor_msgs/msg/Imu, 100 Hz, frames link1_imu..link4_imu
//   /finger/motors/cmd_array    std_msgs/msg/Float64MultiArray, J1..J4 target angles [rad]
//   /finger/stop                std_srvs/srv/Trigger: stop + disarm
//   /finger/arm                 std_srvs/srv/Trigger: arm, only inside the joint limits
//
// Safety: disarmed at boot, commands ignored unless armed, 500 ms command
// watchdog, STOP on link loss, per-joint run-time cap, dead-reckoned position
// model clamped to the configured joint limits.
#include <Arduino.h>
#include <WiFi.h>
#include <esp_timer.h>

#include <cmath>
#include <cstring>

#include <micro_ros_arduino.h>

#include <rcl/error_handling.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <rmw/qos_profiles.h>
#include <rmw_microros/rmw_microros.h>
#include <rosidl_runtime_c/string.h>
#include <sensor_msgs/msg/imu.h>
#include <std_msgs/msg/bool.h>
#include <std_msgs/msg/float64_multi_array.h>
#include <std_srvs/srv/trigger.h>

#include "config.h"
#include "imu_array.h"
#include "joint_servo.h"
#include "motor_driver.h"

namespace {

// --------------------------------------------------------------- contract
constexpr char kImuTopic[4][20] = {"/finger/imu/link1", "/finger/imu/link2",
                                   "/finger/imu/link3", "/finger/imu/link4"};
constexpr char kCmdTopic[] = "/finger/motors/cmd_array";
constexpr char kArmTopic[] = "/finger/arm";
constexpr char kStopService[] = "/finger/stop";

constexpr uint64_t kSpinTimeoutNs =
    static_cast<uint64_t>(cfg::EXECUTOR_SPIN_TIMEOUT_MS) * 1000000ULL;
constexpr int64_t kPublishPeriodUs = 1000000 / cfg::IMU_PUBLISH_HZ;

// ------------------------------------------------------------- link state
enum class Link : uint8_t { kWifi, kAgent, kConnected };

Link g_link = Link::kWifi;

// -------------------------------------------------------------- entities
rcl_allocator_t g_allocator;
rclc_support_t g_support;
rcl_node_t g_node;
rclc_executor_t g_executor;

rcl_publisher_t g_imu_pub[4];
sensor_msgs__msg__Imu g_imu_msg[4];

rcl_subscription_t g_cmd_sub;
std_msgs__msg__Float64MultiArray g_cmd_msg;
double g_cmd_values[4] = {};

rcl_subscription_t g_arm_sub;
std_msgs__msg__Bool g_arm_msg;

rcl_service_t g_stop_srv;
std_srvs__srv__Trigger_Request g_stop_req;
std_srvs__srv__Trigger_Response g_stop_resp;

bool g_have_support = false;
bool g_have_node = false;
uint8_t g_pubs_created = 0;
bool g_have_sub = false;
bool g_have_arm_sub = false;
bool g_have_stop = false;
bool g_have_executor = false;

// ------------------------------------------------------------ actuation
Tb6612Driver g_driver;
JointServo g_servo;
MotorCommand g_applied[4];

// --------------------------------------------------------------- timing
int64_t g_next_pub_us = 0;
uint32_t g_last_ping_ms = 0;
uint32_t g_last_wifi_retry_ms = 0;

// ------------------------------------------------------------------ utils
void setString(rosidl_runtime_c__String* s, const char* text) {
  s->data = const_cast<char*>(text);
  s->size = std::strlen(text);
  s->capacity = s->size + 1;
}

void rotate3(const float r[3][3], const float in[3], float out[3]) {
  for (int i = 0; i < 3; ++i) {
    out[i] = r[i][0] * in[0] + r[i][1] * in[1] + r[i][2] * in[2];
  }
}

// Push the servo's per-joint commands into the TB6612 outputs (write only on
// change, so the loop stays cheap).
void applyMotorCommands() {
  for (uint8_t j = 0; j < 4; ++j) {
    const MotorCommand& want = g_servo.motor(j);
    const MotorCommand& have = g_applied[j];
    if (want.on == have.on && (!want.on || want.dir == have.dir)) continue;
    const uint8_t motor = cfg::MOTOR_OF_JOINT[j];
    if (want.on) {
      g_driver.drive(motor, want.dir);
    } else {
      g_driver.coast(motor);
    }
    g_applied[j] = want;
  }
}

void initMessages() {
  for (uint8_t i = 0; i < 4; ++i) {
    sensor_msgs__msg__Imu& m = g_imu_msg[i];
    setString(&m.header.frame_id, cfg::IMU_FRAME_ID[i]);
    m.orientation.w = 1.0;                 // no orientation estimate
    m.orientation_covariance[0] = -1.0;    // contract: orientation not provided
    // Every other covariance entry stays zero (contract).
  }
  g_stop_resp.success = false;
  setString(&g_stop_resp.message, "");
}

void publishImu() {
  int64_t stamp_ns = rmw_uros_epoch_nanos();
  if (stamp_ns <= 0) {
    // No synchronized session (agent restarted): fall back to the boot clock.
    stamp_ns = esp_timer_get_time() * 1000;
  }
  const int32_t sec = static_cast<int32_t>(stamp_ns / 1000000000LL);
  const uint32_t nanosec = static_cast<uint32_t>(stamp_ns % 1000000000LL);
  const int64_t now_us = esp_timer_get_time();

  for (uint8_t link = 0; link < 4; ++link) {
    ImuSnapshot snap;
    const uint8_t channel = cfg::IMU_CHANNEL_OF_LINK[link];
    g_imu.snapshot(channel, snap);
    if (!snap.valid || now_us - snap.t_us > static_cast<int64_t>(cfg::IMU_PUBLISH_MAX_AGE_US)) {
      continue;  // never publish stale or failed samples
    }
    float gyro[3];
    float accel[3];
    rotate3(cfg::IMU_MOUNT_ROT[link], snap.gyro_rad_s, gyro);
    rotate3(cfg::IMU_MOUNT_ROT[link], snap.accel_mps2, accel);

    sensor_msgs__msg__Imu& m = g_imu_msg[link];
    m.header.stamp.sec = sec;
    m.header.stamp.nanosec = nanosec;
    m.angular_velocity.x = gyro[0];
    m.angular_velocity.y = gyro[1];
    m.angular_velocity.z = gyro[2];
    m.linear_acceleration.x = accel[0];
    m.linear_acceleration.y = accel[1];
    m.linear_acceleration.z = accel[2];
    const rcl_ret_t published = rcl_publish(&g_imu_pub[link], &m, NULL);
    (void)published;
  }
}

// --------------------------------------------------------------- callbacks
void onCommand(const void* msgin) {
  const auto* msg = static_cast<const std_msgs__msg__Float64MultiArray*>(msgin);
  if (msg->data.size != 4 || msg->data.data == NULL) {
    return;  // the servo counts nothing here; malformed = ignored
  }
  double targets[4];
  for (uint8_t j = 0; j < 4; ++j) targets[j] = msg->data.data[j];
  (void)g_servo.command(targets, millis());
}

void onStop(const void* request, void* response) {
  (void)request;
  auto* res = static_cast<std_srvs__srv__Trigger_Response*>(response);
  g_servo.stopAll(millis());
  applyMotorCommands();
  res->success = true;
  setString(&res->message, "stopped");
  Serial.println("service /finger/stop: motors stopped, disarmed");
}

// /finger/arm is a topic, not a service: true arms, false stops and disarms.
// There is no reply, so an arm refusal is only reported on the serial console.
void onArmCommand(const void* msgin) {
  const auto* msg = static_cast<const std_msgs__msg__Bool*>(msgin);
  if (msg->data) {
    const bool ok = g_servo.arm(millis());
    if (ok) {
      Serial.println("topic /finger/arm: armed");
    } else if (g_servo.fault()) {
      Serial.println("topic /finger/arm: refused (fault latched, call /finger/stop)");
    } else {
      Serial.println("topic /finger/arm: refused (joint model outside limits)");
    }
    return;
  }
  g_servo.stopAll(millis());
  applyMotorCommands();
  Serial.println("topic /finger/arm: false, motors stopped and disarmed");
}

// ------------------------------------------------------------------ link
void teardownEntities() {
  if (g_have_support) {
    // Zero destroy timeouts first: with the agent gone, every rmw_destroy_*()
    // would otherwise wait up to RMW_UXRCE_ENTITY_DESTROY_TIMEOUT (1 s).
    rmw_context_t* context = rcl_context_get_rmw_context(&g_support.context);
    (void)rmw_uros_set_context_entity_destroy_session_timeout(context, 0);
  }
  if (g_have_executor) {
    (void)rclc_executor_fini(&g_executor);
    g_have_executor = false;
  }
  if (g_have_arm_sub) {
    const rcl_ret_t fini_arm_sub = rcl_subscription_fini(&g_arm_sub, &g_node);
    (void)fini_arm_sub;
    g_have_arm_sub = false;
  }
  if (g_have_stop) {
    const rcl_ret_t fini_stop = rcl_service_fini(&g_stop_srv, &g_node);
    (void)fini_stop;
    g_have_stop = false;
  }
  if (g_have_sub) {
    const rcl_ret_t fini_sub = rcl_subscription_fini(&g_cmd_sub, &g_node);
    (void)fini_sub;
    g_have_sub = false;
  }
  for (uint8_t i = 0; i < g_pubs_created; ++i) {
    const rcl_ret_t fini_pub = rcl_publisher_fini(&g_imu_pub[i], &g_node);
    (void)fini_pub;
  }
  g_pubs_created = 0;
  if (g_have_node) {
    const rcl_ret_t fini_node = rcl_node_fini(&g_node);
    (void)fini_node;
    g_have_node = false;
  }
  if (g_have_support) {
    rclc_support_fini(&g_support);
    g_have_support = false;
  }
}

bool createEntities() {
  g_allocator = rcl_get_default_allocator();
  if (rclc_support_init(&g_support, 0, NULL, &g_allocator) != RCL_RET_OK) {
    return false;
  }
  g_have_support = true;
  if (rclc_node_init_default(&g_node, cfg::NODE_NAME, "", &g_support) != RCL_RET_OK) {
    teardownEntities();
    return false;
  }
  g_have_node = true;

  for (uint8_t i = 0; i < 4; ++i) {
    if (rclc_publisher_init_best_effort(
            &g_imu_pub[i], &g_node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu), kImuTopic[i]) !=
        RCL_RET_OK) {
      teardownEntities();
      return false;
    }
    ++g_pubs_created;
  }

  g_cmd_msg.data.data = g_cmd_values;
  g_cmd_msg.data.size = 0;
  g_cmd_msg.data.capacity = 4;
  if (rclc_subscription_init_default(
          &g_cmd_sub, &g_node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float64MultiArray),
          kCmdTopic) != RCL_RET_OK) {
    teardownEntities();
    return false;
  }
  g_have_sub = true;

  // Arm/stop command: reliable, keep last, depth 1 (newest command wins).
  rmw_qos_profile_t arm_qos = rmw_qos_profile_default;
  arm_qos.history = RMW_QOS_POLICY_HISTORY_KEEP_LAST;
  arm_qos.depth = 1;
  if (rclc_subscription_init(&g_arm_sub, &g_node,
                             ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool),
                             kArmTopic, &arm_qos) != RCL_RET_OK) {
    teardownEntities();
    return false;
  }
  g_have_arm_sub = true;

  if (rclc_service_init_default(
          &g_stop_srv, &g_node,
          ROSIDL_GET_SRV_TYPE_SUPPORT(std_srvs, srv, Trigger), kStopService) !=
      RCL_RET_OK) {
    teardownEntities();
    return false;
  }
  g_have_stop = true;

  g_executor = rclc_executor_get_zero_initialized_executor();
  if (rclc_executor_init(&g_executor, &g_support.context, 3, &g_allocator) !=
      RCL_RET_OK) {
    teardownEntities();
    return false;
  }
  g_have_executor = true;
  if (rclc_executor_add_subscription(&g_executor, &g_cmd_sub, &g_cmd_msg,
                                     &onCommand, ON_NEW_DATA) != RCL_RET_OK ||
      rclc_executor_add_subscription(&g_executor, &g_arm_sub, &g_arm_msg,
                                     &onArmCommand, ON_NEW_DATA) != RCL_RET_OK ||
      rclc_executor_add_service(&g_executor, &g_stop_srv, &g_stop_req,
                                &g_stop_resp, &onStop) != RCL_RET_OK) {
    teardownEntities();
    return false;
  }

  initMessages();
  // Time base for header.stamp: one sync at startup, then rmw_uros_epoch_nanos().
  // Without PTP the offset drifts; the host timestamps by arrival anyway.
  (void)rmw_uros_sync_session(cfg::TIME_SYNC_TIMEOUT_MS);
  g_next_pub_us = esp_timer_get_time();
  return true;
}

void disconnect(const char* reason) {
  g_servo.stopAll(millis());
  applyMotorCommands();
  teardownEntities();
  g_last_ping_ms = millis();
  if (WiFi.status() != WL_CONNECTED) {
    WiFi.reconnect();
    g_last_wifi_retry_ms = millis();
    g_link = Link::kWifi;
  } else {
    g_link = Link::kAgent;
  }
  Serial.printf("micro-ROS down (%s): motors stopped, disarmed\n", reason);
}

void serviceWifi(uint32_t now_ms) {
  if (WiFi.status() == WL_CONNECTED) {
    // WiFi transport as required by the contract. The helper re-issues
    // WiFi.begin() and waits for the link, which is already up here, then
    // installs the UDP transport for micro-ROS.
    set_microros_wifi_transports(
        const_cast<char*>(cfg::WIFI_SSID),
        const_cast<char*>(cfg::WIFI_PASSWORD),
        const_cast<char*>(cfg::AGENT_IP), cfg::AGENT_PORT);
    Serial.printf("wifi up: %s, agent %s:%u\n",
                  WiFi.localIP().toString().c_str(), cfg::AGENT_IP,
                  cfg::AGENT_PORT);
    g_link = Link::kAgent;
    g_last_ping_ms = now_ms - cfg::AGENT_PING_PERIOD_MS;  // ping right away
    return;
  }
  if (now_ms - g_last_wifi_retry_ms >= cfg::WIFI_RETRY_MS) {
    g_last_wifi_retry_ms = now_ms;
    WiFi.reconnect();
  }
}

void serviceAgent(uint32_t now_ms) {
  if (WiFi.status() != WL_CONNECTED) {
    g_link = Link::kWifi;
    return;
  }
  if (now_ms - g_last_ping_ms < cfg::AGENT_PING_PERIOD_MS) return;
  g_last_ping_ms = now_ms;
  if (rmw_uros_ping_agent(cfg::AGENT_PING_TIMEOUT_MS, 1) != RMW_RET_OK) return;
  if (createEntities()) {
    g_link = Link::kConnected;
    Serial.printf("micro-ROS connected: node %s, 4 IMU publishers, cmd_array, "
                  "arm topic, stop service\n",
                  cfg::NODE_NAME);
  } else {
    teardownEntities();
    Serial.println("micro-ROS: entity creation failed, retrying");
  }
}

void serviceConnected(uint32_t now_ms) {
  if (WiFi.status() != WL_CONNECTED) {
    disconnect("wifi lost");
    return;
  }
  if (now_ms - g_last_ping_ms >= cfg::AGENT_PING_PERIOD_MS) {
    g_last_ping_ms = now_ms;
    if (rmw_uros_ping_agent(cfg::AGENT_PING_TIMEOUT_MS, 1) != RMW_RET_OK) {
      disconnect("agent lost");
      return;
    }
  }
  // An empty wait period is not an error; only real failures drop the link.
  const rcl_ret_t spun = rclc_executor_spin_some(&g_executor, kSpinTimeoutNs);
  if (spun != RCL_RET_OK && spun != RCL_RET_TIMEOUT) {
    disconnect("executor error");
    return;
  }
  const int64_t now_us = esp_timer_get_time();
  if (now_us >= g_next_pub_us) {
    publishImu();
    g_next_pub_us += kPublishPeriodUs;
    if (now_us - g_next_pub_us > 5 * kPublishPeriodUs) {
      g_next_pub_us = now_us + kPublishPeriodUs;  // never burst after a stall
    }
  }
}

}  // namespace

void setup() {
  // Safety first: both STBY low, IN low, PWM 0 before anything else runs.
  g_driver.begin();
  g_servo.begin(millis());

  Serial.begin(cfg::SERIAL_BAUD);
  Serial.printf("\nfinger micro-ROS: node %s, agent %s:%u, DISARMED\n",
                cfg::NODE_NAME, cfg::AGENT_IP, cfg::AGENT_PORT);

  // I2C/TCA acquisition on core 0, independent of the micro-ROS link.
  g_imu.startTask();

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);  // keep UDP latency low
  WiFi.begin(cfg::WIFI_SSID, cfg::WIFI_PASSWORD);
  g_last_wifi_retry_ms = millis();
  g_link = Link::kWifi;
}

void loop() {
  const uint32_t now_ms = millis();
  // Watchdog, setpoint slew, dead-reckoned position model, motor commands.
  g_servo.tick(now_ms);
  applyMotorCommands();

  switch (g_link) {
    case Link::kWifi:
      serviceWifi(now_ms);
      break;
    case Link::kAgent:
      serviceAgent(now_ms);
      break;
    case Link::kConnected:
      serviceConnected(now_ms);
      break;
  }
}
