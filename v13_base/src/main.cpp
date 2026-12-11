#include "BalanceController.h"
/* ---------------------------------
Copyright (c) 2024 Mu Shibo
Modify by Tommy 2025
------------------------------------- */
#include <Arduino.h>
#include <FastLED.h>
#include <MPU6050_tockn.h>
#include <SMS_STS.h>
#include <SimpleFOC.h>
#include <FS.h>
#include "RGBController.h"   // RGB
#include "RobotMonitor.h"
#include "VoltageMonitor.h"  // 电源
#include "XboxBluetooth.h"   // 蓝牙手柄
#include "RobotActions.h"    // 动作处理
#include "SerialParser.h"  // 包含串口解析头文件


/************函数申明*************/

// 平衡算法函数
bool lqr_balance_loop();
void yaw_loop();
void leg_loop();
void jump_loop();

void cancel_super_mode();

// 跨越障碍函数
void obstacle_detect(); // 越障高度检测
void obstacle_loop(); // 越障总函数
void obstacle_cancel();

// 常规运动控制
void resetZeroPoint();
void jump_charge(); // 腿部弯曲（蓄能）

// 动作处理函数
void processControllerData(const XboxControllerNotificationParser& data);
void runActionSequence();

bool last_trigRT_pressed = false;
bool actionConsole = false;
bool consoleTriggerConsumed = false;
bool consoleStepActive = false;
bool consolePoseSet = false;
bool consoleLsWasPressed = false;
bool consoleLsUsedWithRt = false;
bool consoleJumpSelected = false;
bool consoleJumpActive = false;
uint32_t consoleStepStarted = 0;
uint32_t consoleJumpStarted = 0;
ActionStep consoleStep{};
void stopConsoleMotion();
void updateActionConsole();


const int deadZone = 10; // 摇杆死区阈值
int trigRT = 0;
int last_trigRT = 0;
bool last_btnA = 0;
bool last_btnB = 0;
bool last_btnX = 0;
bool last_btnY = 0;
bool last_btnRS = 0;
bool last_btnLS = 0;
bool last_btnRB = 0;
constexpr bool rbCanSit = true;  // false: RB only requests standing.
bool last_btnSelect = 0;
bool last_btnStart = 0;
bool last_btnShare = 0;
bool last_joyRHori = 0;
bool last_joyLHori = 0;


/************实例定义*************/

// 电机实例
BLDCMotor motor1 = BLDCMotor(7);
BLDCMotor motor2 = BLDCMotor(7);
BLDCDriver3PWM driver1 = BLDCDriver3PWM(32, 33, 25, 22);
BLDCDriver3PWM driver2 = BLDCDriver3PWM(26, 27, 14, 12);

// 编码器实例
TwoWire I2Cone = TwoWire(0);
TwoWire I2Ctwo = TwoWire(1);
MagneticSensorI2C sensor1 = MagneticSensorI2C(AS5600_I2C);
MagneticSensorI2C sensor2 = MagneticSensorI2C(AS5600_I2C);

// PID控制器实例
PIDController pid_pitch(1, 0, 0, 100000, 8); // 比例系数（P）, 积分系数（I）, 微分系数（D）, 积分限幅(当I=0,无效), 输出限幅（8V防止电机过载）
PIDController pid_gyro(0.06, 0, 0, 100000, 8); 
PIDController pid_distance(0.5, 0, 0, 100000, 8);
PIDController pid_speed(0.7, 0, 0, 100000, 8);
PIDController pid_yaw_angle(1.0, 0, 0, 100000, 8);
PIDController pid_yaw_gyro(0.04, 0, 0, 100000, 8);
PIDController pid_lqr_u(1, 15, 0, 100000, 8);
PIDController pid_zeropoint(0.002, 0, 0, 100000, 4);
PIDController pid_roll_angle(8, 0, 0, 100000, 450);

// 低通滤波器实例
LowPassFilter lpf_joyy(0.2);  // 新输入值占输出值的10%，历史值占90%
LowPassFilter lpf_zeropoint(0.1);
LowPassFilter lpf_roll(0.3);
LowPassFilter lpf_height(0.1);  

// STS舵机实例
SMS_STS sms_sts;

// MPU6050实例
MPU6050 mpu6050(I2Ctwo);


/************参数定义*************/
#define pi 3.1415927

// 重力感应z轴加速度判断
float zaccel_threshold = 1.8f; // 常规重力感应阈值
float normal_zaccel_threshold = 1.8f; // 常规重力感应阈值
float super_zaccel_threshold = 1.2f; //超平衡模式下阈值
// 快速下坠加速度阈值
bool is_falling = false; // 正在下降
unsigned long last_falling_trigger_time = 0; // 上一次触发is_falling的时间戳（毫秒）
const unsigned long FALLING_COOLDOWN = 3000; // 冷却时间：3000毫秒（3秒）

// 机身平衡角度调整 roll轴
float roll_adjust = 0.0f;  
float original_roll_adjust = roll_adjust;  

// 机身高度
float leg_height_base = 20.0f;  // 改为全局变量，初始值20 腿部默认高度基准值，值越小，机身越高， 实测范围 -10（最高），52（最低）
float original_leg_height_base = leg_height_base ; 

#define SERVO0_MIN  2047 // 舵机1最低位置，大腿与小腿碰到一起， 从小车正面看右手边舵机
#define SERVO1_MIN  2047 // 舵机2最低位置，大腿与小腿碰到一起， 从小车正面看左手边舵机
#define SERVO0_MAX (2047 + 12 + 8.4 * (35 + 10)) // 2438 舵机1最高 
#define SERVO1_MAX (2047 - 12 - 8.4 * (35 + 10)) // 1658 舵机2最高
#define SERVO0_ACC 100 // 舵机1加速度，不能太快，否则影响其他动作平衡
#define SERVO1_ACC 100 // 舵机2加速度
#define SERVO0_SPEED 400 // 舵机1速度，不能太快，否则影响其他动作平衡
#define SERVO1_SPEED 400 // 舵机2速度

int left_height;
int right_height;
float leg_position_add = 0;    // roll轴平衡控制量
float LegHeightDiff = 0; // 左右腿高度差

// 舵机运动参数
byte ID[2] = {1, 2};  
s16 Position[2];
u16 Speed[2];
byte ACC[2];

// 腿部高度逻辑
// float leg_height_base 20 # 基准值
// float LegHeightDiff ;  # 根据前后转向运动时，智能计算两腿高度差
// left_height，right_height  = wrobot.height + LegHeightDiff  # 根据前后左右智能计算两腿高度差
// leg_position_add = pid_roll_angle(lpf_roll(roll_angle)); 根据roll自动计算
// Position[0] 2047 + 12 + 8.4 * (left_height - leg_height_base) - leg_position_add;
// Position[1] 2047 - 12 - 8.4 * (right_height - leg_height_base) - leg_position_add;
// Position 2047 - 12 - 8.4 * (right_height                              - leg_height_base) - leg_position_add;
// Position 2047 - 12 - 8.4 * (wrobot.height + LegHeightDiff  - leg_height_base) -  pid_roll_angle(lpf_roll(roll_angle));
//                              遥控器          两腿高度差             基准值               roll轴平衡控制量

// LQR自平衡控制器参数
float LQR_angle = 0;
float LQR_gyro = 0;
float LQR_gyroZ = 0;
float LQR_speed = 0;
float LQR_distance = 0;
float angle_control = 0;
float gyro_control = 0;
float speed_control = 0;
float distance_control = 0;
float LQR_u = 0;
float desired_wheel_speed = 0;
float pitch_zeropoint = 2;  // 2 设定默认俯仰角度，向前到正，向后倒负
float original_pitch_zeropoint = pitch_zeropoint; // 保存原始的角度零点
float distance_zeropoint =  0.5f; // 轮部位移零点偏置
float pitch_adjust = 0.0f; // 俯仰角度调整,负数前倾，正数后倾

// YAW轴控制数据
float YAW_gyro = 0;
float YAW_angle = 0;
float YAW_angle_last = 0;
float YAW_angle_total = 0;
float YAW_angle_zero_point = -10;
float YAW_output = 0;

// 记录轮部转速，用于判断跳跃状态
unsigned long last_speed_record_time = 0;  // 上次记录转速的时间
const unsigned long SPEED_RECORD_INTERVAL = 100;  // 转速记录间隔(毫秒) ，因为时间相隔太近速度差不明显的
float last_lqr_speed = 0;    // 记录上一时刻的轮部转速
float robot_speed_diff = 0;    // 速度差

// 跳跃相关参数
int jump_flag = 0; // 跳跃过程计数
int jump_pre_flag = 0; // 跳跃前蓄能计数

int place_jump_flag = 0; // 原地跳跃
int forward_jump_flag = 0; // 前跳跃标志位
int back_jump_flag = 0; // 后跳跃标志位
int left_jump_flag = 0; // 左跳跃标志位
int right_jump_flag = 0; // 右跳跃标志位

// 越障模式
String obstacle_status = "";
String obstacle_level = ""; // 越障高度，low/mid/high

bool obstacle_mode = false; // 越障模式
unsigned long obstacle_btn_down = 0; // 0=不开启 >0开启

int obstacle_enconter_count = 0; // 遇到障碍计数
int obstacle_pitch_adjust_count = 0; // 前倾控制
int obstacle_motor_go_count = 0; // 电机前进计数

float obstacle_pitch =  20.0f;
int servo_up_height = 0; 
int servo_down_height = 50; 
float motor_target = -3.0f;

 // 蓝灯，最低障碍
float low_obstacle_pitch = 21.0f;
int low_servo_up_height = 0;
int low_servo_down_height = 30; 
float low_motor_target = -4.0f;

 // 黄灯，中度障碍
float mid_obstacle_pitch = 25.0f;
int mid_servo_up_height = 0;
int mid_servo_down_height = 30; 
float mid_motor_target = -8.0f;

// 红灯，最高障碍
float high_obstacle_pitch = 30.0f;
int high_servo_up_height = 380; // +390=MAX
int high_servo_down_height = 0; 
float high_motor_target = -9.0f;

// 超级平衡模式参数
BalanceController balance;
constexpr bool super_balance_mode = false; // 超级平衡模式
PIDController pid_super_balance(11.5, 0, 0, 100000, 8); // 适配joyy实际需求

// 舵机中位校准
int calibrationOfs_flag = 0;

// 倒地恢复计数
int fallRecoveryResetCounter = 0;
enum class FallRecoveryPhase : uint8_t {
  Normal, Confirming, Clearing, Attempting, WaitingForUser
};
FallRecoveryPhase fallRecoveryPhase = FallRecoveryPhase::Normal;
uint32_t fallPhaseStartedMs = 0;
uint32_t fallConfirmedSinceMs = 0;
float fallAttemptStartAngle = 0.0f;
uint8_t fallRecoveryAttempt = 0;
bool lastFallRbPressed = false;
uint8_t pendingTorqueRelease = 0;
constexpr float FALL_DETECT_ANGLE_DEG = 35.0f;
constexpr uint32_t FALL_CONFIRM_MS = 250;
constexpr uint32_t FALL_SERVO_PHASE_MS = 500;

bool fallRecoveryLocked() { return fallRecoveryPhase != FallRecoveryPhase::Normal; }
void clearFallRecoveryState();
void updateFallRecovery(uint32_t now);
void resetManualPose();

// 快速下坠状态标志

// 开机默认坐下 修改
bool robot_enabled = false; // 开机禁用平衡，默认坐下
bool last_robot_enabled = false; // 同步初始状态
int sitting_down = 1; // 开机直接进入“坐下状态”，避免无控制
int stand_up_count = 0; // 站立标志位

// 动作组执行状态管理
bool isExecutingAction = false;
bool isPausing = false;                
unsigned long currentPauseDuration = 0; 
unsigned long stepStartTime = 0;
unsigned long pauseStartTime = 0;    
int currentStepIndex = 0;
RobotAction* currentAction = NULL;

// 搖桿輸入映射（一般模式：左搖桿控制移動）
int convertedJ1PotX;
int last_convertedJ1PotX;

typedef struct
{
  int height = 30;
  int roll;
  int jump = 0; // 0=不跳跃 1=跳跃
  int joyy;
  int joyy_last;
  int joyx;
  int joyx_last;
  int acc0 =  SERVO0_ACC;    // 舵机1加速度
  int acc1 =  SERVO1_ACC;    // 舵机2加速度
  int speed0 = SERVO0_SPEED;  // 舵机1速度
  int speed1 = SERVO1_SPEED;  // 舵机2速度
} Wrobot;
Wrobot wrobot;

void clearFallRecoveryState() {
  wrobot.joyx = wrobot.joyy = wrobot.jump = wrobot.roll = wrobot.height = 0;
  jump_flag = jump_pre_flag = 0;
  place_jump_flag = forward_jump_flag = back_jump_flag = 0;
  left_jump_flag = right_jump_flag = 0;
  obstacle_mode = false;
  obstacle_btn_down = 0;
  obstacle_enconter_count = obstacle_pitch_adjust_count = obstacle_motor_go_count = 0;
  obstacle_status = "";
  actionConsole = false;
  stopConsoleMotion();
  setActionConsoleState(false, false);
  isExecutingAction = false;
  isPausing = false;
  currentAction = NULL;
  currentStepIndex = 0;
  stand_up_count = 0;
  is_falling = false;
  fallRecoveryResetCounter = 0;
  balance.interrupt();
  resetZeroPoint();
  motor1.target = motor2.target = 0;
}

void updateFallRecovery(uint32_t now) {
  if (fallRecoveryPhase == FallRecoveryPhase::Normal) {
    const bool tipped = robot_enabled && !sitting_down && isfinite(LQR_angle) &&
                        fabsf(LQR_angle) >= FALL_DETECT_ANGLE_DEG;
    if (!tipped) { fallConfirmedSinceMs = 0; return; }
    fallConfirmedSinceMs = now;
    fallRecoveryPhase = FallRecoveryPhase::Confirming;
  }
  if (fallRecoveryPhase == FallRecoveryPhase::Confirming) {
    if (!robot_enabled || sitting_down || !isfinite(LQR_angle) ||
        fabsf(LQR_angle) < FALL_DETECT_ANGLE_DEG) {
      fallRecoveryPhase = FallRecoveryPhase::Normal;
      fallConfirmedSinceMs = 0;
      return;
    }
    if (now - fallConfirmedSinceMs < FALL_CONFIRM_MS) return;
    clearFallRecoveryState();
    fallRecoveryPhase = FallRecoveryPhase::Clearing;
    fallPhaseStartedMs = now;
    fallAttemptStartAngle = LQR_angle;
    fallRecoveryAttempt = 0;
  }
  if (fallRecoveryPhase == FallRecoveryPhase::Clearing) {
    motor1.target = motor2.target = 0;
    if (now - fallPhaseStartedMs >= 200) {
      pendingTorqueRelease = 0;
      const bool leftEnabled = sms_sts.EnableTorque(ID[0], 1) && !sms_sts.Error;
      const bool rightEnabled = sms_sts.EnableTorque(ID[1], 1) && !sms_sts.Error;
      if (!leftEnabled || !rightEnabled) {
        fallRecoveryPhase = FallRecoveryPhase::WaitingForUser;
        fallPhaseStartedMs = now;
        return;
      }
      fallRecoveryPhase = FallRecoveryPhase::Attempting;
      fallPhaseStartedMs = now;
      fallAttemptStartAngle = LQR_angle;
      fallRecoveryAttempt = 1;
      resetManualPose();
      robot_enabled = true;
      sitting_down = 0;
      stand_up_count = 1;
    }
    return;
  }
  if (fallRecoveryPhase == FallRecoveryPhase::Attempting) {
    const bool controllerReady = wasConnected && !xboxController.isWaitingForFirstNotification();
    if (!controllerReady || !isfinite(LQR_angle)) {
      fallRecoveryPhase = FallRecoveryPhase::WaitingForUser;
      motor1.target = motor2.target = 0;
      return;
    }

    motor1.target = motor2.target = 0;
    const uint32_t phaseElapsed = now - fallPhaseStartedMs;
    static uint8_t lastFallServoCommand = 0;
    if (fallRecoveryAttempt == 1 && phaseElapsed < FALL_SERVO_PHASE_MS) {
      if (lastFallServoCommand != 1) {
        const float standHeight = 45.0f;
        Position[0] = constrain(2047 + 8.4f * (standHeight - leg_height_base), SERVO0_MIN, SERVO0_MAX);
        Position[1] = constrain(2047 - 8.4f * (standHeight - leg_height_base), SERVO1_MAX, SERVO1_MIN);
        ACC[0] = ACC[1] = SERVO0_ACC;
        Speed[0] = Speed[1] = 1000;
        sms_sts.SyncWritePosEx(ID, 2, Position, Speed, ACC);
        lastFallServoCommand = 1;
      }
    } else if (fallRecoveryAttempt == 1) {
      Position[0] = SERVO0_MIN + 150;
      Position[1] = SERVO1_MIN - 150;
      ACC[0] = ACC[1] = 250;
      Speed[0] = Speed[1] = 1000;
      sms_sts.SyncWritePosEx(ID, 2, Position, Speed, ACC);
      lastFallServoCommand = 2;
      fallRecoveryAttempt = 2;
      fallPhaseStartedMs = now;
      fallAttemptStartAngle = LQR_angle;
    } else if (phaseElapsed < FALL_SERVO_PHASE_MS) {
      if (lastFallServoCommand != 3) {
        const float standHeight = 45.0f;
        Position[0] = constrain(2047 + 8.4f * (standHeight - leg_height_base), SERVO0_MIN, SERVO0_MAX);
        Position[1] = constrain(2047 - 8.4f * (standHeight - leg_height_base), SERVO1_MAX, SERVO1_MIN);
        ACC[0] = ACC[1] = SERVO0_ACC;
        Speed[0] = Speed[1] = 1000;
        sms_sts.SyncWritePosEx(ID, 2, Position, Speed, ACC);
        lastFallServoCommand = 3;
      }
    } else {
      if (lastFallServoCommand != 4) {
        Position[0] = SERVO0_MIN + 150;
        Position[1] = SERVO1_MIN - 150;
        ACC[0] = ACC[1] = 250;
        Speed[0] = Speed[1] = 1000;
        sms_sts.SyncWritePosEx(ID, 2, Position, Speed, ACC);
        lastFallServoCommand = 4;
      }
      fallRecoveryPhase = FallRecoveryPhase::WaitingForUser;
      fallPhaseStartedMs = now;
      motor1.target = motor2.target = 0;
      robot_enabled = false;
      sitting_down = 1;
      stand_up_count = 0;
      resetManualPose();
    }
    return;
  }
  if (fallRecoveryPhase == FallRecoveryPhase::WaitingForUser) {
    motor1.target = motor2.target = 0;
  }
}

void setup()
{
  Serial.begin(115200);   // 通讯串口
  Serial.println("参数调节就绪，格式：Kp=值;");

  Serial2.begin(1000000); // 腿部sts舵机

  // 舵机初始化
  sms_sts.pSerial = &Serial2;

  ID[0] = 1;
  ID[1] = 2;
  ACC[0] = 30;
  ACC[1] = 30;
  Speed[0] = 400;
  Speed[1] = 400;
  Position[0] = SERVO0_MIN;
  Position[1] = SERVO1_MIN;
  sms_sts.SyncWritePosEx(ID, 2, Position, Speed, ACC);

  // 电压检测
  adc_calibration_init();
  adc1_config_width(width);
  adc1_config_channel_atten(channel, atten);
  esp_adc_cal_characterize(unit, atten, width, 0, &adc_chars);

  // 电量显示LED
  pinMode(LED_BAT, OUTPUT);

  // 编码器设置
  I2Cone.begin(19, 18, 400000UL);
  I2Ctwo.begin(23, 5, 400000UL);
  sensor1.init(&I2Cone);
  sensor2.init(&I2Ctwo);

  // mpu6050设置
  mpu6050.begin();
  mpu6050.calcGyroOffsets(true);

  // 连接motor对象与编码器对象
  motor1.linkSensor(&sensor1);
  motor2.linkSensor(&sensor2);

  // 速度环PID参数
  motor1.PID_velocity.P = 0.05;
  motor1.PID_velocity.I = 1;
  motor1.PID_velocity.D = 0;

  motor2.PID_velocity.P = 0.05;
  motor2.PID_velocity.I = 1;
  motor2.PID_velocity.D = 0;

  // 驱动器设置
  motor1.voltage_sensor_align = 6;
  motor2.voltage_sensor_align = 6;
  driver1.voltage_power_supply = 8;
  driver2.voltage_power_supply = 8;
  driver1.init();
  driver2.init();

  // 连接motor对象与驱动器对象
  motor1.linkDriver(&driver1);
  motor2.linkDriver(&driver2);

  motor1.torque_controller = TorqueControlType::voltage; // 扭矩控制器类型为 "电压模式"
  motor2.torque_controller = TorqueControlType::voltage;
  motor1.controller = MotionControlType::torque; // 运动控制器类型为 "扭矩模式"
  motor2.controller = MotionControlType::torque;
    
  // monitor相关设置
  motor1.useMonitoring(Serial);
  motor2.useMonitoring(Serial);
  
  // 电机初始化
  motor1.init();
  motor1.initFOC();
  motor2.init();
  motor2.initFOC();

  // RGB初始化
  initLEDs();

  // Xbox手柄初始化
  xboxControllerInit();

  delay(500);
  startRobotMonitor();
}

static uint8_t monitorJumpEvents = 0;

// Manual targets survive temporary ownership by the Console and action sequencer.
float manualHeightBase = original_leg_height_base;
float manualRollOffset = original_roll_adjust;

void applyManualPose() {
  leg_height_base = manualHeightBase;
  roll_adjust = manualRollOffset;
}

void resetManualPose() {
  manualHeightBase = original_leg_height_base;
  manualRollOffset = original_roll_adjust;
  applyManualPose();
}

void updateDpadPose() {
  static uint32_t previousMs = millis();
  const uint32_t now = millis();
  const uint32_t elapsedMs = now - previousMs;
  previousMs = now;
  if (!wasConnected || !robot_enabled || sitting_down || stand_up_count || is_falling || fallRecoveryLocked() ||
      actionConsole || isExecutingAction || obstacle_mode || obstacle_enconter_count ||
      jump_pre_flag || jump_flag || wrobot.jump) return;

  const auto& pad = xboxController.xboxNotif;
  const int heightDirection = int(pad.btnDirDown) - int(pad.btnDirUp);
  const int rollDirection = int(pad.btnDirLeft) - int(pad.btnDirRight);
  // Limit a single adjustment after a delayed loop or a Bluetooth transition.
  const float seconds = min(elapsedMs, uint32_t(50)) * 0.001f;
  manualHeightBase = constrain(manualHeightBase + heightDirection * 15.0f * seconds, 5.0f, 45.0f);
  manualRollOffset = constrain(manualRollOffset + rollDirection * 40.0f * seconds, -60.0f, 60.0f);
  applyManualPose();
}

// Snapshot the goal actually sent. Position[] is reused by other control paths.
s16 seatedGoal[2];
ServoMonitorSample seatedServo[2] = {
  {0, 0, -1, ServoReleaseStatus::Unknown},
  {0, 0, -1, ServoReleaseStatus::Unknown}
};
ServoMonitorSample activeServo[2] = {
  {0, 0, -1, ServoReleaseStatus::Unknown},
  {0, 0, -1, ServoReleaseStatus::Unknown}
};
uint32_t lastSeatCheckMs = 0;
uint32_t lastActiveServoCheckMs = 0;
uint8_t nextActiveServo = 0;

void updateActiveServoFeedback() {
  if (sitting_down) return;  // Seated feedback is read by releaseSeatedLegs().
  const uint32_t now = millis();
  if (now - lastActiveServoCheckMs < 200) return;
  lastActiveServoCheckMs = now;
  const uint8_t leg = nextActiveServo;
  nextActiveServo ^= 1;
  auto& sample = activeServo[leg];
  sample.moving = -1;
  if (sms_sts.FeedBack(ID[leg]) >= 0 && !sms_sts.Error) {
    sample.position = sms_sts.ReadPos(-1);
    sample.moving = sms_sts.ReadMove(-1);
  }
}

void releaseSeatedLegs() {
  const uint32_t now = millis();
  const uint32_t intervalMs = pendingTorqueRelease ? 100 : 500;
  if (now - lastSeatCheckMs < intervalMs) return;
  lastSeatCheckMs = now;
  constexpr int seatToleranceTicks = 12;
  bool readyToRelease = true;
  for (int leg = 0; leg < 2; ++leg) {
    auto& sample = seatedServo[leg];
    sample.moving = -1;
    if (sms_sts.FeedBack(ID[leg]) >= 0 && !sms_sts.Error) {
      sample.position = sms_sts.ReadPos(-1);
      sample.moving = sms_sts.ReadMove(-1);
    }
    if ((pendingTorqueRelease & (1U << leg)) &&
        (sample.moving != 0 || abs(sample.position - seatedGoal[leg]) > seatToleranceTicks)) {
      readyToRelease = false;
    }
  }
  if (!readyToRelease) return;
  for (int leg = 0; leg < 2; ++leg) {
    const uint8_t bit = 1U << leg;
    if (!(pendingTorqueRelease & bit)) continue;
    if (sms_sts.EnableTorque(ID[leg], 0) && !sms_sts.Error) {
      pendingTorqueRelease &= ~bit;
      seatedServo[leg].release = ServoReleaseStatus::Released;
    } else {
      seatedServo[leg].release = ServoReleaseStatus::WriteFailed;
    }
  }
}

void loop()
{
 serialReceiveProcess(); // 调用串口接收函数（核心修改）

  handleLEDBlink();       // 处理LED闪烁
  process_xbox_notif();   // 处理xbox手柄通知
  updateDpadPose();
  updateXboxVibration();  // 手柄震动状态
  
  bat_check();            // 电压检测
  delayMicroseconds(1500);
  mpu6050.update();       // IMU数据更新

  const bool normalBalanceSelected = lqr_balance_loop();
  updateFallRecovery(millis());

  yaw_loop();             // yaw轴转向控制

  obstacle_detect();        // 障碍检测

  obstacle_loop();  // 越障跳跃控制

  updateActionConsole();

  jump_loop();            // 跳跃动作

  leg_loop();             // 腿部动作控制
  
  runActionSequence();    // 执行动作序列 


  // 记录上一次的遥控数据数据
  wrobot.joyx_last = wrobot.joyx;
  wrobot.joyy_last = wrobot.joyy;

  const bool spinEligible = robot_enabled && !sitting_down && !stand_up_count && !fallRecoveryLocked() &&
                            !is_falling && !jump_flag && !jump_pre_flag &&
                            !wrobot.jump && !obstacle_mode && !obstacle_enconter_count &&
                            !actionConsole && !isExecutingAction;
  const float spin = balance.spinAssist(millis(), spinEligible, wrobot.joyy != 0,
                                        wrobot.joyx != 0, LQR_angle - pitch_zeropoint,
                                        LQR_gyro, LQR_speed, LQR_u);
  motor1.target = (-0.5) * (LQR_u + YAW_output) - spin;
  motor2.target = (-0.5) * (LQR_u - YAW_output) + spin;
  bool attitudeProtection = fallRecoveryLocked();

  // fallRecoveryResetCounter作用：防止小车倒地后某个角度，陷入循环，motor.target一直=0
  // 向后倒地-31度，向前倒地（带支架）52度
  if (!fallRecoveryLocked() && (
          (LQR_angle < -30.0f  && fallRecoveryResetCounter < 130) // 向后倒地
          || (LQR_angle > 35.0f && fallRecoveryResetCounter < 400) // 向前倒底 实测角度小于52度，并且完全倒地耗时较长
        )   
     && !sitting_down && robot_enabled && wrobot.joyy == 0) {
          attitudeProtection = true;
          resetZeroPoint();
          fallRecoveryResetCounter++;
          motor1.target = 0;
          motor2.target = 0; 
  }

  // 大仰角倒地，轮子就不要转了 修改
  if (!fallRecoveryLocked() && abs(LQR_angle) > 120.0f) {
      attitudeProtection = true;
      motor1.target = 0;
      motor2.target = 0;
  }

  // 达到平衡角度后，重置重置计数器
  if(!fallRecoveryLocked() && abs(LQR_angle) < 25.0f){
    fallRecoveryResetCounter = 0;
  }
  // Serial.println(String(LQR_angle));

  // 向左跳跃
  if ( left_jump_flag > 2) {
    motor1.target = 5.0; // 脉冲
    motor2.target = -5.0;
  } 

  // 向右跳跃
  if ( right_jump_flag > 2) {
    motor1.target = -5.0; // 脉冲
    motor2.target = 5.0;
  } 

  // 向前跳跃
  if ( forward_jump_flag > 2) {
    motor1.target = 2.0; // 脉冲
    motor2.target = 2.0;
  } 

  // 向后跳跃
  if ( back_jump_flag > 2 ) {
    motor1.target = -0.8; // 脉冲
    motor2.target = -0.8;
  } 

  // 原地跳越
  if ( place_jump_flag > 2) {
    motor1.target = 1.5; // 脉冲
    motor2.target = 1.5;
  } 

  if (fallRecoveryLocked()) {
    motor1.target = motor2.target = 0;
  }

  // 站立计数
  if( stand_up_count > 0){
    stand_up_count ++;
  }
  if (stand_up_count > 500){
    stand_up_count = 0;
  }
  
  // 越障跳跃控制
  if(obstacle_enconter_count){

    // 监测前倾角度，进入motor_goforward
    if(obstacle_status == "pitch_adjust" && LQR_angle > obstacle_pitch){ 
       obstacle_status = "pitch_adjust_over";
    }

    // 向前倾倒过程
    if(obstacle_status == "pitch_adjust" ){
       motor1.target = motor2.target = -0.2f;
    }

    // 控制电机速度
    if(obstacle_status == "motor_go"){
      motor1.target = motor2.target = motor_target; 
    }

  }


  // 小车坐下
  if (sitting_down) {

    // 关闭超级平衡模式
    cancel_super_mode();

    sitting_down ++;

    if (sitting_down < 15) {
      // 如果遥感向后运动，给个向后退脉冲，让小车向前倒地
      if(wrobot.joyy > 0){
        motor1.target = 1.0;  // 向前倒下
        motor2.target = 1.0;
        Position[0] = SERVO0_MIN + 60; 
        Position[1] = SERVO1_MIN - 60; 
      } else { // 否则默认向后倒地 给个向后脉冲
        motor1.target = -1.0;  // 向后倒下
        motor2.target = -1.0;
        Position[0] = SERVO0_MIN; 
        Position[1] = SERVO1_MIN;
      }

    }else{  // 通过简单的开环控制前后左右
      float speed_coeff = 0.04; // 速度系数：值越大，移动越快
      motor1.target = (-0.5) * (wrobot.joyy +  wrobot.joyx) * speed_coeff; 
      motor2.target = (-0.5) * (wrobot.joyy -  wrobot.joyx) * speed_coeff;

    }

    // 收缩双腿，舵机到最低位置
    if (sitting_down == 5) {
      ACC[0] = ACC[1] = 150;
      Speed[0] = Speed[1] = 400;
      sms_sts.SyncWritePosEx(ID, 2, Position, Speed, ACC);
      seatedGoal[0] = Position[0];
      seatedGoal[1] = Position[1];
      for (int leg = 0; leg < 2; ++leg) {
        seatedServo[leg] = {seatedGoal[leg], 0, -1, ServoReleaseStatus::Waiting};
      }
      pendingTorqueRelease = 3;
      lastSeatCheckMs = millis();
    }
    releaseSeatedLegs();
   
  }

  // 迭代计算FOC相电压
  motor1.loopFOC();
  motor2.loopFOC();

  // 设置轮部电机输出
  motor1.move();
  motor2.move();
  updateActiveServoFeedback();

  static bool wasIdleBalanceActive = false;
  static bool statusLedActive = false;
  static CRGB lastStatusColor = CRGB::Black;
  const bool overturned = fallRecoveryLocked() || (robot_enabled && !sitting_down &&
    (LQR_angle > 35.0f || LQR_angle < -30.0f));
  const bool normalBalanceActive = normalBalanceSelected && !attitudeProtection &&
    !fallRecoveryLocked() && !is_falling && !jump_flag && !jump_pre_flag && !obstacle_enconter_count &&
    !left_jump_flag && !right_jump_flag && !forward_jump_flag && !back_jump_flag &&
    !place_jump_flag && !actionConsole && !isExecutingAction;
  const bool idleBalanceActive = !overturned && normalBalanceActive &&
    wrobot.joyx == 0 && wrobot.joyy == 0;
  if (idleBalanceActive && !wasIdleBalanceActive && wasConnected) {
    XboxKeyVibration(30, 200);
  }
  wasIdleBalanceActive = idleBalanceActive;

  CRGB statusColor = CRGB::Black;
  if (fallRecoveryLocked()) {
    statusColor = CRGB::Yellow;
  } else if (!robot_enabled || sitting_down) {
    statusColor = CRGB::Blue;
  } else if (stand_up_count) {
    statusColor = CRGB::Blue;
  } else if (overturned) {
    statusColor = CRGB::Yellow;
  } else if (normalBalanceActive) {
    if (!idleBalanceActive) {
      statusColor = CRGB::Red;
    } else if (balance.settled) {
      statusColor = CRGB::Blue;
    } else {
      const float targetPitch = pitch_zeropoint + balance.pitchOffset;
      const uint32_t periodMs = targetPitch > 0.5f ? 1000 : targetPitch < -0.5f ? 250 : 0;
      if (periodMs == 0 || millis() % periodMs < periodMs / 2) {
        statusColor = CRGB::Green;
      }
    }
  }
  CRGB secondLedColor = CRGB::Black;
  static bool batteryLedOn = false;
  static uint32_t batteryLedToggleMs = 0;
  const bool lowBattery = isfinite(batteryVoltageV) && batteryVoltageV < 7.8f;
  if (!robot_enabled || sitting_down) {
    batteryLedOn = false;
    secondLedColor = CRGB::Blue;
  } else if (lowBattery) {
    if (millis() - batteryLedToggleMs >= 200) {
      batteryLedToggleMs = millis();
      batteryLedOn = !batteryLedOn;
    }
    secondLedColor = batteryLedOn ? CRGB::Red : CRGB::Black;
  }

  if (fallRecoveryPhase == FallRecoveryPhase::Attempting) {
    statusLedActive = false;
    const uint32_t blinkPeriodMs = 160;
    const CRGB phaseColor = millis() % blinkPeriodMs < blinkPeriodMs / 2
      ? CRGB::Yellow : CRGB::Black;
    const bool changed = leds[0] != phaseColor || leds[1] != secondLedColor;
    leds[0] = phaseColor;
    leds[1] = secondLedColor;
    if (changed) FastLED.show();
  } else if (fallRecoveryLocked() || !robot_enabled || sitting_down || stand_up_count || normalBalanceActive) {
    isBlinking = false;
    const bool changed = !statusLedActive || leds[0] != statusColor || leds[1] != secondLedColor;
    leds[0] = statusColor;
    leds[1] = secondLedColor;
    if (changed) FastLED.show();
    lastStatusColor = statusColor;
    statusLedActive = true;
  } else if (statusLedActive) {
    if (!isBlinking && leds[0] == lastStatusColor) {
      leds[0] = CRGB::Black;
      leds[1] = secondLedColor;
      FastLED.show();
    }
    statusLedActive = false;
  }
  if (leds[1] != secondLedColor) {
    leds[1] = secondLedColor;
    FastLED.show();
  }

  publishRobotMonitor({
    batteryVoltageV, LQR_angle, mpu6050.getAccZ(), LQR_speed,
    static_cast<int16_t>(Position[0]), static_cast<int16_t>(Position[1]),
    static_cast<int16_t>(jump_pre_flag), static_cast<int16_t>(jump_flag),
    xboxController.isConnected() && !xboxController.isWaitingForFirstNotification(),
    robot_enabled, pitch_zeropoint + balance.pitchOffset, LQR_gyro, motor1.target, motor2.target,
    sitting_down != 0, stand_up_count != 0, attitudeProtection, is_falling,
    obstacle_mode, obstacle_enconter_count != 0, super_balance_mode,
    isExecutingAction || consoleStepActive, mpu6050.getAngleX(),
    balance.mode, balance.requested, wrobot.joyy == 0, balance.releaseMs,
    LQR_distance, balance.hasReference ? balance.reference : NAN,
    0.0f, manualHeightBase, false, wrobot.joyx != 0,
    sitting_down ? seatedServo[0] : ServoMonitorSample{Position[0], activeServo[0].position, activeServo[0].moving, ServoReleaseStatus::Unknown},
    sitting_down ? seatedServo[1] : ServoMonitorSample{Position[1], activeServo[1].position, activeServo[1].moving, ServoReleaseStatus::Unknown},
    motor1.shaft_angle, motor2.shaft_angle,
    motor1.shaft_velocity, motor2.shaft_velocity,
    balance.pitchWithinLimit, balance.rateWithinLimit, balance.speedWithinLimit,
    normalBalanceSelected ? balance.pitchControl : angle_control,
    normalBalanceSelected ? balance.rateControl : gyro_control,
    normalBalanceSelected ? balance.speedControl : speed_control,
    normalBalanceSelected ? balance.positionControl : distance_control,
    LQR_u, YAW_output, desired_wheel_speed
  }, monitorJumpEvents);
  monitorJumpEvents = 0;

} // loop()

// lqr自平衡控制
bool lqr_balance_loop()
{
  /*
  motor.target 负数小车向后，正数小车向前
  LQR_u 越大，电机输出的转矩越大，电机向后转，默认0-8V
  LQR_u = angle_control + gyro_control + distance_control + speed_control
          = 俯仰角度控制 + 俯仰角速度控制 + 距离控制 + 速度控制

    angle_control = pid_pitch(  LQR_angle       -   pitch_zeropoint) // 实际pitch角度-目标pitch角度
                                LQR_angle = mpu6050.getAngleY() 
    
    gyro_control = pid_gyro(  LQR_gyro - 0   ) // 实际角速度，目标值是零
                              LQR_gyro =  mpu6050.getGyroY()
    
    distance_control = pid_distance(  LQR_distance - distance_zeropoint) // 两个电机平均旋转弧度（实际位移量） - 位移基准零点（某一时刻LQR_distance快照）
                                      LQR_distance = (-0.5)*(motor1.shaft_angle + motor2.shaft_angle)  

    speed_control = pid_speed(LQR_speed - speed_target_coeff * lpf_joyy(wrobot.joyy)) // 两个电机平均速度（实际速度） - 摇杆前后输入值* 系数 ，就速度差
                              LQR_speed = (-0.5) * (motor1.shaft_velocity + motor2.shaft_velocity) 
                              speed_target_coeff = 前进后退系数
  yaw 偏航角控制
  float yaw_angle_control = pid_yaw_angle(yaw_target); 
                                          yaw_target = wrobot.joyx * 0.1; // 使用摇杆左右转向值

  float yaw_gyro_control = pid_yaw_gyro(YAW_gyro); // yaw 轴的角速度控制
                                        YAW_gyro =  (float)mpu6050.getGyroZ();
  
  YAW_output = yaw_angle_control + yaw_gyro_control;

  motor1.target = (-0.5) * (LQR_u + YAW_output); // target正数小车向前，负数向后
  motor2.target = (-0.5) * (LQR_u - YAW_output);

   */

  LQR_distance = (-0.5) * (motor1.shaft_angle + motor2.shaft_angle); // 两个电机的旋转角度（shaft_angle）,单位：弧度（rad）实际位移量
  LQR_speed = (-0.5) * (motor1.shaft_velocity + motor2.shaft_velocity); // 两个电机角速度（shaft_velocity）,单位：弧度 / 秒（rad/s）
  LQR_angle = (float)mpu6050.getAngleY(); // mpu6050 pitch 角度，单位：度（°）
  
  LQR_gyro = (float)mpu6050.getGyroY(); // pitch Y轴角速度,单位：度 / 秒（°/s）

  angle_control = pid_pitch(LQR_angle - pitch_zeropoint) + pitch_adjust; //  
  
  gyro_control = pid_gyro(LQR_gyro);

  // 前进后退跳跃的系数都不一样
  float speed_target_coeff = 0.1; 
  if( jump_flag ){ // 跳跃
    speed_target_coeff = 0.1;
  }else if(wrobot.joyy > 0 ){ // 前进
    speed_target_coeff = 0.18;
  }else if(wrobot.joyy < 0){ // 后退 
    speed_target_coeff = 0.11;
  }else{
    speed_target_coeff = 0.1;
  }
 
  const float desiredSpeed = speed_target_coeff * lpf_joyy(wrobot.joyy);
  desired_wheel_speed = desiredSpeed;
  speed_control = pid_speed(LQR_speed - desiredSpeed);

  // 检测轮子差速，判断轮子是否离地
  unsigned long current_time = millis();
  if (current_time - last_speed_record_time >= SPEED_RECORD_INTERVAL) {
    robot_speed_diff = LQR_speed - last_lqr_speed;

    if(robot_speed_diff > 18.0) // 轮子离地
    {
      // wheel_ground_flag = 0; // 轮子离地标记
      //  Serial.println("TAKE OFF");
      // Serial.print(wheel_ground_flag);
      // Serial.print(",robot_speed_diff:");
      // Serial.println(robot_speed_diff);
      // Serial.print(",jump_flag:");
      // Serial.println(jump_flag); // 100 左右
    }
    if( robot_speed_diff < -9.0) // 轮子着地
    {
      // wheel_ground_flag = 1; // 轮子着地标记
      // Serial.println("LANDING");
      // Serial.print(",robot_speed_diff:");
      // Serial.println(robot_speed_diff);
      // Serial.print(",jump_flag:");
      // Serial.println(jump_flag); // 120左右
      if( jump_flag ){ // 落地点作为新的位移零点
         resetZeroPoint(); 
      }
      if( jump_flag == 0){
        XboxKeyVibration();  // 大减速运动状态手柄震动
      }
    }
    last_lqr_speed = LQR_speed;  // 每隔100ms更新一次历史转速
    last_speed_record_time = current_time;  // 更新记录时间
  }
   
  if (robot_enabled && !sitting_down && !stand_up_count && !is_falling &&
      !jump_flag && !jump_pre_flag && !wrobot.jump && !obstacle_enconter_count &&
      !obstacle_btn_down) {
    LQR_u = balance.update(current_time, wrobot.joyy != 0, wrobot.joyx != 0,
                           LQR_angle - pitch_zeropoint, LQR_gyro, LQR_distance, LQR_speed,
                           desiredSpeed, leg_height_base, pid_pitch.P, pid_gyro.P,
                           wrobot.height < 50 ? 0.8f : (wrobot.height < 64 ? 0.6f : 0.5f),
                           pid_distance.P) + pitch_adjust;
    return true;
  }
  balance.interrupt();
  // 重置位移零点和积分情形
  // 1.判断摇杆是否没有前后左右运动指令
  if ((wrobot.joyx_last != 0 && wrobot.joyx == 0) || (wrobot.joyy_last != 0 && wrobot.joyy == 0)) 
  {
    resetZeroPoint(); 
  }
  
  // 2. 运动中实时重置位移零点和积分情形
  if (abs(robot_speed_diff) > 10 || (abs(LQR_speed) > 15) // 这两种是启动后自平衡，速度较快
     || wrobot.joyy != 0 || sitting_down ) 
  {
       resetZeroPoint(); 
  }

  distance_control = pid_distance(LQR_distance - distance_zeropoint);

  // 计算 LQR_u
  // 必须是在跳跃时jump_flag > 0，LQR_u= 角度控制量 + 角速度控制量
  if ((jump_flag > 0 and jump_flag < 120)) // jump_flag：100离地 120着地
  {        
    LQR_u = angle_control + gyro_control;  // 角度控制量 + 角速度控制，位移和速度控制分量被忽略
  }
  else // 当轮部未离地时，LQR_u：4个参数
  {
    // 当轮部未离地时，LQR_u =角度控制量+角速度控制量+位移控制量+速度控制量
    LQR_u = angle_control + gyro_control + distance_control + speed_control;
  }

  // 小车没有控制的时候自稳定状态
  // 控制量lqr_u<5V，前进后退控制量很小， 遥控器无信号输入joyy=0，轮部位移控制正常介入distance_control<4，不处于跳跃后的恢复时期jump_flag=0,以及不是坐下状态
  if (abs(LQR_u) < 5 && wrobot.joyy == 0 && abs(distance_control) < 4 && (jump_flag == 0)) //  && !sitting_down
  {
    LQR_u = pid_lqr_u(LQR_u); // 小转矩非线性补偿
    pitch_zeropoint -= pid_zeropoint(lpf_zeropoint(distance_control)); // 重心自适应
  }
  else
  {
    pid_lqr_u.error_prev = 0; // 输出积分清零
  }

  if(jump_flag){
    pid_speed.P = 0.5;
  } if (wrobot.height < 50){
    pid_speed.P = 0.8;
  }else if (wrobot.height < 64){
    pid_speed.P = 0.6;
  }else{
    pid_speed.P = 0.5;
  }
  return false;
}

// 腿部动作控制（舵机）
void leg_loop()
{
  // 如果坐下就不控制腿部
  if(sitting_down 
    || jump_flag || jump_pre_flag 
    || left_jump_flag || right_jump_flag || forward_jump_flag || back_jump_flag || place_jump_flag
    || obstacle_enconter_count
  ){ 
      return; // 跳过后续leg高度计算
  }

  // 1. 获取并处理MPU6050 Z轴加速度
  float z_accel = mpu6050.getAccZ(); // 1.1~1.2左右

  // Serial.print("z_accel:");
  // Serial.println(z_accel);

  // 2 触发重力感应-向下
  if (!fallRecoveryLocked() && z_accel > zaccel_threshold && !is_falling
    && stand_up_count == 0
    && roll_adjust == original_roll_adjust
    && leg_height_base == original_leg_height_base
    && !obstacle_btn_down
    && !obstacle_enconter_count 
    && (millis() - last_falling_trigger_time > FALLING_COOLDOWN) // 核心：5秒冷却
  ) {
    is_falling = true;
    last_falling_trigger_time = millis(); // 更新触发时间戳
    // 腿部收缩
    ACC[0] = ACC[1] = 250;
    Speed[0] = Speed[1] = 1000;
    Position[0] = SERVO0_MIN + 150;
    Position[1] = SERVO1_MIN - 150;
    sms_sts.SyncWritePosEx(ID, 2, Position, Speed, ACC);
    resetZeroPoint();
    return; // 跳过后续正常高度计算
  }

  //  下坠重力感应后舵机结束判断与恢复逻辑
  if (fallRecoveryLocked()) return;

  if (is_falling) {
    if (!sms_sts.ReadMove(ID[0]) && !sms_sts.ReadMove(ID[1])) {
      is_falling = false;
    }else{
       return;
    }
  }

  // 机身大角度倒地时，强制腿部收缩
  if (abs(LQR_angle) > 25.0f) 
  {
    // 默认舵机速度和加速度
    ACC[0] = SERVO0_ACC;
    ACC[1] = SERVO1_ACC;
    Speed[0] = SERVO0_SPEED;
    Speed[1] = SERVO1_SPEED;
    Position[0] = SERVO0_MIN;
    Position[1] = SERVO1_MIN;
    sms_sts.SyncWritePosEx(ID, 2, Position, Speed, ACC);
    return; // 跳过后续leg高度计算
  }

   // 正常腿部高度计算
  ACC[0] = wrobot.acc0;    // 强转为byte（舵机库要求）
  ACC[1] = wrobot.acc1;
  Speed[0] = wrobot.speed0; // 强转为u16（舵机库要求）
  Speed[1] = wrobot.speed1;

  float roll_angle = (float)mpu6050.getAngleX() + roll_adjust; // 加上roll角度偏差
  leg_position_add = pid_roll_angle(lpf_roll(roll_angle));

  // wrobot.height 是實際伸腿目標；leg_height_base 是相對基準，兩者不可互相抵消。
  left_height = wrobot.height;
  right_height = wrobot.height;
  LegHeightDiff = 0; // 初始化 roll 角度补偿值

  // 智能计算左右脚高度差， 如果同时有转向和前后指令 ，自动计算腿部高度补偿
    if (abs(wrobot.joyx) > 10 && abs(wrobot.joyy) > 10) 
    {
      LegHeightDiff = map(abs(wrobot.joyy), 0, 100, 0, 10); 
      leg_position_add = 0; // 不需要两个脚一样高
    }
    if (wrobot.joyx > 10  && abs(wrobot.joyy) > 10) 
    {
      // 左脚抬高
      left_height = wrobot.height + LegHeightDiff;
      // Serial.print("左脚抬高");
    } 
    else if (wrobot.joyx < -10  && abs(wrobot.joyy) > 10) 
    {
      // 右脚抬高
      right_height = wrobot.height + LegHeightDiff;
      // Serial.print("右脚抬高");
    } 

  // 移動補償可能把單側腿高推到手動控制範圍之外；限制實際腿高命令。
  left_height = constrain(left_height, 5.0f, 45.0f);
  right_height = constrain(right_height, 5.0f, 45.0f);
  
  // 根据新的高度计算舵机位置
  // id[0] 正面看右手，id[1] 正面看左手
  // 2047是舵机中间位置，8.4是系数，32是默认高度，最高80，最低32
  // const int LEG_HEIGHT_BASE   这值越小，机身越高，实测范围 0（最高），52（最低）
  Position[0] = 2047 + 8.4f * (left_height - leg_height_base) - leg_position_add;
  Position[1] = 2047 - 8.4f * (right_height - leg_height_base) - leg_position_add;

  // 舵机1：限制在 SERVO0_MIN（下限）~ SERVO0_MAX（上限），和原逻辑一致
  Position[0] = constrain(Position[0], SERVO0_MIN, SERVO0_MAX);
  // 舵机2：限制在 SERVO1_MAX（下限）~ SERVO1_MIN（上限），交换参数顺序适配反向范围
  Position[1] = constrain(Position[1], SERVO1_MAX, SERVO1_MIN);
  
  sms_sts.SyncWritePosEx(ID, 2, Position, Speed, ACC);

}

// 收缩小腿蓄能
void jump_charge() // 腿部弯曲（蓄能）
{
    ACC[0] = 250;
    ACC[1] = 250;
    Speed[0] = 450;
    Speed[1] = 450;
    Position[0] = (SERVO0_MIN  + 80); // 不能是SERVO1_MIN值，防止腿部碰撞
    Position[1] = (SERVO1_MIN  - 80); 
    sms_sts.SyncWritePosEx(ID, 2, Position, Speed, ACC);
}

// 跳跃控制
void jump_loop()
{ 

  if ((wrobot.jump == 1) && (jump_pre_flag == 0))
  {
    consolePoseSet = false;
    resetManualPose();
    jump_charge();
    monitorJumpEvents |= static_cast<uint8_t>(JumpEvent::Charge);
    jump_pre_flag =  1;
  }

  if( abs(LQR_angle) > 20.0f && jump_pre_flag ==  1){ // 车身没有平稳，不能跳跃
    monitorJumpEvents |= static_cast<uint8_t>(JumpEvent::Cancel);
    wrobot.jump = 0;
    jump_pre_flag = 0; // 重置跳跃准备标志
    jump_flag = 0; // 跳跃过程结束
    left_jump_flag = 0;
    right_jump_flag = 0;
    forward_jump_flag = 0;
    place_jump_flag = 0;
    back_jump_flag = 0;
    startLEDBlink(CRGB::Yellow, 100,  2 );
    return; // 跳过后续leg高度计算
  }

  if(jump_pre_flag > 0 ){
    jump_pre_flag ++;
  }
  // 给jump_pre_flag一点余量，确保收缩小腿蓄能已经结束，且舵机停止运动了
  if(jump_pre_flag > 20  && !sms_sts.ReadMove(ID[0]) && !sms_sts.ReadMove(ID[1])){ 
      
    // 前后左右跳跃配合loop函数中脉冲
      if( left_jump_flag ){ 
        left_jump_flag ++ ;
        
        if( left_jump_flag > 20 ){ 
          left_jump_flag = 0;
        }

      }else if( right_jump_flag ){
        right_jump_flag ++ ;
        
        if( right_jump_flag > 20 ){
          right_jump_flag = 0;
        }

      }else if( forward_jump_flag ){
        forward_jump_flag ++ ;
        
        if(forward_jump_flag > 20){ // 向前跳跃只有20个脉冲
          forward_jump_flag = 0;
        }

      }else if( back_jump_flag ){
        back_jump_flag ++ ;
        
        if(back_jump_flag > 15){
          back_jump_flag = 0;
        }
      
      }else if( place_jump_flag ){ // 原地跳跃
        place_jump_flag ++ ;
        
        if(place_jump_flag > 20){
          place_jump_flag = 0;
        }


      }else{ // 跳跃开始

        monitorJumpEvents |= static_cast<uint8_t>(JumpEvent::Extend);
        jump_flag = 1;
        jump_pre_flag = 0; 

        ACC[0] = 0;
        ACC[1] = 0;
        Speed[0] = 0;
        Speed[1] = 0;
        Position[0] = SERVO0_MAX + 20; // 极限距离
        Position[1] = SERVO1_MAX - 20;
        sms_sts.SyncWritePosEx(ID, 2, Position, Speed, ACC);
      }

  }

  if (jump_flag > 0) // 跳跃计数;
  {
    jump_flag ++;
  }

   // 跳跃中，腿部缩起来
  if( (jump_flag > 30) && (jump_flag < 35) )
  {
    if (jump_flag == 31) monitorJumpEvents |= static_cast<uint8_t>(JumpEvent::Retract);
    ACC[0] = 0;
    ACC[1] = 0;
    Speed[0] = 0;
    Speed[1] = 0;
    Position[0] = (SERVO0_MIN  + 80); // 100 约等于食指宽度
    Position[1] = (SERVO1_MIN  - 80); 
    sms_sts.SyncWritePosEx(ID, 2, Position, Speed, ACC);
  }

  // 轮子着地
  // if (jump_flag > 200) //  2000=6s ,1s=2000/6=333.33
  if (jump_flag > 150) //  2000=6s ,1s=2000/6=333.33
  {
    monitorJumpEvents |= static_cast<uint8_t>(JumpEvent::Complete);
    jump_flag = 0; // 跳跃过程结束
  }

}

// yaw轴转向控制 （转向控制）
void yaw_loop()
{
  // 跳跃中，YAW_output 设为0，避免干扰左右旋转
  if(jump_flag) 
  {
    YAW_output = 0;
    return;
  }

 // 1. 根据abs(wrobot.joyx)，动态设置yaw_target系数0.1~1
  float coeff = map( abs(wrobot.joyx), 0, 100, 10, 100) / 100.0f; 
  coeff = constrain(coeff, 0.1f, 1.0f); 
  float yaw_target = wrobot.joyx * coeff; 

  // 2. 根据abs(wrobot.joyx)，提高PID响应，临时放大系数
  float yaw_angle_fator = 1.0f;
  if( wrobot.joyy == 0 && abs(wrobot.joyx) > 10){ // 原地打转
    yaw_angle_fator = map( abs(wrobot.joyx), 0, 100, 1.0, 2.0); 
    // 根据转向速度，智能计算wrobot.height 
    // abs(wrobot.joyx) 范围0到100，默认0，输出范围20-50,默认 30
    // 反向映射：绝对值30→60，绝对值100→0（线性过渡）
    wrobot.height = map(abs(wrobot.joyx), 0, 100, 50, 30);
    // 强制约束输出在0~60范围内（防止异常值）
    wrobot.height = constrain(wrobot.height, 30, 50);
    // 使用低波过滤器，平滑数据
    wrobot.height = lpf_height(wrobot.height);
    
    // 增加rgb效果
    startLEDBlink(CRGB::Red, 200, 1);
  }

  float yaw_angle_control = pid_yaw_angle(yaw_target) * yaw_angle_fator; 
  
  // 限制yaw_angle_control上限，避免超压（按电机7.4V反推，设为12较合适）
  yaw_angle_control = constrain(yaw_angle_control, -12.0f, 12.0f);


  YAW_gyro = (float)mpu6050.getGyroZ(); // 左右偏航角速度，用于纠正小车前后走直线时的角度偏差 
  float yaw_gyro_control = pid_yaw_gyro(YAW_gyro);
  
  YAW_output = yaw_angle_control + yaw_gyro_control;



}

// 重置距离零点
void resetZeroPoint() {
  balance.interrupt();
  distance_zeropoint =  LQR_distance;
  pid_lqr_u.error_prev = 0;
  pid_super_balance.error_prev = 0.0f; // 重置积分项
  pitch_adjust = 0.0f;
}

/*========================================
 * xbox 手柄控制
 * ========================================*/
void processControllerData(const XboxControllerNotificationParser& remoteData) {

// String str = String(xboxController.xboxNotif.btnY) + "," + // Y键
//             String(xboxController.xboxNotif.btnX) + "," + // X键
//             String(xboxController.xboxNotif.btnB) + "," + // B键
//             String(xboxController.xboxNotif.btnA) + "," + // A键
//             String(xboxController.xboxNotif.btnRB) + "," + // 右肩键
//             String(xboxController.xboxNotif.btnSelect) + "," + // 中间十字 左键 试图键
//             String(xboxController.xboxNotif.btnStart) + "," + // 中间十字 右键 菜单键
//             String(xboxController.xboxNotif.btnXbox) + "," + // 中间十字 上键 home键
//             String(xboxController.xboxNotif.btnShare) + "," + // 中间十字 下键 截图键
//             String(xboxController.xboxNotif.btnLS) + "," + // 左摇杆键
//             String(xboxController.xboxNotif.btnRS) + "," + // 右摇杆键
//             String(xboxController.xboxNotif.btnDirUp) + "," + // 上键
//             String(xboxController.xboxNotif.btnDirRight) + "," + // 右键
//             String(xboxController.xboxNotif.btnDirDown) + "," + // 下键
//             String(xboxController.xboxNotif.btnDirLeft) + "," + // 左键
//             String(xboxController.xboxNotif.joyLHori) + "," + // 左摇杆 水平轴 （左-右 0 -65535）
//             String(xboxController.xboxNotif.joyLVert) + "," + // 左摇杆 垂直轴 （上-下 0 -65535）
//             String(xboxController.xboxNotif.joyRHori) + "," + // 右摇杆 水平轴 （左-右 0 -65535）
//             String(xboxController.xboxNotif.joyRVert) + "," + // 右摇杆 垂直轴 （上-下 0 -65535）
//             String(xboxController.xboxNotif.trigLT) + "," + // 左扳机键 （松开- 按下 0 -1023）
//             String(xboxController.xboxNotif.trigRT) ; // 右扳机键 （松开- 按下 0 -1023）
//   Serial.println(str);

  const bool canSelectBalance = robot_enabled || sitting_down;
  if (canSelectBalance && remoteData.btnX && !last_btnX) balance.requested = 'X';
  last_btnX = remoteData.btnX;
  if (canSelectBalance && remoteData.btnY && !last_btnY) balance.requested = 'Y';
  last_btnY = remoteData.btnY;
  if (canSelectBalance && remoteData.btnB && !last_btnB) balance.requested = 'B';
  last_btnB = remoteData.btnB;
  if (canSelectBalance && remoteData.btnA && !last_btnA) balance.requested = 'A';
  last_btnA = remoteData.btnA;
  if (!robot_enabled && sitting_down && balance.requested != balance.mode) {
    balance.mode = balance.requested;
    balance.interrupt();
  }

  const bool trigRT_pressed = remoteData.btnLS && remoteData.trigRT >= 128;
  const bool trigRT_started = trigRT_pressed && !last_trigRT_pressed;
  if (remoteData.btnLS && remoteData.trigRT > 0) consoleLsUsedWithRt = true;
  const bool restorePose = consoleLsWasPressed && !remoteData.btnLS && !consoleLsUsedWithRt;
  consoleLsWasPressed = remoteData.btnLS;
  if (!remoteData.btnLS) consoleLsUsedWithRt = false;
  last_trigRT_pressed = trigRT_pressed;
  if (remoteData.trigRT == 0) consoleTriggerConsumed = false;
  const bool rbPressed = remoteData.btnRB && !last_btnRB;
  last_btnRB = remoteData.btnRB;
  const bool requestSit = robot_enabled && rbCanSit && rbPressed && !fallRecoveryLocked();
  if (actionConsole && (trigRT_started || requestSit)) {
    if (trigRT_started) consoleTriggerConsumed = true;
    actionConsole = false;
    stopConsoleMotion();
    setActionConsoleState(false, false);
    if (!requestSit) return;
  }
  if (actionConsole || (consoleTriggerConsumed && !requestSit)) return;
  if (isExecutingAction) return;

  if (requestSit) {
    resetManualPose();
    robot_enabled = false;
    sitting_down = 1;
    stand_up_count = 0;
  } else if (!robot_enabled && rbPressed) {
    pendingTorqueRelease = 0;
    const bool leftEnabled = sms_sts.EnableTorque(ID[0], 1) && !sms_sts.Error;
    const bool rightEnabled = sms_sts.EnableTorque(ID[1], 1) && !sms_sts.Error;
    if (!leftEnabled || !rightEnabled) {
      sitting_down = 1;  // Reissue the seated goal before another release attempt.
      return;
    }
    resetManualPose();
    robot_enabled = true;
    sitting_down = 0;
    stand_up_count = 1;
  }

  // 修改后代码（保留摇杆指令，仅禁止起升/跳跃）
  if (!robot_enabled || sitting_down) {
    wrobot.jump = 0; // 禁止跳跃
    wrobot.roll = 0; // 禁止左右摇摆（起升相关）
    wrobot.height = 0; // 禁止高度调整（起升相关）
  }

  // 跳跃状态不接受指令
  if( jump_flag > 0){
    wrobot.jump = 0; // 强制设为“不跳跃”
    wrobot.joyx = 0; // 清空左右转向指令
    wrobot.joyy = 0; // 清空前后移动指令
    wrobot.roll = 0; // 清空左右摇摆指令
    return;
  }

    // 前後移動固定使用左搖桿 Y 軸
    int convertedDriveY = constrain(
      map(remoteData.joyLVert, 0, 65535, 100, -100),  // 原始0~65535，目標100~-100
      -100, 100
    );
    if(abs(convertedDriveY) > deadZone) {    // 前后运动 -100 到 100
      wrobot.joyy = convertedDriveY;
    }else{
      wrobot.joyy = 0;
    } 

    // 左右轉向固定使用左搖桿 X 軸
    convertedJ1PotX = constrain(
      map(remoteData.joyLHori, 0, 65535, -100, 100),
      -100, 100
    );
    if(abs(convertedJ1PotX) > deadZone
        && ( (last_convertedJ1PotX > 0 && convertedJ1PotX >= last_convertedJ1PotX)
            || (last_convertedJ1PotX < 0 && convertedJ1PotX <= last_convertedJ1PotX)
        )) {
      wrobot.joyx = convertedJ1PotX;
    } else {
      wrobot.joyx = 0;
    }

    last_convertedJ1PotX = convertedJ1PotX;

   
    // 智能计算wrobot.height ，根据前后速度，
    // convertedDriveY 范围-100到100，默认0，输出范围30（最矮）-50（最高）, 默认 50
    // wrobot.height 0 最矮，50最高
    wrobot.height = map( abs(convertedDriveY), 0, 100, 50, 30);
    wrobot.height = constrain(wrobot.height, 30, 50);
    wrobot.height = lpf_height(wrobot.height);

    if (restorePose) {
      pitch_zeropoint = original_pitch_zeropoint;
      pitch_adjust = 0.0f;
    }

    //  右扳机 高度向下 ：原始0-1023
    // leg_height_base = constrain(
    //     map(remoteData.trigRT, 0, 1023, 20, 60), // 原始范围0-1023，默认0，所以leg_height_base=20
    //     20, 60
    //   );

  // 左扳机 rgb led 上键 闪烁6次：红红黄黄绿绿
  if(remoteData.trigLT && !isBlinking){
     startColorSequenceBlink();
  }

  // 跳跃 右摇杆按键
  const bool fallRbPressed = remoteData.btnRB && !lastFallRbPressed;
  lastFallRbPressed = remoteData.btnRB;
  if (fallRecoveryPhase == FallRecoveryPhase::WaitingForUser && fallRbPressed &&
      wasConnected && !xboxController.isWaitingForFirstNotification()) {
    pendingTorqueRelease = 0;
    const bool leftEnabled = sms_sts.EnableTorque(ID[0], 1) && !sms_sts.Error;
    const bool rightEnabled = sms_sts.EnableTorque(ID[1], 1) && !sms_sts.Error;
    if (!leftEnabled || !rightEnabled) return;
    resetManualPose();
    robot_enabled = true;
    sitting_down = 0;
    stand_up_count = 1;
    fallRecoveryPhase = FallRecoveryPhase::Normal;
    fallConfirmedSinceMs = 0;
    fallRecoveryResetCounter = 0;
    motor1.target = motor2.target = 0;
    return;
  }
  if (fallRecoveryLocked()) {
    wrobot.joyx = wrobot.joyy = wrobot.jump = wrobot.roll = wrobot.height = 0;
    last_btnRS = remoteData.btnRS;
    return;
  }

  if (remoteData.btnRS && !last_btnRS  && robot_enabled) { // 1=true，0=false
    wrobot.jump = 1; // 跳跃
    place_jump_flag = 1; // 跳跃
  }else{
    wrobot.jump = 0; // 不跳跃
  }
  last_btnRS = remoteData.btnRS; 




  if (trigRT_started && robot_enabled && !sitting_down && !stand_up_count &&
      !isExecutingAction && !obstacle_mode && !obstacle_enconter_count && !super_balance_mode && !is_falling && !jump_pre_flag &&
      !jump_flag && !wrobot.jump && abs(LQR_angle) < 10.0f && abs(LQR_speed) < 0.5f &&
      abs(convertedDriveY) <= deadZone &&
      abs(convertedJ1PotX) <= deadZone) {
    consoleTriggerConsumed = true;
    actionConsole = true;
    return;
  }

  // 跳跃 右摇杆按键

  // Reserve the LS+RT chord for the web console, including before the RT threshold.
  if (remoteData.btnLS && remoteData.trigRT > 0 && !obstacle_mode) return;

  // trigRT 根据扳机键按压力度调整振动力度
  if (xboxController.xboxNotif.trigRT > 0) {
      XboxtrigRTVibration();
  }

  // 需要再按一次进入越障模式
  if(!obstacle_mode && last_trigRT == 0 && xboxController.xboxNotif.trigRT > 0 && robot_enabled){
    obstacle_mode = true; // 可以进入越障模式
  }
  // 进入越障模式
  trigRT = xboxController.xboxNotif.trigRT;
  if (trigRT > 0 && obstacle_mode && robot_enabled) {
    obstacle_btn_down++;
    wrobot.joyy = 20;
  }
    // 越障模式进入过程取消
  if (trigRT == 0 && last_trigRT > 0) {
    obstacle_cancel(); 
    setLEDColor(CRGB::Black);
  }
  last_trigRT = trigRT;

  // btnShare 晃头，点头
  if (remoteData.btnShare && !last_btnShare && robot_enabled && !isExecutingAction) {
    isExecutingAction = true;          // 标记开始执行动作
    currentAction = &action_say_hello; // 指定执行的动作
    stepStartTime = millis();          // 记录第一步开始时间
    currentStepIndex = 0;              // 从第一步开始
  }
  last_btnShare = remoteData.btnShare; // 更新btnY的上一次状态

  last_btnSelect = remoteData.btnSelect;


  // 舵机中位校准 中间十字左右键同时按下
  if (calibrationOfs_flag == 0 && remoteData.btnSelect && last_btnSelect && remoteData.btnStart && last_btnStart) { 
      calibrationOfs_flag =1;
      sms_sts.CalibrationOfs(ID[0]);
      sms_sts.CalibrationOfs(ID[1]);
      XboxKeyVibration(100,2000); // 震动
      Serial.println("CalibrationOfs");
  }
  if(calibrationOfs_flag > 0){
     calibrationOfs_flag ++;;
  }
  if(calibrationOfs_flag > 500){
    calibrationOfs_flag =0;
  }

  last_btnSelect = remoteData.btnSelect;
  last_btnStart = remoteData.btnStart;
}

// 执行连续动作的函数
void stopConsoleMotion() {
  consoleStepActive = false;
  consolePoseSet = false;
  consoleJumpSelected = false;
  if (consoleJumpActive && (jump_pre_flag || jump_flag)) {
    jump_pre_flag = jump_flag = 0;
    monitorJumpEvents |= static_cast<uint8_t>(JumpEvent::Cancel);
  }
  consoleJumpActive = false;
  wrobot.joyx = wrobot.joyy = wrobot.jump = 0;
  applyManualPose();
  wrobot.acc0 = SERVO0_ACC;
  wrobot.acc1 = SERVO1_ACC;
  wrobot.speed0 = SERVO0_SPEED;
  wrobot.speed1 = SERVO1_SPEED;
  resetZeroPoint();
}

void updateActionConsole() {
  if (!actionConsole) return;

  const float pitch = mpu6050.getAngleY();
  if (!wasConnected || !robot_enabled || sitting_down || is_falling ||
      !isfinite(pitch) || abs(pitch) >= 20.0f) {
    actionConsole = false;
    stopConsoleMotion();
    setActionConsoleState(false, false);
    return;
  }

  wrobot.jump = 0;
  const uint32_t now = millis();
  if (consoleJumpActive && (!jump_pre_flag && !jump_flag)) consoleJumpActive = false;
  if (takeConsoleStop() || (consoleJumpActive && now - consoleJumpStarted >= 3000)) {
    stopConsoleMotion();
    setActionConsoleState(true, false);
    return;
  }

  ActionStep next;
  if (takeConsoleStep(next)) {
    if (next.jump && !consoleJumpSelected && !consoleJumpActive &&
        abs(pitch) < 10.0f && abs(LQR_speed) < 0.5f) {
      wrobot.jump = 1;
      consoleJumpActive = true;
      consoleJumpStarted = now;
    }
    consoleJumpSelected = next.jump != 0;
    consoleStep = next;
    consoleStepStarted = now;
    consoleStepActive = true;
    consolePoseSet = true;
  }

  const uint32_t elapsed = now - consoleStepStarted;
  if (consoleStepActive && elapsed >= consoleStep.stepDuration + consoleStep.pauseDuration) {
    consoleStepActive = false;
    resetZeroPoint();
  }

  // Time out wheel motion independently of the Console's posture target.
  const bool moving = consoleStepActive && elapsed < consoleStep.stepDuration && !consoleJumpActive;
  wrobot.joyx = moving ? consoleStep.joyx : 0;
  wrobot.joyy = moving ? consoleStep.joyy : 0;
  if (consolePoseSet) {
    wrobot.height = 50;
    roll_adjust = consoleStep.roll_adjust;
    leg_height_base = consoleStep.leg_height_base;
  }
  wrobot.acc0 = consoleStepActive && consoleStep.acc0 >= 0 ? consoleStep.acc0 : SERVO0_ACC;
  wrobot.acc1 = consoleStepActive && consoleStep.acc1 >= 0 ? consoleStep.acc1 : SERVO1_ACC;
  wrobot.speed0 = consoleStepActive && consoleStep.speed0 >= 0 ? consoleStep.speed0 : SERVO0_SPEED;
  wrobot.speed1 = consoleStepActive && consoleStep.speed1 >= 0 ? consoleStep.speed1 : SERVO1_SPEED;
  setActionConsoleState(true, consoleStepActive || consoleJumpActive);
}

void runActionSequence() {
  // 若未执行动作或动作指针为空，直接返回
  if (!isExecutingAction || currentAction == NULL) {
    return;
  }

  // 获取当前时间
  unsigned long currentTime = millis();
  
  // --------------- 停顿逻辑处理 ---------------
  if (isPausing) {
    // 停顿期间不更新任何控制参数（保持上一步状态）
    unsigned long pauseElapsed = currentTime - pauseStartTime;
    
    // 停顿时间结束，切换到下一步
    if (pauseElapsed >= currentPauseDuration) {
      isPausing = false;
      currentStepIndex++;
      stepStartTime = currentTime; // 记录新步骤开始时间
      // Serial.print("停顿结束，切换到步骤：");
      // Serial.println(currentStepIndex);
    }
    return; // 停顿期间直接返回，不执行后续逻辑
  }

  // --------------- 正常步骤执行逻辑 ---------------
  unsigned long elapsedTime = currentTime - stepStartTime;
  ActionStep currentStep = currentAction->steps[currentStepIndex];

  // 检查当前步骤是否为结束标记
  if (currentStep.stepDuration == 0) {
    isExecutingAction = false;
    currentStepIndex = 0;
    currentAction = NULL;
    // 重置参数
    wrobot.joyx = 0;
    wrobot.joyy = 0;
    wrobot.jump = 0;
    applyManualPose();
    wrobot.acc0 = SERVO0_ACC;   // 恢复默认加速度
    wrobot.acc1 = SERVO1_ACC;
    wrobot.speed0 = SERVO0_SPEED; // 恢复默认速度
    wrobot.speed1 = SERVO1_SPEED;
    return;
  }

  // 更新当前步骤的控制参数
  wrobot.joyx = currentStep.joyx;
  wrobot.joyy = currentStep.joyy;
  wrobot.jump = currentStep.jump;
  roll_adjust = currentStep.roll_adjust;
  leg_height_base = currentStep.leg_height_base;

   // 舵机参数同步：动作集定义了则覆盖，未定义则保持wrobot的默认值（全局常量）
  wrobot.acc0 = (currentStep.acc0 != -1) ? currentStep.acc0 : SERVO0_ACC;
  wrobot.acc1 = (currentStep.acc1 != -1) ? currentStep.acc1 : SERVO1_ACC;
  wrobot.speed0 = (currentStep.speed0 != -1) ? currentStep.speed0 : SERVO0_SPEED;
  wrobot.speed1 = (currentStep.speed1 != -1) ? currentStep.speed1 : SERVO1_SPEED;

  if (elapsedTime >= currentStep.stepDuration) {
    // 若设置了停顿时间，进入停顿状态
    if (currentStep.pauseDuration > 0) {
      isPausing = true;
      currentPauseDuration = currentStep.pauseDuration; // 记录当前需要停顿的时间
      pauseStartTime = currentTime;
    } else {
      // 无停顿，直接切换到下一步
      currentStepIndex++;
      stepStartTime = currentTime;
    }
  }
}

// 退出超级平衡模式
void cancel_super_mode(){
  zaccel_threshold = normal_zaccel_threshold;
  setLEDColor(CRGB::Black);
  resetZeroPoint(); 
}

// 障碍检测
void obstacle_detect() {

  // 自动越障前进模式下,持续300次循环，防止刚启动由于惯性无法立即向前
  if(!obstacle_btn_down){
    return;
  }

  // 越障高度检测
  // if( trigRT > 0 && trigRT < 400 ){ // 蓝灯，最低障碍
  //   obstacle_level = "low";
  //   setLEDColor(CRGB::Blue);
  //   obstacle_pitch = low_obstacle_pitch;
  //   servo_up_height = low_servo_up_height;
  //   servo_down_height = low_servo_down_height;
  //   motor_target = low_motor_target;
    
  // }else 
  if( trigRT >= 900  ){ // 红灯，最高障碍
    obstacle_level = "high";
    setLEDColor(CRGB::Red);
    obstacle_pitch = high_obstacle_pitch;
    servo_up_height = high_servo_up_height;
    servo_down_height = high_servo_down_height;
    motor_target = high_motor_target;
    

  }else{ // 黄灯，中度障碍
    obstacle_level = "mid";
    setLEDColor(CRGB::Yellow);
    obstacle_pitch = mid_obstacle_pitch;
    servo_up_height = mid_servo_up_height;
    servo_down_height = mid_servo_down_height; 
    motor_target = mid_motor_target;
  }

  // 使其向前倾斜，防止向后倒
  pitch_adjust = -2.0f;

  // 检测速度停滞
  if ( obstacle_btn_down > 300 
    && obstacle_enconter_count == 0
    && LQR_speed > 0.0f && LQR_speed < 0.1f
      && robot_enabled && !sitting_down && !jump_flag 
  ){
      obstacle_enconter_count = 1;
  }
}

// 磕头越障
void obstacle_loop()
{
  if(obstacle_enconter_count == 0){
    return;
  }

  obstacle_enconter_count++;

  if(obstacle_pitch_adjust_count > 0){
    obstacle_pitch_adjust_count++;
    pitch_adjust -=5.0f;
  }

  if(obstacle_motor_go_count > 0){
    obstacle_motor_go_count++;
  }

  // 向前倾斜
  if (obstacle_status == "" && obstacle_enconter_count == 5){
    obstacle_status = "pitch_adjust";
    obstacle_pitch_adjust_count = 1;

    // 如果扳机键按到底，伸长腿
    if (obstacle_pitch_adjust_count == 1 &&  obstacle_level == "high" ){
      ACC[0] = ACC[1] = 150;
      Speed[0] = Speed[1] = 700;
      Position[0] = (SERVO0_MIN + servo_up_height); // MAX=390
      Position[1] = (SERVO1_MIN - servo_up_height); 
      sms_sts.SyncWritePosEx(ID, 2, Position, Speed, ACC);
      startLEDBlink(CRGB::Yellow, 100,  1 );
    }
  }
   
  // motor_go:向前滚动 + 舵机收缩(shrink)
   if( obstacle_status == "pitch_adjust_over" && !sms_sts.ReadMove(ID[0]) && !sms_sts.ReadMove(ID[1]) ){
      obstacle_status = "motor_go";
      obstacle_pitch_adjust_count = 0;
      obstacle_motor_go_count = 1;
      pitch_adjust = 0.0f;

      // 收缩腿
      if(obstacle_motor_go_count == 1){
        ACC[0] = ACC[1] = 250;
        Speed[0] = Speed[1] = 2500;
        Position[0] = (SERVO0_MIN + servo_down_height);
        Position[1] = (SERVO1_MIN - servo_down_height); 
        sms_sts.SyncWritePosEx(ID, 2, Position, Speed, ACC);
      }
  }

  // 舵机收缩完毕
  if((
      obstacle_status == "motor_go" &&  obstacle_motor_go_count > 10 
      && !sms_sts.ReadMove(ID[0]) && !sms_sts.ReadMove(ID[1])
    ) || obstacle_status == "obstacle_failed"){ 
    
    obstacle_cancel();
    resetZeroPoint();   
   
    startLEDBlink(CRGB::Green, 100,  2 );
  }
}


void obstacle_cancel()
{
    obstacle_btn_down = 0;
    obstacle_status = "";
    
    obstacle_enconter_count = 0;

    obstacle_motor_go_count = 0;

    obstacle_pitch_adjust_count = 0;

    pitch_adjust = 0.0f; //负数前倾，正数后倾
    obstacle_mode = false; // 跳出越障模式
}
