#ifndef RobotActions_h
#define RobotActions_h

#include <Arduino.h>

#include "ActionStep.h"

// 结束标记  后4个舵机参数，使用默认值-1
const ActionStep END_MARKER = {0, 0, 0, 0, 0, 0, 0, -1, -1, -1, -1};

// 连续动作指令集结构体
typedef struct {
  String actionName;   // 动作名称
  ActionStep* steps;   // 步骤数组（末尾必须包含END_MARKER）
} RobotAction;

// 宏：初始化RobotAction
#define CREATE_ACTION(actionName, stepsArray) \
  { actionName, stepsArray }

// -------------------------- 自定义连续动作指令集 --------------------------

ActionStep step_say_hello[] = {
  // {左+右-，前+后-，跳跃，平衡20左-右+，
  // 高度20升-降+，持续时间, 停顿时间0，
// 舵机1加速度，舵机2加速度，舵机1速度，舵机2速度}
  {0, 0, 0, 25, 10, 500, 0, -1, -1, -1, -1}, // 右摆
  {0, 0, 0, 0, -10, 200, 0, -1, -1, -1, -1}, // 回到中间最高位
  {0, 0, 0, -25, 10, 500, 0, -1, -1, -1, -1}, // 左摆
  {0, 0, 0, 0, -10, 200, 0, -1, -1, -1, -1}, // 回到中间最高位
  
  {0, 0, 0, 25, 10, 500, 0, -1, -1, -1, -1}, // 右摆
  {0, 0, 0, 0, -10, 200, 0, -1, -1, -1, -1}, // 回到中间最高位
  {0, 0, 0, -25, 10, 500, 0, -1, -1, -1, -1}, // 左摆
  {0, 0, 0, 0, 20, 500, 0, -1, -1, -1, -1}, // 回到中间最高位

  {0, 0, 0, 0, 40, 150, 0, 250, 250, 800, 800},  // 下降
  {0, 0, 0, 0, 20, 150, 300, 150, 150, 400, 400}, // 回到高度20
  {0, 0, 0, 0, 40, 150, 0, 250, 250, 800, 800},  // 下降
  {0, 0, 0, 0, 20, 150, 0, 150, 150, 400, 400}, // 回到高度20

  {0, 0, 0, 0, 20, 200, 0, -1, -1, -1, -1}, // 回到中间中位
  END_MARKER                       // 结束标记
};
RobotAction action_say_hello = CREATE_ACTION("action_say_hello", step_say_hello);

ActionStep step_down[] = {
  // {左+右-，前+后-，跳跃，平衡20左-右+，高度20升-降+，持续时间, 停顿时间0，
  // 舵机1加速度，舵机2加速度，舵机1速度，舵机2速度}
  {0, 0, 0, 0, 40, 150, 0, 250, 250, 1500, 1500},  // 下降
  {0, 0, 0, 0, 20, 150, 0, 250, 250, 800, 800}, // 回到高度20
  END_MARKER // 结束标记
};
RobotAction action_step_down = CREATE_ACTION("action_step_down", step_down);


ActionStep step_up[] = {
  // {左+右-，前+后-，跳跃，平衡20左-右+，高度20升-降+，持续时间, 停顿时间0，
  // 舵机1加速度，舵机2加速度，舵机1速度，舵机2速度}
  {0, 0, 0, 0, -20, 150, 0, 250, 250, 1500, 1500},  // 上升
  {0, 0, 0, 0, 20, 200, 0, 250, 250, 800, 800}, // 回到高度20
  END_MARKER                       // 结束标记
};
RobotAction action_step_up = CREATE_ACTION("action_step_up", step_up);

ActionStep step_right[] = {
  // {左+右-，前+后-，跳跃，平衡20左-右+，高度20升-降+，持续时间, 停顿时间0，
  // 舵机1加速度，舵机2加速度，舵机1速度，舵机2速度}
  {0, 0, 0, 50, 10, 150, 0, 250, 250, 1500, 1500}, // 右摆
  {0, 0, 0, 0, -10, 150, 0, 250, 250, 800, 800}, // 回到中间最高位
  END_MARKER                       // 结束标记
};
RobotAction action_step_right = CREATE_ACTION("action_step_right", step_right);

ActionStep step_left[] = {
  // {左+右-，前+后-，跳跃，平衡20左-右+，高度20升-降+，持续时间, 停顿时间0，
  // 舵机1加速度，舵机2加速度，舵机1速度，舵机2速度}
  {0, 0, 0, -50, 10, 150, 0, 250, 250, 1500, 1500}, // 左摆
  {0, 0, 0, 0, -10, 150, 0,250, 250, 800, 800}, // 回到中间最高位
  END_MARKER                       // 结束标记
};
RobotAction action_step_left = CREATE_ACTION("action_step_left", step_left);

#endif