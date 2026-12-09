#pragma once

// 单个动作步骤结构体
typedef struct {
  int joyx;          // 左右转向（-100~100），正面看，正数：向左转，负数，向右转
  int joyy;          // 前后移动（-100~100）
  int jump;          // 跳跃标记（0=不跳，1=跳）
  float roll_adjust; // 側傾角偏移（度），基準 0。最高時修改範圍是+-60。實際舵機目標受腿部行程限制。
  float leg_height_base; // 腿高基準(5~45) 5最高 45最低
  unsigned long stepDuration; // 步骤持续时间（毫秒）
  unsigned long pauseDuration; // 步骤执行后的停顿时间（毫秒）
  // -1 沿用一般腿控預設值。其他值送往舵機控制。
  int acc0;
  int acc1;
  int speed0;
  int speed1;
} ActionStep;

