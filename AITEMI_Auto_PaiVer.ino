#include <Arduino.h>
#include <ESP32Servo.h>
#include "ESP32DCM4.h"
#include <PS2X_lib_temi.h>

#define _ledR  27
#define _ledG  26
#define _ledB  32

PS2X  ps2x;
byte  ps2x_vibrate = 0;
int   ps2x_error = 1;
byte  ps2x_type  = 0;
uint8_t IrSensorPin[5] = {IR_0, IR_1, IR_2, IR_3, IR_4};

ESP32DCM4 Motor = new ESP32DCM4(1); // 右前，右后，左前，左后
int pP[] = {MR1A, MR2A, ML1B, ML2B}; // 正转控制
int pN[] = {MR1B, MR2B, ML1A, ML2A}; // 反转控制
int MotorPWM = 255;
float pwmMultiplier = 1.0;  // 默认为全速

// 模式状态
enum Mode { IDLE, AUTO, MANUAL };
Mode mode = IDLE; // 初始不进入寻迹，按 START 才进入

// 非线性摇杆 PWM 计算函数
int getAnalogPWM(int analogVal) {
  float ratio = abs(analogVal - 127) / 127.0;
  if (ratio < 0.05) return 0; // 死区
  return pow(ratio, 1.8) * 255 * pwmMultiplier; // 应用速度倍率
}

void ps2B_PWM() {
  static bool l1_last = false, l2_last = false, r1_last = false, r2_last = false;

  bool l1_now = ps2x.Button(PSB_L1);
  bool l2_now = ps2x.Button(PSB_L2);
  bool r1_now = ps2x.Button(PSB_R1);
  bool r2_now = ps2x.Button(PSB_R2);

  if (l2_now && !l2_last) pwmMultiplier = 0.4;
  else if (l1_now && !l1_last) pwmMultiplier = 0.6;
  else if (r2_now && !r2_last) pwmMultiplier = 0.8;
  else if (r1_now && !r1_last) pwmMultiplier = 1.0;

  l1_last = l1_now;
  l2_last = l2_now;
  r1_last = r1_now;
  r2_last = r2_now;
}

void RMotor_CTRL(int x, int y) {
  int pwmX = getAnalogPWM(x);
  int pwmY = getAnalogPWM(y);
  int pwm = max(pwmX, pwmY);

  if (y <= 77) { // 上
    if (x <= 77) {
      Motor.DiagonalLeftUp(pwm);
    } else if (x >= 177) {
      Motor.DiagonalRightUp(pwm);
    } else {
      Motor.Forward(pwm);
    }
  } else if (y >= 177) { // 下
    if (x <= 77) {
      Motor.DiagonalLeftDown(pwm);
    } else if (x >= 177) {
      Motor.DiagonalRightDown(pwm);
    } else {
      Motor.Reverse(pwm);
    }
  } else {
    if (x <= 77) {
      Motor.SwipeLeft(pwm);
    } else if (x >= 177) {
      Motor.SwipeRight(pwm);
    } else {
      Motor.Stop();
    }
  }
}

byte IrStatus;
float Kp = 80, Ki = 2, Kd = 200;
float error = 0, P = 0, I = 0, D = 0, PID_value = 0;
float previous_error = 0;
int left_pwm, right_pwm;
static int initial_sensor_speed = 255;

void ReadSensor() {
  IrStatus = 0;
  if (analogRead(IrSensorPin[0]) > 330) IrStatus += 1;  // R2
  if (analogRead(IrSensorPin[1]) > 330) IrStatus += 2;  // R1
  if (analogRead(IrSensorPin[2]) > 330) IrStatus += 4;  // M
  if (analogRead(IrSensorPin[3]) > 330) IrStatus += 8;  // L1
  if (analogRead(IrSensorPin[4]) > 330) IrStatus += 16; // L2

  if (IrStatus == 0x1C) error = 2;
  else if (IrStatus == 0x07) error = -2;
  else if (IrStatus == 0x0F || IrStatus == 0x1E || IrStatus == 0x0E || IrStatus == 0x04) error = 0;
  else if (IrStatus == 0x06) error = -1;
  else if (IrStatus == 0x02) error = -2;
  else if (IrStatus == 0x03) error = -3;
  else if (IrStatus == 0x01) error = -4;
  else if (IrStatus == 0x0C) error = 1;
  else if (IrStatus == 0x08) error = 2;
  else if (IrStatus == 0x18) error = 3;
  else if (IrStatus == 0x10) error = 4;
  else if (IrStatus == 0x00) {
    if (error == -4) error = -5;
    else if (error == 4) error = 5;
  }
}

void clac_PID() {
  P = error;
  I = I * 0.8 + error;
  D = error - previous_error;
  PID_value = (Kp * P) + (Ki * I) + (Kd * D);
  previous_error = error;
}

void motorControl() {
  if (IrStatus == 0x1F || IrStatus == 0x0F) {
    Motor.Stop();
  } else {
    left_pwm = initial_sensor_speed - PID_value;
    right_pwm = initial_sensor_speed + PID_value;

    left_pwm = constrain(left_pwm, 0, 255);
    right_pwm = constrain(right_pwm, 0, 255);

    Motor.M[0].Forward(left_pwm);   // RightUp
    Motor.M[1].Forward(left_pwm);   // RightDown
    Motor.M[2].Forward(right_pwm);  // LeftUp
    Motor.M[3].Forward(right_pwm);  // LeftDown
  }
}

void stopAllMotorsAndLedsIdle() {
  Motor.Stop();
  analogWrite(_ledB, 0);
  analogWrite(_ledR, 0);
}

void setup() {
  Motor.attach(pP, pN);

  ps2x_error = ps2x.config_gamepad(PS_CLK, PS_CMD, PS_Att, PS_DATA, false, false);
  ps2x_type = ps2x.readType();

  analogReadResolution(10);
  for (int i = 0; i < 5; i++) {
    adcAttachPin(IrSensorPin[i]);
    pinMode(IrSensorPin[i], INPUT);
    digitalWrite(IrSensorPin[i], LOW);
  }

  pinMode(_ledB, OUTPUT);
  digitalWrite(_ledB, 0);
  pinMode(_ledR, OUTPUT);
  analogWrite(_ledR, 0); // 初始不亮，按 START 后才亮（进入寻迹）
  stopAllMotorsAndLedsIdle();
}

void loop() {
  ps2x.read_gamepad(false, ps2x_vibrate);

  // 处理 START 边缘：按一下切换 AUTO（寻迹）模式
  static bool prevStart = false;
  bool curStart = ps2x.Button(PSB_START);
  if (curStart && !prevStart) {
    // 只在非手动时响应 START（若在手动中，优先进入手动控制）
    if (mode != MANUAL) {
      if (mode == AUTO) {
        mode = IDLE; // 退出自动 -> 回到空闲
        Motor.Stop();
        analogWrite(_ledR, 0); // 关闭自动灯
      } else {
        mode = AUTO; // 进入自动寻迹
        analogWrite(_ledR, 100); // 红灯亮（自动）
        analogWrite(_ledB, 0);
      }
    }
  }
  prevStart = curStart;

  // 如果当前是自动模式：读取传感器并控制电机
  if (mode == AUTO) {
    ReadSensor();
    clac_PID();
    motorControl();
  } else {
    // 非自动模式，确保电机停止（除非手动覆盖）
    Motor.Stop();
  }

  // 按 Select 进入手动控制模式（按一次进入，按一次退出）
  if (ps2x.Button(PSB_SELECT)) {
    // 进入手动前记住之前的模式（回到的时候恢复）
    Mode before = mode;
    mode = MANUAL;
    analogWrite(_ledB, 100); // 蓝灯亮（手动）
    analogWrite(_ledR, 0);   // 红灯灭

    // 手动控制循环（与原来逻辑相同）
    while (true) {
      ps2x.read_gamepad(false, ps2x_vibrate);
      ps2B_PWM(); // 调节速度倍率（L1/L2/R1/R2）

      int lx = ps2x.Analog(PSS_LX); // 左摇杆水平
      int ly = ps2x.Analog(PSS_LY); // 左摇杆垂直
      int rx = ps2x.Analog(PSS_RX); // 右摇杆水平（自转）

      // 优先处理方向键（↑↓←→）移动（右轮减速）
      if (ps2x.Button(PSB_PAD_LEFT)) {
        int pwmLeft = 180 * pwmMultiplier;
        int pwmRight = pwmLeft * 0.9;
        Motor.M[2].Forward(pwmLeft);
        Motor.M[3].Reverse(pwmLeft);
        Motor.M[0].Reverse(pwmRight);
        Motor.M[1].Forward(pwmRight);
      } else if (ps2x.Button(PSB_PAD_RIGHT)) {
        int pwmLeft = 180 * pwmMultiplier;
        int pwmRight = pwmLeft * 0.9;
        Motor.M[2].Reverse(pwmLeft);
        Motor.M[3].Forward(pwmLeft);
        Motor.M[0].Forward(pwmRight);
        Motor.M[1].Reverse(pwmRight);
      } else if (ps2x.Button(PSB_PAD_UP)) {
        int pwmLeft = 180 * pwmMultiplier;
        int pwmRight = pwmLeft * 0.9;
        Motor.M[2].Forward(pwmLeft);
        Motor.M[3].Forward(pwmLeft);
        Motor.M[0].Forward(pwmRight);
        Motor.M[1].Forward(pwmRight);
      } else if (ps2x.Button(PSB_PAD_DOWN)) {
        int pwmLeft = 180 * pwmMultiplier;
        int pwmRight = pwmLeft * 0.9;
        Motor.M[2].Reverse(pwmLeft);
        Motor.M[3].Reverse(pwmLeft);
        Motor.M[0].Reverse(pwmRight);
        Motor.M[1].Reverse(pwmRight);
      }

      // 原地旋转（右摇杆控制）
      else if (abs(rx - 127) > 20) {
        float spinMultiplier = 0.8; // 原地旋转速度降低
        int spinPWM = getAnalogPWM(rx) * spinMultiplier;

        if (rx > 127) {
          // 顺时针
          Motor.M[0].Reverse(spinPWM);
          Motor.M[1].Reverse(spinPWM);
          Motor.M[2].Forward(spinPWM);
          Motor.M[3].Forward(spinPWM);
        } else {
          // 逆时针
          Motor.M[0].Forward(spinPWM);
          Motor.M[1].Forward(spinPWM);
          Motor.M[2].Reverse(spinPWM);
          Motor.M[3].Reverse(spinPWM);
        }
      }

      // 左摇杆 360°控制（修正左后↙、右后↘方向）
      else {
        RMotor_CTRL(lx, ly);
      }

      // 再按一次 Select 退出手动控制
      if (ps2x.Button(PSB_SELECT)) break;

      delay(16); // ~60fps 控制刷新
    }

    // 退出手动，恢复之前的模式（before）
    mode = before;
    if (mode == AUTO) {
      analogWrite(_ledB, 0);
      analogWrite(_ledR, 100); // 恢复自动灯
    } else {
      // 回到空闲（未自动）
      analogWrite(_ledB, 0);
      analogWrite(_ledR, 0);
      Motor.Stop();
    }
  }

  delay(16); // 主循环更新频率
}
