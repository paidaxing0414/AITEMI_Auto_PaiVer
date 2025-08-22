#include "ESP32DCM4.h"
#include <PS2X_lib_temi.h>

#define pressures false
#define rumble false

PS2X ps2x;
byte ps2x_vibrate = 0;
int ps2x_error = 1;
byte ps2x_type = 0;

ESP32DCM4 Motor = new ESP32DCM4(1); // 右前，右后，左前，左后
int pP[] = {MR1A, MR2A, ML1B, ML2B}; // 正转脚位
int pN[] = {MR1B, MR2B, ML1A, ML2A}; // 反转脚位
float pwmMultiplier = 1.0; // 速度倍率

// 获取PWM（非线性加速 + 死区）
int getAnalogPWM(int analogVal) {
  float ratio = abs(analogVal - 127) / 127.0;
  if (ratio < 0.05) return 0;
  return pow(ratio, 1.8) * 255 * pwmMultiplier;
}

// 左摇杆控制移动（已移除右轮减速）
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

// 调整速度倍率（L1/L2/R1/R2）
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

void setup() {
  Motor.attach(pP, pN);
  ps2x_error = ps2x.config_gamepad(PS_CLK, PS_CMD, PS_Att, PS_DATA, pressures, rumble);
  ps2x_type = ps2x.readType();
}

void loop() {
  ps2x.read_gamepad(false, ps2x_vibrate);
  ps2B_PWM();

  int lx = ps2x.Analog(PSS_LX);
  int ly = ps2x.Analog(PSS_LY);
  int rx = ps2x.Analog(PSS_RX);

  // 十字方向键（不减速）
  if (ps2x.Button(PSB_PAD_LEFT)) {
    int pwm = 180 * pwmMultiplier;
    Motor.SwipeLeft(pwm);
  } else if (ps2x.Button(PSB_PAD_RIGHT)) {
    int pwm = 180 * pwmMultiplier;
    Motor.SwipeRight(pwm);
  } else if (ps2x.Button(PSB_PAD_UP)) {
    int pwm = 180 * pwmMultiplier;
    Motor.Forward(pwm);
  } else if (ps2x.Button(PSB_PAD_DOWN)) {
    int pwm = 180 * pwmMultiplier;
    Motor.Reverse(pwm);
  }

  // 原地旋转（右摇杆，整体减速）
  else if (abs(rx - 127) > 20) {
    float spinMultiplier = 0.8;
    int spinPWM = getAnalogPWM(rx) * spinMultiplier;

    if (rx > 127) {
      Motor.M[0].Reverse(spinPWM);  // 右前
      Motor.M[1].Reverse(spinPWM);  // 右后
      Motor.M[2].Forward(spinPWM);  // 左前
      Motor.M[3].Forward(spinPWM);  // 左后
    } else {
      Motor.M[0].Forward(spinPWM);
      Motor.M[1].Forward(spinPWM);
      Motor.M[2].Reverse(spinPWM);
      Motor.M[3].Reverse(spinPWM);
    }
  }

  // 左摇杆控制全方向移动
  else {
    RMotor_CTRL(lx, ly);
  }

  delay(16);
}
