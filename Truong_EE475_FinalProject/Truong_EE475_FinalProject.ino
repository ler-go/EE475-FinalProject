// Final Project Code
// Tyler Truong
// EE 475
// 7 Dec 2026

#include <Arduino.h>
#include <math.h>
#include "DeviceDriverSet_xxx0.h"

DeviceDriverSet_Motor    AppMotor;
DeviceDriverSet_ITR20001 AppITR20001;

//the readings needed from the line-tracking module to indicate a white or black surface
const float WHITE_VAL[3] = { 45.0f, 45.0f, 45.0f };
const float BLACK_VAL[3] = { 600.0f, 600.0f, 600.0f };

//defining variables relating to vehicle
#define SENSOR_SPACING 0.013f
#define LOOKAHEAD      0.050f
#define WHEELBASE      0.080f
#define TRACK_WIDTH    0.130f
#define K_V            0.00384f  // wheel speed (m/s) per PWM unit

//defining variables related to control
#define BASE_PWM       100       // forward PWM
#define DELTA_MAX      255.0f   // |delta| limit
#define STEER_MAX_RAD  0.61f    // ~35 deg
#define STEER_GAIN     2.0f     // overall steering gain (tune this)
#define LOOP_MS        20

float lastE = 0.0f;

//A = right, B = left, + = forward
void drive(int leftPwm, int rightPwm)
{
  boolean dirL = (leftPwm  >= 0) ? direction_just : direction_back;
  boolean dirR = (rightPwm >= 0) ? direction_just : direction_back;
  uint8_t spL = constrain(abs(leftPwm),  0, 255);
  uint8_t spR = constrain(abs(rightPwm), 0, 255);
  AppMotor.DeviceDriverSet_Motor_control(dirR, spR, dirL, spL, control_enable);
}

// lateral error e. +e = line is to the right
float readLineError()
{
  float n[3];
  n[0] = AppITR20001.DeviceDriverSet_ITR20001_getAnaloguexxx_L();
  n[1] = AppITR20001.DeviceDriverSet_ITR20001_getAnaloguexxx_M();
  n[2] = AppITR20001.DeviceDriverSet_ITR20001_getAnaloguexxx_R();

  const float x[3] = { -SENSOR_SPACING, 0.0f, SENSOR_SPACING };
  float sum = 0, wsum = 0;

  for (int i = 0; i < 3; i++)
  {
    float v = (n[i] - WHITE_VAL[i]) / (BLACK_VAL[i] - WHITE_VAL[i]);
    v = constrain(v, 0.0f, 1.0f);
    sum  += v;
    wsum += v * x[i];
  }

  if (sum > 0.15f)
    lastE = wsum / sum;                                          // centroid of the line
  else
    lastE = (lastE >= 0 ? 1.0f : -1.0f) * 2.0f * SENSOR_SPACING; // lost: assume beyond last side seen

  return lastE;
}

float purePursuit(float e, float &steer) //small angle approximation
{
  steer = (2.0f * WHEELBASE * e) / (LOOKAHEAD * LOOKAHEAD);
  steer = constrain(steer, -STEER_MAX_RAD, STEER_MAX_RAD);

  float v     = K_V * BASE_PWM;                    // forward speed (m/s)
  float omega = v * tanf(steer) / WHEELBASE;       // yaw rate (+ = right turn)

  //converts differential drive into bipedal drive
  float deltaPwm = STEER_GAIN * omega * TRACK_WIDTH / (2.0f * K_V);
  return constrain(deltaPwm, -DELTA_MAX, DELTA_MAX);
}

void setup()
{
  Serial.begin(9600);
  AppMotor.DeviceDriverSet_Motor_Init();
  AppITR20001.DeviceDriverSet_ITR20001_Init();
  delay(2000);
}

void loop()
{
  static unsigned long t0 = 0;
  if (millis() - t0 < LOOP_MS) return;
  t0 = millis();

  float e = readLineError();

  float steer;
  float deltaPwm = purePursuit(e, steer);

  // + deltaPwm = turn right: left wheels faster, right wheels slower
  int leftPwm  = constrain((int)(BASE_PWM + deltaPwm), -255, 255);
  int rightPwm = constrain((int)(BASE_PWM - deltaPwm), -255, 255);
  drive(leftPwm, rightPwm);
}
