#include "GetupController.hpp"

#include <webots/Accelerometer.hpp>
#include <webots/Keyboard.hpp>
#include <webots/LED.hpp>
#include <webots/Motor.hpp>
#include <webots/PositionSensor.hpp>

#include <iostream>
#include <cstdlib>
#include <cmath>

using namespace webots;
using namespace std;

static const char *motorNames[NMOTORS] = {
  "ShoulderR", "ShoulderL",
  "ArmUpperR", "ArmUpperL",
  "ArmLowerR", "ArmLowerL",
  "PelvYR",    "PelvYL",
  "PelvR",     "PelvL",
  "LegUpperR", "LegUpperL",
  "LegLowerR", "LegLowerL",
  "AnkleR",    "AnkleL",
  "FootR",     "FootL",
  "Neck",      "Head"
};

static const double POSE_STAND[NMOTORS] = {
  -0.006,  0.006,
  -0.349,  0.349,
   0.540, -0.540,
   0.000,  0.000,
   0.000,  0.000,
   0.000,  0.000,
   0.000,  0.000,
   0.000,  0.000,
   0.000,  0.000,
   0.000,  0.000
};

static const double POSE_FRONT_A[NMOTORS] = {
  -1.396,  1.396,
  -1.571,  1.571,
   0.000,  0.000,
   0.000,  0.000,
   0.000,  0.000,
  -0.349, -0.349,
   0.698,  0.698,
  -0.349, -0.349,
   0.000,  0.000,
   0.000, -0.349
};

static const double POSE_FRONT_B[NMOTORS] = {
  -1.571,  1.571,
  -1.396,  1.396,
   0.873, -0.873,
   0.000,  0.000,
   0.000,  0.000,
  -0.873, -0.873,
   1.396,  1.396,
  -0.523, -0.523,
   0.000,  0.000,
   0.000,  0.000
};

static const double POSE_FRONT_C[NMOTORS] = {
  -0.349,  0.349,
  -0.873,  0.873,
   0.873, -0.873,
   0.000,  0.000,
   0.000,  0.000,
  -1.047, -1.047,
   1.745,  1.745,
  -0.698, -0.698,
   0.000,  0.000,
   0.000,  0.000
};

static const double POSE_BACK_A[NMOTORS] = {
  -1.571,  1.571,
  -0.873,  0.873,
   1.571, -1.571,
   0.000,  0.000,
   0.000,  0.000,
   1.222,  1.222,
  -1.396, -1.396,
  -0.175, -0.175,
   0.000,  0.000,
   0.000,  0.523
};

static const double POSE_BACK_B[NMOTORS] = {
  -1.047,  0.175,
  -0.524,  1.745,
   0.873, -0.175,
   0.349, -0.349,
   0.349,  0.349,
   0.698,  0.349,
  -0.349, -0.175,
  -0.349, -0.175,
   0.000,  0.000,
   0.000,  0.000
};

static const double POSE_BACK_C[NMOTORS] = {
  -0.349,  0.349,
  -0.873,  0.873,
   0.873, -0.873,
   0.000,  0.000,
   0.000,  0.000,
  -1.047, -1.047,
   1.745,  1.745,
  -0.698, -0.698,
   0.000,  0.000,
   0.000,  0.000
};

GetupController::GetupController() : Robot() {
  mTimeStep = static_cast<int>(getBasicTimeStep());

  mEyeLed = getLED("EyeLed");
  mEyeLed->set(0x00FF00);

  mAccelerometer = getAccelerometer("Accelerometer");
  mAccelerometer->enable(mTimeStep);

  mKeyboard = getKeyboard();
  mKeyboard->enable(mTimeStep);

  for (int i = 0; i < NMOTORS; i++) {
    mMotors[i] = getMotor(motorNames[i]);
    string sensorName = string(motorNames[i]) + "S";
    mPositionSensors[i] = getPositionSensor(sensorName);
    if (mPositionSensors[i])
      mPositionSensors[i]->enable(mTimeStep);
  }
}

GetupController::~GetupController() {
}

void GetupController::myStep() {
  if (step(mTimeStep) == -1)
    exit(EXIT_SUCCESS);
}

void GetupController::wait(int ms) {
  double startTime = getTime();
  double duration  = ms / 1000.0;
  while ((getTime() - startTime) < duration)
    myStep();
}

void GetupController::blinkEyeLED(int times, int delayMs) {
  for (int i = 0; i < times; i++) {
    mEyeLed->set(0x000000);
    wait(delayMs);
    mEyeLed->set(0x00FF00);
    wait(delayMs);
  }
}

void GetupController::setMotorPositions(const double *positions, int durationMs) {
  for (int i = 0; i < NMOTORS; i++)
    mMotors[i]->setPosition(positions[i]);
  wait(durationMs);
}

void GetupController::standUp() {
  setMotorPositions(POSE_STAND, 1500);
}

void GetupController::recoverFromFront() {
  setMotorPositions(POSE_FRONT_A, 1000);
  setMotorPositions(POSE_FRONT_B, 1200);
  setMotorPositions(POSE_FRONT_C, 1000);
}

void GetupController::recoverFromBack() {
  setMotorPositions(POSE_BACK_A, 1000);
  setMotorPositions(POSE_BACK_B, 1200);
  setMotorPositions(POSE_BACK_C, 1000);
}