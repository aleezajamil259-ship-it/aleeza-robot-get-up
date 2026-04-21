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