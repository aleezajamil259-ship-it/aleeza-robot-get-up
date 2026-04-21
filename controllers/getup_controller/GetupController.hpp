

#ifndef GETUP_CONTROLLER_HPP
#define GETUP_CONTROLLER_HPP

#define NMOTORS 20

#include <webots/Robot.hpp>

namespace webots {
  class Accelerometer;
  class Keyboard;
  class LED;
  class Motor;
  class PositionSensor;
}

class GetupController : public webots::Robot {
public:
  GetupController();
  ~GetupController();
  void run();

private:
  int mTimeStep;
  void myStep();
  void wait(int ms);
  void checkIfFallen();
  void blinkEyeLED(int times, int delayMs);
  void setMotorPositions(const double *positions, int durationMs);
  void standUp();
  void recoverFromFront();
  void recoverFromBack();

  webots::Accelerometer *mAccelerometer;
  webots::Keyboard *mKeyboard;
  webots::LED *mEyeLed;
  webots::Motor *mMotors[NMOTORS];
  webots::PositionSensor *mPositionSensors[NMOTORS];
};

#endif