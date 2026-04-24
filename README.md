# 🤖 Humanoid Robot Get-Up Controller

A Webots simulation project implementing autonomous fall detection and recovery behaviors for a humanoid robot (DARwIn-OP).

## 📋 Project Overview

This project enables a humanoid robot to detect when it has fallen and automatically recover to a standing position without any human intervention. The robot uses its accelerometer to detect the direction of the fall and plays the appropriate keyframe animation to stand back up.

## 🎯 Goal

To implement a robust get-up behavior system that:
- Detects front and back falls using accelerometer data
- Executes pre-defined keyframe animations to recover
- Returns the robot to a stable standing position automatically

## ⚙️ Features

- ✅ Automatic front fall detection and recovery
- ✅ Automatic back fall detection and recovery  
- ✅ Keyframe-based animation sequences
- ✅ Visual feedback via Eye LED (blinks on fall detection)
- ✅ Manual testing via keyboard controls
- ✅ Real-time accelerometer monitoring

## 🕹️ Keyboard Controls

| Key | Action |
|-----|--------|
| `F` | Trigger front fall recovery test |
| `B` | Trigger back fall recovery test |

## 🏗️ Project Structure
controllers/
└── getup_controller/
├── GetupController.hpp       # Robot class definition
├── getup_controller.cpp      # Main controller implementation
└── Makefile                  # Build configuration
plugins/                          # Webots physics plugins
worlds/                           # Webots simulation world files
## 🔧 How It Works

### Fall Detection
The robot continuously reads accelerometer values. If the accelerometer detects a sustained tilt beyond the threshold for 100 steps, a fall is confirmed.

### Recovery Sequences

**Front Fall Recovery (3 poses):**
- POSE_FRONT_A → Push arms into ground
- POSE_FRONT_B → Lift body up
- POSE_FRONT_C → Transition to stand

**Back Fall Recovery (3 poses):**
- POSE_BACK_A → Roll to side
- POSE_BACK_B → Push up from side
- POSE_BACK_C → Transition to stand

## 🚀 How To Run

1. Open **Webots** simulation
2. Load `humanoid_getup_simulation.wbt`
3. Press **Play**
4. Robot will automatically stand up after falling
5. Use `F` or `B` keys to manually test recovery

## 🛠️ Built With

- **Webots** - Robot simulation environment
- **C++** - Controller programming language
- **DARwIn-OP** - Humanoid robot model

## 👩‍💻 Author

**Aleeza Jamil**  
Selective Project — Humanoid Robot Get-Up Behaviors