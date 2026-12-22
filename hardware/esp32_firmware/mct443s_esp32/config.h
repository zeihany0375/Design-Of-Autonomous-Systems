// Wiring and motor settings. Robot size and which motor is left or right are NOT here: they are in
// src/amr_hardware/config/robot_geometry.yaml on the Pi.
#pragma once

// ---------------------------------------------------------------- pins
// As in the motor test that ran on the robot (edited 2026-12-22). For M1 the two direction pins,
// and for both motors the encoder A and B pins, are the other way round than in the schematic.
static const int PIN_SDA = 21, PIN_SCL = 22;  // IMU
static const int PIN_PWM[2] = {19, 18};       // M1, M2 (TB6612 PWMA, PWMB)
static const int PIN_IN1[2] = {12, 27};
static const int PIN_IN2[2] = {14, 13};
static const int PIN_STBY = 23;               // 10k pull-down on the PCB: driver off until set high
static const int PIN_ENC_A[2] = {32, 26};
static const int PIN_ENC_B[2] = {33, 25};

// ---------------------------------------------------------------- motor: GA25-370, 12 V, 280 rpm
// "cps" = encoder counts per second, both edges of channel A, 448 per turn of the motor output shaft.
static const float SUPPLY_V = 10.6f;               // voltage reaching the motor at full PWM. ESTIMATE, measure it
static const float VOLT_PER_CPS = 12.0f / 2090.7f; // datasheet: 280 rpm at 12 V
static const float FRICTION_V = 0.55f;             // datasheet: no-load current x resistance
static const float MAX_CURRENT_V = 11.0f;          // 1.2 A x 9.2 ohm. TB6612 is rated 1.2 A per motor
static const float MAX_CPS = 2500.0f;

// ---------------------------------------------------------------- wheel-speed loop (tune on the robot)
static const float LOOP_S = 0.01f;
static const float KP = 0.008f;                    // V per cps
static const float KI = 0.08f;                     // V per count

// ---------------------------------------------------------------- safety
static const float COMMAND_TIMEOUT_S = 0.2f;       // no command from the Pi for this long: stop
static const float BRAKE_S = 1.0f;                 // brake this long after a stop, then release the wheels
static const float STALL_V = 4.0f, STALL_CPS = 20.0f, STALL_S = 0.8f;
static const float WRONG_V = 2.0f, WRONG_CPS = 60.0f, WRONG_S = 0.4f;
