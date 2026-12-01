#pragma once
// Shared by the command files of the test firmware.
#include <Arduino.h>
#include <RTTStream.h>

extern RTTStream rtt;

// motors: 0 = right (TIM1), 1 = left (TIM8). Returns -1 for anything else than "R" or "L".
int motorIndex(const char *name);
// gate driver inputs of a motor: U, V, W high side then U, V, W low side
extern const uint32_t GATE_PINS[2][6];
// levels read on the 6 gate pins of a motor, "UVWuvw" order as '0' / '1' (6 characters + 0)
void readGates(int motor, char *out);
// hall state as a 3-bit number: U = bit 0, V = bit 1, W = bit 2 (0 and 7 are invalid)
int hallState(int motor);
// bus voltage read on PC2 (after the TIP127 switch), in centivolts
int vbusCentivolts();
// sets MOE (TIM1 / TIM8 outputs enabled). False if it does not stay set: break input active.
bool enableMainOutput(TIM_TypeDef *timer);

// power stage commands (switch_test.cpp: stages 4a and 4b, motor_test.cpp: stages 4c to 5)
// n[] holds the numeric arguments after the motor letter
void cmdGate(int motor, const int *n);
void cmdBreak(const int *n);
void cmdSwitch(int motor, const int *n);
void cmdDriver(int motor, const int *n);
void cmdPair(int motor, const int *n);
void cmdOpenLoop(int motor, const int *n);
void cmdFoc(int motor, const int *n);
void cmdStop();
// which test family ran since start-up: the register tests and SimpleFOC never share a start-up
extern int powerMode;   // 0 none, 1 register tests, 2 SimpleFOC
