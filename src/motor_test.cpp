/*
 * Stages 4c, 4d and 5: the motors driven by SimpleFOC (6PWM hardware driver, hall sensors), one at a time.
 * Library pinned to the branch of Candas1/simplefoc-work#60 (idle states = off level after a break).
 *
 * driver.init() turns the three low sides on until the first setPwm (active low on these boards): harmless once
 * stage 4b found no shorted high side (motor phases shorted together = brake). The phases are set OFF right after.
 * Break added by the sketch after init(): BKE=1, BKP=0, AOE=0 (re-armed by software only), OSSI=1.
 *
 * Commands (POWER, motor connected, wheel free):
 *   DRV <R|L> <supply cV>          driver + hall sensor + motor init (once per start-up), all phases OFF after
 *   PAIR <R|L> <hi> <lo> <cV> <ms> phase <hi> high side at <cV> centivolts (PWM, low side complementary), phase
 *                                  <lo> low side on, third phase OFF, for <ms>: the rotor aligns, hall state read
 *   OL <R|L> <cV> <crad/s> <s>     velocity open loop at <cV>, <crad/s> centiradians per second for <s> seconds:
 *                                  hall changes and steps (+1 / -1 along the hall sequence)
 *   FOC <R|L> <align cV> <cV> <s>  initFOC() with voltage_sensor_align = <align cV>, then voltage torque control at
 *                                  +<cV> then -<cV>, <s> seconds each: mean shaft velocity of each direction
 *   STOP                           all outputs off (both motors)
 * Every command stops (outputs off) when the break fires or PC2 drops more than ABORT_DROP_CV.
 */
#include <SimpleFOC.h>
#include "tester.h"
#include "board_f103_gen1_dual.h"

static BLDCDriver6PWM driverR(PIN_R_UH, PIN_R_UL, PIN_R_VH, PIN_R_VL, PIN_R_WH, PIN_R_WL);
static BLDCDriver6PWM driverL(PIN_L_UH, PIN_L_UL, PIN_L_VH, PIN_L_VL, PIN_L_WH, PIN_L_WL);
static BLDCMotor motorR(POLE_PAIRS), motorL(POLE_PAIRS);
static HallSensor hallR(PIN_HALL_R_U, PIN_HALL_R_V, PIN_HALL_R_W, POLE_PAIRS);
static HallSensor hallL(PIN_HALL_L_U, PIN_HALL_L_V, PIN_HALL_L_W, POLE_PAIRS);
static void hallRA() { hallR.handleA(); }
static void hallRB() { hallR.handleB(); }
static void hallRC() { hallR.handleC(); }
static void hallLA() { hallL.handleA(); }
static void hallLB() { hallL.handleB(); }
static void hallLC() { hallL.handleC(); }

struct MotorUnderTest {
  BLDCDriver6PWM *driver;
  BLDCMotor *motor;
  HallSensor *hall;
  TIM_TypeDef *timer;
  void (*hallA)();
  void (*hallB)();
  void (*hallC)();
  bool ready;
};
static MotorUnderTest motors[2] = {
  {&driverR, &motorR, &hallR, TIM1, hallRA, hallRB, hallRC, false},
  {&driverL, &motorL, &hallL, TIM8, hallLA, hallLB, hallLC, false},
};

static const float PWM_DEAD_ZONE = 0.01335f;   // same as the foc-testbench sketches for this board
static const long PWM_FREQUENCY = 16000;
static const int MAX_TEST_CV = 300;            // PAIR / OL / FOC voltages: 3 V at most
static const int ABORT_DROP_CV = 300;          // PC2 drop that stops a command

static float volts(int centivolts) { return centivolts / 100.0f; }

static void allOff(MotorUnderTest &mt) {
  mt.timer->BDTR &= ~TIM_BDTR_MOE;   // outputs to their idle (off) level at once
  mt.motor->disable();                // all phases OFF, duty 0
}

// break flag cleared and outputs enabled. False if the break input is still active.
static bool arm(MotorUnderTest &mt) {
  mt.timer->SR = ~TIM_SR_BIF;
  mt.timer->BDTR |= TIM_BDTR_MOE;
  return (mt.timer->BDTR & TIM_BDTR_MOE) != 0;
}

// true while nothing went wrong: no break, PC2 not more than ABORT_DROP_CV below baseCv
static bool healthy(MotorUnderTest &mt, int baseCv, int *minCv) {
  int v = vbusCentivolts();
  if (v < *minCv) *minCv = v;
  return !(mt.timer->SR & TIM_SR_BIF) && baseCv - v <= ABORT_DROP_CV;
}

// motor ready and armed, or an error message and nullptr
static MotorUnderTest *start(int m) {
  if (m < 0) {
    rtt.printf("! motor R or L\n");
    return nullptr;
  }
  if (!motors[m].ready) {
    rtt.printf("! DRV %c first\n", m ? 'L' : 'R');
    return nullptr;
  }
  if (!arm(motors[m])) {
    rtt.printf("! break input active: outputs stay off\n");
    return nullptr;
  }
  return &motors[m];
}

void cmdDriver(int m, const int *n) {
  int supplyCv = n[0];
  if (m < 0 || supplyCv < 500 || supplyCv > 4200) {
    rtt.printf("! DRV <R|L> <supply centivolts 500..4200>\n");
    return;
  }
  if (powerMode == 1) {
    rtt.printf("! register tests already ran since start-up: reset the board first\n");
    return;
  }
  powerMode = 2;
  MotorUnderTest &mt = motors[m];
  if (!mt.ready) {
    mt.driver->voltage_power_supply = volts(supplyCv);
    mt.driver->pwm_frequency = PWM_FREQUENCY;
    mt.driver->dead_zone = PWM_DEAD_ZONE;
    int ok = mt.driver->init();
    mt.driver->disable();   // phases OFF as soon as possible (init leaves the low sides on)
    if (!ok) {
      rtt.printf("= DRV m=%c ok=0\n", m ? 'L' : 'R');
      return;
    }
    TIM_TypeDef *t = mt.timer;
    t->BDTR = (t->BDTR & ~(TIM_BDTR_BKP | TIM_BDTR_AOE)) | TIM_BDTR_BKE | TIM_BDTR_OSSI;

    mt.hall->pullup = Pullup::USE_EXTERN;   // EFeru setup.c: hall inputs without pull
    mt.hall->init();
    mt.hall->enableInterrupts(mt.hallA, mt.hallB, mt.hallC);
    mt.motor->linkDriver(mt.driver);
    mt.motor->linkSensor(mt.hall);
    mt.motor->voltage_limit = volts(MAX_TEST_CV);
    mt.motor->init();       // enables the driver for ~1 s: low sides on (brake), no high side
    allOff(mt);
    mt.ready = true;
  }
  mt.driver->voltage_power_supply = volts(supplyCv);
  mt.driver->voltage_limit = volts(supplyCv);
  rtt.printf("= DRV m=%c ok=1 bdtr=%04lX cr2=%04lX\n", m ? 'L' : 'R', (unsigned long)mt.timer->BDTR,
             (unsigned long)mt.timer->CR2);
}

void cmdPair(int m, const int *n) {
  int hi = n[0], lo = n[1], cv = n[2], ms = n[3];
  if (hi < 0 || hi > 2 || lo < 0 || lo > 2 || hi == lo || cv < 10 || cv > MAX_TEST_CV || ms < 100 || ms > 3000) {
    rtt.printf("! PAIR <R|L> <hi 0..2> <lo 0..2> <centivolts 10..%d> <ms 100..3000>\n", MAX_TEST_CV);
    return;
  }
  MotorUnderTest *mt = start(m);
  if (!mt) return;
  PhaseState state[3] = {PhaseState::PHASE_OFF, PhaseState::PHASE_OFF, PhaseState::PHASE_OFF};
  float u[3] = {0, 0, 0};
  state[hi] = state[lo] = PhaseState::PHASE_ON;
  u[hi] = volts(cv);
  int baseCv = vbusCentivolts(), minCv = baseCv;
  mt->driver->setPhaseState(state[0], state[1], state[2]);
  mt->driver->setPwm(u[0], u[1], u[2]);
  bool ok = true;
  uint32_t t0 = millis();
  while (ok && millis() - t0 < (uint32_t)ms) ok = healthy(*mt, baseCv, &minCv);
  int hall = hallState(m);
  bool brk = mt->timer->SR & TIM_SR_BIF;
  allOff(*mt);
  rtt.printf("= PAIR m=%c hi=%d lo=%d cv=%d ok=%d hall=%d base_cv=%d min_cv=%d bif=%d\n", m ? 'L' : 'R', hi, lo, cv,
             ok ? 1 : 0, hall, baseCv, minCv, brk ? 1 : 0);
}

// position of each hall state along the sequence 1 3 2 6 4 5 (one direction of rotation); -1 = invalid state
static const int HALL_INDEX[8] = {-1, 0, 2, 1, 4, 5, 3, -1};

void cmdOpenLoop(int m, const int *n) {
  int cv = n[0], crad = n[1], seconds = n[2];
  if (cv < 10 || cv > MAX_TEST_CV || crad < -1000 || crad > 1000 || crad == 0 || seconds < 1 || seconds > 10) {
    rtt.printf("! OL <R|L> <centivolts 10..%d> <centirad/s -1000..1000, not 0> <s 1..10>\n", MAX_TEST_CV);
    return;
  }
  MotorUnderTest *mt = start(m);
  if (!mt) return;
  BLDCMotor *motor = mt->motor;
  motor->controller = MotionControlType::velocity_openloop;
  motor->voltage_limit = volts(cv);
  int baseCv = vbusCentivolts(), minCv = baseCv;
  int changes = 0, steps = 0, invalid = 0, jumps = 0;
  int last = hallState(m);
  motor->enable();
  bool ok = true;
  uint32_t t0 = millis(), lastCheck = t0;
  while (ok && millis() - t0 < (uint32_t)seconds * 1000UL) {
    motor->move(crad / 100.0f);
    int h = hallState(m);
    if (h != last) {
      changes++;
      if (HALL_INDEX[h] < 0 || HALL_INDEX[last] < 0) invalid++;
      else {
        int d = (HALL_INDEX[h] - HALL_INDEX[last] + 6) % 6;
        if (d == 1) steps++;
        else if (d == 5) steps--;
        else jumps++;
      }
      last = h;
    }
    if (millis() != lastCheck) {   // PC2 once per millisecond: the ADC read is slow
      lastCheck = millis();
      ok = healthy(*mt, baseCv, &minCv);
    }
  }
  bool brk = mt->timer->SR & TIM_SR_BIF;
  allOff(*mt);
  rtt.printf("= OL m=%c cv=%d crad=%d ok=%d changes=%d steps=%d jumps=%d invalid=%d min_cv=%d bif=%d\n",
             m ? 'L' : 'R', cv, crad, ok ? 1 : 0, changes, steps, jumps, invalid, minCv, brk ? 1 : 0);
}

// voltage torque control at u volts for ms milliseconds: mean shaft velocity in centiradians per second
static bool spin(MotorUnderTest &mt, float u, uint32_t ms, int baseCv, int *minCv, int *velocityCrad) {
  BLDCMotor *motor = mt.motor;
  motor->loopFOC();
  motor->move(u);
  float angle0 = motor->shaft_angle;
  bool ok = true;
  uint32_t t0 = millis(), lastCheck = t0;
  while (ok && millis() - t0 < ms) {
    motor->loopFOC();
    motor->move(u);
    if (millis() != lastCheck) {
      lastCheck = millis();
      ok = healthy(mt, baseCv, minCv);
    }
  }
  *velocityCrad = (int)((motor->shaft_angle - angle0) * 100000.0f / ms);
  return ok;
}

void cmdFoc(int m, const int *n) {
  int alignCv = n[0], cv = n[1], seconds = n[2];
  if (alignCv < 10 || alignCv > MAX_TEST_CV || cv < 10 || cv > MAX_TEST_CV || seconds < 1 || seconds > 10) {
    rtt.printf("! FOC <R|L> <align centivolts 10..%d> <centivolts 10..%d> <s 1..10>\n", MAX_TEST_CV, MAX_TEST_CV);
    return;
  }
  MotorUnderTest *mt = start(m);
  if (!mt) return;
  BLDCMotor *motor = mt->motor;
  motor->controller = MotionControlType::torque;
  motor->torque_controller = TorqueControlType::voltage;
  motor->voltage_limit = volts(MAX_TEST_CV);
  motor->voltage_sensor_align = volts(alignCv);
  int baseCv = vbusCentivolts(), minCv = baseCv;
  motor->enable();
  int init = motor->initFOC();
  bool ok = healthy(*mt, baseCv, &minCv);
  int velP = 0, velN = 0;
  if (init && ok) ok = spin(*mt, volts(cv), seconds * 1000UL, baseCv, &minCv, &velP);
  if (init && ok) ok = spin(*mt, -volts(cv), seconds * 1000UL, baseCv, &minCv, &velN);
  bool brk = mt->timer->SR & TIM_SR_BIF;
  allOff(*mt);
  rtt.printf("= FOC m=%c init=%d ok=%d dir=%d zero_mrad=%d vel_p=%d vel_n=%d min_cv=%d bif=%d\n", m ? 'L' : 'R', init,
             ok ? 1 : 0, (int)motor->sensor_direction, (int)(motor->zero_electric_angle * 1000.0f), velP, velN,
             minCv, brk ? 1 : 0);
}

void cmdStop() {
  for (int m = 0; m < 2; m++) {
    if (motors[m].ready) allOff(motors[m]);
  }
  rtt.printf("= STOP\n");
}
