/*
 * Stages 4a and 4b: the 12 MOSFETs one at a time, through the timer registers.
 *
 * Not SimpleFOC: a single switch on is not a state the library is made for, and its driver.init() turns the three
 * low sides of these boards on (active low) until the first setPwm (Candas1/simplefoc-work#59). SimpleFOC is used
 * from stage 4c on (motor_test.cpp), never in the same start-up as these tests.
 *
 * Only the gate pin under test is given to the timer (alternate function); the 11 others stay GPIO outputs at
 * their off level. The timer runs at 16 kHz, edge aligned, PWM mode 1: the output is active while CNT < CCR.
 *   high side: CCxE=1, CCxP=0 (active high)
 *   low side:  CCxNE=1 alone, CCxNP=1 (active low). RM0008 Table 83 (CCxE=0, CCxNE=1, MOE=1): OCxN = OCxREF xor
 *              CCxNP, so the low side is on while CNT < CCR like the high side. NOT VERIFIED: stage 4a checks it
 *              (duty 0 = off, duty 1000 = on) before any power test.
 * Break: BKE=1, BKP=0 (the overcurrent comparators pull PA6 / PB12 low), AOE=0 (re-armed by software only),
 * OSSI=1 with idle levels high 0 / low 1: after a break the timer drives its outputs off.
 *
 * Commands:
 *   GATE <R|L> <switch> <duty>   LOGIC ONLY (refused above 5 V): one switch at duty/1000 for 2 ms, the 12 gate
 *                                pins read back, then off. switch: 0 1 2 = U V W high, 3 4 5 = U V W low.
 *   BRK <pins> <switch>          LOGIC ONLY: switch <switch> of both motors on (duty 1000), then pins forced low
 *                                (1 = PA6, 2 = PB12, 3 = both): which timer breaks, gate levels during the break.
 *   SW <R|L> <switch> <drop>     POWER: duty ramp 5 % -> 95 % (20 ms per 5 % step), stops as soon as PC2 drops more
 *                                than <drop> centivolts below its level before the test, or the break fires.
 *                                A high side first gets ~5 ms of its low side on to charge the bootstrap capacitor.
 */
#include "tester.h"
#include "board_f103_gen1_dual.h"

static TIM_TypeDef *const TIMERS[2] = {TIM1, TIM8};
static const uint32_t PWM_HZ = 16000;
static const int LOGIC_MAX_CV = 500;    // GATE and BRK only while the board is on the ST-Link 3.3 V alone
static const int POWER_MIN_CV = 1000;   // SW only with the supply on
static const int RAMP_START = 50, RAMP_END = 950, RAMP_STEP = 50;   // duty in 1/1000
static const uint32_t RAMP_STEP_MS = 20;
static const uint32_t BOOTSTRAP_MS = 5;

static bool isLow(int sw) { return sw >= 3; }

static void gateOff(uint32_t pin, bool low) {
  // output register first, then the mode: the pin never drives the on level
  digitalWrite(pin, low ? HIGH : LOW);
  pinMode(pin, OUTPUT);
}

// all 12 gate pins: GPIO outputs at their off level
static void allGatesOff() {
  for (int m = 0; m < 2; m++)
    for (int s = 0; s < 6; s++) gateOff(GATE_PINS[m][s], isLow(s));
}

static void setPinAlternate(uint32_t pin, bool alternate) {
  PinName p = digitalPinToPinName(pin);
  // F1: alternate function push-pull or general purpose push-pull, 10 MHz (stm32f1xx_ll_gpio.h)
  LL_GPIO_SetPinMode(digitalPinToPort(pin), STM_LL_GPIO_PIN(p), alternate ? LL_GPIO_MODE_ALTERNATE : LL_GPIO_MODE_OUTPUT);
}

static void setCompare(TIM_TypeDef *t, int channel, uint32_t value) {
  if (channel == 0) t->CCR1 = value;
  else if (channel == 1) t->CCR2 = value;
  else t->CCR3 = value;
}

static uint32_t dutyToCompare(TIM_TypeDef *t, int duty) {
  // 1000 gives ARR + 1: CCR > ARR keeps the output active all the time
  return (uint32_t)duty * (t->ARR + 1) / 1000;
}

// Timer set up with all outputs disabled and MOE = 0. Every set-up starts from here.
static void timerSetup(int m) {
  TIM_TypeDef *t = TIMERS[m];
  if (m == 0) __HAL_RCC_TIM1_CLK_ENABLE();
  else __HAL_RCC_TIM8_CLK_ENABLE();
  t->BDTR = 0;   // MOE = 0 first
  t->CR1 = 0;
  t->CCER = 0;
  t->PSC = 0;
  // TIM1 / TIM8 are on APB2, whose prescaler is 1 here: timer clock = SystemCoreClock
  t->ARR = SystemCoreClock / PWM_HZ - 1;
  t->CCMR1 = (6 << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE | (6 << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;
  t->CCMR2 = (6 << TIM_CCMR2_OC3M_Pos) | TIM_CCMR2_OC3PE;
  t->CCR1 = t->CCR2 = t->CCR3 = 0;
  // idle levels (MOE = 0, e.g. after a break): high sides 0, low sides 1 = all off
  t->CR2 = TIM_CR2_OIS1N | TIM_CR2_OIS2N | TIM_CR2_OIS3N;
  t->EGR = TIM_EGR_UG;
  t->SR = 0;
  t->BDTR = TIM_BDTR_OSSR | TIM_BDTR_OSSI | TIM_BDTR_BKE;
  t->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
}

// registers read by the last switchStart (reported by GATE: diagnosis of the MOE set-up)
static uint32_t bdtrNow, bdtrLater, srLater;

// One switch given to the timer at duty 0. False if the break input is active (MOE cannot be set).
static bool switchStart(int m, int sw) {
  TIM_TypeDef *t = TIMERS[m];
  int channel = sw % 3;
  timerSetup(m);
  t->CCER = isLow(sw) ? (TIM_CCER_CC1NE | TIM_CCER_CC1NP) << (4 * channel) : TIM_CCER_CC1E << (4 * channel);
  t->BDTR |= TIM_BDTR_MOE;
  bdtrNow = t->BDTR;
  delayMicroseconds(5);   // MOE did not read back at once on 6427 (4a, 2026-12-01): read it again a bit later
  bdtrLater = t->BDTR;
  srLater = t->SR;
  if (!(bdtrLater & TIM_BDTR_MOE)) return false;
  setPinAlternate(GATE_PINS[m][sw], true);
  return true;
}

static void switchDuty(int m, int sw, int duty) {
  setCompare(TIMERS[m], sw % 3, dutyToCompare(TIMERS[m], duty));
}

static void switchStop(int m, int sw) {
  TIM_TypeDef *t = TIMERS[m];
  t->BDTR &= ~TIM_BDTR_MOE;   // outputs to their idle (off) level at once
  gateOff(GATE_PINS[m][sw], isLow(sw));
  setPinAlternate(GATE_PINS[m][sw], false);
  t->CCER = 0;
  setCompare(t, sw % 3, 0);
}

static bool breakFlag(int m) { return (TIMERS[m]->SR & TIM_SR_BIF) != 0; }

static bool enterRegisterTests() {
  if (powerMode == 2) {
    rtt.printf("! SimpleFOC already ran since start-up: reset the board first\n");
    return false;
  }
  if (powerMode == 0) allGatesOff();
  powerMode = 1;
  return true;
}

void cmdGate(int m, const int *n) {
  int sw = n[0], duty = n[1];
  if (m < 0 || sw < 0 || sw > 5 || duty < 0 || duty > 1000) {
    rtt.printf("! GATE <R|L> <switch 0..5> <duty 0..1000>\n");
    return;
  }
  if (vbusCentivolts() > LOGIC_MAX_CV) {
    rtt.printf("! GATE is a logic test: supply must be OFF\n");
    return;
  }
  if (!enterRegisterTests()) return;
  bool started = switchStart(m, sw);
  switchDuty(m, sw, duty);
  delay(2);   // CCR is preloaded: a few PWM periods
  char gr[7], gl[7];
  readGates(0, gr);
  readGates(1, gl);
  switchStop(m, sw);
  rtt.printf("= GATE m=%c sw=%d duty=%d moe=%d gates_r=%s gates_l=%s bdtr=%04lX bdtr5us=%04lX sr=%04lX\n",
             m ? 'L' : 'R', sw, duty, started ? 1 : 0, gr, gl, (unsigned long)bdtrNow, (unsigned long)bdtrLater,
             (unsigned long)srLater);
}

void cmdBreak(const int *n) {
  int pins = n[0], sw = n[1];
  if (pins < 1 || pins > 3 || sw < 0 || sw > 5) {
    rtt.printf("! BRK <1 PA6 | 2 PB12 | 3 both> <switch 0..5>\n");
    return;
  }
  if (vbusCentivolts() > LOGIC_MAX_CV) {
    rtt.printf("! BRK is a logic test: supply must be OFF\n");
    return;
  }
  if (!enterRegisterTests()) return;
  // the same switch of both motors on all the time
  // both timers set up (each set-up clears its break flag), even if the first one fails
  bool startedR = switchStart(0, sw);
  bool startedL = switchStart(1, sw);
  bool started = startedR && startedL;
  switchDuty(0, sw, 1000);
  switchDuty(1, sw, 1000);
  delay(2);
  // the comparator outputs are pulled up and pulled low by an NPN: driving them low is safe
  if (pins & 1) { digitalWrite(PA6, LOW); pinMode(PA6, OUTPUT); }
  if (pins & 2) { digitalWrite(PB12, LOW); pinMode(PB12, OUTPUT); }
  delay(1);
  bool brk1 = breakFlag(0), brk8 = breakFlag(1);
  char gr[7], gl[7];
  readGates(0, gr);
  readGates(1, gl);
  pinMode(PA6, INPUT);
  pinMode(PB12, INPUT);
  switchStop(0, sw);
  switchStop(1, sw);
  rtt.printf("= BRK pins=%d sw=%d started=%d tim1=%d tim8=%d gates_r=%s gates_l=%s\n", pins, sw, started ? 1 : 0,
             brk1 ? 1 : 0, brk8 ? 1 : 0, gr, gl);
}

// Watches PC2 and the break flag for ms milliseconds. False as soon as PC2 drops more than drop_cv below base_cv
// or the break fires.
static bool watch(int m, int baseCv, int dropCv, uint32_t ms, int *minCv) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    int v = vbusCentivolts();
    if (v < *minCv) *minCv = v;
    if (baseCv - v > dropCv || breakFlag(m)) return false;
  }
  return true;
}

void cmdSwitch(int m, const int *n) {
  int sw = n[0], dropCv = n[1];
  if (m < 0 || sw < 0 || sw > 5 || dropCv < 10) {
    rtt.printf("! SW <R|L> <switch 0..5> <drop centivolts >= 10>\n");
    return;
  }
  int baseCv = 0;
  for (int i = 0; i < 16; i++) baseCv += vbusCentivolts();
  baseCv /= 16;
  if (baseCv < POWER_MIN_CV) {
    rtt.printf("! SW needs the supply ON (PC2 %d cV)\n", baseCv);
    return;
  }
  if (!enterRegisterTests()) return;
  int minCv = baseCv;
  bool ok = true;
  timerSetup(m);   // clears the break flag watched during the bootstrap
  if (!isLow(sw)) {
    // bootstrap: the low side of the same phase on (GPIO), then off before the high side starts
    uint32_t lowPin = GATE_PINS[m][sw + 3];
    digitalWrite(lowPin, LOW);
    ok = watch(m, baseCv, dropCv, BOOTSTRAP_MS, &minCv);
    digitalWrite(lowPin, HIGH);
    delayMicroseconds(5);
  }
  int duty = 0;
  if (ok && !switchStart(m, sw)) ok = false;
  for (int d = RAMP_START; ok && d <= RAMP_END; d += RAMP_STEP) {
    duty = d;
    switchDuty(m, sw, d);
    ok = watch(m, baseCv, dropCv, RAMP_STEP_MS, &minCv);
  }
  bool brk = breakFlag(m);
  switchStop(m, sw);
  rtt.printf("= SW m=%c sw=%d ok=%d duty=%d base_cv=%d min_cv=%d bif=%d\n", m ? 'L' : 'R', sw, ok ? 1 : 0, duty,
             baseCv, minCv, brk ? 1 : 0);
}
