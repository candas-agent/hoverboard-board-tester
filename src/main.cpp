/*
 * Gen 1 dual hoverboard mainboard tester: board firmware.
 *
 * The PC tool (tools/board_test.py) sends one command per line over SEGGER RTT (through the ST-Link) and reads
 * one result line starting with "= ". Messages for the operator start with "# ", errors with "! ".
 *
 * The power stage is not driven until a power stage command. Before that its pins stay inputs (reset state): high
 * side gate inputs have pull-downs and low side inputs are active low with a floating input = off (EFeru
 * schematic), so all MOSFETs stay off.
 *
 * Power stage commands (motor R = right / TIM1, L = left / TIM8):
 *   switch_test.cpp (stages 4a, 4b, timer registers): GATE, BRK, SW
 *   motor_test.cpp (stages 4c to 5, SimpleFOC): DRV, PAIR, OL, FOC, STOP
 * The two never run in the same start-up (powerMode).
 *
 * Logic commands:
 *   ?              identification: firmware version, MCU unique ID, CPUID, button level at start-up
 *   LED <0|1>      status LED
 *   IN             digital inputs: button, charger, break inputs, hall states
 *   ADC            raw 12-bit ADC values and bus voltage
 *   UART           USART2 <-> USART3 through the crossed cable, both directions
 *   BUZ <ms> <hz>  square wave on the buzzer (blocking)
 *   HALL <s>       watch the hall sensors for <s> seconds while the wheels are turned by hand
 *   OFF            release the power latch (the board switches off when the button is not pressed)
 */
#include "tester.h"
#include "board_f103_gen1_dual.h"

#define FW_NAME    "boardtest"
#define FW_VERSION 2

RTTStream rtt;
int powerMode = 0;
// button level read at the very start: high when the board was switched on with the button
static int bootButton = -1;
static HardwareSerial uart2(PIN_U2_RX, PIN_U2_TX);
static HardwareSerial uart3(PIN_U3_RX, PIN_U3_TX);

// ---------------------------------------------------------------------------
// Commands

static void cmdIdentify() {
  // unique ID: 96 bits at 0x1FFFF7E8 (RM0008, "Device electronic signature"), CPUID: Cortex-M3 SCB register
  const uint32_t *uid = (const uint32_t *)0x1FFFF7E8;
  rtt.printf("= ? fw=%s v=%d uid=%08lX%08lX%08lX cpuid=%08lX boot_button=%d\n", FW_NAME, FW_VERSION,
             (unsigned long)uid[0], (unsigned long)uid[1], (unsigned long)uid[2], (unsigned long)SCB->CPUID, bootButton);
}

static void cmdLed(int on) {
  digitalWrite(PIN_LED, on ? HIGH : LOW);
  rtt.printf("= LED %d\n", on ? 1 : 0);
}

// hall state as a 3-bit number: U = bit 0, V = bit 1, W = bit 2 (0 and 7 are invalid)
static int hallLeft() {
  return digitalRead(PIN_HALL_L_U) | (digitalRead(PIN_HALL_L_V) << 1) | (digitalRead(PIN_HALL_L_W) << 2);
}
static int hallRight() {
  return digitalRead(PIN_HALL_R_U) | (digitalRead(PIN_HALL_R_V) << 1) | (digitalRead(PIN_HALL_R_W) << 2);
}
int hallState(int motor) { return motor ? hallLeft() : hallRight(); }

int motorIndex(const char *name) {
  if (name == nullptr) return -1;
  if (strcmp(name, "R") == 0) return 0;
  if (strcmp(name, "L") == 0) return 1;
  return -1;
}

const uint32_t GATE_PINS[2][6] = {
  {PIN_R_UH, PIN_R_VH, PIN_R_WH, PIN_R_UL, PIN_R_VL, PIN_R_WL},
  {PIN_L_UH, PIN_L_VH, PIN_L_WH, PIN_L_UL, PIN_L_VL, PIN_L_WL},
};

void readGates(int motor, char *out) {
  for (int i = 0; i < 6; i++) out[i] = digitalRead(GATE_PINS[motor][i]) ? '1' : '0';
  out[6] = 0;
}

bool enableMainOutput(TIM_TypeDef *timer) {
  timer->BDTR |= TIM_BDTR_MOE;
  // MOE reads back 0 right after the write and 1 a few microseconds later (STM32F103 6427, stage 4a 2026-12-01:
  // BDTR 1C00 at once, 9C00 after 5 us, no break flag): wait before judging
  delayMicroseconds(5);
  return (timer->BDTR & TIM_BDTR_MOE) != 0;
}

int vbusCentivolts() {
  // centivolts: printf has no float support in this core (newlib nano)
  return (int)(analogRead(PIN_VBUS) * 3.3f / 4095.0f * VBUS_GAIN * 100.0f);
}

static void cmdInputs() {
  rtt.printf("= IN button=%d charger=%d break_l=%d break_r=%d hall_l=%d hall_r=%d\n",
             digitalRead(PIN_BUTTON), digitalRead(PIN_CHARGER),
             digitalRead(PIN_BREAK_LEFT), digitalRead(PIN_BREAK_RIGHT), hallLeft(), hallRight());
}

static void cmdAdc() {
  int vbus = analogRead(PIN_VBUS);
  int centivolts = (int)(vbus * 3.3f / 4095.0f * VBUS_GAIN * 100.0f);
  rtt.printf("= ADC vbus=%d dc_l=%d dc_r=%d button=%d vds_lu=%d vds_lv=%d vds_ru=%d vds_rv=%d vbus_cv=%d\n",
             vbus, analogRead(PIN_DC_LEFT), analogRead(PIN_DC_RIGHT), analogRead(PIN_BUTTON),
             analogRead(PIN_VDS_L_U), analogRead(PIN_VDS_L_V), analogRead(PIN_VDS_R_U), analogRead(PIN_VDS_R_V),
             centivolts);
  // analogRead left PA1 in analog mode, where digitalRead always reads 0: back to a digital input
  pinMode(PIN_BUTTON, INPUT);
}

// Sends a test pattern on one port and checks what the other port receives.
// Returns the number of bytes received correctly (32 = all good).
static int uartTransfer(HardwareSerial &tx, HardwareSerial &rx, HardwareSerial &other, int *echo) {
  // 32 bytes: the RX ring buffer (SERIAL_RX_BUFFER_SIZE 64, core HardwareSerial.h) holds at most 63
  const int n = 32;
  while (rx.available()) rx.read();
  while (other.available()) other.read();
  for (int i = 0; i < n; i++) tx.write((uint8_t)(i * 37 + 5));  // all bit patterns change from byte to byte
  tx.flush();
  delay(10);  // 32 bytes at 115200 baud take ~2.8 ms
  int good = 0;
  for (int i = 0; i < n && rx.available(); i++) {
    if (rx.read() == (uint8_t)(i * 37 + 5)) good++;
  }
  while (rx.available()) rx.read();
  // bytes on the sending port's own RX: TX and RX shorted, or the cable is not crossed
  *echo = 0;
  while (other.available()) { other.read(); (*echo)++; }
  return good;
}

static void cmdUart() {
  int echo2, echo3;
  int ok23 = uartTransfer(uart2, uart3, uart2, &echo2);
  int ok32 = uartTransfer(uart3, uart2, uart3, &echo3);
  rtt.printf("= UART u2_to_u3=%d u3_to_u2=%d echo_u2=%d echo_u3=%d of=32\n", ok23, ok32, echo2, echo3);
}

static void cmdBuzzer(int ms, int hz) {
  if (ms <= 0 || ms > 3000 || hz < 100 || hz > 10000) {
    rtt.printf("! BUZ <ms 1..3000> <hz 100..10000>\n");
    return;
  }
  uint32_t half = 500000UL / hz;
  uint32_t t0 = millis();
  while (millis() - t0 < (uint32_t)ms) {
    digitalWrite(PIN_BUZZER, HIGH);
    delayMicroseconds(half);
    digitalWrite(PIN_BUZZER, LOW);
    delayMicroseconds(half);
  }
  rtt.printf("= BUZ %d %d\n", ms, hz);
}

// Records which hall states were seen and how many changes happened, for each motor.
static void cmdHall(int seconds) {
  if (seconds <= 0 || seconds > 60) {
    rtt.printf("! HALL <seconds 1..60>\n");
    return;
  }
  int seenL = 0, seenR = 0, changesL = 0, changesR = 0;
  int lastL = hallLeft(), lastR = hallRight();
  uint32_t t0 = millis();
  while (millis() - t0 < (uint32_t)seconds * 1000UL) {
    int l = hallLeft(), r = hallRight();
    seenL |= 1 << l;
    seenR |= 1 << r;
    if (l != lastL) { changesL++; lastL = l; }
    if (r != lastR) { changesR++; lastR = r; }
  }
  // seen: bit k set = state k seen. 0x7E = the 6 valid states, bits 0 and 7 = invalid states
  rtt.printf("= HALL seen_l=0x%02X seen_r=0x%02X changes_l=%d changes_r=%d\n", seenL, seenR, changesL, changesR);
}

static void cmdOff() {
  rtt.printf("= OFF\n");
  delay(20);  // let the probe read the answer first
  digitalWrite(PIN_LATCH, LOW);
}

// ---------------------------------------------------------------------------

static void runCommand(char *line) {
  char *cmd = strtok(line, " ");
  if (cmd == nullptr) return;
  // up to 6 words after the command, as numbers (0 when missing). Power stage commands start with the motor
  // letter: their numbers are the words after it.
  char *words[6] = {};
  int n[6] = {};
  for (int i = 0; i < 6; i++) {
    words[i] = strtok(nullptr, " ");
    n[i] = words[i] ? atoi(words[i]) : 0;
  }
  int n1 = n[0], n2 = n[1];
  int motor = motorIndex(words[0]);
  const int *after = &n[1];

  if (strcmp(cmd, "?") == 0) cmdIdentify();
  else if (strcmp(cmd, "LED") == 0) cmdLed(n1);
  else if (strcmp(cmd, "IN") == 0) cmdInputs();
  else if (strcmp(cmd, "ADC") == 0) cmdAdc();
  else if (strcmp(cmd, "UART") == 0) cmdUart();
  else if (strcmp(cmd, "BUZ") == 0) cmdBuzzer(n1, n2);
  else if (strcmp(cmd, "HALL") == 0) cmdHall(n1);
  else if (strcmp(cmd, "OFF") == 0) cmdOff();
  else if (strcmp(cmd, "GATE") == 0) cmdGate(motor, after);
  else if (strcmp(cmd, "BRK") == 0) cmdBreak(n);
  else if (strcmp(cmd, "SW") == 0) cmdSwitch(motor, after);
  else if (strcmp(cmd, "DRV") == 0) cmdDriver(motor, after);
  else if (strcmp(cmd, "PAIR") == 0) cmdPair(motor, after);
  else if (strcmp(cmd, "OL") == 0) cmdOpenLoop(motor, after);
  else if (strcmp(cmd, "FOC") == 0) cmdFoc(motor, after);
  else if (strcmp(cmd, "STOP") == 0) cmdStop();
  else rtt.printf("! unknown command: %s\n", cmd);
}

void setup() {
  // first: hold the logic supply on, the button may be released at any time
  pinMode(PIN_LATCH, OUTPUT);
  digitalWrite(PIN_LATCH, HIGH);
  pinMode(PIN_BUTTON, INPUT);
  bootButton = digitalRead(PIN_BUTTON);

  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_CHARGER, INPUT_PULLUP);
  pinMode(PIN_BREAK_LEFT, INPUT);
  pinMode(PIN_BREAK_RIGHT, INPUT);
  pinMode(PIN_HALL_L_U, INPUT);
  pinMode(PIN_HALL_L_V, INPUT);
  pinMode(PIN_HALL_L_W, INPUT);
  pinMode(PIN_HALL_R_U, INPUT);
  pinMode(PIN_HALL_R_V, INPUT);
  pinMode(PIN_HALL_R_W, INPUT);
  analogReadResolution(12);

  uart2.begin(115200);
  uart3.begin(115200);

  rtt.printf("# %s v%d ready\n", FW_NAME, FW_VERSION);
}

void loop() {
  static char line[48];
  static int len = 0;
  while (rtt.available()) {
    char c = rtt.read();
    if (c == '\r') continue;
    if (c == '\n') {
      line[len] = 0;
      runCommand(line);
      len = 0;
    } else if (len < (int)sizeof(line) - 1) {
      line[len++] = c;
    }
  }
}
