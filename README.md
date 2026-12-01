# hoverboard-board-tester

Automated test bench for **dual-motor (gen 1) hoverboard mainboards** (STM32F103RC/VC, GD32F103RC): find out which
boards are good, repairable or dead, and keep a per-board history across repairs.

Status: stages 1 to 3 checked on boards. Stages 4a to 5 (MOSFETs, motors, FOC) written, **not tested on hardware
yet**; stages 4b to 5 run on STM32 boards only for now.

## How it works
- The board is identified by the MCU 96-bit unique ID read over SWD (ST-Link). A new board is detected when it is
  plugged, and gets a short mark to write on it with a pen. A known board shows its history and the tool proposes to
  resume at the first stage that did not pass (e.g. after a repair).
- A **locked** board (read protection, usually the original firmware) is never erased from the terminal: it stops.
  The web page offers to unlock it, board by board, only after the operator typed `UNLOCK` (this erases the original
  firmware for good). The UID of a locked board cannot be read: it gets a temporary mark (`X-01`...) until unlocked.
- The test firmware (`src/main.cpp`, power stage commands in `src/switch_test.cpp` and `src/motor_test.cpp`) answers
  commands over SEGGER RTT through the ST-Link, so the USARTs are free to
  be tested. The host tool (`tools/board_test.py`) drives the sequence and asks the operator for the manual steps,
  in a terminal or from a web page (`tools/web.py`) opened on another computer of the local network.
- Results are appended to a CSV file kept out of the repository (one row per board and session).

| Stage | Setup | Checks |
|---|---|---|
| 1 diode | nothing powered | diode test of the power stage with a multimeter (entered by hand) |
| 2 logic | supply off, ST-Link 3.3 V | flash, LED, charger input, overcurrent inputs, USART2 ↔ USART3, ADC values |
| 3 power | ST-Link 3.3 V wire removed, supply 24 V / 300 mA (the power button needs ~20 V or more) | idle current, button and power latch, bus voltage, buzzer, hall sensors, switch-off |
| 4a gates | supply off, ST-Link 3.3 V | each of the 12 gate driver inputs driven by its timer and read back; overcurrent inputs PA6 / PB12 forced low: which timer breaks, outputs off during the break |
| 4b switches | 24 V / 100 mA, motors plugged or not | each MOSFET alone, duty ramp 5 → 95 % stopped as soon as the bus voltage (PC2) drops: a shorted leg (motor plugged: the short is somewhere on that motor; unplugged: on that leg) |
| 4c motors | 24 V / 1 A, motors plugged, wheels free | 6 high/low pairs: 6 distinct hall states (every MOSFET conducts); open loop both ways |
| 5 foc | 24 V / 2 A, same | SimpleFOC `initFOC()`, then voltage torque control both ways |

Stages 4a and 4b write the timer registers (one MOSFET at a time is not a state SimpleFOC is made for, and its
`driver.init()` turns the low sides of these boards on until the first `setPwm`). Stages 4c and 5 use SimpleFOC,
pinned to a branch where the outputs go to their off level after a break (Candas1/simplefoc-work#60).
Some thresholds are provisional (marked in `tools/board_test.py`).

## Wiring
- ST-Link on the SWD header: SWDIO, GND, SWCLK, and 3V3 for stages 2 and 4a only.
- Crossed cable between the two side connectors, two wires: USART2 TX (PA2) → USART3 RX (PB11), USART3 TX (PB10) →
  USART2 RX (PA3). No GND wire: both connectors are on the same board, so their GND pins are already the same net.
  **Do not connect pin 1** (+VSW, logic supply from the bus).
- Both motors (phases and hall sensors) plugged for stage 3 and later (phases may be unplugged in stage 4b to locate a short).

## Usage
Build the firmware (GitHub Actions, or `pio run -e boardtest_f103`), then:

```
python -m venv .venv
.venv\Scripts\pip install -r tools\requirements.txt
.venv\Scripts\python tools\board_test.py --elf .pio\build\boardtest_f103\firmware.elf --csv C:\path\to\board-tests.csv
```

### Web page
The same sequence, driven from a browser: questions with Yes/No buttons or input fields, live log, results table.
Python standard library only. One test at a time (one ST-Link); if the browser is closed, the test waits.

```
.venv\Scripts\python tools\web.py --elf <firmware.elf> --csv <board-tests.csv> --host <this PC's LAN address>
```

or double-click `start-web.bat` (settings at its top, or in `start-web.local.bat`, not in git). Then open
`http://<address>:8080/`. There is no password: listen on the local network address only, never on a public
network. At the first start, Windows may ask about the firewall: allow **private networks** only.

If the ST-Link stops being detected (LED blinking, "No connected debug probes"), `usb-reset.bat` restarts its USB
hub instead of restarting Windows (administrator prompt; the hub is `USB_HUB` in `start-web.local.bat`).

Try the page without a probe: `python tools\web.py --fake` (simulated boards: the first one is locked) and open
`http://127.0.0.1:8080/`.

## Safety
The power stage is always connected to the supply: use a current-limited bench supply and check the MOSFETs with a
multimeter (diode mode) before powering a damaged board. A current limit does not limit the discharge of the bus
capacitors into a shorted leg. Never connect the ST-Link 3.3 V while the board is supplied.

## License
MIT
