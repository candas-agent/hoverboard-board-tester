# hoverboard-board-tester

Automated test bench for **dual-motor (gen 1) hoverboard mainboards** (STM32F103RC/VC, GD32F103RC): find out which
boards are good, repairable or dead, and keep a per-board history across repairs.

Status: **planning**, nothing usable yet.

## Planned
- Board identified by the MCU 96-bit unique ID read over SWD (ST-Link): a new board is detected when plugged, a known
  board shows its history and can resume from the failed step after a repair.
- Test firmware based on [SimpleFOC](https://github.com/simplefoc/Arduino-FOC), driven from a Python host script:
  - power-up checks with a current-limited lab supply (bus voltage read by the board itself);
  - MOSFETs switched one at a time to find shorts, then high/low pairs with a motor (DC shunt and phase current amps);
  - hall sensors, power button and latch, buzzer, LED, USART2 ↔ USART3 loopback cable;
  - open-loop spin, then a short FOC run on both motors.
- Results appended to a local CSV (one row per board and run).

## Safety
The power stage is always connected to the supply: use a current-limited bench supply and check the MOSFETs with a
multimeter (diode mode) before powering a damaged board.
