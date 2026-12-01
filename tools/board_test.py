"""
Gen 1 dual hoverboard mainboard tester: runs the test sequence on each board plugged on the ST-Link and keeps the
results in a CSV file (one row per session, the MCU unique ID is the board key).

    python tools/board_test.py --elf <firmware.elf> [--csv C:/Dev/notes/board-tests.csv]

The tool waits for a board, identifies it (read-only), shows its history if it was tested before, and proposes to
start at the first stage that is not passed yet (e.g. after a repair). Then it waits for the next board.

Stages (the operator is asked before each one, and can skip it):
  1 diode   power off: diode test of the power stage with a multimeter, entered by hand
  2 logic   supply OFF, board powered by the ST-Link 3.3 V: flash, LED, charger input, break inputs, UART loopback
  3 power   ST-Link 3.3 V wire REMOVED, lab supply 24 V / 300 mA: idle current, button and latch, bus voltage,
            buzzer, hall sensors, switch off by the latch
  4a gates  supply OFF, ST-Link 3.3 V: each of the 12 gate driver inputs driven by the timer and read back, break
            inputs PA6 / PB12 forced low: which timer breaks, outputs off during the break
  4b switches  24 V / 100 mA, motors plugged or not: each MOSFET alone, duty ramp stopped as soon as PC2 drops (short)
  4c motors 24 V / 1 A, motors plugged, wheels free: 6 high/low pairs (6 distinct hall states), open loop both ways
  5 foc     24 V / 2 A: initFOC, then voltage torque control both ways
Stages 4a and 4b write the timer registers (one MOSFET at a time), 4c and 5 use SimpleFOC (src/motor_test.cpp).
Stages 4b to 5 run on STM32 boards only for now (GD32 later, owner decision).

Safety: a locked board (read protection) is never erased from the terminal: it stops and the owner decides.
The web page (web.py) can unlock it, only after the operator typed UNLOCK for that board.

The questions go through an Operator (operator_io.py): the terminal here, or the web page with web.py.
"""
import argparse
import csv
import datetime
import os
import shutil
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import swd  # noqa: E402
from operator_io import ConsoleOperator  # noqa: E402

FW_VERSION = "5"            # test firmware version expected (src/main.cpp FW_VERSION)
SUPPLY = "24 V / 300 mA"    # stage 3 supply. The power button only works from ~20 V: pressed, it puts
                            # BATT x 2k/(30k+2k) on D1 + base of Q1 (EFeru schematic, connectors and supplies
                            # sheets): 0.9 V measured at 15 V (board 6427), too low; 24 V works.
# PC2 reads the bus after the switch TIP127 Q2 (divider 30k/1k), before the regulator Q3 that makes +VSW (14.3 V
# measured). PROVISIONAL limits: PC2 read 2.0 V below the supply at 15 V (3946) and 2.3 V below at 24 V (6427).
VBUS_BELOW_MAX = 3.0        # V, PC2 at most this much below the supply voltage entered
VBUS_ABOVE_MAX = 0.5        # V, PC2 at most this much above it
VSW_OFF_MAX = 1.0           # V on PC2 when the board is off
VSW_ON_MIN = 0.5            # fraction of the supply voltage on PC2 when the board is on (latch holds)
VSW_BOARD_ON = 10.0         # V on PC2: the board is already on (latch or button) at the start of a power stage
# Power button on PA1, through R2 51k from the button divider (~supply x 2/32: 1.5 V at 24 V, 0.91 V measured at
# 15 V). Below the digital input threshold of the MCU at 24 V, so it is read with the ADC (12 bits, 3.3 V).
BUTTON_ADC_MIN = 400        # ~0.32 V: pressed above, released below
HALL_ALL_STATES = 0x7E      # bits 1..6: the 6 valid hall states seen

# Stages 4a-5 (src/switch_test.cpp, src/motor_test.cpp). Thresholds marked PROVISIONAL are not verified yet: to be
# set from the first boards (6427).
GATES_OFF = "000111"        # gate pins U V W high, U V W low: highs 0, lows 1 (active low) = all off
SW_SUPPLY = "24 V / 100 mA"
SW_DROP_CV = 150            # PROVISIONAL: PC2 drop of 1.5 V during a ramp = short (6427: up to 0.58 V without short)
SW_ORDER = [3, 4, 5, 0, 1, 2]   # low sides first: a high side test turns its low side on (bootstrap)
SW_NAMES = ["UH", "VH", "WH", "UL", "VL", "WL"]
MOTOR_SUPPLY = "24 V / 1 A"
PAIRS = [(0, 1), (0, 2), (1, 2), (1, 0), (2, 0), (2, 1)]   # (high side phase, low side phase)
# The dead time (dead_zone 0.01335 of the 16 kHz period = 0.83 us) eats ~0.35 V at 26 V on each switching phase:
# 0.6 V pairs and 0.3 V open loop barely moved the wheel of 6427 (4c, 2026-12-01: halls 4,4,5,1,3,3, open loop 0
# changes). The supply sees duty x phase current only, far below its 1 A limit.
PAIR_CV = 150               # PROVISIONAL: 1.5 V
PAIR_MS = 500
OL_CV = 200                 # PROVISIONAL: open loop 2 V
OL_CRAD = 50                # 0.5 rad/s: 0.5 x 15 pole pairs / 2 pi x 6 = ~7 hall changes per second (2 rad/s: the wheel
                            # of 6427 only jerked at 1.5 V, no hall change)
OL_SECONDS = 3
OL_MIN_CHANGES = 10         # PROVISIONAL: hall changes, and net steps, in each direction (~21 expected in 3 s;
                            # 6427: 28 changes / 18 steps and 22 / -22: the rotor dithers on hall edges)
FOC_SUPPLY = "24 V / 2 A"
FOC_ALIGN_CV = 150          # PROVISIONAL: voltage_sensor_align 1.5 V (0.5 V would be lost in the dead time)
FOC_CV = 200                # PROVISIONAL: 2 V torque voltage
FOC_SECONDS = 5
FOC_MIN_CRAD = 100          # PROVISIONAL: 1 rad/s mean velocity, of the sign of the voltage

# one row per test session; empty = not run in that session
COLUMNS = ["date", "uid", "mark", "chip", "cpuid", "idcode", "flash_kb", "protection",
           "diode", "led", "charger", "break", "uart",
           "adc_dc_l", "adc_dc_r", "adc_vds",
           "idle_ma", "supply_v", "vbus_v", "vbus", "boot_button", "button", "latch", "buzzer",
           "hall_l", "hall_r", "latch_off",
           "gates_r", "gates_l", "brk_pins", "brk_off", "brk_map",
           "sw_r", "sw_l", "sw_detail",
           "pair_r", "pair_l", "ol_r", "ol_l", "motor_detail",
           "foc_r", "foc_l", "foc_detail", "result", "note"]

# PASS/FAIL columns of each stage, to find where to resume
STAGES = {
    "1": ("diode", ["diode"]),
    "2": ("logic", ["led", "charger", "break", "uart"]),
    "3": ("power", ["vbus", "boot_button", "button", "latch", "buzzer", "hall_l", "hall_r", "latch_off"]),
    "4a": ("gates", ["gates_r", "gates_l", "brk_pins", "brk_off"]),
    "4b": ("switches", ["sw_r", "sw_l"]),
    "4c": ("motors", ["pair_r", "pair_l", "ol_r", "ol_l"]),
    "5": ("foc", ["foc_r", "foc_l"]),
}
STAGE_IDS = list(STAGES)
# a power stage drives the MOSFETs: it runs only after the stage that checks what it relies on has passed
REQUIRES = {"4b": "4a", "4c": "4b", "5": "4c"}


def pass_fail(ok):
    return "PASS" if ok else "FAIL"


# ---------------------------------------------------------------------------
# CSV history

def load_history(path):
    if not os.path.exists(path):
        return []
    with open(path, newline="", encoding="utf-8", errors="replace") as f:
        return list(csv.DictReader(f))


def append_row(path, row):
    new_file = not os.path.exists(path)
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    if not new_file:
        with open(path, newline="", encoding="utf-8", errors="replace") as f:
            header = next(csv.reader(f), [])
        if header != COLUMNS:  # older file without the newer columns: rewritten once with all of them
            shutil.copyfile(path, path + ".bak")
            rows = load_history(path)
            with open(path, "w", newline="", encoding="utf-8") as f:
                w = csv.DictWriter(f, fieldnames=COLUMNS)
                w.writeheader()
                for r in rows:
                    w.writerow({k: r.get(k, "") for k in COLUMNS})
    with open(path, "a", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=COLUMNS)
        if new_file:
            w.writeheader()
        w.writerow({k: row.get(k, "") for k in COLUMNS})


def board_status(history, key):
    """Latest value of every column for one board (later sessions override earlier ones)."""
    status = {}
    for row in history:
        if row["uid"] == key or (not row["uid"] and row["mark"] == key):
            status.update({k: v for k, v in row.items() if v})
    return status


def make_mark(history, uid):
    """Short mark to write on the board with a pen: last hex digits of the UID, long enough to be unique.
    Boards whose UID cannot be read get X-01, X-02..."""
    if uid is None:
        used = {r["mark"] for r in history if r["mark"].startswith("X-")}
        n = 1
        while f"X-{n:02d}" in used:
            n += 1
        return f"X-{n:02d}"
    for row in history:
        if row["uid"] == uid:
            return row["mark"]
    others = {r["uid"] for r in history if r["uid"] and r["uid"] != uid}
    for length in range(4, len(uid) + 1):
        mark = uid[-length:]
        if not any(o.endswith(mark) for o in others):
            return mark
    return uid


def first_stage_to_run(status):
    for stage, (_, columns) in STAGES.items():
        if any(status.get(c) != "PASS" for c in columns):
            return stage
    return None


# ---------------------------------------------------------------------------
# Stages

def stage_diode(op, row, args):
    # the board is on the ST-Link 3.3 V (needed to identify it): it does not reach the power stage
    op.say("\n--- Stage 1: diode test (lab supply DISCONNECTED; the ST-Link can stay plugged)")
    op.say("  Multimeter in diode mode, on each of the 6 phases (3 per motor):")
    op.say("  phase -> GND, VBAT -> phase, VBAT -> GND: ~0.4-0.6 V expected one way, open the other way.")
    op.say("  A reading near 0 V is a short (MOSFET, gate driver or capacitor).")
    row["diode"] = pass_fail(op.ask_yes("  All readings correct?"))
    if row["diode"] == "FAIL":
        row["note"] += op.ask("  Which phase / reading?") + "; "


def stage_logic(op, row, args):
    op.say("\n--- Stage 2: logic (lab supply OFF, board powered by the ST-Link 3.3 V)")
    if not op.ask_yes("  Supply off and crossed UART cable plugged (without pin 1)?"):
        return False
    op.say("  flashing the test firmware...")
    ok, out = swd.flash(args.elf, args.probe)
    if not ok:
        op.say(out)
        row["note"] += "flash failed; "
        return False
    with swd.Firmware(args.elf, args.probe) as fw:
        if not check_firmware(op, fw, row):
            return False
        fw.command("LED 1")
        led_on = op.ask_yes("  Is the LED on?")
        fw.command("LED 0")
        led_off = op.ask_yes("  Is the LED off now?")
        row["led"] = pass_fail(led_on and led_off)

        inputs = fw.command("IN")
        # charger input has a pull-up: 1 when no charger is plugged
        row["charger"] = pass_fail(inputs["charger"] == "1")
        # overcurrent comparators are active low: 1 at rest (if they work on the 3.3 V alone, not verified)
        row["break"] = pass_fail(inputs["break_l"] == "1" and inputs["break_r"] == "1")
        if row["break"] == "FAIL":
            row["note"] += f"break_l={inputs['break_l']} break_r={inputs['break_r']} on 3.3 V; "

        uart = fw.command("UART")
        row["uart"] = pass_fail(uart["u2_to_u3"] == uart["of"] and uart["u3_to_u2"] == uart["of"]
                                and uart["echo_u2"] == "0" and uart["echo_u3"] == "0")
        if row["uart"] == "FAIL":
            row["note"] += "uart " + " ".join(f"{k}={v}" for k, v in uart.items() if k != "args") + "; "

        record_adc(fw, row)
    return True


def stage_power(op, row, args):
    # The MCU is first powered by the ST-Link 3.3 V. Once that wire is removed it often keeps running, powered
    # through the SWDIO / SWCLK lines. So the test never relies on the MCU starting by itself: it releases the
    # latch before the supply is switched on, and resets the MCU over SWD while the button is held.
    # PC2 (bus voltage divider) is after the TIP127 switch: ~0 V when the board is off.
    op.say(f"\n--- Stage 3: power (lab supply {SUPPLY})")
    if not op.ask_yes("  Supply OFF and the ST-Link 3.3 V wire still plugged?"):
        return False
    with swd.Firmware(args.elf, args.probe) as fw:
        if not check_firmware(op, fw, row):
            return False
        fw.command("OFF")  # latch released: the board stays off when the supply comes on

    if not op.ask_yes("  REMOVE the ST-Link 3.3 V wire now (keep GND, SWDIO, SWCLK). Both motors plugged, halls "
                      f"included. Supply set to {SUPPLY} but still OFF. Done?"):
        return False
    op.wait_ok("  Switch the lab supply ON now (the board stays off until the button is pressed).", button="Supply is ON")
    row["supply_v"] = op.ask_float("  Supply voltage shown on the supply [V]:")
    row["idle_ma"] = op.ask_float("  Current on the supply display, button NOT pressed [mA]:")
    if row["idle_ma"] > 20:
        op.say("  WARNING: current flows while the board is off (leak or short on the power stage)")
        row["note"] += f"idle {row['idle_ma']} mA; "
    if swd.board_present(args.probe):  # MCU still running, powered by the probe lines
        vsw_off = read_vsw(args)
        op.say(f"  bus after the TIP127 (PC2), button not pressed: {vsw_off:.2f} V (expected ~0)")
        if vsw_off > VSW_OFF_MAX:
            row["note"] += f"VSW {vsw_off:.2f} V while off (TIP127 leak?); "

    op.wait_ok("  Press the power button and KEEP IT PRESSED.", button="Holding it")
    if not wait_for(lambda: swd.board_present(args.probe), 10):
        op.say("  the MCU does not answer: no logic supply (button, TIP127, regulators?)")
        row["boot_button"] = "FAIL"
        return False
    swd.reset(args.probe)  # the firmware starts again with the button held: it reads it and sets the latch
    with swd.Firmware(args.elf, args.probe) as fw:
        ident = check_firmware(op, fw, row)
        if not ident:
            return False
        adc = fw.command("ADC")
        held = int(adc["button"]) >= BUTTON_ADC_MIN
        # the board started from the button alone (the MCU answers) and the MCU sees it pressed
        row["boot_button"] = pass_fail(held)
        op.say(f"  button pressed: PA1 ADC {adc['button']}, bus after the TIP127 (PC2) {vsw_volts(adc):.2f} V")

        op.wait_ok("  Release the button.", button="Released")
        adc = record_adc(fw, row)
        released = int(adc["button"]) < BUTTON_ADC_MIN
        row["button"] = pass_fail(held and released)
        if row["button"] == "FAIL":
            row["note"] += f"button ADC released {adc['button']}; "
        row["vbus_v"] = vsw_volts(adc)
        # the MCU answers even if the latch failed (probe lines): PC2 tells whether it holds
        row["latch"] = pass_fail(row["vbus_v"] > VSW_ON_MIN * row["supply_v"])
        if row["latch"] == "FAIL":
            op.say(f"  the bus after the TIP127 dropped to {row['vbus_v']:.2f} V: the latch does not hold the board on")
            return True
        row["vbus"] = pass_fail(-VBUS_BELOW_MAX <= row["vbus_v"] - row["supply_v"] <= VBUS_ABOVE_MAX)
        op.say(f"  bus voltage read by the board: {row['vbus_v']:.2f} V (supply {row['supply_v']} V)")

        fw.command("BUZ 500 2000", timeout=3)
        row["buzzer"] = pass_fail(op.ask_yes("  Did you hear the buzzer?"))

        op.wait_ok("  Hall sensors: click Start, then turn BOTH wheels by hand, slowly, for 15 seconds.",
                   button="Start")
        op.say("  turning wheels: 15 s...")
        hall = fw.command("HALL 15", timeout=20)
        for side in ("l", "r"):
            seen, changes = int(hall[f"seen_{side}"], 16), int(hall[f"changes_{side}"])
            row[f"hall_{side}"] = pass_fail(seen == HALL_ALL_STATES and changes >= 12)
            if row[f"hall_{side}"] == "FAIL":
                row["note"] += f"hall_{side} seen={hall[f'seen_{side}']} changes={changes}; "

        fw.command("OFF")
    time.sleep(1)
    # the board must be off. If the MCU still answers (probe lines), it measures PC2.
    vsw_after = read_vsw(args) if swd.board_present(args.probe) else 0.0
    row["latch_off"] = pass_fail(vsw_after <= VSW_OFF_MAX
                                 and op.ask_yes("  Board switched off (supply current back to the idle value)?"))
    if vsw_after > VSW_OFF_MAX:
        row["note"] += f"VSW {vsw_after:.2f} V after OFF; "
    return True


def expected_gates(sw):
    """Gate levels with only switch sw (0..5 = UH VH WH UL VL WL) on."""
    levels = list(GATES_OFF)
    levels[sw] = "0" if sw >= 3 else "1"
    return "".join(levels)


def stage_gates(op, row, args):
    op.say("\n--- Stage 4a: gate driver inputs and break (lab supply OFF, board powered by the ST-Link 3.3 V)")
    if not op.ask_yes("  Supply OFF and the ST-Link 3.3 V wire plugged?"):
        return False
    # flashed again: the test firmware may be older, and the register tests need a fresh start-up
    op.say("  flashing the test firmware...")
    ok, out = swd.flash(args.elf, args.probe)
    if not ok:
        op.say(out)
        row["note"] += "flash failed; "
        return False
    with swd.Firmware(args.elf, args.probe) as fw:
        if not check_firmware(op, fw, row):
            return False
        for m, motor in enumerate("RL"):
            bad = []
            for sw in range(6):
                # off at duty 0, then on at duty 1000; the other motor stays off
                for duty, expected in ((0, GATES_OFF), (1000, expected_gates(sw))):
                    g = fw.command(f"GATE {motor} {sw} {duty}")
                    got = (g["gates_r"], g["gates_l"])
                    want = (expected, GATES_OFF) if m == 0 else (GATES_OFF, expected)
                    if g["moe"] != "1" or got != want:
                        bad.append(f"{SW_NAMES[sw]}@{duty}:{got[0]}/{got[1]}")
            row[f"gates_{motor.lower()}"] = pass_fail(not bad)
            if bad:
                row["note"] += f"gates {motor} (R/L read): {' '.join(bad)}; "

        # which timer each break input stops (datasheet and 6427: PB12 = TIM1, PA6 = TIM8)
        timers = {}
        for pins, name in ((1, "PA6"), (2, "PB12")):
            b = fw.command(f"BRK {pins} 0")
            hit = [t.upper() for t in ("tim1", "tim8") if b[t] == "1"]
            timers[name] = "+".join(hit) or "none"
        row["brk_map"] = f"PA6={timers['PA6']} PB12={timers['PB12']}"
        row["brk_pins"] = pass_fail(sorted(timers.values()) == ["TIM1", "TIM8"])
        # both inputs low, with a high side (U, switch 0) then a low side (U, switch 3) on: all outputs must go off
        bad = []
        for sw in (0, 3):
            b = fw.command(f"BRK 3 {sw}")
            if not (b["tim1"] == "1" and b["tim8"] == "1" and b["gates_r"] == GATES_OFF and b["gates_l"] == GATES_OFF):
                bad.append(f"{SW_NAMES[sw]} on: tim1={b['tim1']} tim8={b['tim8']} R {b['gates_r']} L {b['gates_l']}")
        row["brk_off"] = pass_fail(not bad)
        op.say(f"  break inputs: {row['brk_map']}; outputs off during a break: {row['brk_off']}")
        if bad:
            row["note"] += "break both: " + ", ".join(bad) + "; "
    return True


def power_on(op, args, row, supply, setup):
    """Switches the board on for a power stage, the same way as stage 3: latch released before the supply comes
    on, MCU reset over SWD while the button is held. True when the board runs and the latch holds."""
    if not row.get("chip", "").startswith("STM32"):
        op.say(f"  stages 4b to 5 run on STM32 boards only for now (GD32 later): skipped ({row.get('chip')})")
        row["note"] += "stages 4b-5 skipped: not an STM32; "
        return False
    # Without the 3.3 V wire the tool only sees a board that is on: the operator switched it on to start here.
    if swd.board_present(args.probe):
        with swd.Firmware(args.elf, args.probe) as fw:
            if not check_firmware(op, fw, row):
                return False
            vsw = vsw_volts(fw.command("ADC"))
        if vsw > VSW_BOARD_ON:
            op.say(f"  board already on (bus after the TIP127: {vsw:.1f} V): no power-up sequence")
            if not op.ask_yes(f"  ST-Link 3.3 V wire removed? {setup}? Supply set to {supply} (CHECK THE CURRENT "
                              "LIMIT)?"):
                return False
            row["supply_v"] = op.ask_float("  Supply voltage shown on the supply [V]:")
            return True
    if not op.ask_yes("  Supply OFF?"):
        return False
    if swd.board_present(args.probe):  # MCU powered by the 3.3 V wire or the probe lines
        with swd.Firmware(args.elf, args.probe) as fw:
            fw.command("OFF")
    if not op.ask_yes(f"  ST-Link 3.3 V wire REMOVED (keep GND, SWDIO, SWCLK). {setup}. Supply set to {supply} (CHECK THE CURRENT LIMIT) "
                      "but still OFF. Done?"):
        return False
    op.wait_ok("  Switch the lab supply ON now (the board stays off until the button is pressed).", button="Supply is ON")
    row["supply_v"] = op.ask_float("  Supply voltage shown on the supply [V]:")
    op.wait_ok("  Press the power button and KEEP IT PRESSED.", button="Holding it")
    if not wait_for(lambda: swd.board_present(args.probe), 10):
        op.say("  the MCU does not answer: no logic supply")
        return False
    swd.reset(args.probe)  # fresh start-up: the firmware sets the latch, the power stage is not driven
    op.wait_ok("  Release the button.", button="Released")
    with swd.Firmware(args.elf, args.probe) as fw:
        if not check_firmware(op, fw, row):
            return False
        vsw = vsw_volts(fw.command("ADC"))
    if vsw < VSW_ON_MIN * row["supply_v"]:
        op.say(f"  the bus after the TIP127 is at {vsw:.2f} V: the latch does not hold the board on (stage 3)")
        return False
    return True


def power_off(op, args):
    """End of a power stage, also after an error: outputs off, latch released, supply off."""
    try:
        with swd.Firmware(args.elf, args.probe) as fw:
            stop = fw.command("STOP")
            if not gates_ok(stop):
                op.say(f"  WARNING: gates not off after STOP: R {stop['gates_r']} L {stop['gates_l']}")
            fw.command("OFF")
    except Exception as e:  # the operator switches the supply off anyway
        op.say(f"  could not stop the board over SWD: {e}")
    op.wait_ok("  Switch the supply OFF.", button="Done")


def gates_ok(answer):
    return answer["gates_r"] == GATES_OFF and answer["gates_l"] == GATES_OFF


def stage_switches(op, row, args):
    op.say(f"\n--- Stage 4b: each MOSFET alone (lab supply {SW_SUPPLY})")
    op.say("  A shorted MOSFET or gate driver shows as a drop of the bus voltage (PC2): the ramp stops at once.")
    # Motors may stay plugged (owner's choice): a switch alone makes no current path on a good board. But the
    # windings join the 3 phases: a short anywhere on that motor (e.g. V high) already shows when U low is tested.
    plugged = op.ask_yes("  Motor phase wires plugged? (no = unplugged: the failing switch is then located exactly)")
    if not power_on(op, args, row, SW_SUPPLY, "Motors as answered above"):
        return False
    try:
        with swd.Firmware(args.elf, args.probe) as fw:
            failed = None
            worst = 0   # largest PC2 drop of a passed ramp, centivolts: to set SW_DROP_CV
            for motor in "RL":
                for sw in SW_ORDER:
                    r = fw.command(f"SW {motor} {sw} {SW_DROP_CV}", timeout=5)
                    op.say(f"  {motor} {SW_NAMES[sw]}: ok={r['ok']} duty {r['duty']}/1000 PC2 "
                           f"{int(r['base_cv']) / 100:.2f} -> {int(r['min_cv']) / 100:.2f} V break {r['bif']}")
                    worst = max(worst, int(r["base_cv"]) - int(r["min_cv"]))
                    if r["ok"] != "1":
                        failed = (motor, sw, r)
                        break
                row[f"sw_{motor.lower()}"] = pass_fail(failed is None)
                if failed:
                    break
        if failed:
            motor, sw, r = failed
            row["sw_detail"] = (f"{motor} {SW_NAMES[sw]} duty {r['duty']}/1000 PC2 {int(r['base_cv']) / 100:.2f} -> "
                                f"{int(r['min_cv']) / 100:.2f} V break {r['bif']}")
            if plugged:
                row["sw_detail"] += f" (motor plugged: the short can be anywhere on motor {motor}, check with stage 1)"
            op.say(f"  FAIL: {row['sw_detail']}. Stopped: no other MOSFET switched on.")
        else:
            row["sw_detail"] = (f"12 switches, largest PC2 drop {worst / 100:.2f} V"
                                + (" (motors plugged)" if plugged else ""))
    finally:
        power_off(op, args)
    return True


def start_driver(op, fw, motor, row, details):
    """SimpleFOC driver of one motor; True when its outputs read off afterwards."""
    d = fw.command(f"DRV {motor} {int(row['supply_v'] * 100)}", timeout=5)
    if d["ok"] == "1" and gates_ok(d):
        return True
    details.append(f"{motor} driver: ok={d['ok']} gates R {d.get('gates_r')} L {d.get('gates_l')} (want {GATES_OFF})")
    op.say(f"  motor {motor}: {details[-1]}")
    return False


HALL_ORDER = [1, 3, 2, 6, 4, 5]   # hall states along one direction of rotation (motor_test.cpp HALL_INDEX)


def pairs_turn(halls):
    """True when the second round of pairs turned the rotor one electrical turn, in steps of 0 to 2 hall states.

    Each pair turns the field by 60 degrees. On 6427 the pair positions fall on hall edges: the state read moves
    by 0, 1 or 2 per pair (4c, 2026-12-02: 6,5,5,1,2,2), so 6 distinct states is not the test. A pair that makes
    no current (MOSFET not conducting) makes the rotor jump 180 degrees at the next pair: a step of 3."""
    if any(h not in HALL_ORDER for h in halls):
        return False
    index = [HALL_ORDER.index(h) for h in halls[len(PAIRS) - 1:]]   # last of round 1, then round 2
    steps = [(b - a + 6) % 6 for a, b in zip(index, index[1:])]
    steps = [s - 6 if s > 3 else s for s in steps]                   # -2..3
    if any(abs(s) > 2 for s in steps):
        return False
    # one electrical turn, +-1 for a first or last reading on a hall edge (6427 R: 5 steps on a good motor)
    return 5 <= abs(sum(steps)) <= 7 and not (min(steps) < 0 < max(steps))


def run_pairs(fw, motor):
    """The 6 pairs twice (round 1 sets the rotor), stopped at the first one that fails.
    Returns (all ok, hall states, failure text)."""
    halls = []
    for hi, lo in PAIRS + PAIRS:
        r = fw.command(f"PAIR {motor} {hi} {lo} {PAIR_CV} {PAIR_MS}", timeout=3)
        halls.append(int(r["hall"]))
        third = 3 - hi - lo
        g = r["gates"]
        # third phase off (high 0, low 1) and low side of <lo> on (0): PHASE_OFF is not trusted (#60)
        if r["ok"] != "1" or g[third] != "0" or g[third + 3] != "1" or g[lo + 3] != "0":
            return False, halls, (f"pair {hi}->{lo}: ok={r['ok']} break={r['bif']} gates {g} "
                                  f"PC2 {int(r['base_cv']) / 100:.2f} -> {int(r['min_cv']) / 100:.2f} V"
                                  + (f" (bus dropped: supply current limit below {MOTOR_SUPPLY}?)"
                                     if r["ok"] != "1" and r["bif"] == "0" else ""))
    return True, halls, ""


def stage_motors(op, row, args):
    op.say(f"\n--- Stage 4c: motors (lab supply {MOTOR_SUPPLY})")
    if not power_on(op, args, row, MOTOR_SUPPLY, "Both motors plugged (phases and halls), wheels FREE to turn"):
        return False
    details = []
    try:
        with swd.Firmware(args.elf, args.probe) as fw:
            for motor in "RL":
                side = motor.lower()
                row[f"pair_{side}"] = row[f"ol_{side}"] = "FAIL"
                if not start_driver(op, fw, motor, row, details):
                    break
                # each pair aligns the rotor on its own position: 6 distinct hall states when every MOSFET conducts
                ok, halls, failure = run_pairs(fw, motor)
                row[f"pair_{side}"] = pass_fail(ok and pairs_turn(halls))
                details.append(f"{motor} halls {','.join(map(str, halls))} {failure}".strip())
                if not ok:
                    op.say(f"  motor {motor}: {details[-1]}. Stopped.")
                    break
                # open loop both ways: hall changes in sequence, opposite directions
                runs = []
                for sign in (1, -1):
                    r = fw.command(f"OL {motor} {OL_CV} {sign * OL_CRAD} {OL_SECONDS}", timeout=OL_SECONDS + 3)
                    runs.append(r)
                    if r["ok"] != "1":
                        break
                good = len(runs) == 2 and all(
                    r["ok"] == "1" and int(r["invalid"]) == 0 and int(r["changes"]) >= OL_MIN_CHANGES
                    and abs(int(r["steps"])) >= OL_MIN_CHANGES for r in runs)
                row[f"ol_{side}"] = pass_fail(good and int(runs[0]["steps"]) * int(runs[1]["steps"]) < 0)
                details.append(f"{motor} open loop " + " ".join(
                    f"steps/changes {r['steps']}/{r['changes']} ok={r['ok']} break={r['bif']}" for r in runs))
                op.say(f"  motor {motor}: pairs {row[f'pair_{side}']}, open loop {row[f'ol_{side}']} ({details[-1]})")
                if row[f"ol_{side}"] == "FAIL":
                    break
    finally:
        row["motor_detail"] = "; ".join(details)
        power_off(op, args)
    return True


def stage_foc(op, row, args):
    op.say(f"\n--- Stage 5: FOC (lab supply {FOC_SUPPLY})")
    if not power_on(op, args, row, FOC_SUPPLY, "Both motors plugged (phases and halls), wheels FREE to turn"):
        return False
    details = []
    try:
        with swd.Firmware(args.elf, args.probe) as fw:
            for motor in "RL":
                side = motor.lower()
                row[f"foc_{side}"] = "FAIL"
                if not start_driver(op, fw, motor, row, details):
                    break
                r = fw.command(f"FOC {motor} {FOC_ALIGN_CV} {FOC_CV} {FOC_SECONDS}", timeout=2 * FOC_SECONDS + 15)
                vel_p, vel_n = int(r["vel_p"]), int(r["vel_n"])
                row[f"foc_{side}"] = pass_fail(r["init"] == "1" and r["ok"] == "1"
                                               and vel_p >= FOC_MIN_CRAD and vel_n <= -FOC_MIN_CRAD)
                details.append(f"{motor} init {r['init']} ok {r['ok']} break {r['bif']} dir {r['dir']} velocity "
                               f"{vel_p / 100:.1f} / {vel_n / 100:.1f} rad/s")
                op.say(f"  motor {motor}: FOC {row[f'foc_{side}']} ({details[-1]})")
                if r["ok"] != "1":
                    break
    finally:
        row["foc_detail"] = "; ".join(details)
        power_off(op, args)
    return True


def vsw_volts(adc):
    return int(adc["vbus_cv"]) / 100.0


def read_vsw(args):
    with swd.Firmware(args.elf, args.probe) as fw:
        return vsw_volts(fw.command("ADC"))


def check_firmware(op, fw, row):
    """Checks that the test firmware runs on the board identified by SWD. Returns its "?" answer, or None."""
    ident = fw.command("?")
    if ident.get("fw") != "boardtest" or ident.get("v") != FW_VERSION:
        op.say(f"  unexpected firmware: {ident}")
        row["note"] += "wrong firmware; "
        return None
    if row["uid"] and ident.get("uid") != row["uid"]:
        op.say(f"  UID read by the firmware {ident.get('uid')} differs from SWD {row['uid']}")
        row["note"] += "uid mismatch; "
        return None
    return ident


def record_adc(fw, row):
    adc = fw.command("ADC")
    row["adc_dc_l"], row["adc_dc_r"] = adc["dc_l"], adc["dc_r"]
    row["adc_vds"] = "/".join(adc[k] for k in ("vds_lu", "vds_lv", "vds_ru", "vds_rv"))
    return adc


def wait_for(condition, seconds):
    t0 = time.time()
    while time.time() - t0 < seconds:
        if condition():
            return True
        time.sleep(0.3)
    return False


# ---------------------------------------------------------------------------

def identify(args, history, row):
    ident = swd.read_identity(args.probe)
    uid = ident["uid"]
    row.update({"uid": uid or "",
                "chip": ident["chip"], "protection": ident["protection"],
                "cpuid": f"{ident['cpuid']:08X}" if ident["cpuid"] is not None else "",
                "idcode": f"{ident['idcode']:08X}" if ident["idcode"] is not None else "",
                "flash_kb": ident["flash_kb"] if ident["flash_kb"] is not None else ""})
    row["mark"] = make_mark(history, uid)
    return ident


def unlock(op, args, history, row):
    """Erases a locked board after the operator typed UNLOCK (web page only). True if it is now open."""
    if not op.ask_unlock(row["mark"]):
        op.say("  not unlocked. Nothing done.")
        return False
    op.say("  unlocking: option bytes erase, then the chip erases its whole flash...")
    ok, message = swd.unlock(args.probe)
    op.say(f"  {message}")
    if not ok:
        row["note"] += f"unlock failed: {message}; "
        return False
    locked_mark = row["mark"]
    ident = identify(args, history, row)
    if ident["protection"] != "open":
        row["note"] += "still locked after unlock; "
        return False
    row["note"] += f"unlocked (was {locked_mark}); "
    return True


def show_board(op, row, status):
    op.board({k: row.get(k, "") for k in ("mark", "uid", "chip", "protection", "flash_kb")}
             | {"history": {c: status[c] for _, cols in STAGES.values() for c in cols if c in status},
                "last_date": status.get("date", ""), "last_note": status.get("note", "")})


def test_board(op, args, history, row):
    ident = identify(args, history, row)
    op.say(f"\n=== Board {row['mark']}  uid {row['uid'] or 'unreadable'}  {ident['chip']}  "
           f"protection {ident['protection']}")
    show_board(op, row, {})

    if ident["protection"] == "unknown":
        # never offer to erase a board whose protection could not be read (bad contact, half-powered board)
        op.say("  protection state unreadable (FLASH_OBR): check the SWD wires and plug the board again.")
        row["result"] = "error: protection unreadable"
        return row
    if ident["protection"] != "open":
        op.say("  LOCKED board (read protection), probably the original firmware.")
        if not op.can_unlock:
            op.say("  Unlocking erases that firmware: the owner decides, board by board. Nothing done.")
            op.say("  (the web page, web.py, can unlock it after a typed confirmation)")
            row["result"] = "locked"
            return row
        if not unlock(op, args, history, row):
            row["result"] = "locked"
            return row
        op.say(f"=== Board {row['mark']}  uid {row['uid']}  {row['chip']}  protection {row['protection']}")

    status = board_status(history, row["uid"])
    show_board(op, row, status)
    if status:
        op.say(f"  known board, last session {status['date']}: "
               + ", ".join(f"{c}={status[c]}" for _, cols in STAGES.values() for c in cols if c in status))
        if status.get("note"):
            op.say(f"  notes: {status['note']}")
        repair = op.ask("  Repair done since then (empty if none)?")
        if repair:
            row["note"] += f"repair: {repair}; "
    else:
        op.say(f"  NEW board: write '{row['mark']}' on it with a pen")

    start = first_stage_to_run(status)
    choices = ", ".join(f"{s} {name}" for s, (name, _) in STAGES.items())
    while True:
        start = op.ask(f"  Start at stage ({choices}, 0 skip)?", start or "0").strip().lower()
        if start == "0" or start in STAGES:
            break
        op.say(f"  one of {', '.join(STAGE_IDS)} or 0 please")
    stages = {"1": stage_diode, "2": stage_logic, "3": stage_power, "4a": stage_gates, "4b": stage_switches,
              "4c": stage_motors, "5": stage_foc}
    for i in range(STAGE_IDS.index(start), len(STAGE_IDS)) if start != "0" else []:
        stage = STAGE_IDS[i]
        if stage in REQUIRES:
            needed = REQUIRES[stage]
            known = dict(status)
            known.update({k: v for k, v in row.items() if v != ""})
            if any(known.get(c) != "PASS" for c in STAGES[needed][1]):
                op.say(f"  stage {stage} needs stage {needed} passed first")
                break
        result = stages[stage](op, row, args)
        if result is False:
            op.say(f"  stage {stage} stopped")
            break
        failed = [c for c in STAGES[stage][1] if row.get(c) == "FAIL"]
        if failed:
            op.say(f"  stage {stage} FAILED: {', '.join(failed)}")
            break
        if i + 1 < len(STAGE_IDS) and not op.ask_yes(
                f"  Stage {stage} passed. Continue with stage {STAGE_IDS[i + 1]}?"):
            break

    merged = dict(status)
    merged.update({k: v for k, v in row.items() if v != ""})
    failed = [c for _, cols in STAGES.values() for c in cols if merged.get(c) == "FAIL"]
    done = [s for s, (_, cols) in STAGES.items() if all(merged.get(c) == "PASS" for c in cols)]
    row["result"] = ("FAIL " + "+".join(failed)) if failed else (f"PASS up to stage {max(done, key=STAGE_IDS.index)}" if done else "")
    return row


def run(op, args):
    """Main loop: waits for a board, tests it, saves the row, waits until it is unplugged. Never returns."""
    while True:
        op.board(None)
        op.status("Waiting for a board on the ST-Link...")
        wait_for(lambda: swd.board_present(args.probe), float("inf"))
        op.status("Testing a board")
        history = load_history(args.csv)
        row = {"date": datetime.datetime.now().isoformat(timespec="seconds"), "note": ""}
        try:
            test_board(op, args, history, row)
        except Exception as e:  # keep what was measured before the error
            op.say(f"  ERROR: {e}")
            row["result"] = f"error: {e}"
        append_row(args.csv, row)
        op.say(f"  result: {row.get('result')}  (saved to {args.csv})")
        op.status(f"Board {row.get('mark', '?')}: {row.get('result')}. Switch the supply OFF, then unplug the board.")
        if hasattr(swd, "unplug"):  # simulated boards (--fake) leave by themselves
            swd.unplug()
        wait_for(lambda: not swd.board_present(args.probe), float("inf"))


def add_arguments(p):
    p.add_argument("--elf", help="test firmware (cloud build of env boardtest_f103)")
    p.add_argument("--csv", default="C:/Dev/notes/board-tests.csv", help="results file (kept out of git)")
    p.add_argument("--probe", help="ST-Link serial number, if several are plugged")
    p.add_argument("--fake", action="store_true", help="simulated boards, no probe needed (fake_swd.py)")


def setup(p, args):
    """Checks the arguments; with --fake, replaces the SWD layer by the simulated boards."""
    global swd
    if args.fake:
        import fake_swd
        swd = fake_swd
        args.elf = args.elf or "fake.elf"
    elif not args.elf:
        p.error("--elf is required (unless --fake)")
    else:
        swd.rtt_symbol(args.elf)  # fails early on a wrong ELF


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_arguments(p)
    args = p.parse_args()
    setup(p, args)
    try:
        run(ConsoleOperator(), args)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
