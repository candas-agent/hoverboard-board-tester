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
Stages 4 (MOSFETs and phase currents) and 5 (FOC) come later (power stage driven by SimpleFOC).

Safety: a locked board (read protection) is never erased from the terminal: it stops and the owner decides.
The web page (web.py) can unlock it, only after the operator typed UNLOCK for that board.

The questions go through an Operator (operator_io.py): the terminal here, or the web page with web.py.
"""
import argparse
import csv
import datetime
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import swd  # noqa: E402
from operator_io import ConsoleOperator  # noqa: E402

FW_VERSION = "1"            # test firmware version expected (src/main.cpp FW_VERSION)
SUPPLY = "24 V / 300 mA"    # stage 3 supply. The power button only works from ~20 V: pressed, it puts
                            # BATT x 2k/(30k+2k) on D1 + base of Q1 (EFeru schematic, connectors and supplies
                            # sheets): 0.9 V measured at 15 V (board 6427), too low; 24 V works.
# PC2 reads the bus after the switch TIP127 Q2 (divider 30k/1k), before the regulator Q3 that makes +VSW (14.3 V
# measured). PROVISIONAL limits: PC2 read 2.0 V below the supply at 15 V (3946) and 2.3 V below at 24 V (6427).
VBUS_BELOW_MAX = 3.0        # V, PC2 at most this much below the supply voltage entered
VBUS_ABOVE_MAX = 0.5        # V, PC2 at most this much above it
VSW_OFF_MAX = 1.0           # V on PC2 when the board is off
VSW_ON_MIN = 0.5            # fraction of the supply voltage on PC2 when the board is on (latch holds)
# Power button on PA1, through R2 51k from the button divider (~supply x 2/32: 1.5 V at 24 V, 0.91 V measured at
# 15 V). Below the digital input threshold of the MCU at 24 V, so it is read with the ADC (12 bits, 3.3 V).
BUTTON_ADC_MIN = 400        # ~0.32 V: pressed above, released below
HALL_ALL_STATES = 0x7E      # bits 1..6: the 6 valid hall states seen

# one row per test session; empty = not run in that session
COLUMNS = ["date", "uid", "mark", "chip", "cpuid", "idcode", "flash_kb", "protection",
           "diode", "led", "charger", "break", "uart",
           "adc_dc_l", "adc_dc_r", "adc_vds",
           "idle_ma", "supply_v", "vbus_v", "vbus", "boot_button", "button", "latch", "buzzer",
           "hall_l", "hall_r", "latch_off", "result", "note"]

# PASS/FAIL columns of each stage, to find where to resume
STAGES = {
    1: ("diode", ["diode"]),
    2: ("logic", ["led", "charger", "break", "uart"]),
    3: ("power", ["vbus", "boot_button", "button", "latch", "buzzer", "hall_l", "hall_r", "latch_off"]),
}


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
    row["supply_v"] = op.ask_float("  Switch the supply ON. Supply voltage [V]:")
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
    while True:
        try:
            start = int(op.ask("  Start at stage (1 diode, 2 logic, 3 power, 0 skip)?", str(start or 0)))
            if 0 <= start <= 3:
                break
        except ValueError:
            pass
        op.say("  0, 1, 2 or 3 please")
    stages = {1: stage_diode, 2: stage_logic, 3: stage_power}
    for stage in range(start, 4) if start else []:
        result = stages[stage](op, row, args)
        if result is False:
            op.say(f"  stage {stage} stopped")
            break
        failed = [c for c in STAGES[stage][1] if row.get(c) == "FAIL"]
        if failed:
            op.say(f"  stage {stage} FAILED: {', '.join(failed)}")
            break
        if stage < 3 and not op.ask_yes(f"  Stage {stage} passed. Continue with stage {stage + 1}?"):
            break

    merged = dict(status)
    merged.update({k: v for k, v in row.items() if v != ""})
    failed = [c for _, cols in STAGES.values() for c in cols if merged.get(c) == "FAIL"]
    done = [s for s, (_, cols) in STAGES.items() if all(merged.get(c) == "PASS" for c in cols)]
    row["result"] = ("FAIL " + "+".join(failed)) if failed else (f"PASS up to stage {max(done)}" if done else "")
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
