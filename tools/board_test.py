"""
Gen 1 dual hoverboard mainboard tester: runs the test sequence on each board plugged on the ST-Link and keeps the
results in a CSV file (one row per session, the MCU unique ID is the board key).

    python tools/board_test.py --elf <firmware.elf> [--csv C:/Dev/notes/board-tests.csv]

The tool waits for a board, identifies it (read-only), shows its history if it was tested before, and proposes to
start at the first stage that is not passed yet (e.g. after a repair). Then it waits for the next board.

Stages (the operator is asked before each one, and can skip it):
  1 diode   power off: diode test of the power stage with a multimeter, entered by hand
  2 logic   supply OFF, board powered by the ST-Link 3.3 V: flash, LED, charger input, break inputs, UART loopback
  3 power   ST-Link 3.3 V wire REMOVED, lab supply 15 V / 100 mA: idle current, button and latch, bus voltage,
            buzzer, hall sensors, switch off by the latch
Stages 4 (MOSFETs and phase currents) and 5 (FOC) come later (power stage driven by SimpleFOC).

Safety: a locked board (read protection) is never erased by this tool: it stops and the owner decides.
"""
import argparse
import csv
import datetime
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import swd  # noqa: E402

FW_VERSION = "1"            # test firmware version expected (src/main.cpp FW_VERSION)
VBUS_TOLERANCE = 0.05       # bus voltage read by the board vs supply voltage entered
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


# ---------------------------------------------------------------------------
# Operator questions

def ask(question, default=""):
    answer = input(f"{question} " + (f"[{default}] " if default else "")).strip()
    return answer or default


def ask_yes(question, default="y"):
    return ask(question + " (y/n)", default).lower().startswith("y")


def ask_float(question):
    while True:
        try:
            return float(ask(question).replace(",", "."))
        except ValueError:
            print("  a number please")


def pass_fail(ok):
    return "PASS" if ok else "FAIL"


# ---------------------------------------------------------------------------
# CSV history

def load_history(path):
    if not os.path.exists(path):
        return []
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def append_row(path, row):
    new_file = not os.path.exists(path)
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "a", newline="") as f:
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

def stage_diode(row):
    # the board is on the ST-Link 3.3 V (needed to identify it): it does not reach the power stage
    print("\n--- Stage 1: diode test (lab supply DISCONNECTED; the ST-Link can stay plugged)")
    print("  Multimeter in diode mode, on each of the 6 phases (3 per motor):")
    print("  phase -> GND, VBAT -> phase, VBAT -> GND: ~0.4-0.6 V expected one way, open the other way.")
    print("  A reading near 0 V is a short (MOSFET, gate driver or capacitor).")
    row["diode"] = pass_fail(ask_yes("  All readings correct?"))
    if row["diode"] == "FAIL":
        row["note"] += ask("  Which phase / reading?") + "; "


def stage_logic(row, args):
    print("\n--- Stage 2: logic (lab supply OFF, board powered by the ST-Link 3.3 V)")
    if not ask_yes("  Supply off and crossed UART cable plugged (without pin 1)?"):
        return False
    print("  flashing the test firmware...")
    ok, out = swd.flash(args.elf, args.probe)
    if not ok:
        print(out)
        row["note"] += "flash failed; "
        return False
    with swd.Firmware(args.elf, args.probe) as fw:
        if not check_firmware(fw, row):
            return False
        fw.command("LED 1")
        led_on = ask_yes("  Is the LED on?")
        fw.command("LED 0")
        led_off = ask_yes("  Is the LED off now?")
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


def stage_power(row, args):
    print("\n--- Stage 3: power (lab supply 15 V, current limit 100 mA)")
    print("  REMOVE the ST-Link 3.3 V wire (keep GND, SWDIO, SWCLK), motors plugged.")
    if not ask_yes("  Done, supply set to 15 V / 100 mA but still OFF?"):
        return False
    row["supply_v"] = ask_float("  Switch the supply ON. Supply voltage [V]:")
    row["idle_ma"] = ask_float("  Current on the supply display, button NOT pressed [mA]:")
    if row["idle_ma"] > 20:
        print("  WARNING: current flows while the board is off (leak or short on the power stage)")
        row["note"] += f"idle {row['idle_ma']} mA; "

    print("  Press the power button and KEEP IT PRESSED...")
    if not wait_for(lambda: swd.board_present(args.probe), 30):
        print("  the MCU does not answer: no logic supply (button, TIP127, regulators?)")
        row["boot_button"] = "FAIL"
        return False
    with swd.Firmware(args.elf, args.probe) as fw:
        ident = check_firmware(fw, row)
        if not ident:
            return False
        row["boot_button"] = pass_fail(ident.get("boot_button") == "1")
        held = fw.command("IN")["button"] == "1"
        input("  Release the button, then press Enter...")
        try:
            released = fw.command("IN")["button"] == "0"
        except Exception:
            # no answer with the button released: the latch does not hold the logic supply
            row["latch"] = "FAIL"
            return True
        row["button"] = pass_fail(held and released)
        row["latch"] = "PASS"

        adc = record_adc(fw, row)
        row["vbus_v"] = int(adc["vbus_cv"]) / 100.0
        row["vbus"] = pass_fail(abs(row["vbus_v"] - row["supply_v"]) <= VBUS_TOLERANCE * row["supply_v"])
        print(f"  bus voltage read by the board: {row['vbus_v']:.2f} V (supply {row['supply_v']} V)")

        fw.command("BUZ 500 2000", timeout=3)
        row["buzzer"] = pass_fail(ask_yes("  Did you hear the buzzer?"))

        print("  Turn BOTH wheels by hand, slowly, for 15 seconds...")
        hall = fw.command("HALL 15", timeout=20)
        for side in ("l", "r"):
            seen, changes = int(hall[f"seen_{side}"], 16), int(hall[f"changes_{side}"])
            row[f"hall_{side}"] = pass_fail(seen == HALL_ALL_STATES and changes >= 12)
            if row[f"hall_{side}"] == "FAIL":
                row["note"] += f"hall_{side} seen={hall[f'seen_{side}']} changes={changes}; "

        fw.command("OFF")
    # the latch released: the logic supply goes off. The MCU may still answer on SWD, back-powered through the
    # SWDIO / SWCLK lines, so the operator checks the supply current.
    time.sleep(1)
    row["latch_off"] = pass_fail(ask_yes("  Board switched off (supply current back to the idle value)?"))
    if row["latch_off"] == "PASS" and swd.board_present(args.probe):
        row["note"] += "MCU still answers on SWD after switch-off (back-powered by the probe?); "
    print("  Switch the supply OFF.")
    return True


def check_firmware(fw, row):
    """Checks that the test firmware runs on the board identified by SWD. Returns its "?" answer, or None."""
    ident = fw.command("?")
    if ident.get("fw") != "boardtest" or ident.get("v") != FW_VERSION:
        print(f"  unexpected firmware: {ident}")
        row["note"] += "wrong firmware; "
        return None
    if row["uid"] and ident.get("uid") != row["uid"]:
        print(f"  UID read by the firmware {ident.get('uid')} differs from SWD {row['uid']}")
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

def test_board(args, history, row):
    ident = swd.read_identity(args.probe)
    uid = ident["uid"]
    row.update({"uid": uid or "",
                "chip": ident["chip"], "protection": ident["protection"],
                "cpuid": f"{ident['cpuid']:08X}" if ident["cpuid"] is not None else "",
                "idcode": f"{ident['idcode']:08X}" if ident["idcode"] is not None else "",
                "flash_kb": ident["flash_kb"] if ident["flash_kb"] is not None else ""})
    row["mark"] = make_mark(history, uid)
    print(f"\n=== Board {row['mark']}  uid {uid or 'unreadable'}  {ident['chip']}  protection {ident['protection']}")

    if ident["protection"] != "open":
        print("  LOCKED board (read protection), probably the original firmware.")
        print("  Unlocking erases that firmware: the owner decides, board by board. Nothing done.")
        row["result"] = "locked"
        return row

    status = board_status(history, uid)
    if status:
        print(f"  known board, last session {status['date']}: "
              + ", ".join(f"{c}={status[c]}" for _, cols in STAGES.values() for c in cols if c in status))
        if status.get("note"):
            print(f"  notes: {status['note']}")
        repair = ask("  Repair done since then (empty if none)?")
        if repair:
            row["note"] += f"repair: {repair}; "
    else:
        print(f"  NEW board: write '{row['mark']}' on it with a pen")

    start = first_stage_to_run(status)
    start = int(ask("  Start at stage (1 diode, 2 logic, 3 power, 0 skip)?", str(start or 0)))
    stages = {1: stage_diode, 2: stage_logic, 3: stage_power}
    for stage in range(start, 4) if start else []:
        result = stages[stage](row) if stage == 1 else stages[stage](row, args)
        if result is False:
            print(f"  stage {stage} stopped")
            break
        failed = [c for c in STAGES[stage][1] if row.get(c) == "FAIL"]
        if failed:
            print(f"  stage {stage} FAILED: {', '.join(failed)}")
            break
        if stage < 3 and not ask_yes(f"  Stage {stage} passed. Continue with stage {stage + 1}?"):
            break

    merged = dict(status)
    merged.update({k: v for k, v in row.items() if v != ""})
    failed = [c for _, cols in STAGES.values() for c in cols if merged.get(c) == "FAIL"]
    done = [s for s, (_, cols) in STAGES.items() if all(merged.get(c) == "PASS" for c in cols)]
    row["result"] = ("FAIL " + "+".join(failed)) if failed else (f"PASS up to stage {max(done)}" if done else "")
    return row


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--elf", required=True, help="test firmware (cloud build of env boardtest_f103)")
    p.add_argument("--csv", default="C:/Dev/notes/board-tests.csv", help="results file (kept out of git)")
    p.add_argument("--probe", help="ST-Link serial number, if several are plugged")
    args = p.parse_args()
    swd.rtt_symbol(args.elf)  # fails early on a wrong ELF

    while True:
        print("\nWaiting for a board on the ST-Link (Ctrl+C to quit)...")
        wait_for(lambda: swd.board_present(args.probe), float("inf"))
        history = load_history(args.csv)
        row = {"date": datetime.datetime.now().isoformat(timespec="seconds"), "note": ""}
        try:
            test_board(args, history, row)
        except Exception as e:  # keep what was measured before the error
            print(f"  ERROR: {e}")
            row["result"] = f"error: {e}"
        append_row(args.csv, row)
        print(f"  result: {row.get('result')}  (saved to {args.csv})")
        print("Unplug the board.")
        wait_for(lambda: not swd.board_present(args.probe), float("inf"))


if __name__ == "__main__":
    main()
