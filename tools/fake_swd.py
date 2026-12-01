"""
Simulated boards with the same functions as swd.py, to try board_test.py and the web page without a probe:

    python tools/web.py --fake

A board appears a few seconds after start, and again a few seconds after the previous one is "unplugged" (the
end of its test). The first board is locked (to try the unlock button), the next ones are open. Every board
passes all tests (stages 1 to 5); the UID changes from board to board. Unlocked boards report an STM32 (stages 4b
to 5 refuse GD32 boards for now).
"""
import time

PLUG_DELAY = 3.0        # s between the end of a board and the next one
_boards = 0             # boards plugged so far
_present_since = time.time() + PLUG_DELAY
_locked = True
_latch = True           # the firmware sets the latch at start; PC2 reads the logic supply only while it holds
_adc_since_reset = 0    # power button: pressed at the first ADC read after a reset (stage 3), released after


def _uid():
    return f"FA4E0000FA4E0000{_boards:08X}"


def board_present(probe_id=None):
    global _boards, _present_since, _locked
    now = time.time()
    if now < _present_since:
        return False
    if _present_since > 0:
        _present_since = 0   # plugged: stays until unplug()
        _boards += 1
        _locked = _boards == 1
    return True


def unplug():
    """The operator unplugs the board: board_test.run() calls this once the row is saved (fake mode only)."""
    global _present_since
    _present_since = time.time() + PLUG_DELAY


def read_identity(probe_id=None):
    time.sleep(0.3)
    return {"cpuid": 0x412FC231, "idcode": 0x13090414, "obr": 0x03FFFFFE if _locked else 0x03FFFFFC,
            "flash_kb": None if _locked else 256, "uid": None if _locked else _uid(),
            "protection": "locked" if _locked else "open",
            "chip": "GD32 dev 414 ? KB (fake)" if _locked else "STM32F1 dev 414 256 KB (fake)"}


def unlock(probe_id=None):
    global _locked
    time.sleep(2)
    _locked = False
    return True, "unlocked, flash erased (OBR 03FFFFFC) (fake)"


def reset(probe_id=None):
    global _latch, _adc_since_reset
    time.sleep(0.3)
    _adc_since_reset = 0
    _latch = True  # the firmware sets the latch at start (the operator holds the button)


def flash(elf_path, probe_id=None):
    time.sleep(2)
    return True, "flashed (fake)"


def rtt_symbol(elf_path):
    return 0x20000000


class Firmware:

    def __init__(self, elf_path, probe_id=None):
        self.in_calls = 0   # power button: held at the first "IN" after "?" (stage 3), released after

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        pass

    def command(self, text, timeout=2.0):
        global _latch, _adc_since_reset
        name = text.split()[0]
        time.sleep(0.2)
        if name == "?":
            self.in_calls = 0
        button = "1" if name == "IN" and self.in_calls == 0 else "0"
        self.in_calls += name == "IN"
        answers = {
            "?": {"fw": "boardtest", "v": "1", "uid": _uid(), "boot_button": "1"},
            "IN": {"charger": "1", "break_l": "1", "break_r": "1", "button": button},
            "UART": {"u2_to_u3": "32", "u3_to_u2": "32", "echo_u2": "0", "echo_u3": "0", "of": "32"},
            "ADC": {"dc_l": "2010", "dc_r": "2030", "vds_lu": "1990", "vds_lv": "2000", "vds_ru": "2005",
                    "vds_rv": "1995", "vbus_cv": "2170" if _latch else "3",
                    "button": "1815" if _adc_since_reset == 0 else "0"},
            "HALL": {"seen_l": "7E", "changes_l": "20", "seen_r": "7E", "changes_r": "22"},
        }
        words = text.split()[1:]
        answers["?"]["v"] = "2"
        if name == "GATE":  # only the switch under test on, at duty 1000
            m, sw, duty = words[0], int(words[1]), int(words[2])
            gates = list("000111")
            if duty == 1000:
                gates[sw] = "0" if sw >= 3 else "1"
            mine, other = "".join(gates), "000111"
            answers["GATE"] = {"moe": "1", "gates_r": mine if m == "R" else other,
                               "gates_l": other if m == "R" else mine}
        if name == "BRK":  # datasheet mapping: PA6 = TIM8, PB12 = TIM1
            pins = int(words[0])
            on = "100111" if int(words[1]) == 0 else "000011"   # U high or U low on, outside a break
            answers["BRK"] = {"tim1": "1" if pins & 2 else "0", "tim8": "1" if pins & 1 else "0",
                              "gates_r": "000111" if pins & 2 else on,
                              "gates_l": "000111" if pins & 1 else on}
        if name == "SW":
            time.sleep(0.4)
            answers["SW"] = {"ok": "1", "duty": "950", "base_cv": "2170", "min_cv": "2165", "bif": "0"}
        if name == "DRV":
            answers["DRV"] = {"ok": "1", "bdtr": "1C00", "cr2": "2A00", "gates_r": "000111", "gates_l": "000111"}
        if name == "STOP":
            answers["STOP"] = {"gates_r": "000111", "gates_l": "000111"}
        if name == "PAIR":  # one rotor position per pair, as on a good board
            pairs = [(0, 1), (0, 2), (1, 2), (1, 0), (2, 0), (2, 1)]
            hi, lo = int(words[1]), int(words[2])
            hall = [1, 3, 2, 6, 4, 5][pairs.index((hi, lo))]
            gates = list("000111")
            gates[lo + 3] = "0"   # low side of <lo> on; <hi> read between two PWM pulses (off)
            answers["PAIR"] = {"ok": "1", "hall": str(hall), "gates": "".join(gates), "min_cv": "2150", "bif": "0"}
        if name == "OL":
            time.sleep(1)
            sign = 1 if int(words[2]) > 0 else -1
            answers["OL"] = {"ok": "1", "changes": "86", "steps": str(sign * 86), "jumps": "0", "invalid": "0",
                             "min_cv": "2150", "bif": "0"}
        if name == "FOC":
            time.sleep(2)
            answers["FOC"] = {"init": "1", "ok": "1", "dir": "1", "zero_mrad": "1234", "vel_p": "420", "vel_n": "-415",
                              "min_cv": "2150", "bif": "0"}
        if name == "ADC":
            _adc_since_reset += 1
        if name == "HALL":
            time.sleep(2)
        if name == "OFF":
            _latch = False  # the MCU keeps answering, powered by the probe lines (as on the bench)
        return dict(answers.get(name, {}), args=[])
