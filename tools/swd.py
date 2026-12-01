"""
SWD access through the ST-Link with pyOCD: board detection, chip identification (read-only), flashing, and the RTT
channel used to talk to the test firmware.

Only one tool can use the ST-Link at a time: close other debug tools first.
"""
import subprocess
import sys
import time

from elftools.elf.elffile import ELFFile  # installed with pyocd

# Addresses (STM32F10x, RM0008; GD32F10x uses the same ones: not verified, see Candas1/simplefoc-work#59 D1)
CPUID = 0xE000ED00          # Cortex-M3 SCB CPUID
DBGMCU_IDCODE = 0xE0042000  # DEV_ID in bits 0..11, REV_ID in bits 16..31 (debugger read)
FLASH_OBR = 0x4002201C      # option bytes status, bit 1 = RDPRT (read protection active)
FLASH_SIZE = 0x1FFFF7E0     # flash size in KB (16 bits)
UID = 0x1FFFF7E8            # unique device ID, 96 bits

# pyOCD target used to flash. The foc-testbench F103 boards are flashed with it.
FLASH_TARGET = "stm32f103rc"


def _session(frequency=1_000_000, probe_id=None):
    from pyocd.core.helpers import ConnectHelper
    # attach: connect without halting or resetting the running program
    # cortex_m: generic target, enough to read memory (no CMSIS pack needed)
    return ConnectHelper.session_with_chosen_probe(
        unique_id=probe_id, connect_mode="attach", target_override="cortex_m", blocking=False,
        frequency=frequency, options={"resume_on_disconnect": True})


def board_present(probe_id=None):
    """True when a probe is plugged and a target answers on SWD."""
    session = None
    try:
        session = _session(probe_id=probe_id)
        if session is None:
            return False
        session.open()
        session.board.target.read32(CPUID)
        return True
    except Exception:
        return False
    finally:
        if session is not None:
            try:
                session.close()
            except Exception:
                pass


def read_identity(probe_id=None):
    """Chip identification, read-only. Values that cannot be read are None (e.g. UID of a locked board)."""
    session = _session(probe_id=probe_id)
    if session is None:
        raise RuntimeError("no debug probe found (ST-Link busy? close other debug tools)")
    ident = {}
    with session:
        target = session.board.target

        def read(name, fn):
            try:
                ident[name] = fn()
            except Exception:
                ident[name] = None

        read("cpuid", lambda: target.read32(CPUID))
        read("idcode", lambda: target.read32(DBGMCU_IDCODE))
        read("obr", lambda: target.read32(FLASH_OBR))
        read("flash_kb", lambda: target.read16(FLASH_SIZE))
        read("uid", lambda: "".join(f"{target.read32(UID + 4 * k):08X}" for k in range(3)))
    if ident["obr"] is None:
        ident["protection"] = "unknown"
    else:
        ident["protection"] = "locked" if ident["obr"] & 0x2 else "open"
    ident["chip"] = chip_name(ident)
    return ident


def chip_name(ident):
    """Best guess from the identification registers. To be confirmed on real boards (simplefoc-work#59 D1)."""
    cpuid, idcode = ident.get("cpuid"), ident.get("idcode")
    if cpuid is None:
        return "?"
    # Cortex-M3 revision: r1p1 on STM32F103, r2p1 on GD32F103 (not verified)
    rev = {0x411FC231: "STM32", 0x412FC231: "GD32"}.get(cpuid, f"cpuid {cpuid:08X}")
    dev = f"dev {idcode & 0xFFF:03X}" if idcode is not None else "dev ?"
    size = f"{ident['flash_kb']} KB" if ident.get("flash_kb") else "? KB"
    return f"{rev} {dev} {size}"


def flash(elf_path, probe_id=None):
    """Programs the ELF and resets the board (pyOCD command line). Returns (ok, last output lines)."""
    cmd = [sys.executable, "-m", "pyocd", "flash", "-t", FLASH_TARGET, "--format", "elf", elf_path]
    if probe_id:
        cmd += ["-u", probe_id]
    p = subprocess.run(cmd, capture_output=True, text=True)
    out = (p.stdout + p.stderr).strip().splitlines()
    return p.returncode == 0, "\n".join(out[-5:])


def rtt_symbol(elf_path):
    """Address of the RTT control block (_SEGGER_RTT) in the firmware."""
    with open(elf_path, "rb") as f:
        symtab = ELFFile(f).get_section_by_name(".symtab")
        if symtab is None:
            raise RuntimeError("no symbol table in the ELF")
        for sym in symtab.iter_symbols():
            if sym.name == "_SEGGER_RTT":
                return sym["st_value"]
    raise RuntimeError("no _SEGGER_RTT in the ELF: not the test firmware?")


class Firmware:
    """Talks to the test firmware over RTT channel 0.

        with Firmware(elf) as fw:
            print(fw.command("?"))   # -> {"fw": "boardtest", "v": "1", ...}
    """

    def __init__(self, elf_path, probe_id=None):
        self.rtt_address = rtt_symbol(elf_path)
        self.probe_id = probe_id
        self.session = None
        self._buf = b""

    def __enter__(self):
        from pyocd.debug.rtt import RTTControlBlock
        self.session = _session(probe_id=self.probe_id, frequency=4_000_000)
        if self.session is None:
            raise RuntimeError("no debug probe found")
        self.session.open()
        # the firmware writes the control block at start-up: retry while it boots
        for attempt in range(20):
            try:
                cb = RTTControlBlock.from_target(self.session.board.target, address=self.rtt_address)
                cb.start()
                break
            except Exception:
                if attempt == 19:
                    self.session.close()
                    raise RuntimeError("RTT control block not found: is the test firmware running?")
                time.sleep(0.1)
        self.up, self.down = cb.up_channels[0], cb.down_channels[0]
        return self

    def __exit__(self, *exc):
        try:
            self.session.close()
        except Exception:
            pass

    def _readline(self, timeout):
        t0 = time.time()
        while True:
            data = self.up.read()
            if data:
                self._buf += data
            k = self._buf.find(b"\n")
            if k >= 0:
                line, self._buf = self._buf[:k], self._buf[k + 1:]
                return line.decode(errors="replace").strip()
            if time.time() - t0 > timeout:
                return None
            time.sleep(0.005)

    def command(self, text, timeout=2.0):
        """Sends one command and returns the "= ..." answer as a dict (key=value fields; "args": other words)."""
        data = (text + "\n").encode()
        sent, t0 = 0, time.time()
        while sent < len(data):
            sent += self.down.write(data[sent:])
            if time.time() - t0 > 1.0:
                raise TimeoutError("RTT down buffer full: firmware not reading commands")
        t0 = time.time()
        while time.time() - t0 < timeout:
            line = self._readline(timeout)
            if line is None:
                break
            if line.startswith("! "):
                raise RuntimeError(f"firmware error for '{text}': {line[2:]}")
            if line.startswith("= "):
                return parse_answer(line[2:])
            # "# ..." messages and anything else are ignored
        raise TimeoutError(f"no answer to '{text}'")


def parse_answer(text):
    fields = {"args": []}
    for word in text.split()[1:]:
        if "=" in word:
            k, v = word.split("=", 1)
            fields[k] = v
        else:
            fields["args"].append(word)
    return fields


