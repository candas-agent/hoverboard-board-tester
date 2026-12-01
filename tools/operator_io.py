"""
How the test sequence talks to the operator: messages, questions and answers.

The stages in board_test.py only call an Operator, so the same sequence runs in a terminal (ConsoleOperator) or
from a web page (WebOperator, served by web.py).

Not named operator.py: that would hide Python's own "operator" module, because tools/ is first on the import path.
"""
import itertools
import threading


class Operator:
    """Base class: everything goes through say() and _ask()."""

    # Only the web page offers to unlock a locked board (typed confirmation). The terminal never does.
    can_unlock = False

    def say(self, text):
        raise NotImplementedError

    def _ask(self, kind, question, default="", button=""):
        """Shows a question and returns the raw answer (a string). button: label of the "ok" button."""
        raise NotImplementedError

    def board(self, info):
        """Board being tested (mark, uid, chip...), or None when there is none."""

    def status(self, text):
        """One-line state of the tool, e.g. 'waiting for a board'."""

    def ask(self, question, default=""):
        answer = self._ask("text", question, default).strip()
        return answer or default

    def ask_yes(self, question, default="y"):
        answer = self._ask("yes", question, default).strip() or default
        return answer.lower().startswith("y")

    def ask_float(self, question):
        while True:
            try:
                return float(self._ask("number", question).replace(",", "."))
            except ValueError:
                self.say("  a number please")

    def wait_ok(self, text, button="Done"):
        """Waits until the operator has done something by hand (e.g. release a button)."""
        self._ask("ok", text, button=button)

    def ask_unlock(self, mark):
        """True only if the operator typed UNLOCK to erase this locked board."""
        return False


class ConsoleOperator(Operator):

    def say(self, text):
        print(text)

    def status(self, text):
        print(f"\n{text}")

    def _ask(self, kind, question, default="", button=""):
        if kind == "yes":
            question += " (y/n)"
        elif kind == "ok":
            question += " Press Enter..."
        return input(f"{question} " + (f"[{default}] " if default else ""))


class WebOperator(Operator):
    """Shared state between the test thread (which asks and waits) and the web server (which reads the state and
    posts answers). One question at a time; the test waits as long as needed, there is no default answer."""

    can_unlock = True
    LOG_LINES = 500

    def __init__(self):
        self._lock = threading.Lock()
        self._answered = threading.Condition(self._lock)
        self._ids = itertools.count(1)
        self._log = []          # (index, text)
        self._log_index = 0
        self._context = []      # instructions said since the last question, shown with the next one
        self._question = None   # {"id", "kind", "text", "default"}
        self._answer = None
        self._board = None
        self._status = "starting"

    # --- test thread side

    def say(self, text, context=True):
        print(text)  # also in the server window
        with self._lock:
            self._log_index += 1
            self._log.append((self._log_index, text))
            del self._log[:-self.LOG_LINES]
            if context and text.strip():
                self._context.append(text.strip())

    def status(self, text):
        self.say(f"\n{text}", context=False)
        with self._lock:
            self._status = text
            self._context = []  # new step of the loop (e.g. next board): earlier instructions no longer apply

    def board(self, info):
        with self._lock:
            self._board = dict(info) if info else None

    def _ask(self, kind, question, default="", button=""):
        self.say(question, context=False)
        with self._lock:
            qid = next(self._ids)
            self._question = {"id": qid, "kind": kind, "text": question, "default": default,
                              "button": button, "context": self._context[-6:]}
            self._context = []
            self._answer = None
            while self._answer is None:
                self._answered.wait()
            answer, self._question = self._answer, None
        self.say(f"  > {answer}", context=False)
        return answer

    def ask_unlock(self, mark):
        return self._ask("unlock", f"Board {mark} is LOCKED. Unlocking ERASES its original firmware for good. "
                                   "Type UNLOCK to erase it, or skip.") == "UNLOCK"

    # --- web server side

    def state(self, since=0):
        with self._lock:
            return {"status": self._status, "board": self._board, "question": self._question,
                    "log": [{"i": i, "text": t} for i, t in self._log if i > since]}

    def answer(self, qid, value):
        """Returns False if that question is no longer the open one (answered twice, or old page)."""
        with self._lock:
            if self._question is None or self._question["id"] != qid or self._answer is not None:
                return False
            if self._question["kind"] == "number":
                try:
                    float(str(value).replace(",", "."))
                except ValueError:
                    return False
            self._answer = str(value)
            self._answered.notify_all()
            return True
