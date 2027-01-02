"""
Example 17: Position the gantry by hand with the wireless pendant

Connects the gantry and the pendant, then hands you a Python prompt with `lab`,
so that you can type whatever the pendant cannot do itself (arming, recovering
from a stop, starting an experiment).

NO MOTION IS POSSIBLE BY DEFAULT. ALLOW_MOTION below is False: the script then
connects with safe_mode on, prints the position, and leaves motion blocked. With
ALLOW_MOTION = True it still asks you to confirm the position before enabling
anything. Nothing moves until you press Macro-1 on the pendant and turn the wheel.

Run it with the environment's own Python, NOT `conda run`: Ctrl-C there ends
conda and leaves this script behind, still connected to the gantry.

    python examples/example_17_pendant_positioning.py config/my_lab.yaml

--- Before setting ALLOW_MOTION = True, read archive/docs-pre-rework:docs/JOYSTICK_PENDANT.md ---

1. Pendant moves are NOT fence-checked.
2. Fn + Macro-10 removes the soft limits too. Nothing in software then stops an
   axis before its mechanical end.
3. The pendant is not an e-stop. It is a radio, and presses can be lost. Keep the
   hardware e-stop within reach.
4. Your config needs a `joystick:` section, and the receiver plugged in.

Events go to the event log named in your config, like any other session.
"""

import code
import contextlib
import signal
import sys

from laguna import FlumeLab

# --- Motion is off by default. Flip this only when you've decided to actually
#     move something. ---
ALLOW_MOTION = False

HELP = """
On the pendant:
  Macro-1      manual mode on / off: with it on, each wheel click moves one step
  Start/Pause  stop the step in progress, wheel off; again, wheel back on
  Stop         stop         Fn + Stop  e-stop         Reset  clear either
Ctrl-D (not Ctrl-C) stops the gantry and disconnects.
"""
REARM = """Here, after a stop or e-stop and Reset:
  lab.gantry.set_safe_mode(False); lab.joystick.arm()
"""


def build_lab(config_file: str) -> FlumeLab:
    """Construct a lab with only the gantry and the pendant (not yet connected)."""
    lab = FlumeLab(config_file)
    # This script owns the motion decision, not the config file, and the gantry
    # must connect with motion blocked.
    lab.config.config_dict["gantry"]["safe_mode"] = True
    return lab.add("gantry").add("joystick")


def enable_motion(lab: FlumeLab) -> bool:
    """Arm the pendant, but only once a person has confirmed the position."""
    print("After a power cycle the controller may have lost its position. Its soft")
    print("limits then mean nothing.")
    answer = input("Is the gantry really where the position above says, and is everyone clear? [yes/no] ")
    if answer.strip().lower() != "yes":
        print("Motion stays blocked.")
        return False
    lab.gantry.set_safe_mode(False)  # motors on, Y and Z brakes released
    try:
        lab.joystick.arm()
    except RuntimeError as exc:  # often: the pendant has not sent anything yet
        print(f"{exc}\nPut that right, then type: lab.joystick.arm()")
        return False
    return True


def ignore_signals() -> None:
    """Let nothing but SIGKILL interrupt what follows: a second one would skip the brakes."""
    for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(signum, signal.SIG_IGN)


def shut_down(lab: FlumeLab) -> None:
    """Stop any step, block motion, engage the brakes and disconnect, whatever fails."""
    ignore_signals()
    with contextlib.suppress(OSError):  # the terminal may be gone
        print("Shutting down; Ctrl-C is ignored until it is done.")
    try:
        lab.joystick.disconnect()
    finally:
        try:
            if lab.gantry.is_connected and not lab.gantry.safe_mode:
                lab.gantry.set_safe_mode(True)
        finally:
            lab.disconnect_all()


def run(lab: FlumeLab, allow_motion: bool) -> None:
    """Connect, optionally arm the pendant, and stay at a prompt until Ctrl-D."""
    try:
        print("Connecting. Turn a knob on the pendant; finding the receiver can take 25 s...")
        if not lab.connect_all():
            print("Not everything connected; see the messages above.")
            return
        print("Position, mm:", lab.gantry.get_status()["positions"])
        if not allow_motion:
            print("ALLOW_MOTION is False: motion stays blocked.")
        elif enable_motion(lab):
            print("Armed.")
        code.interact(HELP + REARM if allow_motion else HELP, local={"lab": lab}, exitmsg="")
    finally:
        shut_down(lab)


def _quit(signum: int, frame: object) -> None:
    ignore_signals()
    raise SystemExit(f"signal {signum}: shutting down")


if __name__ == "__main__":
    if len(sys.argv) != 2:
        raise SystemExit(f"usage: python {sys.argv[0]} CONFIG.yaml")
    # Being killed, or losing the terminal, must still stop the gantry.
    signal.signal(signal.SIGTERM, _quit)
    signal.signal(signal.SIGHUP, _quit)
    run(build_lab(sys.argv[1]), ALLOW_MOTION)
