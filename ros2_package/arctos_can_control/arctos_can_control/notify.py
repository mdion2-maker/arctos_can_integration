#!/usr/bin/env python3
"""Tell the owner that the robot cannot move.

    from notify import robot_cannot_move
    robot_cannot_move("Y stalled at raw 1234 (3 retries used)")

Every message goes to the log (LOG) and a desktop pop-up on this computer.
The phone number is a PLACEHOLDER and no text-message service is connected, so
NO TEXT IS SENT yet: the log records what would have been sent, and to whom.
To connect one, fill in send_text(). Keep a real number out of git: put it in
the environment variable ARCTOS_NOTIFY_NUMBER.

Never raises: a failed notification must not get in the way of stopping the arm.
"""
import os
import subprocess
import time

PLACEHOLDER = "+1-555-555-0100"
NUMBER = os.environ.get("ARCTOS_NOTIFY_NUMBER", PLACEHOLDER)
LOG = os.path.expanduser("~/.arctos_notifications.log")


def send_text(number, text):
    """Return True once a text has really been sent. No service is connected yet."""
    return False


def robot_cannot_move(why):
    text = f"Arctos robot cannot move: {why}"
    try:
        sent = send_text(NUMBER, text)
    except Exception as e:
        print(f"notify: text failed ({e})", flush=True)
        sent = False
    state = "text sent" if sent else "TEXT NOT SENT, no service connected"
    print(f"*** NOTIFY {NUMBER} ({state}): {text}", flush=True)
    try:
        with open(LOG, "a") as f:
            f.write(f"{time.strftime('%Y-%m-%d %H:%M:%S')}  to {NUMBER} ({state})  {text}\n")
    except OSError as e:
        print(f"notify: could not write {LOG} ({e})", flush=True)
    try:
        subprocess.run(["notify-send", "-u", "critical", "Arctos robot cannot move", str(why)],
                       timeout=3, capture_output=True)
    except (OSError, subprocess.SubprocessError):
        pass          # no desktop session: the log and the terminal have it
