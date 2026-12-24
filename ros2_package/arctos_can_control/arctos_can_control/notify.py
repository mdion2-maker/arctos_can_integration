#!/usr/bin/env python3
"""Tell the owner that the robot cannot move.

    from notify import robot_cannot_move
    robot_cannot_move("Y stalled at raw 1234 (3 retries used)")

Every message goes to the log (LOG), a desktop pop-up on this computer, and a phone
alert through the ntfy app if TOPIC_FILE holds a topic name. ntfy.sh is a public
server: anyone who knows the topic can read the alerts, so keep it long, random and
out of git.

Text messages are NOT connected. To connect a service, fill in send_text(); the number
comes from NUMBER_FILE (also out of git) and is a PLACEHOLDER without it.

Never raises: a failed notification must not get in the way of stopping the arm.
"""
import os
import subprocess
import time
import urllib.request

PLACEHOLDER = "+1-555-555-0100"
NUMBER_FILE = os.path.expanduser("~/.arctos_notify_number")
TOPIC_FILE = os.path.expanduser("~/.arctos_ntfy_topic")
LOG = os.path.expanduser("~/.arctos_notifications.log")


def _read(path):
    try:
        with open(path) as f:
            return f.read().strip()
    except OSError:
        return ""


def send_ntfy(why):
    """Phone alert through the ntfy app. Returns what happened, for the log."""
    topic = _read(TOPIC_FILE)
    if not topic:
        return "phone alert not set up"
    try:
        req = urllib.request.Request(f"https://ntfy.sh/{topic}", data=why.encode(), method="POST",
                                     headers={"Title": "Robot cannot move", "Priority": "high"})
        with urllib.request.urlopen(req, timeout=5):
            return "phone alert sent"
    except Exception as e:
        return f"PHONE ALERT FAILED: {e}"


def send_text(number, text):
    """Return True once a text has really been sent. No service is connected yet."""
    return False


def robot_cannot_move(why):
    text = f"Arctos robot cannot move: {why}"
    number = _read(NUMBER_FILE) or PLACEHOLDER
    try:
        sent = send_text(number, text)
    except Exception as e:
        print(f"notify: text failed ({e})", flush=True)
        sent = False
    state = f"{send_ntfy(str(why))}; text to {number} " + ("sent" if sent else "not sent, no service")
    print(f"*** NOTIFY ({state}): {text}", flush=True)
    try:
        with open(LOG, "a") as f:
            f.write(f"{time.strftime('%Y-%m-%d %H:%M:%S')}  ({state})  {text}\n")
    except OSError as e:
        print(f"notify: could not write {LOG} ({e})", flush=True)
    try:
        subprocess.run(["notify-send", "-u", "critical", "Arctos robot cannot move", str(why)],
                       timeout=3, capture_output=True)
    except (OSError, subprocess.SubprocessError):
        pass          # no desktop session: the log and the terminal have it
