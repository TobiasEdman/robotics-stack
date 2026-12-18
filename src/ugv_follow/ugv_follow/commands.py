"""Voice command vocabulary and parser (pure Python; no audio, no Vosk).

Vosk runs with a *restricted grammar* made of ``GRAMMAR_WORDS``, which is far more
accurate and faster than free-form dictation. ``parse_command`` maps recognised text
to one command. Safety first: any stop word wins over everything else in the phrase.
"""
from __future__ import annotations

import re
from typing import Optional

STOP = "stop"
FOLLOW = "follow"
FORWARD = "forward"
LEFT = "left"
RIGHT = "right"
FASTER = "faster"
SLOWER = "slower"
DISARM = "disarm"

ALL_COMMANDS = (STOP, FOLLOW, FORWARD, LEFT, RIGHT, FASTER, SLOWER, DISARM)
WEB_SAFE_STOP_COMMANDS = (STOP, DISARM, SLOWER)
WEB_DRIVE_COMMANDS = ("arm", FOLLOW, FORWARD, LEFT, RIGHT, FASTER)


def validate_command_source(cmd: str, source: str, *, web_drive: bool = False) -> tuple[bool, str]:
    """Allow-list commands by origin so `/voice_cmd` can never arm and unauthenticated web drive is opt-in."""
    c = (cmd or "").strip().lower()
    if source == "voice":
        if c in ALL_COMMANDS:
            return True, ""
        return False, f"command {c!r} not permitted from voice topic"
    if source == "web":
        if c in WEB_SAFE_STOP_COMMANDS:
            return True, ""
        if c in WEB_DRIVE_COMMANDS:
            if web_drive:
                return True, ""
            return False, "Web motion controls disabled (launch with web_drive:=true)"
        return False, f"unknown web command: {c!r}"
    return False, f"unknown command source: {source!r}"

STOP_WORDS = {"stop", "halt", "freeze", "wait", "brake", "emergency"}

GRAMMAR_WORDS = sorted(
    STOP_WORDS
    | {
        "follow", "me", "come", "here",
        "forward", "forwards", "ahead", "go", "move",
        "left", "right", "turn",
        "faster", "slower", "speed", "up", "slow", "down",
        "disarm", "sleep", "off", "shut",
        "robot", "rover", "please", "now",
    }
)

# Multi-word phrase FST passed to Vosk so motor hum, speaker echo ("following"),
# and single-syllable office chatter map to "[unk]" instead of false-triggering
# "halt", "wait", "freeze", or "right". One-word "stop" remains instant.
VOSK_PHRASES = [
    "stop",
    "rover stop",
    "please stop",
    "follow me",
    "come here",
    "go forward",
    "turn left",
    "turn right",
    "speed up",
    "slow down",
    "faster",
    "slower",
    "disarm",
    "shut down",
    "[unk]",
]

# One short spoken acknowledgement per command (kept very short on purpose).
ACK_TEXT = {
    STOP: "stopped",
    FOLLOW: "following",
    FORWARD: "forward",
    LEFT: "left",
    RIGHT: "right",
    FASTER: "faster",
    SLOWER: "slower",
    DISARM: "disarmed",
}


def _words(text: str) -> list[str]:
    return re.findall(r"[a-z']+", (text or "").lower())


def has_stop_word(text: str) -> bool:
    return any(w in STOP_WORDS for w in _words(text))


def parse_command(text: str) -> Optional[str]:
    """Return one of ``ALL_COMMANDS`` or ``None``. Stop always wins."""
    w = _words(text)
    if not w:
        return None
    ws = set(w)
    if ws & STOP_WORDS:
        return STOP
    if "disarm" in ws or "sleep" in ws or ("shut" in ws and "down" in ws) or ("off" in ws):
        return DISARM
    if "follow" in ws or ("come" in ws and ("here" in ws or "me" in ws)):
        return FOLLOW
    if "faster" in ws or ("speed" in ws and "up" in ws):
        return FASTER
    if "slower" in ws or ("slow" in ws and "down" in ws) or ("speed" in ws and "down" in ws):
        return SLOWER
    if "left" in ws:
        return LEFT
    if "right" in ws:
        return RIGHT
    if ws & {"forward", "forwards", "ahead"} or ("go" in ws) or ("move" in ws):
        return FORWARD
    return None
