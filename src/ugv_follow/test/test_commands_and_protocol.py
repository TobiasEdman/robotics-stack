import json

import pytest

from ugv_follow.commands import (
    ACK_TEXT, ALL_COMMANDS, DISARM, FASTER, FOLLOW, FORWARD, GRAMMAR_WORDS, LEFT, RIGHT, SLOWER, STOP,
    has_stop_word, parse_command, validate_command_source,
)
from ugv_follow.drive_protocol import WHEEL_HARD_LIMIT, build_drive, build_stop, twist_to_wheels


@pytest.mark.parametrize(
    "text,expected",
    [
        ("stop", STOP), ("halt", STOP), ("please stop now", STOP), ("freeze", STOP),
        ("stop following", STOP),  # stop always wins over follow
        ("follow me", FOLLOW), ("follow", FOLLOW), ("come here", FOLLOW),
        ("go forward", FORWARD), ("forward", FORWARD), ("move ahead", FORWARD),
        ("turn left", LEFT), ("left", LEFT), ("turn right", RIGHT),
        ("faster", FASTER), ("speed up", FASTER), ("slower", SLOWER), ("slow down", SLOWER),
        ("disarm", DISARM), ("shut down", DISARM), ("sleep", DISARM),
        ("", None), ("banana", None), ("[unk]", None),
    ],
)
def test_parse_command(text, expected):
    assert parse_command(text) == expected


def test_stop_word_detection_for_partial_results():
    assert has_stop_word("uh stop")
    assert not has_stop_word("follow me")


def test_grammar_covers_every_command_word_and_acks_are_one_word():
    words = set(GRAMMAR_WORDS)
    for phrase in ("stop", "follow me", "go forward", "turn left", "turn right", "faster", "slower", "disarm"):
        assert set(phrase.split()) <= words, phrase
    assert set(ACK_TEXT) == set(ALL_COMMANDS)
    assert all(len(t.split()) == 1 for t in ACK_TEXT.values())  # keep announcements very short
    json.dumps(GRAMMAR_WORDS + ["[unk]"])


def test_drive_wire_format_matches_ugv_driver_and_is_clamped():
    assert build_stop() == {"T": 1, "L": 0.0, "R": 0.0}
    l, r = twist_to_wheels(0.6, 0.0)
    assert (l, r) == (0.6, 0.6)
    l, r = twist_to_wheels(0.0, 1.0)
    assert l < 0 < r and l == pytest.approx(-r)
    msg = build_drive(2.0, 2.0)
    assert msg["T"] == 1 and max(abs(msg["L"]), abs(msg["R"])) <= WHEEL_HARD_LIMIT + 1e-9
    with pytest.raises(ValueError):
        build_drive(float("nan"), 0.0)


def test_stop_fires_even_while_speaker_is_deaf_and_non_stop_is_suppressed():
    """Regression test for Claude Code's PR #19 review: 'stop' must never be dropped during speaker deaf window."""
    from ugv_follow.voice import process_audio_chunk
    from ugv_follow.commands import STOP_WORDS

    # None of the spoken acknowledgements may contain a stop word (prevents self-triggering).
    for ack in ACK_TEXT.values():
        assert not (set(ack.lower().split()) & STOP_WORDS), ack

    class FakeRec:
        def __init__(self, *, final: bool, text: str) -> None:
            self._final = final
            self._text = text

        def AcceptWaveform(self, _data: bytes) -> bool:
            return self._final

        def Result(self) -> str:
            return json.dumps({"text": self._text})

        def PartialResult(self) -> str:
            return json.dumps({"partial": self._text})

    fired: list[tuple[str, str]] = []

    # 1. Non-stop command ("forward") during deaf window MUST be ignored (no echo self-trigger).
    st = process_audio_chunk(FakeRec(final=True, text="forward"), b"\x00\x00", deaf=True,
                             fired_partial_stop=False, on_command=lambda c, t: fired.append((c, t)))
    assert fired == [] and st is False

    # 2. Partial "stop" during deaf window at very low rms MUST STILL fire immediately!
    st = process_audio_chunk(FakeRec(final=False, text="stop"), b"\x00\x00", deaf=True,
                             fired_partial_stop=False, on_command=lambda c, t: fired.append((c, t)),
                             rms=50.0)
    assert fired == [(STOP, "stop")] and st is True

    # 3. Trailing final result of that same utterance does not double-fire STOP.
    st = process_audio_chunk(FakeRec(final=True, text="stop"), b"\x00\x00", deaf=True,
                             fired_partial_stop=st, on_command=lambda c, t: fired.append((c, t)))
    assert fired == [(STOP, "stop")] and st is False

    # 4. Final "halt" during deaf window (without prior partial) also fires immediately.
    st = process_audio_chunk(FakeRec(final=True, text="halt"), b"\x00\x00", deaf=True,
                             fired_partial_stop=False, on_command=lambda c, t: fired.append((c, t)))
    assert fired == [(STOP, "stop"), (STOP, "halt")] and st is False

    # 5. Low-confidence noise forced into a phrase is rejected.
    class LowConfRec:
        def AcceptWaveform(self, _d: bytes) -> bool:
            return True

        def Result(self) -> str:
            return json.dumps({"text": "turn right", "result": [{"word": "turn", "conf": 0.4}, {"word": "right", "conf": 0.3}]})

    process_audio_chunk(LowConfRec(), b"\x00\x00", deaf=False, fired_partial_stop=False,
                        on_command=lambda c, t: fired.append((c, t)))
    assert len(fired) == 2

    # 6. Low-confidence final STOP while deaf STILL fires (STOP is never confidence-gated).
    class LowConfStopRec:
        def AcceptWaveform(self, _d: bytes) -> bool:
            return True

        def Result(self) -> str:
            return json.dumps({"text": "stop", "result": [{"word": "stop", "conf": 0.2}]})

    process_audio_chunk(LowConfStopRec(), b"\x00\x00", deaf=True, fired_partial_stop=False,
                        on_command=lambda c, t: fired.append((c, t)), rms=50.0)
    assert fired[-1] == (STOP, "stop")


def test_command_source_allowlist_blocks_voice_arm_and_gates_web_drive():
    assert "arm" not in ALL_COMMANDS
    assert validate_command_source("arm", "voice", web_drive=True)[0] is False
    assert validate_command_source("stop", "voice", web_drive=False) == (True, "")
    assert validate_command_source("follow", "voice", web_drive=False) == (True, "")

    # Web safe stop/slow commands always allowed even when web_drive=False
    for safe_cmd in ("stop", "disarm", "slower"):
        assert validate_command_source(safe_cmd, "web", web_drive=False) == (True, "")

    # Web motion/arm commands require web_drive=True
    for move_cmd in ("arm", "follow", "forward", "left", "right", "faster"):
        assert validate_command_source(move_cmd, "web", web_drive=False)[0] is False
        assert validate_command_source(move_cmd, "web", web_drive=True) == (True, "")



