"""The app's options menu on the Mac side: the frame's menu flag and the app's own messages."""
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from foldcell.teleop import quest as Q  # noqa: E402


def _frame(**kw):
    return {"type": "frame", "seq": 1, "t": 1.0, "hands": {}, **kw}


def test_menu_flag_parsed():
    assert Q.parse_frame(_frame(menu=True), 0).menu
    assert not Q.parse_frame(_frame(), 0).menu


def test_app_messages_reach_the_loop_in_order():
    s = Q.QuestServer("127.0.0.1", 0)
    s._rec = None  # set by start(); not started here
    t = time.monotonic_ns()
    for name in ("replace", "reset", "home"):
        s._on_message(json.dumps({"type": "action", "name": name}), t)
    s._on_message(json.dumps({"type": "options", "options": {"view.high": 1}}), t)
    msgs = s.messages()
    assert [m.get("name") for m in msgs[:3]] == ["replace", "reset", "home"]
    assert msgs[3]["options"] == {"view.high": 1} and all(m["recv_ns"] == t for m in msgs)
    assert s.messages() == [] and s.stats().bad_frames == 0
