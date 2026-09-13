from r_link.input.keyboard import HeldKeyboardListener, KeyboardQueue, keycode_to_name


def test_keycode_normalization_and_queue() -> None:
    assert keycode_to_name(ord("W")) == "w"
    assert keycode_to_name(32) == "space"
    assert keycode_to_name(256) == "esc"
    assert keycode_to_name(-1) is None

    queue = KeyboardQueue()
    queue.on_keycode(ord("A"))
    queue.push("R")
    assert queue.drain() == ["a", "r"]
    assert queue.drain() == []


class _FakeKey:
    def __init__(self, char: str) -> None:
        self.char = char


def test_held_keys_repeat_but_actions_are_edge_triggered() -> None:
    queue = KeyboardQueue()
    listener = HeldKeyboardListener(queue, {"w"})
    listener._on_press(_FakeKey("w"))
    assert listener.held_keys() == ["w"]
    assert queue.drain() == []
    listener._on_press(_FakeKey("t"))
    listener._on_press(_FakeKey("t"))
    assert queue.drain() == ["t"]
    listener._on_release(_FakeKey("w"))
    assert listener.held_keys() == []
