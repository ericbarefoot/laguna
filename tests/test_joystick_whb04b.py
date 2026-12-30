"""WHB04B pendant driver: decoding, disconnect handling, display encoding.

Report bytes are copied from captures of the lab's pendant (laguna#72).
"""

import errno
import os

import pytest

from laguna.joystick import (
    AxisChanged,
    Button,
    ButtonPressed,
    ButtonReleased,
    Connected,
    Disconnected,
    DisconnectReason,
    DisplayMode,
    STEP_SIZE_M,
    FakePendant,
    SpeedChanged,
    SpeedKnob,
    Whb04bPendant,
    WheelTurned,
    find_receiver,
    whb04b,
)
from laguna.joystick.protocol import ReportDecoder, encode_display


def report(text: str) -> bytes:
    return bytes.fromhex(text.replace(" ", ""))


IDLE_X = report("04 10 00 00 1b 11 00 10")
LOST = report("04 10 00 00 00 00 00 10")
MACRO_10_DOWN = report("04 10 10 00 1b 11 00 00")
TICK_UP = report("04 10 00 00 0d 11 01 10")
TICK_DOWN = report("04 10 00 00 0d 11 ff 10")


def connected_decoder() -> ReportDecoder:
    decoder = ReportDecoder()
    decoder.feed(IDLE_X)
    return decoder


def test_first_report_connects_and_states_knobs():
    assert ReportDecoder().feed(IDLE_X) == [
        Connected(),
        AxisChanged("X"),
        SpeedChanged(SpeedKnob.P100),
    ]


def test_repeated_idle_report_is_silent():
    assert connected_decoder().feed(IDLE_X) == []


def test_button_press_and_release():
    decoder = connected_decoder()
    assert decoder.feed(MACRO_10_DOWN) == [ButtonPressed(Button.MACRO_10)]
    assert decoder.held == {Button.MACRO_10}
    assert decoder.feed(IDLE_X) == [ButtonReleased(Button.MACRO_10)]


def test_fn_combination_reports_both_buttons():
    events = connected_decoder().feed(report("04 10 0c 10 1b 11 00 00"))
    assert events == [ButtonPressed(Button.FN), ButtonPressed(Button.MACRO_10)]


@pytest.mark.parametrize(("data", "ticks"), [(TICK_UP, 1), (TICK_DOWN, -1)])
def test_wheel_ticks_are_signed_and_carry_knob_state(data, ticks):
    events = connected_decoder().feed(data)
    assert events[-1] == WheelTurned(ticks, "X", SpeedKnob.P2)


@pytest.mark.parametrize("code", [0x00, 0x06, 0x15, 0x16, 0x17, 0x99])
def test_unused_knob_positions_yield_no_axis(code):
    decoder = connected_decoder()
    events = decoder.feed(bytes([4, 0x10, 0, 0, 0x0D, code, 1, 0x10]))
    assert AxisChanged(None) in events
    assert events[-1] == WheelTurned(1, None, SpeedKnob.P2)


def test_all_zero_report_disconnects_without_inventing_a_release():
    decoder = connected_decoder()
    decoder.feed(MACRO_10_DOWN)
    assert decoder.feed(LOST) == [Disconnected(DisconnectReason.PENDANT_LOST)]
    assert not decoder.connected
    assert decoder.held == frozenset()
    assert decoder.feed(IDLE_X)[0] == Connected()


@pytest.mark.parametrize("data", [b"", b"\x04\x10", bytes(8), IDLE_X + b"\x00"])
def test_malformed_report_is_ignored(data):
    assert ReportDecoder().feed(data) == []


def test_step_sizes_are_metres_and_only_for_labelled_positions():
    assert STEP_SIZE_M == {
        SpeedKnob.P2: 0.001,
        SpeedKnob.P5: 0.01,
        SpeedKnob.P10: 0.1,
        SpeedKnob.P30: 1.0,
    }


def test_display_encoding_matches_bytes_verified_on_the_lcd():
    reports = encode_display(DisplayMode.STEP, [1.2345, -2.5, 3.0])
    assert [r.hex() for r in reports] == [
        "06fefdfe01010029",
        "0609020088930300",
        "0600000000000000",
    ]


def test_display_feed_number():
    reports = encode_display(DisplayMode.STEP, [0, 0, 0], feed=111)
    payload = b"".join(r[1:] for r in reports)
    assert payload[16:18] == (111).to_bytes(2, "little")  # as F:111 on the pendant


@pytest.mark.parametrize(
    ("mode", "numbered", "flags"),
    [
        (DisplayMode.CON, False, 0x00),
        (DisplayMode.PERCENT, False, 0x03),
        (DisplayMode.RESET, False, 0x40),
        (DisplayMode.STEP, True, 0x81),
    ],
)
def test_display_flags(mode, numbered, flags):
    assert encode_display(mode, [0, 0, 0], numbered)[0][4] == flags


@pytest.mark.parametrize("bad", [[1, 2], [float("nan"), 0, 0], [0, 70000, 0]])
def test_display_rejects_unshowable_values(bad):
    with pytest.raises(ValueError):
        encode_display(DisplayMode.CON, bad)


@pytest.fixture
def fifo(tmp_path):
    """A named pipe standing in for the hidraw node, plus a writer for it."""
    path = tmp_path / "hidraw-fake"
    os.mkfifo(path)
    writer = os.open(path, os.O_RDWR | os.O_NONBLOCK)
    yield str(path), writer
    os.close(writer)


def test_driver_reads_reports_from_the_device(fifo):
    path, writer = fifo
    pendant = Whb04bPendant(finder=lambda: path)
    pendant.connect()
    assert pendant.receiver_open and not pendant.connected
    assert pendant.read(0.0) == []  # silence proves nothing
    os.write(writer, IDLE_X)
    assert pendant.read(1.0)[0] == Connected()
    pendant.disconnect()
    assert not pendant.receiver_open and not pendant.connected


def test_read_empties_the_whole_backlog(fifo, monkeypatch):
    path, writer = fifo
    pendant = Whb04bPendant(finder=lambda: path)
    pendant.connect()
    os.write(writer, TICK_UP * 3)
    real_read = os.read
    # hidraw returns one report per read; a pipe is a byte stream, so cap the size.
    with monkeypatch.context() as patched:
        patched.setattr(whb04b.os, "read", lambda fd, size: real_read(fd, 8))
        events = pendant.read(1.0)
    pendant.disconnect()
    assert sum(isinstance(e, WheelTurned) for e in events) == 3


def test_read_error_disconnects_and_a_later_read_reopens(fifo, monkeypatch):
    path, writer = fifo
    pendant = Whb04bPendant(finder=lambda: path)
    pendant.connect()
    os.write(writer, IDLE_X)
    pendant.read(1.0)

    def unplugged(fd, size):
        raise OSError(errno.EIO, "Input/output error")

    with monkeypatch.context() as patched:
        patched.setattr(whb04b.os, "read", unplugged)
        os.write(writer, IDLE_X)
        events = pendant.read(1.0)
    assert [type(e) for e in events] == [Disconnected]
    assert events[0].reason is DisconnectReason.READ_ERROR
    assert not pendant.receiver_open

    os.read(writer, 64)  # the patched read never drained the pipe
    pendant.read(0.0)
    assert pendant.receiver_open and not pendant.connected
    pendant.disconnect()


def test_failed_display_write_disconnects(fifo):
    path, writer = fifo
    pendant = Whb04bPendant(finder=lambda: path)
    pendant.connect()
    os.write(writer, IDLE_X)
    pendant.read(1.0)
    # A pipe refuses the HID ioctl, as a vanished receiver would.
    assert pendant.write_display(DisplayMode.STEP, [0, 0, 0]) is False
    assert pendant.read(0.0)[0].reason is DisconnectReason.WRITE_ERROR
    pendant.disconnect()


def test_connect_times_out_without_a_receiver():
    pendant = Whb04bPendant(finder=lambda: None, connect_timeout_s=0.0)
    with pytest.raises(TimeoutError):
        pendant.connect()


def test_find_receiver_matches_vendor_and_product(tmp_path):
    for name, hid_id in [("hidraw0", "0000413C:00004503"), ("hidraw4", "000010CE:0000EB93")]:
        node = tmp_path / name / "device"
        node.mkdir(parents=True)
        (node / "uevent").write_text(f"HID_ID=0003:{hid_id}\n")
    assert find_receiver(tmp_path) == "/dev/hidraw4"


def test_fake_pendant_goes_through_the_real_decoder():
    pendant = FakePendant()
    pendant.connect()
    pendant.turn_axis_knob("Z")
    pendant.turn_wheel(-3)
    pendant.press(Button.STEP)
    pendant.power_off()
    events = pendant.read()
    assert WheelTurned(-3, "Z", SpeedKnob.P2) in events
    assert ButtonPressed(Button.STEP) in events
    assert events[-1] == Disconnected(DisconnectReason.PENDANT_LOST)
    assert not pendant.connected
