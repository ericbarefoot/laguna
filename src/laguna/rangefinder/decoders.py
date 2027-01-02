"""Decoders for rangefinder process data read from an IO-Link master.

Each takes the hex string from `read_pdin_hex()`.
"""

from typing import Any, Dict


def decode_od2000_pdin(hex_str: str) -> Dict[str, Any]:
    """Decode SICK OD2000 process data.

    Bytes 0 to 3 are the distance in nm (signed, big-endian), byte 4 is the
    scale and byte 5 holds the two switching outputs.

    Args:
        hex_str: Process data, at least 6 bytes as hex.

    Returns:
        Dict with `distance_nm`, `distance_mm`, `scale`, and booleans `q1` and
        `q2`. `scale` is reported but not applied to the distance.
    """
    raw = bytes.fromhex(hex_str)
    distance_nm = int.from_bytes(raw[0:4], "big", signed=True)
    return {
        "distance_nm": distance_nm,
        "distance_mm": distance_nm / 1_000_000,
        "scale": raw[4],
        "q1": bool(raw[5] & 0x01),
        "q2": bool(raw[5] & 0x02),
    }


def decode_wtt12l_pdin(hex_str: str) -> Dict[str, Any]:
    """Decode process data from a WTT12L connected directly over IO-Link.

    Bytes 0 and 1 are the distance in mm (big-endian) and byte 3 holds the two
    switching signals.

    Warning:
        This layout has not been confirmed on hardware. `WTT12LRangefinder` uses
        `decode_dp4200_wtt12l_analog_pdin()` instead.

    Args:
        hex_str: Process data, at least 4 bytes as hex.

    Returns:
        Dict with `distance_mm` and booleans `ql1` and `ql2`.
    """
    raw = bytes.fromhex(hex_str)
    distance_mm = int.from_bytes(raw[0:2], "big", signed=False)
    return {
        "distance_mm": distance_mm,
        "ql1": bool(raw[3] & 0x01),
        "ql2": bool(raw[3] & 0x02),
    }


def decode_dp4200_wtt12l_analog_pdin(
    hex_str: str,
    near_mm: float = 100.0,
    far_mm: float = 1400.0,
) -> Dict[str, Any]:
    """Decode a WTT12L analog output read through a DP4200 converter.

    The first two bytes are the current in µA. 4 mA maps to `near_mm` and 20 mA
    maps to `far_mm`, in a straight line. Currents outside 4 to 20 mA are
    extrapolated and not rejected.

    Warning:
        The default 100 to 1400 mm span is an assumption. It must match the span
        taught to the sensor. A calibration file avoids the question, because it
        works from the current.

    Args:
        hex_str: Process data, at least 2 bytes as hex.
        near_mm: Distance in mm at 4 mA.
        far_mm: Distance in mm at 20 mA.

    Returns:
        Dict with `current_ma` (mA) and `distance_mm` (mm).
    """
    raw = bytes.fromhex(hex_str)
    channel1_raw = int.from_bytes(raw[0:2], "big", signed=False)
    current_ma = channel1_raw / 1000.0
    distance_mm = near_mm + (current_ma - 4.0) / 16.0 * (far_mm - near_mm)
    return {
        "current_ma": current_ma,
        "distance_mm": distance_mm,
    }
