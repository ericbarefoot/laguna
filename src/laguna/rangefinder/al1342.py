"""HTTP access to the ifm AL1342 IO-Link master.

These calls use only the standard library.
"""

from __future__ import annotations

import json
import urllib.request


def read_pdin_hex(al1342_ip: str, pdin_port: int, timeout: float = 5.0) -> str:
    """Read one port's current process data.

    Args:
        al1342_ip: Address of the AL1342.
        pdin_port: IO-Link port number on the AL1342, 1 to 8.
        timeout: HTTP timeout in seconds.

    Returns:
        Process data as a hex string. Pass it to a function in `decoders`.

    Raises:
        RuntimeError: If the AL1342 answers with a code other than 200, for
            example because nothing is connected to the port.
        OSError: If the AL1342 cannot be reached.
    """
    adr = f"/iolinkmaster/port[{pdin_port}]/iolinkdevice/pdin/getdata"
    payload = json.dumps({"code": "request", "cid": -1, "adr": adr}).encode()
    req = urllib.request.Request(
        f"http://{al1342_ip}/", data=payload, headers={"Content-Type": "application/json"}
    )
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        body = json.loads(resp.read())
    if body.get("code") != 200:
        raise RuntimeError(
            f"AL1342 returned code {body.get('code')} for {adr} — "
            f"check pdin_port and that the device is connected"
        )
    return body["data"]["value"]


def write_acyclic(
    al1342_ip: str,
    pdin_port: int,
    index: int,
    subindex: int,
    value: str,
    timeout: float = 5.0,
) -> None:
    """Write one device parameter through the AL1342.

    Args:
        al1342_ip: Address of the AL1342.
        pdin_port: IO-Link port number on the AL1342, 1 to 8.
        index: IO-Link parameter index on the device.
        subindex: IO-Link parameter subindex.
        value: Value as a hex string, such as `"01"`.
        timeout: HTTP timeout in seconds.

    Raises:
        RuntimeError: If the AL1342 answers with a code other than 200.
        OSError: If the AL1342 cannot be reached.
    """
    payload = json.dumps({
        "code": "request", "cid": -1,
        "adr": f"/iolinkmaster/port[{pdin_port}]/iolinkdevice/iolwriteacyclic",
        "data": {"index": index, "subindex": subindex, "value": value},
    }).encode()
    req = urllib.request.Request(
        f"http://{al1342_ip}/", data=payload, headers={"Content-Type": "application/json"}
    )
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        body = json.loads(resp.read())
    if body.get("code") != 200:
        raise RuntimeError(
            f"AL1342 returned code {body.get('code')} writing index={index} "
            f"subindex={subindex} on port {pdin_port}"
        )
