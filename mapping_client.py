"""Worker transport for native mapping; reuse the existing authenticated SSH."""
import base64
import json
from pathlib import Path
import time
import zipfile

from mapping_service_bridge import PREFIX, SUFFIXES, MAX_EXPORT, validate
from ros_telemetry import _remote_python

MAX_OUTPUT = 24 * 1024 * 1024


def request(reader, action, identity):
    name, app_id, map_id = identity
    validate(name, app_id, map_id)
    source = Path(__file__).with_name("mapping_service_bridge.py").read_text(encoding="utf-8")
    command = _remote_python(reader.namespace, source, (action, name, str(app_id), str(map_id)))
    channel = reader.open_control_channel()
    try:
        channel.settimeout(8)
        channel.exec_command(command)
        output = bytearray()
        errors = bytearray()
        deadline = time.monotonic() + 65
        while time.monotonic() < deadline:
            if channel.recv_ready():
                output.extend(channel.recv(65536))
                if len(output) > MAX_OUTPUT:
                    raise RuntimeError("Oversized mapping reply")
            if channel.recv_stderr_ready():
                errors.extend(channel.recv_stderr(8192))
                del errors[:-4096]
            if channel.exit_status_ready() and not channel.recv_ready():
                break
            time.sleep(.015)
        else:
            raise RuntimeError("Mapping request outcome unknown; refresh status before further action")
        if channel.recv_exit_status() != 0:
            raise RuntimeError("Mapping worker failed: " + errors.decode("utf-8", "replace"))
        lines = [line for line in output.splitlines() if line.startswith(PREFIX.encode())]
        if len(lines) != 1:
            raise RuntimeError("No unique mapping reply; status unknown")
        result = json.loads(lines[0][len(PREFIX):])
        if not isinstance(result, dict) or type(result.get("ok")) is not bool:
            raise RuntimeError("Invalid mapping reply")
        return result
    finally:
        channel.close()


def unpack_files(name, result):
    if not result.get("ok") or not isinstance(result.get("files"), dict):
        raise ValueError(result.get("error", "No files"))
    files = {}
    total = 0
    for filename, encoded in result["files"].items():
        if filename not in {name + s for s in SUFFIXES} or not isinstance(encoded, str):
            raise ValueError("Unexpected map filename")
        data = base64.b64decode(encoded, validate=True)
        total += len(data)
        if total > MAX_EXPORT:
            raise ValueError("Export exceeds 16 MiB")
        files[filename] = data
    if not files:
        raise ValueError("No map files")
    return files


def save_files(path, files):
    # Exclusive creation: never overwrite a local archive.
    with zipfile.ZipFile(path, "x", compression=zipfile.ZIP_STORED) as archive:
        for name, data in files.items():
            archive.writestr(name, data)


def pgm_preview(data, limit=460):
    """Bounded P5 grayscale preview, no inferred resolution or world coordinates."""
    i = 0
    tokens = []
    for _ in range(4):
        while i < len(data):
            if data[i:i+1] == b"#":
                j = data.find(b"\n", i, min(len(data), i+4096))
                if j < 0:
                    raise ValueError("Invalid PGM comment")
                i = j+1
            elif data[i:i+1].isspace():
                i += 1
            else:
                break
            if i > 65536:
                raise ValueError("Oversized PGM header")
        start = i
        while i < len(data) and not data[i:i+1].isspace() and i-start < 32:
            i += 1
        tokens.append(data[start:i])
    if tokens[0] != b"P5" or tokens[3] != b"255":
        raise ValueError("Preview supports 8-bit P5 PGM only")
    w, h = int(tokens[1]), int(tokens[2])
    if not (0 < w <= 16000 and 0 < h <= 16000 and w*h <= MAX_EXPORT):
        raise ValueError("Invalid image dimensions")
    if data[i:i+2] == b"\r\n" and len(data)-i-2 == w*h:
        i += 2
    elif data[i:i+1].isspace():
        i += 1
    else:
        raise ValueError("Missing PGM separator")
    if len(data)-i != w*h:
        raise ValueError("Invalid PGM size")
    step = max(1, (max(w,h)+limit-1)//limit)
    nw, nh = (w+step-1)//step, (h+step-1)//step
    pixels = b"".join(data[i+y*w:i+(y+1)*w:step] for y in range(0,h,step))
    return f"P5\n{nw} {nh}\n255\n".encode() + pixels
