"""One-shot OEM mapping lifecycle operations inside ros2runtime.

No motion, map activation, task dispatch, restart or safety commands.
"""
import base64
import json
import math
import os
from pathlib import Path
import re
import stat
import sys

PREFIX = "KUKA_MAPPING "
MAP_DIR = Path("/opt/robot/map")
COMMANDS = {"start": 1, "stop": 2, "generate": 3}
SUFFIXES = (".pgm", ".yaml", ".yml", ".xml", ".png", ".json")
MAX_EXPORT = 16 * 1024 * 1024


def validate(name, app_id, map_id):
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,63}", name):
        raise ValueError("Map name: 1–64 ASCII letters, numbers, underscores or hyphens")
    if type(app_id) is not int or type(map_id) is not int or not (1 <= app_id <= 65535 and 1 <= map_id <= 65535):
        raise ValueError("App ID and map ID must be 1–65535")


def conflicts(name, directory=MAP_DIR):
    # Include unknown extensions and case-insensitive matches to avoid accidental reuse.
    return sorted(p.name for p in directory.iterdir()
                  if p.name.casefold() == name.casefold() or
                  p.name.casefold().startswith(name.casefold() + "."))


def read_named_files(name, directory=MAP_DIR):
    files = {}
    total = 0
    for suffix in SUFFIXES:
        path = directory / (name + suffix)
        try:
            fd = os.open(str(path), os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
        except FileNotFoundError:
            continue
        with os.fdopen(fd, "rb") as stream:
            st = os.fstat(stream.fileno())
            if not stat.S_ISREG(st.st_mode) or st.st_size > MAX_EXPORT - total:
                raise RuntimeError("Not a regular map file or export exceeds 16 MiB")
            data = stream.read(MAX_EXPORT - total + 1)
            total += len(data)
            after = os.fstat(stream.fileno())
            if total > MAX_EXPORT or len(data) != st.st_size or after.st_mtime_ns != st.st_mtime_ns:
                raise RuntimeError("Map changed during read or export too large")
            files[path.name] = base64.b64encode(data).decode("ascii")
    if not files:
        raise RuntimeError("No matching native map files; inspect generation status/logs")
    return files


def permit(action, state, app_id, existing):
    if state["error_info"]:
        raise RuntimeError("Mapping module reports error: " + state["error_info"])
    if action == "start" and (state["module_status"] != 0 or state["app_id"] != 0):
        raise RuntimeError("Start requires idle module (status=0, app_id=0)")
    if action == "stop" and (state["module_status"] != 1 or state["app_id"] != app_id):
        raise RuntimeError("Stop requires active mapping with matching app_id")
    if action == "generate" and (state["module_status"] != 0 or state["app_id"] not in (0, app_id)):
        raise RuntimeError("Generate requires confirmed idle module after Stop")
    if action in ("start", "generate") and existing:
        raise RuntimeError("Map name already exists: " + ", ".join(existing))


def run(namespace, action, name, app_id, map_id):
    validate(name, app_id, map_id)
    if action not in (*COMMANDS, "status", "export"):
        raise ValueError("Unsupported mapping action")
    if action == "export":
        return {"ok": True, "files": read_named_files(name)}

    import rclpy
    from nav_interfaces.srv import MappingControlService, MappingModuleStatus
    rclpy.init(args=[])
    node = rclpy.create_node("kuka_lab_mapping_client")
    try:
        def call(service_type, suffix, request, timeout):
            client = node.create_client(service_type, namespace + "/" + suffix)
            try:
                if not client.wait_for_service(timeout_sec=6.):
                    raise RuntimeError(suffix + " unavailable")
                future = client.call_async(request)
                rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
                if not future.done() or future.result() is None:
                    raise RuntimeError(suffix + " response unknown; refresh status, do not retry blindly")
                return future.result()
            finally:
                node.destroy_client(client)

        def status():
            reply = call(MappingModuleStatus, "MappingModuleStatus", MappingModuleStatus.Request(), 8.)
            progress = float(reply.progress)
            return {"module_status": int(reply.module_status), "progress": progress if math.isfinite(progress) else None,
                    "error_info": str(reply.error_info), "app_id": int(reply.app_id)}

        before = status()
        existing = conflicts(name)
        if action == "status":
            return {"ok": True, "status": before, "existing": existing}
        permit(action, before, app_id, existing)
        request = MappingControlService.Request(command=COMMANDS[action], app_id=app_id,
                                               map_id=map_id, map_name=name)
        reply = call(MappingControlService, "MappingControlService", request, 20.)
        # Report acceptance independently of the status query; never resend.
        result = {"ok": bool(reply.result), "accepted": bool(reply.result), "before": before}
        try:
            result["status"] = status()
            result["existing"] = conflicts(name)
        except Exception as exc:
            result["status_error"] = str(exc)
        return result
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    try:
        namespace, action, name, app, map_id = sys.argv[1:]
        if not re.fullmatch(r"/[A-Za-z0-9_]+(?:/[A-Za-z0-9_]+)*", namespace):
            raise ValueError("Invalid ROS namespace")
        result = run(namespace, action, name, int(app), int(map_id))
    except Exception as exc:
        result = {"ok": False, "error": str(exc)}
    print(PREFIX + json.dumps(result, allow_nan=False, separators=(",", ":")), flush=True)


if __name__ == "__main__":
    main()
