"""Local desktop connection defaults. A .env file is data, never executed."""
from dataclasses import dataclass, field
import os
from pathlib import Path
from typing import Optional

from ros_telemetry import DEFAULT_NS

DEFAULT_HOST = "192.168.1.208"
DEFAULT_SERIAL = "1591131"
DEFAULT_USER = "kuka"
ENV_PATH = Path(__file__).resolve().with_name(".env")
KEYS = (
    "KUKA_ROBOT_HOST", "KUKA_ROBOT_ID", "KUKA_SSH_USER",
    "KUKA_SSH_PASSWORD", "KUKA_ROS_NAMESPACE", "KUKA_MQTT_HOST",
)


@dataclass(frozen=True)
class ConnectionSettings:
    robot_host: str = DEFAULT_HOST
    robot_id: str = DEFAULT_SERIAL
    ssh_user: str = DEFAULT_USER
    ros_namespace: str = DEFAULT_NS
    mqtt_host: str = DEFAULT_HOST
    ssh_password: Optional[str] = field(default=None, repr=False)
    explicit_ssh_target: bool = False

    def password_for(self, host, user, namespace):
        """Do not reuse configured credentials for a manually changed target."""
        if self.explicit_ssh_target and (host, user, namespace) == (
            self.robot_host, self.ssh_user, self.ros_namespace
        ):
            return self.ssh_password
        return None


def load_connection_settings(path=ENV_PATH, environ=None):
    """Load project-local UTF-8 dotenv; process environment wins, no expansion."""
    path = Path(path)
    environ = os.environ if environ is None else environ
    values = {}
    if path.exists():
        try:
            from dotenv import dotenv_values
        except ImportError:
            raise RuntimeError("Install requirements.txt to read .env") from None
        try:
            values.update(dotenv_values(path, encoding="utf-8-sig", interpolate=False))
        except (OSError, UnicodeError):
            raise RuntimeError("Could not read local .env (expected UTF-8)") from None
    file_values = values.copy()
    values.update({key: environ[key] for key in KEYS if key in environ})

    def setting(key, default, source=values):
        value = source.get(key)
        return value.strip() if value is not None and value.strip() else default

    host = setting("KUKA_ROBOT_HOST", DEFAULT_HOST)
    password = values.get("KUKA_SSH_PASSWORD")
    # Env overrides must not redirect a file-stored password to another target.
    if "KUKA_SSH_PASSWORD" not in environ and password is not None:
        target_defaults = (
            ("KUKA_ROBOT_HOST", DEFAULT_HOST),
            ("KUKA_SSH_USER", DEFAULT_USER),
            ("KUKA_ROS_NAMESPACE", DEFAULT_NS),
        )
        if any(setting(key, default) != setting(key, default, file_values)
               for key, default in target_defaults):
            password = None
    explicit = bool((values.get("KUKA_ROBOT_HOST") or "").strip()
                    and (values.get("KUKA_SSH_USER") or "").strip())
    if password is not None and not explicit:
        raise RuntimeError("Set KUKA_ROBOT_HOST and KUKA_SSH_USER before using KUKA_SSH_PASSWORD")
    return ConnectionSettings(
        robot_host=host,
        robot_id=setting("KUKA_ROBOT_ID", DEFAULT_SERIAL),
        ssh_user=setting("KUKA_SSH_USER", DEFAULT_USER),
        ros_namespace=setting("KUKA_ROS_NAMESPACE", DEFAULT_NS),
        mqtt_host=setting("KUKA_MQTT_HOST", host),
        ssh_password=password,
        explicit_ssh_target=explicit,
    )
