import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from connection_settings import ConnectionSettings, load_connection_settings
from kuka_joystick import App


class ConnectionSettingsTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.path = Path(self.temp.name) / ".env"

    def test_missing_file_retains_defaults_and_password_prompt(self):
        self.assertEqual(load_connection_settings(self.path, {}), ConnectionSettings())

    def test_config_preserves_password_characters_literally(self):
        self.path.write_text(
            "KUKA_ROBOT_HOST=192.0.2.10\nKUKA_ROBOT_ID=123\n"
            "KUKA_SSH_USER=operator\nKUKA_ROS_NAMESPACE=/lab\n"
            "KUKA_SSH_PASSWORD='synthetic # ${VALUE}= with spaces'\n",
            encoding="utf-8-sig",
        )
        config = load_connection_settings(self.path, {})
        self.assertEqual(config.mqtt_host, "192.0.2.10")
        self.assertEqual(config.robot_id, "123")
        self.assertEqual(config.password_for("192.0.2.10", "operator", "/lab"),
                         "synthetic # ${VALUE}= with spaces")
        self.assertNotIn("synthetic", repr(config))
        for target in [("192.0.2.11", "operator", "/lab"),
                       ("192.0.2.10", "other", "/lab"),
                       ("192.0.2.10", "operator", "/other")]:
            self.assertIsNone(config.password_for(*target))

    def test_environment_overrides_file_and_explicit_empty_is_key_mode(self):
        self.path.write_text("KUKA_ROBOT_HOST=old\nKUKA_SSH_USER=operator\n"
                             "KUKA_SSH_PASSWORD=test-only\n", encoding="utf-8")
        config = load_connection_settings(self.path, {
            "KUKA_ROBOT_HOST": "new", "KUKA_MQTT_HOST": "broker",
            "KUKA_SSH_PASSWORD": "",
        })
        self.assertEqual(config.robot_host, "new")
        self.assertEqual(config.mqtt_host, "broker")
        self.assertEqual(config.password_for("new", "operator", config.ros_namespace), "")

    def test_env_target_override_does_not_redirect_file_password(self):
        self.path.write_text("KUKA_ROBOT_HOST=old\nKUKA_SSH_USER=operator\n"
                             "KUKA_SSH_PASSWORD=test-only\n", encoding="utf-8")
        config = load_connection_settings(self.path, {"KUKA_ROBOT_HOST": "new"})
        self.assertIsNone(config.password_for("new", "operator", config.ros_namespace))

    def test_password_without_explicit_target_is_refused(self):
        self.path.write_text("KUKA_SSH_PASSWORD=test-only\n", encoding="utf-8")
        with self.assertRaisesRegex(RuntimeError, "Set KUKA_ROBOT_HOST"):
            load_connection_settings(self.path, {})

    def make_app(self, config, *, host=None):
        def var(value):
            return Mock(get=Mock(return_value=value))
        return SimpleNamespace(
            real_session=Mock(busy=False), bench_dialog=None,
            connected_reader=Mock(return_value=None),
            ssh_host=var(host or config.robot_host), ssh_user=var(config.ssh_user),
            ros_ns=var(config.ros_namespace), ros_status=Mock(),
            start_ros_reader=Mock(), root=Mock(),
        )

    def test_configured_password_skips_prompt(self):
        for password in ("test-only", ""):
            with self.subTest(password=password):
                config = ConnectionSettings(ssh_password=password, explicit_ssh_target=True)
                app = self.make_app(config)
                with patch("kuka_joystick.load_connection_settings", return_value=config), \
                     patch("kuka_joystick.simpledialog.askstring") as ask:
                    App.connect_ros(app)
                ask.assert_not_called()
                app.start_ros_reader.assert_called_once_with(
                    config.robot_host, config.ssh_user, config.ros_namespace, password)

    def test_changed_target_and_unconfigured_password_use_prompt(self):
        for config, host in [(ConnectionSettings(), None),
                             (ConnectionSettings(ssh_password="test-only",
                                                 explicit_ssh_target=True), "other")]:
            app = self.make_app(config, host=host)
            with patch("kuka_joystick.load_connection_settings", return_value=config), \
                 patch("kuka_joystick.simpledialog.askstring", return_value=None) as ask:
                App.connect_ros(app)
            ask.assert_called_once()
            app.start_ros_reader.assert_not_called()

    def test_existing_ssh_connection_is_reused_without_reading_config(self):
        app = self.make_app(ConnectionSettings())
        app.connected_reader.return_value = object()
        with patch("kuka_joystick.load_connection_settings") as load, \
             patch("kuka_joystick.simpledialog.askstring") as ask:
            App.connect_ros(app)
        load.assert_not_called()
        ask.assert_not_called()
        app.start_ros_reader.assert_not_called()
