import queue
import threading
import unittest
from unittest.mock import Mock
from ros_telemetry import SSHReader
from bench_desktop import worker,HeldInput

class SharedSSHTests(unittest.TestCase):
    def reader(self):
        r=SSHReader('host','user','secret','/ns',lambda *a:None)
        transport=Mock(is_active=Mock(return_value=True),is_authenticated=Mock(return_value=True))
        r._transport=transport
        return r,transport
    def test_requires_existing_ready_connection(self):
        r,t=self.reader()
        self.assertFalse(r.is_ready())
        with self.assertRaises(RuntimeError):r.open_control_channel()
        t.open_session.assert_not_called()
        r._ready.set()
        channel=r.open_control_channel()
        self.assertIs(channel,t.open_session.return_value)
        t.open_session.assert_called_once_with(timeout=7)
        r.close()
        self.assertFalse(r.is_ready())
        with self.assertRaises(RuntimeError):r.open_control_channel()
    def test_worker_closes_channel_not_shared_transport(self):
        ch=Mock(recv_ready=Mock(return_value=False),recv_stderr_ready=Mock(return_value=False),exit_status_ready=Mock(return_value=True),recv_exit_status=Mock(return_value=0))
        r=Mock(namespace='/ns',is_ready=Mock(return_value=True),open_control_channel=Mock(return_value=ch))
        events=queue.Queue()
        worker(r,'held',events,threading.Event(),threading.Event(),queue.Queue(),HeldInput())
        r.open_control_channel.assert_called_once()
        ch.close.assert_called_once(); r.close.assert_not_called()
        ch.exec_command.assert_called_once(); ch.sendall.assert_not_called()
