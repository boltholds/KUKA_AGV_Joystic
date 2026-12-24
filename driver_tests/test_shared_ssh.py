import queue
import threading
import unittest
from unittest.mock import Mock, patch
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

    def test_continuous_worker_renews_beyond_old_desktop_deadline(self):
        clock=[0.]
        pending=[b'READY: local stand\n']
        sent=[]
        def send(frame):
            sent.append(frame)
            if frame.startswith(b'GO '):
                pending.append(b'NEXT 1\n')
            elif frame.startswith(b'HOLD '):
                seq=int(frame.split()[1])+1
                pending.append(('NEXT %d\n' % seq).encode('ascii'))
        ch=Mock(recv_ready=Mock(side_effect=lambda:bool(pending)),
                recv=Mock(side_effect=lambda n:pending.pop(0)),
                recv_stderr_ready=Mock(return_value=False),
                exit_status_ready=Mock(side_effect=lambda:b'STOP\n' in sent),
                recv_exit_status=Mock(return_value=0),
                sendall=Mock(side_effect=send))
        r=Mock(namespace='/ns',is_ready=Mock(return_value=True),open_control_channel=Mock(return_value=ch))
        events=queue.Queue(); go=threading.Event(); go.set()
        intent=queue.Queue(); intent.put('GO W')
        held=Mock(current=Mock(side_effect=lambda:'W' if clock[0]<55 else None),was_released=Mock(return_value=False))
        def sleep(dt): clock[0]+=.05
        with patch('bench_desktop.time.monotonic',side_effect=lambda:clock[0]), patch('bench_desktop.time.sleep',side_effect=sleep):
            worker(r,'continuous',events,go,threading.Event(),intent,held)
        self.assertGreaterEqual(clock[0],55)
        self.assertEqual(sent[0],b'GO W\n')
        self.assertEqual(sent[-1],b'STOP\n')
        self.assertGreater(len(sent),1000)
        ch.close.assert_called_once()

    def test_worker_sends_explicit_release_only_after_fresh_release(self):
        for released,expected in ((True,b'RELEASE\n'),(False,b'STOP\n')):
            with self.subTest(released=released):
                pending=[b'READY: local stand\n']; sent=[]
                def send(frame):
                    sent.append(frame)
                    if frame.startswith(b'GO '): pending.append(b'NEXT 1\n')
                ch=Mock(recv_ready=Mock(side_effect=lambda:bool(pending)),
                        recv=Mock(side_effect=lambda n:pending.pop(0)),
                        recv_stderr_ready=Mock(return_value=False),
                        exit_status_ready=Mock(side_effect=lambda:expected in sent),
                        recv_exit_status=Mock(return_value=0),sendall=Mock(side_effect=send))
                r=Mock(namespace='/ns',is_ready=Mock(return_value=True),open_control_channel=Mock(return_value=ch))
                held=Mock(current=Mock(side_effect=['W',None]),was_released=Mock(return_value=released))
                go=threading.Event(); go.set()
                intent=queue.Queue(); intent.put('GO W')
                worker(r,'continuous',queue.Queue(),go,threading.Event(),intent,held)
                self.assertEqual(sent,[b'GO W\n',expected])

    def test_continuous_worker_never_sends_go_after_input_release(self):
        frames=[b'READY: local stand\n']
        ch=Mock(recv_ready=Mock(side_effect=lambda:bool(frames)),
                recv=Mock(side_effect=lambda n:frames.pop(0)),
                recv_stderr_ready=Mock(return_value=False),
                exit_status_ready=Mock(return_value=False))
        r=Mock(namespace='/ns',is_ready=Mock(return_value=True),open_control_channel=Mock(return_value=ch))
        go=threading.Event(); go.set()
        intent=queue.Queue(); intent.put('GO W')
        worker(r,'continuous',queue.Queue(),go,threading.Event(),intent,HeldInput())
        ch.sendall.assert_not_called()
        ch.close.assert_called_once()

    def test_lift_worker_sends_full_key_once(self):
        frames=[b'READY: local stand\n']; sent=[]
        def send(frame):
            sent.append(frame)
            frames.append(b'REST_REPORTED\n')
        ch=Mock(recv_ready=Mock(side_effect=lambda:bool(frames)),
                recv=Mock(side_effect=lambda n:frames.pop(0)),
                recv_stderr_ready=Mock(return_value=False),
                exit_status_ready=Mock(side_effect=lambda:bool(sent) and not frames),
                recv_exit_status=Mock(return_value=0),sendall=Mock(side_effect=send))
        r=Mock(namespace='/ns',is_ready=Mock(return_value=True),open_control_channel=Mock(return_value=ch))
        go=threading.Event(); go.set()
        intent=queue.Queue(); intent.put('GO UP')
        held=Mock(current=Mock(return_value='UP'))
        worker(r,'lift_cycle',queue.Queue(),go,threading.Event(),intent,held)
        self.assertEqual(sent,[b'GO UP\n'])

    def test_tray_hold_renews_q_and_releases_without_retry(self):
        frames=[b'READY: local stand\n']; sent=[]
        def send(frame):
            sent.append(frame)
            if frame.startswith(b'GO '): frames.append(b'NEXT 1\n')
            elif frame.startswith(b'HOLD '): frames.append(b'NEXT 2\n')
        ch=Mock(recv_ready=Mock(side_effect=lambda:bool(frames)),
                recv=Mock(side_effect=lambda n:frames.pop(0)),
                recv_stderr_ready=Mock(return_value=False),
                exit_status_ready=Mock(side_effect=lambda:b'RELEASE\n' in sent),
                recv_exit_status=Mock(return_value=0),sendall=Mock(side_effect=send))
        r=Mock(namespace='/ns',is_ready=Mock(return_value=True),open_control_channel=Mock(return_value=ch))
        go=threading.Event(); go.set()
        intent=queue.Queue(); intent.put('GO Q')
        held=Mock(current=Mock(side_effect=['Q','Q',None]),was_released=Mock(return_value=True))
        worker(r,'tray_hold',queue.Queue(),go,threading.Event(),intent,held)
        self.assertEqual(sent,[b'GO Q\n',b'HOLD 1 Q\n',b'RELEASE\n'])
