"""Dec 13 lap 2 stuck loop: checks that a failed send no longer kills the stick sender, that UdpLink.send
retries a WiFi blip, and that a robot that never gets the sticks raises NoMotion instead of looping.
    python3 -m tests.test_dec13_link"""
import time
import utils.esp_link as E
import utils.robot as R


class Sock:
    def __init__(self, fails):
        self.fails, self.sent = fails, 0

    def sendto(self, b, a):
        if self.fails > 0:
            self.fails -= 1
            raise OSError(55, 'No buffer space available')
        self.sent += 1


def udp():
    L = E.UdpLink.__new__(E.UdpLink)
    L.addr, L._sent_ok, L.send_errors = ('192.168.4.1', 1234), False, 0
    L.sock = Sock(10)
    try:
        L.send('x'); raise AssertionError('no SystemExit before the first send')
    except SystemExit:
        pass
    L.sock = Sock(0); L.send('x')
    L.sock = Sock(2); L.send('x'); assert L.sock.sent == 1
    L.sock = Sock(10)
    try:
        L.send('x'); raise AssertionError('no ConnectionError')
    except ConnectionError:
        pass
    print('UdpLink.send: ok')


class FakeLink:
    """Frames at 20 Hz; the sticks only 'arrive' (echo in vx) while deliver is True; send fails once."""
    def __init__(self):
        self.frame, self.frame_time, self.fail_once, self.deliver, self.n = None, 0.0, True, True, 0
        import queue, threading
        self.lines = queue.Queue()
        self.x = 0.0
        self.ly = 0.0
        threading.Thread(target=self._loop, daemon=True).start()

    def send(self, line):
        if self.fail_once:
            self.fail_once = False
            raise SystemExit('cannot reach the robot')    # what the old UdpLink.send did
        self.n += 1
        if self.deliver and line.startswith('C'):
            self.ly = float(line.split(',')[3])

    def _loop(self):
        while True:
            self.x += self.ly * 57.0 * 0.05
            self.frame = dict(vx=self.ly * 57, vy=0.0, w=0.0, odo_x=self.x, odo_y=0.0, imu_yaw=0.0, ax=0.0, ay=0.0,
                              probe=0.0)
            self.frame_time = time.time()
            if not self.deliver:
                self.ly = 0.0
            time.sleep(0.05)

    def start_recording(self, folder):
        return None

    def wait_for(self, prefix, timeout):
        time.sleep(min(timeout, 0.2))
        raise TimeoutError(prefix)


def robot():
    link = FakeLink()
    bot = R.Robot(link, record=False)
    bot.odo_mode = 'fixed'
    time.sleep(0.3)
    assert bot._sender_thread.is_alive() and bot.sender_errors == 1, 'sender died on a failed send'
    got = bot.walk(50)
    assert got > 30, got
    link.deliver = False
    t0 = time.time()
    try:
        bot.walk(50); raise AssertionError('no NoMotion')
    except R.NoMotion as e:
        print(f'NoMotion after {time.time() - t0:.0f} s: {e}')
    print('Robot sender / NoMotion: ok')


if __name__ == '__main__':
    udp()
    R.CMD_DEAD_S = 3.0
    robot()
