"""Gamepad -> ESP32 (stage 7/8 firmware). The ESP32 does the walking; this script only
sends the sticks and button presses, and prints what the ESP32 reports.

Run from code/:
    python3 esp_teleop.py                 # over WiFi: first join the hexapod-xxxx network
    python3 esp_teleop.py --serial        # over USB (default port /dev/cu.usbserial-0001)
    python3 esp_teleop.py --serial /dev/cu.usbserial-0002
    python3 esp_teleop.py --trim 5        # zero mode: D-pad up/down trims joint 5 (default 2 = R1 tibia)

  left stick   walk / strafe        right stick x   turn
  A            stand up / reset     B               stop, park and quit
  D-pad L/R    previous / next gait (switches once all feet are down)
  X            start / stop recording -> logs/<date>_<time>.csv (WiFi only)
               columns include i_mA, v_bus (INA260) and gx..az (IMU, body frame)
  Y            mark: +1 on the log's "mark" column (label an event, e.g. a wall bump)
  D-pad down   probe for a wall on the left with leg L2 (robot must be standing still)
  D-pad up     probe for a wall in front with leg L1
  RT (right trigger, NEW Dec 12)  servo zero: every leg goes to theta = (0, 0, 90) (= ZERO_PULSE)
               and holds, for re-fitting a servo horn. Robot must stand still; lift it onto a box.
               In zero mode D-pad up / down = +5 / -5 us on joint --trim (5 us ~ 0.45 deg), and the
               robot prints 'zero=<us>': copy that into ZERO_PULSE in firmware/hexapod/src/core/
               geometry.h AND constants.py, then reflash. A leaves zero mode (robot goes home).
               Joints: index = 3*leg + (0 coxa, 1 femur, 2 tibia), legs R1 R2 R3 L1 L2 L3.
"""
import argparse
import time

from utils.esp_link import add_link_args, open_link
from utils.gamepad import GamePad

RATE = 20          # Hz; the ESP32 stops walking if nothing arrives for 300 ms
PROBE = dict(thresh_ma=150, max_mm=95, lift_mm=50)   # D-pad probes; see probe_test.py for tuning


def main():
    ap = argparse.ArgumentParser()
    add_link_args(ap)
    ap.add_argument('--trim', type=int, default=2, help='joint the D-pad trims in zero mode (2 = R1 tibia)')
    args = ap.parse_args()

    link = open_link(args)
    joy = GamePad()
    print(__doc__)
    link.send('S')                     # the robot answers with its state, so we see it is there
    try:
        st = link.wait_for('status ', 1.0)
        if 'parked=1' in st:
            print('>>> robot is PARKED (B was pressed last time): press A before the sticks work')
        elif 'state=RELAXED' in st:
            print('>>> robot is RELAXED: press A to stand up')
    except TimeoutError:
        print('>>> no answer from the robot yet (WiFi: is this computer on hexapod-xxxx? '
              'USB: normal, the ESP32 restarts when the port opens)')
    seq = 0
    zero_mode = False                  # NEW: after RT, the D-pad trims a joint instead of probing
    rt_was = 0.0
    t0 = time.perf_counter()
    try:
        while True:
            seq += 1
            while time.perf_counter() < t0 + seq / RATE:
                time.sleep(0.002)
            joy._poll()
            lx, ly, rx, _ = joy.sticks()
            link.send(f'C,{seq},{lx:.3f},{ly:.3f},{rx:.3f}')
            _, rt = joy.triggers()
            if rt > 0.8 and rt_was <= 0.8:     # NEW: RT edge -> servo zero pose
                link.event('0')
                zero_mode = True
                print(f'>>> servo zero: D-pad up/down trims joint {args.trim} by +-5 us, A = done (go home)')
            rt_was = rt
            if joy.pressed('reset'):
                link.event('A')
                if zero_mode:
                    zero_mode = False
                    print('>>> zero mode off (robot goes home)')
            if joy.pressed('gait_next'):
                link.event('N')
            if joy.pressed('gait_prev'):
                link.event('P')
            if joy.pressed('pose'):    # button Y
                link.event('M')
            if zero_mode:
                if joy.pressed('probe_front'):
                    link.send(f'U,{args.trim},5')
                if joy.pressed('probe_side'):
                    link.send(f'U,{args.trim},-5')
            else:
                if joy.pressed('probe_side'):
                    link.probe('L', **PROBE)
                if joy.pressed('probe_front'):
                    link.probe('F', **PROBE)
            if joy.pressed('dance'):   # button X
                if link.recording:
                    link.stop_recording()
                    print('recording stopped')
                else:
                    path = link.start_recording()
                    if path:
                        print(f'recording -> {path}')
            if joy.pressed('quit'):
                break
    except KeyboardInterrupt:
        pass
    finally:
        try:
            link.event('B')            # park: the robot settles and stands
            time.sleep(0.5)
            link.close()
        except SystemExit:
            pass                       # already disconnected; the message is printed on exit
        print('closed')


if __name__ == '__main__':
    main()
