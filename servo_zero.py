"""Hold all 18 joints at their calibrated servo zeros for fitting the horns.

    python servo_zero.py                 # robot Wi-Fi
    python servo_zero.py --serial COM3   # USB on Windows
    python servo_zero.py --joint 8       # initially select R3 tibia for live trim
"""
import argparse

from utils.esp_link import add_link_args, open_link
from walk_test import get_status


def joint_name(index):
    leg = ('R1', 'R2', 'R3', 'L1', 'L2', 'L3')[index // 3]
    joint = ('coxa', 'femur', 'tibia')[index % 3]
    return f'{index} ({leg} {joint})'


def wait_for_run(link):
    try:
        reply = link.wait_for(('state RUN', 'ERROR:'), 6)
    except TimeoutError:
        if get_status(link).get('state') == 'RUN':
            return
        raise RuntimeError('ESP32 did not confirm RUN.')
    if reply.startswith('ERROR:'):
        raise RuntimeError(reply)


def enter_zero(link):
    state = get_status(link)['state']
    if state in ('RELAXED', 'STANDUP', 'HOMING'):
        if state == 'RELAXED':
            link.event('A')
        wait_for_run(link)
    elif state not in ('RUN', 'HOLD', 'ZEROING'):
        raise RuntimeError(f'Unexpected ESP32 state: {state}')

    # HOLD also follows an IK fault. Only the explicit zero completion is proof.
    if state != 'ZEROING':
        link.event('0')
    reply = link.wait_for(('state HOLD at servo zero', 'servo zero refused:', 'ERROR:'), 7)
    if not reply.startswith('state HOLD at servo zero'):
        raise RuntimeError(reply)


def trim_session(link, joint):
    print('All 18 servos are holding their calibrated zeros. Live trim lasts until an ESP32 reset.')
    print('+ / - : trim by 5 us | j 0..17 : select joint | q : disconnect in place | home : return to stance')
    while True:
        command = input(f'Joint {joint_name(joint)} > ').strip().lower()
        if command == 'q':
            return
        if command.startswith('j '):
            number = command[2:].strip()
            if number in map(str, range(18)):
                joint = int(number)
            else:
                print('Choose a joint from 0 to 17.')
            continue
        if command not in ('+', '-', 'home'):
            print('Enter +, -, j NUMBER, q or home.')
            continue
        if get_status(link).get('state') != 'HOLD':
            raise RuntimeError('ESP32 left HOLD. Restart servo_zero.py to establish zero again.')
        if command == 'home':
            link.event('A')
            wait_for_run(link)
            print('ESP32 confirmed RUN at the normal stance.')
            return
        # U adds to RAM and has no command ID. Replaying it after a lost reply
        # could apply the same trim twice.
        delta = 5 if command == '+' else -5
        link.send(f'U,{joint},{delta}')
        try:
            reply = link.wait_for((f'trim joint={joint} ', 'trim refused:', 'ERROR:'), 3)
        except TimeoutError:
            raise RuntimeError('Trim acknowledgement missing. The change may have applied. Check before adjusting again.')
        if reply.startswith('ERROR:'):
            raise RuntimeError(reply)
        # The transport already prints each reply, including zero=<pulse width>.


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--joint', type=int, choices=range(18), default=2, metavar='0..17',
                        help='initial joint for trim (default 2, right-front tibia)')
    add_link_args(parser)
    args = parser.parse_args()
    link = open_link(args)
    try:
        input('Stop other robot controllers and support the body with all feet clear. Press Enter to center all 18 servos. ')
        enter_zero(link)
        trim_session(link, args.joint)
    except (EOFError, KeyboardInterrupt):
        print('\nDisconnecting in place.')
    except (TimeoutError, RuntimeError, OSError) as exc:
        parser.exit(1, f'Servo zero stopped: {exc}\n')
    finally:
        # Closing the keyboard utility must not move a leg during assembly.
        link.close()


if __name__ == '__main__':
    main()
