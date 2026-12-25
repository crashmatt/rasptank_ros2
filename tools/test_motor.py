#!/usr/bin/env python3
"""Turn one track motor briefly, to find out which track it drives and which way.

PUT THE ROBOT ON A STAND, TRACKS OFF THE GROUND. Run on the Pi with the robot software stopped.

    tools/test_motor.py <motor 1 or 2> <pin A or B to set high> [power 0.1-0.6] [seconds 0.2-3]

Needs python3-lgpio. Ctrl+C stops the motor.
"""
import signal
import subprocess
import sys
import time

MOTORS = {'1': {'enable': 4, 'A': 26, 'B': 21}, '2': {'enable': 17, 'A': 27, 'B': 18}}


def main():
    try:
        pins, high = MOTORS[sys.argv[1]], sys.argv[2].upper()
        pins[high] if high in 'AB' else {}[high]
        power = float(sys.argv[3]) if len(sys.argv) > 3 else 0.4
        seconds = float(sys.argv[4]) if len(sys.argv) > 4 else 1.0
        if not (0.1 <= power <= 0.6 and 0.2 <= seconds <= 3.0):
            raise ValueError
    except (IndexError, KeyError, ValueError):
        sys.exit(__doc__)
    if subprocess.run(['pgrep', '-f', 'lib/controller_manager/ros2_control_node'],
                      stdout=subprocess.DEVNULL).returncode == 0:
        sys.exit('Stop the robot software first.')

    import lgpio
    for s in (signal.SIGTERM, signal.SIGHUP):  # also when the SSH connection drops
        signal.signal(s, signal.default_int_handler)
    chip = lgpio.gpiochip_open(0)
    try:
        # Enable goes low before anything else, so the motor can't turn yet
        for p in ('enable', 'A', 'B'):
            lgpio.gpio_claim_output(chip, pins[p], 0)
        print(f'Motor {sys.argv[1]}, {high} high (GPIO {pins[high]}), power {power:.2f}, {seconds:.1f} s')
        for n in (3, 2, 1):
            print(n, flush=True)
            time.sleep(1)
        lgpio.gpio_write(chip, pins[high], 1)
        lgpio.tx_pwm(chip, pins['enable'], 1000, power * 100)
        print('ON', flush=True)
        time.sleep(seconds)
    except KeyboardInterrupt:
        print('Stopped')
    finally:
        try:
            if lgpio.tx_busy(chip, pins['enable'], lgpio.TX_PWM):  # else lgpio reports an error
                lgpio.tx_pwm(chip, pins['enable'], 0, 0)
        finally:
            for p in ('enable', 'A', 'B'):
                lgpio.gpio_write(chip, pins[p], 0)
            lgpio.gpiochip_close(chip)
    print('OFF')


if __name__ == '__main__':
    main()
