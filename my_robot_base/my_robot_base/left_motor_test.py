"""Bench test for the single left motor (TB6612 channel A) and its encoder.

Default run (wheel lifted off the table!):
    enable driver -> ramp up forward -> hold -> ramp down -> coast
                  -> same in reverse -> stop
printing encoder counts 5 times a second, then a summary that tells whether
the encoder direction matches the motor direction.

--hand mode never enables the motor. Turn the wheel by hand a known number of
turns and the script prints counts per wheel revolution.

--raw [SECONDS] never enables the motor either. It polls the encoder pins
directly (no edge callbacks) and counts level changes on A and B, to tell an
encoder wiring/power problem apart from a callback problem.

Run on the Pi, without building:
    cd ~/ros2_ws/src/<repo>/my_robot_base
    python3 -m my_robot_base.left_motor_test --help
or after colcon build:
    ros2 run my_robot_base left_motor_test --help

On Ctrl+C, SIGTERM, SSH hang-up (SIGHUP) or any exception the driver is put
in its safe state: PWM 0, AIN1/AIN2 LOW, STBY LOW.
"""

import argparse
import signal
import sys
import time

import lgpio

from my_robot_base import hardware as hw

MAX_TEST_DUTY = 60.0    # percent; hard cap for this bench test
REPORT_PERIOD_S = 0.2   # 5 Hz status lines
RAMP_STEP_S = 0.05      # duty update interval while ramping


def parse_args(argv=None):
    """Parse command-line options.

    Args:
        argv (list[str] | None): arguments without the program name;
            None means sys.argv[1:].

    Returns:
        argparse.Namespace: duty (percent, 1..MAX_TEST_DUTY), seconds (hold
        time in s, > 0), ramp (ramp time in s, >= 0), hand (bool), turns
        (wheel turns for --hand, > 0 or None), raw (poll time in s for --raw,
        > 0, or None when not given), no_pull_up (bool).

    Raises:
        SystemExit: on invalid arguments or --help (argparse behaviour).
    """
    p = argparse.ArgumentParser(description='Left motor + encoder bench test (TB6612 channel A).')
    p.add_argument('--duty', type=float, default=25.0,
                   help=f'PWM duty in percent during the hold, 1..{MAX_TEST_DUTY:g} (default 25)')
    p.add_argument('--seconds', type=float, default=3.0,
                   help='hold time per direction in seconds (default 3)')
    p.add_argument('--ramp', type=float, default=1.0,
                   help='ramp up / ramp down time in seconds (default 1)')
    p.add_argument('--hand', action='store_true',
                   help='motor stays off; turn the wheel by hand and read counts')
    p.add_argument('--turns', type=float, default=None,
                   help='with --hand: number of wheel turns you will make, to print counts per turn')
    p.add_argument('--raw', type=float, nargs='?', const=15.0, default=None, metavar='SECONDS',
                   help='motor stays off; poll encoder pins directly for SECONDS (default 15)')
    p.add_argument('--no-pull-up', action='store_true',
                   help='do not enable the internal pull-ups on the encoder lines')
    args = p.parse_args(argv)
    if args.raw is not None and args.raw <= 0:
        p.error('--raw SECONDS must be > 0')
    if not 1.0 <= args.duty <= MAX_TEST_DUTY:
        p.error(f'--duty must be between 1 and {MAX_TEST_DUTY:g}')
    if args.seconds <= 0 or args.ramp < 0:
        p.error('--seconds must be > 0 and --ramp must be >= 0')
    if args.turns is not None and args.turns <= 0:
        p.error('--turns must be > 0')
    return args


def run_motor_phase(driver, encoder, label, duty, hold_s, ramp_s):
    """Ramp the left motor to a signed duty, hold, ramp down, then coast 1 s.

    Prints a status line every REPORT_PERIOD_S: phase, commanded duty,
    encoder count since the phase started, and counts per second.

    Args:
        driver (hw.TB6612): enabled driver with a 'left' channel.
        encoder (hw.QuadratureEncoder): left wheel encoder.
        label (str): phase name shown in the output, e.g. 'forward'.
        duty (float): signed target duty in percent, -MAX_TEST_DUTY..MAX_TEST_DUTY.
            Positive = forward (AIN1=H, AIN2=L).
        hold_s (float): time at full target duty in seconds, > 0.
        ramp_s (float): ramp-up and ramp-down time in seconds, >= 0.

    Returns:
        tuple[int, int]: (net counts during the phase, invalid transitions).
    """
    encoder.reset()
    ramp_up_end = ramp_s
    hold_end = ramp_up_end + hold_s
    ramp_down_end = hold_end + ramp_s
    coast_end = ramp_down_end + 1.0

    start = time.monotonic()
    next_report = start
    last_count, last_time = 0, start
    while True:
        now = time.monotonic()
        t = now - start
        if t >= coast_end:
            break
        # Piecewise-linear duty profile: up, hold, down, coast.
        if t < ramp_up_end:
            cmd = duty * t / ramp_s
        elif t < hold_end:
            cmd = duty
        elif t < ramp_down_end:
            cmd = duty * (ramp_down_end - t) / ramp_s
        else:
            cmd = 0.0
        driver.set_duty('left', cmd)

        if now >= next_report:
            count, errors = encoder.read()
            rate = (count - last_count) / (now - last_time) if now > last_time else 0.0
            print(f'{label:>8}  t={t:5.2f}s  duty={cmd:+6.1f}%  '
                  f'count={count:+8d}  rate={rate:+9.1f}/s  err={errors}')
            last_count, last_time = count, now
            next_report += REPORT_PERIOD_S
        time.sleep(RAMP_STEP_S)

    driver.set_duty('left', 0.0)
    return encoder.read()


def run_hand_mode(encoder, turns):
    """Print encoder counts while the wheel is turned by hand, until Ctrl+C.

    The motor driver stays disabled (STBY LOW) the whole time.

    Args:
        encoder (hw.QuadratureEncoder): left wheel encoder.
        turns (float | None): wheel turns the user plans to make, > 0.
            If given, counts per turn are printed at the end.

    Returns:
        None
    """
    print('Motor is OFF. Mark the wheel, turn it by hand '
          f'{f"{turns:g} turns " if turns else ""}in the FORWARD direction, then press Ctrl+C.')
    encoder.reset()
    last = None
    try:
        while True:
            count, errors = encoder.read()
            if (count, errors) != last:
                a, b = encoder.levels()
                print(f'count={count:+8d}  err={errors}  A={a} B={b}')
                last = (count, errors)
            time.sleep(REPORT_PERIOD_S)
    except KeyboardInterrupt:
        pass
    count, errors = encoder.read()
    print(f'\nTotal: {count:+d} counts, {errors} invalid transitions')
    if turns:
        print(f'Counts per wheel turn (x4 decoding): {abs(count) / turns:.1f}')
    if count < 0:
        print('Forward by hand gave NEGATIVE counts: swap encoder A/B in software '
              '(or swap the GPIO17/GPIO27 wires).')


def run_raw_mode(chip, pull_up, seconds):
    """Poll the left encoder pins directly and count level changes.

    Bypasses QuadratureEncoder and its lgpio callbacks. If this sees changes
    while the wheel turns but --hand does not, the problem is in the callback
    path; if this sees none, it is encoder power or wiring. The motor driver
    stays disabled.

    Args:
        chip (int): lgpio chip handle from hw.open_header_chip().
        pull_up (bool): enable the internal pull-ups (to 3.3 V) on A and B.
        seconds (float): polling time in seconds, > 0.

    Returns:
        None

    Raises:
        lgpio.error: if a pin cannot be claimed.
    """
    pins = (hw.LEFT_ENC_A_PIN, hw.LEFT_ENC_B_PIN)
    for pin in pins:
        lgpio.gpio_claim_input(chip, pin, lgpio.SET_PULL_UP if pull_up else 0)
    try:
        print(f'Motor is OFF. Raw polling GPIO{pins[0]} (A) / GPIO{pins[1]} (B), '
              f'pull-ups {"on" if pull_up else "off"}. Turn the wheel slowly for {seconds:g} s...')
        last = tuple(lgpio.gpio_read(chip, p) for p in pins)
        changes = [0, 0]
        start = time.monotonic()
        next_report = start
        while True:
            now = time.monotonic()
            if now - start >= seconds:
                break
            levels = tuple(lgpio.gpio_read(chip, p) for p in pins)
            for i in (0, 1):
                changes[i] += levels[i] != last[i]
            last = levels
            if now >= next_report:
                print(f't={now - start:5.1f}s  A={levels[0]} B={levels[1]}  '
                      f'A changes={changes[0]}  B changes={changes[1]}')
                next_report += 0.5
            time.sleep(0.0005)   # ~2 kHz polling: plenty for a hand-turned wheel

        print(f'\nTotal: A changes={changes[0]}, B changes={changes[1]}')
        if changes[0] == 0 and changes[1] == 0:
            print('No changes on either line: encoder power or wiring problem '
                  '(check 3.3 V on motor pin 4, GND on pin 1, and the connector pin order).')
        elif changes[0] == 0 or changes[1] == 0:
            print('Only one line changes: check the wire of the line that stays constant.')
        else:
            print('Both lines change: the encoder works; the problem is in the callback path.')
    finally:
        for pin in pins:
            try:
                lgpio.gpio_free(chip, pin)
            except lgpio.error:
                pass


def _raise_exit(signum, frame):
    """Signal handler: turn SIGTERM/SIGHUP into SystemExit so finally blocks run.

    Args:
        signum (int): received signal number.
        frame (frame | None): current stack frame (unused).

    Raises:
        SystemExit: always, with exit code 128 + signum.
    """
    raise SystemExit(128 + signum)


def main(argv=None):
    """Run the left motor bench test (or --hand mode).

    Args:
        argv (list[str] | None): command-line arguments without the program
            name; None means sys.argv[1:].

    Returns:
        int: process exit code, 0 on success.

    Raises:
        RuntimeError: if the GPIO header chip cannot be opened.
        lgpio.error: if a GPIO line cannot be claimed.
    """
    args = parse_args(argv)
    signal.signal(signal.SIGTERM, _raise_exit)
    signal.signal(signal.SIGHUP, _raise_exit)

    chip, label = hw.open_header_chip()
    driver = encoder = None
    try:
        # Driver first: this pulls STBY LOW before anything else happens.
        driver = hw.TB6612(chip, hw.STBY_PIN,
                           {'left': (hw.LEFT_PWM_PIN, hw.LEFT_IN1_PIN, hw.LEFT_IN2_PIN)})
        if args.raw is not None:
            print(f'GPIO chip: {label}')
            run_raw_mode(chip, not args.no_pull_up, args.raw)
            return 0
        encoder =hw.QuadratureEncoder(chip, hw.LEFT_ENC_A_PIN, hw.LEFT_ENC_B_PIN,
                                       pull_up=not args.no_pull_up)
        a, b = encoder.levels()
        print(f'GPIO chip: {label}   encoder pull-ups: '
              f'{"on" if encoder.pull_up_active else "off"}   idle levels A={a} B={b}')

        if args.hand:
            run_hand_mode(encoder, args.turns)
            return 0

        print(f'Wheel must be OFF the table. Starting in 3 s at {args.duty:g}% duty '
              '(Ctrl+C aborts at any time)...')
        time.sleep(3.0)
        driver.enable()

        fwd, fwd_err = run_motor_phase(driver, encoder, 'forward', args.duty,
                                       args.seconds, args.ramp)
        rev, rev_err = run_motor_phase(driver, encoder, 'reverse', -args.duty,
                                       args.seconds, args.ramp)
        driver.shutdown()

        print('\n=== Summary ===')
        print(f'forward: {fwd:+d} counts ({fwd_err} invalid)')
        print(f'reverse: {rev:+d} counts ({rev_err} invalid)')
        if fwd == 0 and rev == 0:
            print('No encoder counts. Did the wheel turn? If yes, check encoder power '
                  '(3.3 V on motor pin 4, GND on pin 1) and A/B on GPIO17/GPIO27.')
        elif fwd > 0 > rev:
            print('Encoder sign matches the motor command. Check that the wheel really '
                  'turned FORWARD in the forward phase; if it turned backward, swap '
                  'M+/M- (or AIN1/AIN2) AND encoder A/B.')
        elif fwd < 0 < rev:
            print('Encoder sign is OPPOSITE to the motor command: swap encoder A/B '
                  '(in software or GPIO17/GPIO27 wires). If the wheel also turned '
                  'backward in the forward phase, swap M+/M- instead.')
        else:
            print('Forward and reverse counts do not have opposite signs: the encoder '
                  'may be missing edges or only one channel works. Try --hand mode.')
        return 0
    finally:
        if driver is not None:
            driver.shutdown()
        if encoder is not None:
            encoder.close()
        lgpio.gpiochip_close(chip)
        print('Driver safe: PWM 0, AIN1/AIN2 LOW, STBY LOW.')


if __name__ == '__main__':
    sys.exit(main())
