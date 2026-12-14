"""Bench test for the drive motors (TB6612 channel A = left, B = right) and encoders.

Default run (wheels lifted off the table!), on the side(s) chosen with --side:
    enable driver -> ramp up forward -> hold -> ramp down -> coast
                  -> same in reverse -> stop
printing encoder counts 5 times a second, then a summary per side. With
--side both, both sides run at the same time and the summary also shows the
speed difference between them.

--hand never enables the motors. Turn the wheel(s) by hand a known number of
turns and the script prints counts per wheel revolution.

--raw [SECONDS] never enables the motors either. It polls the encoder pins
directly (no edge callbacks) and counts level changes on A and B, to tell an
encoder wiring/power problem apart from a callback problem.

Run on the Pi, without building:
    cd ~/ros2_ws/src/<repo>/my_robot_base
    python3 -m my_robot_base.motor_test --help
or after colcon build:
    ros2 run my_robot_base motor_test --help

Both driver channels are always claimed LOW, even when only one side is
tested. On Ctrl+C, SIGTERM, SSH hang-up (SIGHUP) or any exception the driver
is put in its safe state: PWM 0, all IN pins LOW, STBY LOW.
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
SIDES = ('left', 'right')


def parse_args(argv=None):
    """Parse command-line options.

    Args:
        argv (list[str] | None): arguments without the program name;
            None means sys.argv[1:].

    Returns:
        argparse.Namespace: side ('left' | 'right' | 'both'), duty (percent,
        1..MAX_TEST_DUTY), seconds (hold time in s, > 0), ramp (ramp time in
        s, >= 0), hand (bool), turns (wheel turns for --hand, > 0 or None),
        raw (poll time in s for --raw, > 0, or None when not given),
        no_pull_up (bool).

    Raises:
        SystemExit: on invalid arguments or --help (argparse behaviour).
    """
    p = argparse.ArgumentParser(description='Drive motor + encoder bench test (TB6612).')
    p.add_argument('--side', choices=('left', 'right', 'both'), default='both',
                   help='which side(s) to test (default both, run at the same time)')
    p.add_argument('--duty', type=float, default=25.0,
                   help=f'PWM duty in percent during the hold, 1..{MAX_TEST_DUTY:g} (default 25)')
    p.add_argument('--seconds', type=float, default=3.0,
                   help='hold time per direction in seconds (default 3)')
    p.add_argument('--ramp', type=float, default=1.0,
                   help='ramp up / ramp down time in seconds (default 1)')
    p.add_argument('--hand', action='store_true',
                   help='motors stay off; turn the wheel(s) by hand and read counts')
    p.add_argument('--turns', type=float, default=None,
                   help='with --hand: number of wheel turns you will make, to print counts per turn')
    p.add_argument('--raw', type=float, nargs='?', const=15.0, default=None, metavar='SECONDS',
                   help='motors stay off; poll encoder pins directly for SECONDS (default 15)')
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


def run_motor_phase(driver, encoders, label, duty, hold_s, ramp_s):
    """Ramp the selected motors to a signed duty, hold, ramp down, then coast 1 s.

    All selected sides get the same command at the same time. Prints a
    status line every REPORT_PERIOD_S with, per side, the encoder count since
    the phase started, counts per second and invalid transitions.

    Args:
        driver (hw.TB6612): enabled driver with 'left' and 'right' channels.
        encoders (dict[str, hw.QuadratureEncoder]): side -> encoder, for the
            sides to drive.
        label (str): phase name shown in the output, e.g. 'forward'.
        duty (float): signed target duty in percent, -MAX_TEST_DUTY..MAX_TEST_DUTY.
            Positive = forward (IN1=H, IN2=L).
        hold_s (float): time at full target duty in seconds, > 0.
        ramp_s (float): ramp-up and ramp-down time in seconds, >= 0.

    Returns:
        dict[str, tuple[int, int]]: side -> (net counts during the phase,
        invalid transitions).
    """
    for enc in encoders.values():
        enc.reset()
    ramp_up_end = ramp_s
    hold_end = ramp_up_end + hold_s
    ramp_down_end = hold_end + ramp_s
    coast_end = ramp_down_end + 1.0

    start = time.monotonic()
    next_report = start
    last = {side: (0, start) for side in encoders}   # side -> (count, time) at last report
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
        for side in encoders:
            driver.set_duty(side, cmd)

        if now >= next_report:
            parts = []
            for side, enc in encoders.items():
                count, errors = enc.read()
                prev_count, prev_time = last[side]
                rate = (count - prev_count) / (now - prev_time) if now > prev_time else 0.0
                parts.append(f'{side[0].upper()} count={count:+7d} rate={rate:+8.1f}/s err={errors}')
                last[side] = (count, now)
            print(f'{label:>8}  t={t:5.2f}s  duty={cmd:+6.1f}%  ' + '  |  '.join(parts))
            next_report += REPORT_PERIOD_S
        time.sleep(RAMP_STEP_S)

    for side in encoders:
        driver.set_duty(side, 0.0)
    return {side: enc.read() for side, enc in encoders.items()}


def run_hand_mode(encoders, turns):
    """Print encoder counts while the wheel(s) are turned by hand, until Ctrl+C.

    The motor driver stays disabled (STBY LOW) the whole time.

    Args:
        encoders (dict[str, hw.QuadratureEncoder]): side -> encoder.
        turns (float | None): wheel turns the user plans to make on each
            wheel, > 0. If given, counts per turn are printed at the end.

    Returns:
        None
    """
    names = ' and '.join(encoders)
    print(f'Motors are OFF. Mark the {names} wheel(s), turn by hand '
          f'{f"{turns:g} turns " if turns else ""}in the FORWARD direction, then press Ctrl+C.')
    for enc in encoders.values():
        enc.reset()
    last = None
    try:
        while True:
            snapshot = {side: enc.read() for side, enc in encoders.items()}
            if snapshot != last:
                parts = []
                for side, (count, errors) in snapshot.items():
                    a, b = encoders[side].levels()
                    parts.append(f'{side[0].upper()} count={count:+8d} err={errors} A={a} B={b}')
                print('  |  '.join(parts))
                last = snapshot
            time.sleep(REPORT_PERIOD_S)
    except KeyboardInterrupt:
        pass
    print()
    for side, enc in encoders.items():
        count, errors = enc.read()
        line = f'{side:>5}: total {count:+d} counts, {errors} invalid transitions'
        if turns:
            line += f', {abs(count) / turns:.1f} counts per wheel turn (x4)'
        print(line)


def run_raw_mode(chip, sides, pull_up, seconds):
    """Poll the encoder pins of the given sides directly and count level changes.

    Bypasses QuadratureEncoder and its lgpio callbacks. If this sees changes
    while a wheel turns but --hand does not, the problem is in the callback
    path; if this sees none, it is encoder power or wiring. The motor driver
    stays disabled. Ctrl+C ends the polling early and still prints the totals.

    Args:
        chip (int): lgpio chip handle from hw.open_header_chip().
        sides (list[str]): sides to poll, each 'left' or 'right'.
        pull_up (bool): enable the internal pull-ups (to 3.3 V) on A and B.
        seconds (float): polling time in seconds, > 0.

    Returns:
        None

    Raises:
        lgpio.error: if a pin cannot be claimed.
    """
    # One entry per line: (side, 'A' or 'B', BCM pin)
    lines = [(side, name, pin) for side in sides
             for name, pin in zip('AB', hw.ENCODER_PINS[side])]
    claimed = []
    try:
        for _, _, pin in lines:
            lgpio.gpio_claim_input(chip, pin, lgpio.SET_PULL_UP if pull_up else 0)
            claimed.append(pin)
        desc = ', '.join(f'{s} {n}=GPIO{p}' for s, n, p in lines)
        print(f'Motors are OFF. Raw polling {desc}, pull-ups {"on" if pull_up else "off"}. '
              f'Turn the wheel(s) slowly for {seconds:g} s...')
        last = [lgpio.gpio_read(chip, p) for _, _, p in lines]
        changes = [0] * len(lines)
        start = time.monotonic()
        next_report = start
        try:
            while True:
                now = time.monotonic()
                if now - start >= seconds:
                    break
                levels = [lgpio.gpio_read(chip, p) for _, _, p in lines]
                for i, level in enumerate(levels):
                    changes[i] += level != last[i]
                last = levels
                if now >= next_report:
                    print(f't={now - start:5.1f}s  ' + '  '.join(
                        f'{s[0].upper()}{n}={lv} ({c})' for (s, n, _), lv, c in zip(lines, levels, changes)))
                    next_report += 0.5
                time.sleep(0.0005)   # ~2 kHz polling: plenty for a hand-turned wheel
        except KeyboardInterrupt:
            pass

        print()
        for side in sides:
            a, b = (c for (s, _, _), c in zip(lines, changes) if s == side)
            verdict = ('no changes: encoder power or wiring problem' if a == b == 0 else
                       'only one line changes: check the wire of the constant line' if 0 in (a, b) else
                       'both lines change: encoder works')
            print(f'{side:>5}: A changes={a}, B changes={b} -> {verdict}')
    finally:
        for pin in claimed:
            try:
                lgpio.gpio_free(chip, pin)
            except lgpio.error:
                pass


def print_summary(results):
    """Print the per-side result of a forward + reverse motor run.

    Reports the count sign for the forward command without judging it: which
    way is "forward" is decided when the robot is assembled.

    Args:
        results (dict[str, dict[str, tuple[int, int]]]): side ->
            {'forward': (counts, invalid), 'reverse': (counts, invalid)}.

    Returns:
        None
    """
    print('\n=== Summary ===')
    for side, r in results.items():
        (fwd, fwd_err), (rev, rev_err) = r['forward'], r['reverse']
        if fwd == 0 and rev == 0:
            note = 'NO COUNTS: did the wheel turn? Check this encoder with --raw.'
        elif fwd * rev >= 0:
            note = 'forward and reverse do not have opposite signs: encoder may miss edges, try --raw'
        else:
            note = f'forward command -> {"positive" if fwd > 0 else "negative"} counts'
        print(f'{side:>5}: forward {fwd:+d} ({fwd_err} invalid), '
              f'reverse {rev:+d} ({rev_err} invalid); {note}')
    if len(results) == 2:
        for phase in ('forward', 'reverse'):
            left, right = abs(results['left'][phase][0]), abs(results['right'][phase][0])
            mean = (left + right) / 2
            if mean:
                print(f'{phase:>8} speed difference left vs right: '
                      f'{(left - right) / mean * 100:+.1f} % (|L|={left}, |R|={right})')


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
    """Run the motor bench test, or the --hand / --raw encoder checks.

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
    sides = list(SIDES) if args.side == 'both' else [args.side]
    signal.signal(signal.SIGTERM, _raise_exit)
    signal.signal(signal.SIGHUP, _raise_exit)

    chip, label = hw.open_header_chip()
    driver = None
    encoders = {}
    try:
        # Driver first, with both channels: this pulls STBY and every IN/PWM
        # pin LOW before anything else happens, even for a one-side test.
        driver = hw.TB6612(chip, hw.STBY_PIN, hw.MOTOR_PINS)
        if args.raw is not None:
            print(f'GPIO chip: {label}')
            run_raw_mode(chip, sides, not args.no_pull_up, args.raw)
            return 0
        for side in sides:
            pin_a, pin_b = hw.ENCODER_PINS[side]
            encoders[side] = hw.QuadratureEncoder(chip, pin_a, pin_b, pull_up=not args.no_pull_up)
        pull = 'on' if all(e.pull_up_active for e in encoders.values()) else 'off'
        idle = '  '.join(f'{s} A={e.levels()[0]} B={e.levels()[1]}' for s, e in encoders.items())
        print(f'GPIO chip: {label}   encoder pull-ups: {pull}   idle levels: {idle}')

        if args.hand:
            run_hand_mode(encoders, args.turns)
            return 0

        print(f'Wheels must be OFF the table. Starting {" + ".join(sides)} in 3 s at '
              f'{args.duty:g}% duty (Ctrl+C aborts at any time)...')
        time.sleep(3.0)
        driver.enable()

        fwd = run_motor_phase(driver, encoders, 'forward', args.duty, args.seconds, args.ramp)
        rev = run_motor_phase(driver, encoders, 'reverse', -args.duty, args.seconds, args.ramp)
        driver.shutdown()
        print_summary({side: {'forward': fwd[side], 'reverse': rev[side]} for side in sides})
        return 0
    finally:
        if driver is not None:
            driver.shutdown()
        for enc in encoders.values():
            enc.close()
        lgpio.gpiochip_close(chip)
        print('Driver safe: PWM 0, all IN pins LOW, STBY LOW.')


if __name__ == '__main__':
    sys.exit(main())
