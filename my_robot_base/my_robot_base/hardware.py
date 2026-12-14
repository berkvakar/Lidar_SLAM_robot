"""GPIO hardware layer for the motor base: TB6612FNG driver and quadrature encoders.

Uses lgpio, which works on both Raspberry Pi 4 and Pi 5 (RPi.GPIO does not
work on a Pi 5). Nothing here imports ROS, so bench tests can run as plain
Python and the future cmd_vel/odom node can reuse the same classes.

Pin numbers are BCM GPIO numbers. GPIO2/3 (I2C, IMU) are never touched.
Left side = TB6612 channel A, right side = channel B.
"""

import glob
import threading

import lgpio

# --- Pin map (BCM numbering) -------------------------------------------------

STBY_PIN = 22           # TB6612 STBY: HIGH = outputs enabled. No pull-up on the board.

LEFT_PWM_PIN = 12       # PWMA
LEFT_IN1_PIN = 5        # AIN1
LEFT_IN2_PIN = 6        # AIN2
LEFT_ENC_A_PIN = 17
LEFT_ENC_B_PIN = 27

RIGHT_PWM_PIN = 13      # PWMB
RIGHT_IN1_PIN = 20      # BIN1
RIGHT_IN2_PIN = 21      # BIN2
RIGHT_ENC_A_PIN = 23
RIGHT_ENC_B_PIN = 24

# Per-side lookup, so callers can pick a side by name.
# MOTOR_PINS: side -> (pwm, in1, in2); ENCODER_PINS: side -> (A, B).
MOTOR_PINS = {
    'left': (LEFT_PWM_PIN, LEFT_IN1_PIN, LEFT_IN2_PIN),
    'right': (RIGHT_PWM_PIN, RIGHT_IN1_PIN, RIGHT_IN2_PIN),
}
ENCODER_PINS = {
    'left': (LEFT_ENC_A_PIN, LEFT_ENC_B_PIN),
    'right': (RIGHT_ENC_A_PIN, RIGHT_ENC_B_PIN),
}

# --- Other constants ---------------------------------------------------------

# lgpio software PWM. 1 kHz is well inside the TB6612 limit (100 kHz) and the
# range lgpio times reliably; the motor may whine audibly.
PWM_FREQ_HZ = 1000

# Labels of the gpiochip that drives the 40-pin header on each Pi model.
# The chip *number* differs (Pi 5 is gpiochip4 on older kernels, gpiochip0 on
# newer ones), so the chip is found by label instead.
HEADER_CHIP_LABELS = ('pinctrl-rp1', 'pinctrl-bcm2711', 'pinctrl-bcm2835')

# Quadrature transition table, indexed by (previous_state << 2) | new_state,
# where state = (A << 1) | B. +1/-1 for a valid step, 0 for no change or an
# invalid jump (both lines changed at once, i.e. a missed edge).
_QUAD_TABLE = (0, +1, -1, 0,
               -1, 0, 0, +1,
               +1, 0, 0, -1,
               0, -1, +1, 0)


def open_header_chip():
    """Open the gpiochip that controls the Raspberry Pi 40-pin header.

    Tries every /dev/gpiochip* device and picks the first whose label is in
    HEADER_CHIP_LABELS.

    Returns:
        tuple[int, str]: (lgpio chip handle, chip label), e.g. (0, 'pinctrl-rp1').

    Raises:
        RuntimeError: if no header chip is found, for example because the user
            has no permission to open /dev/gpiochip* (add them to the 'gpio'
            group or add a udev rule) or because this is not a Raspberry Pi.
    """
    seen = []
    for path in sorted(glob.glob('/dev/gpiochip*')):
        try:
            number = int(path[len('/dev/gpiochip'):])
            handle = lgpio.gpiochip_open(number)
        except (ValueError, lgpio.error) as exc:
            seen.append(f'{path}: cannot open ({exc})')
            continue
        _, _, _, label = lgpio.gpio_get_chip_info(handle)
        if label in HEADER_CHIP_LABELS:
            return handle, label
        seen.append(f'{path}: {label}')
        lgpio.gpiochip_close(handle)
    raise RuntimeError('No Raspberry Pi header gpiochip found. Checked:\n  '
                       + '\n  '.join(seen or ['no /dev/gpiochip* devices']))


class TB6612:
    """SparkFun TB6612FNG dual motor driver: STBY plus one or two channels.

    Every output is claimed LOW as soon as the object is created. That keeps
    STBY from floating (the board has no pull-up or pull-down on it) and keeps
    the motors off until enable() is called.

    Signed duty convention: positive = forward (IN1=H, IN2=L), negative =
    reverse (IN1=L, IN2=H). The truth table is in set_duty().
    """

    def __init__(self, chip, stby_pin, channels):
        """Claim STBY and the channel pins as outputs, all LOW.

        Args:
            chip (int): lgpio chip handle from open_header_chip().
            stby_pin (int): BCM pin wired to STBY.
            channels (dict[str, tuple[int, int, int]]): channel name ->
                (pwm_pin, in1_pin, in2_pin), BCM numbers. Example:
                {'left': (12, 5, 6)}.

        Raises:
            lgpio.error: if a pin cannot be claimed (already in use by
                another process or a kernel driver).
        """
        self._chip = chip
        self._stby = stby_pin
        self._channels = dict(channels)
        # Claim STBY first so the driver is disabled before any IN/PWM changes.
        lgpio.gpio_claim_output(chip, stby_pin, 0)
        for pwm, in1, in2 in self._channels.values():
            for pin in (pwm, in1, in2):
                lgpio.gpio_claim_output(chip, pin, 0)

    def enable(self):
        """Drive STBY HIGH so the outputs follow IN1/IN2/PWM.

        Returns:
            None
        """
        lgpio.gpio_write(self._chip, self._stby, 1)

    def set_duty(self, channel, duty_percent):
        """Set one channel's speed and direction.

        TB6612 truth table per channel: IN1=H,IN2=L forward; IN1=L,IN2=H
        reverse; both L coast; both H brake. PWM duty sets the speed.

        Args:
            channel (str): channel name given to the constructor, e.g. 'left'.
            duty_percent (float): signed PWM duty in percent, -100..100.
                Positive = forward, negative = reverse, 0 = coast.
                Values outside the range are clamped.

        Returns:
            None

        Raises:
            KeyError: if the channel name is unknown.
        """
        pwm, in1, in2 = self._channels[channel]
        duty = max(-100.0, min(100.0, float(duty_percent)))
        if duty == 0.0:
            self._stop_channel(pwm, in1, in2, brake=False)
            return
        lgpio.gpio_write(self._chip, in1, 1 if duty > 0 else 0)
        lgpio.gpio_write(self._chip, in2, 0 if duty > 0 else 1)
        lgpio.tx_pwm(self._chip, pwm, PWM_FREQ_HZ, abs(duty))

    def brake(self, channel):
        """Short-brake one channel (IN1=IN2=H, PWM high).

        Args:
            channel (str): channel name given to the constructor.

        Returns:
            None

        Raises:
            KeyError: if the channel name is unknown.
        """
        self._stop_channel(*self._channels[channel], brake=True)

    def shutdown(self):
        """Put the driver in its safe state: PWM 0, all IN pins LOW, STBY LOW.

        Safe to call more than once. Errors on one pin do not stop the rest
        from being set, because this runs from finally blocks.

        Returns:
            None
        """
        steps = []
        for pwm, in1, in2 in self._channels.values():
            steps += [(lgpio.tx_pwm, (self._chip, pwm, PWM_FREQ_HZ, 0)),
                      (lgpio.gpio_write, (self._chip, pwm, 0)),
                      (lgpio.gpio_write, (self._chip, in1, 0)),
                      (lgpio.gpio_write, (self._chip, in2, 0))]
        steps.append((lgpio.gpio_write, (self._chip, self._stby, 0)))
        for func, args in steps:
            try:
                func(*args)
            except lgpio.error:
                pass
        # The lines are deliberately not freed: a freed line becomes an input
        # and STBY would float. They are released when the chip is closed.

    def _stop_channel(self, pwm, in1, in2, brake):
        """Stop software PWM on a channel and set coast or brake.

        Args:
            pwm (int): BCM PWM pin.
            in1 (int): BCM IN1 pin.
            in2 (int): BCM IN2 pin.
            brake (bool): True = short brake (IN1=IN2=H, PWM H);
                False = coast (IN1=IN2=L, PWM L).

        Returns:
            None
        """
        level = 1 if brake else 0
        # Duty 0 at the normal frequency stops the output; frequency 0 is
        # rejected by lgpio 0.2 with "bad PWM micros".
        lgpio.tx_pwm(self._chip, pwm, PWM_FREQ_HZ, 0)
        lgpio.gpio_write(self._chip, pwm, level)
        lgpio.gpio_write(self._chip, in1, level)
        lgpio.gpio_write(self._chip, in2, level)


class QuadratureEncoder:
    """x4 quadrature decoder: counts every edge on both A and B.

    Edges arrive as lgpio callbacks (on lgpio's own thread), so reads are
    guarded by a lock. At the slow speeds of bench tests Python keeps up
    easily. At high wheel speeds edges can be missed; those show up in
    `errors` as invalid transitions.
    """

    def __init__(self, chip, pin_a, pin_b, pull_up=True):
        """Claim both encoder lines as inputs with edge alerts.

        Args:
            chip (int): lgpio chip handle from open_header_chip().
            pin_a (int): BCM pin of encoder channel A.
            pin_b (int): BCM pin of encoder channel B.
            pull_up (bool): enable the internal pull-up resistors (to 3.3 V).
                Needed if the encoder outputs are open-collector. If the
                kernel does not support bias flags, it falls back to no
                pull-up and sets `pull_up_active` to False.

        Raises:
            lgpio.error: if a pin cannot be claimed.
        """
        self._chip = chip
        self._pins = (pin_a, pin_b)
        self._lock = threading.Lock()
        self._count = 0
        self._errors = 0
        self.pull_up_active = pull_up

        for pin in self._pins:
            try:
                lgpio.gpio_claim_alert(chip, pin, lgpio.BOTH_EDGES,
                                       lgpio.SET_PULL_UP if self.pull_up_active else 0)
            except lgpio.error:
                if not self.pull_up_active:
                    raise
                self.pull_up_active = False
                lgpio.gpio_claim_alert(chip, pin, lgpio.BOTH_EDGES, 0)

        self._levels = [lgpio.gpio_read(chip, pin_a), lgpio.gpio_read(chip, pin_b)]
        self._state = (self._levels[0] << 1) | self._levels[1]
        self._callbacks = [lgpio.callback(chip, pin, lgpio.BOTH_EDGES, self._on_edge)
                           for pin in self._pins]

    def read(self):
        """Return the current count and invalid-transition count.

        Returns:
            tuple[int, int]: (count, errors). count is signed edges since
            start or since the last reset(), positive when B leads A.
            errors counts transitions where both lines changed at once.
        """
        with self._lock:
            return self._count, self._errors

    def levels(self):
        """Return the last known logic levels of A and B.

        Returns:
            tuple[int, int]: (A, B), each 0 or 1.
        """
        with self._lock:
            return self._levels[0], self._levels[1]

    def reset(self):
        """Set the count and error counter to zero.

        Returns:
            None
        """
        with self._lock:
            self._count = 0
            self._errors = 0

    def close(self):
        """Cancel the edge callbacks and free both input lines.

        Returns:
            None
        """
        for cb in self._callbacks:
            cb.cancel()
        self._callbacks = []
        for pin in self._pins:
            try:
                lgpio.gpio_free(self._chip, pin)
            except lgpio.error:
                pass

    def _on_edge(self, chip, gpio, level, tick):
        """lgpio callback: update the line level and step the count.

        Args:
            chip (int): chip handle (unused).
            gpio (int): BCM pin that changed.
            level (int): new level, 0 or 1; 2 means watchdog timeout (ignored).
            tick (int): kernel timestamp in nanoseconds (unused).

        Returns:
            None
        """
        if level > 1:
            return
        with self._lock:
            self._levels[0 if gpio == self._pins[0] else 1] = level
            new_state = (self._levels[0] << 1) | self._levels[1]
            if new_state == self._state:
                return
            step = _QUAD_TABLE[(self._state << 2) | new_state]
            if step == 0:
                self._errors += 1
            self._count += step
            self._state = new_state
