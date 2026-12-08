"""GPIO Zero servo wrapper and button controls.

Use BCM GPIO numbering. Connect servo power to a suitable external supply;
common its ground with the Raspberry Pi ground.
"""

import argparse
from signal import pause

from gpiozero import AngularServo, Button


class Servo:
    """Degree-based servo wrapper using GPIO Zero."""

    def __init__(
        self,
        pin: int,
        min_angle: float = -90,
        max_angle: float = 90,
        initial_angle: float = 0,
        min_pulse_width: float = 0.001,
        max_pulse_width: float = 0.002,
    ) -> None:
        if min_angle >= max_angle:
            raise ValueError("min_angle must be less than max_angle")
        if not min_angle <= initial_angle <= max_angle:
            raise ValueError("initial_angle must be within the configured range")

        self.min_angle = min_angle
        self.max_angle = max_angle
        self._angle = initial_angle
        self._servo = AngularServo(
            pin,
            min_angle=min_angle,
            max_angle=max_angle,
            min_pulse_width=min_pulse_width,
            max_pulse_width=max_pulse_width,
        )
        self.set_angle(initial_angle)

    @property
    def angle(self) -> float:
        return self._angle

    def set_angle(self, angle: float) -> float:
        angle = min(max(float(angle), self.min_angle), self.max_angle)
        self._servo.angle = angle
        self._angle = angle
        return self._angle

    def center(self) -> float:
        return self.set_angle((self.min_angle + self.max_angle) / 2)

    def close(self) -> None:
        self._servo.detach()
        self._servo.close()

    def __enter__(self) -> "Servo":
        return self

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.close()


class ServoControls:
    """Decrease, increase, and center controls for a Servo."""

    def __init__(
        self,
        servo: Servo,
        decrease_pin: int,
        increase_pin: int,
        center_pin: int,
        step_degrees: float = 5,
        bounce_time: float = 0.05,
    ) -> None:
        if step_degrees <= 0:
            raise ValueError("step_degrees must be greater than zero")

        self.servo = servo
        self.step_degrees = step_degrees
        self._buttons = [
            Button(pin, pull_up=True, bounce_time=bounce_time)
            for pin in (decrease_pin, increase_pin, center_pin)
        ]
        self._buttons[0].when_pressed = self.decrease
        self._buttons[1].when_pressed = self.increase
        self._buttons[2].when_pressed = self.center

    def decrease(self) -> None:
        self.servo.set_angle(self.servo.angle - self.step_degrees)

    def increase(self) -> None:
        self.servo.set_angle(self.servo.angle + self.step_degrees)

    def center(self) -> None:
        self.servo.center()

    def close(self) -> None:
        for button in self._buttons:
            button.close()
        self.servo.close()


def main() -> None:
    parser = argparse.ArgumentParser(description="Control a servo with GPIO Zero buttons")
    parser.add_argument("--servo-pin", type=int, default=18)
    parser.add_argument("--decrease-pin", type=int, default=17)
    parser.add_argument("--increase-pin", type=int, default=27)
    parser.add_argument("--center-pin", type=int, default=22)
    parser.add_argument("--step", type=float, default=5)
    parser.add_argument("--min-angle", type=float, default=-90)
    parser.add_argument("--max-angle", type=float, default=90)
    args = parser.parse_args()

    servo = Servo(args.servo_pin, args.min_angle, args.max_angle)
    controls = None
    try:
        controls = ServoControls(
            servo,
            args.decrease_pin,
            args.increase_pin,
            args.center_pin,
            step_degrees=args.step,
        )
        print("Decrease/increase buttons move the servo; center returns to midpoint.")
        pause()
    except KeyboardInterrupt:
        pass
    finally:
        if controls is not None:
            controls.close()
        else:
            servo.close()


if __name__ == "__main__":
    main()
