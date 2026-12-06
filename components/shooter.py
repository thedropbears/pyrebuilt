from magicbot import feedback, will_reset_to
from rev import PersistMode, ResetMode, SparkMax, SparkMaxConfig

from ids import SparkId


class ShooterComponent:
    desired_voltage = will_reset_to(0.0)

    def __init__(self) -> None:
        pass

    @feedback
    def current_speed(self) -> float:
        return 0.0

    def shoot(self, desired_voltage) -> None:
        self.desired_voltage = desired_voltage

    def execute(self) -> None:
        pass
