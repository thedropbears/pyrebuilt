from magicbot import feedback, will_reset_to
from rev import PersistMode, ResetMode, SparkMax, SparkMaxConfig

from ids import SparkId


class ShooterComponent:
    desired_voltage = will_reset_to(0.0)

    def __init__(self) -> None:
        self.motor = SparkMax(SparkId.SHOOTER, SparkMax.MotorType.kBrushless)
        motor_configs = SparkMaxConfig()
        motor_configs.setIdleMode(SparkMaxConfig.IdleMode.kCoast)
        self.motor.configure(
            motor_configs,
            ResetMode.kResetSafeParameters,
            PersistMode.kPersistParameters,
        )
        self.encoder = self.motor.getEncoder()

    @feedback
    def current_speed(self) -> float:
        return self.encoder.getVelocity()

    def shoot(self, desired_voltage) -> None:
        self.desired_voltage = desired_voltage

    def execute(self) -> None:
        self.motor.setVoltage(self.desired_voltage)
