from rev import PersistMode, ResetMode, SparkMax, SparkMaxConfig

from ids import SparkId


class ShooterComponent:
    desired_voltage = 0.0

    def __init__(self) -> None:
        self.motor = SparkMax(SparkId.SHOOTER, SparkMax.MotorType.kBrushless)
        motor_configs = SparkMaxConfig()
        motor_configs.setIdleMode(SparkMaxConfig.IdleMode.kBrake)
        self.motor.configure(
            motor_configs,
            ResetMode.kResetSafeParameters,
            PersistMode.kPersistParameters,
        )

    def shoot(self, desired_voltage) -> None:
        pass

    def execute(self) -> None:
        pass
