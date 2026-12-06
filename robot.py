import magicbot
import wpilib
from magicbot import tunable

from components.shooter import ShooterComponent


class MyRobot(magicbot.MagicRobot):
    output_voltage = tunable(6.0)
    shooter: ShooterComponent

    def createObjects(self) -> None:
        self.gamepad = wpilib.XboxController(0)
        self.gamepad2 = wpilib.PS5Controller(1)

    def teleopPeriodic(self) -> None:
        if self.gamepad.getAButton() or self.gamepad2.getCrossButton():
            self.shooter.shoot(self.output_voltage)
