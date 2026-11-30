from typing import override

import magicbot
import ntcore
import wpilib
import wpilib.event
from magicbot import tunable

from components.shooter import ShooterComponent


class MyRobot(magicbot.MagicRobot):
    output_voltage = tunable(1.0)
    shooter: ShooterComponent

    @override
    def createObjects(self) -> None:
        self.event_loop = wpilib.event.EventLoop()
        self.data_log = wpilib.DataLogManager.getLog()

        # Log driver station data
        wpilib.DriverStation.startDataLog(self.data_log)

        # Log deploy info to show in AdvantageScope.
        meta_table = ntcore.NetworkTableInstance.getDefault().getTable("Metadata")
        deploy_info = wpilib.deployinfo.getDeployData()
        if deploy_info is not None:
            for k, v in deploy_info.items():
                meta_table.putString(k, v)

        # Also log roboRIO metadata.
        meta_table.putString("runtime_type", self.getRuntimeType().name[1:])
        meta_table.putString("rio_serial", wpilib.RobotController.getSerialNumber())

        self.gamepad = wpilib.XboxController(0)
        self.codriver_joystick = wpilib.Joystick(1)
        self.left_trigger_reset = True

    @override
    def teleopInit(self) -> None:
        if self.gamepad.getAButton():
            self.shooter.shoot(self.output_voltage)

        self.shooter.execute()

    @override
    def teleopPeriodic(self) -> None:
        pass

    @override
    def testPeriodic(self) -> None:
        pass

    @magicbot.feedback
    def get_robot_voltage(self) -> float:
        return wpilib.RobotController.getBatteryVoltage()

    @override
    def disabledPeriodic(self) -> None:
        self.event_loop.poll()

    @override
    def robotPeriodic(self) -> None:
        super().robotPeriodic()
        pass
