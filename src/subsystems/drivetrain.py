from vex import *

import wpilib
import wpimath
import wpimath.geometry
import wpimath.kinematics
import wpimath.units
import diffy_swerve_module

MOTOR_RPM: int = 600
MOTOR_PINION_TEETH: int = 24

SPIDER_SPUR_TEETH: int = 124
SPIDER_BEVEL_TEETH: int = 86
DIFF_SIDE_TEETH: int = 31

WHEEL_DIAMETER: float = 3.25
WHEEL_CIRCUMFERENCE: float = WHEEL_DIAMETER * math.pi

MAX_FREE_SPEED: float = MOTOR_RPM * (MOTOR_PINION_TEETH / SPIDER_SPUR_TEETH) * (SPIDER_BEVEL_TEETH / DIFF_SIDE_TEETH) * WHEEL_CIRCUMFERENCE
MAX_ANGULAR_SPEED: float = 2 * math.pi

LEFT_MODULE_X_OFFSET: float = 0
LEFT_MODULE_Y_OFFSET: float = 0
RIGHT_MODULE_X_OFFSET: float = 0
RIGHT_MODULE_Y_OFFSET: float = 0

LT_MOTOR_ID: int = 0
LB_MOTOR_ID: int = 0
RT_MOTOR_ID: int = 0
RB_MOTOR_ID: int = 0

L_AZIMUTH_ENCODER_ID: int = 0
R_AZIMUTH_ENCODER_ID: int = 0

INERTIAL_SENSOR_ID: int = 0

class Drivetrain:
    def __init__(self) -> None:
        self.left_module_position = wpimath.geometry.Translation2d(
            wpimath.units.inchesToMeters(LEFT_MODULE_X_OFFSET),
            wpimath.units.inchesToMeters(LEFT_MODULE_Y_OFFSET)
        )

        self.right_module_position = wpimath.geometry.Translation2d(
            wpimath.units.inchesToMeters(RIGHT_MODULE_X_OFFSET),
            wpimath.units.inchesToMeters(RIGHT_MODULE_Y_OFFSET)
        )

        self.left_module = diffy_swerve_module.DiffySwerveModule(
            LT_MOTOR_ID,
            LB_MOTOR_ID,
            L_AZIMUTH_ENCODER_ID
        )

        self.right_module = diffy_swerve_module.DiffySwerveModule(
            RT_MOTOR_ID,
            RB_MOTOR_ID,
            R_AZIMUTH_ENCODER_ID
        )

        self.gyro = Inertial(INERTIAL_SENSOR_ID)
        self.gyro.orientation(OrientationType.YAW)

        self.kinematics = wpimath.kinematics.SwerveDrive2Kinematics(
            self.left_module_position,
            self.right_module_position
        )

        self.odometry = wpimath.kinematics.SwerveDrive2Odometry(
            self.kinematics,
            self.get_gyro_rotation_2d(),
            (
                self.left_module.get_position(),
                self.right_module.get_position()
            )
        )

        self.gyro.reset_rotation()

    def drive(
        self,
        xSpeed: float,
        ySpeed: float,
        rot: float,
        fieldRelative: bool,
        periodSeconds: float,
    ) -> None:
        """
        Method to drive the robot using joystick info.
        :param xSpeed: Speed of the robot in the x direction (forward).
        :param ySpeed: Speed of the robot in the y direction (sideways).
        :param rot: Angular rate of the robot.
        :param fieldRelative: Whether the provided x and y speeds are relative to the field.
        :param periodSeconds: Time
        """
        swerveModuleStates = self.kinematics.toSwerveModuleStates(
            wpimath.kinematics.ChassisSpeeds.discretize(
                (
                    wpimath.kinematics.ChassisSpeeds.fromFieldRelativeSpeeds(
                        xSpeed, ySpeed, rot, self.get_gyro_rotation_2d()
                    )
                    if fieldRelative
                    else wpimath.kinematics.ChassisSpeeds(xSpeed, ySpeed, rot)
                ),
                periodSeconds,
            )
        )
        wpimath.kinematics.SwerveDrive2Kinematics.desaturateWheelSpeeds(
            swerveModuleStates, MAX_FREE_SPEED
        )
        self.left_module.set_desired_state(swerveModuleStates[0])
        self.right_module.set_desired_state(swerveModuleStates[1])

    def updateOdometry(self) -> None:
        """Updates the field relative position of the robot."""
        self.odometry.update(
            self.get_gyro_rotation_2d(),
            (
                self.left_module.get_wheel_position(),
                self.right_module.getPosition(),
            ),
        )

    def get_gyro_rotation_2d(self) -> wpimath.geometry.Rotation2d:
        return wpimath.geometry.Rotation2d(
            wpimath.units.degreesToRadians(
                self.gyro.rotation(
                    RotationUnits.DEG
                )
            )
        )