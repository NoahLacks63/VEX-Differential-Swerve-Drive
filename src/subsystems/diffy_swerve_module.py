from vex import * 

import math

import wpimath.controller
import wpimath.geometry
import wpimath.kinematics
import wpimath.trajectory
import wpimath.units

MOTOR_RPM: float = 600
MOTOR_PINION_TEETH: int = 20

SPIDER_SPUR_TEETH: int = 120
SPIDER_BEVEL_TEETH: int = 100
DIFF_BEVEL_TEETH: int = 40

WHEEL_DIAMETER: float = wpimath.units.inchesToMeters(3.25)
WHEEL_CIRCUMFERENCE: float = WHEEL_DIAMETER * math.pi

CONVERSION_FACTOR: float = (MOTOR_PINION_TEETH / SPIDER_SPUR_TEETH) * (SPIDER_BEVEL_TEETH / DIFF_BEVEL_TEETH) * WHEEL_CIRCUMFERENCE

TOP_KP: float = 0
TOP_KI: float = 0
TOP_KD: float = 0

TOP_KS: float = 0
TOP_KV: float = 0

BOTTOM_KP: float = 0
BOTTOM_KI: float = 0
BOTTOM_KD: float = 0

BOTTOM_KS: float = 0
BOTTOM_KV: float = 0

PERIOD: float = 0.02

MAX_VELOCITY: float = 0
MAX_ACCELERATION: float = 0

class DiffySwerveModule:
    def __init__(
        self,
        top_motor_id: int,
        bottom_motor_id: int,
        azimuth_encoder_id: int
    ) -> None:
        self.top_motor = Motor(top_motor_id)
        self.bottom_motor = Motor(bottom_motor_id)

        self.azimuth_encoder = Rotation(azimuth_encoder_id)

        self.top_pid_controller = wpimath.controller.ProfiledPIDController(
            TOP_KP,
            TOP_KI,
            TOP_KD,
            wpimath.trajectory.TrapezoidProfile.Constraints(
                MAX_VELOCITY,
                MAX_ACCELERATION
            ),
            PERIOD
        )

        self.bottom_pid_controller = wpimath.controller.ProfiledPIDController(
            BOTTOM_KP,
            BOTTOM_KI,
            BOTTOM_KD,
            wpimath.trajectory.TrapezoidProfile.Constraints(
                MAX_VELOCITY,
                MAX_ACCELERATION
            ),
            PERIOD
        )

        self.top_ff = wpimath.controller.SimpleMotorFeedforwardMeters(
            TOP_KS,
            TOP_KV
        )

        self.bottom_ff = wpimath.controller.SimpleMotorFeedforwardMeters(
            BOTTOM_KS,
            BOTTOM_KV
        )

    def get_state(self) -> wpimath.kinematics.SwerveModuleState:
        """Returns the current state of the module.

        :returns: The current state of the module.
        """
        return wpimath.kinematics.SwerveModuleState(
            self.get_wheel_speed(),
            self.get_azimuth_rotation_2d(),
        )
    
    def get_position(self) -> wpimath.kinematics.SwerveModulePosition:
        """Returns the current position of the module.

        :returns: The current position of the module.
        """
        return wpimath.kinematics.SwerveModulePosition(
            self.get_wheel_position(),
            self.get_azimuth_rotation_2d(),
        )
    
    def set_desired_state(
        self, desired_state: wpimath.kinematics.SwerveModuleState
    ) -> None:
        """Sets the desired state for the module.

        :param desired_state: Desired state with speed and angle.
        """

        encoderRotation = self.get_azimuth_rotation_2d()

        # Optimize the reference state to avoid spinning further than 90 degrees
        desired_state.optimize(encoderRotation)

        # Scale speed by cosine of angle error. This scales down movement perpendicular to the desired
        # direction of travel that can occur when modules change directions. This results in smoother
        # driving.
        desired_state.cosineScale(encoderRotation)

        # TODO
        # Calculate top and bottom motor speeds 
        # set pid loops to those values

        azimuth_difference = ((desired_state.angle.radians() - self.get_azimuth_rotation_2d().radians() + math.pi) % 2 * math.pi) - math.pi

        # given requested velocity (% of max speed) and requested azimuth change (-pi, pi | -90, 90) find vector with magnitude
        # find motor projections to equal that vector
        # scale projections to max at 1 or -1

        x = desired_state.speed / MAX_VELOCITY
        y = azimuth_difference / math.pi

        theta = math.radians(45)

        top_power = x * math.cos(theta) - y * math.sin(theta)
        bottom_power = x * math.sin(theta) + y * math.cos(theta)

        if abs(top_power) > 1 or abs(bottom_power) > 1:
            scale = max(abs(top_power), abs(bottom_power))
            top_power = top_power / scale
            bottom_power = bottom_power / scale
        
        top_output = self.top_pid_controller.calculate(
            self.top_motor.velocity(),
            top_power * MOTOR_RPM
        )

        bottom_output = self.bottom_pid_controller.calculate(
            self.bottom_motor.velocity(),
            bottom_power * MOTOR_RPM
        )

        self.top_motor.set_velocity(MOTOR_RPM * top_output)
        self.bottom_motor.set_velocity(MOTOR_RPM * bottom_output)

    def getPosition(self) -> wpimath.kinematics.SwerveModulePosition:
        """Returns the current position of the module.

        :returns: The current position of the module.
        """
        return wpimath.kinematics.SwerveModulePosition(
            self.get_wheel_position(),
            self.get_azimuth_rotation_2d(),
        )

    def get_wheel_speed(self) -> float:
        return self.top_motor.velocity() * CONVERSION_FACTOR + self.bottom_motor.velocity() * CONVERSION_FACTOR
    
    def get_wheel_position(self) -> float:
        return self.top_motor.position() + self.bottom_motor.position()
    
    def get_azimuth_rotation_2d(self):
        return wpimath.geometry.Rotation2d(
            wpimath.units.degreesToRadians(
                self.azimuth_encoder.position()
            )
        )