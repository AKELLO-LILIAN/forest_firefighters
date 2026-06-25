"""
Manual Mavic Drone Controller (mavic.py)
---------------------------------------
This script implements a manual flight controller for the Mavic 2 Pro drone in Webots.
It allows the user to manually pilot the drone and command water releases using keyboard inputs.

Controls:
- 'D': command a water release (sets customData to quantity to trigger supervisor droplet spawn).
- 'UP' / 'DOWN' arrows: pitch/move forward and backward.
- 'LEFT' / 'RIGHT' arrows: yaw/rotate left and right.
- 'SHIFT + UP' / 'SHIFT + DOWN': adjust target cruise altitude.
"""

from controller import Robot, Keyboard


def clamp(value, value_min, value_max):
    """Utility helper to clamp a numeric value within a specific range [value_min, value_max]."""
    return min(max(value, value_min), value_max)


class Mavic (Robot):
    """
    Mavic class implementing manual flight control, keyboard mapping, and PID stabilization.
    """
    # PID / Flight Control Constants (Empirically found)
    K_VERTICAL_THRUST = 68.5  # Base vertical thrust required to hover
    K_VERTICAL_OFFSET = 0.6   # Vertical offset for stabilizing thrust calculation
    K_VERTICAL_P = 3.0        # Proportional vertical speed control
    K_ROLL_P = 50.0           # Proportional roll stabilization control
    K_PITCH_P = 30.0          # Proportional pitch stabilization control

    target_altitude = 20      # Default target cruising altitude in meters

    def __init__(self):
        Robot.__init__(self)

        self.timeStep = int(self.getBasicTimeStep())

        # Keyboard setup for manual command interception
        self.keyboard = self.getKeyboard()
        self.keyboard.enable(10 * self.timeStep)

        self.water_to_drop = 0

        # Retrieve and enable flight devices
        self.camera = self.getDevice("camera")
        self.camera.enable(self.timeStep)
        self.imu = self.getDevice("inertial unit")
        self.imu.enable(self.timeStep)
        self.gps = self.getDevice("gps")
        self.gps.enable(self.timeStep)
        self.gyro = self.getDevice("gyro")
        self.gyro.enable(self.timeStep)

        self.front_left_motor = self.getDevice("front left propeller")
        self.front_right_motor = self.getDevice("front right propeller")
        self.rear_left_motor = self.getDevice("rear left propeller")
        self.rear_right_motor = self.getDevice("rear right propeller")
        
        # Configure propellers for velocity-control mode
        motors = [self.front_left_motor, self.front_right_motor, self.rear_left_motor, self.rear_right_motor]
        for motor in motors:
            motor.setPosition(float('inf'))
            motor.setVelocity(1)

        # Display manual control instructions
        print("You can control the drone with your computer keyboard:")
        print("- 'D': drop water")
        print("- 'up': move forward.")
        print("- 'down': move backward.")
        print("- 'right': turn right.")
        print("- 'left': turn left.")
        print("- 'shift + up': increase the target altitude.")
        print("- 'shift + down': decrease the target altitude.")

    def run(self):
        """
        Main execution loop for manual flight piloting.
        
        Reads sensors, polls keyboard inputs, translates keypresses to yaw/pitch disturbances,
        and mixes stabilization signals to drive the four motors.
        """
        while self.step(self.timeStep) != -1:
            # Read IMU and GPS sensors
            roll, pitch, _ = self.imu.getRollPitchYaw()
            _, _, altitude = self.gps.getValues()
            roll_acceleration, pitch_acceleration, _ = self.gyro.getValues()

            roll_disturbance = 0
            pitch_disturbance = 0
            yaw_disturbance = 0

            # Poll keyboard keycode
            key = self.keyboard.getKey()

            # Command water drop customData channel (Webots communication mechanism)
            if key == ord('D'):
                self.water_to_drop += 1
            elif self.water_to_drop > 0:
                self.setCustomData(str(self.water_to_drop))
                self.water_to_drop = 0
            else:
                self.setCustomData(str(0))

            # Map arrow keys to flight disturbances
            if key == Keyboard.LEFT:
                yaw_disturbance = 1.3
            elif key == Keyboard.RIGHT:
                yaw_disturbance = -1.3
            elif key == Keyboard.UP:
                pitch_disturbance = -2
            elif key == Keyboard.DOWN:
                pitch_disturbance = 2
            elif key == Keyboard.UP + Keyboard.SHIFT:
                self.target_altitude += 0.05
                print(f"target altitude: {self.target_altitude} [m]\n")
            elif key == Keyboard.DOWN + Keyboard.SHIFT:
                self.target_altitude -= 0.05
                print(f"target altitude: {self.target_altitude} [m]\n")

            # Mix vertical thrust, yaw, roll, and pitch controls to get motor inputs
            roll_input = self.K_ROLL_P * clamp(roll, -1, 1) + roll_acceleration + roll_disturbance
            pitch_input = self.K_PITCH_P * clamp(pitch, -1, 1) + pitch_acceleration + pitch_disturbance
            yaw_input = yaw_disturbance
            clamped_difference_altitude = clamp(self.target_altitude - altitude + self.K_VERTICAL_OFFSET, -1, 1)
            vertical_input = self.K_VERTICAL_P * pow(clamped_difference_altitude, 3.0)

            front_left_motor_input = self.K_VERTICAL_THRUST + vertical_input - yaw_input + pitch_input - roll_input
            front_right_motor_input = self.K_VERTICAL_THRUST + vertical_input + yaw_input + pitch_input + roll_input
            rear_left_motor_input = self.K_VERTICAL_THRUST + vertical_input + yaw_input - pitch_input - roll_input
            rear_right_motor_input = self.K_VERTICAL_THRUST + vertical_input - yaw_input - pitch_input + roll_input

            # Apply speed inputs to propellers
            self.front_left_motor.setVelocity(front_left_motor_input)
            self.front_right_motor.setVelocity(-front_right_motor_input)
            self.rear_left_motor.setVelocity(-rear_left_motor_input)
            self.rear_right_motor.setVelocity(rear_right_motor_input)


robot = Mavic()
robot.run()
