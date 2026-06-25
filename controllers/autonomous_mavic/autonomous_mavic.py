"""
Autonomous Forest-Firefighting Drone Controller (autonomous_mavic.py)
--------------------------------------------------------------------

System Architecture & Drones-Only Flight Pipeline:
1. TAKEOFF: The drone climbs vertically to its target cruising current_altitude (configured via command-line arguments:
   e.g. 45m for Drone 1, 43m for Drone 2 to enforce current_altitude-based spatial de-confliction).
2. PATROL: Once current_altitude is reached, the drone executes a boustrophedon (lawn-mower) patrol pattern using
   a set of predefined coordinate patrol_waypoints.
3. APPROACH: If the downward-facing camera detects smoke/flame (OpenCV contour filtering), or if the
   shared telemetry database publishes an active flame location (greedy argmin closest distance allocation),
   the drone interrupts its patrol sequence and navigates directly toward the flame coordinate.
4. DROP_WATER: Once positioned directly above the flame (under local camera PID tracking), it commands
   a water droplet release (setting custom_data) and enters a post-drop cooldown to prevent self-detection.
5. RETURN: Retracts to patrol or base when the current fire is extinguished.
"""

from controller import Robot
import sys
import os
import json
import random
import optparse


try:
    import numpy as np
    from numpy import NaN, nan
except ImportError:
    sys.exit("Warning: 'numpy' module not found.")

try:
    import cv2
except ImportError:
    sys.exit("Warning: 'cv2' module not found.")


def clamp(value, value_min, value_max):
    """Utility helper to clamp a numeric value within a specific range [value_min, value_max]."""
    return min(max(value, value_min), value_max)


# Shared telemetry file written by the flame supervisor with live flame target coordinates (X, Y).
# Drones read from this file to acquire authoritative localization and override blind patrols.
SHARED_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
ACTIVE_FIRES_PATH = os.path.join(SHARED_ROOT, 'active_fires.json')


class Mavic (Robot):
    """
    Mavic class implementing flight controller, computer vision tracking, and targeting.
    
    Flight Control Scheme:
    - Cascaded flight control utilizing GPS for translation/current_altitude and IMU/Gyro for body stabilization.
    - Yaw/Pitch/Roll disturbances mixed into the 4 main propeller speeds.
    - Forward speed multiplied by heading alignment to prevent overshoot during high-speed turns.
    """

    # PID / Flight Control Constants (Empirically found)
    K_VERTICAL_THRUST = 68.5  # Base vertical thrust required to hover
    K_VERTICAL_OFFSET = 0.6   # Vertical offset for stabilizing thrust calculation
    K_VERTICAL_P = 3.0        # Proportional vertical speed control
    K_ROLL_P = 50.0           # Proportional roll stabilization control
    K_PITCH_P = 30.0          # Proportional pitch stabilization control
 
    MAX_YAW_DISTURBANCE = 0.4
    MAX_PITCH_DISTURBANCE = -1
    # Precision threshold to confirm target coordinate has been reached (in meters)
    target_precision = 0.5

    def __init__(self):
        Robot.__init__(self)

        self.time_step = int(self.getBasicTimeStep())

        self.pending_water = 0

        # Get and enable devices.
        self.camera = self.getDevice("camera")
        self.camera.enable(32 * self.time_step)
        self.imu = self.getDevice("inertial unit")

        self.imu.enable(self.time_step)
        self.gps = self.getDevice("gps")
        self.gps.enable(self.time_step)


        self.gyro = self.getDevice("gyro")
        self.gyro.enable(self.time_step)

        self.motor_front_left = self.getDevice("front left propeller")
        self.motor_front_right = self.getDevice("front right propeller")
        self.motor_rear_left = self.getDevice("rear left propeller")
        self.motor_rear_right = self.getDevice("rear right propeller")
        self.pitch_motor = self.getDevice("camera pitch")
        self.pitch_motor.setPosition(1.55)  # vertical PoV

        motors = [self.motor_front_left, self.motor_front_right,
                  self.motor_rear_left, self.motor_rear_right]
        

        for motor in motors:
            motor.setPosition(float('inf'))
            motor.setVelocity(1)

        self.position_state = 6*[0]  # X,Y,Z, yaw, pitch, roll
        self.destination = [0, 0, 0]
        self.waypoint_index = 0

        self.image_alignment = [0, 0]
        self.fire_image_coord = []
        self.water_release_active = False

    def acquire_camera_image(self):
        """
        Retrieves the raw image array from the downward-facing camera device
        and prepares it for OpenCV image processing.
        
        Process:
        1. Read the camera's raw image array using getImageArray().
        2. Convert the image list to a 8-bit unsigned integer NumPy array.
        3. Convert from BGRA color space (Webots camera default) to RGB.
        4. Rotate 90 degrees clockwise to align camera matrix axes.
        5. Flip horizontally to match the drone's true flight orientation.
        
        Returns:
            np.ndarray: Formatted RGB camera frame.
        """
        img = self.camera.getImageArray()
        img = np.asarray(img, dtype=np.uint8)

        img = cv2.cvtColor(img, cv2.COLOR_BGRA2RGB)
        img = cv2.rotate(img, cv2.ROTATE_90_CLOCKWISE)
        return cv2.flip(img, 1)

    def update_pose(self, pos):
        """
        Updates the drone's estimated current global state pose.
        
        Parameters:
            pos (list): [X, Y, Z, yaw, pitch, roll] current global coordinates and orientation angles.
        """
        self.position_state = pos

    def navigate_waypoints(self, patrol_waypoints, verbose_movement=False, verbose_target=True):
        """
        Commands the drone to navigate to a target coordinate within its lawn-mower patrol grid.
        
        Control Logic:
        1. If no target is set, initialize it to the first waypoint.
        2. Check if the drone is within the target precision boundary (0.5 meters).
        3. If reached, advance waypoint_index (wrapping around if it exceeds waypoint list length).
        4. Calculate the bearing angle towards the target waypoint using arctan2.
        5. Normalize the steering angle error (angle_error) to be within ]-pi, pi].
        6. Compute proportional yaw disturbance and logarithmic pitch (forward) disturbance to turn
           towards the target before accelerating, reducing overshoot.
           
        Parameters:
            patrol_waypoints (list): list of [X, Y] coordinates representing the lawn-mower route.
            verbose_movement (bool): Print remaining angle and distance values.
            verbose_target (bool): Print when waypoint goals change.
            
        Returns:
            tuple: (yaw_disturbance, pitch_disturbance) for the flight control mixer.
        """
        if self.destination[0:2] == [0, 0]:  # Initialisation
            self.destination[0:2] = patrol_waypoints[0]

            if verbose_target:
                print("First target: ", self.destination[0:2])

        # Check if the drone is within the precision threshold (0.5m) of the target
        if all([abs(x1 - x2) < self.target_precision for (x1, x2) in zip(self.destination, self.position_state[0:2])]):
            self.waypoint_index += 1

            
            if self.waypoint_index > len(patrol_waypoints)-1:
                self.waypoint_index = 0
            self.destination[0:2] = patrol_waypoints[self.waypoint_index]

            if verbose_target:
                print("Target has been reached...New target: ",
                      self.destination[0:2])

        # Calculate bearing to the waypoint
        self.destination[2] = np.arctan2(
            self.destination[1] - self.position_state[1], self.destination[0] - self.position_state[0])
        
        # Find remaining rotation angle
        angle_error = self.destination[2] - self.position_state[5]

        # Normalize to ]-2pi;2pi[
        angle_error = (angle_error + 2*np.pi) % (2*np.pi)
        if (angle_error > np.pi):
            angle_error -= 2*np.pi

        # Scale yaw speed proportionally to the remaining angle
        yaw_disturbance = self.MAX_YAW_DISTURBANCE*angle_error/(2*np.pi)
        # Use log10 of the angle to slow down forward pitch when making sharp turns
        pitch_disturbance = clamp(
            np.log10(abs(angle_error)), self.MAX_PITCH_DISTURBANCE, 0.1)

        if verbose_movement:
            remaining_distance = np.sqrt(((self.destination[0] - self.position_state[0]) ** 2) + (
                (self.destination[1] - self.position_state[1]) ** 2))
            
            print("remaining angle: {:.4f}, remaining distance: {:.4f}".format(
                angle_error, remaining_distance))
        return yaw_disturbance, pitch_disturbance

    def load_active_fire_positions(self):
        """
        Parses the shared telemetry file to get live global coordinates of burning trees.
        
        This file (`active_fires.json`) is updated by the flame supervisor at every simulation step,
        providing cooperative coordinate-sharing for the drone team.
        
        Returns:
            list: List of [X, Y] world coordinates of active fires, or [] on error.
        """
        try:
            with open(ACTIVE_FIRES_PATH, 'r') as f:
                active_fire_coords = json.load(f)
        except (OSError, ValueError):
            return []
        if not isinstance(active_fire_coords, list):
            return []
        return active_fire_coords

    def intercept_fire(self, active_fire_coords, verbose_target=True):
        """
        Coordinates interception by flying towards the nearest active flame.
        
        Target Allocation (Greedy Distance Optimization):
        - Calculates the squared Euclidean distance to all active flame coordinates.
        - Picks the closest coordinate to minimize transit time.
        - Computes flight bearing and commands yaw/pitch controls towards it.
        
        Parameters:
            active_fire_coords (list): list of [x, y] coordinates of currently active fires.
            verbose_target (bool): Print message when target coordinate changes.
            
        Returns:
            tuple: (yaw_disturbance, pitch_disturbance) for the flight control mixer.
        """
        # Greedy target allocation: select the nearest flame coordinate
        nearest = min(active_fire_coords, key=lambda p: (p[0] - self.position_state[0]) ** 2
                      + (p[1] - self.position_state[1]) ** 2)

        if self.destination[0:2] != list(nearest):
            self.destination[0:2] = list(nearest)
            if verbose_target:
                print("Heading toward active flame at:", self.destination[0:2])

        # Compute the bearing to the nearest flame
        self.destination[2] = np.arctan2(
            self.destination[1] - self.position_state[1],
            self.destination[0] - self.position_state[0])
        angle_error = self.destination[2] - self.position_state[5]
        angle_error = (angle_error + 2 * np.pi) % (2 * np.pi)

        if angle_error > np.pi:
            angle_error -= 2 * np.pi

        yaw_disturbance = self.MAX_YAW_DISTURBANCE * angle_error / (2 * np.pi)
        pitch_disturbance = clamp(
            np.log10(abs(angle_error)), self.MAX_PITCH_DISTURBANCE, 0.1)
        return yaw_disturbance, pitch_disturbance

    def local_alignment(self, verbose=True):
        """
        High-precision closed-loop local centering algorithm to hover directly overhead of a flame.
        
        Control Logic:
        1. Compares the camera coordinates of the detected flame contour center (fire_image_coord)
           with the center of the camera frame.
        2. Adjusts yaw and pitch controls based on the pixel offset.
        3. If pixel offset is within 20 pixels (the deadzone), marks the target as aligned.
        4. Triggers water release command (setting pending_water to 15) and resets the detection target.
        
        Parameters:
            verbose (bool): Print alignment and drop actions.
            
        Returns:
            tuple: (yaw_disturbance, pitch_disturbance) centered on the image frame.
        """
        resolutionX, resolutionY = self.camera.getWidth(), self.camera.getHeight()

        x_img, y_img = self.fire_image_coord
        yaw = (self.position_state[5] + 2*np.pi) % (2*np.pi)
        self.image_alignment = [0, 0]

        # Calculate pixel offset direction relative to center of image
        if abs(x_img-resolutionX/2) > 20:
            self.image_alignment[0] = np.sign(x_img-resolutionX/2)

        if abs(y_img-resolutionY/2) > 20:
            self.image_alignment[1] = np.sign(y_img-resolutionY/2)
        
        # Transform image coordinates to world directions based on current yaw heading
        self.image_alignment[1] *= np.sign(yaw)
        self.image_alignment[0] *= -np.sign(yaw)

        # Scale yaw/pitch command disturbances based on pixel error
        yaw_disturbance = self.image_alignment[0]*clamp(
            abs(x_img-resolutionX/2), 0, self.MAX_YAW_DISTURBANCE)
        
        pitch_disturbance = self.image_alignment[1]*clamp(
            abs(y_img-resolutionY/2), 0, abs(self.MAX_PITCH_DISTURBANCE))

        # If both dimensions are aligned within deadzone, initiate the water drop
        if self.image_alignment == [0, 0]:
            self.pending_water = 15  # Set quantity of water to release

            if verbose:
                print("EXTINGUISHING: Water drop initiated at target {} from pose {}".format(
                    self.destination[0:2], self.position_state[0:2]))
            self.fire_image_coord = []

        return yaw_disturbance, pitch_disturbance

    def detect_fire(self, verbose=True):
        """
        Applies OpenCV image processing to detect smoke and flame contours in the camera feed.
        
        Pipeline:
        1. Formats the camera image array using acquire_camera_image().
        2. Converts the RGB frame into the HSV color space for lighting-invariant segmentation.
        3. Applies inRange filtering for smoke (high value, low-to-medium saturation).
        4. Evaluates the ratio of flame/smoke pixels in the frame.
        5. If the pixel ratio exceeds 0.15%, extracts contours (cv2.findContours).
        6. Finds the minEnclosingCircle for the largest contour matching the size filter (radius > 3 pixels).
        7. Saves a visualization frame (detect_fire.jpg) highlighting polygons and enclosing circles.
        
        Parameters:
            verbose (bool): Draw contours and save verification image.
            
        Returns:
            list: [x_center, y_center] pixel coordinates in image frame, or None if not found.
        """
        img = self.acquire_camera_image()
        # Convert RGB to HSV
        hsv = cv2.cvtColor(img, cv2.COLOR_RGB2HSV)

        # HSV Threshold bounds for smoke/flame detection
        smoke_lower = np.array([0, 0, 168])
        smoke_upper = np.array([172, 111, 255])

        mask_fire = cv2.inRange(hsv, smoke_lower, smoke_upper)

        fire_image_center = None
        fire_ratio = np.round(
            (cv2.countNonZero(mask_fire))/(img.size/3)*100, 2)
        
        # Verify smoke density threshold is met
        if fire_ratio > 0.15:
            # Find all contours in binary mask
            contours, _ = cv2.findContours(
                image=mask_fire, mode=cv2.RETR_TREE, method=cv2.CHAIN_APPROX_NONE)

            # Fit enclosing circles to identify center coordinates
            contour_polygons = [None]*len(contours)
            centers = [None]*len(contours)
            radius = [None]*len(contours)
            radius_max = 0

            for i, c in enumerate(contours):
                contour_polygons[i] = cv2.approxPolyDP(c, 3, True)
                centers[i], radius[i] = cv2.minEnclosingCircle(
                    contour_polygons[i])
                
                # Track the largest detected circle that meets the noise threshold (radius > 3)
                if radius[i] > 3 and radius[i] > radius_max:
                    fire_image_center = centers[i]
                    radius_max = radius[i]

                    if verbose:
                        print(
                            "flame detected, coordinates {}".format(centers[i]))

            if verbose:  # Draw polygon contours and enclosing circles on copy of image
                drawing = img.copy()

                for i in range(len(contours)):
                    color = (random.randint(0, 256), random.randint(
                         0, 256), random.randint(0, 256))
                    cv2.drawContours(drawing, contour_polygons, i, color)
                    cv2.circle(drawing, (int(centers[i][0]), int(
                        centers[i][1])), int(radius[i]), color, 2)
                cv2.imwrite("detect_fire.jpg", drawing)
            return fire_image_center

    def execute_mission(self):
        """
        Main execution loop for the Mavic drone controller.
        
        Lifecycle:
        1. Initialize timers (t1 for motion, t2 for flame detection, t3 for drop cooldown).
        2. Parse command line options for patrol patrol_waypoints and target altitudes.
        3. At every timestep:
           a. Read GPS, IMU, and Gyro sensors to estimate global robot_position and roll/pitch rates.
           b. If current_altitude is below the target cruising current_altitude, climb vertically (Implicit TAKEOFF).
           c. Once at current_altitude, evaluate state transitions:
              - If fire_image_coord is active, execute_mission local CV tracking to align over flame (APPROACH/ALIGN).
              - If no local detection, parse shared JSON for global coordinates (COORDINATED APPROACH).
              - If no active flame coordinates exist, resume default lawn-mower route (PATROL).
           d. Periodically execute_mission flame detection via CV camera feed (throttled).
           e. Manage post-drop cooldown (15 seconds) where flame detection is bypassed.
           f. Feed orientation and vertical errors into the cascaded PID controller to generate 4 propeller motor speeds.
        """
        t1 = self.getTime()
        t2 = self.getTime()
        t3 = self.getTime()

        roll_disturbance = 0
        pitch_disturbance = 0
        yaw_disturbance = 0

        # We add controller args to patrol_waypoints and cruise_altitude variables
        opt_parser = optparse.OptionParser()
        opt_parser.add_option("--patrol_coords", default="11 11, 11 21, 21 21,21 11",
                              help="Specify the patrol coordinates in the format [x1 y1, x2 y2, ...]")
        opt_parser.add_option("--cruise_altitude", default=42,
                              type=float, help="target current_altitude of the robot in meters")
        opt_parser.add_option("--target_altitude", dest="cruise_altitude", type=float,
                              help="alias for --cruise_altitude to support Webots launch options")
        options, _ = opt_parser.parse_args()

        coord_tokens = options.patrol_coords.split(',')
        waypoint_count = len(coord_tokens)
        patrol_waypoints = []

        for i in range(0, waypoint_count):
            patrol_waypoints.append([])
            patrol_waypoints[i].append(float(coord_tokens[i].split()[0]))
            patrol_waypoints[i].append(float(coord_tokens[i].split()[1]))

        cruise_altitude = options.cruise_altitude

        while self.step(self.time_step) != -1:

            # Read sensors
            roll, pitch, yaw = self.imu.getRollPitchYaw()
            x_pos, y_pos, current_altitude = self.gps.getValues()

            roll_acceleration, pitch_acceleration, _ = self.gyro.getValues()
            self.update_pose([x_pos, y_pos, current_altitude, roll, pitch, yaw])

            # Drop the water from the drone
            if self.pending_water > 0:
                self.water_release_active = True
                self.setCustomData(str(self.pending_water))
                self.pending_water = 0
            else:
                self.setCustomData(str(0))

            if current_altitude > cruise_altitude - 1:
                # Motion
                if self.getTime() - t1 > 0.1:
                    if self.fire_image_coord:
                        # Fire is in view: fine-align overhead and drop water.
                        yaw_disturbance, pitch_disturbance = self.local_alignment()
                    else:
                        active_fire_coords = self.load_active_fire_positions()
                        if active_fire_coords:
                            # Navigate straight to the latest active flame coordinates.
                            yaw_disturbance, pitch_disturbance = self.intercept_fire(
                                active_fire_coords)
                        else:
                            # No active flame known: patrol the forest.
                            yaw_disturbance, pitch_disturbance = self.navigate_waypoints(
                                patrol_waypoints)
                    t1 = self.getTime()
                    
                # Fire detection
                if self.getTime() - t2 > 1:
                    if not self.water_release_active:
                        self.fire_image_coord = self.detect_fire()
                    t2 = self.getTime()

                if not self.water_release_active:
                    t3 = self.getTime()
                if self.getTime() - t3 > 15:  # Wait 15 times to avoid detection of the dropping water as smoke
                    self.water_release_active = False

            roll_input = self.K_ROLL_P * \
                clamp(roll, -1, 1) + roll_acceleration + roll_disturbance
            pitch_input = self.K_PITCH_P * \
                clamp(pitch, -1, 1) + pitch_acceleration + pitch_disturbance
            yaw_input = yaw_disturbance
            clamped_difference_altitude = clamp(
                cruise_altitude - current_altitude + self.K_VERTICAL_OFFSET, -1, 1)
            vertical_input = self.K_VERTICAL_P * \
                pow(clamped_difference_altitude, 3.0)

            front_left_motor_input = self.K_VERTICAL_THRUST + \
                vertical_input - yaw_input + pitch_input - roll_input
            front_right_motor_input = self.K_VERTICAL_THRUST + \
                vertical_input + yaw_input + pitch_input + roll_input
            rear_left_motor_input = self.K_VERTICAL_THRUST + \
                vertical_input + yaw_input - pitch_input - roll_input
            rear_right_motor_input = self.K_VERTICAL_THRUST + \
                vertical_input - yaw_input - pitch_input + roll_input

            self.motor_front_left.setVelocity(front_left_motor_input)
            self.motor_front_right.setVelocity(-front_right_motor_input)
            self.motor_rear_left.setVelocity(-rear_left_motor_input)
            self.motor_rear_right.setVelocity(rear_right_motor_input)


robot = Mavic()
robot.execute_mission()
