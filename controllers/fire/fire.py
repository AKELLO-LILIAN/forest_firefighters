# Copyright 1996-2021 Cyberbotics Ltd.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Simulation Supervisor Controller (flame.py)
------------------------------------------
This supervisor controller simulates a wild flame in a Sassafras forest in Webots.

Key Functions:
1. Wildfire simulation: models wind-drifted propagation, flame animation cycles, and smoke density.
2. Cooperative telemetry bridge: writes the global coordinates of active fires to a shared file
   ('active_fires.json') so the drones can intercept fires dynamically.
3. Actuation and water physics: translates custom_data requests from robots into physical water droplets
   and monitors distance to trees to trigger flame extinction_events.
"""

import json
import math
import os
import random

from controller import Supervisor

# Shared file used to hand the live flame coordinates to the drone controllers.
# Both controllers resolve to the same project root, so the path is shared.
SHARED_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
ACTIVE_FIRES_PATH = os.path.join(SHARED_ROOT, 'active_fires.json')

def rotate(matrix, vector):
    """
    Applies a 3x3 rotation matrix to a 3D vector.
    
    Used to project orientation vectors for Spot when throwing water with initial velocity.
    """
    result = []
    for i in range(3):
        r = 0
        for j in range(3):
            r += matrix[3 * i + j] * vector[j]
        result.append(r)
    return result


class Tree:
    """
    Represents a Sassafras tree entity within the simulation environment.
    
    Attributes:
        node (Node): Reference to the Webots PROTO node.
        translation (list): [X, Y, Z] global coordinates of the tree.
        scale (float): Base dimension scale of the tree.
        robustness (float): Thermal resistance of this tree before catching flame.
        flame (Node): Webots Fire child node reference.
        smoke (Node): Webots Smoke child node reference.
        burn_count (int): Lifecycle counter tracking flame progress.
    """
    ROBUSTNESS_VARIATION = 2

    def __init__(self, node):
        self.node = node
        self.flame = None
        self.smoke = None
        self.burn_count = 0
        self.translation = node.getField('translation').getSFVec3f()
        self.scale = node.getField('size').getSFFloat() / 10
        self.robustness = random.uniform(self.ROBUSTNESS_VARIATION, self.ROBUSTNESS_VARIATION)

    def extinguish_fire(self):
        if self.flame:
            flame_translation_field = self.flame.getField('translation')
            flame_translation = flame_translation_field.getSFVec3f()
            t = [flame_translation[0], flame_translation[1], flame_translation[2]]
            t[1] = 10000000
            flame_translation_field.setSFVec3f(t)
            self.flame = None
        if self.smoke:
            smoke_translation_field = self.smoke.getField('translation')
            smoke_translation = smoke_translation_field.getSFVec3f()
            t = [smoke_translation[0], smoke_translation[1], smoke_translation[2]]
            t[1] = 10000000
            smoke_translation_field.setSFVec3f(t)
            self.smoke = None

    def distance(self, coordinates):
        dx = self.translation[0] - coordinates[0]
        dy = self.translation[1] - coordinates[1]
        dz = self.translation[2] - coordinates[2]
        return math.sqrt(dx * dx + dy * dy + dz * dz)


class Robot():
    """
    Represents a robot entity participating in firefighting operations.
    
    Responsible for interpreting water release requests and managing the lifecycle of spawned water droplets.
    """
    MAX_WATER_RADIUS = 0.3

    def __init__(self, node):
        self.node = node
        self.name = node.getField('name').getSFString()
        self.type = node.getTypeName()
        self.droppingWater = False
        self.water_droplets = []

    def spawn_water(self, root_children, quantity):
        """
        Spawns a physical Water PROTO sphere at the robot's coordinates.
        
        If the robot is a 'Spot' type, calculates orientation using its rotation matrix
        and sets an initial velocity to project the water droplet forward.
        """
        robot_position = self.node.getField('translation').getSFVec3f()
        radius = min(self.MAX_WATER_RADIUS, 0.01 * quantity)
        water = f'Water {{ translation {robot_position[0]} {robot_position[1]} {robot_position[2]} ' \
                f'radius {radius} ' \
                f'name "water {len(self.water_droplets)} {self.name}" }}'
        root_children.importMFNodeFromString(-1, water)
        water_node = root_children.getMFNode(-1)
        self.water_droplets.append(water_node)

        # if this is a "Spot" robot, the water it throws will have an initial velocity
        if self.type == "Spot":
            rotation_matrix = self.node.getOrientation()
            orientation = rotate(rotation_matrix, [0, 0, -1])
            velocity = [i * 10 for i in orientation] + [0, 0, 0]
            water_node.setVelocity(velocity)

    def purge_water(self):
        """Removes water droplets from the world once they fall below ground level (z < 0)."""
        for waterBall in self.water_droplets:
            current_altitude = waterBall.getField('translation').getSFVec3f()[2]
            if current_altitude < 0:
                self.water_droplets.remove(waterBall)
                waterBall.remove()
                
    def current_altitude(self):
        """Returns the current Z-altitude coordinate of the robot."""
        return self.node.getField('translation').getSFVec3f()[2]

class Wind():
    """
    Simulates local wind velocity vectors affecting flame propagation.
    
    Attributes:
        intensity (float): Normalized wind force scalar [0, 1].
        angle (float): Wind direction bearing in radians [0, 2pi].
    """
    INTENSITY_EVOLVE = 0.01
    ANGLE_EVOLVE = 0.005
    RANDOM_EVOLUTION = True

    def __init__(self):
        self.intensity = random.random()
        self.angle = random.uniform(0, 2 * math.pi)

    def evolve(self):
        if self.RANDOM_EVOLUTION:
            self.intensity = max(0, min(1, self.intensity + self.INTENSITY_EVOLVE * random.uniform(-1, 1)))
            self.angle = self.angle + self.ANGLE_EVOLVE * random.uniform(-2 * math.pi, 2 * math.pi) % (2 * math.pi)

    def update(self, message):   # update the wind according to the message
        if message == "stop":
            self.RANDOM_EVOLUTION = False
        elif message == "start":
            self.RANDOM_EVOLUTION = True
        else:
            wind = json.loads(message)
            self.angle = wind["angle"]
            self.intensity = wind["intensity"]

    def correctedDistance(self, tree1, tree2, propagation_radius):  # distance between two trees considering the wind
        x_wind = self.intensity * math.cos(self.angle)
        y_wind = self.intensity * math.sin(self.angle)
        dx = tree1.translation[0] + propagation_radius * x_wind - tree2.translation[0]
        dy = tree1.translation[1] + propagation_radius * y_wind - tree2.translation[1]
        dz = tree1.translation[2] - tree2.translation[2]
        return math.sqrt(dx * dx + dy * dy + dz * dz)


class Fire(Supervisor):
    """
    Fire Supervisor class managing wildfire physics, wind, propagation, and target publishing.
    
    Responsibilities:
    1. Parse world tree (Sassafras) and Robot entities.
    2. Ignite and animate fires (using scaled translations and texture frame shifts).
    3. Update wind state vectors and propagate fires based on wind-corrected distances.
    4. Spawn water droplets based on custom_data requests from robots.
    5. Detect water-to-flame collisions and extinguish burning trees.
    6. Publish coordinates of all active fires to the shared telemetry file.
    """
    FLAME_CYCLE = 13        # there are 13 images in the flame animation
    FLAME_PEAK = 17         # after 13 flame cycles, the flame starts to decrease
    MAX_PROPAGATION = 5     # the maximum distance that the flame can propagate in meter
    MAX_EXTINCTION = 4      # the maximum distance from a tree where water can stop its flame in meter
    FIRE_DURATION = 50

    def __init__(self):
        super(Fire, self).__init__()

        self.time_step = int(self.getBasicTimeStep())
        self.burn_clock = 0

        self.wind = Wind()

        root = self.getRoot()
        self.root_children = root.getField('children')

        self.trees = []
        self.robots = []

        n = self.root_children.getCount()
        for i in range(n):
            child = self.root_children.getMFNode(i)

            # Add all the Sassafras trees from the forest to the list of trees
            child_name = child.getField('name')
            if child_name is not None:
                if child_name.getSFString() == 'uneven forest':
                    forest_children = child.getField('children')
                    if forest_children is not None:
                        m = forest_children.getCount()
                        for j in range(m):
                            forest_child = forest_children.getMFNode(j)
                            if forest_child.getTypeName() == 'Sassafras':
                                self.trees.append(Tree(forest_child))

            # Add all the robots that may extinguish the flame
            if child.getBaseTypeName() == 'Robot':
                if child.getField('translation') is not None and child.getField('customData') is not None:
                    self.robots.append(Robot(child))

        n = len(self.trees)
        if n == 0:
            print('No sassafras tree found.')
        else:
            print(f'Starting wildfire in a forest of {n} sassafras trees.')
            self.ignite(random.choice(self.trees))

    def ignite(self, tree):
        """
        Creates and positions a Fire PROTO instance at the specified tree's translation.
        """
        if tree.burn_count > 1:  # already burnt
            return
        tree.flame_scale = tree.scale
        flame = f'Fire {{ translation {tree.translation[0]} {tree.translation[1]} {tree.translation[2]} ' \
               f'scale {tree.flame_scale} {tree.flame_scale} {tree.flame_scale} }}'
        self.root_children.importMFNodeFromString(-1, flame)
        tree.flame = self.root_children.getMFNode(-1)
        tree.flame_translation_field = tree.flame.getField('translation')
        tree.flame_scale_field = tree.flame.getField('scale')
        tree.flame_translation = tree.flame_translation_field.getSFVec3f()

    def burn(self, tree):
        """
        Updates the burn lifecycle of a tree, animating the flame and smoke scales.
        
        If the flame peaks, sets the tree node's 'burnt' attribute to True.
        """
        if self.should_update_fire:
            tree.burn_count += 1
            if tree.burn_count % self.FLAME_CYCLE == 0:
                tree.flame_scale *= 1.2 if tree.burn_count < self.FLAME_PEAK * self.FLAME_CYCLE else 0.8
                if tree.burn_count == self.FLAME_PEAK * self.FLAME_CYCLE:
                    tree.node.getField('burnt').setSFBool(True)
                tree.flame_scale_field.setSFVec3f([tree.flame_scale, tree.flame_scale, tree.flame_scale])
                if tree.flame_scale < tree.scale:
                    tree.extinguish_fire()
            t = [tree.flame_translation[0], tree.flame_translation[1], tree.flame_translation[2]]
            t[1] -= 100000 * tree.flame_scale * (tree.burn_count % 13)
            tree.flame_translation_field.setSFVec3f(t)
            self.propagate(tree)
            if tree.burn_count == 1:
                smoke = f'Smoke {{ translation {tree.translation[0]} {tree.translation[1]} {tree.translation[2]} ' \
                    f'scale {0.01} {0.01} {0.01} }}'
                self.root_children.importMFNodeFromString(-1, smoke)
                tree.smoke = self.root_children.getMFNode(-1)
                tree.smoke_translation_field = tree.smoke.getField('translation')
                tree.smoke_scale_field = tree.smoke.getField('scale')
                tree.smoke_translation = tree.smoke_translation_field.getSFVec3f()
            if 0 < tree.burn_count < 70:
                tree.smoke_scale_field.setSFVec3f([tree.burn_count/100, tree.burn_count/100, tree.burn_count/100])

    def propagate(self, tree):
        """
        Propagates flame to neighboring trees if they are within the wind-corrected propagation radius.
        
        Calculates propagation probability and ignites target trees if robustness limits are exceeded.
        """
        fire_peak = self.FLAME_PEAK * self.FLAME_CYCLE
        fire_strength = (min(tree.burn_count, 2 * fire_peak - tree.burn_count) / fire_peak) ** 2
        for t in self.trees:
            if t == tree:
                continue
            propagation_radius = self.MAX_PROPAGATION * fire_strength
            distance = self.wind.correctedDistance(tree, t, propagation_radius)

            if distance + t.robustness < propagation_radius * math.sqrt(tree.scale):
                self.ignite(t)

    def checkExtinction(self, tree):
        """
        Checks whether any robot-spawned water droplets intersect with a burning tree's volume.
        
        If intersection occurs and droplet radius is large enough, extinguishes the flame.
        
        Returns:
            bool: True if the flame was successfully extinguished, False otherwise.
        """
        for robot in self.robots:
            for water in robot.water_droplets:
                water_position = water.getField('translation').getSFVec3f()
                water_radius = water.getField('radius').getSFFloat()
                water_extinction_radius = self.MAX_EXTINCTION * water_radius / robot.MAX_WATER_RADIUS
                if tree.distance(water_position) < water_extinction_radius:
                    fire_size = tree.scale * tree.flame_scale / 20
                    if water_radius / robot.MAX_WATER_RADIUS > fire_size:
                        tree.extinguish_fire()
                        return True
        return False

    def publish_active_fires(self):
        """
        Serializes and writes the X, Y world coordinates of all active fires to the shared telemetry file.
        
        Drones parse this JSON file to retrieve real-time coordinates of targets.
        """
        active_fire_coords = []
        for tree in self.trees:
            if tree.flame:
                active_fire_coords.append([tree.translation[0], tree.translation[1]])
        try:
            with open(ACTIVE_FIRES_PATH, 'w') as f:
                json.dump(active_fire_coords, f)
        except OSError:
            pass

    def execute_mission(self):
        """
        Main simulation loop for the supervisor.
        
        1. Periodically polls robot 'custom_data' to spawn water droplets in response to requests.
        2. Wait until Mavic drone exceeds 40m current_altitude before starting flame (ensures startup stabilization).
        3. Updates the active flame states (burning, smoke, propagation, water collision checks).
        4. Constantly publishes active flame coordinates to coordinates bridge file.
        """
        fire_started = False
        self.publish_active_fires()  # start with whatever is currently alight
        while True:
            step = self.step(self.time_step)
            if step == -1:
                break

            for robot in self.robots:
                robot.purge_water()

                custom_data = robot.node.getField('customData').getSFString()
                if custom_data != "":
                    drop_amount = int(custom_data)
                    if drop_amount > 0:
                        robot.spawn_water(self.root_children, drop_amount)
            
            if fire_started:
                # Update the flame clock
                if self.burn_clock == self.FIRE_DURATION:
                    self.should_update_fire = True
                    self.burn_clock = 0
                else:
                    self.should_update_fire = False
                    self.burn_clock += 1

                extinction_events = []
                for tree in self.trees:
                    if tree.flame:
                        self.burn(tree)
                        extinction_events.append(self.checkExtinction(tree))

                if True in extinction_events:
                        self.ignite(random.choice(self.trees))

                # Keep the drones informed of where the flame currently is.
                self.publish_active_fires()
            else:
                # Simulation starts when a Mavic drone climbs above 40 meters
                for robot in self.robots: 
                    if not fire_started and robot.name.startswith("Mavic 2 PRO") and robot.current_altitude() > 40:
                            fire_started = True

controller = Fire()
controller.execute_mission()
