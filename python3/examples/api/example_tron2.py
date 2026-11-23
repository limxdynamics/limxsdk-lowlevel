"""
@file example.py

© [2025] LimX Dynamics Technology Co., Ltd. All rights reserved.
"""

import sys
import threading
import time
from functools import partial
import limxsdk.robot.Rate as Rate
import limxsdk.robot.Robot as Robot
import limxsdk.robot.RobotType as RobotType
import limxsdk.datatypes as datatypes

class RobotReceiver:
    # Callback function for receiving imu
    def imuDataCallback(self, imu: datatypes.ImuData):
        print("\n------\nImuData:" + \
              "\n  stamp: " + str(imu.stamp) + \
              "\n  acc: " + str(imu.acc) + \
              "\n  gyro: " + str(imu.gyro) + \
              "\n  quat: " + str(imu.quat))

    # Callback function for receiving robot state
    def robotStateCallback(self, robot_state: datatypes.RobotState):
        print("\n------\nrobot_state:" + \
              "\n  stamp: " + str(robot_state.stamp) + \
              "\n  tau: " + str(robot_state.tau) + \
              "\n  q: " + str(robot_state.q) + \
              "\n  dq: " + str(robot_state.dq) + \
              "\n  motor_names: " + str(robot_state.motor_names))

    # Callback function for receiving sensor joy data
    def sensorJoyCallback(self, sensor_joy: datatypes.SensorJoy):
        print("\n------\nsensor_joy:" + \
              "\n  stamp: " + str(sensor_joy.stamp) + \
              "\n  axes: " + str(sensor_joy.axes) + \
              "\n  buttons: " + str(sensor_joy.buttons))

    # Callback function for receiving diagnostic value
    def diagnosticValueCallback(self, diagnostic_value: datatypes.DiagnosticValue):
        print("\n------\ndiagnostic_value:" + \
              "\n  stamp: " + str(diagnostic_value.stamp) + \
              "\n  name: " + diagnostic_value.name + \
              "\n  level: " + str(diagnostic_value.level) + \
              "\n  code: " + str(diagnostic_value.code) + \
              "\n  message: " + diagnostic_value.message)

def demo_light_effects(robot):
    """Cycle two light effects.

    Runs in a background thread so the state stream and the command loop start
    right away: a call the robot does not answer (the simulators have no
    lights) blocks for a few seconds before it returns False.
    """
    ok = robot.setRobotLightEffect(datatypes.LightEffect.STATIC_RED)
    print("Set light effect to STATIC_RED: " + str(ok))
    if not ok:
        print("Light effects are not available (the simulators have none); skipping the demo.")
        return
    time.sleep(5)
    print("Set light effect to FAST_FLASH_YELLOW: " + str(robot.setRobotLightEffect(datatypes.LightEffect.FAST_FLASH_YELLOW)))

if __name__ == '__main__':
    # Create a Robot instance of type Tron2 
    robot = Robot(RobotType.Tron2)

    #robot_ip = "127.0.0.1"
    robot_ip = "10.192.1.2"
    # Check if command-line argument is provided for robot IP
    if len(sys.argv) > 1:
        robot_ip = sys.argv[1]

    # Initialize the robot with robot_ip
    if not robot.init(robot_ip):
        sys.exit()

    # Get motor number information
    motor_number = robot.getMotorNumber()
    
    # Get motor names information
    motor_names = robot.getMotorNames()
    
    # Create an instance of RobotReceiver to handle callbacks
    receiver = RobotReceiver()

    # Create partial functions for callbacks
    imuDataCallback = partial(receiver.imuDataCallback)
    robotStateCallback = partial(receiver.robotStateCallback)
    sensorJoyCallback = partial(receiver.sensorJoyCallback)
    diagnosticValueCallback = partial(receiver.diagnosticValueCallback)

    # Subscribe to robot state, sensor joy, and diagnostic value topics
    robot.subscribeImuData(imuDataCallback)
    robot.subscribeRobotState(robotStateCallback)
    robot.subscribeSensorJoy(sensorJoyCallback)
    robot.subscribeDiagnosticValue(diagnosticValueCallback)
    
    # Show the light effects without holding up the control loop
    threading.Thread(target=demo_light_effects, args=(robot,), daemon=True).start()

    # Main loop to continuously publish robot commands. Hang the robot before
    # running this on hardware: with damping only, it cannot hold itself up.
    DAMPING = 1.0  # N*m*s/rad, softer than the deploy controllers' damping
    rate = Rate(1000) # 1000 Hz
    while True:
        cmd_msg = datatypes.RobotCmd()
        cmd_msg.stamp = time.time_ns()  # Set the timestamp
        # Damping-only command: no position stiffness (Kp = 0) and no feedforward
        # torque, so the motors only resist motion and never pull a joint toward
        # a target. Replace this with your own controller.
        cmd_msg.mode = [0 for _ in range(motor_number)]
        cmd_msg.q = [0.0 for _ in range(motor_number)]
        cmd_msg.dq = [0.0 for _ in range(motor_number)]
        cmd_msg.tau = [0.0 for _ in range(motor_number)]
        cmd_msg.Kp = [0.0 for _ in range(motor_number)]
        cmd_msg.Kd = [DAMPING for _ in range(motor_number)]
        cmd_msg.parallel_solve_required = [False for _ in range(motor_number)]
        cmd_msg.motor_names = motor_names
        robot.publishRobotCmd(cmd_msg)  # Publish the robot command
        rate.sleep()  # Control loop frequency
