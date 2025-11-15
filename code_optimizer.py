import time
from math import pi, sin, cos, radians, sqrt, atan2, degrees, atan
import runloop
import color
import color_matrix
import color_sensor
import device
import distance_sensor
import force_sensor
import motor
import motor_pair
import orientation
import sys
from hub import button, light, light_matrix, motion_sensor, port, sound

lift_motor = port.A
right_motor = port.B
left_motor = port.F
gripper_motor = port.C
color_sensor_port1 = port.D
color_sensor_port2 = port.E

motor_pair.pair(motor_pair.PAIR_1, left_motor, right_motor)

ball = 0
grip = False
skip = False
first_run_done1 = True

WHEEL_DIAMETER_MM = 87.0
WHEEL_CIRCUMFERENCE = pi * WHEEL_DIAMETER_MM
AXLE_TRACK_MM = 191.0
SPIN_CIRCUMFERENCE = AXLE_TRACK_MM * pi
DELTA_Y = 6.5


class ContinuousYaw:
    def __init__(self):
        self.last_yaw = 0.0
        self.total_yaw = 0.0
        self.initialized = False

    def update(self):
        raw = motion_sensor.tilt_angles()[0] * -0.1
        if not self.initialized:
            self.last_yaw = raw
            self.initialized = True
            return self.total_yaw

        delta = raw - self.last_yaw
        if delta > 180:
            delta -= 360
        elif delta < -180:
            delta += 360

        self.total_yaw += delta
        self.last_yaw = raw
        return self.total_yaw


def red_detected():
    return color_sensor.color(color_sensor_port1) == color.RED or color_sensor.color(color_sensor_port2) == color.RED

def yellow_detected():
    return color_sensor.color(color_sensor_port1) == color.YELLOW or color_sensor.color(color_sensor_port2) == color.YELLOW

def blue_detected():
    return color_sensor.color(color_sensor_port1) == color.BLUE

def green_detected():
    return color_sensor.color(color_sensor_port1) == color.GREEN

def black_detected():
    return color_sensor.color(color_sensor_port1) == color.BLACK or color_sensor.color(color_sensor_port2) == color.BLACK

def degreesForDistance(distance_mm):
    return int((distance_mm / WHEEL_CIRCUMFERENCE) * 360)


async def MOVE_STRAIGHT_MM(distance_mm):
    motor_degrees_target = degreesForDistance(distance_mm)
    motor.run_for_degrees(left_motor, -motor_degrees_target, 100)
    await motor.run_for_degrees(right_motor, motor_degrees_target, 100)


async def GYRO_MOVE_STRAIGHT_black(skip_reset=True, decel_start_distance=200, stop_distance=100):
    global skip
    skip = True
    yaw_tracker = ContinuousYaw()

    if not skip_reset:
        motion_sensor.reset_yaw(0)
        await runloop.until(motion_sensor.stable)

    velocity = 200
    velocity_max = 1000
    velocity_min = 180
    ramp_step = 8

    while True:
        await runloop.sleep_ms(20)
        error = yaw_tracker.update()
        correction = int(error * -2)

        if velocity < velocity_max:
            velocity += ramp_step

        motor_pair.move(motor_pair.PAIR_1, correction, velocity=velocity)

        if black_detected():
            break

    motor_pair.stop(motor_pair.PAIR_1)


async def GYRO_MOVE_STRAIGHT(skip_reset=True, decel_start_distance=150):
    global grip
    yaw_tracker = ContinuousYaw()
    slow_down = False

    if not skip_reset:
        motion_sensor.reset_yaw(0)
        await runloop.until(motion_sensor.stable)

    velocity = 150
    velocity_max = 800
    ramp_step = 8
    velocity_min = 100

    while not (green_detected() or yellow_detected()):
        await runloop.sleep_ms(20)
        error = yaw_tracker.update()
        correction = int(error * -2)

        if black_detected():
            slow_down = True

        if slow_down:
            if velocity > velocity_min:
                velocity -= 10
        else:
            if velocity < velocity_max:
                velocity += ramp_step

        motor_pair.move(motor_pair.PAIR_1, correction, velocity=velocity)

    motor_pair.stop(motor_pair.PAIR_1)

    if green_detected():
        grip = True
        motion_sensor.reset_yaw(0)
        await runloop.sleep_ms(800)


async def GYRO_MOVE_STRAIGHT_BACK(skip_reset=True, velocity_=-400):
    yaw_tracker = ContinuousYaw()

    if not skip_reset:
        motion_sensor.reset_yaw(0)
        await runloop.until(motion_sensor.stable)

    velocity = -150
    velocity_max = velocity_
    ramp_step = -8

    while not red_detected():
        await runloop.sleep_ms(20)
        error = yaw_tracker.update()
        correction = int(error * 2)

        if velocity > velocity_max:
            velocity += ramp_step

        motor_pair.move(motor_pair.PAIR_1, correction, velocity=velocity)

    motor_pair.stop(motor_pair.PAIR_1)


async def GYRO_MOVE_STRAIGHT_BACK_FINISH(skip_reset=True, velocity_=-300):
    yaw_tracker = ContinuousYaw()

    if not skip_reset:
        motion_sensor.reset_yaw(0)
        await runloop.until(motion_sensor.stable)

    velocity = -100
    velocity_max = velocity_
    ramp_step = -5

    while not blue_detected():
        await runloop.sleep_ms(20)
        error = yaw_tracker.update()
        correction = int(error * 2)

        if velocity > velocity_max:
            velocity += ramp_step

        motor_pair.move(motor_pair.PAIR_1, correction, velocity=velocity)

    motor_pair.stop(motor_pair.PAIR_1)


async def GYRO_MOVE_STRAIGHT_MM(distance_mm, velocity_target):
    ACCEL_DIST = 50
    DECEL_DIST = 100
    MIN_VEL = 30
    KP_YAW = -2
    MAX_CORR = 30

    direction = 1 if distance_mm > 0 else -1
    MAX_VEL = abs(velocity_target)
    motor_degrees_target = int((distance_mm / WHEEL_CIRCUMFERENCE) * 360)

    motor.reset_relative_position(right_motor, 0)
    motion_sensor.reset_yaw(0)
    await runloop.until(motion_sensor.stable)

    while True:
        await runloop.sleep_ms(10)
        pos_right = motor.relative_position(right_motor)
        distance_done = abs(pos_right) * WHEEL_CIRCUMFERENCE / 360
        distance_left = abs(distance_mm) - distance_done

        if abs(pos_right) >= abs(motor_degrees_target) or yellow_detected() or green_detected():
            motor_pair.stop(motor_pair.PAIR_1)
            break

        if distance_done < ACCEL_DIST:
            velocity = MIN_VEL + (MAX_VEL - MIN_VEL) * (distance_done / ACCEL_DIST)
        elif distance_left < DECEL_DIST:
            velocity = MIN_VEL + (MAX_VEL - MIN_VEL) * (distance_left / DECEL_DIST)
        else:
            velocity = MAX_VEL

        velocity = int(velocity * direction)

        yaw_error = motion_sensor.tilt_angles()[0] * -1
        correction = int(KP_YAW * yaw_error * direction)
        correction = max(-MAX_CORR, min(MAX_CORR, correction))

        motor_pair.move(motor_pair.PAIR_1, correction, velocity=velocity)

    motor_pair.stop(motor_pair.PAIR_1)


async def GYRO_TURN_IN_PLACE(robot_degrees, motor_speed):
    motor_degrees = int((SPIN_CIRCUMFERENCE / WHEEL_CIRCUMFERENCE) * abs(robot_degrees))
    steering = 100 if robot_degrees < 0 else -100
    await motor_pair.move_for_degrees(motor_pair.PAIR_1, motor_degrees, steering, velocity=motor_speed)


async def GYRO_TURN_ANGLE_DIR_SMOOTH(target_angle, direction, skip_reset=True, MAX_VEL_SET=350):
    yaw_tracker = ContinuousYaw()
    MAX_VEL = MAX_VEL_SET
    MIN_VEL = 100
    DECEL_ANGLE = 30
    DONE_MARGIN = 1.5

    if not skip_reset:
        motion_sensor.reset_yaw(0)
        await runloop.until(motion_sensor.stable)

    async def turn_until_done(forward, steering_sign):
        while True:
            current_angle = yaw_tracker.update()
            remaining = abs(target_angle - current_angle)

            if remaining <= DONE_MARGIN:
                break

            if remaining < DECEL_ANGLE:
                velocity = MIN_VEL + (MAX_VEL - MIN_VEL) * (remaining / DECEL_ANGLE)
            else:
                velocity = MAX_VEL

            velocity = int(max(MIN_VEL, velocity))
            motor_vel = velocity if forward else -velocity

            motor_pair.move(motor_pair.PAIR_1, steering_sign * 50, velocity=motor_vel)
            await runloop.sleep_ms(10)

        motor_pair.stop(motor_pair.PAIR_1)

    steering_sign = 1 if target_angle > 0 else -1

    if direction == "backward":
        steering_sign = -steering_sign

    await turn_until_done(direction == "forward", steering_sign)


async def ALIGN_BY_DUAL_COLOR(target_color=color.BLUE, adjust_deg=15, speed=120):
    while True:
        await runloop.sleep_ms(20)
        left_detect = color_sensor.color(port.E) == target_color
        right_detect = color_sensor.color(port.D) == target_color

        if left_detect and right_detect:
            motor_pair.stop(motor_pair.PAIR_1)
            break

        if left_detect and not right_detect:
            while color_sensor.color(port.D) != target_color:
                motor.run_for_degrees(right_motor, -adjust_deg, speed)
            motor_pair.stop(motor_pair.PAIR_1)
            break

        if right_detect and not left_detect:
            while color_sensor.color(port.E) != target_color:
                motor.run_for_degrees(left_motor, adjust_deg, speed)
            motor_pair.stop(motor_pair.PAIR_1)
            break

        if not left_detect and not right_detect:
            while not (color_sensor.color(port.E) == target_color or color_sensor.color(port.D) == target_color):
                motor.run_for_degrees(left_motor, adjust_deg, speed)
                motor.run_for_degrees(right_motor, -adjust_deg, speed)
            break


async def ARC_TURN_ANGLE_RADIUS_SMOOTH(radius_mm, angle_deg, velocity_max, direction="forward", skip_reset=True):
    yaw_tracker = ContinuousYaw()

    if not skip_reset:
        motion_sensor.reset_yaw(0)
        await runloop.until(motion_sensor.stable)

    def steering_calibrated(radius_mm):
        return max(min(int(round((433.125 - radius_mm) / 6.875)), 100), -100)

    steering = steering_calibrated(radius_mm)

    if angle_deg < 0:
        steering = -steering

    if direction == "backward":
        steering = -steering
        velocity_max = -abs(velocity_max)

    motor_pair.move(motor_pair.PAIR_1, steering, velocity=0)

    MIN_VEL = 50
    DECEL_ANGLE = 20
    done_margin = 1

    while True:
        current_angle = yaw_tracker.update()
        remain = abs(angle_deg - current_angle)

        if remain <= done_margin:
            break

        if remain > DECEL_ANGLE:
            vel = abs(velocity_max)
        else:
            vel = MIN_VEL + (abs(velocity_max) - MIN_VEL) * (remain / DECEL_ANGLE)
            vel = max(vel, MIN_VEL)

        vel = -vel if direction == "backward" else vel

        motor_pair.move(motor_pair.PAIR_1, steering, velocity=int(vel))
        await runloop.sleep_ms(20)

    motor_pair.stop(motor_pair.PAIR_1)


async def smooth_run_for_degrees(motor_port, target_degrees, max_speed):
    motor.reset_relative_position(motor_port, 0)
    target = abs(target_degrees)
    direction = 1 if target_degrees >= 0 else -1

    while True:
        current = abs(motor.relative_position(motor_port))
        remaining = target - current

        if remaining <= 0:
            motor.stop(motor_port)
            break

        ratio = remaining / target
        speed = max_speed * direction * max(0.5, ratio)

        motor.run(motor_port, int(speed))
        await runloop.sleep_ms(20)

    motor.stop(motor_port)


async def GRIPPER():
    global grip, ball, skip

    while True:
        while not green_detected():
            await runloop.sleep_ms(5)

        motor.run_for_degrees(lift_motor, 85, 1000)
        await motor.run_for_degrees(gripper_motor, -1090, 1000)
        await smooth_run_for_degrees(lift_motor, -495, 1000)
        motor.run_for_degrees(gripper_motor, 1080, 1000)

        if ball < 3:
            await runloop.sleep_ms(900)
            await smooth_run_for_degrees(lift_motor, 410, 1000)
            ball += 1

        while green_detected():
            await runloop.sleep_ms(10)


async def GRIPPER_START():
    motor.run_for_degrees(lift_motor, 410, 600)


async def main():
    global first_run_done1, skip, ball, grip

    ball = 0
    grip = False
    skip = False

    if first_run_done1:
        await GRIPPER_START()
        await GYRO_MOVE_STRAIGHT()
        await GYRO_TURN_ANGLE_DIR_SMOOTH(50, "forward", MAX_VEL_SET=300)
        await GYRO_MOVE_STRAIGHT()
        await GYRO_MOVE_STRAIGHT_black()
        await ARC_TURN_ANGLE_RADIUS_SMOOTH(150, -140, 400, "forward")
        await GYRO_MOVE_STRAIGHT()
        await GYRO_MOVE_STRAIGHT_BACK(skip_reset=True)
        await GYRO_TURN_ANGLE_DIR_SMOOTH(-90, "backward", MAX_VEL_SET=400)
        await GYRO_MOVE_STRAIGHT_BACK(skip_reset=True)
        await GYRO_MOVE_STRAIGHT(skip_reset=True)
        await ARC_TURN_ANGLE_RADIUS_SMOOTH(220, 90, 350, "forward")
        await GYRO_MOVE_STRAIGHT()
        await GYRO_TURN_ANGLE_DIR_SMOOTH(-90, "forward", MAX_VEL_SET=300)
        await GYRO_MOVE_STRAIGHT_BACK()
        await GYRO_TURN_ANGLE_DIR_SMOOTH(-90, "forward")
        await GYRO_MOVE_STRAIGHT()
        await GYRO_MOVE_STRAIGHT_BACK()
        await GYRO_TURN_ANGLE_DIR_SMOOTH(90, "backward")
        await GYRO_MOVE_STRAIGHT()
        await GYRO_TURN_ANGLE_DIR_SMOOTH(-90, "forward")
        await GYRO_MOVE_STRAIGHT_BACK_FINISH()
        await GYRO_MOVE_STRAIGHT()
        await GYRO_TURN_ANGLE_DIR_SMOOTH(90, "forward")
        await GYRO_MOVE_STRAIGHT_BACK_FINISH(velocity_=-400)
        await runloop.sleep_ms(800)
        await GYRO_MOVE_STRAIGHT_black()

        first_run_done1 = False
        sys.exit()


runloop.run(main(), GRIPPER())