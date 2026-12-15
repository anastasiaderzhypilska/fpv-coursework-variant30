import math

def enu_to_ned(x, y, z=0.0):
    return y, x, -z

def ned_to_enu(x, y, z=0.0):
    return y, x, -z

def calculate_velocity(x, y, tx, ty,
                       max_speed=0.7, kp=0.8):
    vx = kp * (tx - x)
    vy = kp * (ty - y)

    speed = math.hypot(vx, vy)

    if speed > max_speed:
        vx *= max_speed / speed
        vy *= max_speed / speed

    return vx, vy


def map_velocity_to_ned(vx, vy, yaw):
    c = math.cos(yaw)
    s = math.sin(yaw)

    vx_odom = c * vx + s * vy
    vy_odom = -s * vx + c * vy

    return enu_to_ned(vx_odom, vy_odom, 0.0)
