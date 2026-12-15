import time
from pymavlink import mavutil


class Autopilot:

    def __init__(self):
        self.m = mavutil.mavlink_connection(
            "udpin:127.0.0.1:14551"
        )

        deadline = time.monotonic() + 60

        while time.monotonic() < deadline:
            hb = self.m.recv_match(
                type="HEARTBEAT",
                blocking=True,
                timeout=3
            )

            if hb and hb.get_srcComponent() == 1:
                self.m.target_system = hb.get_srcSystem()
                self.m.target_component = 1

                print("AUTOPILOT CONNECTED")
                print("Mode:", mavutil.mode_string_v10(hb))
                print("Armed:", bool(hb.base_mode & 128))
                return

        self.m.close()
        raise RuntimeError("Autopilot connection timeout")

    def get_position(self):
        return self.m.recv_match(
            type="LOCAL_POSITION_NED",
            blocking=True,
            timeout=10
        )

    def close(self):
        self.m.close()

    def get_heartbeat(self, timeout=10):
        return self.m.recv_match(
            type="HEARTBEAT",
            condition="HEARTBEAT.get_srcComponent()==1",
            blocking=True,
            timeout=timeout
        )

    def get_state(self):
        hb = self.get_heartbeat()

        if hb is None:
            raise RuntimeError("Heartbeat timeout")

        return {
            "mode": mavutil.mode_string_v10(hb),
            "armed": bool(hb.base_mode & 128)
        }

    def get_velocity(self):
        p = self.get_position()

        if p is None:
            raise RuntimeError("Telemetry timeout")

        return p.vx, p.vy, p.vz


    def send_velocity(self, vx, vy, vz=0.0):
        self.m.mav.set_position_target_local_ned_send(
            0,
            self.m.target_system,
            self.m.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            0x0DC7,
            0, 0, 0,
            vx, vy, vz,
            0, 0, 0,
            0, 0
        )

    def stop(self):
        self.send_velocity(0.0, 0.0, 0.0)
