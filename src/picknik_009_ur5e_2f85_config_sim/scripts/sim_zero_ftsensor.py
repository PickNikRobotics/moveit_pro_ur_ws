#!/usr/bin/env python3
"""Sim stand-in for the UR driver's /io_and_status_controller/zero_ftsensor (std_srvs/Trigger).

On the real arm the call zeroes the UR's built-in wrist force/torque sensor. The sim has no
io_and_status_controller (the UR GPIO interfaces do not exist in MuJoCo), so the 2F-85 Objectives
that zero the sensor first (Gentle Bag's descent, the grasp check by weight) failed there and fell
back: Gentle Bag released the product at the bag rim, skipping the descent that is a large part of
a real cycle. Every caller zeroes the admittance controller's own reading right after
(/joint_trajectory_admittance_controller/zero_fts/tool0), which is what the force threshold uses,
so a successful no-op here is enough. See design_docs/sim_2f85.md.
"""

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger


class SimZeroFtSensor(Node):
    def __init__(self):
        super().__init__("sim_zero_ftsensor")
        self.create_service(Trigger, "/io_and_status_controller/zero_ftsensor", self.zero)

    def zero(self, _request, response):
        response.success = True
        response.message = "sim: no UR wrist sensor to zero; the admittance controller's own zero follows"
        return response


def main():
    rclpy.init()
    rclpy.spin(SimZeroFtSensor())


if __name__ == "__main__":
    main()
