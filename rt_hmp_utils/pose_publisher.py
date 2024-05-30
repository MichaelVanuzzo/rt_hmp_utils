# This Python file uses the following encoding: utf-8

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor as PD

from rt_hmp_interfaces.msg import Pose


class Input_Data_Processor(Node):

    def __init__(self):

        super().__init__("input_data_processor")
        self.declare_parameters(
            namespace="",
            parameters=[
                ("framerate", 25, PD(description="fps")),
                ("joints_state_topic", "joints_state", PD(description="name of the joint_state topic")),
            ],
        )
        self.framerate_ = self.get_parameter("framerate").value
        self.publisher = self.create_publisher(Pose, "array_topic", 10)
        self.timer = self.create_timer(self.framerate_, self.TimerCallback)
        # self.subscription  # prevent unused variable warning

        def TimerCallback(self):
            pass
