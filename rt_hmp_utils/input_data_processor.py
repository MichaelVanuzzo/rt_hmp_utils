# This Python file uses the following encoding: utf-8

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor as PD

from rt_hmp_interfaces.msg import Mocap


class Input_Data_Processor(Node):

    def __init__(self):

        super().__init__("input_data_processor")
