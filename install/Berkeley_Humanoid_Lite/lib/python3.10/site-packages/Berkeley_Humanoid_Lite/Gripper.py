from dynamixel_sdk import *

#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from dynamixel_sdk import *
import numpy as np

class Gripper:
    def __init__(self, port_name, baudrate, limit_angle, dxl_id):

        self.ADDR_TORQUE_ENABLE = 64

        self.ADDR_GOAL_POSITION    = 116  # 목표 위치 (쓰기용)
        self.ADDR_PRESENT_POSITION = 132  # 현재 위치 (읽기용)

        self.BAUDRATE = baudrate
        self.PORTNAME = port_name

        self.portHandler = PortHandler(self.PORTNAME)
        self.portHandler.setBaudRate(self.BAUDRATE)
        self.packetHandler = PacketHandler(2.0) # 프로토콜 버전 2.0 사용

        self.limit_angle = limit_angle
        self.dxl_id = dxl_id

        self.position = 0.0

        self.enable_torque()

    def setup_port(self):
        if not self.portHandler.openPort():
            print(f"Failed to open port {self.PORTNAME}")
            return False
        if not self.portHandler.setBaudRate(self.BAUDRATE):
            print(f"Failed to set baudrate to {self.BAUDRATE}")
            return False
        print(f"Port {self.PORTNAME} opened successfully at {self.BAUDRATE}bps.")
        return True

    def read_pos(self):
        dxl_present_position, dxl_comm_result, dxl_error = self.packetHandler.read4ByteTxRx(self.portHandler, self.dxl_id, self.ADDR_PRESENT_POSITION)
        if dxl_comm_result != COMM_SUCCESS:
            print(f"Communication error: {self.packetHandler.getTxRxResult(dxl_comm_result)}")
        elif dxl_error != 0:
            print(f"Dynamixel error: {self.packetHandler.getRxPacketError(dxl_error)}")
        rad_pos = (dxl_present_position) * (np.pi / 4096)  # Convert to radians
        return rad_pos


    def write_pos(self, position):
        print(f"Setting gripper (ID {self.dxl_id}) position to {position}")
        position = int(position * (4096 / np.pi))
        dxl_comm_result, dxl_error = self.packetHandler.write4ByteTxRx(self.portHandler, self.dxl_id, self.ADDR_GOAL_POSITION, position)
        if dxl_comm_result != COMM_SUCCESS:
            print(f"Communication error: {self.packetHandler.getTxRxResult(dxl_comm_result)}")
        elif dxl_error != 0:
            print(f"Dynamixel error: {self.packetHandler.getRxPacketError(dxl_error)}")
        else:
            print(f"Position set to {position} for Dynamixel ID {self.dxl_id}")

    
    def enable_torque(self):
        dxl_comm_result, dxl_error = self.packetHandler.write1ByteTxRx(self.portHandler, self.dxl_id, self.ADDR_TORQUE_ENABLE, 1)
        if dxl_comm_result != COMM_SUCCESS:
            print(f"Communication error: {self.packetHandler.getTxRxResult(dxl_comm_result)}")
        elif dxl_error != 0:
            print(f"Dynamixel error: {self.packetHandler.getRxPacketError(dxl_error)}")
        else:
            print(f"Torque enabled for Dynamixel ID {self.dxl_id}")

    def disable_torque(self):
        dxl_comm_result, dxl_error = self.packetHandler.write1ByteTxRx(self.portHandler, self.dxl_id, self.ADDR_TORQUE_ENABLE, 0)
        if dxl_comm_result != COMM_SUCCESS:
            print(f"Communication error: {self.packetHandler.getTxRxResult(dxl_comm_result)}")
        elif dxl_error != 0:
            print(f"Dynamixel error: {self.packetHandler.getRxPacketError(dxl_error)}")
        else:
            print(f"Torque disabled for Dynamixel ID {self.dxl_id}")