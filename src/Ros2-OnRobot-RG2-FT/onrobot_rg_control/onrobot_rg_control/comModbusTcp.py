#!/usr/bin/env python3
"""
Module comModbusTcp: defines a class which communicates with
OnRobot Grippers using the Modbus/TCP protocol.
"""

import sys
import inspect
import rclpy
from rclpy.node import Node
import threading
try:
    from pymodbus.client.sync import ModbusTcpClient
except ImportError:
    from pymodbus.client import ModbusTcpClient


class Communication(Node):

    def __init__(self, dummy=False):
        super().__init__('communication', use_global_arguments=False)
        self.client = None
        self.dummy = dummy
        self.lock = threading.Lock()
        self.ip = None
        self.port = None
#--------------------------------------------------------------------------
    def connectToDevice(self, ip, port):
        """Connects to the client.
           The method takes the IP address and port number
           (as a string, e.g. '127.0.0.1' and '502') as arguments.
        """
        self.ip = ip
        self.port = port
        if self.dummy:
            self.get_logger().info(
                self.get_name() +
                ": " +
                sys._getframe().f_code.co_name)
            return

        self.client = ModbusTcpClient(
            ip,
            port=port,
            timeout=3)
        try:
            connected = self.client.connect()
        except Exception as exc:
            self.client.close()
            self.client = None
            raise ConnectionError(
                f'Failed to connect to OnRobot gripper at '
                f'{ip}:{port}: {exc}') from exc
        if not connected:
            self.client.close()
            self.client = None
            raise ConnectionError(
                f'Failed to connect to OnRobot gripper at {ip}:{port}; '
                'check the IP address and TCP port.')

    def _request(self, operation, request):
        try:
            response = request()
        except Exception as exc:
            raise RuntimeError(
                f'Modbus {operation} failed for gripper at '
                f'{self.ip}:{self.port}: {exc}') from exc
        if response.isError():
            raise RuntimeError(
                f'Modbus {operation} returned an error for gripper at '
                f'{self.ip}:{self.port}: {response}')
        return response

    def _write_register(self, address, value):
        return self._request(
            f'write register {address}',
            lambda: self.client.write_register(
                address=address,
                value=value,
                **self._device_id_kwargs()))

    def _read_registers(self, address, count):
        last_address = address + count - 1
        return self._request(
            f'read registers {address}-{last_address}',
            lambda: self.client.read_holding_registers(
                address=address,
                count=count,
                **self._device_id_kwargs())).registers

    def _device_id_kwargs(self):
        if 'device_id' in inspect.signature(
                self.client.write_register).parameters:
            return {'device_id': 65}
        return {'unit': 65}
#--------------------------------------------------------------------------
    def disconnectFromDevice(self):
        """Closes connection."""
        if self.dummy:
            self.get_logger().info(
                self.get_name() +
                ": " +
                sys._getframe().f_code.co_name)
            return

        self.client.close()
#--------------------------------------------------------------------------
    def setProximityOffset(self, ProxOffsets):

        if self.dummy:
            self.get_logger().info(
                self.get_name() +
                ": " +
                sys._getframe().f_code.co_name)
            return

        with self.lock:
            self._write_register(5, ProxOffsets[0])
            self._write_register(6, ProxOffsets[1])
#--------------------------------------------------------------------------
    def sendCommand(self, message):
        """Sends a command to the Gripper.
           The method takes a list of uint8 as an argument.
        """
        if self.dummy:
            self.get_logger().info(
                self.get_name() +
                ": " +
                sys._getframe().f_code.co_name)
            return

        # Sends the command to the device
        if message != []:
            with self.lock:
                for address, value in zip((0, 2, 3, 4), message):
                    self._write_register(address, value)
#--------------------------------------------------------------------------
    def getStatus(self):
        """Sending a request to the device to get the status.
        """
        response1 = [0] * 2
        response2 = [0] * 26
        response3 = [0] * 1
        if self.dummy:

            self.get_logger().info(
                self.get_name() +
                ": " +
                sys._getframe().f_code.co_name)
            return response1 + response2 + response3

        with self.lock:
            # Get status from the device (address 5 and 6)
            response1 = self._read_registers(5, 2)

            # get status from the device (address 257 to 282)
            response2 = self._read_registers(257, 26)

            # Get status from the device (address 0)
            response3 = self._read_registers(0, 1)

        # Output the result
        return response1 + response2 + response3
#--------------------------------------------------------------------------
def main():
    rclpy.init()
    communication_node = Communication(dummy=False)
    rclpy.spin(communication_node)

    communication_node.destroy_node()
    rclpy.shutdown()
#--------------------------------------------------------------------------
if __name__ == "__main__":
    main()