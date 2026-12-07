#!/usr/bin/env python3

import os
import threading

import cv2 as cv
import rclpy
from cv_bridge import CvBridge
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger

from imrec import imrec

BASE_PATH = "/home/mates/onlab/src/chess_robot/scripts/imrec"
MODEL_PATH = os.path.join(BASE_PATH, "chess_brain.pth")
LATEST_FRAME_PATH = os.path.join(BASE_PATH, "latest_image", "latest_frame.png")


class ChessVisionNode(Node):
    def __init__(self):
        super().__init__("chess_vision_node")
        self.cb_group = ReentrantCallbackGroup()
        self.frame_event = threading.Event()
        self.request_lock = threading.Lock()
        self.frame_lock = threading.Lock()

        self.get_logger().info("Loading model...")
        self.vision = imrec(MODEL_PATH)
        self.get_logger().info("Model loaded.")

        self.create_service(Trigger, "get_chess_fen", self.get_fen_callback, callback_group=self.cb_group)
        self.create_service(Trigger, "get_tile", self.get_tile_callback, callback_group=self.cb_group)
        self.trigger = self.create_client(Trigger, "get_latest_frame", callback_group=self.cb_group)

        self.bridge = CvBridge()
        self.latest_frame = cv.imread(LATEST_FRAME_PATH)
        self.create_subscription(Image, "/camera_latest", self.image_callback, 10, callback_group=self.cb_group)

    def image_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            with self.frame_lock:
                self.latest_frame = frame
            self.frame_event.set()
        except Exception as e:
            self.get_logger().error(f"Image conversion failed: {e}")

    def fetch_new_image(self):
        if not self.request_lock.acquire(blocking=False):
            self.get_logger().error("Frame request already in progress")
            return None

        try:
            if not self.trigger.wait_for_service(timeout_sec=1.0):
                self.get_logger().error("get_latest_frame service unavailable")
                return None

            with self.frame_lock:
                self.latest_frame = None
            self.frame_event.clear()

            # Trigger camera node and wait for /camera_latest callback
            self.trigger.call_async(Trigger.Request())
            if not self.frame_event.wait(timeout=2.0):
                return None

            with self.frame_lock:
                return None if self.latest_frame is None else self.latest_frame.copy()
        finally:
            self.request_lock.release()

    def get_fen_callback(self, request, response):
        frame = self.fetch_new_image()
        if frame is None:
            response.success = False
            response.message = "Camera did not send an image"
            self.get_logger().error(response.message)
            return response

        os.makedirs(os.path.dirname(LATEST_FRAME_PATH), exist_ok=True)
        cv.imwrite(LATEST_FRAME_PATH, frame)

        fen = self.vision.get_board(frame)
        if fen:
            response.success = True
            response.message = fen
            self.get_logger().info(f"Detected FEN: {fen}")
        else:
            response.success = False
            response.message = "Failed to detect board markers or FEN"
            self.get_logger().error(response.message)
        return response

    def get_tile_callback(self, request, response):
        with self.frame_lock:
            frame = None if self.latest_frame is None else self.latest_frame.copy()
        if frame is None:
            frame = cv.imread(LATEST_FRAME_PATH)
        if frame is None:
            response.success = False
            response.message = "No frame available"
            self.get_logger().error(response.message)
            return response

        _, ids, marker_map = self.vision.detect_markers_map(frame)
        payload = self.vision.get_tcp_centers(frame, marker_map)

        if payload:
            response.success = True
            response.message = payload
            self.get_logger().info("TCP centers retrieved.")
        else:
            detected = [] if ids is None else ids.flatten().tolist()
            response.success = False
            response.message = f"Failed to detect markers (found: {detected})"
            self.get_logger().error(response.message)
        return response


def main():
    rclpy.init()
    node = ChessVisionNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()