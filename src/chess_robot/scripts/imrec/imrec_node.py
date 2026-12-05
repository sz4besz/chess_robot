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


class ChessVisionNode(Node):
    def __init__(self):
        super().__init__("chess_vision_node")
        self.get_logger().info("Node has started!")

        self.cb_group = ReentrantCallbackGroup()
        self.frame_event = threading.Event()
        self.frame_request_lock = threading.Lock()

        self.get_logger().info("Loading...")
        self.vision = imrec(MODEL_PATH)
        self.get_logger().info("Model loaded")

        self.fen_service = self.create_service(
            Trigger, "get_chess_fen", self.get_fen_callback,
            callback_group=self.cb_group
        )
        self.tile_service = self.create_service(
            Trigger, "get_tile", self.get_tile_callback,
            callback_group=self.cb_group
        )

        self.trigger = self.create_client(
            Trigger, "get_latest_frame", callback_group=self.cb_group
        )

        self.bridge = CvBridge()
        self.latest_frame = None
        self.latest_frame_backup = os.path.join(
            BASE_PATH,
            "latest_image",
            "latest_frame.png",
        )

        backup_frame = cv.imread(self.latest_frame_backup)
        if backup_frame is not None:
            self.latest_frame = backup_frame
            self.get_logger().info(
                f"Loaded backup frame from {self.latest_frame_backup}"
            )

        try:
            self.image_subscribtion = self.create_subscription(
                Image,
                "/camera_latest",
                self.image_callback,
                10,
                callback_group=self.cb_group,
            )
            if self.image_subscribtion:
                self.get_logger().info("Subscribed to /camera_latest.")
        except Exception as e:
            self.get_logger().error(
                f"Failed to subscribe to /camera_latest: {e}"
            )

    def image_callback(self, msg):
        try:
            self.latest_frame = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding="bgr8",
            )
            self.frame_event.set()
        except Exception as e:
            self.get_logger().error(
                f"Failed to translate ROS image message: {str(e)}"
            )

    def get_effective_frame(self):
        if self.latest_frame is not None:
            return self.latest_frame

        backup_frame = cv.imread(self.latest_frame_backup)
        if backup_frame is not None:
            self.latest_frame = backup_frame
            self.get_logger().warn(
                f"No live latest frame; using backup "
                f"{self.latest_frame_backup}"
            )
            return backup_frame

        return None

    def fetch_new_image(self):
        if not self.frame_request_lock.acquire(blocking=False):
            self.get_logger().error("A frame request is already in progress")
            return False

        try:
            if not self.trigger.wait_for_service(timeout_sec=1.0):
                self.get_logger().error(
                    "get_latest_frame service is not available!"
                )
                return False

            self.latest_frame = None
            self.frame_event.clear()
            future = self.trigger.call_async(Trigger.Request())
            future.add_done_callback(self.frame_request_completed)

            return self.frame_event.wait(timeout=2.0) and (
                self.latest_frame is not None
            )
        finally:
            self.frame_request_lock.release()

    def frame_request_completed(self, future):
        try:
            response = future.result()
        except Exception as error:
            self.get_logger().error(
                f"get_latest_frame request failed: {error}"
            )
            return

        if not response.success:
            self.get_logger().error(
                f"get_latest_frame failed: {response.message}"
            )

    def get_fen_callback(self, request, response):
        self.get_logger().info("Requesting image...")

        if not self.fetch_new_image():
            self.get_logger().error("Camera did not send an image!")
            response.success = False
            return response

        file_path = os.path.join(
            BASE_PATH + "/latest_image",
            "latest_frame.png",
        )
        cv.imwrite(file_path, self.latest_frame)
        self.get_logger().info(f"Saved debug frame to {file_path}")

        self.get_logger().info("Image received. Processing FEN...")
        fen = self.vision.get_board(self.latest_frame)

        if fen:
            response.success = True
            response.message = fen
            self.get_logger().info(f"Detected FEN: {fen}")
        else:
            response.success = False

        return response

    def get_tile_callback(self, request, response):
        frame = self.get_effective_frame()
        if frame is None:
            response.success = False
            response.message = (
                "No latest frame received and no backup frame found"
            )
            self.get_logger().error(response.message)
            return response

        _, ids, marker_map = self.vision.detect_markers_map(frame)
        detected_ids = [] if ids is None else ids.flatten().tolist()
        self.get_logger().info(
            f"Using frame: shape={frame.shape}, "
            f"detected ArUco IDs={detected_ids}"
        )

        payload = self.vision.get_tcp_centers(frame, marker_map)

        if payload:
            response.success = True
            response.message = payload
            self.get_logger().info("TCP centers retrieved.")
        else:
            response.success = False
            response.message = (
                f"Failed to detect markers for centers "
                f"(detected IDs: {detected_ids})"
            )
            self.get_logger().error(response.message)

        return response


def main():
    rclpy.init()
    node = ChessVisionNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    executor.spin()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
