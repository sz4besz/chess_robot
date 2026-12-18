import argparse
from onrobot_rg_control.remote_gripper import RemoteGripper, init, shutdown

OPEN_WIDTH_TOLERANCE = 20


def set_gripper(width: int, force: int = 200) -> None:
    init()
    gripper = RemoteGripper(gripper='rg2ft')

    try:
        if not gripper.wait_for_connection(timeout=3.0):
            raise RuntimeError('The gripper TCP node is not running')

        current_status = gripper.get_status(timeout=3.0)
        if current_status is None:
            raise TimeoutError('Timed out waiting for the current gripper status')

        if width > 0 and current_status.grip_width >= width - OPEN_WIDTH_TOLERANCE:
            print(
                f'already open enough: width={current_status.grip_width}, '
                f'busy={current_status.busy}, grip_det={current_status.grip_det}')
            return

        idle_status = gripper.wait_until_idle(timeout=3.0)
        if idle_status is None:
            raise TimeoutError('Timed out waiting for the gripper to become idle')

        if width > 0 and idle_status.grip_width >= width - OPEN_WIDTH_TOLERANCE:
            print(
                f'already open enough: width={idle_status.grip_width}, '
                f'busy={idle_status.busy}, grip_det={idle_status.grip_det}')
            return

        gripper.set(width=width, force=force)

        status = gripper.wait_for_width(
            width,
            timeout=3.0,
            tolerance=OPEN_WIDTH_TOLERANCE,
            accept_detected_grip=(width == 0),
        )
        if status is None:
            last_status = gripper.get_status(timeout=3.0)
            if last_status is None:
                raise TimeoutError(
                    f'No gripper status received after requesting width {width}')
            raise TimeoutError(
                f'Gripper did not reach width {width}; '
                f'last width={last_status.grip_width}, busy={last_status.busy}, '
                f'grip_det={last_status.grip_det}')

        print(
            f'width={status.grip_width}, busy={status.busy}, '
            f'grip_det={status.grip_det}')
    except Exception as exc:
        gripper.get_logger().error(f'Gripper command failed: {exc}')
        raise
    finally:
        gripper.destroy_node()
        shutdown()

if __name__ == '__main__':

    parser = argparse.ArgumentParser()
    parser.add_argument('--width', type=int, required=True)
    parser.add_argument('--force', type=int, default=200)
    args = parser.parse_args()

    set_gripper(width=args.width, force=args.force)