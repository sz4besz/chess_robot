import argparse
from onrobot_rg_control.remote_gripper import RemoteGripper, init, shutdown

def set_gripper(width: int, force: int = 200) -> None:
    init()
    gripper = RemoteGripper(gripper='rg2ft')

    try:
        if not gripper.wait_for_connection():
            raise RuntimeError('The gripper TCP node is not running')

        if gripper.wait_until_idle() is None:
            raise TimeoutError('Timed out waiting for the gripper to become idle')

        gripper.set(width=width, force=force)

        status = gripper.wait_for_width(width)
        if status is None:
            last_status = gripper.get_status(timeout=0.0)
            if last_status is None:
                raise TimeoutError(
                    f'No gripper status received after requesting width {width}')
            raise TimeoutError(
                f'Gripper did not reach width {width}; '
                f'last width={last_status.grip_width}, busy={last_status.busy}')

        print(f'width={status.grip_width}, busy={status.busy}')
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