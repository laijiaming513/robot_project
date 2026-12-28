"""Run the Robot Gateway and Task Manager on K1."""

import argparse
import asyncio

import rclpy
from rclpy.signals import SignalHandlerOptions

from robot_gateway import RobotGateway
from task_manager import DEFAULT_LINEAR_SPEED_MPS, LINEAR_LIMIT_MPS, SOCKET, TaskManager


async def spin_ros(gateway):
    clock = asyncio.get_running_loop().time
    while rclpy.ok():
        # Drain a bounded batch so radar and TF callbacks keep up during navigation.
        deadline = clock() + 0.010
        for _ in range(4):
            rclpy.spin_once(gateway, timeout_sec=0)
            if clock() >= deadline:
                break
        await asyncio.sleep(0.01)


async def serve(gateway, linear_speed):
    manager = TaskManager(gateway, linear_speed)
    spin = asyncio.create_task(spin_ros(gateway))
    try:
        async with await asyncio.start_unix_server(manager.handle_request, path=SOCKET, limit=8192):
            gateway.get_logger().info(f"底盘服务已启动，语音移动速度上限 {manager.linear_speed:.2f} m/s")
            await asyncio.shield(spin)
    finally:
        try:
            await manager.close()
        finally:
            spin.cancel()
            await asyncio.gather(spin, return_exceptions=True)


def main():
    parser = argparse.ArgumentParser(description="K1 底盘查询、停车和语音移动服务")
    parser.add_argument("--linear-speed", type=float, default=DEFAULT_LINEAR_SPEED_MPS,
                        help=f"语音移动速度，单位 m/s（硬上限 {LINEAR_LIMIT_MPS:g}）")
    args = parser.parse_args()
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    gateway = RobotGateway()
    try:
        asyncio.run(serve(gateway, args.linear_speed))
    except KeyboardInterrupt:
        return
    finally:
        gateway.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
