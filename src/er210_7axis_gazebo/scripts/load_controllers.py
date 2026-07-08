#!/usr/bin/env python3
"""Load controllers via direct service calls to controller_manager."""
import sys
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor

from controller_manager_msgs.srv import (
    ConfigureController,
    ListControllers,
    LoadController,
    SwitchController,
)


def spin_until_future_complete(node, future, timeout_sec=10.0):
    """Spin until future completes, using spin_once polling (like spawn_entity.py)."""
    start = time.time()
    while time.time() - start < timeout_sec:
        rclpy.spin_once(node, timeout_sec=0.05)
        if future.done():
            return future.result()
    return None


def main():
    rclpy.init()

    controller_names = sys.argv[1:] if len(sys.argv) > 1 else []
    if not controller_names:
        print("Usage: load_controllers.py <controller_name> [controller_name ...]")
        sys.exit(1)

    node = rclpy.create_node("load_controllers_node")

    for name in controller_names:
        # --- Load controller ---
        load_srv_name = "/controller_manager/load_controller"
        load_cli = node.create_client(LoadController, load_srv_name)

        node.get_logger().info(f"Waiting for service {load_srv_name}...")
        if not load_cli.wait_for_service(timeout_sec=30.0):
            node.get_logger().error(f"Service {load_srv_name} not available")
            sys.exit(1)

        # Check if already loaded
        list_srv_name = "/controller_manager/list_controllers"
        list_cli = node.create_client(ListControllers, list_srv_name)
        already_loaded = False
        if list_cli.wait_for_service(timeout_sec=5.0):
            list_req = ListControllers.Request()
            list_future = list_cli.call_async(list_req)
            result = spin_until_future_complete(node, list_future, timeout_sec=10.0)
            if result is not None:
                loaded = [c.name for c in result.controller]
                if name in loaded:
                    node.get_logger().info(f"Controller '{name}' already loaded")
                    already_loaded = True

        if not already_loaded:
            load_req = LoadController.Request()
            load_req.name = name
            node.get_logger().info(f"Loading controller '{name}'...")
            load_future = load_cli.call_async(load_req)
            result = spin_until_future_complete(node, load_future, timeout_sec=10.0)

            if result is None:
                # Check if it loaded despite the timeout
                list_future2 = list_cli.call_async(ListControllers.Request())
                result2 = spin_until_future_complete(node, list_future2, timeout_sec=5.0)
                if result2 is not None:
                    loaded_names = [c.name for c in result2.controller]
                    if name in loaded_names:
                        node.get_logger().info(f"Controller '{name}' loaded (detected via list)")
                    else:
                        node.get_logger().error(f"Failed to load controller '{name}'")
                        sys.exit(1)
                else:
                    node.get_logger().error(f"Failed to load controller '{name}' (no response)")
                    sys.exit(1)
            elif not result.ok:
                node.get_logger().error(f"Failed to load controller '{name}': not ok")
                sys.exit(1)
            else:
                node.get_logger().info(f"Loaded controller '{name}'")

        # --- Configure controller ---
        conf_srv_name = "/controller_manager/configure_controller"
        conf_cli = node.create_client(ConfigureController, conf_srv_name)
        if not conf_cli.wait_for_service(timeout_sec=10.0):
            node.get_logger().error(f"Service {conf_srv_name} not available")
            sys.exit(1)

        conf_req = ConfigureController.Request()
        conf_req.name = name
        node.get_logger().info(f"Configuring controller '{name}'...")
        conf_future = conf_cli.call_async(conf_req)
        result = spin_until_future_complete(node, conf_future, timeout_sec=10.0)
        if result is None:
            node.get_logger().error(f"Failed to configure controller '{name}' (no response)")
            sys.exit(1)
        elif not result.ok:
            node.get_logger().error(f"Failed to configure controller '{name}': not ok")
            sys.exit(1)
        node.get_logger().info(f"Configured controller '{name}'")

        # --- Activate controller ---
        switch_srv_name = "/controller_manager/switch_controller"
        switch_cli = node.create_client(SwitchController, switch_srv_name)
        if not switch_cli.wait_for_service(timeout_sec=10.0):
            node.get_logger().error(f"Service {switch_srv_name} not available")
            sys.exit(1)

        switch_req = SwitchController.Request()
        switch_req.activate_controllers = [name]
        switch_req.strictness = SwitchController.Request.BEST_EFFORT
        node.get_logger().info(f"Activating controller '{name}'...")
        switch_future = switch_cli.call_async(switch_req)
        result = spin_until_future_complete(node, switch_future, timeout_sec=10.0)
        if result is None:
            node.get_logger().error(f"Failed to activate controller '{name}' (no response)")
            sys.exit(1)
        elif not result.ok:
            node.get_logger().error(f"Failed to activate controller '{name}': not ok")
            sys.exit(1)
        node.get_logger().info(f"Activated controller '{name}'")

    node.get_logger().info("All controllers loaded successfully")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
