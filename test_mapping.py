#!/usr/bin/env python3
"""
Test script to send mapping commands to the LiDAR system
"""

import time
import json
import pyarrow as pa
from dora import Node


def send_mapping_start(node: Node):
    """Send mapping_start signal"""
    print("[Test] Sending mapping_start...")
    node.send_output("mapping_start", pa.array([1], type=pa.uint8()))


def send_mapping_stop(node: Node):
    """Send mapping_stop signal"""
    print("[Test] Sending mapping_stop...")
    node.send_output("mapping_stop", pa.array([1], type=pa.uint8()))


def send_scene_command(node: Node, action: str, **kwargs):
    """Send scene command"""
    command = {"action": action, **kwargs}
    print(f"[Test] Sending scene command: {command}")

    command_json = json.dumps(command).encode('utf-8')
    node.send_output(
        "scene_command",
        pa.array(list(command_json), type=pa.uint8())
    )


def main():
    """Main test sequence"""
    print("=== LiDAR Mapping Test ===")

    node = Node()

    # Wait for system to initialize
    print("[Test] Waiting 2 seconds for system initialization...")
    time.sleep(2)

    # Test sequence
    print("\n[Test] Starting mapping test sequence...")

    # 1. Start mapping
    send_scene_command(node, "mapping_start")
    send_mapping_start(node)

    # 2. Wait for accumulation (3 seconds + processing time)
    print("[Test] Waiting for point cloud accumulation (5 seconds)...")
    time.sleep(5)

    # 3. Check scene state
    send_scene_command(node, "get_state")

    # 4. Wait a bit
    time.sleep(2)

    # 5. Stop mapping
    send_scene_command(node, "mapping_stop")
    send_mapping_stop(node)

    print("\n[Test] Test sequence complete")

    # Keep running to receive responses
    for event in node:
        event_type = event["type"]

        if event_type == "INPUT":
            input_id = event["id"]

            if input_id == "command_result":
                try:
                    result_bytes = bytes(event["value"].to_pylist())
                    result = json.loads(result_bytes.decode('utf-8'))
                    print(f"[Test] Command result: {result}")
                except Exception as e:
                    print(f"[Test] Error parsing result: {e}")

            elif input_id == "scene_update":
                try:
                    update_bytes = bytes(event["value"].to_pylist())
                    update = json.loads(update_bytes.decode('utf-8'))
                    print(f"[Test] Scene update: version={update['version']}, "
                          f"mapping_state={update.get('mapping_state', 'unknown')}, "
                          f"objects={len(update['world_objects'])}")
                except Exception as e:
                    print(f"[Test] Error parsing update: {e}")

        elif event_type == "STOP":
            print("[Test] Stopping...")
            break


if __name__ == "__main__":
    main()
