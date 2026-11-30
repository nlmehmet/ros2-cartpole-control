"""Bounded simulation-only integration smoke test for an installed Jazzy workspace."""
import argparse
import csv
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import rclpy
from std_msgs.msg import Float64, Float64MultiArray
from std_srvs.srv import Trigger


def wait_for(node, predicate, seconds, message):
    deadline = time.monotonic() + seconds
    while not predicate() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    if not predicate():
        raise AssertionError(message)


def smoke(kind, directory, capture=False):
    csv_path = directory / f"{kind}.csv"
    launch_log = directory / f"{kind}.log"
    with launch_log.open("w") as log:
        process = subprocess.Popen(
            ["ros2", "launch", "cartpole_ros", "cartpole.launch.py",
             f"controller:={kind}", f"log_file:={csv_path}"],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
        )
        node = None
        try:
            rclpy.init()
            node = rclpy.create_node("cartpole_integration_probe")
            states, forces = [], []
            node.create_subscription(Float64MultiArray, "/cartpole/state",
                                     lambda msg: states.append(tuple(msg.data)), 10)
            node.create_subscription(Float64, "/cartpole/force",
                                     lambda msg: forces.append(msg.data), 10)
            push = node.create_client(Trigger, "/cartpole/push")
            reset = node.create_client(Trigger, "/cartpole/reset")
            expected = {"cartpole_sim", "cartpole_controller", "cartpole_logger"}
            wait_for(node, lambda: expected <= set(node.get_node_names()),
                     15, "Launch nodes not discovered")
            wait_for(node, lambda: len(states) >= 5 and len(forces) >= 5,
                     10, "State/force messages missing")
            for client in (push, reset):
                wait_for(node, client.service_is_ready, 5, "Service not available")
                future = client.call_async(Trigger.Request())
                wait_for(node, future.done, 5, "Service response timeout")
                assert future.result().success
            previous = len(states)
            wait_for(node, lambda: len(states) >= previous + 5, 5, "No state after reset")
            if capture:
                deadline = time.monotonic() + 3.0
                while time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=0.05)
            assert all(len(s) == 4 and all(math.isfinite(v) for v in s) for s in states)
            assert all(math.isfinite(u) and abs(u) <= 30.0 + 1e-9 for u in forces)
            assert any(abs(u) > 1e-6 for u in forces), "No nonzero control output"
        finally:
            if node is not None:
                node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
                    raise AssertionError("Launch did not shut down cleanly")
    assert process.returncode in (0, 130, -signal.SIGINT), launch_log.read_text()[-3000:]
    with csv_path.open() as stream:
        reader = csv.reader(stream)
        assert next(reader) == ["t", "x", "x_dot", "theta", "theta_dot", "force"]
        rows = list(reader)
    assert len(rows) >= 5, "CSV rows missing"
    assert all(len(row) == 6 and all(math.isfinite(float(v)) for v in row) for row in rows)
    print(f"ROS_LAUNCH_OK {kind} states={len(states)} forces={len(forces)} csv_rows={len(rows)}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--evidence-dir", type=Path)
    args = parser.parse_args()
    def run(directory):
        for controller in ("lqr", "pid"):
            try:
                smoke(controller, directory, capture=args.evidence_dir is not None)
            except Exception:
                log = directory / f"{controller}.log"
                if log.exists():
                    print(log.read_text()[-5000:])
                raise

    if args.evidence_dir is None:
        with tempfile.TemporaryDirectory(prefix="cartpole-ros-") as temporary:
            run(Path(temporary))
    else:
        args.evidence_dir.mkdir(parents=True, exist_ok=False)
        run(args.evidence_dir)
