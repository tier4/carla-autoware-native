"""Verify the bundled TGL rig on a dedicated local server with a physics vehicle."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import socket
import threading
import time

import carla


PORTS = (22321, 22322, 22323, 22324, 22376, 22377, 22378, 22379)


def receive(port, ready, stop):
    """Count raw UDP packets, gaps and first-block reflectivity on one port."""
    size, stride, seq = (861, 3, 831) if port < 22376 else (1127, 4, 1087)
    count = peak = gaps = 0
    last = None
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8 << 20)
        sock.bind(("127.0.0.1", port))
        sock.settimeout(0.3)
        ready.set()
        while not stop.is_set():
            try:
                packet = sock.recv(2048)
            except socket.timeout:
                continue
            if len(packet) != size or packet[:2] != b"\xee\xff":
                raise ValueError(f"Invalid packet on {port}")
            sequence = int.from_bytes(packet[seq:seq + 4], "little")
            if last is not None and sequence != (last + 1) % (1 << 32):
                gaps += 1
            last = sequence
            count += 1
            block_peak = max(packet[16:16 + 128 * stride:stride])
            peak = max(peak, block_peak)
    return count, gaps, peak


def main():
    """Connect to a local CARLA server and exercise the eight-head rig."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--vehicle-id", type=int, required=True)
    parser.add_argument("--reflectivity", action="store_true")
    args = parser.parse_args()
    client = carla.Client("127.0.0.1", args.port)
    client.set_timeout(45)
    world = client.get_world()
    vehicle = world.get_actor(args.vehicle_id)
    if not isinstance(vehicle, carla.Vehicle):
        parser.error("Supply an existing physics-enabled vehicle ID")
    if world.get_actors().filter("sensor.lidar.rgl"):
        parser.error("Remove other rig actors before starting this test")

    results = run_rig(world, vehicle)
    failed = []
    for port, result in results.items():
        count, gaps, peak = result.result()
        print(f"{port} packets={count} gaps={gaps} max_reflectivity={peak}")
        if count < 500 or gaps or bool(peak) != args.reflectivity:
            failed.append(port)
    if failed:
        raise SystemExit(f"Unexpected streams on {failed}")


def run_rig(world, vehicle):
    """Start the receivers before spawning and always restore the world settings."""
    original = world.get_settings()
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = 0.025
    settings.substepping = True
    settings.max_substeps = 100
    settings.max_substep_delta_time = 0.00025001
    stop = threading.Event()
    with ThreadPoolExecutor(max_workers=len(PORTS)) as pool:
        results = {}
        try:
            for port in PORTS:
                ready = threading.Event()
                results[port] = pool.submit(receive, port, ready, stop)
                if not ready.wait(3):
                    raise RuntimeError(f"Could not bind UDP port {port}")
            world.apply_settings(settings)
            bp = world.get_blueprint_library().find("sensor.lidar.rgl")
            bp.set_attribute("sensor_tick", "0.0")
            rig = world.spawn_actor(bp, carla.Transform(), attach_to=vehicle)
            try:
                for _ in range(45):
                    world.tick(30)
                    time.sleep(0.025)
            finally:
                rig.destroy()
            time.sleep(0.25)
        finally:
            stop.set()
            world.apply_settings(original)
    return results


if __name__ == "__main__":
    main()
