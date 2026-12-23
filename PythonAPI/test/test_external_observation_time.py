#!/usr/bin/env python3
# This work is licensed under the terms of the MIT license.
"""Check an engine clock provider on an isolated, idle server.

Run directly against a primary with an independent physics clock. Physics must
hold while the client pauses its ticks in synchronous mode, and follow the wall
clock in asynchronous mode. No map-specific spawn is needed.
"""
import argparse
import math
import queue
import time

import carla


def verify(samples, period):
    if len(samples) < 6:
        raise AssertionError("too few scans")
    intervals = []
    for previous, current in zip(samples, samples[1:]):
        dt = current.timestamp - previous.timestamp
        intervals.append(dt)
        # A 1 Hz scan turns exactly dt revolutions, even across the stall.
        turns = (current.horizontal_angle - previous.horizontal_angle) / math.tau
        if dt <= 0 or abs(math.remainder(turns - dt, 1.0)) > 1e-5:
            raise AssertionError((current.frame, dt, turns))
    # The first interval depends on where the sensor joins the schedule.
    if any(abs(dt - period) > 1e-6 for dt in intervals[1:]):
        raise AssertionError(("physics did not hold during the pause", intervals))


def verify_real_time(world):
    settings = world.get_settings()
    settings.synchronous_mode = False
    settings.fixed_delta_seconds = None
    world.apply_settings(settings)
    time.sleep(0.5)
    ends = []
    for _ in range(2):
        ends.append((world.wait_for_tick().timestamp.elapsed_seconds, time.monotonic()))
        time.sleep(3)
    speed = (ends[1][0] - ends[0][0]) / (ends[1][1] - ends[0][1])
    if abs(speed - 1) > 0.02:
        raise AssertionError(("asynchronous mode is not real time", speed))
    print("real time", speed)


def verify_rejected(world):
    for delta in (None, 0.0501):
        settings = world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = delta
        try:
            world.apply_settings(settings)
        except RuntimeError:
            continue
        raise AssertionError(("accepted an unsupported step", delta))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=2000)
    args = parser.parse_args()
    client = carla.Client("127.0.0.1", args.port)
    client.set_timeout(60)
    world = client.get_world()
    previous = world.get_settings()
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = 0.05
    sensors = []
    try:
        world.apply_settings(settings)
        library = world.get_blueprint_library()
        for kind, period in (("ray_cast", 0.1), ("ray_cast_semantic", 0.15)):
            bp = library.find("sensor.lidar." + kind)
            bp.set_attribute("sensor_tick", str(period))
            bp.set_attribute("rotation_frequency", "1")
            bp.set_attribute("channels", "4")
            bp.set_attribute("points_per_second", "4000")
            sensor = world.spawn_actor(bp, carla.Transform(carla.Location(z=10)))
            received = queue.Queue()
            sensors.append((sensor, received, period))
            sensor.listen(received.put)
        stamps = {}
        for index in range(40):
            time.sleep(0.25 if index == 20 else 0.05)
            world.tick(60)
            stamp = world.get_snapshot().timestamp
            stamps[stamp.frame] = stamp.elapsed_seconds
        for sensor, received, period in sensors:
            sensor.stop()
            samples = []
            while not received.empty():
                sample = received.get_nowait()
                if sample.frame in stamps:
                    if abs(stamps[sample.frame] - sample.timestamp) > 1e-8:
                        raise AssertionError("scan timestamp differs from snapshot")
                    samples.append(sample)
            verify(samples, period)
            print(sensor.type_id, len(samples), "scans passed")
        verify_rejected(world)
        verify_real_time(world)
    finally:
        for sensor, *_ in sensors:
            sensor.destroy()
        world.apply_settings(previous)


if __name__ == "__main__":
    main()
