#!/usr/bin/env python3
"""
slam_process.py - SLAM background process.

This module contains the function that runs in a dedicated child process to
perform SLAM.  Running SLAM in a separate process gives it its own Python GIL,
so heavy LIDAR reading and map-building never stalls the terminal UI.

The process reads LIDAR scans, resamples them into fixed-size angle bins, and
feeds them into BreezySLAM's RMHC_SLAM algorithm.  The resulting robot pose
and occupancy map are written into a ProcessSharedState object that the UI
process can read at any time.

Scan resampling
---------------
The RPLidar reports measurements at irregular angles.  BreezySLAM expects a
fixed array of SCAN_SIZE evenly-spaced readings.  The resampling step bins raw
readings by their rounded angle (0-359 degrees) and averages any multiple
readings that fall in the same bin.  Bins with no readings are filled with
MAX_DISTANCE_MM (treated as "no obstacle detected").
"""

from __future__ import annotations

import os
import sys
import time
from typing import Optional

from settings import (
    SCAN_SIZE, SCAN_RATE_HZ, DETECTION_ANGLE, MAX_DISTANCE_MM,
    MAP_SIZE_PIXELS, MAP_SIZE_METERS, HOLE_WIDTH_MM, MAP_QUALITY,
    LIDAR_OFFSET_DEG, MIN_VALID_POINTS, INITIAL_ROUNDS_SKIP,
    MAP_UPDATE_INTERVAL,
    ROBOT_MM_S_PER_UNIT, ROBOT_DEG_S_PER_UNIT, MOTION_STATE_FILE,
)
from shared_state import ProcessSharedState


def _read_motion_state() -> tuple[str, int]:
    """Read the current motion state written by pi_sensor.py.

    Returns (state, speed) where state is one of:
      'forward', 'backward', 'left', 'right', 'stop'
    and speed is the motor speed (0-255) at the time the command was issued.
    Returns ('stop', 170) if the file does not exist or cannot be parsed.
    """
    try:
        with open(MOTION_STATE_FILE, 'r') as f:
            parts = f.read().strip().split()
        return parts[0], int(parts[1])
    except Exception:
        return 'stop', 170


def _pose_change(motion_state: str, speed: int, dt: float) -> tuple[float, float, float]:
    """Compute (dxy_mm, dtheta_deg, dt) scaled by current motor speed."""
    fwd_mm_s  = ROBOT_MM_S_PER_UNIT  * speed
    turn_deg_s = ROBOT_DEG_S_PER_UNIT * speed
    if motion_state == 'forward':
        return fwd_mm_s * dt, 0.0, dt
    if motion_state == 'backward':
        return -fwd_mm_s * dt, 0.0, dt
    if motion_state == 'left':
        return 0.0, turn_deg_s * dt, dt
    if motion_state == 'right':
        return 0.0, -turn_deg_s * dt, dt
    return 0.0, 0.0, dt


# Pre-compute the angle array once so we do not recreate it every scan.
# _SCAN_ANGLES[i] is the angle (degrees) of bin i as seen by BreezySLAM.
# No offset is applied here; the offset is applied during resampling instead,
# so that bin i's distance always corresponds to _SCAN_ANGLES[i].
_SCAN_ANGLES: list[float] = [
    float(i * DETECTION_ANGLE / SCAN_SIZE)
    for i in range(SCAN_SIZE)
]


def _resample_scan(
    raw_angles: list[float],
    raw_distances: list[float],
) -> tuple[list[int], int]:
    """Resample raw LIDAR readings into SCAN_SIZE equal-angle bins.

    The RPLidar reports angles in clockwise order (0 = forward, increasing
    clockwise when viewed from above).  BreezySLAM expects counter-clockwise
    angles (0 = forward, increasing CCW).  We negate the raw angle to convert
    from CW to CCW before applying LIDAR_OFFSET_DEG.

    Parameters
    ----------
    raw_angles    : angle for each raw measurement, in degrees (CW, RPLidar)
    raw_distances : distance for each raw measurement, in mm

    Returns
    -------
    scan_distances : list of SCAN_SIZE integer distances (mm)
    valid          : number of bins that contained at least one non-zero reading
                     below MAX_DISTANCE_MM (used to decide scan quality)
    """
    bin_sums = [0.0] * SCAN_SIZE
    bin_counts = [0] * SCAN_SIZE

    for angle, dist in zip(raw_angles, raw_distances):
        if dist <= 0:
            continue
        # Negate to convert from RPLidar CW to BreezySLAM CCW convention,
        # then apply the mounting offset.
        ccw_angle = -angle + LIDAR_OFFSET_DEG
        bin_idx = int(round(ccw_angle)) % SCAN_SIZE
        bin_sums[bin_idx] += dist
        bin_counts[bin_idx] += 1

    scan_distances: list[int] = []
    valid = 0
    for i in range(SCAN_SIZE):
        if bin_counts[i] > 0:
            avg = bin_sums[i] / bin_counts[i]
            if avg >= MAX_DISTANCE_MM:
                scan_distances.append(MAX_DISTANCE_MM)
            else:
                scan_distances.append(int(avg))
                valid += 1
        else:
            # No reading in this bin: treat it as maximum range (no obstacle).
            scan_distances.append(MAX_DISTANCE_MM)

    return scan_distances, valid


def run_slam_process(pss: ProcessSharedState) -> None:
    """Entry point for the SLAM child process.

    Connects to the LIDAR, initialises BreezySLAM, then loops:
      1. Read one full 360-degree LIDAR scan.
      2. Resample it into SCAN_SIZE equal-angle bins.
      3. Feed the resampled scan to RMHC_SLAM.update().
      4. Read back the updated pose and (at a throttled rate) the map.
      5. Write both into pss so the UI can pick them up.

    The loop exits when pss.stop_event is set (by the UI on quit).

    Parameters
    ----------
    pss : ProcessSharedState instance created by the UI process.
          Must be passed as an argument (not captured in a closure) so that
          multiprocessing can transfer the handles to the child process.
    """
    # Import BreezySLAM here so import errors are reported cleanly.
    try:
        from breezyslam.algorithms import RMHC_SLAM
        from breezyslam.sensors import Laser
    except ImportError:
        pss.set_error('BreezySLAM not installed. Run: bash install_slam.sh')
        pss.stopped.value = True
        return

    # Import the LIDAR driver from the same directory.
    try:
        this_dir = os.path.dirname(os.path.abspath(__file__))
        if this_dir not in sys.path:
            sys.path.insert(0, this_dir)
        import lidar as lidar_driver
    except ImportError:
        pss.set_error('lidar.py not found in the slam/ directory')
        pss.stopped.value = True
        return

    # Connect to the LIDAR.
    lidar = lidar_driver.connect()
    if lidar is None:
        from settings import LIDAR_PORT
        pss.set_error(f'Could not connect to LIDAR on {LIDAR_PORT}')
        pss.stopped.value = True
        return

    scan_mode = lidar_driver.get_scan_mode(lidar)

    # Initialise SLAM.
    # Laser() describes the sensor: (num_bins, scan_rate_hz, fov_deg, max_dist_mm)
    # RMHC_SLAM uses random-mutation hill climbing to find the best pose update.
    laser = Laser(SCAN_SIZE, SCAN_RATE_HZ, DETECTION_ANGLE, MAX_DISTANCE_MM)
    slam = RMHC_SLAM(
        laser,
        MAP_SIZE_PIXELS,
        MAP_SIZE_METERS,
        hole_width_mm=HOLE_WIDTH_MM,
        map_quality=MAP_QUALITY,
    )
    mapbytes = bytearray(MAP_SIZE_PIXELS * MAP_SIZE_PIXELS)

    pss.set_status(f'connected (mode {scan_mode})')
    pss.connected.value = True

    # Keep the previous good scan so we can reuse it when a scan has too few
    # valid points (e.g. the robot is facing a large open area).
    previous_distances: Optional[list[int]] = None
    round_num = 0
    last_map_update = time.monotonic()
    last_pose_time = time.time()

    try:
        for raw_angles, raw_distances in lidar_driver.scan_rounds(lidar, scan_mode):
            if pss.stop_event.is_set():
                break

            round_num += 1
            pss.rounds_seen.value = round_num

            # Skip the first few scans while the motor reaches full speed.
            if round_num <= INITIAL_ROUNDS_SKIP:
                pss.valid_points.value = 0
                pss.set_status(f'warming up {round_num}/{INITIAL_ROUNDS_SKIP}')
                continue

            # Honour pause requests from the UI.
            if pss.paused.value:
                pss.set_status('paused')
                continue

            # Resample raw measurements into fixed-size angle bins.
            scan_distances, valid = _resample_scan(raw_angles, raw_distances)
            pss.valid_points.value = valid

            # Compute dead-reckoning pose change since the last slam update.
            now_wall = time.time()
            dt = now_wall - last_pose_time
            last_pose_time = now_wall
            motion_state, motion_speed = _read_motion_state()
            pc = _pose_change(motion_state, motion_speed, dt)

            # Choose which scan to feed SLAM.
            if valid >= MIN_VALID_POINTS:
                # Enough fresh data: do a full SLAM update.
                slam.update(scan_distances, pose_change=pc,
                            scan_angles_degrees=_SCAN_ANGLES)
                previous_distances = list(scan_distances)
                note = f'live ({valid} pts) [{motion_state}]'
            elif previous_distances is not None:
                # Too few fresh readings: reuse the last good scan to keep
                # the pose estimate from drifting.
                slam.update(previous_distances, pose_change=pc,
                            scan_angles_degrees=_SCAN_ANGLES)
                note = f'reusing previous ({valid} pts) [{motion_state}]'
            else:
                # No previous scan available yet; wait for a better scan.
                pss.set_status(f'waiting ({valid} pts)')
                continue

            # Read the updated robot pose.
            x_mm, y_mm, theta_deg = slam.getpos()
            pss.x_mm.value = x_mm
            pss.y_mm.value = y_mm
            pss.theta_deg.value = theta_deg
            pss.pose_version.value += 1

            # Copy the updated map into shared memory at a throttled rate.
            # Copying 1 MB on every scan would be expensive; once per second
            # is enough for the UI to appear responsive.
            now = time.monotonic()
            if now - last_map_update >= MAP_UPDATE_INTERVAL:
                slam.getmap(mapbytes)
                pss.shm.buf[:len(mapbytes)] = bytes(mapbytes)
                pss.map_version.value += 1
                last_map_update = now

            pss.set_status(note)

    except Exception as exc:
        pss.set_error(f'SLAM process error: {exc}')
    finally:
        try:
            lidar_driver.disconnect(lidar)
        except Exception:
            pass
        pss.connected.value = False
        pss.stopped.value = True
