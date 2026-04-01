"""Generate a 3D-printable turntable STL with angle markings.

Turntable specs:
- 150mm diameter platform
- 10mm thick base
- 24 angle markings (every 15 degrees) with numbers at 0/90/180/270
- Center alignment cross
- Bearing hole in center (8mm for 608 bearing)
"""

import numpy as np
import trimesh

def create_turntable():
    # Platform - main cylinder
    platform = trimesh.creation.cylinder(radius=75, height=10, sections=128)
    platform.apply_translation([0, 0, 5])  # Move up so bottom is at z=0

    # Center hole for bearing (608 bearing = 22mm OD, 8mm ID)
    bearing_hole = trimesh.creation.cylinder(radius=11, height=12, sections=64)
    bearing_hole.apply_translation([0, 0, 5])

    # Subtract bearing hole
    result = platform.difference(bearing_hole)

    # Add bearing seat ring (lip)
    bearing_seat = trimesh.creation.cylinder(radius=13, height=2, sections=64)
    bearing_seat_inner = trimesh.creation.cylinder(radius=11, height=2.5, sections=64)
    bearing_seat.apply_translation([0, 0, 1])
    bearing_seat_inner.apply_translation([0, 0, 1])
    bearing_ring = bearing_seat.difference(bearing_seat_inner)
    result = result.union(bearing_ring)

    # Add tick marks on the top surface (as small raised bumps)
    for i in range(24):
        angle_deg = i * 15
        angle_rad = np.radians(angle_deg)

        # Tick mark dimensions
        if angle_deg % 90 == 0:
            tick_len = 12
            tick_width = 1.5
            tick_height = 1.0
        elif angle_deg % 45 == 0:
            tick_len = 8
            tick_width = 1.0
            tick_height = 0.8
        else:
            tick_len = 5
            tick_width = 0.8
            tick_height = 0.6

        # Create tick as a box
        tick = trimesh.creation.box([tick_width, tick_len, tick_height])

        # Position tick at edge of platform
        r = 75 - tick_len / 2 - 2
        tx = r * np.cos(angle_rad)
        ty = r * np.sin(angle_rad)

        tick.apply_translation([0, 0, tick_height / 2])
        # Rotate tick to align with radial direction
        rot = trimesh.transformations.rotation_matrix(angle_rad, [0, 0, 1])
        tick.apply_transform(rot)
        tick.apply_translation([tx, ty, 10])

        result = result.union(tick)

    # Center alignment cross
    cross_h = trimesh.creation.box([30, 1, 0.5])
    cross_v = trimesh.creation.box([1, 30, 0.5])
    cross_h.apply_translation([0, 0, 10.25])
    cross_v.apply_translation([0, 0, 10.25])
    result = result.union(cross_h)
    result = result.union(cross_v)

    # Add arrow at 0-degree position (front indicator)
    arrow_body = trimesh.creation.box([2, 8, 1.2])
    arrow_body.apply_translation([0, 75 - 4 - 14, 10.6])

    arrow_head = trimesh.creation.cone(radius=4, height=5, sections=3)
    rot90 = trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0])
    arrow_head.apply_transform(rot90)
    arrow_head.apply_translation([0, 75 - 14, 10.6])

    result = result.union(arrow_body)
    result = result.union(arrow_head)

    return result


def create_base():
    """Create a stationary base that holds the bearing."""
    # Base plate
    base = trimesh.creation.cylinder(radius=85, height=5, sections=128)
    base.apply_translation([0, 0, 2.5])

    # Bearing post (center post that holds the bearing)
    post = trimesh.creation.cylinder(radius=11, height=8, sections=64)
    post.apply_translation([0, 0, 4])

    # Inner hole for the bearing's inner race
    inner_hole = trimesh.creation.cylinder(radius=4, height=15, sections=64)
    inner_hole.apply_translation([0, 0, 4])

    result = base.union(post)
    result = result.difference(inner_hole)

    # Anti-slip feet
    for i in range(4):
        angle = np.radians(i * 90 + 45)
        foot = trimesh.creation.cylinder(radius=5, height=2, sections=32)
        foot.apply_translation([70 * np.cos(angle), 70 * np.sin(angle), -1])
        result = result.union(foot)

    # Fixed arrow/pointer for reading angle
    pointer = trimesh.creation.box([2, 15, 2])
    pointer.apply_translation([0, 78, 6])
    result = result.union(pointer)

    return result


if __name__ == "__main__":
    import os
    out_dir = os.path.dirname(os.path.abspath(__file__))

    print("Generating turntable platform...")
    turntable = create_turntable()
    turntable_path = os.path.join(out_dir, "turntable_platform.stl")
    turntable.export(turntable_path)
    print(f"  Saved: {turntable_path}")
    print(f"  Size: {turntable.bounding_box.extents} mm")

    print("Generating base...")
    base = create_base()
    base_path = os.path.join(out_dir, "turntable_base.stl")
    base.export(base_path)
    print(f"  Saved: {base_path}")
    print(f"  Size: {base.bounding_box.extents} mm")

    print("\nDone! Print both parts:")
    print("  - turntable_platform.stl (top rotating plate)")
    print("  - turntable_base.stl (bottom stationary base)")
    print("  - You also need a 608 bearing (22mm OD, 8mm ID, 7mm thick)")
    print("  - Use an M8 bolt through the center to hold everything together")
