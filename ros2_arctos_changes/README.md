# Changes to ros2_arctos (base frame)

These are the files changed in `ros2_arctos` on 2026-12-21. They're copied here so they live on
this repo's GitHub; the `ros2_arctos` submodule still points at the unmodified upstream.

**What changed:** the base frame now has **+x toward X's motor**, and at X = 0 the arm lies along
+x. Before, X's motor pod was at +y and the arm at zero pointed along -y.

| File here | Goes to (in ros2_arctos) |
|---|---|
| `arctos_description/urdf/arctos.xacro` | same path |
| `arctos_description/urdf/base_xyz/arctos.xacro` | same path |
| `arctos_description/rviz/arctos_frame.rviz` | same path (new: RViz with large base_link axes) |
| `base-frame.patch` | the same change as one git patch |

In both xacros:
- the `base_link` visual and collision are turned -π/2 about z;
- the `X_joint` origin is turned +π/2;
- the base inertia is rotated to match.

The SRDFs need no change.

To apply it to a checkout of ros2_arctos (based on its `dev` branch, commit 228f6ae):

    cd ros2_arctos
    git am ../ros2_arctos_changes/base-frame.patch     # or copy the three files over

Then rebuild: `colcon build --packages-select arctos_description`.

`arm_safety.py`, `goto_xyz.py` and the RViz mirror in this repo assume this base frame.
