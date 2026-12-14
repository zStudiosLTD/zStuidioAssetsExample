---
name: zstudio-kinematic-animation
description: >-
  Guide and toolchain for animating multi-part characters in zStudio with forward kinematics (FK),
  bone locking, continuous rotational unwrapping, native easing, and safe MCP tool batching.
  Use when creating or modifying character animations, walk cycles, jumps, flips, or multi-joint rigs in zStudio.
---

# zStudio Kinematic Character Animation & Workflow Optimization

This skill provides the end-to-end mathematical model, tool execution rules, and optimization runbook for creating smooth, multi-part character animations in zStudio without joint detachment or playhead stomping.

## 1. Core Principles: Kinematic Chains & Bone Locking

zStudio elements inside a container are siblings on a flat coordinate plane. To create realistic character animations (e.g. limbs rotating about joints), each child element must follow forward kinematics (FK):

### Kinematic Hierarchy
```text
Root / Body
 ├── Pelvis
 │    ├── Right Leg Top (hip pivot)
 │    │    └── Right Leg Btm (knee pivot)
 │    │         └── Right Foot (ankle pivot)
 │    └── Left Leg Top (hip pivot)
 │         └── Left Leg Btm (knee pivot)
 │              └── Left Foot (ankle pivot)
 ├── Head (neck pivot)
 ├── Right Arm Top (shoulder pivot)
 │    └── Right Arm Btm (elbow pivot)
 │         └── Right Hand (wrist pivot)
 └── Left Arm Top (shoulder pivot)
      └── Left Arm Btm (elbow pivot)
           └── Left Hand (wrist pivot)
```

### Forward Kinematics Formulation
For a parent segment with world position $(x_p, y_p)$ and world rotation $\theta_p$, connected to a child segment at local offset $(dx, dy)$ from the parent's pivot:
$$\begin{aligned}
x_{joint} &= x_p + dx \cos(\theta_p) - dy \sin(\theta_p) \\
y_{joint} &= y_p + dx \sin(\theta_p) + dy \cos(\theta_p)
\end{aligned}$$

The child segment's pivot is locked to $(x_{joint}, y_{joint})$. The child's world rotation $\theta_c$ is:
$$\theta_c = \theta_p + \Delta\theta_{local}$$

*(Note: If the source PNG has a baked rotation angle, ensure initial relative offsets are calibrated against Frame 0).*

---

## 2. Continuous Angular Unwrapping (Preventing 360° Flips)

When animating multi-revolution rotations (such as flips, rolls, or spins):
* **Do NOT wrap angles to $[-\pi, \pi]$ or $[0, 2\pi]$**: The tween engine interpolates linearly or with easing between keyframe numbers. Wrapping from $-3.14\text{ rad}$ to $+3.14\text{ rad}$ triggers an instant reverse spin.
* **Unwrap monotonically**:
  $$\text{Frame 0}: 0.0\text{ rad} \longrightarrow \text{Frame 50}: -\pi\text{ rad} \longrightarrow \text{Frame 96}: -2\pi\text{ rad} \ (-6.2832\text{ rad})$$
* For child limbs, their global rotation is $\theta_{body} + \Delta\theta_{local}$, preserving continuous rotation across the maneuver.

---

## 3. Safe zStudio MCP Tool Execution Pattern

Antigravity executes batched tool calls within a single turn concurrently (`asyncio.gather`). This introduces critical timing hazards in zStudio:

> [!CAUTION]
> **Never batch `set_frame` with `set_transform` or `set_keyframe` in the same turn!**
> If `set_frame(F)` runs concurrently with `set_transform`, zStudio moves the playhead and immediately evaluates the canvas to the interpolated timeline state, overwriting and stomping any transforms applied in that same turn.

### The Reliable 3-Turn Sequence
For each keyframe $F$:
1. **Turn A (Position Playhead)**:
   ```json
   call_mcp_tool("zstudio", "set_frame", {"frame": F})
   ```
2. **Turn B (Set Transforms)**:
   Batch `set_transform` for all elements at frame $F$.
3. **Turn C (Record Keyframes & Easing)**:
   Batch `set_keyframe` for all elements at frame $F$, and set easing via `set_easing`.

---

## 4. Native Easing Curves in zStudio

zStudio supports native easing curves via `set_easing(name, frame, easing)`:
* `easeInOut`: Smooth acceleration and deceleration (ideal for anticipation, push-off, apex floating, and landing absorption).
* `easeIn`: Accelerates into the next keyframe.
* `easeOut`: Decelerates smoothly into the target keyframe.
* `linear`: Constant angular/linear velocity (ideal for continuous cycle loops and connecting anchors).
* `none`: Step interpolation (instant snap).

---

## 5. Cost & Token Optimization: Offline Trajectory Generation

Creating an animation with 15 elements across 12 keyframes via interactive trial-and-error can consume 30–50 turns (>200k tokens).

### 10x Token Reduction Workflow
1. **Extract Initial Joint Offsets from Frame 0**:
   Read `placements.json` once to obtain baseline coordinates and pivot points.
2. **Run Kinematics Solver Script**:
   Generate all keyframe poses offline using a Python script (see [solve_kinematics.py](./scripts/solve_kinematics.py)). Verify joint detachment ($< 0.02\text{ px}$) before touching zStudio.
3. **Direct Placement Injection**:
   Either inject the calculated `animTracks` directly into `placements.json` and call `load_scene`, or execute the pre-calculated coordinates in batched 3-turn passes.
4. **Save & Test**:
   Call `save_scene` and `test_scene` to verify in the zStudio visual player.
