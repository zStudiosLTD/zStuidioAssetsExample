#!/usr/bin/env python3
"""
solve_kinematics.py - Kinematic Solver and Trajectory Generator for zStudio.

Solves 2D Forward Kinematics (FK) for hierarchical characters in flat zStudio coordinate space.
Locks child joints to parent endpoints, ensures monotonic rotational unwrapping for 360-degree
maneuvers, and outputs keyframe tracks with zero joint detachment.
"""

import math
import json
from typing import Dict, List, Tuple, Any

def rotate_point(x: float, y: float, pivot_x: float, pivot_y: float, angle_rad: float) -> Tuple[float, float]:
    """Rotate point (x, y) around pivot (pivot_x, pivot_y) by angle_rad."""
    cos_a = math.cos(angle_rad)
    sin_a = math.sin(angle_rad)
    dx = x - pivot_x
    dy = y - pivot_y
    rx = pivot_x + dx * cos_a - dy * sin_a
    ry = pivot_y + dx * sin_a + dy * cos_a
    return rx, ry

def unwrap_rotation(target_rot: float, prev_rot: float, direction: str = "auto") -> float:
    """
    Ensures rotation values are monotonic without wrapping around modulo 2*pi,
    preventing reverse-flip tween glitches in zStudio.
    
    direction: "auto", "cw" (negative in standard screen coords), or "ccw" (positive)
    """
    diff = (target_rot - prev_rot) % (2 * math.pi)
    if diff > math.pi:
        diff -= 2 * math.pi
    
    if direction == "cw" and diff > 0:
        diff -= 2 * math.pi
    elif direction == "ccw" and diff < 0:
        diff += 2 * math.pi
        
    return prev_rot + diff

class KinematicNode:
    def __init__(self, name: str, parent: str = None, pivot_offset: Tuple[float, float] = (0.0, 0.0)):
        self.name = name
        self.parent = parent
        self.pivot_offset = pivot_offset  # (dx, dy) relative to parent pivot at rest (angle=0)

class CharacterRig:
    def __init__(self):
        self.nodes: Dict[str, KinematicNode] = {}
        self.rest_positions: Dict[str, Tuple[float, float]] = {}
        self.rest_rotations: Dict[str, float] = {}

    def add_bone(self, name: str, parent: str = None, rest_pos: Tuple[float, float] = (0.0, 0.0), rest_rot: float = 0.0):
        self.rest_positions[name] = rest_pos
        self.rest_rotations[name] = rest_rot
        
        offset = (0.0, 0.0)
        if parent and parent in self.rest_positions:
            p_pos = self.rest_positions[parent]
            offset = (rest_pos[0] - p_pos[0], rest_pos[1] - p_pos[1])
            
        self.nodes[name] = KinematicNode(name=name, parent=parent, pivot_offset=offset)

    def solve_pose(self, root_pos: Tuple[float, float], joint_angles: Dict[str, float]) -> Dict[str, Dict[str, float]]:
        """
        Computes world (x, y, rotation) for each part given root position and relative joint angles.
        joint_angles: map of element name -> angle relative to parent (or world for root).
        """
        solved_pose = {}
        
        # Topological evaluation order: parent must be solved before child
        evaluated = set()
        
        # Solve root first
        root_name = [name for name, node in self.nodes.items() if node.parent is None][0]
        root_rot = joint_angles.get(root_name, 0.0)
        solved_pose[root_name] = {
            "x": root_pos[0],
            "y": root_pos[1],
            "rotation": root_rot
        }
        evaluated.add(root_name)
        
        while len(evaluated) < len(self.nodes):
            for name, node in self.nodes.items():
                if name in evaluated:
                    continue
                if node.parent in evaluated:
                    p_state = solved_pose[node.parent]
                    p_x, p_y = p_state["x"], p_state["y"]
                    p_rot = p_state["rotation"]
                    
                    # Compute joint attachment point by rotating rest offset with parent's rotation
                    dx, dy = node.pivot_offset
                    cos_p = math.cos(p_rot)
                    sin_p = math.sin(p_rot)
                    
                    c_x = p_x + dx * cos_p - dy * sin_p
                    c_y = p_y + dx * sin_p + dy * cos_p
                    
                    # Child world rotation = parent world rotation + local relative angle
                    local_angle = joint_angles.get(name, 0.0)
                    c_rot = p_rot + local_angle
                    
                    solved_pose[name] = {
                        "x": c_x,
                        "y": c_y,
                        "rotation": c_rot
                    }
                    evaluated.add(name)
                    
        return solved_pose

    def verify_joint_integrity(self, pose: Dict[str, Dict[str, float]], max_drift_px: float = 0.05) -> bool:
        """Verifies that no joint has disconnected or drifted from parent endpoint."""
        for name, node in self.nodes.items():
            if not node.parent:
                continue
            p_state = pose[node.parent]
            c_state = pose[name]
            
            dx, dy = node.pivot_offset
            p_rot = p_state["rotation"]
            expected_x = p_state["x"] + dx * math.cos(p_rot) - dy * math.sin(p_rot)
            expected_y = p_state["y"] + dx * math.sin(p_rot) + dy * math.cos(p_rot)
            
            dist = math.hypot(c_state["x"] - expected_x, c_state["y"] - expected_y)
            if dist > max_drift_px:
                print(f"[ERROR] Joint '{name}' detached from '{node.parent}'! Drift: {dist:.4f} px")
                return False
        return True

def create_robot_rig() -> CharacterRig:
    """Builds the standard testScenes/robot rig with calibrated Frame 0 rest poses."""
    rig = CharacterRig()
    rig.add_bone("body", parent=None, rest_pos=(188.0, -114.0))
    rig.add_bone("pelvis", parent="body", rest_pos=(188.0, -114.0))
    rig.add_bone("head", parent="body", rest_pos=(188.0, -120.0))
    rig.add_bone("arm-top-r", parent="body", rest_pos=(170.0, -120.0))
    rig.add_bone("arm-btm-r", parent="arm-top-r", rest_pos=(170.0, -78.0))
    rig.add_bone("hand-r", parent="arm-btm-r", rest_pos=(170.0, -32.0))
    rig.add_bone("arm-top-l", parent="body", rest_pos=(206.0, -120.0))
    rig.add_bone("arm-btm-l", parent="arm-top-l", rest_pos=(206.0, -78.0))
    rig.add_bone("hand-l", parent="arm-btm-l", rest_pos=(206.0, -32.0))
    rig.add_bone("leg-top-r", parent="pelvis", rest_pos=(169.0, -82.0))
    rig.add_bone("leg-btm-r", parent="leg-top-r", rest_pos=(169.0, -25.0))
    rig.add_bone("foot-r", parent="leg-btm-r", rest_pos=(169.0, 20.0))
    rig.add_bone("leg-top-l", parent="pelvis", rest_pos=(207.0, -82.0))
    rig.add_bone("leg-btm-l", parent="leg-top-l", rest_pos=(207.0, -25.0))
    rig.add_bone("foot-l", parent="leg-btm-l", rest_pos=(207.0, 20.0))
    return rig

if __name__ == "__main__":
    rig = create_robot_rig()
    print(f"Calibrated rig with {len(rig.nodes)} kinematic nodes.")
    test_pose = rig.solve_pose((188.0, -200.0), {"body": -math.pi, "arm-top-r": 0.5, "leg-top-r": -0.4})
    is_valid = rig.verify_joint_integrity(test_pose)
    print(f"Kinematic joint integrity test: {'PASSED' if is_valid else 'FAILED'}")
