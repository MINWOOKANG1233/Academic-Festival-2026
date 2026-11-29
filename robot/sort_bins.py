"""Plan the carry and above-rim release for the three-bin layout."""

from dataclasses import replace
import math

from coordinate_pick import gripper
from level_kinematics import ToolPose, plan_tool_move, pose_from_joints, solve_joints
from object_pick import OBJECTS
from side_pick import Step


# x, y, grasp height, travel pitch, bin pitch (mm and degrees).
BINS = {
    OBJECTS["cube"]: (110, -200, 25, -55, -55),
    OBJECTS["eclipse"]: (200, -200, 53, -50, -35),
    OBJECTS["tube"]: (130, 150, 77.5, -45, -45),
}
RELEASE_OFFSETS_MM = {OBJECTS["cube"]: (-20, 0)}


def checked_transport_path(start, goals):
    path = []
    for goal in goals:
        plan_tool_move(start, goal)
        first, last = solve_joints(start), solve_joints(goal)
        for step in range(1, 41):
            pose = pose_from_joints({
                servo: first[servo] + (last[servo]-first[servo])*step/40
                for servo in first
            })
            if pose.z < min(start.z, goal.z)-3:
                raise ValueError("한 번에 이동할 때 중간 높이가 낮아져요.")
        path.append((goal, [last]))
        start = goal
    return path


def bin_path(cycle, lifted):
    x, y, grasp, travel_pitch, bin_pitch = BINS[cycle.profile]
    offset_x, offset_y = RELEASE_OFFSETS_MM.get(cycle.profile, (0, 0))
    x, y = x + offset_x, y + offset_y
    for pull in (0, 10, 20, 30, 40, 50, 60, 70):
        radius = math.hypot(lifted.x, lifted.y)
        angles = (lifted.pitch,) if not pull else (lifted.pitch, lifted.pitch+3, lifted.pitch+6)
        for clearance_pitch in angles:
            clearance = replace(lifted, z=lifted.z+10, pitch=clearance_pitch)
            retreat = replace(clearance, x=lifted.x*(1-pull/radius), y=lifted.y*(1-pull/radius))
            for extra_height in (75, 85, 95):
                z = cycle.surface_z + grasp + extra_height
                high = replace(retreat, z=z, pitch=travel_pitch)
                above = ToolPose(x, y, z, bin_pitch)
                drop = replace(above, z=cycle.surface_z + grasp + 55)
                goals = (clearance, retreat, high, above, drop) if pull else (high, above, drop)
                try:
                    return checked_transport_path(lifted, goals)
                except ValueError:
                    continue
    raise ValueError("현재 파지 위치에서 지정 분류통까지 운반 경로를 찾지 못했어요.")


def place_in_bin(cycle):
    cycle.require_step(Step.RELEASE)
    path = bin_path(cycle, cycle.pose)
    if len(path) == 5:
        retreat = path[1][0]
        distance = math.hypot(retreat.x-cycle.pose.x, retreat.y-cycle.pose.y)
        cycle.report(f"운반 대체 경로 · 10 mm 추가 상승 후 각도 유지 · 팔 쪽 {distance:.0f} mm 후퇴")
    for index, (goal, plan) in enumerate(path):
        cycle.progress(f"분류통 이동 {index + 1}/{len(path)}")
        cycle.move_tool(goal, plan, transport=True)
    actual = cycle.send(gripper(200, 1500), 1.8)
    if abs(actual[1] - 200) > 15:
        raise OSError("분류통 위에서 집게 열림을 확인하지 못했어요.")
    cycle.step = Step.RETURN
    cycle.home()
