"""Independent two-station demo: YOLO classification, preset XYZ picking."""
from dataclasses import dataclass, replace
from pathlib import Path
import json
import math
import time
from io import BytesIO
from PIL import Image
from object_pick import OBJECTS
from demo_pick import GRASP_PRESETS, WORKPLANE_Z_MM
from level_kinematics import ToolPose, solve_joints, plan_tool_move, pose_from_joints, joint_packet
from coordinate_pick import gripper
from side_pick import raw_photo
from yolo_pick import LABELS

ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / 'fixed_demo_settings.json'

@dataclass(frozen=True)
class FixedPlan:
    approach: ToolPose
    contact: ToolPose
    lift: ToolPose
    roll: int = 497


def make_plan(key, x, y, trim=0):
    if key not in OBJECTS or not all(math.isfinite(v) for v in (x,y,trim)):
        raise ValueError('물체와 좌표를 확인하세요.')
    if x <= 0 or abs(trim) > 20:
        raise ValueError('X는 양수, 높이 보정은 ±20 mm여야 합니다.')
    obj = OBJECTS[key]
    preset = GRASP_PRESETS[obj]
    height = obj.grasp_height_mm + preset[2] + trim
    if not 5 <= height <= obj.height_mm-3:
        raise ValueError('물체 옆면을 벗어난 파지 높이입니다.')
    for angle in sorted(range(-70,-29),key=lambda a:abs(a-preset[3])):
        contact = ToolPose(x,y,WORKPLANE_Z_MM+height,angle)
        lift = replace(contact,z=contact.z+20)
        for high_angle in sorted(range(-70,-19),key=lambda a:abs(a-angle)):
            approach = replace(contact,z=WORKPLANE_Z_MM+max(125,obj.height_mm+30),pitch=high_angle)
            try:
                for a,b in ((approach,contact),(contact,lift),(lift,contact),(contact,approach)):
                    plan_tool_move(a,b)
                solve_joints(approach)
                return FixedPlan(approach,contact,lift)
            except ValueError:
                continue
    raise ValueError('고정 좌표의 접근·파지·상승 경로를 계산하지 못했습니다. 좌표 등록 후 빈 경로 시험이 필요합니다.')


def select_class(rows,names,station_box=None):
    candidates=[]
    for row in rows:
        if len(row)!=6 or not all(math.isfinite(float(v)) for v in row):
            continue
        x1,y1,x2,y2,score,cls=map(float,row)
        if score < .6 or x2<=x1 or y2<=y1:
            continue
        if station_box:
            a,b,c,d=station_box
            if not (a<=(x1+x2)/2<=c and b<=(y1+y2)/2<=d):
                continue
        if (x1<=1 or y1<=1 or x2>=319 or y2>=239) and (x2-x1)*(y2-y1)<=400:
            continue
        candidates.append(row)
    distinct=[]
    for row in candidates:
        x1,y1,x2,y2=map(float,row[:4]); area=(x2-x1)*(y2-y1)
        duplicate=False
        for other in candidates:
            a,b,c,d=map(float,other[:4])
            intersection=max(0,min(x2,c)-max(x1,a))*max(0,min(y2,d)-max(y1,b))
            if row[5]==other[5] and (c-a)*(d-b)>=area*1.3 and intersection>=area*.95:
                duplicate=True
        if not duplicate:
            distinct.append(row)
    if len(distinct)!=1:
        raise ValueError(f'선택 위치의 물체 후보 {len(distinct)}개: 물체 하나만 놓으세요.')
    row=distinct[0]; label=names.get(int(row[5]))
    if label not in LABELS:
        raise ValueError('지원하지 않는 물체입니다.')
    return LABELS[label],float(row[4])


def recognize(camera,model,report,photo,check_stop,station_box=None):
    previous=None; count=0
    for _ in range(9):
        check_stop(); jpeg=raw_photo(camera); photo(jpeg)
        with Image.open(BytesIO(jpeg)) as im:
            if im.size!=(320,240):
                raise ValueError('카메라 사진은 320×240이어야 합니다.')
            result=model.predict(im.convert('RGB'),imgsz=320,conf=.6,device='cpu',verbose=False)[0]
        check_stop()
        try:
            key,score=select_class(result.boxes.data.cpu().tolist(),model.names,station_box)
        except ValueError as error:
            previous=None; count=0; report(str(error)); continue
        count=count+1 if previous==key else 1; previous=key
        report(f'{OBJECTS[key].name} · 확신도 {score:.2f} · 연속 {count}/3')
        if count==3:
            return key
    raise ValueError('같은 물체를 3번 연속 확인하지 못했습니다.')


def execute_pose(arm,goal,check_stop,report,roll=497):
    # Reuse the existing checked movement executor; no color/depth alignment.
    from side_pick import SidePick
    cycle=SidePick(None,arm,OBJECTS['cube'],report=report,on_photo=lambda *_:None,cancelled=lambda:False)
    cycle.check_stop=check_stop
    cycle.joints=arm.read_positions()
    cycle.pose=pose_from_joints(cycle.joints)
    plan=plan_tool_move(cycle.pose,goal)
    check_stop(); arm.write(joint_packet({2:roll},700)); time.sleep(.8); check_stop()
    cycle.move_tool(goal,plan)


def set_grip(arm,value,check_stop,report):
    check_stop(); arm.write(gripper(value,1200)); time.sleep(1.5); check_stop()
    actual=arm.read_positions(); report(f'집게 목표 {value} / 응답 {actual[1]}')
    if abs(actual[1]-value)>(15 if value==200 else 80):
        raise ValueError('집게 응답 차이가 큽니다. 물체와 집게를 확인하세요.')


def sorting_plan(key, lifted):
    from types import SimpleNamespace
    from sort_bins import bin_path
    return bin_path(SimpleNamespace(profile=OBJECTS[key], surface_z=WORKPLANE_Z_MM), lifted)


def carry_to_bin(arm, key, check_stop, report):
    from side_pick import SidePick
    cycle=SidePick(None,arm,OBJECTS[key],report=report,on_photo=lambda *_:None,cancelled=lambda:False)
    cycle.check_stop=check_stop
    cycle.joints=arm.read_positions()
    cycle.pose=pose_from_joints(cycle.joints)
    path=sorting_plan(key,cycle.pose)
    for i,(goal,plan) in enumerate(path,1):
        check_stop();report(f'분류통 이동 {i}/{len(path)} · {goal}')
        cycle.move_tool(goal,plan,transport=True)
    set_grip(arm,200,check_stop,report)
