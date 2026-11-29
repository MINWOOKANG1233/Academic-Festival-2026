"""Separate operator panel for two fixed pickup stations."""
import json
from pathlib import Path
from io import BytesIO
import queue
import threading
import tkinter as tk
from tkinter import ttk, messagebox
from PIL import Image, ImageTk
from coordinate_pick import LeArmSerial
from grid_hover import reset_observation_pose
from side_pick import CameraStream
from object_pick import OBJECTS
from demo_pick import GRASP_PRESETS
from fixed_position_demo import CONFIG, ROOT, make_plan, recognize, execute_pose, set_grip, sorting_plan, carry_to_bin

class Panel:
    def __init__(self,root):
        self.root=root; self.events=queue.Queue(); self.cancel=threading.Event()
        self.busy=False; self.held=False; self.plan=None; self.model=None; self.object_key=None
        self.arm=None; self.camera=None; self.stream=None; self.photo_ref=None; self.connected_ports=None
        root.title('LeArm · 2개 고정 위치 시연'); root.geometry('960x760')
        root.protocol('WM_DELETE_WINDOW',self.close)
        self.station=tk.StringVar(value='1'); self.cam=tk.StringVar(value='COM3'); self.port=tk.StringVar(value='COM4')
        self.auto_sort=tk.BooleanVar(value=True)
        self.confirm=tk.BooleanVar(value=False); self.status=tk.StringVar(value='대기 · 먼저 빈 집게 위치 확인으로 지점을 표시하세요.')
        self.fields={}; self.buttons=[]
        frame=ttk.Frame(root,padding=12); frame.pack(fill='both',expand=True)
        ttk.Label(frame,text='고정 위치 시연 · YOLO 종류 판별 → 저장 좌표 집기',font=('Malgun Gothic',14,'bold')).pack(anchor='w')
        ttk.Label(frame,text='기존 사진 정렬 데모와 별개입니다. 근접 색 윤곽·자동 오차 보정은 사용하지 않습니다.').pack(anchor='w')
        ports=ttk.Frame(frame); ports.pack(fill='x',pady=6)
        for name,var in (('카메라',self.cam),('로봇팔',self.port)):
            ttk.Label(ports,text=name).pack(side='left'); ttk.Entry(ports,textvariable=var,width=10).pack(side='left',padx=5)
        saved_trims={}
        defaults={'1':{'x':220,'y':30},'2':{'x':220,'y':-30}}
        if CONFIG.exists():
            try:
                saved=json.loads(CONFIG.read_text(encoding='utf-8'));defaults=saved['stations'];saved_trims=saved.get('height_trims',{})
            except (ValueError,KeyError): pass
        for key in ('1','2'):
            row=ttk.Frame(frame); row.pack(fill='x',pady=4)
            ttk.Radiobutton(row,text=f'{key}번 위치',variable=self.station,value=key).pack(side='left')
            for axis in ('x','y'):
                var=tk.StringVar(value=str(defaults[key][axis])); self.fields[key,axis]=var
                ttk.Label(row,text=f'{axis.upper()} mm').pack(side='left'); ttk.Entry(row,textvariable=var,width=8).pack(side='left',padx=5)
        ttk.Label(frame,text='로봇 좌표: X=정면, +Y=뒤에서 보았을 때 왼쪽. 기본 후보: 1번(220,+30), 2번(220,−30) mm.').pack(anchor='w')
        self.trims={}
        row=ttk.Frame(frame);row.pack(fill='x',pady=4)
        for key in OBJECTS:
            self.trims[key]=tk.StringVar(value=str(saved_trims.get(key,0)))
            ttk.Label(row,text=OBJECTS[key].name+' 높이 보정 mm').pack(side='left')
            ttk.Entry(row,textvariable=self.trims[key],width=5).pack(side='left',padx=3)
        ttk.Checkbutton(frame,text='집게 비움/물체 상태와 손·이동 경로를 확인했습니다.',variable=self.confirm).pack(anchor='w',pady=5)
        row=ttk.Frame(frame);row.pack(fill='x')
        for label,action in (('좌표 저장·계산 확인','validate'),('초기 자세','home'),('선택 위치 위로 (빈 집게)','preview'),('인식 → 집기 실행','pick'),('분류통에 놓고 복귀','sort'),('제자리 내려놓기','release')):
            button=ttk.Button(row,text=label,command=lambda a=action:self.start(a));button.pack(side='left',padx=2);self.buttons.append(button)
        ttk.Checkbutton(frame,text='전체 시연: 집기 후 물체별 분류통에 자동 배치·초기 복귀',variable=self.auto_sort).pack(anchor='w',pady=4)
        ttk.Button(frame,text='다음 명령 중단',command=self.cancel.set).pack(anchor='w',pady=5)
        ttk.Label(frame,textvariable=self.status,wraplength=900).pack(anchor='w')
        self.bar=ttk.Progressbar(frame,mode='indeterminate');self.bar.pack(fill='x',pady=4)
        body=ttk.Frame(frame);body.pack(fill='both',expand=True)
        self.picture=ttk.Label(body);self.picture.pack(side='left',anchor='n')
        self.log=tk.Text(body,width=58,height=19,wrap='word');self.log.pack(side='left',fill='both',expand=True)
        ttk.Label(frame,text='사용: 빈 집게로 위치 위 이동 → 바닥에 중심 표시 → 초기화 → 물체 하나 놓기 → 인식·집기.\n물체는 세워서 방향을 맞추세요. 자동 배치 체크를 끄면 상승 후 멈춥니다. 들림 확인 후 분류통 버튼을 누르세요.\n조작창 두 개/CanMV IDE는 같은 COM 포트를 동시에 사용할 수 없습니다.',wraplength=920).pack(anchor='w',pady=6)
        root.after(100,self.poll)

    def report(self,message): self.events.put(('log',str(message)))
    def check(self):
        if self.cancel.is_set(): raise InterruptedError('이후 명령 중단 · 현재 물체와 자세 확인 후 진행하세요.')
    def connect(self,cam,port,need_camera=False):
        if cam==port: raise ValueError('카메라와 로봇 포트는 달라야 합니다.')
        if self.connected_ports and self.connected_ports!=(cam,port):
            raise ValueError('포트를 바꾸려면 이 창을 닫고 다시 실행하세요.')
        if self.arm is None:
            self.arm=LeArmSerial(port);self.connected_ports=(cam,port)
            try:
                if self.arm.inspect()!=2: raise ValueError('버스 서보 보드가 아닙니다.')
            except Exception:
                self.arm.close();self.arm=None;self.connected_ports=None
                raise
        if need_camera and self.camera is None:
            import serial
            camera=serial.Serial();camera.port=cam;camera.baudrate=115200;camera.timeout=.12;camera.write_timeout=2
            camera.dtr=False;camera.rts=False;camera.open();self.camera=camera
            self.stream=CameraStream(camera);self.stream.wait_ready(self.check)
    def start(self,action):
        if self.busy:return
        try:
            settings={k:{a:float(self.fields[k,a].get()) for a in ('x','y')} for k in ('1','2')}
            trims={k:float(v.get()) for k,v in self.trims.items()}
        except ValueError:
            messagebox.showerror('입력 오류','좌표와 보정값은 숫자여야 합니다.');return
        if action!='validate' and not self.confirm.get():
            messagebox.showinfo('상태 확인','물체·손·경로 확인란에 체크하세요.');return
        if self.held and action not in ('release','sort','validate'):
            messagebox.showinfo('물체 보유','먼저 같은 자리에 내려놓기를 실행하세요.');return
        if action in ('release','sort') and not self.held:
            messagebox.showinfo('상태 확인','이 창에서 집기를 완료한 상태가 아닙니다.');return
        self.busy=True;self.cancel.clear();self.bar.start(12)
        for b in self.buttons:b.configure(state='disabled')
        args=(action,self.station.get(),settings,trims,self.cam.get().strip(),self.port.get().strip(),self.auto_sort.get())
        threading.Thread(target=self.run,args=args,daemon=True).start()
    def move(self,pose):
        self.check();self.report(f'고정 목표 {pose}')
        execute_pose(self.arm,pose,self.check,self.report)
    def run(self,action,station,settings,trims,cam,port,auto_sort):
        try:
            if action=='validate':
                for number,xy in settings.items():
                    for key in OBJECTS:
                        plan=make_plan(key,xy['x'],xy['y'],trims[key])
                        sorting_plan(key,plan.lift)
                        self.report(f'{number}번 {OBJECTS[key].name}: 높이 {plan.contact.z+85.67:.1f} mm, 기울기 {plan.contact.pitch}° 계산 통과')
                CONFIG.write_text(json.dumps({'stations':settings,'height_trims':trims},ensure_ascii=False,indent=2),encoding='utf-8')
                self.report('설정 저장 완료 · 실제 성공률/충돌 검증은 별도입니다.');return
            self.connect(cam,port,need_camera=action=='pick')
            if action=='sort':
                self.sort_and_return();return
            if action=='release':
                self.move(self.plan.contact)
                set_grip(self.arm,200,self.check,self.report);self.held=False
                self.move(self.plan.approach)
                reset_observation_pose(self.arm,check_stop=self.check)
                self.report('내려놓기·초기 복귀 완료');return
            reset_observation_pose(self.arm,check_stop=self.check)
            if action=='home':self.report('초기 자세 완료');return
            xy=settings[station]
            if action=='preview':
                plan=make_plan('cube',xy['x'],xy['y'],trims['cube'])
                self.move(plan.approach)
                self.report(f'{station}번 지점 위에 멈춤 · 수직 아래 작업면 중심을 표시하세요. 물체는 아직 놓지 마세요.');return
            if self.model is None:
                self.report('YOLO 모델 불러오는 중')
                from ultralytics import YOLO
                self.model=YOLO(str(ROOT/'vision/models/best_v1_3class.pt'))
                if set(self.model.names.values())!=set(('cube_block','candy_tin','tissue_core')):
                    raise ValueError('3종 YOLO 모델을 확인하세요.')
            key=recognize(self.stream,self.model,self.report,lambda jpg:self.events.put(('photo',jpg)),self.check)
            self.plan=make_plan(key,xy['x'],xy['y'],trims[key])
            sorting_plan(key,self.plan.lift)
            self.object_key=key
            self.report(f'{OBJECTS[key].name} 인식 · 선택한 {station}번 고정 좌표 사용 (사진 좌표 변환 없음)')
            self.move(self.plan.approach);self.move(self.plan.contact)
            # Mark as holding before closing so an interrupted close cannot permit reset.
            self.held=True
            set_grip(self.arm,GRASP_PRESETS[OBJECTS[key]][4],self.check,self.report)
            self.move(self.plan.lift)
            if auto_sort:
                self.sort_and_return()
            else:
                self.report('상승 완료 · 실제 들림 확인 후 분류통에 놓고 복귀를 누르세요.')
        except Exception as error:
            self.report(f'중단: {error}')
        finally:
            self.events.put(('done',None))
    def sort_and_return(self):
        if self.object_key is None: raise ValueError('분류할 물체 종류가 없습니다.')
        self.report(f'{OBJECTS[self.object_key].name} 지정 분류통으로 운반')
        carry_to_bin(self.arm,self.object_key,self.check,self.report)
        self.held=False
        reset_observation_pose(self.arm,check_stop=self.check)
        self.report('분류통 배치·초기 복귀 완료')
    def poll(self):
        try:
            while True:
                kind,value=self.events.get_nowait()
                if kind=='log':
                    self.status.set(value);self.log.insert('end',value+'\n');self.log.see('end')
                elif kind=='photo':
                    with Image.open(BytesIO(value)) as image:
                        self.photo_ref=ImageTk.PhotoImage(image.resize((320,240)))
                    self.picture.configure(image=self.photo_ref)
                elif kind=='done':
                    self.busy=False;self.bar.stop();self.confirm.set(False)
                    for b in self.buttons:b.configure(state='normal')
        except queue.Empty:pass
        self.root.after(100,self.poll)
    def close(self):
        if self.busy:
            self.cancel.set();messagebox.showinfo('중단 요청','현재 명령이 끝나면 창을 닫으세요.');return
        if self.held and not messagebox.askyesno('물체 확인','집게에 물체가 있을 수 있습니다. 팔은 그대로 두고 창만 닫을까요?'):return
        if self.camera:self.camera.close()
        if self.arm:self.arm.close()
        self.root.destroy()

if __name__=='__main__':
    root=tk.Tk();Panel(root);root.mainloop()
