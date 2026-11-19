"""New, standalone Whiteboard Arm desktop controller (not a legacy patch)."""
from __future__ import annotations
import json
import math
from pathlib import Path
import queue
import threading
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

from arm import Arm,BOARD_W,BOARD_H,LINK1
from planner import plan
from image_trace import image_to_strokes
from settings import Settings
from connection import execute,direction_test

HERE=Path(__file__).resolve().parent

class App:
    def __init__(self,root):
        self.root=root
        root.title('Whiteboard Arm — Rebuilt')
        root.geometry('1260x840');root.minsize(1010,660)
        self.settings=Settings.load()
        self.arm=Arm(self.settings.microsteps)
        self.image_file=None;self.result=None
        self.queue=queue.Queue();self.processing=False;self.remote=None
        self.running=False;self.stop_requested=False;self.previewing=False
        self.preview_index=0;self.current_step=(0,0);self.pen_down=False
        self.workspace,self.safe_box=self.arm.inner_workspace()
        self.password=tk.StringVar()
        self.hostname=tk.StringVar(value=self.settings.ssh_host)
        self.username=tk.StringVar(value=self.settings.ssh_user)
        self.mode=tk.StringVar(value=self.settings.image_mode)
        self.step_mode=tk.StringVar(value='Full step' if self.settings.microsteps==1 else '1/8 step')
        self.rate=tk.StringVar(value=str(self.settings.max_rate))
        self.accel=tk.StringVar(value=str(self.settings.acceleration))
        self.jerk=tk.StringVar(value=str(self.settings.jerk))
        self.servo_up=tk.StringVar(value=str(self.settings.pen_up_deg))
        self.servo_down=tk.StringVar(value=str(self.settings.pen_down_deg))
        self.home_confirm=tk.BooleanVar(value=False)
        self.dip_confirm=tk.BooleanVar(value=False)
        self.show_grid=tk.BooleanVar(value=True)
        self.zoom=tk.BooleanVar(value=False)
        self.status=tk.StringVar(value='Ready. M1 = main link; M2 = forearm. No channel swapping.')
        self._build()
        self.root.after(80,self.events)
        self.root.protocol('WM_DELETE_WINDOW',self.close)

    def line(self,parent,label,var,hide=False):
        frame=ttk.Frame(parent)
        frame.pack(fill='x',pady=2)
        ttk.Label(frame,text=label,width=17).pack(side='left')
        ttk.Entry(frame,textvariable=var,show='*' if hide else '').pack(side='left',fill='x',expand=True)

    def section(self,parent,name):
        frame=ttk.LabelFrame(parent,text=name,padding=9)
        frame.pack(fill='x',pady=(0,9))
        return frame

    def _build(self):
        base=ttk.Frame(self.root,padding=10);base.pack(fill='both',expand=True)
        left=ttk.Frame(base,width=340);left.pack(side='left',fill='y',padx=(0,10))
        left.pack_propagate(False)
        # Scrollable controls retain Run/STOP visibility on shorter displays.
        action=ttk.Frame(left);action.pack(side='bottom',fill='x')
        holder=ttk.Frame(left);holder.pack(side='top',fill='both',expand=True)
        scroll=tk.Canvas(holder,highlightthickness=0,width=330)
        bar=ttk.Scrollbar(holder,orient='vertical',command=scroll.yview)
        scroll.configure(yscrollcommand=bar.set)
        scroll.pack(side='left',fill='both',expand=True);bar.pack(side='right',fill='y')
        self.controls=ttk.Frame(scroll)
        window=scroll.create_window((0,0),window=self.controls,anchor='nw')
        self.controls.bind('<Configure>',lambda e:scroll.configure(scrollregion=scroll.bbox('all')))
        scroll.bind('<Configure>',lambda e:scroll.itemconfigure(window,width=e.width))
        ttk.Label(self.controls,text='WHITEBOARD ARM',font=('Segoe UI',16,'bold')).pack(anchor='w',pady=(3,7))
        tt=self.section(self.controls,'Image and trajectory')
        ttk.Button(tt,text='Choose image and plan',command=self.choose_image).pack(fill='x',ipady=5)
        self.filename=ttk.Label(tt,text='No image selected',wraplength=292)
        self.filename.pack(anchor='w',pady=4)
        comb=ttk.Combobox(tt,textvariable=self.mode,state='readonly',values=('centerline','outline'))
        comb.pack(fill='x',pady=3)
        ttk.Button(tt,text='Rebuild path',command=self.process_image).pack(fill='x',pady=3)
        step=self.section(self.controls,'Motor resolution and speed')
        ttk.Label(step,text='Choose resolution; set BOTH HAT DIP groups to match.',wraplength=290).pack(anchor='w')
        cb=ttk.Combobox(step,textvariable=self.step_mode,state='readonly',values=('1/8 step','Full step'))
        cb.pack(fill='x',pady=3);cb.bind('<<ComboboxSelected>>',self.change_step_mode)
        self.dip_label=ttk.Label(step,text='DIP: '+self.settings.dip_text,font=('Consolas',10,'bold'))
        self.dip_label.pack(anchor='w')
        self.line(step,'Max motor steps/s',self.rate)
        self.line(step,'Acceleration',self.accel)
        self.line(step,'Soft jerk',self.jerk)
        ttk.Button(step,text='Apply settings',command=self.apply_settings).pack(fill='x',pady=3)
        tt=self.section(self.controls,'Physical wiring (fixed)')
        ttk.Label(tt,text='MAIN LINK → HAT M1 (A1/A2/B1/B2)\nFOREARM → HAT M2 (A3/A4/B3/B4)\nEach motor shaft CW → its link CW',font=('Consolas',9),wraplength=305).pack(anchor='w')
        ttk.Label(tt,text='No port-swap or direction-toggle controls.',foreground='#444').pack(anchor='w')
        ssh=self.section(self.controls,'Raspberry Pi')
        self.line(ssh,'Host / IP',self.hostname)
        self.line(ssh,'Username',self.username)
        self.line(ssh,'SSH password',self.password,hide=True)
        rot=self.section(self.controls,'One-time clockwise verification')
        ttk.Label(rot,text='Disconnect motor belts first. Each test rotates ONLY the selected motor shaft.',wraplength=285).pack(anchor='w')
        ttk.Button(rot,text='Test M1 shaft clockwise',command=lambda:self.test_direction(1)).pack(fill='x',pady=2)
        ttk.Button(rot,text='Test M2 shaft clockwise',command=lambda:self.test_direction(2)).pack(fill='x',pady=2)
        self.verified_label=ttk.Label(rot)
        self.verified_label.pack(anchor='w');self.refresh_verified()
        servo=self.section(self.controls,'Servo angles (GPIO23)')
        self.line(servo,'Pen UP (degrees)',self.servo_up)
        self.line(servo,'Pen DOWN (degrees)',self.servo_down)
        safety=self.section(self.controls,'Manual home and safety')
        ttk.Label(safety,text='Home: main link vertically DOWN (0°), forearm +34.575° CLOCKWISE from down. Safe separation is GREATER than 34.575°.',wraplength=290).pack(anchor='w')
        ttk.Checkbutton(safety,text='Both HAT DIP groups match step mode',variable=self.dip_confirm).pack(anchor='w',pady=4)
        ttk.Checkbutton(safety,text='Belts connected; arm manually aligned at home',variable=self.home_confirm).pack(anchor='w',pady=4)
        ttk.Checkbutton(safety,text='Show motor lattice dots',variable=self.show_grid,command=self.draw).pack(anchor='w')
        ttk.Checkbutton(safety,text='Zoom to reduced drawing area (view only)',variable=self.zoom,command=self.draw).pack(anchor='w')
        ttk.Button(safety,text='Reset preview to HOME (no motors)',command=self.reset_preview).pack(fill='x')

        ttk.Button(action,text='PREVIEW (no motors)',command=self.start_preview).pack(fill='x',pady=3,ipady=5)
        ttk.Button(action,text='RUN ON RASPBERRY PI',command=self.run_hardware).pack(fill='x',pady=3,ipady=5)
        ttk.Button(action,text='STOP',command=self.stop).pack(fill='x',pady=3,ipady=5)
        ttk.Button(action,text='Save step job JSON',command=self.save_job).pack(fill='x',pady=2)
        right=ttk.Frame(base);right.pack(side='left',fill='both',expand=True)
        self.canvas=tk.Canvas(right,background='#e8f0f7',highlightthickness=0)
        self.canvas.pack(fill='both',expand=True)
        self.canvas.bind('<Configure>',lambda e:self.draw())
        ttk.Label(right,textvariable=self.status,wraplength=850).pack(fill='x',pady=5)
        self.draw()

    def refresh_verified(self):
        m1='OK' if self.settings.cw_verified_m1 else 'NOT TESTED'
        m2='OK' if self.settings.cw_verified_m2 else 'NOT TESTED'
        self.verified_label.configure(text=f'M1: {m1}    M2: {m2}')

    def apply_settings(self):
        try:
            s=self.settings
            s.ssh_host=self.hostname.get().strip();s.ssh_user=self.username.get().strip()
            s.image_mode=self.mode.get()
            s.max_rate=float(self.rate.get());s.acceleration=float(self.accel.get())
            s.jerk=float(self.jerk.get())
            s.pen_up_deg=float(self.servo_up.get());s.pen_down_deg=float(self.servo_down.get())
            s.save();self.status.set('Settings saved in user_settings.json')
            return True
        except (ValueError,OSError) as e:
            messagebox.showerror('Settings error',str(e));return False

    def change_step_mode(self,_event=None):
        value=1 if self.step_mode.get()=='Full step' else 8
        if value==self.settings.microsteps:return
        self.settings.set_mode(value)
        self.rate.set(str(self.settings.max_rate))
        self.accel.set(str(self.settings.acceleration))
        self.jerk.set(str(self.settings.jerk))
        self.settings.save();self.arm=Arm(value)
        self.workspace,self.safe_box=self.arm.inner_workspace()
        self.dip_confirm.set(False);self.home_confirm.set(False)
        self.result=None;self.current_step=(0,0)
        self.dip_label.config(text='DIP: '+self.settings.dip_text)
        self.status.set('Step resolution changed. Set physical HAT DIP switches with POWER OFF; re-home and rebuild path.')
        self.draw()

    def process_image(self):
        if not self.image_file or self.processing or self.running:return
        if not self.apply_settings():return
        self.processing=True;self.result=None
        self.status.set('Tracing image and planning exact motor steps ...')
        path=self.image_file;mode=self.mode.get();micro=self.settings.microsteps
        def background():
            try:
                strokes=image_to_strokes(path,mode)
                arm=Arm(micro);result=plan(arm,strokes)
                self.queue.put(('planned',(arm,result,len(strokes))))
            except Exception as e:self.queue.put(('error',str(e)))
        threading.Thread(target=background,daemon=True).start()

    def choose_image(self):
        path=filedialog.askopenfilename(title='Choose artwork',filetypes=[
            ('Images','*.png *.jpg *.jpeg *.bmp *.webp'),('All files','*.*')])
        if not path:return
        self.image_file=path
        self.filename.configure(text=Path(path).name)
        self.process_image()

    def reset_preview(self):
        self.previewing=False;self.current_step=(0,0);self.pen_down=False
        self.status.set('Preview reset to MANUAL HOME. No commands sent to motors.')
        self.draw()

    def start_preview(self):
        if not self.result:
            messagebox.showwarning('No path','Choose an image and build its path first.');return
        self.stop_requested=False;self.previewing=True;self.preview_index=0
        self.current_step=(0,0);self.pen_down=False
        self.preview_tick()

    def preview_tick(self):
        if not self.previewing or not self.result:return
        moves=self.result.moves
        for _ in range(8):
            if self.preview_index>=len(moves):
                self.previewing=False;self.status.set('Preview finished. Not a physical position measurement.')
                self.draw();return
            m=moves[self.preview_index]
            self.current_step=(int(m[0]),int(m[1]));self.pen_down=bool(m[2]);self.preview_index+=1
        self.draw()
        self.root.after(25,self.preview_tick)

    def job(self):
        s=self.settings
        return {'moves':self.result.moves,
            'max_rate':max(10,round(s.max_rate)),
            'accel':s.acceleration,'jerk':s.jerk,'chunk':12,
            'cw_high':[s.dir_high_for_cw_m1,s.dir_high_for_cw_m2],
            'servo':{'enabled':True,'gpio':23,'up_us':s.servo_us(s.pen_up_deg),
                     'down_us':s.servo_us(s.pen_down_deg),'pulse_cycles':30,
                     'settle_s':.45,'hold_pwm':False}}

    def save_job(self):
        if not self.result:return
        path=filedialog.asksaveasfilename(defaultextension='.json',filetypes=[('JSON','*.json')])
        if path:Path(path).write_text(json.dumps(self.job(),indent=2),encoding='utf-8')

    def test_direction(self,port):
        if self.running or self.processing:return
        if not self.apply_settings():return
        if not messagebox.askyesno('BELTS DISCONNECTED?',
             f'Before testing M{port}, disconnect BOTH belts from the motors.\n'
             'This test rotates the motor shaft and bypasses linkage collision checks.\n\n'
             'Are both belts disengaged and the shaft clear?',icon='warning'):
            return
        if not self.password.get():
            messagebox.showerror('SSH password','Enter the Pi SSH password first.');return
        s=self.settings;high=(s.dir_high_for_cw_m1 if port==1 else s.dir_high_for_cw_m2)
        host,user,pw=s.ssh_host,s.ssh_user,self.password.get()
        self.status.set(f'Running isolated M{port} shaft direction test ...')
        def work():
            try:
                result=direction_test(host,user,pw,port,high,s.microsteps)
                self.queue.put(('direction_done',(port,result)))
            except Exception as e:self.queue.put(('error',str(e)))
        threading.Thread(target=work,daemon=True).start()

    def confirm_direction(self,port,result):
        ok=messagebox.askyesno('Observed shaft rotation',
                f'M{port} completed its unloaded test.\n\n'
                'Looking DIRECTLY AT THE MOTOR SHAFT, did it rotate CLOCKWISE?\n'
                '(Yes = save direction permanently. No = flip electrical DIR and retest.)')
        if port==1:
            if ok:self.settings.cw_verified_m1=True
            else:
                self.settings.dir_high_for_cw_m1=not self.settings.dir_high_for_cw_m1
                self.settings.cw_verified_m1=False
        else:
            if ok:self.settings.cw_verified_m2=True
            else:
                self.settings.dir_high_for_cw_m2=not self.settings.dir_high_for_cw_m2
                self.settings.cw_verified_m2=False
        self.settings.save();self.refresh_verified()
        self.home_confirm.set(False)
        self.status.set((f'M{port} CLOCKWISE polarity saved permanently.' if ok else
                         f'M{port} electrical DIR reversed; test M{port} again, still unloaded.'))

    def run_hardware(self):
        if self.running or self.processing:return
        if not self.result:
            messagebox.showerror('Missing path','Build a valid drawing first.');return
        if not self.apply_settings():return
        if not (self.settings.cw_verified_m1 and self.settings.cw_verified_m2):
            messagebox.showerror('Verify directions',
                    'Test M1 and M2 clockwise with BELTS DISCONNECTED first. '
                    'The software cannot detect coil polarity from the CAD photo.');return
        if not self.dip_confirm.get() or not self.home_confirm.get():
            messagebox.showerror('Manual home required',
                    'Set the physical DIP switches, then manually align both links '
                    'to 0° and +34.575° with motor power OFF. Confirm both boxes.');return
        if not self.password.get():
            messagebox.showerror('SSH password','Enter the Pi password.');return
        if not messagebox.askyesno('Execute physical motion?',
               'This starts powered motor motion with no encoders or limit switches.\n'
               'Keep a hardware power cutoff accessible. Abort if either link approaches the stop.\n\n'
               'Proceed?',icon='warning'):return
        self.previewing=False;self.stop_requested=False;self.running=True
        self.current_step=(0,0)
        self.status.set('Connecting to Pi and transferring self-contained worker ...')
        data=self.job();s=self.settings;pw=self.password.get()
        def ready(remote):
            self.remote=remote
            self.queue.put(('status','Pi worker connected. RUNNING.'))
            if self.stop_requested:remote.stop()
        def result(msg):self.queue.put(('pi',msg))
        def work():
            try:
                execute(s.ssh_host,s.ssh_user,pw,data,result,ready)
                self.queue.put(('finished','Remote run ended. Re-home before next powered run.'))
            except Exception as e:self.queue.put(('failure',str(e)))
        threading.Thread(target=work,daemon=True).start()

    def stop(self):
        self.previewing=False
        self.stop_requested=True
        self.home_confirm.set(False)
        if self.remote:
            threading.Thread(target=self.remote.stop,daemon=True).start()
        self.status.set('STOP requested. Manual re-home required. Use physical power cutoff if needed.')

    def events(self):
        for _ in range(30):
            try:kind,payload=self.queue.get_nowait()
            except queue.Empty:break
            if kind=='planned':
                self.processing=False;self.arm,self.result,ntraced=payload
                self.workspace=self.result.reachable_box
                self.safe_box=self.result.safe_box
                self.current_step=(0,0)
                self.status.set(f'{ntraced} strokes traced | {len(self.result.moves)} motor targets | '
                     f'mean grid error {self.result.mean_error*25.4:.1f} mm | '
                     f'max {self.result.max_error*25.4:.1f} mm | '
                     f'{self.result.reversals} direction reversals')
                self.draw()
            elif kind=='error':
                self.processing=False;messagebox.showerror('Unable to plan / test',payload)
                self.status.set('ERROR: '+payload[:220])
            elif kind=='direction_done':self.confirm_direction(*payload)
            elif kind=='status':self.status.set(payload)
            elif kind=='pi':
                msg=payload
                if msg.get('type')=='position':
                    self.current_step=tuple(map(int,msg.get('steps',(0,0))))
                    self.pen_down=bool(msg.get('pen',False));self.draw()
                elif msg.get('type')=='error':self.status.set(str(msg.get('message')))
                elif msg.get('type') in ('finished','stopped'):
                    self.status.set('Pi: '+msg.get('type',''))
                elif msg.get('type')=='started':self.status.set('Pi running: '+'{} targets'.format(msg.get('total')))
            elif kind in ('finished','failure'):
                self.running=False;self.remote=None;self.home_confirm.set(False)
                if kind=='failure':messagebox.showerror('Pi run failed',payload)
                self.status.set(payload)
        self.root.after(80,self.events)

    def draw(self):
        if not hasattr(self,'canvas'):return
        c=self.canvas;c.delete('all')
        ww=max(300,c.winfo_width());hh=max(250,c.winfo_height())
        view=self.safe_box if self.zoom.get() else None
        if view:
            x0=view.left-1.6;y0=view.top-1.5
            x1=view.right+1.6;y1=view.bottom+1.5
        else:x0=0.;y0=0.;x1=BOARD_W;y1=BOARD_H
        scale=min((ww-50)/(x1-x0),(hh-50)/(y1-y0))
        ox=(ww-(x1-x0)*scale)/2;oy=(hh-(y1-y0)*scale)/2
        def px(p):return (ox+(p[0]-x0)*scale,oy+(p[1]-y0)*scale)
        def rect(box,**kw):
            a=px((box.left,box.top));b=px((box.right,box.bottom))
            c.create_rectangle(*a,*b,**kw)
        from arm import Box
        rect(Box(0,0,BOARD_W,BOARD_H),fill='white',outline='#7a8b9d',width=2)
        # Cloud of valid Cartesian marker-tip samples: actual workspace mask.
        # Drawing uses true-size board coordinates, not an enlarged fake arm.
        for yi in range(1,48):
            y=yi*BOARD_H/48
            for xi in range(1,72):
                x=xi*BOARD_W/72
                if self.arm.valid_tip(x,y,True):
                    p=px((x,y));c.create_oval(p[0]-1.8,p[1]-1.8,p[0]+1.8,p[1]+1.8,
                                              fill='#d0e5f2',outline='')
        rect(self.safe_box,fill='',outline='#299465',width=2,dash=(4,3))
        c.create_text(*px((self.safe_box.left,self.safe_box.top-.35)),
                      text='REDUCED SAFE DRAWING WORKSPACE',anchor='w',fill='#257852',font=('Segoe UI',9,'bold'))
        # Motor-dot cloud within reduced workspace (sample only, planning exact).
        if self.show_grid.get():
            corners=[(self.safe_box.left,self.safe_box.top),(self.safe_box.left,self.safe_box.bottom),
                     (self.safe_box.right,self.safe_box.top),(self.safe_box.right,self.safe_box.bottom),
                     self.safe_box.center]
            js=[self.arm.ik(*p) for p in corners]
            lows=[min(s[i] for s in js)-15 for i in (0,1)]
            highs=[max(s[i] for s in js)+15 for i in (0,1)]
            stride=max(1,int(math.sqrt(max(1,(highs[0]-lows[0])*(highs[1]-lows[1]))/2400)))
            for i in range(lows[0],highs[0]+1,stride):
                for j in range(lows[1],highs[1]+1,stride):
                    p=self.arm.tip(i,j)
                    if self.safe_box.contains(p) and self.arm.permitted((i,j),True):
                        pp=px(p);c.create_oval(pp[0]-1.2,pp[1]-1.2,pp[0]+1.2,pp[1]+1.2,
                                               fill='#b2b7c4',outline='')
        if self.result:
            for path in self.result.desired_paths:
                if len(path)>1:
                    q=[v for p in path for v in px(p)]
                    c.create_line(*q,fill='#a9a5a2',width=1.5)
            for path in self.result.display_paths:
                if len(path)>1:
                    q=[v for p in path for v in px(p)]
                    c.create_line(*q,fill='#156db3',width=2)
        home=self.arm.shape((0,0))['T']
        hx,hy=px(home)
        c.create_oval(hx-5,hy-5,hx+5,hy+5,fill='#e58832',outline='white')
        c.create_text(hx+8,hy-8,text='MANUAL HOME',anchor='sw',fill='#b66218')
        P=self.arm.shape(self.current_step)
        for a,b,color,width in [('O','J','#2b455d',5),('A','B','#90a9b9',3),
                                ('J','T','#1977ad',5),('O','A','#a5b1b6',3),
                                ('J','B','#8db3c9',2)]:
            c.create_line(*px(P[a]),*px(P[b]),fill=color,width=width)
        for key in ('O','J','A','B','T'):
            x,y=px(P[key]);c.create_oval(x-4,y-4,x+4,y+4,fill='#244256' if key!='T' else '#e07a23',outline='white')
        c.create_text(ox,oy-14,text=f'{BOARD_W:g} in × {BOARD_H:g} in  |  M1 = MAIN  |  M2 = FOREARM',
                      anchor='w',fill='#314b61',font=('Segoe UI',10,'bold'))
        a1,a2=self.arm.angles(self.current_step)
        c.create_text(ww/2,hh-12,text=f'M1: {a1:+.2f}°   M2: {a2:+.2f}°   Separation: {a2-a1:.2f}°   '
                      f'Pen: {"DOWN" if self.pen_down else "UP"}   (commanded, not measured)',
                      fill='#344a5d',font=('Consolas',9))

    def close(self):
        if self.running and not messagebox.askyesno('Stop physical run?',
                             'Closing will request STOP, but hardware power must be available. Continue?'):
            return
        self.stop()
        self.root.destroy()


def main():
    root=tk.Tk()
    ttk.Style().theme_use('clam')
    App(root)
    root.mainloop()

if __name__=='__main__':main()
