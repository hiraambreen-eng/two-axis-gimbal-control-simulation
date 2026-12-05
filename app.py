"""Canvas-based gimbal wireframe and cached simulation playback."""
import json
import math
from itertools import product, combinations
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
from benchmark import DEV, TEST
from cli import export_csv
from gimbal import D, ROOT, mechanics, metrics, multiply, rotation, simulate

PAGES=("Overview","Mechanical Design","Kinematics Lab","Controller Configuration",
       "Dynamic Simulation","Evaluation","Reports and Exports")


def add(a,b):
    return tuple(x+y for x,y in zip(a,b))


def box(center,size):
    return [add(center,tuple(d*s/2 for d,s in zip(signs,size))) for signs in product((-1,1),repeat=3)]


EDGES=[(a,b) for a,b in combinations(range(8),2) if (a^b).bit_count()==1]


class App:
    def __init__(self,root):
        self.root=root
        self.page=""
        self.timer=None
        self.job=None
        self.result=None
        self.current=None
        self.index=0
        self.report=json.loads((ROOT/"heldout.json").read_text(encoding="utf-8"))
        self.frozen=json.loads((ROOT/"frozen.json").read_text(encoding="utf-8"))["protocol"]
        root.title("GimbalControl")
        root.geometry("1120x720")
        root.minsize(850,580)
        root.option_add("*Font",("Segoe UI",10))
        sidebar=tk.Frame(root,bg="#102942")
        sidebar.pack(side="left",fill="y")
        tk.Label(sidebar,text="GimbalControl",bg="#102942",fg="white",
                 font=("Segoe UI",17,"bold"),padx=18,pady=20).pack(anchor="w")
        self.buttons={}
        for name in PAGES:
            button=tk.Button(sidebar,text=name,anchor="w",bg="#102942",fg="white",relief="flat",
                             padx=14,pady=8,command=lambda n=name:self.show(n))
            button.pack(fill="x")
            self.buttons[name]=button
        self.panel=ttk.Frame(root,padding=16)
        self.panel.pack(side="left",fill="both",expand=True)
        root.protocol("WM_DELETE_WINDOW",self.close)
        self.show(PAGES[0])

    def show(self,name):
        self.pause()
        if self.job is not None:
            self.root.after_cancel(self.job)
            self.job=None
        self.page=name
        for label,button in self.buttons.items():
            button.configure(bg="#285477" if label==name else "#102942")
        for widget in self.panel.winfo_children():
            widget.destroy()
        ttk.Label(self.panel,text=name,font=("Segoe UI",21,"bold")).pack(anchor="w",pady=(0,10))
        if name==PAGES[0]:
            self.text("Two-axis yaw–pitch design, kinematics and sampled-data control.\n\n"
                      "Use Kinematics Lab for manual motion or Dynamic Simulation for cached playback.\n"
                      "Evaluation shows the frozen synthetic benchmark and retained limit violations.")
        elif name==PAGES[1]:
            self.text(json.dumps({"design":D,"verification":mechanics()},indent=2))
        elif name==PAGES[2]:
            self.manual()
        elif name==PAGES[3]:
            self.text(json.dumps({"sample_seconds":.01,"gains_Kp_Kd_Ki":self.frozen["gains"],
                                  "torque_limits_nm":D["torque_limit"]},indent=2))
        elif name==PAGES[4]:
            self.simulation()
        elif name==PAGES[5]:
            self.text(json.dumps(self.report,indent=2))
        else:
            self.exports()

    def text(self,value):
        view=tk.Text(self.panel,wrap="word",padx=12,pady=10)
        scroll=ttk.Scrollbar(self.panel,command=view.yview)
        view.configure(yscrollcommand=scroll.set)
        scroll.pack(side="right",fill="y")
        view.pack(fill="both",expand=True)
        view.insert("1.0",value)
        view.configure(state="disabled")

    def canvas(self):
        self.view=tk.Canvas(self.panel,bg="#f3f7fb",height=360,highlightthickness=0)
        self.view.pack(fill="both",expand=True)
        self.view.bind("<Configure>",lambda _:self.render(*self.pose))

    def render(self,yaw,pitch):
        self.pose=yaw,pitch
        self.view.delete("all")
        width,height=self.view.winfo_width(),self.view.winfo_height()
        scale=max(1,min(width/130,height/105))
        def project(p):
            x,y,z=p
            return width/2+scale*(.82*x-.57*y),height*.75+scale*(.33*x+.47*y-.82*z)
        def line(a,b,color,width=1):
            self.view.create_line(*project(a),*project(b),fill=color,width=width)
        def shape(points,edges,color):
            for i,j in edges:
                line(points[i],points[j],color)
        def moved(points,matrix,offset=(0,0,0)):
            return [add(multiply(matrix,p),offset) for p in points]
        base=D["base"]
        shape(box((0,0,base["center_z"]),base["size"]),EDGES,"#526179")
        platform=D["platform"]
        radius=platform["diameter"]/2
        points=[(radius*math.cos(i*math.tau/24+yaw),radius*math.sin(i*math.tau/24+yaw),z)
                for z in (platform["center_z"]-platform["thickness"]/2,
                          platform["center_z"]+platform["thickness"]/2) for i in range(24)]
        shape(points,[(j+i,j+(i+1)%24) for j in (0,24) for i in range(24)]
              +[(i,i+24) for i in range(0,24,4)],"#3481a7")
        yaw_matrix=rotation(yaw,0)
        cross=D["crossmember"]
        shape(moved(box((0,0,cross["center_z"]),cross["size"]),yaw_matrix),EDGES,"#3481a7")
        upright=D["uprights"]
        for sign in (-1,1):
            shape(moved(box((0,sign*upright["center_y"],upright["center_z"]),upright["size"]),
                        yaw_matrix),EDGES,"#3481a7")
        center=D["pitch_center"]
        r=rotation(yaw,pitch)
        shape(moved(box((0,0,0),D["camera"]["size"]),r,center),EDGES,"#bd671f")
        line(add(center,multiply(yaw_matrix,(0,-32,0))),add(center,multiply(yaw_matrix,(0,32,0))),"#613c9b")
        line(center,add(center,multiply(r,(35,0,0))),"#bd671f",3)

    def manual(self):
        self.pose=(0,0)
        label=ttk.Label(self.panel)
        label.pack(anchor="w")
        sliders=[]
        def update(*_):
            if len(sliders)!=2:
                return
            y,p=[math.radians(s.get()) for s in sliders]
            self.render(y,p)
            matrix=rotation(y,p)
            label.configure(text=f"Yaw {math.degrees(y):.1f}°   Pitch {math.degrees(p):.1f}°   Within limits\n"
                            +f"Boresight {tuple(round(row[0],3) for row in matrix)}\n"
                            + "Rotation " + str(tuple(tuple(round(x,3) for x in row) for row in matrix))
                            +"\nMinimum analytical payload clearance 5 mm")
        for name,limit in zip(("Yaw","Pitch"),D["limits_deg"]):
            ttk.Label(self.panel,text=name).pack(anchor="w")
            slider=ttk.Scale(self.panel,from_=-limit,to=limit,command=update)
            slider.set(0)
            slider.pack(fill="x")
            sliders.append(slider)
        self.canvas()
        update()

    def simulation(self):
        bar=ttk.Frame(self.panel)
        bar.pack(fill="x")
        case=ttk.Combobox(bar,state="readonly",values=[c.name for c in (*DEV,*TEST)],width=7)
        mode=ttk.Combobox(bar,state="readonly",values=["PD","PID"],width=6)
        case.set("T01")
        mode.set("PID")
        case.pack(side="left")
        mode.pack(side="left")
        self.speed=ttk.Combobox(bar,state="readonly",values=["0.5","1","2"],width=5)
        self.speed.set("1")
        self.speed.pack(side="right")
        self.info=ttk.Label(self.panel)
        self.info.pack(anchor="w")
        self.pose=(0,0)
        self.timeline=ttk.Scale(self.panel,from_=0,to=1,command=self.scrub)
        self.timeline.pack(fill="x")
        self.canvas()
        def run_case():
            self.pause()
            self.job=None
            self.current=next(c for c in (*DEV,*TEST) if c.name==case.get())
            self.result=simulate(self.current,self.frozen["gains"][mode.get()])
            self.timeline.configure(to=len(self.result["rows"])-1)
            self.timeline.set(0)
            self.scrub(0)
        ttk.Button(bar,text="Simulate",command=lambda:self.queue_simulation(run_case)).pack(side="left")
        ttk.Button(bar,text="Play",command=self.play).pack(side="left")
        ttk.Button(bar,text="Pause",command=self.pause).pack(side="left")
        ttk.Button(bar,text="Reset",command=lambda:(self.pause(),self.timeline.set(0))).pack(side="left")
        if self.result:
            self.timeline.configure(to=len(self.result["rows"])-1)
            self.timeline.set(0)
            self.scrub(0)

    def queue_simulation(self,callback):
        if self.job is None:
            self.info.configure(text="Computing one bounded trajectory…")
            self.job=self.root.after(10,callback)

    def scrub(self,value):
        if not self.result:
            return
        self.index=min(int(float(value)),len(self.result["rows"])-1)
        row=self.result["rows"][self.index]
        self.render(*row["q"])
        self.info.configure(text=f"{self.current.name} · {row['t']:.2f} s · {self.result['status']}")

    def play(self):
        if not self.result or self.timer is not None:
            return
        def frame():
            self.timer=None
            last=len(self.result["rows"])-1
            self.timeline.set(min(last,self.index+round(5*float(self.speed.get()))))
            if self.index<last:
                self.timer=self.root.after(50,frame)
        frame()

    def pause(self):
        if self.timer is not None:
            self.root.after_cancel(self.timer)
            self.timer=None

    def exports(self):
        def save():
            name=filedialog.asksaveasfilename(defaultextension=".csv",filetypes=[("Trajectory CSV","*.csv")])
            if name:
                try:
                    export_csv(name,self.result["rows"])
                except OSError as error:
                    messagebox.showerror("Export failed",str(error))
        ttk.Button(self.panel,text="Export current trajectory CSV",command=save,
                   state="normal" if self.result else "disabled").pack(anchor="w")
        self.text("Benchmark report: heldout.json\nFrozen protocol: frozen.json\n"
                  +"Mechanical reference: mechanical_reference.svg\n\n"
                  +(json.dumps([metrics(self.result,self.current,i) for i in (0,1)],indent=2)
                    if self.result else "Run a simulation to enable trajectory export."))

    def close(self):
        self.pause()
        if self.job is not None:
            self.root.after_cancel(self.job)
        self.root.destroy()


if __name__=="__main__":
    root=tk.Tk()
    App(root)
    root.mainloop()
