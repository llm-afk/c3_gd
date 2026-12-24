import os,threading,queue,time,datetime
from tkinter import Tk,Frame,Label,Button,StringVar,OptionMenu,messagebox,filedialog
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from live import Live
from station import StartGate,CalibrationFailed,hardware,HERE,Path
from curves import curves,draw,COLORS
MODES=['仅检测三路','检测并校准 A / B','恢复原始 Flash']
DETECT,CALIBRATE,RESTORE=MODES
INK='#17384b'; BG='#edf3f6'
class App:
    def __init__(self,w):
        self.w=w;w.title('C3 GD   /   编码器工装');w.minsize(930,230);w.configure(bg=BG)
        self.gate=None;self.busy=False;self.events=queue.Queue();self.stop=threading.Event()
        bar=Frame(w,bg=INK,padx=20,pady=14);bar.pack(fill='x')
        Label(bar,text='编码器校准台',font=('Microsoft YaHei',17,'bold'),fg='white',bg=INK).pack(side='left')
        self.mode=StringVar(value=CALIBRATE)
        self.menu=OptionMenu(bar,self.mode,*MODES);self.menu.config(width=22,relief='flat');self.menu.pack(side='left',padx=26)
        def btn(text,func,color):
            b=Button(bar,text=text,command=func,bg=color,fg='white',relief='flat',width=12,pady=6)
            b.pack(side='right',padx=5);return b
        self.stopbtn=btn('请求停止',self.stop.set,'#b4413b')
        self.go=btn('开始',self.start,'#008780')
        btn('打开记录',lambda:os.startfile(self.path if hasattr(self,'path') else HERE),'#365c71')
        self.cards=[]
        fields=Frame(w,bg=BG);fields.pack(fill='x',padx=14,pady=10)
        for i in range(3):
            b=Label(fields,bg='white',fg=COLORS[i],font=('Microsoft YaHei',12,'bold'),pady=12)
            b.pack(side='left',expand=True,fill='x',padx=5);self.cards.append(b)
        self.channels(['待检测']*3)
        self.note=StringVar()
        Label(w,textvariable=self.note,bg=BG,fg=INK,anchor='w',font=('Microsoft YaHei',10)).pack(fill='x',padx=22,pady=4)
        self.area=Frame(w,bg='white')
        self.live=Live(self.area)
        self.live.pack(side='bottom',fill='x')
        self.canvas=None;self.pair=[None,None]
        self.stopbtn.config(state='disabled')
        self.mode.trace_add('write',self.mode_changed)
        self.mode_changed()
        w.protocol('WM_DELETE_WINDOW',self.close);w.after(50,self.poll);w.after(150,self.start)
    def mode_changed(self,*_):
        mode=self.mode.get()
        self.go.config(text='重新检测' if mode==CALIBRATE else '执行')
        self.note.set({
            DETECT:'连接 J-Link 并退出其他调试工具。开始后自动备份、检测三路并恢复原程序，全程保持失能。',
            CALIBRATE:'A / B   XY   ·   增益 0xA7 / 0xB4      C   4Z      检测通过后点击开始校准。',
            RESTORE:'选择原板的 backup.json，核对芯片 UID 后恢复整片主 Flash。'
        }[mode])
        self.channels(['待检测' if mode!=RESTORE else '不检测']*3)
        self.pair=[None,None]
        self.live.reset()
        self.area.pack_forget()
        if mode==CALIBRATE:
            self.area.pack(expand=True,fill='both',padx=19,pady=10)
        self.w.geometry('1120x860' if mode==CALIBRATE else '1120x250')
        self.render(None)
    def channels(self,labels):
        for i,b in enumerate(self.cards):b.config(text=['A    XY','B    XY','C    4Z'][i]+'     '+labels[i])
    def render(self,path):
        if self.mode.get()!=CALIBRATE:return
        if self.canvas:self.canvas.get_tk_widget().destroy()
        self.canvas=FigureCanvasTkAgg(draw(self.pair,path),master=self.area)
        self.canvas.get_tk_widget().pack(expand=True,fill='both')
        self.canvas.draw()
    def close(self):
        if self.busy:self.stop.set();self.note.set('已请求停止，请等待 Flash 恢复结束')
        else:self.w.destroy()
    def start(self):
        if self.busy:
            gate=self.gate
            if not gate or not gate.valid&3 or gate.request or self.stop.is_set():return
            mask=gate.valid&3
            names='A + B' if mask==3 else 'AB'[mask-1]
            self.go.config(state='disabled')
            ok=messagebox.askokcancel('开始校准',names+'   ·   10 A、150 rpm，最长 232 秒，输出约 19 圈。成功后自动写入编码器 MTP，恢复 MCU 无法撤销。确认电机固定、轴系脱开可连续旋转、人员隔离、承载与独立保护有效、有人值守能独立断电。',default='cancel')
            if self.busy and gate is self.gate and not self.stop.is_set():
                if ok and mask==(gate.valid&3):gate.request=mask
                else:self.go.config(state='normal' if gate.valid&3 else 'disabled')
            return
        mode=self.mode.get();recovery=None
        if mode==RESTORE:
            pick=filedialog.askopenfilename(title='选择原板备份清单',filetypes=[('backup.json','backup.json')])
            if not pick:return
            recovery=Path(pick).parent
        extra={DETECT:'只做静态检测，不发起运动或校准。',CALIBRATE:'自动检测 A / B / C。先备份、换刷并保持失能，点击开始并确认后才转动。',RESTORE:'将按备份覆盖同 UID 的全部 128 KiB Flash。'}[mode]
        if not messagebox.askokcancel('确认工装模式',extra+'\n仅限匹配的 10 对极 GD32C103CB 台架。确认目标已失能、供电稳定、无其他控制端，允许暂停、复位和刷写。',default='cancel'):return
        self.path=HERE/'records'/(datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
        self.path.mkdir(parents=True)
        self.live.reset()
        self.gate=StartGate() if mode==CALIBRATE else None
        self.busy=True;self.stop.clear();self.stopbtn.config(state='normal')
        self.menu.config(state='disabled');self.go.config(state='disabled')
        self.channels(['待检测' if mode!=RESTORE else '不检测']*3);self.pair=[None,None];self.render(None)
        def show(key,value):self.events.put((key,value))
        def say(msg):
            with (self.path/'run.log').open('a',encoding='utf8') as f:f.write(time.strftime('%H:%M:%S ')+msg+'\n')
            show('note',msg)
        def work():
            try:
                hardware(self.path,say,self.stop,self.gate or False,show,recovery)
            except CalibrationFailed:
                show('failed',None)
            except Exception as e:
                show('error',str(e))
            finally:show('end',None)
        threading.Thread(target=work,daemon=False).start()
    def poll(self):
        try:
            while not self.events.empty():
                k,x=self.events.get()
                if k=='ready':
                    self.go.config(text='开始',state='normal' if x else 'disabled')
                if k=='live':self.live.update_data(*x)
                if k=='failed':
                    self.note.set('校准未成功')
                    self.pair[1]=False
                    self.render(None)
                if k=='channels':self.channels(x)
                if k=='note':self.note.set(x)
                if k in ('pre','done'):
                    self.pair[int(k=='done')]=curves(*x,k=='done')
                    self.render(self.path)
                if k=='error':
                    self.note.set('任务中止 · '+x);messagebox.showerror('工装提示',x)
                if k=='end':
                    self.gate=None;self.go.config(text='重新检测' if self.mode.get()==CALIBRATE else '执行')
                    self.busy=False;self.stopbtn.config(state='disabled');self.go.config(state='normal');self.menu.config(state='normal')
        except Exception as e:
            self.stop.set();self.note.set('绘图失败 · '+str(e))
        finally:self.w.after(50,self.poll)
if __name__=='__main__':
    root=Tk();app=App(root);root.mainloop()
