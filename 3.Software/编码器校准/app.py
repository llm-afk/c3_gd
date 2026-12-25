import os,threading,queue,time,datetime
from tkinter import Toplevel,Tk,Frame,Label,Button,StringVar,OptionMenu,messagebox,filedialog
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from tkinter.ttk import Combobox
from station import DEFAULT_PROFILE,profile_text
from live import Live
from station import PendingRestore,StartGate,CalibrationFailed,hardware,HERE,Path
from curves import Turns,COLORS,Spectrum,mark_request
import multiprocessing as mp
from matplotlib.figure import Figure
from matplotlib import rcParams
rcParams.update({"font.family":"Microsoft YaHei","axes.unicode_minus":False})
MODES=['仅检测三路','监测三路 · 校准 B','恢复原始 Flash','监测三路 · 校准 A','监测三路 · 同时校准 A/B']
DETECT,CALIBRATE,RESTORE,CAL_A,CAL_AB=MODES
CAL_MODES=(CALIBRATE,CAL_A,CAL_AB)
INK='#17384b'; BG='#edf3f6'
class SharedGate:
    def __init__(self):
        self.v=mp.Value('i',0)
        self.r=mp.Value('i',0)
        self.d=mp.Value('i',0)
    decision=property(lambda self:self.d.value,lambda self,x:setattr(self.d,'value',x))
    valid=property(lambda self:self.v.value,lambda self,x:setattr(self.v,'value',x))
    request=property(lambda self:self.r.value,lambda self,x:setattr(self.r,'value',x))

def worker(path,stop,gate,events,recovery):
    def show(k,v):events.put((k,v))
    def say(msg):
        with (path/'run.log').open('a',encoding='utf8') as f:f.write(time.strftime('%H:%M:%S ')+msg+'\n')
        show('note',msg)
    try:hardware(path,say,stop,gate or False,show,recovery)
    except PendingRestore as e:show('pending',(e.folder,e.uid))
    except CalibrationFailed:show('failed',None)
    except Exception as e:
        show('error',str(e))
        with (path/'run.log').open('a',encoding='utf8') as log:print(time.strftime('%H:%M:%S'),'异常',str(e),file=log)
    finally:show('end',None)

class App:
    def __init__(self,w):
        self.w=w;w.title('C3 GD   /   编码器校准');w.minsize(940,240);w.configure(bg=BG)
        self.pending=None;self.identity='';self.gate=None;self.busy=False;self.events=mp.Queue();self.stop=mp.Event()
        bar=Frame(w,bg=INK,padx=14,pady=9);bar.pack(fill='x')
        Label(bar,text='编码器校准',font=('Microsoft YaHei',17,'bold'),fg='white',bg=INK).pack(side='left')
        self.mode=StringVar(value=CALIBRATE)
        self.menu=OptionMenu(bar,self.mode,*MODES);self.menu.config(width=19,relief='flat');self.menu.pack(side='left',padx=12)
        def btn(text,func,color):
            b=Button(bar,text=text,command=func,bg=color,fg='white',relief='flat',width=12,pady=6)
            b.pack(side='right',padx=5);return b
        self.stopbtn=btn('请求停止',self.request_stop,'#b4413b')
        self.go=btn('开始',self.start,'#008780')
        btn('打开记录',lambda:os.startfile(self.path if hasattr(self,'path') else (HERE/'records' if (HERE/'records').is_dir() else HERE)),'#365c71')
        self.cards=[]
        fields=Frame(w,bg=BG);fields.pack(fill='x',padx=14,pady=10)
        for i in range(3):
            b=Label(fields,bg='white',fg=COLORS[i],font=('Microsoft YaHei',10,'bold'),pady=8)
            b.pack(side='left',expand=True,fill='x',padx=5);self.cards.append(b)
        self.channels(['待检测']*3)
        self.settings=Frame(w,bg=BG)
        self.profile_fields=[]
        for i,(axis,gain) in enumerate(DEFAULT_PROFILE):
            group=Frame(self.settings,bg='white',padx=8,pady=4)
            group.pack(side='left',fill='x',expand=True,padx=4)
            Label(group,text=('A / U2','B / U1')[i],fg=COLORS[i],bg='white',font=('Microsoft YaHei',10,'bold')).pack(side='left',padx=6)
            Label(group,text='增益轴',bg='white',fg=INK).pack(side='left',padx=4)
            ax=Combobox(group,values=('X','Y'),width=4,state='readonly')
            ax.current(axis-1);ax.pack(side='left')
            Label(group,text='增益 0x11',bg='white',fg=INK).pack(side='left',padx=7)
            val=Combobox(group,values=[f'0x{v:02X}' for v in range(256)],height=14,width=7,state='readonly')
            val.current(gain);val.pack(side='left')
            self.profile_fields.append((ax,val))
        self.phase=StringVar()
        self.banner=Label(w,textvariable=self.phase,bg='#dbeeea',fg='#065e5d',anchor='w',padx=10,pady=5,font=('Microsoft YaHei',10,'bold'))
        self.banner.pack(fill='x',padx=19)
        self.note=StringVar()
        Label(w,textvariable=self.note,bg=BG,fg=INK,anchor='w',font=('Microsoft YaHei',10)).pack(fill='x',padx=22,pady=4)
        self.area=Frame(w,bg='white')
        self.live=Live(self.area)
        self.live.pack(side='bottom',fill='x')
        self.canvas=None
        self.stopbtn.config(state='disabled')
        self.mode.trace_add('write',self.mode_changed)
        self.mode_changed()
        w.protocol('WM_DELETE_WINDOW',self.close);w.after(50,self.poll)
    def profile(self):
        return tuple((a.current()+1,g.current()) for a,g in self.profile_fields)
    def lock_profile(self,lock):
        for pair in self.profile_fields:
            for field in pair:field.configure(state='disabled' if lock else 'readonly')
    def mode_changed(self,*_):
        self.lane={CAL_A:0,CAL_AB:2}.get(self.mode.get(),1)
        self.target=('A','B','A/B')[self.lane]
        self.unit=('A / U2','B / U1','A / U2 + B / U1')[self.lane]
        self.mask=self.lane+1
        others=('B、C','A、C','C')[self.lane]
        mode=CALIBRATE if self.mode.get() in CAL_MODES else self.mode.get()
        self.settings.pack_forget()
        if mode==CALIBRATE:self.settings.pack(before=self.banner,fill='x',padx=15,pady=(0,6))
        self.go.config(text='连接检测' if mode==CALIBRATE else '执行')
        self.phase.set(f'{self.unit}    XY  ·  连接前可分别设置增益    |    10 A    600 rpm    |    10 kHz RTT    |    {others} 仅监测' if mode==CALIBRATE else mode)
        self.note.set({
            DETECT:'连接 J-Link 并退出其他调试工具。开始后自动备份、检测三路并恢复原程序，全程保持失能。',
            CALIBRATE:f'{self.unit}   XY · 滤波 0x88 · 迟滞 0     |     10 A · 600 rpm     |     {others} 仅监测',
            RESTORE:'选择原板的 backup.json，核对芯片 UID 后恢复整片主 Flash。'
        }[mode])
        self.channels(['待检测' if mode!=RESTORE else '不检测']*3)
        self.reset_plots()
        self.live.reset()
        self.success=False
        self.banner.config(bg='#dbeeea',fg='#065e5d')
        self.area.pack_forget()
        if mode==CALIBRATE:
            self.area.pack(expand=True,fill='both',padx=19,pady=10)
        height=min(980,self.w.winfo_screenheight()-90)
        self.w.minsize(940,640 if mode==CALIBRATE else 240)
        self.w.geometry(f'{min(1160,self.w.winfo_screenwidth()-24)}x{height if mode==CALIBRATE else 270}')
        self.live.config(height=135 if height<790 else 168)
        self.render(None)
    def reset_plots(self):
        self.ab_result=''
        self.plots={i:Turns(i) for i in (0,1) if self.mask&(1<<i)}
    def channels(self,labels):
        for i,b in enumerate(self.cards):b.config(text=['A    XY','B    XY','C    4Z'][i]+'     '+labels[i])
    def render(self,path):
        if self.mode.get() not in CAL_MODES:return
        if self.canvas:self.canvas.get_tk_widget().destroy()
        dual=len(self.plots)==2
        fig=Figure(figsize=(12,5),dpi=100)
        fig.subplots_adjust(left=.067,right=.978,top=.925,bottom=.103,hspace=.85,wspace=.22)
        axes=fig.subplots(3,len(self.plots),squeeze=False,height_ratios=[1.15,1,1])
        self.graphs={}
        for col,(i,plot) in enumerate(self.plots.items()):
            ax,mid,trend=axes[:,col]
            color=COLORS[i]
            for a in (ax,mid,trend):
                a.grid(color='#deeaef')
                a.tick_params(labelsize=8,colors=INK)
                for sp in a.spines.values():sp.set_visible(False)
            ax.set(xlim=(0,360),ylim=(-20,20),xticks=range(0,361,45),ylabel='相对误差 (°)')
            ax.set_title(f'{plot.name} / U{2-i}    等待匀速段',loc='left',color=color,fontsize=10)
            base,=ax.plot([],[],color='#7292aa',lw=1.4,label='校准前')
            line,=ax.plot([],[],color=color,lw=1.65,label='最新一圈')
            ax.legend(loc='upper right',ncol=2,frameon=False,fontsize=8,borderaxespad=.1)
            spectrum=Spectrum(mid,i,compact=dual)
            trend.set(xlim=(0,20),ylim=(0,20),xlabel='匀速段时间 (s)',ylabel='峰值 (°)')
            trend.set_title(plot.name+' 每圈最大绝对误差 · 含跟转偏差',loc='left',fontsize=9,color=INK)
            peaks,=trend.plot([],[],lw=1.3,color=color,marker='.',ms=2)
            self.graphs[i]=(ax,trend,base,line,spectrum,peaks)
        self.marked=set()
        self.canvas=FigureCanvasTkAgg(fig,master=self.area)
        self.canvas.get_tk_widget().pack(expand=True,fill='both')
        self.canvas.draw()
    def redraw(self):
        for i,plot in self.plots.items():
            h=plot.history
            if not h:continue
            ax,trend,base,line,spectrum,peaks=self.graphs[i]
            t,stage,peak,span,y=h[-1]
            x=[j+.5 for j in range(360)]
            if plot.base:base.set_data(x,plot.base[-1])
            line.set_data(x,y)
            spectrum.update(plot.dense[-1],plot.base_spectrum)
            ax.set_title(f'{plot.name} / U{2-i}   {stage} · 第 {len(h)} 圈   峰值 {peak:.2f}°   峰峰 {span:.2f}°',loc='left',color=COLORS[i],fontsize=9)
            m=max(5,5*(int(max(v[2] for v in h)/5)+1))
            ax.set_ylim(-m,1.35*m)
            sec=[(v[0]-h[0][0])/1e6 for v in h]
            if i not in self.marked and stage!='基线' and mark_request(trend,h):self.marked.add(i)
            peaks.set_data(sec,[v[2] for v in h])
            trend.set(xlim=(0,max(20,sec[-1]+1)),ylim=(0,m))
        self.canvas.draw_idle()
    def mtp_dialog(self,uid,status,deadline,options=2):
        gate=self.gate
        if self.lane==0 or not gate or gate.decision or self.stop.is_set() or time.monotonic()>=deadline:return
        names={1:'A',2:'B',3:'A/B'}[options]
        desc='    '.join(f"{'AB'[i]} / U{2-i}  0x72 = 0x{status[i]:02X}" for i in (0,1)) if self.lane==2 else f'B / U1    ·    0x72 = 0x{status:02X}'
        self.phase.set(f'已关桥    ·    {names} 未达标    ·    等待选择')
        dlg=self.mtp_window=Toplevel(self.w)
        dlg.title(f'{names} 校准未成功')
        dlg.transient(self.w)
        dlg.configure(bg='white')
        dlg.resizable(False,False)
        Label(dlg,text=f'是否将本次补偿写入 {names} 的 MTP？',bg='white',fg=INK,
              font=('Microsoft YaHei',14,'bold')).pack(padx=22,pady=(18,8),anchor='w')
        text=(f'板号 {uid[:8]}    ·    {desc}    ·    已关桥\n\n'
              '本次校准未达标。写入将保存当前补偿和寄存器配置，可能覆盖原值。\n'
              '恢复驱动器程序无法撤销。写入期间请保持供电和连接。')
        Label(dlg,text=text,bg='white',fg=INK,justify='left',font=('Microsoft YaHei',10)).pack(padx=22,anchor='w')
        buttons=Frame(dlg,bg='white');buttons.pack(fill='x',padx=22,pady=20)
        def decide(save=False):
            if self.gate is gate and not gate.decision:
                gate.decision=int(save) if save and not self.stop.is_set() and time.monotonic()<deadline else -1
            self.dismiss_mtp()
        for mask in (3,2,1):
            if (mask&options)!=mask:continue
            label={1:'A',2:'B',3:'A+B'}[mask]
            Button(buttons,text=f'写入 {label} MTP',command=lambda n=mask:decide(n if self.lane==2 else 1),
                   bg='#ad4627',fg='white',relief='flat',padx=10,pady=6).pack(side='right',padx=3)

        skip=Button(buttons,command=decide,relief='flat',padx=12,pady=6)
        skip.pack(side='right',padx=12)
        dlg.protocol('WM_DELETE_WINDOW',decide)
        dlg.bind('<Escape>',lambda _:decide())
        dlg.bind('<Return>',lambda _:decide())
        def count():
            if self.mtp_window is not dlg:return
            left=deadline-time.monotonic()
            if left<=0 or self.stop.is_set():decide();return
            skip.config(text=f'不写入（{int(left)+1}s）')
            dlg.after(250,count)
        count()
        if self.mtp_window is not dlg:return
        dlg.update_idletasks()
        dlg.geometry(f'+{max(0,self.w.winfo_rootx()+(self.w.winfo_width()-dlg.winfo_width())//2)}+{max(0,self.w.winfo_rooty()+(self.w.winfo_height()-dlg.winfo_height())//2)}')
        dlg.grab_set();skip.focus_set()

    def dismiss_mtp(self):
        dlg=getattr(self,'mtp_window',None)
        if dlg:
            self.mtp_window=None
            dlg.destroy()

    def request_stop(self):
        self.stop.set()
        self.go.config(state='disabled')
        self.phase.set('已请求停止，等待关桥和恢复原程序')
    def close(self):
        if self.busy:self.request_stop()
        else:self.w.destroy()
    def start(self,pending=None):
        if self.busy:
            gate=self.gate
            if not gate or (gate.valid&self.mask)!=self.mask or gate.request or self.stop.is_set():return
            mask=gate.valid&self.mask
            names='A / U2 与 B / U1 同时校准，两颗均可能写入 MTP' if self.lane==2 else f'仅 {self.unit}'
            self.confirming=True;self.go.config(state='disabled')
            ok=messagebox.askokcancel('开始校准',f'目标 {self.identity}    '+names+'\n'+profile_text(self.gate.params)+'\n10 A、600 rpm，最长 232 秒，输出约 74 圈。成功后可能自动写入编码器 MTP，恢复 MCU 无法撤销。确认电机固定、轴系脱开可连续旋转、人员隔离、供电散热和整机已验证可承受本次 10 A 持续负载、独立过流和过温保护有效、未接电机 NTC 时已确认独立绕组过温切断有效、有人值守能独立断电。',default='cancel')
            self.confirming=False
            if self.busy and gate is self.gate and not self.stop.is_set():
                if ok and mask==(gate.valid&self.mask):
                    gate.request=mask
                    self.go.config(text='校准中',state='disabled')
                else:self.go.config(state='normal' if gate.valid&self.mask else 'disabled')
            return
        mode=CALIBRATE if self.mode.get() in CAL_MODES else self.mode.get();recovery=None
        if pending:
            recovery,uid=pending
            mode=RESTORE
        elif mode==RESTORE:
            pick=filedialog.askopenfilename(title='选择原板备份清单',filetypes=[('backup.json','backup.json')])
            if not pick:return
            recovery=Path(pick).parent
        extra={DETECT:'只做静态检测，不发起运动或校准。',CALIBRATE:'自动检测 A / B / C。先备份、换刷并保持失能，点击开始并确认后才转动。',RESTORE:'将按备份覆盖同 UID 的全部 128 KiB Flash。'}[mode]
        if pending:
            extra=f'板号 {uid} 有未完成的恢复任务。\n备份 {recovery.name}\n核对原始备份及板号，仅在主 Flash 不一致时恢复。恢复后复位暂停，不自动开始校准。'
        if mode==CALIBRATE:extra=profile_text(self.profile())+'\n'+extra
        self.opening=True
        confirmed=messagebox.askokcancel('确认恢复原始 Flash' if pending else '确认工装模式',extra+'\n仅限匹配的 10 对极 GD32C103CB 台架。确认目标已失能、供电稳定、无其他控制端，允许暂停、复位和刷写。',default='cancel')
        self.opening=False
        if not confirmed:return
        self.phase.set('准备连接 J-Link    ·    请保持供电和连接')
        self.note.set('正在核对目标')
        self.banner.config(bg='#dbeeea',fg='#065e5d')
        self.path=HERE/'records'/(datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
        self.path.mkdir(parents=True)
        self.live.reset()
        self.success=False
        self.gate=SharedGate() if mode==CALIBRATE else None
        if self.gate:
            self.gate.lane=self.lane
            self.gate.params=self.profile()
        self.lock_profile(True)
        self.busy=True;self.stop.clear();self.stopbtn.config(state='normal')
        self.menu.config(state='disabled');self.go.config(state='disabled')
        self.channels(['待检测' if mode!=RESTORE else '不检测']*3);self.reset_plots();self.render(None)
        self.pending=None
        self.mtp_result=''
        self.outcome=''
        self.restored=False
        self.identity=''
        self.proc=mp.Process(target=worker,args=(self.path,self.stop,self.gate,self.events,recovery))
        try:self.proc.start()
        except Exception as exc:
            self.events.put(('error',str(exc)))
            self.events.put(('end',None))
    def poll(self):
        try:
            update_plot=False
            for _ in range(50):
                try:k,x=self.events.get_nowait()
                except queue.Empty:break
                if k=='ready' and self.gate and not self.gate.request and not getattr(self,'confirming',False):
                    self.go.config(text=f'开始校准 {self.target}',state='normal' if x==self.mask and not self.stop.is_set() else 'disabled')
                if k=='phase' and not self.stop.is_set():self.phase.set(x)
                if k=='live':
                    self.live.update_data(*x)
                    for plot in self.plots.values():
                        n=len(plot.history)
                        plot.feed(x[3])
                        if len(plot.history)>n:update_plot=True
                if k=='ab_result':self.ab_result=x
                if k=='mtp_prompt' and self.lane!=0:self.mtp_dialog(*x)
                if k=='mtp_close':self.dismiss_mtp()
                if k=='mtp_result':self.mtp_result=x
                if k=='done':self.success=True;self.outcome=f'{self.target} 校准成功，后测完成'
                if k=='failed':self.outcome=self.ab_result or f'{self.target} 校准未成功'
                if k=='channels':self.channels(x)
                if k=='note':
                    if x.startswith('目标 '):self.identity=x.split()[1][:8]
                    if x.startswith('正在恢复'):
                        self.phase.set('正在恢复原程序    ·    请勿断电或拔出 J-Link')
                        self.go.config(state='disabled')
                        self.stopbtn.config(state='disabled')
                    if x.startswith('128 KiB 已恢复'):self.restored=True
                    if x.startswith('已完成三路'):self.outcome='三路检测结束'
                    if x.startswith('未启动'):self.outcome='未启动校准'
                    if x.startswith(f'{self.target} 强拖'):self.go.config(text='校准中',state='disabled')
                    if not x[:1].isdigit() or '0x72' not in x:
                        self.note.set(x)
                    if x.startswith('失能监测中') or x.startswith(f'{self.target} 强拖'):
                        self.note.set(f'板号 {self.identity}    ·    {self.unit}    {profile_text(self.profile())}    滤波 0x88    |    10 A    600 rpm    |    最近 1 秒通信统计')
                if k=='pending':self.pending=x
                if k=='error':
                    self.outcome='已停止' if x=='已请求停止' else '任务中止'
                    self.note.set(x)
                    if x!='已请求停止':messagebox.showerror('工装提示',x)
                if k=='end':
                    self.dismiss_mtp()
                    self.gate=None;self.go.config(text='重新检测' if self.mode.get() in CAL_MODES else '执行')
                    self.busy=False;self.stopbtn.config(state='disabled');self.go.config(state='normal');self.menu.config(state='normal');self.lock_profile(False)
                    if self.restored:
                        self.phase.set((self.outcome+'    |    ' if self.outcome else '')+'原程序已恢复并校验    ·    复位暂停')
                        if getattr(self,'mtp_result',''):self.note.set(self.mtp_result)
                        elif self.outcome!='任务中止':self.note.set('已释放 J-Link。按现场规程重新上电，曲线及记录已保留。')
                    else:self.phase.set('未确认恢复，请查看提示和运行记录')
                    if self.ab_result or not self.restored or self.outcome in ('任务中止',f'{self.target} 校准未成功'):
                        self.banner.config(bg='#fce6d7',fg='#933e18')
                    for plot in self.plots.values():
                        folder=self.path/plot.name if self.lane==2 else self.path
                        if plot.history:
                            folder.mkdir(exist_ok=True)
                            plot.save(folder)
                    if self.pending:
                        entry=self.pending
                        self.pending=None
                        self.note.set('已匹配原板备份 '+entry[0].name+'，取消后可重新检测。')
                        self.start(entry)
            if update_plot:self.redraw()
            if self.busy and self.proc.exitcode not in (None,0) and self.events.empty():
                self.busy=False
                self.gate=None
                self.dismiss_mtp()
                self.phase.set('采集进程意外退出，请检查现场和原程序恢复状态')
                self.banner.config(bg='#fce6d7',fg='#933e18')
                self.stopbtn.config(state='disabled')
                self.go.config(text='重新检测',state='normal')
                self.menu.config(state='normal');self.lock_profile(False)
        except Exception as e:
            self.stop.set();self.note.set('绘图失败 · '+str(e))
        finally:self.w.after(50,self.poll)
if __name__=='__main__':
    mp.freeze_support()
    root=Tk();app=App(root);root.mainloop()


