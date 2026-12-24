import os,threading,queue,time,datetime
from tkinter import Tk,Frame,Label,Button,StringVar,OptionMenu,messagebox,filedialog
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from station import hardware,HERE,Path
from curves import curves,draw,simulation,COLORS
MODES=['离线演示','仅检测三路','检测并校准 A / B','恢复原始 Flash']
INK='#17384b'; BG='#edf3f6'
class App:
    def __init__(self,w):
        self.w=w;w.title('C3 GD   /   编码器工装     ·     Demo');w.geometry('1120x830');w.minsize(930,710);w.configure(bg=BG)
        self.busy=False;self.events=queue.Queue();self.stop=threading.Event()
        bar=Frame(w,bg=INK,padx=20,pady=14);bar.pack(fill='x')
        Label(bar,text='编码器校准台',font=('Microsoft YaHei',17,'bold'),fg='white',bg=INK).pack(side='left')
        self.mode=StringVar(value=MODES[0])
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
        self.note=StringVar(value='离线演示不连接硬件。实机使用 J-Link，开始前请关闭其他调试工具。')
        Label(w,textvariable=self.note,bg=BG,fg=INK,anchor='w',font=('Microsoft YaHei',10)).pack(fill='x',padx=22,pady=4)
        self.area=Frame(w,bg='white');self.area.pack(expand=True,fill='both',padx=19,pady=10)
        self.canvas=None;self.pair=[None,None];self.render(None)
        w.protocol('WM_DELETE_WINDOW',self.close);w.after(50,self.poll)
    def channels(self,labels):
        for i,b in enumerate(self.cards):b.config(text=['A    XY','B    XY','C    4Z'][i]+'     '+labels[i])
    def render(self,path):
        if self.canvas:self.canvas.get_tk_widget().destroy()
        self.canvas=FigureCanvasTkAgg(draw(self.pair,path,self.mode.get()==MODES[0]),master=self.area)
        self.canvas.get_tk_widget().pack(expand=True,fill='both')
        self.canvas.draw()
    def close(self):
        if self.busy:self.stop.set();self.note.set('已请求停止，请等待 Flash 恢复结束')
        else:self.w.destroy()
    def start(self):
        if self.busy:return
        mode=MODES.index(self.mode.get());recovery=None
        if mode==3:
            pick=filedialog.askopenfilename(title='选择原板备份清单',filetypes=[('backup.json','backup.json')])
            if not pick:return
            recovery=Path(pick).parent
        if mode:
            extra=['','只做静态检测，不发起运动或校准。','7 A、100 rpm，最长约 232 秒，输出端约 13 圈。A/B 成功会自动写 MTP，恢复 MCU 无法撤销。确认电机固定、轴系脱开可连续旋转、人员隔离、承载与独立保护有效、有人值守能断电。','将按备份覆盖同 UID 的全部 128 KiB Flash。'][mode]
            if not messagebox.askokcancel('确认工装模式',extra+'\n仅限匹配的 10 对极 GD32C103CB 台架。确认目标已失能、供电稳定、无其他控制端，允许暂停、复位和刷写。',default='cancel'):return
        self.busy=True;self.stop.clear()
        self.path=HERE/'records'/(datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f')+('_sim' if not mode else ''))
        self.path.mkdir(parents=True)
        self.menu.config(state='disabled');self.go.config(state='disabled')
        self.channels(['待检测']*3);self.pair=[None,None];self.render(None)
        def show(key,value):self.events.put((key,value))
        def say(msg):
            with (self.path/'run.log').open('a',encoding='utf8') as f:f.write(time.strftime('%H:%M:%S ')+msg+'\n')
            show('note',msg)
        def work():
            try:
                if not mode:
                    data=simulation();say('模拟数据 · 无硬件连接')
                    show('channels',['模拟正常']*3);show('pre',(data,7));show('done',(data,7))
                else:hardware(self.path,say,self.stop,mode==2,show,recovery)
            except Exception as e:
                show('error',str(e))
            finally:show('end',None)
        threading.Thread(target=work,daemon=False).start()
    def poll(self):
        try:
            while not self.events.empty():
                k,x=self.events.get()
                if k=='channels':self.channels(x)
                if k=='note':self.note.set(x)
                if k in ('pre','done'):
                    self.pair[int(k=='done')]=curves(*x,k=='done')
                    self.render(self.path)
                if k=='error':
                    self.note.set('任务中止 · '+x);messagebox.showerror('工装提示',x)
                if k=='end':
                    self.busy=False;self.go.config(state='normal');self.menu.config(state='normal')
        except Exception as e:
            self.stop.set();self.note.set('绘图失败 · '+str(e))
        finally:self.w.after(50,self.poll)
if __name__=='__main__':
    root=Tk();app=App(root);root.mainloop()
