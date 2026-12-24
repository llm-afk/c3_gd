from pathlib import Path
exec(open(Path(__file__).with_name('causeRev.py'),encoding='utf8').read().split("print('last',")[0])
v=m[k];a,b,c,x=[deg(v[:,i]) for i in (5,6,7,4)];x/=10
for n in ['FixedB10_242','FixedB20_242','FixedB30_242','FixedB20rev_484']:
 w,h,l=get(n);w=w[l]
 t=np.where(abs(np.diff(deg(w[:,5])))>512*scale)[0]
 print(n,len(t),t[:3],max(abs(np.diff(deg(w[:,5])))))
print('taps',c[-1]-c[2000],x[-1],b[-1]-b[2500],a[-1]-a[2500])
print('at anomaly',np.ptp(b[24800:25200]),np.ptp(c[24800:25200]),np.ptp(a[24800:25200]),np.ptp(x[24800:25200]))
print('bus',np.percentile(s[s[:,2]==3,11]*102.3/4095,[0,100]),'diag',hex(s[-1,18]))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
plt.rcParams.update({'font.family':'Microsoft YaHei','axes.unicode_minus':False,'text.color':'#17384b','axes.labelcolor':'#17384b','xtick.color':'#415f74','ytick.color':'#415f74','axes.spines.top':False,'axes.spines.right':False,'axes.edgecolor':'#afc1cd'})
fig,axes=plt.subplots(3,1,figsize=(10,7.8),layout='constrained')
fig.suptitle('反转加速停机复盘   /   20 A   ·   10 kHz',fontsize=16,fontweight='bold')
ax=axes[0]
clock=np.arange(len(v))/1e4
for val,name,col in [(x,'强拖指令','#17384b'),(a,'A','#008682'),(b,'B','#d76824'),(c*30.25*23/30,'C 折算转子趋势','#7953b1')]:
 ax.plot(clock,val-val[2500:3000].mean(),label=name,c=col,lw=1.5)
ax.set(xlim=(1.5,2.63),xlabel='强拖启动后 (s)',ylabel='展开角位移 (°)',ylim=(-1180,150))
ax.legend(ncol=2,loc='lower left',fontsize=9)
ax.set_title('A、B 先后偏离指令，C 仍沿原方向变化',loc='left',fontsize=11)
ax.axvline(2.116,c='#94a9bd',ls='--')
ax=axes[1]
ax.plot(clock[1:],np.diff(a),color='#008682',label='A')
ax.plot(clock[1:],np.diff(b),color='#d76824',label='B')
ax.axhline(512*scale,c='#b84b43',ls='--');ax.axhline(-512*scale,c='#b84b43',ls='--')
ax.set(xlim=(2.06,2.635),xlabel='强拖启动后 (s)',ylabel='相邻拍差值 (°)')
ax.set_title('虚线为 ±2.8125°，仅 B 参与跳变保护',loc='left',fontsize=11)
ax.legend(ncol=2,loc='lower left')
ax=axes[2]
u=m[j-18:j+6];tt=np.arange(-18,6)/10
for col,h,name in [('#008682',5,'A'),('#7953b1',7,'C'),('#d76824',6,'B')]:
 y=deg(u[:,h]);ax.plot(tt,y-y[17],'.-',color=col,label=name)
ax.axvspan(0,.1,color='#ffe0c4',alpha=.65)
ax.set(xlabel='相对 B 首次越限 (ms)',ylabel='相对上次有效值 (°)')
ax.set_title('B 首拍跳 18.56°，下一拍相对最后接受值累计偏离 46.10°',loc='left',fontsize=11)
ax.legend(ncol=3,loc='upper left')
for ax in axes:ax.grid(alpha=.22)
fig.savefig(Path(__file__).with_name('reverse-stop.png'),dpi=140)
