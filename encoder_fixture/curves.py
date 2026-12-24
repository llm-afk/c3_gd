"""Relative tracking error, not an absolute INL measurement."""
from station import rows,check,np
from matplotlib.figure import Figure
from matplotlib import rcParams
rcParams.update({'font.family':'Microsoft YaHei','axes.unicode_minus':False})
COLORS=['#008682','#d76824','#7355bd']
def curves(data,mask,post):
    m=rows(data)
    run=m[m[:,9]!=65535]
    check(len(run)>20000,'记录过短')
    t=run.copy().view('<u4')[:,0]
    check(np.all(np.diff(t)==1000),'RTT 有缺帧，停止误差评估')
    theta=np.unwrap(run[:,4].astype(float),period=65536)*36/65536
    start=np.flatnonzero(run[:,8]&64)[0]+150 if post else 5450
    end=start+15000
    check(end<=len(run) and (post or not np.any(run[start:end,8]&32)),'匀速窗口不足')
    result={}
    for k,ratio in enumerate((1,1,30/(23*30.25))):
        if not mask&(1<<k):continue
        ok=(run[start:end,8]&(1<<k))>0
        if ok.mean()<.995:continue
        x=theta[start:end][ok]*ratio
        y=np.unwrap(run[start:end,k+5][ok].astype(float),period=65536)*360/65536
        if abs(abs(y[-1]-y[0])/(x[-1]-x[0])-1)>.15 or np.max(abs(np.diff(y)))>8:continue
        ref=x*np.sign(y[-1]-y[0])
        mid=np.mean(y-ref)
        phase=(ref+mid)%360
        err=y-ref-mid
        bins=phase.astype(int)
        count=np.bincount(bins,minlength=360)
        if np.any(count==0):continue
        result[k]=(np.bincount(bins,weights=err,minlength=360)/count,max(abs(err)))
    return result
def draw(pair,path,sim):
    fig=Figure(figsize=(10.4,5.6),dpi=100,facecolor='white')
    axs=fig.subplots(2,1,sharex=True,sharey=True)
    for ax,group,title in zip(axs,pair,['校准前   /   ANLC 关闭','校准后   /   已成功的主编码器启用 ANLC']):
        ax.set_title(title,loc='left',fontsize=11,color='#19374a',pad=10)
        ax.grid(color='#dde6ec',linewidth=.65)
        for sp in ax.spines.values():sp.set_visible(False)
        ax.set_ylabel('相对误差 (°)')
        ax.set_xticks(range(0,361,45));ax.set_xlim(0,360)
        if not group:ax.text(.5,.45,'等待有效数据' if group is None else '没有可评估的完整周期',ha='center',transform=ax.transAxes,color='#8295a4')
        else:
            for i,(y,peak) in group.items():ax.plot(np.arange(360)+.5,y,color=COLORS[i],lw=1.6,label=f'{"ABC"[i]}   峰值 {peak:.2f}°')
            ax.legend(loc='lower right',bbox_to_anchor=(1,1),ncol=3,frameon=False,fontsize=9)
    axs[1].set_xlabel('各编码器参考单圈角度 (°)')
    fig.subplots_adjust(left=.084,right=.975,bottom=.165,top=.90,hspace=.42)
    fig.text(.085,.028,('模拟数据   ·   ' if sim else '')+'7 A   /   100 rpm     曲线按 1° 分箱平均，峰值取原始残差绝对值。参考为强拖指令折算，含跟转与传动误差。',fontsize=9,color='#4e6474')
    if path:
        fig.savefig(path/'compare.png',dpi=155)
        heads=['angle_deg'];columns=[np.arange(360)+.5]
        for key,group in zip(('before','after'),pair):
            for i,(y,_) in (group or {}).items():heads.append(key+'_'+'ABC'[i]);columns.append(y)
        np.savetxt(path/'compare.csv',np.column_stack(columns),delimiter=',',header=','.join(heads),comments='',fmt='%.6f')
    return fig
def simulation(mask=7):
    t=np.arange(45000)
    x=t*.600012
    m=np.zeros((len(t),10),dtype='<u2')
    m.view('<u4')[:,0]=t*1000
    m[:,4]=np.round((x*10%360)*65536/360).astype('<u2')
    m[:,8]=mask;m[21300:,8]|=32;m[25000:,8]|=64;m[:,9]=7000
    for i,ratio in enumerate([-1,1,-30/(23*30.25)]):
        a=ratio*x+80*i
        amp=np.where(t<25000,6-i*1.7,[.63,.94,2.6][i])
        raw=a+amp*(np.sin(np.deg2rad(2*a))+0.21*np.sin(np.deg2rad(5*a)))
        m[:,5+i]=np.round((raw%360)*65536/360).astype('<u2')
    return m.tobytes()
