from pathlib import Path
import json
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.font_manager import FontProperties
fp=FontProperties(fname='/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf')
base=Path(__file__).resolve().parent
data=[json.loads((base/n/'report.json').read_text()) for n in ('normal_local','publish','response','stack_ready')]
assert all(x['passed'] for x in data)
assert [len(x['switches']) for x in data]==[10,2,2,3]
for item in data:
    print(min(row['response_seconds'] for row in item['switches']), max(row['response_seconds'] for row in item['switches']))
rows=[r for item in data[:3] for r in item['switches']]
navy='#16324a'
plt.rcParams.update({'text.color':navy,'xtick.color':navy,'ytick.color':navy,'axes.labelcolor':navy})
fig,(a,b)=plt.subplots(1,2,figsize=(12,4.6),gridspec_kw={'width_ratios':[1.55,1]})
fig.subplots_adjust(left=.06,right=.98,bottom=.23,top=.78,wspace=.27)
fig.text(.04,.92,'Nav2    /map_server/load_map     |     2026-12-15',weight='bold',size=16)
for ax in (a,b):
    ax.set_axisbelow(True)
    ax.grid(axis='y',color='#e0e6ed')
    ax.spines[:].set_visible(False)
    ax.tick_params(length=0,pad=6)
a.set_title('独立进程　请求耗时与累计最大心跳间隔（秒）',loc='left',fontproperties=fp,size=12,pad=12)
a.bar(range(14),[r['response_seconds'] for r in rows],color=['#2774a6','#78b1cd']*5+['#9063b0']*2+['#d5873c']*2,width=.74)
a.axhline(4,c='#c44043',ls='--',lw=1.3)
a.text(.05,4.16,'4 s   bond timeout',color='#b63639',size=9)
a.plot(range(14),[r['max_heartbeat_gap_seconds'] for r in rows],color='#008066',marker='o',ms=4,lw=1.7)
a.set_xticks(range(14),[str(v) for v in range(1,15)])
a.set_ylim(0,5)
a.set_xlim(-.6,13.6)
fig.text(.06,.10,'1–10   4111×2815 / 6000×4000       11–12   Publish +4.5 s       13–14   Reply +4.5 s',size=9)
fig.text(.06,.043,'绿线为各组累计最大心跳间隔，均低于红色虚线所示的心跳超时阈值。',fontproperties=fp,size=9,color='#008066')
b.set_title('组件化导航　有效请求耗时（毫秒）',loc='left',fontproperties=fp,size=12,pad=12)
valid=data[-1]['switches']
bars=b.bar(range(3),[r['response_seconds']*1000 for r in valid],color='#128674',width=.58)
b.bar_label(bars,fmt='%.1f',padding=5)
b.set_xticks(range(3),[r['name']+'\n%d×%d'%tuple(r['global_costmap'][:2]) for r in valid],fontsize=9)
b.set_ylim(0,800)
fig.text(.62,.064,'下方为全局代价地图实测尺寸（栅格），均与目标一致。',fontproperties=fp,size=9)
fig.savefig(base.parent/'map_switch.png',dpi=140)
