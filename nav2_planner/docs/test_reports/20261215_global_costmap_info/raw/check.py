from pathlib import Path
import json, re
import matplotlib
matplotlib.use("Agg")
from matplotlib import pyplot as plt
base = Path(__file__).resolve().parent
report = json.loads((base/'stack/report.json').read_text())
log = (base/'stack/bringup.log').read_text()
assert report['passed'] and report['launch_exit'] == 0 and report['helper_exits'] == [0,0]
pattern = r'\[INFO\] .*?\[global_costmap\.global_costmap\]: StaticLayer: Resizing costmap to (\d+) X (\d+) at ([\d.]+) m/pix'
logged = [list(map(float,row)) for row in re.findall(pattern,log)]
rows = [report['initial']] + report['switches']
names = ['carto_turtle']+[r['name'] for r in report['switches']]
assert len(logged) == len(rows) == 4 and 'CRITICAL FAILURE' not in log
for label, vals, row in zip(names,logged,rows):
    print(label,vals,row['global_costmap'][:3])
    assert vals[:2] == row['global_costmap'][:2] and abs(vals[2]-row['global_costmap'][2]) < 1e-6
fig,ax=plt.subplots(figsize=(9,3.7))
for i, (color,label) in enumerate([('#137c75','Width'),('#365da5','Height')]):
    x = [j+(i-.5)*.22 for j in range(4)]
    bars=ax.bar(x,[r['global_costmap'][i] for r in rows],width=.2,color=color,label='GetCostmap  /  '+label)
    ax.bar_label(bars,padding=6)
    ax.scatter(x,[v[i] for v in logged],marker='_',s=330,color='#dc6629',linewidths=2.4,zorder=3,label='INFO  /  StaticLayer' if i==0 else None)
ax.set_xticks(range(4),[f'{n+1}   {name}' for n,name in enumerate(names)])
ax.set_ylabel('Grid cells')
ax.set_ylim(0,3050)
ax.set_title('Global costmap     |     0.05 m/cell',loc='left',fontweight='bold',pad=12)
ax.spines[:].set_visible(False)
ax.grid(axis='y',alpha=.18)
ax.set_axisbelow(True)
ax.legend(loc='upper left',frameon=False)
fig.tight_layout()
fig.savefig(base.parent/'global_costmap.png',dpi=120)
