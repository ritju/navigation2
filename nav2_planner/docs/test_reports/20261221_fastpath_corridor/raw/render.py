"""Visualize LengthSweep output captured by CTest."""
from pathlib import Path
import re
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
import numpy as np

raw = Path(__file__).resolve().parent
status = ET.parse(raw/'06-test_fast_path_corridor.xml')
assert status.find(".//testcase[@name='LengthSweep']").attrib['result'] == 'completed'
rows = np.array([list(map(float, r.split(','))) for r in
                 re.findall('WINDOW_DATA,([^\\n]+)', (raw/'06_all.log').read_text())])
assert rows.shape == (60, 6)
zh = FontProperties(family='DejaVu Sans')
fig, ax = plt.subplots(figsize=(11, 4.9))
fig.subplots_adjust(left=.20, right=.95, bottom=.26, top=.69)
navy, red, green = '#142F47', '#C74836', '#008474'
def text(x, y, s, size=12, color=navy):
    fig.text(x, y, s, fontsize=size, fontweight='bold' if size>16 else 'normal', fontproperties=zh, color=color)
text(.046,.885,'FastPath  /  Staggered obstacles',21)
text(.046,.80,'Body 1.85 × 1.44 m     /     Intrusion 0.24 m     /     Threshold and side probe 0.30 m',12)
for i, extra in enumerate(sorted(set(rows[:,0]))):
    a = rows[rows[:,0] == extra]
    blocked = a[:,2].astype(bool)
    y = 1-i
    ax.scatter(a[:,1], [y]*len(a), c=np.where(blocked, red, green), s=105,
               marker='s', linewidth=0, zorder=3)
    boundary=1.85+2*extra
    ax.vlines(boundary,y-.23,y+.23,color=navy,linewidth=1.3)
    ax.text(boundary,y+.31,f'{boundary:.2f} m',ha='center',color=navy,fontsize=11)
    ax.text(0,y, f'{extra:.2f} m per end',fontproperties=zh,fontsize=12,
            ha='right',va='center',color=navy)
    ax.text(a[~blocked,1].min(),y-.34,f'{min(a[~blocked,1]):.1f} m first pass',
            color=green,fontproperties=zh,fontsize=11)
ax.set(xlim=(0,3.1),ylim=(-.58,1.6),yticks=[],xticks=np.arange(0,3.1,.5))
ax.grid(axis='x',color='#e0e8ec')
for k, sp in ax.spines.items():
    sp.set_visible(k=='bottom')
    sp.set_color('#c2ced9')
ax.tick_params(axis='x',colors=navy,length=0,pad=7)
ax.set_xlabel('Longitudinal separation between obstacles (m)',fontproperties=zh,
              fontsize=11,color=navy,labelpad=7)
text(.05,.054,'Red   Blocked',11,red)
text(.26,.054,'Green   Exempt',11,green)
text(.48,.054,'Vertical line = window length. Each square = one run.',10)
fig.savefig(raw.parent/'window.png',dpi=150,facecolor='white')
