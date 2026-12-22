set -e
date -u +%FT%TZ
uname -srmo
cmake --version | head -1
g++ --version | head -1
python3 --version
git rev-parse HEAD
git status --short -- src/nav2_bringup/params/nav2_params{,_planner}.yaml
git -C src/navigation2 rev-parse HEAD
git -C src/navigation2 status --short -- nav2_planner
git -C src/navigation2 diff --check -- nav2_planner
sha256sum src/nav2_bringup/params/nav2_params{,_planner}.yaml src/navigation2/nav2_planner/{src/*.cpp,include/nav2_planner/*.hpp,test/*.cpp}
python3 - <<'PY'
from pathlib import Path
import yaml, xml.etree.ElementTree as ET
import os
for path in ['src/nav2_bringup/params/nav2_params.yaml','src/nav2_bringup/params/nav2_params_planner.yaml','src/navigation2/nav2_planner/doc/planner_server_params.example.yaml']:
    obj=yaml.safe_load(Path(path).read_text())['planner_server']['ros__parameters']
    cfg={key:value for key,value in obj.items() if key.startswith('corridor_')}
    print(path,cfg)
    assert cfg['corridor_intrusion_tol']==cfg['corridor_lateral_extension']==(0.4 if 'example' in path else 0.3)
    assert cfg['corridor_window_extension']==0.0
for name in ('test_dynamic_parameters','test_fast_path_corridor'):
    root=ET.parse(Path(os.environ['report'])/'raw'/('06-'+name+'.xml')).getroot()
    print(name,root.attrib)
    assert int(root.get('tests'))==len(root.findall('.//testcase'))
    assert all(t.get('result')=='completed' and not list(t) for t in root.findall('.//testcase'))
PY
date -u +%FT%TZ
