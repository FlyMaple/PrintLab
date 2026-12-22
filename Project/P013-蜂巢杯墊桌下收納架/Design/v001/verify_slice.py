"""檢查 Bambu Studio 匯出與重切的列印路徑、兩側支撐介面及首層。"""
from pathlib import Path
import sys,re,zipfile,json,hashlib
import numpy as np
p=Path(sys.argv[1])
z=zipfile.ZipFile(p/'result.3mf')
assert z.testzip() is None
raw=z.read('Metadata/plate_1.gcode')
assert raw==(p/'plate_1.gcode').read_bytes()
assert hashlib.md5(raw).hexdigest()==z.read('Metadata/plate_1.gcode.md5').decode().strip().lower()
config=json.loads(z.read('Metadata/project_settings.config'))
for k,v in dict(printer_settings_id='Bambu Lab A1 0.4 nozzle',support_type='tree(auto)',enable_support='1',wall_generator='arachne',curr_bed_type='Textured PEI Plate',layer_height='0.2',wall_loops='3',brim_width='9').items():
    assert config[k]==v
assert config['filament_settings_id'][0]=='Bambu PLA Matte @BBL A1'
info=z.read('Metadata/slice_info.config').decode()
assert 'key="outside" value="false"' in info and 'key="support_used" value="true"' in info
assert set(re.findall('<warning msg="(.*?)"',info))<={'not_support_traditional_timelapse'}
def paths(data):
    lines=[]
    h=0
    feature='Custom'
    for line in data.decode().splitlines():
        if line.startswith('; Z_HEIGHT:'):h=float(line.split()[-1])
        if line.startswith('; FEATURE:'):feature=line[11:]
        if h and feature!='Custom' and line.startswith(('G1 ','G2 ','G3 ')) and ' E' in line and ' X' in line and ' Y' in line:
            a=dict(re.findall(r'([XYE])([-.0-9]+)',line))
            if float(a['E'])>0:lines.append((h,feature,float(a['X']),float(a['Y'])))
    return lines
items=paths(raw)
assert items==paths((p/'verify/plate_1.gcode').read_bytes())
assert len({a[0] for a in items})==525
for label,test in [('all',lambda h,f:True),('brim',lambda h,f:h==.2 and f=='Brim'),('contact',lambda h,f:h==40.8 and f=='Support interface'),('ledge',lambda h,f:h==41.2 and not f.startswith('Support'))]:
    xy=np.array([(x,y) for h,f,x,y in items if test(h,f)])
    print(label,len(xy),xy.min(0),xy.max(0))
    assert xy.min()>10 and xy.max()<246
    if label in ['contact','ledge']:
        for sign in (-1,1):
            side=xy[(xy[:,1]-128)*sign>33]
            print(sign,side.min(0),side.max(0))
            assert side[:,0].min()<116 and side[:,0].max()>127
