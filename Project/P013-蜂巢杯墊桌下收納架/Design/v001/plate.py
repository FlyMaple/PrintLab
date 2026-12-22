"""使用本機 A1 設定，背板貼床、長邊沿 Y，生成兩組離線切片對照。"""
import json, sys, zipfile
from pathlib import Path
import trimesh as tm
import numpy as np
root=Path(__file__).resolve().parents[2]
d=Path(sys.argv[1])
cfg=json.loads(zipfile.ZipFile(root.parents[1]/'Runtime/poc/111.3mf').read('Metadata/project_settings.config'))
assert cfg['printer_settings_id']=='Bambu Lab A1 0.4 nozzle' and cfg['filament_settings_id'][0]=='Bambu PLA Matte @BBL A1'
mesh=tm.load_mesh(root/'Exports/v001/model.stl')
mesh.vertices=np.column_stack((14-mesh.vertices[:,2],mesh.vertices[:,0],52.5-mesh.vertices[:,1]))
assert mesh.is_volume
verts=''.join(f'<vertex x="{x:.6f}" y="{y:.6f}" z="{z:.6f}"/>' for x,y,z in mesh.vertices)
faces=''.join(f'<triangle v1="{a}" v2="{b}" v3="{c}"/>' for a,b,c in mesh.faces)
name='P013_v001_A1_PLA'
xml=f'''<?xml version="1.0" encoding="UTF-8"?>
<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02" xmlns:BambuStudio="http://schemas.bambulab.com/package/2021"><metadata name="Application">BambuStudio-02.00.00.00</metadata><metadata name="BambuStudio:3mfVersion">1</metadata><resources><object id="1" type="model" name="{name}"><mesh><vertices>{verts}</vertices><triangles>{faces}</triangles></mesh></object></resources><build><item objectid="1" transform="1 0 0 0 1 0 0 0 1 128 128 52.5" printable="1"/></build></model>'''
meta=f'''<config><object id="1"><metadata key="name" value="{name}"/><metadata key="extruder" value="1"/><metadata face_count="{len(mesh.faces)}"/><part id="1" subtype="normal_part"><metadata key="name" value="{name}"/><metadata key="matrix" value="1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"/></part></object><plate><metadata key="plater_id" value="1"/><metadata key="plater_name" value="{name}"/><model_instance><metadata key="object_id" value="1"/><metadata key="instance_id" value="0"/><metadata key="identify_id" value="1"/></model_instance></plate></config>'''
cfg.update(wall_loops='3',layer_height='0.2',initial_layer_print_height='0.2',brim_type='outer_and_inner',brim_width='9',brim_object_gap='0',enable_support='1',support_on_build_plate_only='0',support_interface_top_layers='3',support_top_z_distance='0.2',support_bottom_z_distance='0.2',support_filament='0',support_interface_filament='0',bridge_flow='0.85',bridge_speed='30',thick_bridges='0',default_acceleration='2500',travel_acceleration='4000',travel_speed='250',outer_wall_speed='60',inner_wall_speed='100',sparse_infill_density='15%',enable_prime_tower='0')
for mode in ['normal','tree','arachne']:
    folder=d/mode
    folder.mkdir(exist_ok=True)
    cfg.update(support_type='normal(auto)' if mode=='normal' else 'tree(auto)',wall_generator='arachne' if mode=='arachne' else 'classic')
    with zipfile.ZipFile(folder/'rack.3mf','w',zipfile.ZIP_DEFLATED) as z:
        template=zipfile.ZipFile(root/'Review/v001/original-geometry.3mf')
        for k in ('[Content_Types].xml','_rels/.rels'):z.writestr(k,template.read(k))
        z.writestr('3D/3dmodel.model',xml)
        z.writestr('Metadata/model_settings.config',meta)
        z.writestr('Metadata/project_settings.config',json.dumps(cfg))
