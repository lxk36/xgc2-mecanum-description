#!/usr/bin/env python3
"""Reduce retained Nexus/Mecanum STL assets with Blender 4.5; units remain mm."""
import hashlib
import json
from pathlib import Path

import bmesh
import bpy
import numpy as np
from mathutils import Vector
from mathutils.bvhtree import BVHTree

PKG = Path(__file__).resolve().parents[1]
OUT = PKG / 'meshes/visual'
OUT.mkdir(parents=True, exist_ok=True)
bpy.ops.wm.read_factory_settings(use_empty=True)
DTYPE = np.dtype([('normal','<f4',(3,)),('vertices','<f4',(3,3)),('attribute','<u2')])
SOURCES = {'nexus_base_link':(1,1), 'mecanum_wheel_left':(.28,2),
           'mecanum_wheel_right':(.28,2), 'wheel_shaft':(1,4), 'urm04':(.3,4)}
report={'units':'millimetres','parts':{}}

def deviation(a,b):
    def tree(tri):
        return BVHTree.FromPolygons([Vector(v) for v in tri.reshape(-1,3)],
            [tuple(range(i,i+3)) for i in range(0,len(tri)*3,3)],all_triangles=True)
    trees=tree(a),tree(b);values=[]
    for src,target in [(a,trees[1]),(b,trees[0])]:
        v=src.reshape(-1,3)
        for p in v[::max(1,len(v)//5000)]:values.append(target.find_nearest(Vector(p))[3])
    return {'max_mm':max(values),'p99_mm':float(np.percentile(values,99)),'samples':len(values)}

for name,(ratio,instances) in SOURCES.items():
    source=PKG/'meshes'/(name+'.STL');raw=source.read_bytes()
    tri=np.frombuffer(raw,dtype=DTYPE,offset=84)['vertices'].astype(float)
    verts,index=np.unique(tri.reshape(-1,3),axis=0,return_inverse=True)
    mesh=bpy.data.meshes.new(name);mesh.from_pydata(verts.tolist(),[],index.reshape(-1,3).tolist())
    obj=bpy.data.objects.new(name,mesh);bpy.context.collection.objects.link(obj)
    bm=bmesh.new();bm.from_mesh(mesh)
    bmesh.ops.remove_doubles(bm,verts=list(bm.verts),dist=1e-4)
    bmesh.ops.dissolve_degenerate(bm,edges=list(bm.edges),dist=1e-5)
    bmesh.ops.recalc_face_normals(bm,faces=list(bm.faces));bm.to_mesh(mesh);bm.free()
    if ratio<1:
        bpy.context.view_layer.objects.active=obj
        mod=obj.modifiers.new('Reduce curved visual tessellation','DECIMATE');mod.ratio=ratio;mod.use_collapse_triangulate=True
        bpy.ops.object.modifier_apply(modifier=mod.name)
    obj.data.calc_loop_triangles()
    reduced=np.array([[tuple(obj.data.vertices[v].co) for v in t.vertices] for t in obj.data.loop_triangles])
    error=deviation(tri,reduced)
    if error['max_mm']>1.5:raise RuntimeError(f'{name} exceeds 1.5 mm sampled deviation: {error}')
    normals=np.cross(reduced[:,1]-reduced[:,0],reduced[:,2]-reduced[:,0]);normals/=np.linalg.norm(normals,axis=1)[:,None]
    data=np.zeros(len(reduced),dtype=DTYPE);data['normal']=normals;data['vertices']=reduced
    (OUT/(name+'.STL')).write_bytes(b'Generated reduced Mecanum visual'.ljust(80,b'\0')+len(data).to_bytes(4,'little')+data.tobytes())
    report['parts'][name]={'source_sha256':hashlib.sha256(raw).hexdigest(),'source_triangles':len(tri),'triangles':len(data),'instances':instances,'sampled_surface_deviation':error}
    print(name,json.dumps(report['parts'][name]),flush=True)
report['vehicle_triangles']=sum(p['triangles']*p['instances'] for p in report['parts'].values())+12
if report['vehicle_triangles']>=50000:raise RuntimeError('Mecanum exceeds 50k triangles')
(PKG/'modeling/geometry_report.json').write_text(json.dumps(report,indent=2)+'\n')
print('MECANUM_REDUCED',report['vehicle_triangles'],flush=True)
