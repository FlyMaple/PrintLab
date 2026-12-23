import React, {useCallback, useEffect, useRef, useState} from 'react';
import * as THREE from 'three';
import {GLTFLoader} from 'three/addons/loaders/GLTFLoader.js';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
import {RotateCcw, Move, Box, LoaderCircle, Maximize2, Minimize2, Scissors, Ruler, X, Play, Pause, FlaskConical, ArrowDownToLine, Trash2} from 'lucide-react';

function disposeObject(obj){
 obj.traverse(o=>{
  o.geometry?.dispose();
  if(o.material){
   (Array.isArray(o.material)?o.material:[o.material]).forEach(m=>{
    Object.values(m).forEach(v=>{if(v?.isTexture)v.dispose()});
    m.dispose();
   });
  }
 });
}

function resolvePartNode(hitObj,root){
 let cur=hitObj;
 while(cur&&cur!==root){
  if(cur.name&&!/^geometry_\d+$/i.test(cur.name)&&!/^mesh_\d+$/i.test(cur.name))return cur;
  cur=cur.parent;
 }
 return hitObj;
}

function forEachMaterial(root,fn){
 if(!root)return;
 root.traverse(o=>{
  if(!o.isMesh||!o.material)return;
  const mats=Array.isArray(o.material)?o.material:[o.material];
  mats.forEach(m=>fn(m,o));
 });
}

export default function ModelViewer({url,cover,name,interactive=true,preserveViewKey=''}){
 const host=useRef(null);
 const resetRef=useRef(null);
 const engineRef=useRef(null);
 const modelRef=useRef(null);
 const measureGroupRef=useRef(null);
 const clipPlaneRef=useRef(new THREE.Plane(new THREE.Vector3(0,-1,0),0));
 const lastViewKeyRef=useRef(null);
 const hasFramedRef=useRef(false);
 const modeRef=useRef({measure:false,physics:false,physicsTool:'weight',weightMassG:150,interactive:true});
 const selectedRef=useRef(null);
 const physicsRef=useRef(null);
 const physicsPausedRef=useRef(false);

 const [state,setState]=useState('loading');
 const [expanded,setExpanded]=useState(false);
 const [clipOpen,setClipOpen]=useState(false);
 const [clipAxis,setClipAxis]=useState('none'); // 'none' | 'x' | 'y' | 'z'
 const [clipFlip,setClipFlip]=useState(false);
 const [clipPercent,setClipPercent]=useState(50);
 const [bboxMm,setBboxMm]=useState({min:[0,0,0],max:[0,0,0]});
 const [measureMode,setMeasureMode]=useState(false);
 const [measurePts,setMeasurePts]=useState([]); // [{pos:[x,y,z]}]
 const [selectedPart,setSelectedPart]=useState(null); // {name,dims:[x,y,z]}
 const [physicsMode,setPhysicsMode]=useState(false);
 const [physicsStatus,setPhysicsStatus]=useState('idle'); // 'idle' | 'loading' | 'ready' | 'error'
 const [physicsPaused,setPhysicsPaused]=useState(false);
 const [physicsError,setPhysicsError]=useState('');
 const [physicsParts,setPhysicsParts]=useState(0);
 const [physicsTool,setPhysicsTool]=useState('weight'); // 'weight' | 'push'
 const [weightMassG,setWeightMassG]=useState(150);
 const [weightCount,setWeightCount]=useState(0);
 const [tiltDeg,setTiltDeg]=useState(0);
 const [autoTiltRunning,setAutoTiltRunning]=useState(false);
 const [tiltResult,setTiltResult]=useState(null);

 const clearHighlight=useCallback(()=>{
  const prev=selectedRef.current;
  if(prev){
   prev.meshes.forEach(({mesh,origMaterial,highlightMaterial})=>{
    mesh.material=origMaterial;
    highlightMaterial.dispose();
   });
   selectedRef.current=null;
  }
  setSelectedPart(null);
 },[]);

 const clearMeasure=useCallback(()=>{
  const group=measureGroupRef.current;
  if(group){
   while(group.children.length>0){
    const child=group.children[0];
    disposeObject(child);
    group.remove(child);
   }
  }
  setMeasurePts([]);
 },[]);

 const applyClip=useCallback((axis,flip,percent,bounds)=>{
  const model=modelRef.current;
  const eng=engineRef.current;
  if(!eng)return;
  if(axis==='none'||!model){
   eng.renderer.localClippingEnabled=false;
   forEachMaterial(model,m=>{
    m.clippingPlanes=[];
    if(m.userData?.origSide!==undefined){m.side=m.userData.origSide}
    m.needsUpdate=true;
   });
   return;
  }
  const idx=axis==='x'?0:axis==='y'?1:2;
  const minV=bounds.min[idx]/1000;
  const maxV=bounds.max[idx]/1000;
  const t=Math.max(0,Math.min(1,percent/100));
  const coord=minV+(maxV-minV)*t;
  const normal=new THREE.Vector3(0,0,0);
  normal.setComponent(idx,flip?1:-1);
  const constant=flip?-coord:coord;
  clipPlaneRef.current.set(normal,constant);
  eng.renderer.localClippingEnabled=true;
  forEachMaterial(model,m=>{
   if(m.userData.origSide===undefined){m.userData.origSide=m.side}
   m.side=THREE.DoubleSide;
   m.clippingPlanes=[clipPlaneRef.current];
   m.needsUpdate=true;
  });
 },[]);

 useEffect(()=>{modeRef.current={measure:measureMode,physics:physicsMode,physicsTool,weightMassG,interactive}},[measureMode,physicsMode,physicsTool,weightMassG,interactive]);
 useEffect(()=>{physicsPausedRef.current=physicsPaused},[physicsPaused]);

 const stopPhysics=useCallback(()=>{
  if(physicsRef.current){
   physicsRef.current.dispose();
   physicsRef.current=null;
  }
  setPhysicsMode(false);
  setPhysicsStatus('idle');
  setPhysicsPaused(false);
  setPhysicsError('');
  setPhysicsParts(0);
  setWeightCount(0);
  setTiltDeg(0);
  setAutoTiltRunning(false);
  setTiltResult(null);
 },[]);

 const togglePhysics=useCallback(async()=>{
  if(physicsMode){
   stopPhysics();
   return;
  }
  const model=modelRef.current;
  const eng=engineRef.current;
  if(!model||!eng)return;
  clearHighlight();
  clearMeasure();
  setMeasureMode(false);
  setClipOpen(false);
  setClipAxis('none');
  setPhysicsMode(true);
  setPhysicsStatus('loading');
  setPhysicsPaused(false);
  setPhysicsError('');
  try{
   const {createPhysicsSession}=await import('./physics.js');
   if(!modelRef.current||modelRef.current!==model||!engineRef.current)return;
   const session=await createPhysicsSession(model,eng.scene);
   physicsRef.current=session;
   setPhysicsParts(session.partCount);
   setPhysicsStatus('ready');
  }catch(err){
   setPhysicsStatus('error');
   setPhysicsError(err?.message||'物理引擎加载失败');
  }
 },[physicsMode,stopPhysics,clearHighlight,clearMeasure]);

 useEffect(()=>{
  if(!expanded)return;
  const prevOverflow=document.body.style.overflow;
  document.body.style.overflow='hidden';
  const onKey=e=>{if(e.key==='Escape')setExpanded(false)};
  window.addEventListener('keydown',onKey);
  return()=>{document.body.style.overflow=prevOverflow;window.removeEventListener('keydown',onKey)};
 },[expanded]);

 // Initialize WebGL renderer, camera, lights, and pointer interactions once.
 useEffect(()=>{
  const el=host.current;if(!el)return;
  let renderer,scene,camera,controls,frame,disposed=false;
  const raycaster=new THREE.Raycaster();
  const pointerDown={x:0,y:0,active:false};
  try{
   renderer=new THREE.WebGLRenderer({antialias:true,alpha:true,preserveDrawingBuffer:true});
   renderer.setPixelRatio(Math.min(window.devicePixelRatio,2));
   renderer.outputColorSpace=THREE.SRGBColorSpace;
   renderer.setClearColor(0,0);
   renderer.shadowMap.enabled=true;
   renderer.shadowMap.type=THREE.PCFSoftShadowMap;
   renderer.domElement.setAttribute('aria-label',`${name||'模型'} 三维模型，可拖动或用方向键旋转，用滚轮或加减键缩放`);
   renderer.domElement.setAttribute('role','img');
   renderer.domElement.tabIndex=interactive?0:-1;
   el.appendChild(renderer.domElement);

   scene=new THREE.Scene();
   camera=new THREE.PerspectiveCamera(35,1,0.001,1000);
   controls=new OrbitControls(camera,renderer.domElement);
   controls.enableDamping=true;controls.dampingFactor=.08;
   controls.enablePan=true;controls.screenSpacePanning=true;controls.enabled=interactive;
   controls.mouseButtons={LEFT:THREE.MOUSE.ROTATE,MIDDLE:THREE.MOUSE.PAN,RIGHT:THREE.MOUSE.PAN};
   controls.minPolarAngle=.05;controls.maxPolarAngle=Math.PI*.95;

   const renderHidden=()=>{if(document.hidden)renderer.render(scene,camera)};
   controls.addEventListener('change',renderHidden);

   scene.add(new THREE.HemisphereLight(0xffffff,0x8b9188,2.8));
   const key=new THREE.DirectionalLight(0xffffff,4);key.position.set(3,5,4);scene.add(key);
   const fill=new THREE.DirectionalLight(0xe7eddf,2);fill.position.set(-3,1,-2);scene.add(fill);

   const measureGroup=new THREE.Group();
   scene.add(measureGroup);
   measureGroupRef.current=measureGroup;

   engineRef.current={renderer,scene,camera,controls};

   const keyboard=e=>{
    if(!modeRef.current.interactive||!['ArrowLeft','ArrowRight','ArrowUp','ArrowDown','+','-','='].includes(e.key))return;
    e.preventDefault();
    const offset=camera.position.clone().sub(controls.target);
    const spherical=new THREE.Spherical().setFromVector3(offset);
    if(e.key==='ArrowLeft')spherical.theta-=.12;
    if(e.key==='ArrowRight')spherical.theta+=.12;
    if(e.key==='ArrowUp')spherical.phi=Math.max(.05,spherical.phi-.12);
    if(e.key==='ArrowDown')spherical.phi=Math.min(Math.PI*.95,spherical.phi+.12);
    if(e.key==='+'||e.key==='=')spherical.radius=Math.max(controls.minDistance,spherical.radius*.9);
    if(e.key==='-')spherical.radius=Math.min(controls.maxDistance,spherical.radius*1.1);
    camera.position.copy(controls.target).add(new THREE.Vector3().setFromSpherical(spherical));
    controls.update();
   };
   renderer.domElement.addEventListener('keydown',keyboard);

   const onPointerDown=e=>{
    if(e.button!==0)return;
    pointerDown.x=e.clientX;pointerDown.y=e.clientY;pointerDown.active=true;
   };
   const onPointerUp=e=>{
    if(!pointerDown.active||!modeRef.current.interactive)return;
    pointerDown.active=false;
    const dist=Math.hypot(e.clientX-pointerDown.x,e.clientY-pointerDown.y);
    if(dist>=5)return; // Ignore OrbitControls drag
    const model=modelRef.current;
    if(!model)return;
    const rect=renderer.domElement.getBoundingClientRect();
    const ndc=new THREE.Vector2(((e.clientX-rect.left)/rect.width)*2-1,-((e.clientY-rect.top)/rect.height)*2+1);
    raycaster.setFromCamera(ndc,camera);
    const hits=raycaster.intersectObject(model,true).filter(h=>h.object.isMesh);
    if(modeRef.current.physics){
     if(hits.length>0&&physicsRef.current){
      if(modeRef.current.physicsTool==='weight'){
       const count=physicsRef.current.dropWeightAt(hits[0].point,modeRef.current.weightMassG);
       setWeightCount(count);
      }else{
       physicsRef.current.pushAtHit(hits[0].object,hits[0].point,raycaster.ray.direction);
      }
     }
     return;
    }
    if(modeRef.current.measure){
     if(hits.length===0)return;
     const pt=hits[0].point.clone();
     const box=new THREE.Box3().setFromObject(model);
     const size=box.getSize(new THREE.Vector3());
     const radius=Math.max(size.x,size.y,size.z,.01)*0.015;
     setMeasurePts(prev=>{
      const group=measureGroupRef.current;
      let next=prev.length>=2?[]:prev;
      if(prev.length>=2&&group){
       while(group.children.length>0){const c=group.children[0];disposeObject(c);group.remove(c)}
      }
      if(group){
       const marker=new THREE.Mesh(new THREE.SphereGeometry(radius,16,12),new THREE.MeshBasicMaterial({color:0x3f6234,depthTest:false}));
       marker.position.copy(pt);marker.renderOrder=999;group.add(marker);
      }
      const updated=[...next,{pos:[pt.x,pt.y,pt.z]}];
      if(updated.length===2&&group){
       const a=new THREE.Vector3(...updated[0].pos),b=new THREE.Vector3(...updated[1].pos);
       const lineGeo=new THREE.BufferGeometry().setFromPoints([a,b]);
       const lineMat=new THREE.LineBasicMaterial({color:0x3f6234,depthTest:false});
       const line=new THREE.Line(lineGeo,lineMat);line.renderOrder=998;group.add(line);
      }
      return updated;
     });
     return;
    }
    // Part inspect selection
    clearHighlight();
    if(hits.length===0)return;
    const node=resolvePartNode(hits[0].object,model);
    const meshes=[];
    node.traverse(o=>{
     if(o.isMesh&&o.material&&!Array.isArray(o.material)&&o.material.emissive){
      const origMaterial=o.material;
      const highlightMaterial=origMaterial.clone();
      highlightMaterial.userData={...origMaterial.userData};
      highlightMaterial.clippingPlanes=origMaterial.clippingPlanes||[];
      highlightMaterial.emissive.setHex(0x3f6234);
      highlightMaterial.emissiveIntensity=0.35;
      o.material=highlightMaterial;
      meshes.push({mesh:o,origMaterial,highlightMaterial});
     }
    });
    selectedRef.current={meshes};
    const partBox=new THREE.Box3().setFromObject(node);
    const partSize=partBox.getSize(new THREE.Vector3());
    setSelectedPart({
     name:node.name||hits[0].object.name||'未命名零件',
     dims:[+(partSize.x*1000).toFixed(2),+(partSize.y*1000).toFixed(2),+(partSize.z*1000).toFixed(2)],
    });
   };
   const preventMiddleScroll=e=>{if(e.button===1)e.preventDefault()};
   renderer.domElement.addEventListener('mousedown',preventMiddleScroll);
   renderer.domElement.addEventListener('auxclick',preventMiddleScroll);
   renderer.domElement.addEventListener('pointerdown',onPointerDown);
   renderer.domElement.addEventListener('pointerup',onPointerUp);

   const resize=()=>{
    if(disposed)return;
    const w=el.clientWidth,h=el.clientHeight;
    renderer.setSize(w,h,false);
    camera.aspect=w/Math.max(h,1);
    camera.updateProjectionMatrix();
   };
   const observer=new ResizeObserver(resize);observer.observe(el);resize();

   let prevTime=performance.now();
   const tick=(now)=>{
    if(disposed)return;
    const dt=(now-prevTime)/1000;
    prevTime=now;
    if(physicsRef.current&&!physicsPausedRef.current){
     physicsRef.current.step(dt);
    }
    controls.update();
    renderer.render(scene,camera);
    frame=requestAnimationFrame(tick);
   };
   frame=requestAnimationFrame(tick);

   return()=>{
    disposed=true;
    cancelAnimationFrame(frame);
    observer.disconnect();
    renderer.domElement.removeEventListener('keydown',keyboard);
    renderer.domElement.removeEventListener('mousedown',preventMiddleScroll);
    renderer.domElement.removeEventListener('auxclick',preventMiddleScroll);
    renderer.domElement.removeEventListener('pointerdown',onPointerDown);
    renderer.domElement.removeEventListener('pointerup',onPointerUp);
    controls.removeEventListener('change',renderHidden);
    controls.dispose();
    if(physicsRef.current){physicsRef.current.dispose();physicsRef.current=null}
    if(modelRef.current){disposeObject(modelRef.current);modelRef.current=null}
    if(measureGroupRef.current){disposeObject(measureGroupRef.current);measureGroupRef.current=null}
    renderer.dispose();
    renderer.domElement.remove();
    engineRef.current=null;
    resetRef.current=null;
    hasFramedRef.current=false;
   };
  }catch{
   setState('error');
   renderer?.dispose();
  }
 },[interactive,clearHighlight]);

 useEffect(()=>{
  const eng=engineRef.current;
  if(!eng)return;
  eng.controls.enabled=interactive;
  eng.renderer.domElement.tabIndex=interactive?0:-1;
  eng.renderer.domElement.setAttribute('aria-label',`${name||'模型'} 三维模型，可拖动或用方向键旋转，用滚轮或加减键缩放`);
 },[interactive,name]);

 // Load or hot-reload GLB while preserving camera/clip state when preserveViewKey matches.
 useEffect(()=>{
  const eng=engineRef.current;
  if(!eng)return;
  if(!url){
   stopPhysics();
   if(modelRef.current){eng.scene.remove(modelRef.current);disposeObject(modelRef.current);modelRef.current=null}
   clearHighlight();clearMeasure();
   setState('empty');return;
  }
  let cancelled=false;
  const viewChanged=!hasFramedRef.current||lastViewKeyRef.current!==preserveViewKey;
  if(viewChanged){
   setState('loading');
   clearMeasure();
  }
  const loader=new GLTFLoader();
  loader.load(url,(g)=>{
   if(cancelled){disposeObject(g.scene);return}
   const model=g.scene;
   const box=new THREE.Box3().setFromObject(model);
   if(box.isEmpty()){disposeObject(model);setState('error');return}
   const size=box.getSize(new THREE.Vector3());
   const center=box.getCenter(new THREE.Vector3());
   model.position.sub(center);

   // Dispose previous physics session and model after new model is ready so hot-reload avoids flashing blank.
   stopPhysics();
   clearHighlight();
   if(modelRef.current){eng.scene.remove(modelRef.current);disposeObject(modelRef.current)}
   eng.scene.add(model);
   modelRef.current=model;

   const centeredBox=new THREE.Box3().setFromObject(model);
   const bounds={
    min:[+(centeredBox.min.x*1000).toFixed(2),+(centeredBox.min.y*1000).toFixed(2),+(centeredBox.min.z*1000).toFixed(2)],
    max:[+(centeredBox.max.x*1000).toFixed(2),+(centeredBox.max.y*1000).toFixed(2),+(centeredBox.max.z*1000).toFixed(2)],
   };
   setBboxMm(bounds);

   const scale=Math.max(size.x,size.y,size.z,.001);
   eng.camera.near=scale/100;eng.camera.far=scale*100;eng.camera.updateProjectionMatrix();
   eng.controls.minDistance=scale*.5;eng.controls.maxDistance=scale*10;

   const initial=new THREE.Vector3(scale*1.5,scale*1.1,scale*1.8);
   resetRef.current=()=>{eng.camera.position.copy(initial);eng.controls.target.set(0,0,0);eng.controls.update()};
   if(viewChanged){
    resetRef.current();
    hasFramedRef.current=true;
    lastViewKeyRef.current=preserveViewKey;
   }
   applyClip(clipAxis,clipFlip,clipPercent,bounds);
   eng.renderer.render(eng.scene,eng.camera);
   setState('ready');
  },undefined,()=>{if(!cancelled)setState('error')});
  return()=>{cancelled=true};
  // eslint-disable-next-line react-hooks/exhaustive-deps
 },[url,preserveViewKey]);

 useEffect(()=>{
  applyClip(clipAxis,clipFlip,clipPercent,bboxMm);
 },[clipAxis,clipFlip,clipPercent,bboxMm,applyClip]);

 const measureDistMm=measurePts.length===2
  ? (new THREE.Vector3(...measurePts[0].pos).distanceTo(new THREE.Vector3(...measurePts[1].pos))*1000).toFixed(2)
  : null;
 const clipAxisIdx=clipAxis==='x'?0:clipAxis==='y'?1:2;
 const clipCoordMm=clipAxis!=='none'
  ? (bboxMm.min[clipAxisIdx]+(bboxMm.max[clipAxisIdx]-bboxMm.min[clipAxisIdx])*(clipPercent/100)).toFixed(1)
  : '0.0';

 return <div className={`model-viewer model-${state}${expanded?' model-fullscreen':''}${measureMode?' model-measuring':''}`}>
   <div ref={host} className="model-canvas"/>
   {expanded&&<div className="model-fullscreen-title">{name}</div>}
   {(state==='empty'||state==='error')&&(cover?<img className="model-fallback" src={cover} alt={`${name} 模型预览`}/>:<div className="model-empty"><Box size={48} strokeWidth={1}/><span>{state==='error'?'三维预览暂不可用':'模型预览待生成'}</span></div>)}
   {state==='loading'&&<div className="model-loading"><LoaderCircle className="spin" size={22}/><span>载入模型</span></div>}
   {state==='ready'&&interactive&&<>
     {selectedPart&&!measureMode&&<div className="model-overlay-chip model-part-chip"><div><strong>{selectedPart.name}</strong><span>{selectedPart.dims[0]} × {selectedPart.dims[1]} × {selectedPart.dims[2]} mm</span></div><button type="button" onClick={clearHighlight} title="取消选中"><X size={14}/></button></div>}
     {measureMode&&<div className="model-overlay-chip model-measure-chip"><div><strong>{measureDistMm!==null?`表面点距：${measureDistMm} mm`:`点选模型表面（已选 ${measurePts.length}/2 点）`}</strong><span>测量值为三角面表面距离，非特征中心距</span></div>{measurePts.length>0&&<button type="button" onClick={clearMeasure} title="清除量距"><X size={14}/></button>}</div>}
     {clipOpen&&<div className="model-clip-panel">
       <div className="model-clip-axes">
         {[['none','关'],['x','X'],['y','Y'],['z','Z']].map(([axis,label])=><button key={axis} type="button" className={clipAxis===axis?'selected':''} onClick={()=>setClipAxis(axis)}>{label}</button>)}
         {clipAxis!=='none'&&<button type="button" className={clipFlip?'selected':''} onClick={()=>setClipFlip(v=>!v)}>反向</button>}
       </div>
       {clipAxis!=='none'&&<>
         <label className="model-clip-slider"><span>{clipAxis.toUpperCase()} = {clipCoordMm} mm</span><input type="range" min="0" max="100" step="1" value={clipPercent} onChange={e=>setClipPercent(Number(e.target.value))}/></label>
         <small className="model-clip-note">剖面仅显示外壳内壁（无封口）</small>
       </>}
     </div>}
     {physicsMode&&<div className="model-physics-panel">
       <div className="model-physics-head">
         <strong>重心 / 载重 / 倾倒测试{physicsStatus==='ready'?` · ${physicsParts} 件`:''}</strong>
         <button type="button" onClick={stopPhysics} title="退出物理模拟"><X size={14}/></button>
       </div>
       {physicsStatus==='loading'&&<div className="model-physics-loading"><LoaderCircle className="spin" size={14}/><span>加载 Rapier 物理引擎…</span></div>}
       {physicsStatus==='error'&&<p className="model-physics-error">{physicsError||'物理引擎加载失败'}</p>}
       {physicsStatus==='ready'&&<>
         <div className="model-physics-row">
           <span className="model-physics-label">点击模式</span>
           <div className="model-clip-axes">
             <button type="button" className={physicsTool==='weight'?'selected':''} onClick={()=>setPhysicsTool('weight')}>放配重</button>
             <button type="button" className={physicsTool==='push'?'selected':''} onClick={()=>setPhysicsTool('push')}>推力</button>
           </div>
           {physicsTool==='weight'&&<div className="model-clip-axes">
             {[50,150,300].map(g=><button key={g} type="button" className={weightMassG===g?'selected':''} onClick={()=>setWeightMassG(g)}>{g}g</button>)}
           </div>}
         </div>
         <div className="model-physics-tilt">
           <label className="model-clip-slider">
             <span>桌面倾角：{tiltDeg.toFixed(1)}°</span>
             <input type="range" min="0" max="45" step="0.5" value={tiltDeg} onChange={e=>{const v=Number(e.target.value);setAutoTiltRunning(false);setTiltResult(null);setTiltDeg(v);physicsRef.current?.setTiltDeg(v)}}/>
           </label>
           <div className="model-physics-btns">
             <button type="button" className={autoTiltRunning?'is-running':''} onClick={()=>{
               if(autoTiltRunning){physicsRef.current?.stopAutoTilt();setAutoTiltRunning(false);return}
               setPhysicsPaused(false);
               setTiltResult(null);
               setAutoTiltRunning(true);
               physicsRef.current?.startAutoTilt(st=>{
                 setTiltDeg(st.tiltDeg);
                 if(st.done){
                   setAutoTiltRunning(false);
                   setTiltResult(st.tipped?`临界倾倒角：${st.criticalAngleDeg.toFixed(1)}°`:'45° 内未倾倒');
                 }
               });
             }}>{autoTiltRunning?'停止测量':'自动测倾倒角'}</button>
             {weightCount>0&&<button type="button" onClick={()=>{physicsRef.current?.clearWeights();setWeightCount(0)}}><Trash2 size={13}/>清除配重 ({weightCount})</button>}
           </div>
           {tiltResult&&<div className="model-physics-result">{tiltResult}</div>}
         </div>
         <div className="model-physics-btns">
           <button type="button" onClick={()=>{setTiltDeg(0);setAutoTiltRunning(false);setTiltResult(null);physicsRef.current?.reset(0.025,false)}} title="抬高 25mm 后自由落体"><ArrowDownToLine size={13}/>落下测试</button>
           <button type="button" onClick={()=>setPhysicsPaused(v=>!v)}>{physicsPaused?<><Play size={13}/>继续</>:<><Pause size={13}/>暂停</>}</button>
           <button type="button" onClick={()=>{setTiltDeg(0);setAutoTiltRunning(false);setTiltResult(null);setWeightCount(0);physicsRef.current?.reset(0,true)}}><RotateCcw size={13}/>重置</button>
         </div>
         <small className="model-clip-note">红点为计算重心与底面投影 · 刚体凸包近似，供重心/载重/倾倒初测（非结构强度 FEA）</small>
       </>}
     </div>}
     <div className="model-hint"><Move size={14}/> {physicsMode?(physicsTool==='weight'?`点击模型上方落下 ${weightMassG}g 配重 · 拖动旋转`:'点击模型表面施加推力 · 拖动旋转'):(measureMode?'点击模型拾取量距点':(expanded?'左键旋转 · 中/右键平移 · 滚轮缩放 · 点击零件 · Esc 退出':'左键旋转 · 中/右键平移 · 滚轮缩放 · 点击零件'))}</div>
     <div className="model-actions">
       <button type="button" className={`icon-button model-action-btn${physicsMode?' active':''}`} onClick={togglePhysics} title="物理模拟（Try it）"><FlaskConical size={16}/></button>
       <button type="button" className={`icon-button model-action-btn${clipOpen||clipAxis!=='none'?' active':''}`} onClick={()=>{if(physicsMode)stopPhysics();setClipOpen(v=>!v)}} title="剖切面"><Scissors size={16}/></button>
       <button type="button" className={`icon-button model-action-btn${measureMode?' active':''}`} onClick={()=>{if(physicsMode)stopPhysics();setMeasureMode(v=>{if(v)clearMeasure();else clearHighlight();return !v})}} title="两点量距"><Ruler size={16}/></button>
       <button type="button" className="icon-button model-action-btn" onClick={()=>resetRef.current?.()} title="重置视角"><RotateCcw size={16}/></button>
       <button type="button" className="icon-button model-action-btn" onClick={()=>setExpanded(v=>!v)} title={expanded?'退出全屏 (Esc)':'全屏预览'}>{expanded?<Minimize2 size={16}/>:<Maximize2 size={16}/>}</button>
     </div>
   </>}
   {state==='error'&&cover&&<span className="model-hint">静态预览 · 三维模型加载失败</span>}
 </div>
}
