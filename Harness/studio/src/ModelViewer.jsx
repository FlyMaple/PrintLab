import React, {useCallback, useEffect, useRef, useState} from 'react';
import * as THREE from 'three';
import {GLTFLoader} from 'three/addons/loaders/GLTFLoader.js';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
import {RotateCcw, Move, Box, LoaderCircle, Maximize2, Minimize2, Scissors, Ruler, X, Play, Pause, FlaskConical, ArrowDownToLine, Trash2, Palette, Copy, Check, Layers, Eye, EyeOff, Camera} from 'lucide-react';

const PLA_SWATCHES=[
 {id:'default',label:'原色',hex:null},
 {id:'sage',label:'鼠尾草綠',hex:'#6c8468'},
 {id:'charcoal',label:'霧面炭黑',hex:'#373b40'},
 {id:'ivory',label:'暖陶白',hex:'#ebe7df'},
 {id:'ice',label:'冰川藍',hex:'#6484a3'},
];

function disposeObject(obj){
 obj.traverse(o=>{
  o.geometry?.dispose();
  const mats=new Set();
  const collect=m=>{if(m)(Array.isArray(m)?m:[m]).forEach(x=>x&&mats.add(x))};
  collect(o.material);
  collect(o.userData?.origMaterial);
  collect(o.userData?.swatchMaterial);
  mats.forEach(m=>{
   Object.values(m).forEach(v=>{if(v?.isTexture)v.dispose()});
   m.dispose();
  });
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

export default function ModelViewer({url,cover,name,interactive=true,preserveViewKey='',projectId='',revision=''}){
 const host=useRef(null);
 const resetRef=useRef(null);
 const engineRef=useRef(null);
 const modelRef=useRef(null);
 const studioFloorRef=useRef(null);
 const keyLightRef=useRef(null);
 const scaleRef=useRef(0.1);
 const modelCenterRef=useRef(new THREE.Vector3());
 const measureGroupRef=useRef(null);
 const clipPlaneRef=useRef(new THREE.Plane(new THREE.Vector3(0,-1,0),0));
 const lastViewKeyRef=useRef(null);
 const hasFramedRef=useRef(false);
 const modeRef=useRef({measure:false,physics:false,physicsTool:'weight',weightMassG:150,interactive:true});
 const selectedRef=useRef(null);
 const physicsRef=useRef(null);
 const physicsPausedRef=useRef(false);
 const motionRef=useRef(null);

 const [state,setState]=useState('loading');
 const [motion,setMotion]=useState(null);
 const [motionAngle,setMotionAngle]=useState(0);
 const [expanded,setExpanded]=useState(false);
 const [clipOpen,setClipOpen]=useState(false);
 const [clipAxis,setClipAxis]=useState('none'); // 'none' | 'x' | 'y' | 'z'
 const [clipFlip,setClipFlip]=useState(false);
 const [clipPercent,setClipPercent]=useState(50);
 const [bboxMm,setBboxMm]=useState({min:[0,0,0],max:[0,0,0]});
 const [measureMode,setMeasureMode]=useState(false);
 const [measurePts,setMeasurePts]=useState([]); // [{pos:[x,y,z]}]
 const [selectedPart,setSelectedPart]=useState(null); // {name,dims:[x,y,z],hitMm:[x,y,z]}
 const [copiedNote,setCopiedNote]=useState(false);
 const [colorOpen,setColorOpen]=useState(false);
 const [colorHex,setColorHex]=useState(null);
 const [partsOpen,setPartsOpen]=useState(false);
 const [partsList,setPartsList]=useState([]); // [{id,name,dims,visible}]
 const [explodePct,setExplodePct]=useState(0);
 const partsRef=useRef([]); // [{id,name,node,dims,origPos,explodeDir,visible}]
 const [physicsMode,setPhysicsMode]=useState(false);
 const [physicsStatus,setPhysicsStatus]=useState('idle'); // 'idle' | 'loading' | 'ready' | 'error'
 const [physicsPaused,setPhysicsPaused]=useState(false);
 const [physicsError,setPhysicsError]=useState('');
 const [physicsParts,setPhysicsParts]=useState(0);
 const [physicsMultiPart,setPhysicsMultiPart]=useState(false);
 const [lockCompound,setLockCompound]=useState(false);
 const [physicsTool,setPhysicsTool]=useState('weight'); // 'weight' | 'grab' | 'push'
 const [weightMassG,setWeightMassG]=useState(150);
 const [weightCount,setWeightCount]=useState(0);
 const [tiltDeg,setTiltDeg]=useState(0);
 const [autoTiltRunning,setAutoTiltRunning]=useState(false);
 const [tiltResult,setTiltResult]=useState(null);
 const [physicsJoints,setPhysicsJoints]=useState([]);
 const [jointTargets,setJointTargets]=useState({});
 const [jointMotors,setJointMotors]=useState({});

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
  setCopiedNote(false);
 },[]);

 const applyColorSwatch=useCallback((model,hex)=>{
  if(!model)return;
  model.traverse(o=>{
   if(!o.isMesh||!o.material)return;
   if(!o.userData.origMaterial){o.userData.origMaterial=o.material}
   if(o.userData.swatchMaterial){
    o.userData.swatchMaterial.dispose();
    o.userData.swatchMaterial=null;
   }
   if(!hex){
    o.material=o.userData.origMaterial;
   }else{
    const hasNormals=Boolean(o.geometry?.attributes?.normal);
    const mat=new THREE.MeshStandardMaterial({
     color:new THREE.Color(hex),
     roughness:0.58,
     metalness:0.05,
     flatShading:!hasNormals||Boolean(o.userData.origMaterial?.flatShading),
    });
    o.userData.swatchMaterial=mat;
    o.material=mat;
   }
  });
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
  setPhysicsMultiPart(false);
  setWeightCount(0);
  setTiltDeg(0);
  setAutoTiltRunning(false);
  setTiltResult(null);
  setPhysicsJoints([]);
  setJointTargets({});
  setJointMotors({});
 },[]);

 const selectMotion=useCallback(index=>{
  const motionState=motionRef.current;
  if(!motionState)return;
  motionState.mixer.stopAllAction();
  const active=motionState.options[index];
  motionState.action=motionState.mixer.clipAction(active.clip).reset().play();
  motionState.action.paused=true;
  motionState.mixer.update(0);
  motionState.active=active;
  setMotionAngle(0);
  setMotion({active,index,options:motionState.options});
 },[]);

 const startPhysicsSession=useCallback(async(compoundFlag)=>{
  const model=modelRef.current;
  const eng=engineRef.current;
  if(!model||!eng)return;
  if(physicsRef.current){
   physicsRef.current.dispose();
   physicsRef.current=null;
  }
  selectMotion(0);
  setPhysicsMode(true);
  setPhysicsStatus('loading');
  setPhysicsPaused(false);
  setPhysicsError('');
  setWeightCount(0);
  setTiltDeg(0);
  setAutoTiltRunning(false);
  setTiltResult(null);
  setPhysicsJoints([]);
  setJointTargets({});
  setJointMotors({});
  try{
   let physicsSpec=null;
   if(projectId){
    try{
     const r=await fetch(`/api/projects/${encodeURIComponent(projectId)}/physics`,{cache:'no-store'});
     if(r.ok)physicsSpec=await r.json();
    }catch{physicsSpec=null}
   }
   const {createPhysicsSession}=await import('./physics.js');
   if(!modelRef.current||modelRef.current!==model||!engineRef.current)return;
   const session=await createPhysicsSession(model,eng.scene,{
    lockCompound:compoundFlag,
    physicsSpec,
    modelCenterOffset:modelCenterRef.current,
   });
   physicsRef.current=session;
   setPhysicsParts(session.partCount);
   setPhysicsMultiPart(session.multiPartCapable);
   setLockCompound(session.lockCompound);
   setPhysicsJoints(session.joints||[]);
   setPhysicsStatus('ready');
  }catch(err){
   setPhysicsStatus('error');
   setPhysicsError(err?.message||'物理引擎載入失敗');
  }
 },[projectId,selectMotion]);

 const applyExplode=useCallback((pct)=>{
  const clamped=Math.max(0,Math.min(100,Number(pct)||0));
  setExplodePct(clamped);
  const amount=(clamped/100)*scaleRef.current*0.65;
  partsRef.current.forEach(item=>{
   item.node.position.copy(item.origPos).addScaledVector(item.explodeDir,amount);
  });
 },[]);

 const togglePartVisibility=useCallback((partId)=>{
  partsRef.current=partsRef.current.map(item=>{
   if(item.id!==partId)return item;
   const nextVis=!item.visible;
   item.node.visible=nextVis;
   return {...item,visible:nextVis};
  });
  setPartsList(partsRef.current.map(({id,name:pname,dims,visible})=>({id,name:pname,dims,visible})));
 },[]);

 const showAllParts=useCallback(()=>{
  partsRef.current=partsRef.current.map(item=>{
   item.node.visible=true;
   return {...item,visible:true};
  });
  setPartsList(partsRef.current.map(({id,name:pname,dims,visible})=>({id,name:pname,dims,visible})));
 },[]);

 const selectPartById=useCallback((partId)=>{
  const model=modelRef.current;
  const item=partsRef.current.find(p=>p.id===partId);
  if(!model||!item)return;
  clearHighlight();
  item.node.visible=true;
  if(!item.visible){
   item.visible=true;
   setPartsList(partsRef.current.map(({id,name:pname,dims,visible})=>({id,name:pname,dims,visible})));
  }
  const meshes=[];
  item.node.traverse(o=>{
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
  setCopiedNote(false);
  setSelectedPart({name:item.name,dims:item.dims,hitMm:null});
 },[clearHighlight]);

 const captureSnapshot=useCallback(()=>{
  const eng=engineRef.current;
  if(!eng)return;
  eng.renderer.render(eng.scene,eng.camera);
  const dataUrl=eng.renderer.domElement.toDataURL('image/png');
  const link=document.createElement('a');
  const base=[projectId||name||'model',revision||'view'].join('-').replace(/[^\w\u4e00-\u9fff-]+/g,'_');
  link.download=`${base}.png`;
  link.href=dataUrl;
  link.click();
 },[projectId,name,revision]);

 const togglePhysics=useCallback(async()=>{
  if(physicsMode){
   stopPhysics();
   return;
  }
  applyExplode(0);
  setPartsOpen(false);
  clearHighlight();
  clearMeasure();
  setMeasureMode(false);
  setClipOpen(false);
  setClipAxis('none');
  await startPhysicsSession(lockCompound);
 },[physicsMode,stopPhysics,applyExplode,startPhysicsSession,lockCompound,clearHighlight,clearMeasure]);

 const toggleCompoundLock=useCallback(async()=>{
  const next=!lockCompound;
  setLockCompound(next);
  if(physicsMode){
   await startPhysicsSession(next);
  }
 },[lockCompound,physicsMode,startPhysicsSession]);

 const snapView=useCallback((view)=>{
  const eng=engineRef.current;
  if(!eng)return;
  const s=scaleRef.current;
  const d=s*2.4;
  if(view==='front')eng.camera.position.set(0,0,d);
  else if(view==='right')eng.camera.position.set(d,0,0);
  else if(view==='top')eng.camera.position.set(0,d,0.001);
  else eng.camera.position.set(s*1.5,s*1.1,s*1.8);
  eng.controls.target.set(0,0,0);
  eng.controls.update();
 },[]);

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
   renderer.toneMapping=THREE.ACESFilmicToneMapping;
   renderer.toneMappingExposure=1.0;
   renderer.setClearColor(0,0);
   renderer.shadowMap.enabled=true;
   renderer.shadowMap.type=THREE.PCFSoftShadowMap;
   renderer.domElement.setAttribute('aria-label',`${name||'模型'} 三維模型，可拖曳或用方向鍵旋轉，用滾輪或加減鍵縮放`);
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

   scene.add(new THREE.HemisphereLight(0xffffff,0x9aa396,1.35));
   const key=new THREE.DirectionalLight(0xffffff,1.85);
   key.position.set(3,5,4);
   key.castShadow=true;
   key.shadow.mapSize.set(1024,1024);
   key.shadow.bias=-0.0002;
   key.shadow.normalBias=0;
   scene.add(key);
   keyLightRef.current=key;
   const fill=new THREE.DirectionalLight(0xe7eddf,0.75);fill.position.set(-3,1,-2);scene.add(fill);

   const studioFloor=new THREE.Group();
   studioFloor.visible=false;
   scene.add(studioFloor);
   studioFloorRef.current=studioFloor;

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

   const grabPlane=new THREE.Plane();
   const grabHit=new THREE.Vector3();
   const grabCamDir=new THREE.Vector3();
   let grabbing=false;

   const getNdc=(e)=>{
    const rect=renderer.domElement.getBoundingClientRect();
    return new THREE.Vector2(((e.clientX-rect.left)/rect.width)*2-1,-((e.clientY-rect.top)/rect.height)*2+1);
   };

   const onPointerDown=e=>{
    if(e.button!==0)return;
    pointerDown.x=e.clientX;pointerDown.y=e.clientY;pointerDown.active=true;
    if(modeRef.current.physics&&modeRef.current.physicsTool==='grab'&&physicsRef.current&&modelRef.current&&modeRef.current.interactive){
     raycaster.setFromCamera(getNdc(e),camera);
     const hits=raycaster.intersectObject(modelRef.current,true).filter(h=>h.object.isMesh);
     if(hits.length>0&&physicsRef.current.startGrab(hits[0].object,hits[0].point)){
      e.stopPropagation();
      e.preventDefault();
      grabbing=true;
      pointerDown.active=false;
      camera.getWorldDirection(grabCamDir);
      grabPlane.setFromNormalAndCoplanarPoint(grabCamDir.negate(),hits[0].point);
      controls.enabled=false;
      renderer.domElement.style.cursor='grabbing';
      renderer.domElement.setPointerCapture?.(e.pointerId);
     }
    }
   };
   const onPointerMove=e=>{
    if(!grabbing||!physicsRef.current)return;
    raycaster.setFromCamera(getNdc(e),camera);
    if(raycaster.ray.intersectPlane(grabPlane,grabHit)){
     physicsRef.current.moveGrab(grabHit);
    }
   };
   const endActiveGrab=(e)=>{
    if(!grabbing)return;
    grabbing=false;
    physicsRef.current?.endGrab();
    controls.enabled=modeRef.current.interactive;
    renderer.domElement.style.cursor=modeRef.current.physics&&modeRef.current.physicsTool==='grab'?'grab':'';
    if(e?.pointerId!=null)renderer.domElement.releasePointerCapture?.(e.pointerId);
   };
   const onPointerUp=e=>{
    if(grabbing){endActiveGrab(e);return}
    if(!pointerDown.active||!modeRef.current.interactive)return;
    pointerDown.active=false;
    const dist=Math.hypot(e.clientX-pointerDown.x,e.clientY-pointerDown.y);
    if(dist>=5)return; // Ignore OrbitControls drag
    const model=modelRef.current;
    if(!model)return;
    raycaster.setFromCamera(getNdc(e),camera);
    const hits=raycaster.intersectObject(model,true).filter(h=>h.object.isMesh);
    if(modeRef.current.physics){
     if(hits.length>0&&physicsRef.current){
      if(modeRef.current.physicsTool==='weight'){
       const count=physicsRef.current.dropWeightAt(hits[0].point,modeRef.current.weightMassG);
       setWeightCount(count);
      }else if(modeRef.current.physicsTool==='push'){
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
    const modelBox=new THREE.Box3().setFromObject(model);
    const hp=hits[0].point;
    setCopiedNote(false);
    setSelectedPart({
     name:node.name||hits[0].object.name||'未命名零件',
     dims:[+(partSize.x*1000).toFixed(2),+(partSize.y*1000).toFixed(2),+(partSize.z*1000).toFixed(2)],
     hitMm:[+(hp.x*1000).toFixed(1),+(-hp.z*1000).toFixed(1),+((hp.y-modelBox.min.y)*1000).toFixed(1)],
    });
   };
   const preventMiddleScroll=e=>{if(e.button===1)e.preventDefault()};
   renderer.domElement.addEventListener('mousedown',preventMiddleScroll);
   renderer.domElement.addEventListener('auxclick',preventMiddleScroll);
   renderer.domElement.addEventListener('pointerdown',onPointerDown,true);
   renderer.domElement.addEventListener('pointermove',onPointerMove);
   renderer.domElement.addEventListener('pointerup',onPointerUp);
   renderer.domElement.addEventListener('pointercancel',endActiveGrab);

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
    renderer.domElement.removeEventListener('pointerdown',onPointerDown,true);
    renderer.domElement.removeEventListener('pointermove',onPointerMove);
    renderer.domElement.removeEventListener('pointerup',onPointerUp);
    renderer.domElement.removeEventListener('pointercancel',endActiveGrab);
    controls.removeEventListener('change',renderHidden);
    controls.dispose();
    if(physicsRef.current){physicsRef.current.dispose();physicsRef.current=null}
    if(studioFloorRef.current){disposeObject(studioFloorRef.current);studioFloorRef.current=null}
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
  eng.renderer.domElement.setAttribute('aria-label',`${name||'模型'} 三維模型，可拖曳或用方向鍵旋轉，用滾輪或加減鍵縮放`);
 },[interactive,name]);

 const seekMotion=value=>{
  const motionState=motionRef.current;
  if(!motionState)return;
  motionState.action.time=(value/motionState.active.max)*motionState.action.getClip().duration;
  motionState.mixer.update(0);
  setMotionAngle(value);
 };



 // Load or hot-reload GLB while preserving camera/clip state when preserveViewKey matches.
 useEffect(()=>{
  const eng=engineRef.current;
  if(!eng)return;
  motionRef.current?.mixer.stopAllAction();
  motionRef.current=null;
  setMotion(null);
  setMotionAngle(0);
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
   modelCenterRef.current.copy(center);
   model.position.sub(center);

   // Dispose previous physics session and model after new model is ready so hot-reload avoids flashing blank.
   stopPhysics();
   clearHighlight();
   if(modelRef.current){eng.scene.remove(modelRef.current);disposeObject(modelRef.current)}
   model.traverse(o=>{
    if(o.isMesh){o.castShadow=true;o.receiveShadow=false}
   });
   if(colorHex)applyColorSwatch(model,colorHex);
   eng.scene.add(model);
   modelRef.current=model;
   const extras=g.parser.json.extras;
   const metadata=extras?.motions??[{max:extras?.motionDegrees,unit:'°'}];
   const options=g.animations.flatMap((clip,index)=>{
    const max=Number(metadata[index]?.max);
    return Number.isFinite(max)&&max>0&&clip.duration>0
      ? [{clip,max,unit:metadata[index]?.unit==='%'?'%':'°',name:clip.name||'開合角度'}] : [];
   });
   if(options.length){
    motionRef.current={mixer:new THREE.AnimationMixer(model),options};
    selectMotion(0);
   }

   const centeredBox=new THREE.Box3().setFromObject(model);
   const bounds={
    min:[+(centeredBox.min.x*1000).toFixed(2),+(centeredBox.min.y*1000).toFixed(2),+(centeredBox.min.z*1000).toFixed(2)],
    max:[+(centeredBox.max.x*1000).toFixed(2),+(centeredBox.max.y*1000).toFixed(2),+(centeredBox.max.z*1000).toFixed(2)],
   };
   setBboxMm(bounds);

   const scale=Math.max(size.x,size.y,size.z,.001);
   scaleRef.current=scale;

   // Build parts list & explode direction vectors relative to model center.
   const hasMeshChild=obj=>{let ok=false;obj.traverse(c=>{if(c.isMesh)ok=true});return ok};
   let candidateNodes=model.children.filter(hasMeshChild);
   if(candidateNodes.length===1&&candidateNodes[0].children.filter(hasMeshChild).length>1){
    candidateNodes=candidateNodes[0].children.filter(hasMeshChild);
   }
   const modelCenter=centeredBox.getCenter(new THREE.Vector3());
   const builtParts=candidateNodes.map((pNode,idx)=>{
    const pb=new THREE.Box3().setFromObject(pNode);
    const pSize=pb.getSize(new THREE.Vector3());
    const pCenter=pb.getCenter(new THREE.Vector3());
    const dir=pCenter.clone().sub(modelCenter);
    if(dir.lengthSq()<1e-8){dir.set(0,idx%2===0?1:-1,0)}else{dir.normalize()}
    const rawName=pNode.name&&!/^geometry_\d+$/i.test(pNode.name)?pNode.name:`part_${idx+1}`;
    return {
     id:`p_${idx}`,
     name:rawName,
     node:pNode,
     dims:[+(pSize.x*1000).toFixed(1),+(pSize.y*1000).toFixed(1),+(pSize.z*1000).toFixed(1)],
     origPos:pNode.position.clone(),
     explodeDir:dir,
     visible:true,
    };
   });
   partsRef.current=builtParts;
   setPartsList(builtParts.map(({id,name:pname,dims,visible})=>({id,name:pname,dims,visible})));
   setExplodePct(0);
   if(keyLightRef.current){
    const s=scale*1.6;
    keyLightRef.current.position.set(scale*2.2,scale*3.8,scale*2.8);
    keyLightRef.current.shadow.camera.left=-s;
    keyLightRef.current.shadow.camera.right=s;
    keyLightRef.current.shadow.camera.top=s;
    keyLightRef.current.shadow.camera.bottom=-s;
    keyLightRef.current.shadow.camera.near=scale*0.2;
    keyLightRef.current.shadow.camera.far=scale*12;
    keyLightRef.current.shadow.camera.updateProjectionMatrix();
   }
   if(studioFloorRef.current){
    while(studioFloorRef.current.children.length>0){
     const ch=studioFloorRef.current.children[0];
     disposeObject(ch);
     studioFloorRef.current.remove(ch);
    }
    const fSize=Math.max(scale*4,0.2);
    const grid=new THREE.GridHelper(fSize,16,0x8d9589,0xcbd1c7);
    grid.position.set(0,centeredBox.min.y-0.0002,0);
    const gm=Array.isArray(grid.material)?grid.material:[grid.material];
    gm.forEach(m=>{m.transparent=true;m.opacity=0.45});
    const shadowPlane=new THREE.Mesh(
     new THREE.PlaneGeometry(fSize,fSize),
     new THREE.ShadowMaterial({opacity:0.14})
    );
    shadowPlane.rotation.x=-Math.PI/2;
    shadowPlane.position.set(0,centeredBox.min.y-0.0001,0);
    shadowPlane.receiveShadow=true;
    studioFloorRef.current.add(grid,shadowPlane);
    studioFloorRef.current.visible=!physicsMode;
   }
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

 useEffect(()=>{
  if(studioFloorRef.current)studioFloorRef.current.visible=!physicsMode&&Boolean(modelRef.current);
  const el=engineRef.current?.renderer?.domElement;
  if(el)el.style.cursor=physicsMode&&physicsTool==='grab'?'grab':'';
 },[physicsMode,physicsTool]);

 const handlePickColor=useCallback((hex)=>{
  clearHighlight();
  setColorHex(hex);
  applyColorSwatch(modelRef.current,hex);
  applyClip(clipAxis,clipFlip,clipPercent,bboxMm);
 },[clearHighlight,applyColorSwatch,applyClip,clipAxis,clipFlip,clipPercent,bboxMm]);

 const handleCopyPartNote=useCallback(()=>{
  if(!selectedPart)return;
  const tag=[projectId,revision].filter(Boolean).join(' ');
  const hit=selectedPart.hitMm?`CAD 座標 (${selectedPart.hitMm[0]}, ${selectedPart.hitMm[1]}, ${selectedPart.hitMm[2]}) mm`:'';
  const msg=`[${tag||'模型'}] 零件「${selectedPart.name}」（尺寸 ${selectedPart.dims[0]}×${selectedPart.dims[1]}×${selectedPart.dims[2]} mm）${hit?` · ${hit}`:''}，請在此位置調整：`;
  navigator.clipboard?.writeText(msg).then(()=>{
   setCopiedNote(true);
   setTimeout(()=>setCopiedNote(false),1800);
  }).catch(()=>{});
 },[selectedPart,projectId,revision]);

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
   {(state==='empty'||state==='error')&&(cover?<img className="model-fallback" src={cover} alt={`${name} 模型預覽`}/>:<div className="model-empty"><Box size={48} strokeWidth={1}/><span>{state==='error'?'三維預覽暫不可用':'模型預覽待產生'}</span></div>)}
   {state==='loading'&&<div className="model-loading"><LoaderCircle className="spin" size={22}/><span>載入模型</span></div>}
   {state==='ready'&&interactive&&<>
     {selectedPart&&!measureMode&&<div className="model-overlay-chip model-part-chip"><div><strong>{selectedPart.name}</strong><span>{selectedPart.dims[0]} × {selectedPart.dims[1]} × {selectedPart.dims[2]} mm{selectedPart.hitMm?` · (${selectedPart.hitMm[0]}, ${selectedPart.hitMm[1]}, ${selectedPart.hitMm[2]}) mm`:''}</span></div><button type="button" className="model-part-copy" onClick={handleCopyPartNote} title="複製此位置修改指令">{copiedNote?<Check size={14}/>:<Copy size={14}/>}</button><button type="button" onClick={clearHighlight} title="取消選取"><X size={14}/></button></div>}
     <div className="model-view-bar" role="group" aria-label="標準視角">
       {[['front','正'],['right','右'],['top','俯'],['iso','等']].map(([v,label])=><button key={v} type="button" onClick={()=>snapView(v)} title={`切換至${label}視圖`}>{label}</button>)}
     </div>
     {motion&&!physicsMode&&!partsOpen&&<div className="model-physics-panel">
       {motion.options.length>1&&<label className="model-clip-slider">
         <span>運動模式</span>
         <select value={motion.index} onChange={e=>selectMotion(Number(e.target.value))}>
           {motion.options.map((option,index)=><option key={option.name} value={index}>{option.name}</option>)}
         </select>
       </label>}
       <label className="model-clip-slider">
         <span>{motion.active.name} · {motionAngle}{motion.active.unit}</span>
         <input type="range" aria-label={motion.active.name} min="0" max={motion.active.max} step="1" value={motionAngle} onChange={e=>seekMotion(Number(e.target.value))}/>
       </label>
     </div>}
     {partsOpen&&partsList.length>0&&<div className="model-parts-panel" role="group" aria-label="零件與爆炸">
       <div className="model-physics-head">
         <strong>零件清單 · {partsList.length} 件</strong>
         <div>
           {partsList.some(pt=>!pt.visible)&&<button type="button" className="model-parts-reset" onClick={showAllParts}>全部顯示</button>}
           <button type="button" onClick={()=>setPartsOpen(false)} title="收合"><X size={14}/></button>
         </div>
       </div>
       {partsList.length>1&&<label className="model-clip-slider">
         <span>爆炸展開：{explodePct}%</span>
         <input type="range" min="0" max="100" step="1" value={explodePct} onChange={e=>{if(physicsMode)stopPhysics();applyExplode(e.target.value)}}/>
       </label>}
       <ul className="model-parts-list">
         {partsList.map(pt=><li key={pt.id} className={`model-part-row${pt.visible?'':' is-hidden'}`}>
           <button type="button" className="model-part-select" onClick={()=>selectPartById(pt.id)}>
             <strong>{pt.name}</strong>
             <span>{pt.dims[0]} × {pt.dims[1]} × {pt.dims[2]} mm</span>
           </button>
           <button type="button" className="model-part-eye" onClick={()=>togglePartVisibility(pt.id)} title={pt.visible?'隱藏零件':'顯示零件'}>
             {pt.visible?<Eye size={14}/>:<EyeOff size={14}/>}
           </button>
         </li>)}
       </ul>
     </div>}
     {colorOpen&&<div className="model-color-panel" role="group" aria-label="PLA 預覽配色">
       {PLA_SWATCHES.map(sw=><button key={sw.id} type="button" className={`model-swatch-btn${colorHex===sw.hex?' selected':''}`} onClick={()=>handlePickColor(sw.hex)} title={sw.label}>
         <span className="model-swatch-dot" style={{background:sw.hex||'linear-gradient(135deg,#c9d0c5 50%,#8fa089 50%)'}}/>
         <small>{sw.label}</small>
       </button>)}
     </div>}
     {measureMode&&<div className="model-overlay-chip model-measure-chip"><div><strong>{measureDistMm!==null?`表面點距：${measureDistMm} mm`:`點選模型表面（已選 ${measurePts.length}/2 點）`}</strong><span>量測值為三角面表面距離，非特徵中心距</span></div>{measurePts.length>0&&<button type="button" onClick={clearMeasure} title="清除量距"><X size={14}/></button>}</div>}
     {clipOpen&&<div className="model-clip-panel">
       <div className="model-clip-axes">
         {[['none','關'],['x','X'],['y','Y'],['z','Z']].map(([axis,label])=><button key={axis} type="button" className={clipAxis===axis?'selected':''} onClick={()=>setClipAxis(axis)}>{label}</button>)}
         {clipAxis!=='none'&&<button type="button" className={clipFlip?'selected':''} onClick={()=>setClipFlip(v=>!v)}>反向</button>}
       </div>
       {clipAxis!=='none'&&<>
         <label className="model-clip-slider"><span>{clipAxis.toUpperCase()} = {clipCoordMm} mm</span><input type="range" min="0" max="100" step="1" value={clipPercent} onChange={e=>setClipPercent(Number(e.target.value))}/></label>
         <small className="model-clip-note">剖面僅顯示外殼內壁（無封口）</small>
       </>}
     </div>}
     {physicsMode&&<div className="model-physics-panel">
       <div className="model-physics-head">
         <strong>重心 / 載重 / 傾倒測試{physicsStatus==='ready'?` · ${physicsParts} 件`:''}</strong>
         <button type="button" onClick={stopPhysics} title="結束物理模擬"><X size={14}/></button>
       </div>
       {physicsStatus==='loading'&&<div className="model-physics-loading"><LoaderCircle className="spin" size={14}/><span>載入 Rapier 物理引擎…</span></div>}
       {physicsStatus==='error'&&<p className="model-physics-error">{physicsError||'物理引擎載入失敗'}</p>}
       {physicsStatus==='ready'&&<>
         <div className="model-physics-row">
           <span className="model-physics-label">點選模式</span>
           <div className="model-clip-axes">
             <button type="button" className={physicsTool==='weight'?'selected':''} onClick={()=>setPhysicsTool('weight')}>放配重</button>
             <button type="button" className={physicsTool==='grab'?'selected':''} onClick={()=>setPhysicsTool('grab')}>抓拖</button>
             <button type="button" className={physicsTool==='push'?'selected':''} onClick={()=>setPhysicsTool('push')}>推力</button>
           </div>
           {physicsMultiPart&&<button type="button" className={`model-swatch-btn${lockCompound?' selected':''}`} onClick={toggleCompoundLock} title="多零件鎖定為單一剛體測試整體重心與傾倒">{lockCompound?'組合鎖定':'拆分多體'}</button>}
           {physicsTool==='weight'&&<div className="model-clip-axes">
             {[50,150,300].map(g=><button key={g} type="button" className={weightMassG===g?'selected':''} onClick={()=>setWeightMassG(g)}>{g}g</button>)}
           </div>}
         </div>
         <div className="model-physics-tilt">
           <label className="model-clip-slider">
             <span>桌面傾角：{tiltDeg.toFixed(1)}°</span>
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
                   setTiltResult(st.tipped?`臨界傾倒角：${st.criticalAngleDeg.toFixed(1)}°`:'45° 內未傾倒');
                 }
               });
             }}>{autoTiltRunning?'停止量測':'自動測傾倒角'}</button>
             {weightCount>0&&<button type="button" onClick={()=>{physicsRef.current?.clearWeights();setWeightCount(0)}}><Trash2 size={13}/>清除配重 ({weightCount})</button>}
           </div>
           {tiltResult&&<div className="model-physics-result">{tiltResult}</div>}
         </div>
         <div className="model-physics-btns">
           <button type="button" onClick={()=>{setTiltDeg(0);setAutoTiltRunning(false);setTiltResult(null);setJointMotors({});physicsRef.current?.reset(0.025,false)}} title="抬高 25mm 後自由落體"><ArrowDownToLine size={13}/>落下測試</button>
           <button type="button" onClick={()=>setPhysicsPaused(v=>!v)}>{physicsPaused?<><Play size={13}/>繼續</>:<><Pause size={13}/>暫停</>}</button>
           <button type="button" onClick={()=>{setTiltDeg(0);setAutoTiltRunning(false);setTiltResult(null);setWeightCount(0);setJointMotors({});setJointTargets({});physicsRef.current?.reset(0,true)}}><RotateCcw size={13}/>重置</button>
         </div>
         {physicsJoints.length>0&&<div className="model-physics-joints">
           <span className="model-physics-label">機構關節 ({physicsJoints.length})</span>
           {physicsJoints.map(j=>{
             const dir=jointMotors[j.id]||0;
             const target=jointTargets[j.id]??(j.limits?THREE.MathUtils.clamp(0,...j.limits):0);
             return <div className="model-joint-card" key={j.id}>
               <div className="model-joint-head">
                 <strong>{j.label}</strong>
                 <div className="model-clip-axes">
                   <button type="button" className={dir===-1?'selected':''} onClick={()=>{setJointMotors(m=>({...m,[j.id]:-1}));physicsRef.current?.setJointMotor(j.id,-1)}}>反轉</button>
                   <button type="button" className={dir===0?'selected':''} onClick={()=>{setJointMotors(m=>({...m,[j.id]:0}));physicsRef.current?.setJointMotor(j.id,0)}}>停</button>
                   <button type="button" className={dir===1?'selected':''} onClick={()=>{setJointMotors(m=>({...m,[j.id]:1}));physicsRef.current?.setJointMotor(j.id,1)}}>正轉</button>
                 </div>
               </div>
               {j.limits&&<label className="model-clip-slider">
                 <span>目標：{Number(target).toFixed(0)}{j.unit}</span>
                 <input type="range" min={j.limits[0]} max={j.limits[1]} step={j.type==='revolute'?1:0.5} value={target} onChange={e=>{const val=Number(e.target.value);setJointTargets(t=>({...t,[j.id]:val}));setJointMotors(m=>({...m,[j.id]:0}));physicsRef.current?.setJointTarget(j.id,val)}}/>
               </label>}
             </div>;
           })}
         </div>}
         <small className="model-clip-note">紅點為計算重心與底面投影 · 剛體凸包近似，供重心/載重/傾倒初測（非結構強度 FEA）</small>
       </>}
     </div>}
     <div className="model-hint"><Move size={14}/> {physicsMode?(physicsTool==='weight'?`點選模型上方落下 ${weightMassG}g 配重 · 拖曳旋轉`:(physicsTool==='grab'?'左鍵拖曳模型晃動/抬起 · 空白處旋轉':'點選模型表面施加推力 · 拖曳旋轉')):(measureMode?'點選模型拾取量距點':(expanded?'左鍵旋轉 · 中/右鍵平移 · 滾輪縮放 · 點選零件 · Esc 離開':'左鍵旋轉 · 中/右鍵平移 · 滾輪縮放 · 點選零件'))}</div>
     <div className="model-actions">
       <button type="button" className={`icon-button model-action-btn${partsOpen||explodePct>0?' active':''}`} onClick={()=>setPartsOpen(v=>!v)} title="零件清單與爆炸"><Layers size={16}/></button>
       <button type="button" className={`icon-button model-action-btn${colorOpen?' active':''}`} onClick={()=>setColorOpen(v=>!v)} title="PLA 預覽配色"><Palette size={16}/></button>
       <button type="button" className={`icon-button model-action-btn${physicsMode?' active':''}`} onClick={togglePhysics} title="物理模擬"><FlaskConical size={16}/></button>
       <button type="button" className={`icon-button model-action-btn${clipOpen||clipAxis!=='none'?' active':''}`} onClick={()=>{if(physicsMode)stopPhysics();setClipOpen(v=>!v)}} title="剖切面"><Scissors size={16}/></button>
       <button type="button" className={`icon-button model-action-btn${measureMode?' active':''}`} onClick={()=>{if(physicsMode)stopPhysics();setMeasureMode(v=>{if(v)clearMeasure();else clearHighlight();return !v})}} title="兩點量距"><Ruler size={16}/></button>
       <button type="button" className="icon-button model-action-btn" onClick={captureSnapshot} title="儲存目前視角截圖 PNG"><Camera size={16}/></button>
       <button type="button" className="icon-button model-action-btn" onClick={()=>resetRef.current?.()} title="重設視角"><RotateCcw size={16}/></button>
       <button type="button" className="icon-button model-action-btn" onClick={()=>setExpanded(v=>!v)} title={expanded?'離開全螢幕 (Esc)':'全螢幕預覽'}>{expanded?<Minimize2 size={16}/>:<Maximize2 size={16}/>}</button>
     </div>
   </>}
   {state==='error'&&cover&&<span className="model-hint">靜態預覽 · 三維模型載入失敗</span>}
 </div>
}
