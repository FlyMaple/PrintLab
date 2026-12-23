import React, {useCallback, useEffect, useRef, useState} from 'react';
import {SlidersHorizontal, RotateCcw, LoaderCircle, AlertCircle, Save, Undo2} from 'lucide-react';

function canonicalKey(values){
 const sorted={};
 Object.keys(values||{}).sort().forEach(k=>{sorted[k]=values[k]});
 return JSON.stringify(sorted);
}

export default function ParamPanel({projectId,onDraftUpdate,onRebuilt,onDraftDiscard}){
 const [schema,setSchema]=useState(null);
 const [values,setValues]=useState({});
 const [savedValues,setSavedValues]=useState({});
 const [status,setStatus]=useState('idle'); // 'idle' | 'pending' | 'building' | 'saving' | 'error'
 const [error,setError]=useState(null);
 const [hasDraft,setHasDraft]=useState(false);
 const [lastBuild,setLastBuild]=useState(null);

 const timerRef=useRef(null);
 const abortRef=useRef(null);
 const latestKeyRef=useRef('');
 const committedKeyRef=useRef('');
 const previewedKeyRef=useRef('');

 useEffect(()=>{
  let live=true;
  setSchema(null);setValues({});setSavedValues({});setStatus('idle');setError(null);setHasDraft(false);setLastBuild(null);
  if(timerRef.current)clearTimeout(timerRef.current);
  abortRef.current?.abort();
  fetch(`/api/projects/${encodeURIComponent(projectId)}/params`,{cache:'no-store'})
   .then(r=>r.ok?r.json():null)
   .then(d=>{
    if(!live||!d||!d.available)return;
    setSchema(d);
    const initial={...(d.values||{})};
    setValues(initial);
    setSavedValues(initial);
    const k=canonicalKey(initial);
    latestKeyRef.current=k;
    committedKeyRef.current=k;
    previewedKeyRef.current=k;
   })
   .catch(()=>{});
  return()=>{live=false;if(timerRef.current)clearTimeout(timerRef.current);abortRef.current?.abort()};
 },[projectId]);

 const runRebuild=useCallback(async(nextValues,mode='draft')=>{
  const reqKey=canonicalKey(nextValues);
  if(mode==='draft'&&reqKey===committedKeyRef.current){
   setStatus('idle');
   setHasDraft(false);
   previewedKeyRef.current=reqKey;
   onDraftDiscard?.();
   return;
  }
  abortRef.current?.abort();
  const ctrl=new AbortController();
  abortRef.current=ctrl;
  setStatus(mode==='commit'?'saving':'building');
  setError(null);
  try{
   const res=await fetch(`/api/projects/${encodeURIComponent(projectId)}/rebuild`,{
    method:'POST',
    headers:{'content-type':'application/json'},
    body:JSON.stringify({values:nextValues,client_hash:reqKey,mode}),
    signal:ctrl.signal,
   });
   const data=await res.json().catch(()=>({}));
   if(ctrl.signal.aborted||reqKey!==latestKeyRef.current)return;
   if(!res.ok||!data.ok){
    const errObj=data.error||{message:data.detail||'重建失败'};
    setStatus('error');
    setError(errObj);
    return;
   }
   if(mode==='commit'){
    committedKeyRef.current=reqKey;
    previewedKeyRef.current=reqKey;
    setSavedValues(nextValues);
    setHasDraft(false);
    setStatus('idle');
    setLastBuild({rev:data.rev,ms:data.duration_ms,draft:false});
    onRebuilt?.(data);
   }else{
    previewedKeyRef.current=reqKey;
    setHasDraft(true);
    setStatus('idle');
    setLastBuild({rev:'草稿',ms:data.duration_ms,draft:true});
    onDraftUpdate?.(data);
   }
  }catch(err){
   if(err.name==='AbortError'||reqKey!==latestKeyRef.current)return;
   setStatus('error');
   setError({message:err.message||'网络请求失败'});
  }
 },[projectId,onDraftUpdate,onRebuilt,onDraftDiscard]);

 const updateParam=useCallback((key,rawValue)=>{
  setValues(prev=>{
   const next={...prev,[key]:rawValue};
   latestKeyRef.current=canonicalKey(next);
   setStatus('pending');
   if(timerRef.current)clearTimeout(timerRef.current);
   timerRef.current=setTimeout(()=>runRebuild(next,'draft'),450);
   return next;
  });
 },[runRebuild]);

 const resetDefaults=useCallback(()=>{
  if(!schema)return;
  const defaults={};
  schema.params.forEach(p=>{defaults[p.key]=p.default});
  setValues(defaults);
  latestKeyRef.current=canonicalKey(defaults);
  if(timerRef.current)clearTimeout(timerRef.current);
  runRebuild(defaults,'draft');
 },[schema,runRebuild]);

 const handleSaveVersion=useCallback(()=>{
  if(timerRef.current)clearTimeout(timerRef.current);
  runRebuild(values,'commit');
 },[values,runRebuild]);

 const handleDiscardDraft=useCallback(()=>{
  if(timerRef.current)clearTimeout(timerRef.current);
  abortRef.current?.abort();
  setValues(savedValues);
  const k=canonicalKey(savedValues);
  latestKeyRef.current=k;
  previewedKeyRef.current=k;
  setHasDraft(false);
  setStatus('idle');
  setError(null);
  setLastBuild(null);
  onDraftDiscard?.();
 },[savedValues,onDraftDiscard]);

 if(!schema||!schema.available||!schema.params?.length)return null;

 const busy=status==='pending'||status==='building'||status==='saving';

 return <section className="param-panel" aria-label="参数化调整">
   <div className="param-panel-head">
     <div className="section-eyebrow"><SlidersHorizontal size={14}/>参数调整</div>
     <div className="param-panel-status">
       {busy&&<span className="param-busy"><LoaderCircle className="spin" size={13}/>{status==='saving'?'保存版本中…':(status==='pending'?'等待预览':'预览中…')}</span>}
       {!busy&&lastBuild&&<span className="param-ok">{lastBuild.rev} · {(lastBuild.ms/1000).toFixed(1)}s</span>}
       <button type="button" className="icon-button param-reset-btn" onClick={resetDefaults} title="恢复默认值预览" disabled={status==='saving'}><RotateCcw size={14}/></button>
     </div>
   </div>
   <div className="param-list">
     {schema.params.map(spec=>{
       const val=values[spec.key]??spec.default;
       if(spec.type==='boolean'){
         return <label className="param-row param-check" key={spec.key}>
           <span>{spec.label||spec.key}</span>
           <input type="checkbox" checked={Boolean(val)} onChange={e=>updateParam(spec.key,e.target.checked)}/>
         </label>;
       }
       if(spec.type==='select'){
         return <label className="param-row" key={spec.key}>
           <span className="param-label">{spec.label||spec.key}</span>
           <select value={val} onChange={e=>updateParam(spec.key,e.target.value)}>
             {spec.options.map(opt=>{
               const v=typeof opt==='object'?opt.value:opt;
               const l=typeof opt==='object'?(opt.label??opt.value):opt;
               return <option key={v} value={v}>{l}</option>;
             })}
           </select>
         </label>;
       }
       const step=spec.step??0.5;
       const min=spec.min??0;
       const max=spec.max??100;
       return <div className="param-row" key={spec.key}>
         <div className="param-row-top">
           <span className="param-label">{spec.label||spec.key}</span>
           <span className="param-value">
             <input type="number" min={min} max={max} step={step} value={val} onChange={e=>{const n=Number(e.target.value);if(Number.isFinite(n))updateParam(spec.key,n)}}/>
             {spec.unit&&<small>{spec.unit}</small>}
           </span>
         </div>
         <input type="range" min={min} max={max} step={step} value={val} onChange={e=>updateParam(spec.key,Number(e.target.value))}/>
       </div>;
     })}
   </div>
   {hasDraft&&<div className="param-draft-bar">
     <span>草稿预览不会新增版本号</span>
     <div className="param-draft-actions">
       <button type="button" className="param-btn-ghost" onClick={handleDiscardDraft} disabled={status==='saving'}><Undo2 size={13}/>放弃</button>
       <button type="button" className="param-btn-save" onClick={handleSaveVersion} disabled={status==='saving'}><Save size={13}/>保存为新版本</button>
     </div>
   </div>}
   {error&&<div className="param-error"><AlertCircle size={14}/><div><strong>{error.message||'重建失败'}</strong>{error.line!=null&&<span>第 {error.line} 行</span>}{error.hint&&<p>{error.hint}</p>}</div></div>}
 </section>;
}
