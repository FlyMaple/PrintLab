import React, {useCallback, useEffect, useRef, useState} from 'react';
import {SlidersHorizontal, RotateCcw, LoaderCircle, AlertCircle} from 'lucide-react';

function canonicalKey(values){
 const sorted={};
 Object.keys(values||{}).sort().forEach(k=>{sorted[k]=values[k]});
 return JSON.stringify(sorted);
}

export default function ParamPanel({projectId,onRebuilt}){
 const [schema,setSchema]=useState(null);
 const [values,setValues]=useState({});
 const [status,setStatus]=useState('idle'); // 'idle' | 'pending' | 'building' | 'error'
 const [error,setError]=useState(null);
 const [lastBuild,setLastBuild]=useState(null);

 const timerRef=useRef(null);
 const abortRef=useRef(null);
 const latestKeyRef=useRef('');
 const committedKeyRef=useRef('');

 useEffect(()=>{
  let live=true;
  setSchema(null);setValues({});setStatus('idle');setError(null);setLastBuild(null);
  if(timerRef.current)clearTimeout(timerRef.current);
  abortRef.current?.abort();
  fetch(`/api/projects/${encodeURIComponent(projectId)}/params`,{cache:'no-store'})
   .then(r=>r.ok?r.json():null)
   .then(d=>{
    if(!live||!d||!d.available)return;
    setSchema(d);
    const initial={...(d.values||{})};
    setValues(initial);
    const k=canonicalKey(initial);
    latestKeyRef.current=k;
    committedKeyRef.current=k;
   })
   .catch(()=>{});
  return()=>{live=false;if(timerRef.current)clearTimeout(timerRef.current);abortRef.current?.abort()};
 },[projectId]);

 const triggerRebuild=useCallback(async(nextValues)=>{
  const reqKey=canonicalKey(nextValues);
  if(reqKey===committedKeyRef.current){setStatus('idle');return}
  abortRef.current?.abort();
  const ctrl=new AbortController();
  abortRef.current=ctrl;
  setStatus('building');
  setError(null);
  try{
   const res=await fetch(`/api/projects/${encodeURIComponent(projectId)}/rebuild`,{
    method:'POST',
    headers:{'content-type':'application/json'},
    body:JSON.stringify({values:nextValues,client_hash:reqKey}),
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
   committedKeyRef.current=reqKey;
   setStatus('idle');
   setLastBuild({rev:data.rev,ms:data.duration_ms});
   onRebuilt?.(data);
  }catch(err){
   if(err.name==='AbortError'||reqKey!==latestKeyRef.current)return;
   setStatus('error');
   setError({message:err.message||'网络请求失败'});
  }
 },[projectId,onRebuilt]);

 const updateParam=useCallback((key,rawValue)=>{
  setValues(prev=>{
   const next={...prev,[key]:rawValue};
   latestKeyRef.current=canonicalKey(next);
   setStatus('pending');
   if(timerRef.current)clearTimeout(timerRef.current);
   timerRef.current=setTimeout(()=>triggerRebuild(next),450);
   return next;
  });
 },[triggerRebuild]);

 const resetDefaults=useCallback(()=>{
  if(!schema)return;
  const defaults={};
  schema.params.forEach(p=>{defaults[p.key]=p.default});
  setValues(defaults);
  latestKeyRef.current=canonicalKey(defaults);
  if(timerRef.current)clearTimeout(timerRef.current);
  triggerRebuild(defaults);
 },[schema,triggerRebuild]);

 if(!schema||!schema.available||!schema.params?.length)return null;

 return <section className="param-panel" aria-label="参数化调整">
   <div className="param-panel-head">
     <div className="section-eyebrow"><SlidersHorizontal size={14}/>参数调整</div>
     <div className="param-panel-status">
       {(status==='pending'||status==='building')&&<span className="param-busy"><LoaderCircle className="spin" size={13}/>{status==='pending'?'等待重建':'重建中…'}</span>}
       {status==='idle'&&lastBuild&&<span className="param-ok">{lastBuild.rev} · {(lastBuild.ms/1000).toFixed(1)}s</span>}
       <button type="button" className="icon-button param-reset-btn" onClick={resetDefaults} title="恢复默认值" disabled={status==='building'}><RotateCcw size={14}/></button>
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
   {error&&<div className="param-error"><AlertCircle size={14}/><div><strong>{error.message||'重建失败'}</strong>{error.line!=null&&<span>第 {error.line} 行</span>}{error.hint&&<p>{error.hint}</p>}</div></div>}
 </section>;
}
