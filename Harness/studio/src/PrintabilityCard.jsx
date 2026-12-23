import React, {useEffect, useState} from 'react';
import {ShieldCheck, AlertTriangle, XCircle, LoaderCircle} from 'lucide-react';

const STATUS_META={
 pass:{label:'通过',Icon:ShieldCheck,cls:'is-pass'},
 warn:{label:'建议留意',Icon:AlertTriangle,cls:'is-warn'},
 fail:{label:'需修正',Icon:XCircle,cls:'is-fail'},
};

export default function PrintabilityCard({projectId,revision,refreshKey='',overrideData=null,isDraft=false}){
 const [fetched,setFetched]=useState(null);
 const [loading,setLoading]=useState(false);

 useEffect(()=>{
  if(overrideData){setLoading(false);return}
  if(!projectId||!revision){setFetched(null);return}
  const ctrl=new AbortController();
  setLoading(true);
  fetch(`/api/projects/${encodeURIComponent(projectId)}/printability?rev=${encodeURIComponent(revision)}`,{
   cache:'no-store',
   signal:ctrl.signal,
  })
   .then(r=>r.ok?r.json():null)
   .then(d=>{if(!ctrl.signal.aborted){setFetched(d);setLoading(false)}})
   .catch(e=>{if(e.name!=='AbortError'){setFetched(null);setLoading(false)}});
  return()=>ctrl.abort();
 },[projectId,revision,refreshKey,overrideData]);

 const data=overrideData?{available:true,...overrideData}:fetched;

 if(loading&&!data){
  return <section className="printability-card" aria-label="A1 打印体检">
    <div className="printability-head"><span className="section-eyebrow">A1 打印体检</span><LoaderCircle className="spin" size={14}/></div>
  </section>;
 }
 if(!data||!data.available)return null;

 const meta=STATUS_META[data.status]||STATUS_META.warn;
 const StatusIcon=meta.Icon;
 const issues=Array.isArray(data.issues)?data.issues:[];

 return <section className={`printability-card ${meta.cls}`} aria-label="A1 打印体检">
   <div className="printability-head">
     <span className="section-eyebrow">{data.printer||'A1'} 打印体检{isDraft?' · 草稿':''}</span>
     <span className={`printability-badge ${meta.cls}`}><StatusIcon size={13}/>{meta.label}</span>
   </div>
   <div className="printability-grid">
     <div><span>256³ 空间</span><strong>{data.within_build_volume?'通过':'超出'}</strong></div>
     <div><span>水密实体</span><strong>{data.watertight?'是':'否'}</strong></div>
     <div><span>床面接触</span><strong>{Number(data.bed_contact_area_mm2||0).toFixed(0)}<small>mm²</small></strong></div>
     <div><span>&gt;45° / &gt;60° 悬空</span><strong>{Number(data.overhang_45_area_mm2||0).toFixed(0)} / {Number(data.overhang_60_area_mm2||0).toFixed(0)}<small>mm²</small></strong></div>
   </div>
   {issues.length>0&&<ul className="printability-issues">
     {issues.map((issue,i)=><li key={`${issue.code}-${i}`} className={`issue-${issue.level}`}>
       <strong>{issue.message}</strong>
       <span>{issue.suggestion}</span>
     </li>)}
   </ul>}
   {data.disclaimer&&<p className="printability-disclaimer">{data.disclaimer}</p>}
 </section>;
}
