import React,{useState,useEffect,useRef,lazy,Suspense} from 'react';
import {createRoot} from 'react-dom/client';
import ReactMarkdown from 'react-markdown';
import {ArrowUpRight,ArrowRight,ArrowLeft,Plus,Grid2X2,LayoutDashboard,BookOpen,Printer,Sun,Moon,Search,Box,Check,ChevronUp,ChevronDown,Download,FileText,X,Clock3,Layers3,RefreshCw,WifiOff,Circle,Copy,Settings2,CheckCircle2,AlertCircle,FolderOpen,Menu,Package,Lightbulb,ShoppingBag,BookmarkCheck,PanelLeftOpen,PanelLeftClose} from 'lucide-react';
const ModelViewer=lazy(()=>import('./ModelViewer'));
const ParamPanel=lazy(()=>import('./ParamPanel'));
const PrintabilityCard=lazy(()=>import('./PrintabilityCard'));
import './styles.css';
import Shop from './Shop';
import History from './History';
import Gallery from './Gallery';
import Prepared from './Prepared';
import Favorites from './Favorites';
import {AMSSlots,MaterialInventory} from './Materials';
import {CurrentAttempt,ConfirmationCard} from './PrintStatus';
import {trustedBambuddyOrigin,estimateDuration,estimateWeight} from './presentation';

const labels={designing:'設計中',draft:'構思中',built:'模型已產生',validated:'模型已檢查',awaiting_review:'待確認',awaiting_approval:'待確認列印',awaiting_configuration:'試切片 · 待設定',sliced:'已切片',approved:'已核准',submitted:'已接受',dispatching:'正在下發',dispatch_unknown:'執行結果待核對',preparing:'準備 / 加熱中',running:'執行中 · 首層未核實',paused:'已暫停',printing:'列印中',awaiting_inspection:'待實物檢查',awaiting_physical_review:'待實物驗收',needs_changes:'需處理',cancelled:'已取消',completed:'已完成',failed:'需處理',archived:'已封存',ready:'準備就緒'};
const kinds={functional:'實用品',sculpture:'造型'};
const tabs=[{id:'overview',name:'總覽',icon:LayoutDashboard},{id:'prepared',name:'待列印',icon:Printer},{id:'projects',name:'專案圖冊',icon:Grid2X2},{id:'history',name:'列印歷史',icon:Clock3},{id:'favorites',name:'靈感收藏',icon:BookmarkCheck},{id:'shop',name:'購物清單',icon:ShoppingBag},{id:'library',name:'資料與經驗',icon:BookOpen},{id:'device',name:'裝置',icon:Printer}];
const categoryNames={Context:'共同約定',Devices:'裝置資料',Materials:'材料知識',References:'設計參考',Research:'調研檔案',Library:'資料庫',context:'共同約定',device:'裝置資料',materials:'材料知識',research:'調研檔案',references:'設計參考'};
const date=t=>t&&!Number.isNaN(+new Date(t))?new Intl.DateTimeFormat('zh-TW',{month:'short',day:'numeric'}).format(new Date(t)):'尚無紀錄';
const time=t=>{if(!t)return '尚未同步';const d=new Date(t);return Number.isNaN(+d)?'時間未知':d.toLocaleString('zh-TW',{month:'numeric',day:'numeric',hour:'2-digit',minute:'2-digit'})};
const sizeText=n=>!n?'—':n>1048576?`${(n/1048576).toFixed(1)} MB`:`${Math.max(1,Math.round(n/1024))} KB`;
const asArray=v=>Array.isArray(v)?v:[];
async function request(path){const r=await fetch(path,{cache:'no-store'});if(!r.ok)throw new Error(r.status===404?'找不到這份資料':`服務回傳 ${r.status}`);return r.json()}
function statusName(s){return labels[s]||s||'待整理'}
function statusClass(s){return ['completed','validated','ready'].includes(s)?'positive':['failed','offline'].includes(s)?'attention':['printing','preparing','running','paused','approved'].includes(s)?'accent':''}
function Status({value}){return <span className={`status ${statusClass(value)}`}><span/>{statusName(value)}</span>}
function Logo(){return <svg width="31" height="34" viewBox="0 0 31 34" fill="none" aria-hidden="true"><path d="M15.5 2 28 9.3v15.4L15.5 32 3 24.7V9.3L15.5 2Z" stroke="currentColor" strokeWidth="1.7"/><path d="m3 9.3 12.5 7.3L28 9.3M15.5 16.6V32M9.3 5.6l12.5 7.3v8.7" stroke="currentColor" strokeWidth="1.7"/></svg>}
function Empty({icon:Icon=Box,title,description,children}){return <div className="empty-state"><Icon size={32} strokeWidth={1.3}/><h3>{title}</h3><p>{description}</p>{children}</div>}
function Loading(){return <div className="loading-layout" aria-label="正在載入"><div className="skeleton skeleton-title"/><div className="skeleton skeleton-line"/><div className="skeleton skeleton-hero"/></div>}
function nativeUrl(base,path=''){try{const u=new URL(base||'http://127.0.0.1:8017');if(['localhost','127.0.0.1'].includes(u.hostname)&&!['localhost','127.0.0.1'].includes(location.hostname))u.hostname=location.hostname;u.pathname=path;return u.href}catch{return '#'}}
function NativeLink({base,path,children,className='text-link'}){const href=nativeUrl(base,path);return <a className={className} href={href} target="_blank" rel="noreferrer">{children}<ArrowUpRight size={16}/></a>}
function useHash(){const [hash,setHash]=useState(location.hash.slice(2)||'overview');useEffect(()=>{const fn=()=>setHash(location.hash.slice(2)||'overview');addEventListener('hashchange',fn);return()=>removeEventListener('hashchange',fn)},[]);return [hash,(next)=>{location.hash='/'+next;window.scrollTo({top:0,behavior:'instant'})}]}

function Modal({title,onClose,children,wide=false}){
 const ref=useRef(null);useEffect(()=>{const previous=document.activeElement;const onKey=e=>{if(e.key==='Escape')onClose();if(e.key==='Tab'){const elements=[...ref.current.querySelectorAll('button,input,textarea,a[href],select')].filter(x=>!x.disabled);const first=elements[0],last=elements.at(-1);if(e.shiftKey&&document.activeElement===first){e.preventDefault();last?.focus()}else if(!e.shiftKey&&document.activeElement===last){e.preventDefault();first?.focus()}}};document.addEventListener('keydown',onKey);document.body.style.overflow='hidden';ref.current?.querySelector('button')?.focus();return()=>{document.removeEventListener('keydown',onKey);document.body.style.overflow='';previous?.focus()}},[]);
 return <div className="modal-backdrop" onMouseDown={e=>e.target===e.currentTarget&&onClose()}><section className={`modal ${wide?'modal-wide':''}`} role="dialog" aria-modal="true" aria-label={title} ref={ref}><div className="modal-heading"><h2>{title}</h2><button className="icon-button" aria-label="關閉" onClick={onClose}><X size={20}/></button></div>{children}</section></div>
}
function IdeaModal({onClose}){
 const [name,setName]=useState(''),[purpose,setPurpose]=useState(''),[note,setNote]=useState(''),[copied,setCopied]=useState(false),[fallback,setFallback]=useState(false);
 const prompt=`在 PrintLab 新建一個專案：${name||'未命名作品'}。\n用途：${purpose||'請和我一起釐清'}\n尺寸、材料或參考：${note||'待討論'}\n請先載入目前 PrintLab 工作空間的 AGENTS.md 和既有專案，核對是否已有對應作品。新作品使用 printlab new 建立，記錄專案 ID、需求和 Review/team.md 分工，再依已確認階段推進外形、建模與預覽。收尾用 printlab handoff 儲存交接。列印依具體任務確認。`;
 async function copy(){try{await navigator.clipboard.writeText(prompt);setCopied(true)}catch{setFallback(true)}}
 return <Modal title="讓一個想法開始" onClose={onClose}><p className="modal-intro">簡單寫下想做的物品，複製到我們的對話。Agent 會接著整理需求並建立專案。</p><label className="field">想做什麼<input autoFocus value={name} onChange={e=>setName(e.target.value)} placeholder="例如：桌邊耳機掛鉤"/></label><label className="field">它要解決什麼問題<textarea value={purpose} onChange={e=>setPurpose(e.target.value)} placeholder="怎麼使用，放在哪裡，需要承受什麼……" rows={3}/></label><label className="field">已知尺寸或參考<textarea value={note} onChange={e=>setNote(e.target.value)} placeholder="可以稍後在對話中補照片和尺寸" rows={2}/></label>{fallback&&<label className="field">複製下面的內容到對話<textarea readOnly value={prompt} rows={7} onFocus={e=>e.target.select()}/></label>}<button className="button primary full" disabled={!name.trim()} onClick={copy}>{copied?<Check size={18}/>:<Copy size={18}/>} {copied?'已複製，回到對話貼上':'複製需求到對話'}</button><p className="fine-print">這裡只整理需求，不會直接建立列印任務。</p></Modal>
}
function DocumentModal({document:doc,onClose}){
 const [text,setText]=useState(null),[error,setError]=useState('');useEffect(()=>{const controller=new AbortController();fetch(doc.url,{signal:controller.signal}).then(r=>{if(!r.ok)throw Error(`無法讀取資料（${r.status}）`);return r.text()}).then(setText).catch(e=>{if(e.name!=='AbortError')setError(e.message)});return()=>controller.abort()},[doc.url]);
 return <Modal title={doc.title||doc.name} onClose={onClose} wide><div className="document-meta"><span>{doc.path}</span><a href={doc.url} download className="text-link"><Download size={16}/>下載原文</a></div>{error?<div className="inline-error">{error}</div>:text===null?<p className="muted">正在讀取…</p>:<div className="markdown">{/\.md$/i.test(doc.path||'')?<ReactMarkdown>{text}</ReactMarkdown>:<pre className="source-text">{text}</pre>}</div>}</Modal>
}
function Cover({project:p}){const [failed,setFailed]=useState(false);useEffect(()=>setFailed(false),[p.cover_url]);return p.cover_url&&!failed?<img src={p.cover_url} onError={()=>setFailed(true)} alt={`${p.name} 模型預覽`} loading="lazy"/>:<div className="cover-empty"><Box size={44} strokeWidth={1}/><span>預覽待產生</span></div>}
function ProjectCard({project:p,onOpen}){return <article className="project-card-wrapper"><button className="project-card" onClick={()=>onOpen(p.id)}><div className="project-cover"><Cover project={p}/><span className="cover-id">{p.id}</span><span className="cover-open"><ArrowUpRight size={20}/></span></div><div className="project-card-top"><h3>{p.name}</h3><Status value={p.status}/></div><p>{p.summary||'等待記錄這個作品的用途與想法。'}</p><div className="project-card-meta"><span>{kinds[p.kind]||'作品'}{p.current_revision?` · ${p.current_revision}`:''}</span><span>{date(p.updated_at)}</span></div></button>{p.shop?.confirmed&&<a className="project-shop-link" href={`#/shop/${p.id}`}><ShoppingBag size={16}/>Shop · {p.shop.parts_reviewed?`${p.shop.count} 種配件`:"配件待整理"}<ArrowUpRight size={15}/></a>}</article>}
function DeviceSummary({device,base,compact=false}){const online=device?.state==='online',unconfigured=!device||device.state==='unconfigured';return <div className={`device-summary ${compact?'compact':''}`}><div className="section-eyebrow"><Printer size={16}/> 工作室裝置 <span className={`connection-dot ${online?'online':''}`}/></div><div className="device-name"><strong>{device?.printer?.model || device?.printer?.name || "待設定的拓竹印表機"}</strong></div><div className="device-status-line">{online?<CheckCircle2 size={17}/>:<Circle size={15}/>}<span>{online?'裝置已連線':unconfigured?'等待連線':'裝置離線'}</span></div><p>{device?.message||(unconfigured?'裝置連線完成後，這裡會顯示真實列印狀態。':'暫時無法讀取裝置狀態。')}</p><NativeLink base={base} path="/" className="button secondary full">開啟列印管理</NativeLink></div>}

function Overview({data,onNavigate,onIdea}){
 const projects=asArray(data.projects).filter(p=>p.status!=='archived'),feature=projects.find(p=>p.model_url||p.cover_url)||projects[0],printing=projects.filter(p=>['preparing','running','printing','paused','submitted','dispatching'].includes(p.status)),pending=asArray(data.action_items);
 return <><header className="page-heading"><div><span className="eyebrow">PRINTLAB MAKING SPACE</span><h1>把想法，做成實物。</h1><p>設計、驗證、列印。每一件作品，都留下可繼續的起點。</p></div><button className="button primary" onClick={onIdea}><Plus size={18}/>新想法</button></header>
 <Gallery onNavigate={onNavigate}/>
 <div className="overview-main"><section className="featured-project">{feature?<><div className="featured-head"><div className="section-eyebrow"><span className="mini-line"/>目前作品</div><Status value={feature.status}/></div><button className="featured-visual" onClick={()=>onNavigate(`projects/${feature.id}`)} aria-label={`開啟 ${feature.name}`}><Cover project={feature}/></button><div className="featured-foot"><div><span className="eyebrow">{feature.id} / {kinds[feature.kind]||'作品'}</span><h2>{feature.name}</h2><p>{feature.summary||'從一個想法開始，逐步打磨成可使用的物品。'}</p></div><button className="round-button" onClick={()=>onNavigate(`projects/${feature.id}`)} aria-label={`檢視 ${feature.name}`}><ArrowUpRight size={24}/></button></div></>:<Empty icon={Lightbulb} title="給下一個想法留個位置" description="描述一件你想做的物品，我們從用途和尺寸開始。"><button className="button primary" onClick={onIdea}>整理新想法<ArrowRight size={17}/></button></Empty>}</section>
 <aside className="overview-side"><DeviceSummary device={data.device} base={data.bambuddy_url}/><section className="studio-stats"><div><span className="stat-number">{projects.length.toString().padStart(2,'0')}</span><span>專案</span></div><div><span className="stat-number">{(data.library_count??0).toString().padStart(2,'0')}</span><span>資料</span></div><div><span className="stat-number">{printing.length.toString().padStart(2,'0')}</span><span>執行中</span></div></section><section className="small-note"><BookOpen size={20}/><div><h3>每一次嘗試，都有累積</h3><p>設計檔案、參數與實物回饋，會一起留在專案裡。</p><button className="text-link" onClick={()=>onNavigate('library')}>瀏覽資料與經驗<ArrowRight size={16}/></button></div></section></aside></div>
 <section className="section-block"><div className="section-heading"><div><span className="eyebrow">PROJECT COLLECTION</span><h2>工作台上的作品</h2></div><button className="text-link" onClick={()=>onNavigate('projects')}>全部專案<ArrowRight size={17}/></button></div>{projects.length?<div className="project-grid">{projects.slice(0,3).map(p=><ProjectCard key={p.id} project={p} onOpen={id=>onNavigate(`projects/${id}`)}/>)}</div>:<div className="quiet-empty">還沒有專案。第一件作品會從我們的下一次討論開始。</div>}</section>
 {pending.length>0&&<section className="attention-section"><div className="section-heading"><h2>下一步</h2><span className="muted">{pending.length} 件事</span></div>{pending.map((item,i)=><div className="attention-row" key={i}><span className="step-number">{String(i+1).padStart(2,'0')}</span><div><h3>{item.title}</h3><p>{item.detail}</p></div></div>)}</section>}
 </>
}
function ProjectCollection({projects,onNavigate,onIdea}){
 const [query,setQuery]=useState(''),[filter,setFilter]=useState('all');const filtered=projects.filter(p=>(filter==='all'?p.status!=='archived':filter==='archived'?p.status==='archived':p.kind===filter&&p.status!=='archived')&&`${p.name} ${p.id} ${p.summary||''}`.toLowerCase().includes(query.toLowerCase()));
 return <><header className="page-heading"><div><span className="eyebrow">PROJECT COLLECTION</span><h1>專案圖冊</h1><p>從第一版草圖，到真正放進生活裡的物品。</p><button className="text-link" onClick={()=>onNavigate('history')}>檢視全部列印，包括 Handy 等外部任務<ArrowRight size={16}/></button></div><button className="button primary" onClick={onIdea}><Plus size={18}/>新想法</button></header><div className="collection-toolbar"><div className="filter-tabs" role="group" aria-label="專案分類">{[['all','全部'],['functional','實用品'],['sculpture','造型'],['archived','已封存']].map(([v,n])=><button key={v} className={filter===v?'selected':''} onClick={()=>setFilter(v)}>{n}</button>)}</div><label className="search-box"><Search size={18}/><input aria-label="搜尋專案" placeholder="搜尋作品" value={query} onChange={e=>setQuery(e.target.value)}/></label></div>{filtered.length?<div className="project-grid collection-grid">{filtered.map(p=><ProjectCard key={p.id} project={p} onOpen={id=>onNavigate(`projects/${id}`)}/>)}</div>:<Empty icon={FolderOpen} title={query?'沒有符合的專案':'這裡還沒有作品'} description={query?'換一個關鍵字試試。':'在對話中提出想法，完成的設計會出現在這裡。'}/>}</>
}
function DimensionStrip({dimensions}){let d=dimensions;if(d&&!Array.isArray(d))d=[d.x??d.width,d.y??d.depth,d.z??d.height];return <div className="dimensions-strip">{['寬','深','高'].map((label,i)=><div key={label}><span>{label}</span><strong>{Number.isFinite(+d?.[i])&&d?.[i]!=null?Number(d[i]).toFixed(1):'—'}<small>mm</small></strong></div>)}</div>}
function ProjectDetail({id,onNavigate,menuOpen,onToggleMenu,theme,onToggleTheme,refreshing,onRefresh}){
 const [project,setProject]=useState(null),[error,setError]=useState(''),[dockTab,setDockTab]=useState('artifacts'),[dockOpen,setDockOpen]=useState(false),[revision,setRevision]=useState(null),[viewMode,setViewMode]=useState('assembled'),[revBuild,setRevBuild]=useState(null),[lightboxImg,setLightboxImg]=useState(null),[fileScope,setFileScope]=useState('rev'),[hotModel,setHotModel]=useState(null),[draftState,setDraftState]=useState(null);
 useEffect(()=>{let live=true;setProject(null);setError('');setDockTab('artifacts');setDockOpen(false);setViewMode('assembled');setRevBuild(null);setFileScope('rev');setHotModel(null);setDraftState(null);let loaded=false;const load=()=>request('/api/projects/'+encodeURIComponent(id)).then(p=>{if(live){setProject(p);setError('');if(!loaded){setRevision(p.current_revision);loaded=true}}}).catch(e=>live&&setError(e.message));load();addEventListener('printlab:refresh',load);return()=>{live=false;removeEventListener('printlab:refresh',load)}},[id]);
 const revBuildUrl=asArray(project?.files).find(f=>f.path===`Exports/${revision}/build.json`)?.url||null;
 useEffect(()=>{
  if(!revision||!revBuildUrl){setRevBuild(null);return}
  const ctrl=new AbortController();
  fetch(revBuildUrl,{cache:'no-store',signal:ctrl.signal}).then(r=>r.ok?r.json():null).then(d=>{if(!ctrl.signal.aborted)setRevBuild(d)}).catch(e=>{if(e.name!=='AbortError')setRevBuild(null)});
  return()=>ctrl.abort();
 },[revision,revBuildUrl]);
 const utilityButtons=<div className="topbar-actions detail-topbar-actions">
   <button className="icon-button" onClick={onToggleTheme} aria-label={theme==='light'?'切換深色模式':'切換淺色模式'} title="切換主題">{theme==='light'?<Moon size={17}/>:<Sun size={17}/>}</button>
   <button className={`icon-button ${refreshing?'refreshing':''}`} onClick={onRefresh} aria-label="重新整理工作室" title="重新整理"><RefreshCw size={16}/></button>
 </div>;
 const menuToggle=<button className="icon-button" onClick={onToggleMenu} aria-label={menuOpen?'關閉導覽選單':'開啟導覽選單'} aria-expanded={menuOpen} title={menuOpen?'收合導覽':'展開導覽'}>{menuOpen?<PanelLeftClose size={18}/>:<PanelLeftOpen size={18}/>}</button>;
 if(error)return <><header className="topbar detail-topbar"><div className="detail-topbar-left">{menuToggle}<button className="detail-back" onClick={()=>onNavigate('projects')}><ArrowLeft size={15}/>圖冊</button><span className="topbar-divider">/</span><span className="detail-id-chip">{id}</span></div>{utilityButtons}</header><div className="detail-fallback-wrap"><Empty icon={AlertCircle} title="專案暫時無法開啟" description={error}><button className="button secondary" onClick={()=>onNavigate('projects')}>返回圖冊</button></Empty></div></>;
 if(!project)return <><header className="topbar detail-topbar"><div className="detail-topbar-left">{menuToggle}<button className="detail-back" onClick={()=>onNavigate('projects')}><ArrowLeft size={15}/>圖冊</button><span className="topbar-divider">/</span><span className="detail-id-chip">{id}</span></div>{utilityButtons}</header><div className="detail-fallback-wrap"><Loading/></div></>;
 const p=project,files=asArray(p.files),revisions=[...new Set(files.map(f=>f.path?.match(/(?:^|\/)(v\d+)(?:\/|$)/)?.[1]).filter(Boolean))].sort((a,b)=>Number(b.slice(1))-Number(a.slice(1)));if(p.current_revision&&!revisions.includes(p.current_revision))revisions.unshift(p.current_revision);
 const latest=revision===p.current_revision;const revMatcher=revision?new RegExp(`(?:^|/)${revision}(?:/|$)`):null;const revFiles=revMatcher?files.filter(f=>revMatcher.test(f.path||'')):[];
 const assembledModel=draftState?draftState.model_url:((hotModel&&hotModel.rev===revision)?hotModel.url:(latest?p.model_url:(revFiles.find(f=>f.path.endsWith('/model.glb'))?.url||revFiles.find(f=>f.path.endsWith('.glb')&&!f.path.endsWith('/exploded.glb'))?.url||revFiles.find(f=>f.path.endsWith('.glb'))?.url)));const explodedModel=draftState?null:(revFiles.find(f=>f.path.endsWith('/exploded.glb'))?.url||null);const activeMode=(viewMode==='exploded'&&explodedModel)?'exploded':'assembled';const model=activeMode==='exploded'?explodedModel:assembledModel;const baseCover=draftState?draftState.cover_url:(latest?p.cover_url:revFiles.find(f=>/cover\.(png|jpe?g)$/.test(f.path))?.url);const explodedCover=revFiles.find(f=>/exploded_(colored|quad)\.(png|jpe?g)$/.test(f.path))?.url;const cover=activeMode==='exploded'?(explodedCover||baseCover):baseCover;
 const handleDraftUpdate=res=>{if(res?.model_url){setDraftState(res)}};
 const handleDraftDiscard=()=>{setDraftState(null)};
 const handleRebuilt=res=>{setDraftState(null);if(res?.rev){setRevision(res.rev);setHotModel({rev:res.rev,url:res.model_url});dispatchEvent(new Event('printlab:refresh'))}};
 const revExportLinks=draftState?[['GLB',draftState.exports?.glb],['STL',draftState.exports?.stl],['3MF',draftState.exports?.threemf],['STEP',draftState.exports?.step]].filter(([,u])=>u):[['GLB',model],['STL',revFiles.find(f=>f.path.endsWith('/model.stl'))?.url||revFiles.find(f=>/\.stl$/i.test(f.path)&&!f.path.includes('/parts/'))?.url],['3MF',revFiles.find(f=>f.path.endsWith('/model.3mf'))?.url||revFiles.find(f=>/\.3mf$/i.test(f.path))?.url],['STEP',revFiles.find(f=>f.path.endsWith('/model.step'))?.url||revFiles.find(f=>/\.step$/i.test(f.path))?.url]].filter(([,u])=>u);
 const revPngAll=revFiles.filter(f=>/\.png$/i.test(f.path||''));const revPngMain=revPngAll.filter(f=>(f.path||'').startsWith('Preview/'));const revPngQuad=revPngAll.filter(f=>!(f.path||'').startsWith('Preview/'));
 const rev3mf=revFiles.filter(f=>/\.3mf$/i.test(f.path||''));
 const revStl=revFiles.filter(f=>/\.stl$/i.test(f.path||'')).sort((a,b)=>((a.path||'').includes('/parts/')?1:0)-((b.path||'').includes('/parts/')?1:0));
 const revArtifactCount=revPngAll.length+rev3mf.length+revStl.length;
 const partMetaMap={};if(revBuild?.parts&&typeof revBuild.parts==='object'){for(const info of Object.values(revBuild.parts)){if(info?.file)partMetaMap[info.file]=info}}
 const guideMap={};for(const g of asArray(revBuild?.print_guide)){if(g?.part)guideMap[g.part]=g}
 const activeDims=revBuild?.dimensions_mm??(latest?p.dimensions_mm:null);const revVolCm3=revBuild?.lightweight_metrics?.lightweight_total_cm3??null;
 const downloadable=files.filter(f=>!f.path?.includes('Sessions/')&&!f.path?.includes('Review/')&&!f.path?.endsWith('.lock'));
 const visibleDownloadable=(fileScope==='rev'&&revMatcher)?downloadable.filter(f=>revMatcher.test(f.path||'')):downloadable;
 const reviews=asArray(p.reviews),sessions=asArray(p.sessions);const history=[...reviews.map(r=>({...r,type:'實物復盤'})),...sessions.map(s=>({...s,type:'工作階段交接'}))];
 const stlNote=f=>{const pm=partMetaMap[f.path],gm=guideMap[f.path.split('/').at(-1)];return [gm?.qty!=null?`×${gm.qty}`:null,pm?.volume_cm3!=null?`${pm.volume_cm3} cm³`:null,pm?.dimensions_mm?`${pm.dimensions_mm.x}×${pm.dimensions_mm.y}×${pm.dimensions_mm.z} mm`:null,gm?.supports||null].filter(Boolean).join(' · ')};
 const dockTabs=[
   {id:'artifacts',label:'版本資源',count:revArtifactCount},
   {id:'brief',label:'需求與決定'},
   {id:'files',label:'專案檔案',count:visibleDownloadable.length},
   {id:'prints',label:'切片與列印',count:asArray(p.prints).length},
   {id:'review',label:'復盤與接續',count:history.length},
   {id:'confirm',label:'列印確認卡'},
 ];
 const onSelectDockTab=key=>{
   if(dockOpen&&dockTab===key){setDockOpen(false)}
   else{setDockTab(key);setDockOpen(true)}
 };
 const materialSummary=p.current_attempt?.mapping?.material||asArray(p.current_attempt?.sliced_filament_types).join(' / ')||'材料尚未記錄';
 return <>
 <header className="topbar detail-topbar">
   <div className="detail-topbar-left">
     {menuToggle}
     <button className="detail-back" onClick={()=>onNavigate('projects')} title="返回專案圖冊"><ArrowLeft size={15}/><span>圖冊</span></button>
     <span className="topbar-divider">/</span>
     <span className="detail-id-chip">{p.id}</span>
     <h1 className="detail-topbar-title" title={p.name}>{p.name}</h1>
     <Status value={p.status}/>
   </div>
   <div className="detail-topbar-right">
     {explodedModel&&<div className="model-mode-toggle" role="group" aria-label="模型展示模式"><button type="button" className={activeMode==='assembled'?'selected':''} aria-pressed={activeMode==='assembled'} onClick={()=>setViewMode('assembled')}>組裝</button><button type="button" className={activeMode==='exploded'?'selected':''} aria-pressed={activeMode==='exploded'} onClick={()=>setViewMode('exploded')}>爆炸</button></div>}
     {revisions.length>0&&<label className="revision-select detail-rev-select" title="切換模型版本"><Layers3 size={15}/><select aria-label="模型版本" value={revision||''} onChange={e=>setRevision(e.target.value)}>{revisions.map(v=><option key={v} value={v}>{v}{v===p.current_revision?' · 目前':''}</option>)}</select></label>}
     <span className="updated-note detail-updated">{date(p.updated_at)}</span>
     {utilityButtons}
   </div>
 </header>
 <div className="detail-workbench">
   {p.current_attempt&&<CurrentAttempt record={p.current_attempt}/>}
   <div className="detail-top">
     <section className="model-stage" aria-label="三維模型預覽">
       <Suspense fallback={<div className="model-viewer model-loading">載入三維檢視器…</div>}>
         <ModelViewer url={model} cover={cover} name={p.name} preserveViewKey={`${p.id}:${activeMode}`} projectId={p.id} revision={draftState?'草稿':(revision||'')}/>
       </Suspense>
       <div className="model-stage-bottom">
         <span className="model-stage-meta">{model?(draftState?'草稿預覽 · 尚未儲存為正式版本':`${revision||''}${activeMode==='exploded'?' · 爆炸分解':''} · ${materialSummary}`):'等待模型產生'}</span>
         {revExportLinks.length>0&&<div className="model-export-links">{revExportLinks.map(([fmt,u])=><a key={fmt} className="text-link" href={u} download><Download size={13}/>{fmt}</a>)}</div>}
       </div>
     </section>
     <aside className="detail-sidebar" aria-label="設計規格與參數">
       {p.summary&&<p className="detail-summary">{p.summary}</p>}
       <div className="detail-spec-block">
         <div className="section-eyebrow">設計規格{draftState?' · 草稿':(revision?` · ${revision}`:'')}</div>
         <DimensionStrip dimensions={draftState?.telemetry?.dimensions_mm??activeDims}/>
       </div>
       <Suspense fallback={null}><ParamPanel projectId={p.id} onDraftUpdate={handleDraftUpdate} onDraftDiscard={handleDraftDiscard} onRebuilt={handleRebuilt}/></Suspense>
       <Suspense fallback={null}><PrintabilityCard projectId={p.id} revision={revision} refreshKey={hotModel?.url||''} overrideData={draftState?.printability||null} isDraft={Boolean(draftState)}/></Suspense>
       <dl className="spec-list"><div><dt>專案</dt><dd>{p.id}</dd></div><div><dt>檢視版本</dt><dd>{revision||'尚未產生'}{latest&&revision?'（目前）':''}</dd></div>{revVolCm3!=null&&<div><dt>版本總體積</dt><dd>{revVolCm3} cm³</dd></div>}<div><dt>設計方向</dt><dd>{kinds[p.kind]||'待確認'}</dd></div><div><dt>製作紀錄</dt><dd>{asArray(p.prints).length} 筆</dd></div><div><dt>材料</dt><dd>{materialSummary}</dd></div><div><dt>實物驗收</dt><dd>{p.status==='completed'?'已完成':'尚未完成'}</dd></div></dl>
       <a className="project-shop-link detail-shop-link" href={`#/shop/${p.id}`}><ShoppingBag size={16}/>Shop · {p.shop?.confirmed?(p.shop.parts_reviewed?`${p.shop.count} 種配件`:"配件待整理"):"尚未決定製作"}<ArrowUpRight size={15}/></a>
       <div className="approval-note"><CheckCircle2 size={18}/><h3>{p.current_attempt?.has_dispatch_receipt?'本次任務已下發':'看清楚，再開始列印'}</h3><p>{p.current_attempt?.has_dispatch_receipt?'送出時的確認儲存在下方「列印確認卡」；目前僅讀取狀態，不會重複傳送。':'在對話裡確認具體版本、材料與列印板準備情況後，才會傳送任務。'}</p></div>
     </aside>
   </div>
   <section className={`detail-dock ${dockOpen?'is-open':''}`} aria-label="專案次要資訊">
     <div className="detail-dock-bar">
       <div className="detail-tabs" role="tablist" aria-label="專案內容">
         {dockTabs.map(t=><button type="button" role="tab" aria-selected={dockOpen&&dockTab===t.id} key={t.id} className={dockOpen&&dockTab===t.id?'selected':''} onClick={()=>onSelectDockTab(t.id)}>{t.label}{t.count>0&&<span>{t.count}</span>}</button>)}
       </div>
       <button type="button" className="detail-dock-toggle" onClick={()=>setDockOpen(v=>!v)} aria-expanded={dockOpen} title={dockOpen?'收合下方資訊列':'展開下方資訊列'}>
         <span>{dockOpen?'收合':'展開'}</span>
         {dockOpen?<ChevronDown size={15}/>:<ChevronUp size={15}/>}
       </button>
     </div>
     {dockOpen&&<div className="detail-dock-body" role="tabpanel">
       {dockTab==='artifacts'&&<>
         {revArtifactCount>0?<div className="rev-assets-inline">
           <div className="rev-assets-head"><div><h3>{revision||'目前版本'} 輸出檔案與預覽</h3></div><span className="rev-assets-counts">PNG {revPngAll.length} · 3MF {rev3mf.length} · STL {revStl.length}</span></div>
           {revPngMain.length>0&&<div className="rev-png-grid compact">{revPngMain.map(f=>{const name=f.name||f.path.split('/').at(-1);return <article className="rev-png-card" key={f.path}><button type="button" className="rev-png-thumb" onClick={()=>setLightboxImg({title:name,url:f.url,path:f.path,size:f.size})} aria-label={`放大檢視 ${name}`}><img src={f.url} alt={name} loading="lazy"/></button><div className="rev-png-meta"><div><strong>{name}</strong><span>{sizeText(f.size)}</span></div><a href={f.url} download className="text-link"><Download size={14}/>PNG</a></div></article>})}</div>}
           {revPngQuad.length>0&&<details className="rev-quad-details" open><summary>四視角健檢圖（{revPngQuad.length} 張）</summary><div className="rev-png-grid compact">{revPngQuad.map(f=>{const name=f.name||f.path.split('/').at(-1);return <article className="rev-png-card" key={f.path}><button type="button" className="rev-png-thumb" onClick={()=>setLightboxImg({title:name,url:f.url,path:f.path,size:f.size})} aria-label={`放大檢視 ${name}`}><img src={f.url} alt={name} loading="lazy"/></button><div className="rev-png-meta"><div><strong>{name}</strong><span>{sizeText(f.size)}</span></div><a href={f.url} download className="text-link"><Download size={14}/>PNG</a></div></article>})}</div></details>}
           <div className="rev-asset-columns"><div className="rev-asset-group"><h3>3MF 列印專案（{rev3mf.length}）</h3>{rev3mf.length?<div className="rev-asset-list">{rev3mf.map(f=>{const name=f.name||f.path.split('/').at(-1);return <a key={f.path} href={f.url} download className="rev-asset-row"><Package size={17}/><div><strong>{name}</strong><span>{f.path}</span></div><small>{sizeText(f.size)}</small><Download size={15}/></a>})}</div>:<p className="rev-asset-empty">此版本未產生 3MF 打包檔。</p>}</div>
           <div className="rev-asset-group"><h3>STL 模型與零件（{revStl.length}）</h3>{revStl.length?<div className="rev-asset-list">{revStl.map(f=>{const name=f.name||f.path.split('/').at(-1),note=stlNote(f);return <a key={f.path} href={f.url} download className="rev-asset-row"><Box size={17}/><div><strong>{name}</strong><span>{note||f.path}</span></div><small>{sizeText(f.size)}</small><Download size={15}/></a>})}</div>:<p className="rev-asset-empty">此版本未產生 STL 檔案。</p>}</div></div>
         </div>:<Empty icon={FolderOpen} title="此版本尚無輸出資源" description="切換其他版本或完成模型匯出後，預覽圖與檔案會彙整在此。"/>}
       </>}
       {dockTab==='brief'&&<div className="document-columns"><article><div className="section-eyebrow">設計任務</div><div className="markdown"><ReactMarkdown>{p.brief||'需求還在整理中。'}</ReactMarkdown></div></article><article><div className="section-eyebrow">歷史決定 · 目前任務以確認卡為準</div><div className="markdown"><ReactMarkdown>{p.decisions||'還沒有記錄設計決定。'}</ReactMarkdown></div></article></div>}
       {dockTab==='files'&&<><div className="rev-file-scope"><div className="filter-tabs" role="group" aria-label="檔案版本篩選"><button type="button" className={fileScope==='rev'?'selected':''} onClick={()=>setFileScope('rev')}>僅看 {revision||'目前版本'}</button><button type="button" className={fileScope==='all'?'selected':''} onClick={()=>setFileScope('all')}>全部版本 ({downloadable.length})</button></div></div>{visibleDownloadable.length?<div className="file-list">{visibleDownloadable.map(f=><a key={f.path} href={f.url} download className="file-row"><FileText size={18}/><div><strong>{f.name||f.path.split('/').at(-1)}</strong><span>{f.path}</span></div><small>{sizeText(f.size)}</small><Download size={16}/></a>)}</div>:<Empty icon={FolderOpen} title="檔案會隨設計逐步累積" description="源模型、預覽與切片成果會依版本儲存在專案裡。"/>}</>}
       {dockTab==='prints'&&(asArray(p.prints).length?<div className="print-list">{p.prints.map((r,i)=><PrintRecord key={r.id||i} record={r} index={i} current={r.id===p.current_attempt?.id}/>)}</div>:<Empty icon={Printer} title="還沒有開始列印" description="模型檢查與試切片完成後，我們會在對話中確認第一份列印任務。"/>)}
       {dockTab==='review'&&(history.length?<div className="history-list">{history.map((r,i)=><article key={i}><span className="eyebrow">{r.type}</span><h3>{r.name}</h3><div className="markdown"><ReactMarkdown>{r.text||r.content||''}</ReactMarkdown></div></article>)}</div>:<Empty icon={BookOpen} title="讓下一次更容易" description="每次討論的交接、實物測量與使用回饋，都會留在這裡。"/>)}
       {dockTab==='confirm'&&<ConfirmationCard projectId={p.id}/>}
     </div>}
   </section>
 </div>
 {lightboxImg&&<Modal title={lightboxImg.title} onClose={()=>setLightboxImg(null)} wide><div className="document-meta"><span>{lightboxImg.path} · {sizeText(lightboxImg.size)}</span><a href={lightboxImg.url} download className="text-link"><Download size={16}/>下載原圖</a></div><img className="rev-lightbox-img" src={lightboxImg.url} alt={lightboxImg.title}/></Modal>}
 </>;
}
function PrintRecord({record:r,index,current=false}){
 const reconciliation=r.reconciliation,stale=reconciliation&&reconciliation.state!=='current';const trial=r.trial_only===true||r.state==='awaiting_configuration',duration=estimateDuration(r.estimates?.prediction_seconds),weight=estimateWeight(r.estimates?.weight_grams),bed=r.curr_bed_type||r.requested_bed_type;
 return <article className="print-record"><div className="print-row"><Printer size={22}/><div><h3>{r.name||(trial?'試切片':`列印紀錄 ${index+1}`)}{current&&<span className="print-attempt-current">目前嘗試</span>}</h3><p>{r.revision||r.project_revision||'版本待記錄'} · {time(r.created_at||r.submitted_at)}</p><p>{r.id} · {r.mapping?.transport==='bambu_native'?'原生內部儲存':'列印佇列'}{r.retry_of?` · 重試來源 ${r.retry_of.job_id||r.retry_of}`:''}</p>{(r.message||r.error)&&<p>{r.message||r.error}</p>}</div><Status value={trial?'awaiting_configuration':r.state||r.status}/></div>{r.execution_phase&&<p className="print-phase-note">{r.execution_phase}</p>}{stale&&<p className="print-stale"><WifiOff size={15}/><span>狀態更新不可用，目前顯示上次狀態。{reconciliation.last_success_at?` 最近更新：${time(reconciliation.last_success_at)}`:''}</span></p>}{(duration||weight||bed)&&<div className="slice-estimates">{duration&&<div><span>預計耗時</span><strong>{duration}</strong></div>}{weight&&<div><span>預計用料</span><strong>{weight}</strong></div>}{bed&&<div><span>切片板型</span><strong>{bed}</strong></div>}<p>耗時與用料為切片估算{trial?'；設定核對後再確認列印。':'，以實際列印為準。'}</p></div>}{trial&&asArray(r.configuration_issues).length>0&&<details className="configuration-issues"><summary>待核對項目 · {r.configuration_issues.length}</summary><ul>{r.configuration_issues.map((issue,i)=><li key={i}>{issue}</li>)}</ul></details>}</article>
}
function Library({onDocument}){
 const [data,setData]=useState(null),[error,setError]=useState(''),[query,setQuery]=useState(''),[category,setCategory]=useState('all');useEffect(()=>{let live=true;const load=()=>request('/api/library').then(d=>{if(live){setData(d);setError('')}}).catch(e=>live&&setError(e.message));load();addEventListener('printlab:refresh',load);return()=>{live=false;removeEventListener('printlab:refresh',load)}},[]);const docs=asArray(data?.documents).map(d=>({...d,category:d.category?.startsWith('Context')?'Context':d.category?.split('/')[1]||d.category||'Library'})),categories=[...new Set(docs.map(d=>d.category||'Library'))],filtered=docs.filter(d=>(category==='all'||(d.category||'Library')===category)&&`${d.title} ${d.path}`.toLowerCase().includes(query.toLowerCase()));
 function open(d){if(/\.(pdf|png|jpe?g|webp)$/i.test(d.path))window.open(d.url,'_blank','noopener,noreferrer');else onDocument(d)}
 return <><header className="page-heading"><div><span className="eyebrow">KNOWLEDGE, KEPT CLOSE</span><h1>資料與經驗</h1><p>從可靠資料出發，把自己的經驗留給下一件作品。</p></div><span className="heading-count">{docs.length}<small>份資料</small></span></header><div className="library-intro"><div><BookOpen size={24}/><h3>原文可追溯，經驗有出處</h3><p>官方規格、本機設定與實物經驗分別記錄。每個新工作階段都從這些共同資料接手。</p></div><div><span className="eyebrow">YOUR WORKSPACE</span><strong>PrintLab / Library</strong><span>檔案本身就是長期資料</span></div></div><div className="collection-toolbar library-toolbar"><div className="filter-tabs scroll-tabs" role="group" aria-label="資料分類"><button className={category==='all'?'selected':''} onClick={()=>setCategory('all')}>全部</button>{categories.map(c=><button key={c} className={category===c?'selected':''} onClick={()=>setCategory(c)}>{categoryNames[c]||c}</button>)}</div><label className="search-box"><Search size={18}/><input aria-label="搜尋資料" placeholder="尋找資料" value={query} onChange={e=>setQuery(e.target.value)}/></label></div>{error?<Empty icon={AlertCircle} title="暫時無法讀取資料" description={error}/>:!data?<Loading/>:filtered.length?<div className="library-list">{filtered.map(d=><button className="library-row" key={d.path} onClick={()=>open(d)}><div className="document-icon"><FileText size={23} strokeWidth={1.4}/></div><div className="document-info"><h3>{d.title||d.path.split('/').at(-1)}</h3><span>{d.path}</span></div><span className="category-label">{categoryNames[d.category]||d.category||'資料'}</span><ArrowUpRight size={19}/></button>)}</div>:<Empty icon={Search} title="找不到對應資料" description="換一個關鍵字或分類。"/>}</>
}
function DevicePage({data,onRefresh,onDocument}){
 const device=data.device||{},raw=device.printer||{},printer={...raw,nozzle_temp:raw.nozzle_temp??raw.temperatures?.nozzle??raw.temperatures?.nozzle_temp,bed_temp:raw.bed_temp??raw.temperatures?.bed??raw.temperatures?.bed_temp,remaining_minutes:raw.remaining_minutes??raw.remaining_time},inventory=data.inventory||{state:'unconfigured',items:[]},online=device.state==='online';const metrics=[['列印進度',printer.progress==null?'—':`${printer.progress}%`],['噴嘴溫度',printer.nozzle_temp==null?'—':`${printer.nozzle_temp} °C`],['熱床溫度',printer.bed_temp==null?'—':`${printer.bed_temp} °C`],['剩餘時間',printer.remaining_minutes==null?'—':`${printer.remaining_minutes} 分鐘`]];
 return <><header className="page-heading"><div><span className="eyebrow">PRINTING, IN VIEW</span><h1>裝置與材料</h1><p>真實狀態來自印表機，庫存與執行紀錄由 Bambuddy 管理。</p></div><button className="button secondary" onClick={onRefresh}><RefreshCw size={17}/>重新整理狀態</button></header><div className="device-page-grid"><DeviceSummary device={device} base={data.bambuddy_url}/><section className="device-live"><div className="section-heading"><h2>{online?(device.stale?'狀態已過期':'目前狀態'):'等待裝置資料'}</h2><span className="updated-note">{time(device.updated_at)}</span></div><div className="live-metrics">{metrics.map(([k,v])=><div key={k}><span>{k}</span><strong>{v}</strong></div>)}</div><div className="device-data-note">{online?<CheckCircle2 size={17}/>:<WifiOff size={17}/>}<span>{online?(device.stale?'裝置在線，但遙測時間未知或已過期；這些資料不能視為即時狀態。':'此處顯示最近一次讀取的裝置資料。'):'尚未收到有效遙測，不顯示推測的溫度或進度。'}</span></div></section></div><AMSSlots device={device} onRefresh={onRefresh}/><section className="section-block"><div className="section-heading"><div><span className="eyebrow">MATERIALS</span><h2>可用耗材</h2></div><NativeLink base={data.bambuddy_url} path="/inventory">管理庫存</NativeLink></div><MaterialInventory inventory={inventory}/></section><section className="device-shortcuts"><NativeLink base={data.bambuddy_url} path="/queue" className="shortcut"><Layers3 size={23}/><div><strong>列印佇列</strong><span>檢視等待執行的任務</span></div></NativeLink><NativeLink base={data.bambuddy_url} path="/archives" className="shortcut"><Clock3 size={23}/><div><strong>列印歷史</strong><span>檢視實際執行與封存</span></div></NativeLink><button className="shortcut" onClick={()=>onDocument({title:'本機裝置設定',path:'Library/Devices/X2D/installed.md',url:'/api/documents/Library/Devices/X2D/installed.md'})}><Settings2 size={23}/><div><strong>本機裝置卡</strong><span>韌體、噴嘴與供料設定</span></div><ArrowUpRight size={16}/></button></section></>
}

function App(){
 const [route,navigate]=useHash(),[overview,setOverview]=useState(null),[error,setError]=useState(''),[refreshing,setRefreshing]=useState(false),[idea,setIdea]=useState(false),[doc,setDoc]=useState(null),[theme,setTheme]=useState(()=>{try{return localStorage.getItem('printlab-theme')||'light'}catch{return 'light'}}),[mobileMenu,setMobileMenu]=useState(false),[sidebarCollapsed,setSidebarCollapsed]=useState(false),[detailMenuOpen,setDetailMenuOpen]=useState(false);
 const isDetail=route.startsWith('projects/');
 const active=isDetail?'projects':route.startsWith('shop')?'shop':route;
 const go=r=>{navigate(r);setMobileMenu(false);setDetailMenuOpen(false)};
 useEffect(()=>{setDetailMenuOpen(false);setMobileMenu(false)},[route]);
 useEffect(()=>{
  if(!detailMenuOpen&&!mobileMenu)return;
  const onKey=e=>{if(e.key==='Escape'){setDetailMenuOpen(false);setMobileMenu(false)}};
  addEventListener('keydown',onKey);
  return()=>removeEventListener('keydown',onKey);
 },[detailMenuOpen,mobileMenu]);
 async function refresh(){setRefreshing(true);try{const data=await request('/api/overview');setOverview(data);setError('');window.dispatchEvent(new Event('printlab:refresh'))}catch(e){setError(e.message)}finally{setRefreshing(false)}}
 useEffect(()=>{refresh();const id=setInterval(refresh,30000);return()=>clearInterval(id)},[]);
 useEffect(()=>{document.documentElement.dataset.theme=theme;try{localStorage.setItem('printlab-theme',theme)}catch{}},[theme]);
 useEffect(()=>{if(window.parent===window)return;const origin=trustedBambuddyOrigin(document.referrer,location.origin);if(!origin)return;const listener=e=>{if(e.source!==window.parent||e.origin!==origin||e.data?.type!=='bambuddy:theme')return;const t=e.data.theme||e.data.mode;if(t==='light'||t==='dark')setTheme(t)};addEventListener('message',listener);window.parent.postMessage({type:'bambuddy:theme-request'},origin);return()=>removeEventListener('message',listener)},[]);
 const toggleMenu=()=>{if(isDetail){setDetailMenuOpen(v=>!v)}else if(window.innerWidth<=640){setMobileMenu(v=>!v)}else{setSidebarCollapsed(v=>!v)}};
 const drawerVisible=isDetail?detailMenuOpen:mobileMenu;
 const body=()=>{
   if(!overview)return error?<Empty icon={WifiOff} title="暫時無法連線至工作室" description={error}><button className="button primary" onClick={refresh}><RefreshCw size={16}/>重新連線</button></Empty>:<Loading/>;
   if(isDetail)return <ProjectDetail id={route.split('/')[1]} onNavigate={go} menuOpen={detailMenuOpen} onToggleMenu={toggleMenu} theme={theme} onToggleTheme={()=>setTheme(t=>t==='light'?'dark':'light')} refreshing={refreshing} onRefresh={refresh}/>;
   if(route==='projects')return <ProjectCollection projects={asArray(overview.projects)} onNavigate={go} onIdea={()=>setIdea(true)}/>;
   if(route==='shop'||route.startsWith('shop/'))return <Shop key={route} projectId={route.split('/')[1]} onNavigate={go}/>;
   if(route==='prepared')return <Prepared/>;
   if(route==='history')return <History onNavigate={go}/>;
   if(route==='favorites')return <Favorites onNavigate={go}/>;
   if(route==='library')return <Library onDocument={setDoc}/>;
   if(route==='device')return <DevicePage data={overview} onRefresh={refresh} onDocument={setDoc}/>;
   return <Overview data={overview} onNavigate={go} onIdea={()=>setIdea(true)}/>;
 };
 const sidebarClass=['sidebar',isDetail?'is-detail-sidebar':'',(!isDetail&&sidebarCollapsed)?'is-collapsed':'',drawerVisible?'menu-open':''].filter(Boolean).join(' ');
 return <div className={`app-shell ${isDetail?'is-detail-route':''} ${(!isDetail&&sidebarCollapsed)?'sidebar-collapsed':''}`}>
   {drawerVisible&&<div className={`sidebar-backdrop ${isDetail?'is-detail-backdrop':''}`} onClick={()=>{setDetailMenuOpen(false);setMobileMenu(false)}} aria-hidden="true"/>}
   <aside className={sidebarClass}>
     <a className="brand" href="#/overview" onClick={()=>{setMobileMenu(false);setDetailMenuOpen(false)}}><span className="brand-icon"><Logo/></span><div><strong>PrintLab</strong><small>我的設計工作室</small></div></a>
     <div className="sidebar-label">工作空間</div>
     <nav aria-label="主導覽">{tabs.map(({id,name,icon:Icon})=><a key={id} href={`#/${id}`} onClick={()=>{setMobileMenu(false);setDetailMenuOpen(false)}} className={active===id?'active':''} aria-current={active===id?'page':undefined}><Icon size={19} strokeWidth={1.6}/>{name}{id==='projects'&&overview&&<span className="nav-count">{asArray(overview.projects).length}</span>}</a>)}</nav>
     <div className="sidebar-bottom"><a className="native-nav" href="https://github.com/AFangTeam/PrintLab/blob/main/docs/GETTING_STARTED.md" target="_blank" rel="noreferrer"><BookOpen size={18}/>使用指南<ArrowUpRight size={16}/></a><div className="workspace-indicator"><span className="workspace-symbol">P</span><div><strong>個人工作空間</strong><span>本機檔案 · 持續累積</span></div></div><NativeLink base={overview?.bambuddy_url} path="/" className="native-nav"><Printer size={18}/>Bambuddy<ArrowUpRight size={16}/></NativeLink></div>
   </aside>
   <div className={`main-shell ${isDetail?'is-detail-shell':''}`}>
     {!isDetail&&<header className="topbar"><div className="topbar-left"><button className="icon-button sidebar-toggle-btn" onClick={toggleMenu} aria-label={sidebarCollapsed?'展開導覽':'收合導覽'} title={sidebarCollapsed?'展開導覽':'收合導覽'}>{sidebarCollapsed?<PanelLeftOpen size={19}/>:<PanelLeftClose size={19}/>}</button><button className="icon-button mobile-menu-button" onClick={()=>setMobileMenu(v=>!v)} aria-label={mobileMenu?'關閉導覽':'開啟導覽'} aria-expanded={mobileMenu}>{mobileMenu?<X size={22}/>:<Menu size={22}/>}</button><span className="topbar-label">設計工作室</span><span className="topbar-divider">/</span><span>{tabs.find(t=>t.id===active)?.name||'總覽'}</span></div><div className="topbar-actions"><button className="icon-button" onClick={()=>setTheme(theme==='light'?'dark':'light')} aria-label={theme==='light'?'切換深色模式':'切換淺色模式'} title="切換主題">{theme==='light'?<Moon size={18}/>:<Sun size={18}/>}</button><button className={`icon-button ${refreshing?'refreshing':''}`} onClick={refresh} aria-label="重新整理工作室" title="重新整理"><RefreshCw size={17}/></button></div></header>}
     <main id="main-content" className={isDetail?'is-detail-main':''}>
       {error&&overview&&<div className="stale-banner"><WifiOff size={16}/>重新整理失敗，目前顯示上次讀取的資訊。<button onClick={refresh}>重試</button></div>}
       {body()}
       {!isDetail&&<footer className="page-footer"><span>PrintLab · 從想法到實物</span><span>{overview?.updated_at?`資料讀取於 ${time(overview.updated_at)}`:'本機工作空間'}</span></footer>}
     </main>
   </div>
   {idea&&<IdeaModal onClose={()=>setIdea(false)}/>}
   {doc&&<DocumentModal document={doc} onClose={()=>setDoc(null)}/>}
 </div>;
}
createRoot(document.getElementById('root')).render(<App/>);
