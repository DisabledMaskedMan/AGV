import * as THREE from 'three';
import {OrbitControls} from './vendor/OrbitControls.js';
import {TransformControls} from './vendor/TransformControls.js';
import {statusView,topicView} from './status.js';
import {DisplayStats,transportView} from './display.js';
const $=id=>document.getElementById(id), keys=['min_x','max_x','min_y','max_y','min_z','max_z'];
const serviceBase=new URL('./',location.href);
function socketUrl(path){const url=new URL(path,serviceBase);url.protocol=location.protocol==='https:'?'wss:':'ws:';return url.href;}
const viewport=$('viewport'), scene=new THREE.Scene();
scene.background=new THREE.Color('#101821');
const camera=new THREE.PerspectiveCamera(55,1,.01,2000);camera.up.set(0,0,1);
const renderer=new THREE.WebGLRenderer({antialias:true});renderer.setPixelRatio(Math.min(devicePixelRatio,2));viewport.prepend(renderer.domElement);
const orbit=new OrbitControls(camera,renderer.domElement);
function resetView(){camera.position.set(4,-4,3);orbit.target.set(1,0,.2);orbit.update();}
resetView();$('view').onclick=resetView;
const grid=new THREE.GridHelper(20,40,'#3f6178','#243746');grid.rotation.x=Math.PI/2;scene.add(grid,new THREE.AxesHelper(1));
const geometry=new THREE.BoxGeometry(1,1,1);
const box=new THREE.Mesh(geometry,new THREE.MeshBasicMaterial({color:'#24c8df',transparent:true,opacity:.12,depthWrite:false}));
box.add(new THREE.LineSegments(new THREE.EdgesGeometry(geometry),new THREE.LineBasicMaterial({color:'#58d9ec'})));scene.add(box);box.visible=false;
const cloudGeometry=new THREE.BufferGeometry(), cloud=new THREE.Points(cloudGeometry,new THREE.PointsMaterial({color:'#c5e9ff',size:.025,transparent:true}));
cloud.frustumCulled=false;scene.add(cloud);
const obstacleGeometry=new THREE.BufferGeometry(), obstacleCloud=new THREE.Points(obstacleGeometry,new THREE.PointsMaterial({color:'#ff514e',size:.055,depthTest:false}));
obstacleCloud.frustumCulled=false;obstacleCloud.renderOrder=10;scene.add(obstacleCloud);
let socket,connected=false,state=null,stateAt=0,currentRoi=null,dragging=null,actionBusy=false,requestId=0,running=null;
let currentConfig=null;
let currentCollection=null,selectedRoi=0,lastAppliedSelection=-1;
const otherBoxes=[];
let detectionBusy=false;
let dynamicBusy=false,dynamicRequested=null;
let fastDynamic=null,fastAt=0,lastFastVersion=-1,renderDirty=true,parentVisible=true;
let lastTopicsAt=-Infinity;
function pageVisible(){return parentVisible&&!document.hidden&&viewport.clientWidth>0&&viewport.clientHeight>0;}
function invalidateRender(){renderDirty=true;}
function setText(element,value){if(element.textContent!==value)element.textContent=value;}
function notifyVisibility(){
 const visible=pageVisible();
 if(socket?.readyState===WebSocket.OPEN)socket.send(JSON.stringify({command:'visibility',visible}));
 if(cloudSocket?.readyState===WebSocket.OPEN)cloudSocket.send(JSON.stringify({type:'visibility',visible}));
 if(!visible)acknowledgeCloud();else invalidateRender();
}
document.addEventListener('visibilitychange',notifyVisibility);
window.addEventListener('message',event=>{
 if(event.origin!==location.origin||event.source!==parent||event.data?.type!=='mid360_visibility')return;
 parentVisible=event.data.visible===true;notifyVisibility();
 if(parentVisible)requestAnimationFrame(syncViewport);
});
function dynamicView(){
 const full=state?.dynamic;
 if(fastDynamic&&full&&fastDynamic.session_id===full.session_id&&fastDynamic.target_version===full.target_version&&
    fastDynamic.config_revision===full.config_revision&&fastDynamic.effective_sequence>full.effective_sequence)
   return {...full,...fastDynamic,age:(performance.now()-fastAt)/1000};
 return full;
}
function applyFast(data){
 if(data.update_sequence<=lastFastVersion)return;
 if(!state?.dynamic||data.config_revision!==state.dynamic.config_revision||
    data.session_id!==state.dynamic.session_id||data.target_version!==state.dynamic.target_version||
    data.effective_sequence<state.dynamic.effective_sequence)return;
 lastFastVersion=data.update_sequence;fastDynamic=data;fastAt=performance.now();
 if(!currentCollection||data.effective_rois.revision!==currentCollection.revision)return;
 const next=data.effective_rois.rois[0],previous=currentCollection.rois[0];
 if(next&&previous&&keys.some(key=>next[key]!==previous[key])){
  currentCollection={...currentCollection,rois:[next,...currentCollection.rois.slice(1)]};
  if(selectedRoi===0){currentRoi=next;const center=['x','y','z'].map(a=>(next['min_'+a]+next['max_'+a])/2);
   box.position.fromArray(center);box.scale.set(...['x','y','z'].map(a=>next['max_'+a]-next['min_'+a]));
   for(const [key,{mesh}] of handles){
    if(dragging!==key){mesh.position.fromArray(center);mesh.position[key.at(-1)]=next[key];}
    const input=inputs.get(key),value=String(Number(next[key].toFixed(5)));
    if(document.activeElement!==input&&input.value!==value)input.value=value;
   }
  }else if(otherBoxes[0]){otherBoxes[0].position.set((next.min_x+next.max_x)/2,(next.min_y+next.max_y)/2,(next.min_z+next.max_z)/2);otherBoxes[0].scale.set(next.max_x-next.min_x,next.max_y-next.min_y,next.max_z-next.min_z);}
  invalidateRender();
 }
 updateDynamic();
}
let cloudSocket,cloudConnected=false,cloudMeta=null,pendingCloudAck=null;
let publicMode=null,displayDefaults=null,displayGeneration=0,displayAnnounced=-1;
const displayStats=new DisplayStats();
try{const saved=localStorage.getItem('mid360.publicMode');if(saved==='true'||saved==='false')publicMode=saved==='true';}catch{}
function configureDisplay(){
 if(!displayDefaults)return;
 $('public-mode').checked=publicMode;$('public-mode').disabled=false;
 renderer.setPixelRatio(publicMode?1:Math.min(devicePixelRatio,2));
 $('display-mode').textContent=publicMode?`公网模式：最多 ${displayDefaults.public_fps} FPS · 背景最多 ${displayDefaults.background_points} 点 · ROI 完整保留`:'普通模式：最多 10 FPS · 全部有效点云';
 if(cloudSocket?.readyState===WebSocket.OPEN){
  displayAnnounced=-1;
  cloudSocket.send(JSON.stringify({type:'configure',public_mode:publicMode,generation:++displayGeneration}));
 }
}
function initializeDisplay(defaults){
 if(displayDefaults)return;
 displayDefaults=defaults;if(publicMode===null)publicMode=defaults.public_mode;
 configureDisplay();connectCloud();
}
$('public-mode').onchange=()=>{
 publicMode=$('public-mode').checked;
 try{localStorage.setItem('mid360.publicMode',String(publicMode));}catch{}
 displayStats.reset();configureDisplay();
};
const algorithm=[
 ['cluster_distance_threshold','相邻点最大距离','m',0,false],
 ['min_obstacle_points','每群最少点数','点',1,true],
 ['min_cluster_diagonal','最小点群对角线','m',0,false],
 ['min_cluster_volume','最小包围盒体积','m³；0 关闭',0,false],
 ['cloud_timeout','点云超时','s',0,false]];
const algorithmInputs=new Map(),actualLabels=new Map(),dirty=new Set(),topicElements=new Map();
const pending=new Map(),requests=new Map(),handles=new Map(),inputs=new Map();
const message=text=>{$('message').textContent=text;};
for(const key of keys){
 const label=document.createElement('label');label.textContent=key.at(-1).toUpperCase()+(key.startsWith('min')?' 最小边界':' 最大边界');
 const english=document.createElement('small');english.textContent='（roi_'+key+'） · m';label.append(english);
 const input=document.createElement('input');input.type='number';input.step='.01';input.disabled=true;label.append(input);$('fields').append(label);inputs.set(key,input);
 input.onchange=()=>{if(Number.isFinite(input.valueAsNumber))queueBoundary(key,input.valueAsNumber);else message('请输入有限数值');};
 const axis=key.at(-1),color={x:0xf27777,y:0x79df96,z:0x82aaff}[axis];
 const mesh=new THREE.Mesh(new THREE.SphereGeometry(.045,14,10),new THREE.MeshBasicMaterial({color}));mesh.visible=false;scene.add(mesh);
 const control=new TransformControls(camera,renderer.domElement);control.setMode('translate');control.setSpace('world');control.setSize(.45);
 control.showX=axis==='x';control.showY=axis==='y';control.showZ=axis==='z';control.attach(mesh);control.enabled=false;scene.add(control.getHelper());control.getHelper().visible=false;
 control.addEventListener('dragging-changed',event=>{const wasDragging=dragging===key;orbit.enabled=!event.value;dragging=event.value?key:null;if(!event.value&&wasDragging)queueBoundary(key,mesh.position[axis]);updateEnabled();});
 control.addEventListener('objectChange',()=>{if(dragging===key)queueBoundary(key,mesh.position[axis]);});
 handles.set(key,{mesh,control});
}
for(const [key,title,unit,min,integer] of algorithm){
 const label=document.createElement('label');label.append(document.createTextNode(title));
 const english=document.createElement('small');english.textContent='（'+key+'） · '+unit;label.append(english);
 const input=document.createElement('input');input.type='number';input.step=integer?'1':'any';input.min=String(min);input.disabled=true;
 if(integer)input.max='4294967295';
 input.oninput=()=>{dirty.add(key);input.classList.add('dirty');};
 const actual=document.createElement('small');actual.textContent='当前生效：等待配置';label.append(input,actual);
 $('algorithm-fields').append(label);algorithmInputs.set(key,input);actualLabels.set(key,actual);
}
function applyConfig(config){
 if(!config||(currentConfig&&config.revision<currentConfig.revision))return;
 currentConfig=config;
 for(const [key] of algorithm){
  actualLabels.get(key).textContent='当前生效：'+config[key];
  if(!dirty.has(key)&&document.activeElement!==algorithmInputs.get(key))algorithmInputs.get(key).value=config[key];
 }
 $('config-revision').textContent='实际配置版本 revision：'+config.revision;updateEnabled();
}
function updateEnabled(){
 const allowed=connected&&!!currentRoi&&!actionBusy&&!dynamicBusy;
 $('save').disabled=$('reset').disabled=!allowed||!!dragging;
 const controlled=selectedRoi===0&&!!state?.dynamic?.enabled;
 for(const [key,input] of inputs)input.disabled=!allowed||!!dragging||(controlled&&key==='max_x');
 for(const [key,item] of handles){
  item.control.enabled=allowed&&(!dragging||dragging===key)&&!(controlled&&key==='max_x');
  item.control.getHelper().visible=!!currentRoi&&!(controlled&&key==='max_x');
 }
 const canConfigure=allowed&&!!currentConfig&&!dragging;
 $('apply-config').disabled=!canConfigure;
 for(const input of algorithmInputs.values())input.disabled=!canConfigure;
 const multiReady=allowed&&!!currentCollection&&!dragging&&!running;
 $('roi-select').disabled=!multiReady;
 $('add-roi').disabled=!multiReady||currentCollection.rois.length>=8;
 $('delete-roi').disabled=!multiReady||currentCollection.rois.length===1||controlled;
 $('reset').disabled=$('reset').disabled||!!state?.dynamic?.enabled;
 updateDynamic();
 updateDetectionButtons();
}
function updateDetectionButtons(){
 const elapsed=(performance.now()-stateAt)/1000;
 const known=!!(connected&&state?.detection&&state?.status&&
  state.detection.age+elapsed<=1&&state.status.age+elapsed<=1);
 const enabled=state?.detection?.enabled;
 $('start-detection').disabled=!known||enabled||detectionBusy;
 // Allow a stop command while connected even if the latest state is unknown.
 $('stop-detection').disabled=!connected||detectionBusy||(known&&!enabled);
}
function applyRoi(roi){
 if(!roi||(currentRoi&&roi.revision<currentRoi.revision))return;
 currentRoi=roi;
 const center=['x','y','z'].map(a=>(roi['min_'+a]+roi['max_'+a])/2);
 box.visible=true;invalidateRender();box.position.fromArray(center);box.scale.set(...['x','y','z'].map(a=>roi['max_'+a]-roi['min_'+a]));
 for(const [key,{mesh,control}] of handles){
  mesh.visible=true;control.getHelper().visible=true;
  if(dragging!==key){mesh.position.fromArray(center);mesh.position[key.at(-1)]=roi[key];}
  if(document.activeElement!==inputs.get(key))inputs.get(key).value=Number(roi[key].toFixed(5));
 }
 $('frame').textContent=roi.frame;updateEnabled();
}
function updateDynamic(){
 const d=dynamicView(), useFast=fastDynamic&&d&&d.effective_sequence===fastDynamic.effective_sequence&&d.effective_sequence>state?.dynamic?.effective_sequence;
 const age=d?d.age+(useFast?0:(performance.now()-stateAt)/1000):Infinity;
 const known=!!(connected&&d&&age<1&&state?.dynamic&&state.dynamic.age+(performance.now()-stateAt)/1000<1&&currentCollection&&d.config_revision===currentCollection.revision);
 const elapsed=d?Math.max(0,(performance.now()-(useFast?fastAt:stateAt))/1000):Infinity;
 const taskAge=Number.isFinite(d?.context_age)?d.context_age+elapsed:Infinity;
 const poseAge=Number.isFinite(d?.pose_age)?d.pose_age+elapsed:Infinity;
 const inputsFresh=known&&taskAge<=.5&&(d?.direct_pose?d.evaluation_valid:poseAge<=.5);
 $('dynamic-panel').hidden=selectedRoi!==0;
 $('dynamic-enabled').checked=dynamicRequested??!!d?.enabled;
 $('dynamic-enabled').disabled=!known||dynamicBusy||actionBusy||!!running||!!dragging||
  (!d?.enabled&&(!d?.geometry_verified||!d?.pose_semantics_verified||!inputsFresh));
 const number=value=>Number.isFinite(value)?value.toFixed(3)+' m':'—';
 $('dynamic-lower').textContent=number(d?.lower_bound);
 $('dynamic-extension').textContent=number(d?.extension);
 $('dynamic-interpolation').textContent=number(d?.interpolation_distance)+(d?.box_index===2?'（过冲后按 1:1 继续缩小）':'');
 const lowerLabel=$('dynamic-lower').previousElementSibling;
 if(lowerLabel)lowerLabel.textContent=d?.box_index===2?'目标处 X 最大值':'下限';
 $('dynamic-task').textContent=d?(taskAge>.5?'上次任务：':'')+(d.box_index||'—')+' / '+(d.phase||'等待任务'):'—';
 const seconds=value=>Number.isFinite(value)?value.toFixed(2)+' s':'未收到';
 $('dynamic-context-age').textContent=seconds(taskAge);
 $('dynamic-pose-age').textContent=seconds(poseAge);
 setText($('dynamic-distance'),inputsFresh&&d.remaining_valid!==false?number(d.remaining_distance):d?.mode==='conservative'?'未更新（保守检测）':'—');
 setText($('dynamic-calculated'),inputsFresh?number(d.calculated_max_x):'—');
 setText($('dynamic-effective'),known?number(d.effective_max_x):'—');
 $('dynamic-manual').textContent=known?number(d.manual_max_x):'—';
 const modes={off:'动态关闭',fixed:'当前阶段使用固定范围',preview:'预览计算 · 检测仍为固定范围',
  dynamic:'动态范围生效',held:'最小框已锁定',conservative:'保守范围检测 · 等待动态距离',fault:'动态输入故障 · 使用保守范围',recovering:'恢复中 · 等待有效输入和新点云'};
 let text=!known?'动态状态未知 / 已过期':!d.enabled?'动态关闭 · 使用手动固定范围':modes[d.mode]||d.mode;
 if(known&&(!d.geometry_verified||!d.pose_semantics_verified))text+=' · 未完成坐标/定位更新语义核验，禁止开启';
 if(known&&d.enabled&&d.reason)text+=' · '+d.reason;
 if(known&&!d.enabled&&!inputsFresh)text+=' · 等待有效任务心跳和位姿后才能开启';
 if(known&&d.enabled&&d.direct_pose&&d.mode==='dynamic')text=d.holding_pose?'保持上次框，等待坐标':'直接坐标缩框';
 setText($('dynamic-health'),text);
 const applied=state?.detection_snapshot;
 let appliedLabel=document.getElementById('dynamic-applied');
 if(!appliedLabel){appliedLabel=document.createElement('p');appliedLabel.id='dynamic-applied';$('dynamic-health').after(appliedLabel);}
 const appliedValid=applied?.valid&&applied.session_id===d?.session_id&&applied.target_version===d?.target_version;
 setText(appliedLabel,appliedValid?'最近点云实际用框：'+number(applied.max_x)+' · 点云 '+applied.header.stamp.sec+'.'+String(applied.header.stamp.nanosec).padStart(9,'0'):'最近点云实际用框：等待检测');
 $('dynamic-health').className='muted '+(!known||d?.fault?'bad':'');
}
$('dynamic-enabled').onchange=async()=>{
 const enabled=$('dynamic-enabled').checked;
 dynamicBusy=true;dynamicRequested=enabled;updateEnabled();
 try{
  if(running)await running;
  const ack=await command('set_dynamic_roi',{enabled,revision:currentCollection.revision});
  if(ack.dynamic){
   state.dynamic={...ack.dynamic,age:-(performance.now()-stateAt)/1000};
   applyCollection(ack.dynamic.effective_rois);
  }
  if(!ack.success)throw new Error(ack.message);
  message(ack.message);
 }catch(error){message(error.message);}
 finally{dynamicBusy=false;dynamicRequested=null;updateEnabled();}
};
function applyCollection(collection){
 if(!collection||!Array.isArray(collection.rois)||!collection.rois.length||
   (currentCollection&&collection.revision<currentCollection.revision))return;
 if(currentCollection&&collection.rois.length!==currentCollection.rois.length&&!actionBusy){
  // Another browser changed the list. Never apply a draft to a shifted index.
  pending.clear();dragging=null;orbit.enabled=true;selectedRoi=0;
  if([...inputs.values()].includes(document.activeElement)){
   actionBusy=true;document.activeElement.blur();actionBusy=false;
  }
  message('检测框列表已在其他页面更改，请重新选择检测框。');
 }
 const unchanged=currentCollection&&collection.revision===currentCollection.revision&&collection.rois.length===currentCollection.rois.length&&
  collection.rois.every((roi,i)=>keys.every(key=>roi[key]===currentCollection.rois[i][key]));
 if(unchanged&&lastAppliedSelection===selectedRoi){updateDynamic();return;}
 lastAppliedSelection=selectedRoi;
 currentCollection=collection;invalidateRender();
 selectedRoi=Math.min(selectedRoi,collection.rois.length-1);
 const selector=$('roi-select');
 if(selector.options.length!==collection.rois.length){
  selector.replaceChildren();
  collection.rois.forEach((_,i)=>{const option=document.createElement('option');option.value=String(i);option.textContent='检测框 '+(i+1);selector.append(option);});
 }
 selector.value=String(selectedRoi);
 while(otherBoxes.length<collection.rois.length){
  const mesh=new THREE.Mesh(geometry,new THREE.MeshBasicMaterial({color:'#f4b45f',transparent:true,opacity:.07,depthWrite:false}));
  mesh.add(new THREE.LineSegments(new THREE.EdgesGeometry(geometry),new THREE.LineBasicMaterial({color:'#f4b45f'})));scene.add(mesh);otherBoxes.push(mesh);
 }
 otherBoxes.forEach((mesh,i)=>{
  const roi=collection.rois[i];mesh.visible=!!roi&&i!==selectedRoi;
  if(roi){mesh.position.fromArray(['x','y','z'].map(a=>(roi['min_'+a]+roi['max_'+a])/2));mesh.scale.set(...['x','y','z'].map(a=>roi['max_'+a]-roi['min_'+a]));}
 });
 currentRoi=null;applyRoi(collection.rois[selectedRoi]);
}
$('roi-select').onchange=()=>{selectedRoi=Number($('roi-select').value);applyCollection(currentCollection);};
function command(name,extra={}){
 if(!connected)return Promise.reject(new Error('WebSocket 已断开'));
 const id=++requestId;
 return new Promise((resolve,reject)=>{
  const timer=setTimeout(()=>{requests.delete(id);reject(new Error('操作超时，请核实节点实际状态后重试'));},7000);
  requests.set(id,{resolve,reject,timer});socket.send(JSON.stringify({id,command:name,...extra}));
 });
}
function queueBoundary(key,value){
 if(!connected||!currentCollection||actionBusy||!Number.isFinite(value)||
  (selectedRoi===0&&state?.dynamic?.enabled&&key==='max_x'))return;
 pending.set(key,value);
 if(!running){
  running=(async()=>{
   while(pending.size){
    const [key,value]=pending.entries().next().value;pending.delete(key);
    const ack=await command('manage_rois',{action:'set',index:selectedRoi,revision:currentCollection.revision,boundary:'roi_'+key,value});
    if(ack.collection)applyCollection(ack.collection);
    if(!ack.success)throw new Error(ack.message);
   }
   message('ROI 已在内存生效，尚未保存。');
  })();
  updateEnabled();
  running.catch(error=>{pending.clear();message(error.message);}).finally(()=>{running=null;if(!dragging&&currentCollection)applyCollection(currentCollection);updateEnabled();});
 }
}
async function action(name,extra={}){
 actionBusy=true;updateEnabled();
 try{if(running)await running;const ack=await command(name,extra);if(!ack.success)throw new Error(ack.message);message(ack.message);return ack;}
 catch(error){message(error.message);}
 finally{actionBusy=false;updateEnabled();}
}
$('save').onclick=()=>action('save');$('reset').onclick=()=>action('reset');
async function changeCollection(operation){
 actionBusy=true;updateEnabled();
 try{
  if(running)await running;
  const index=selectedRoi;
  const ack=await command('manage_rois',{action:operation,index,revision:currentCollection.revision});
  if(ack.collection)applyCollection(ack.collection);
  if(!ack.success)throw new Error(ack.message);
  if(operation==='add')selectedRoi=ack.collection.rois.length-1;
  if(operation==='delete')selectedRoi=Math.max(0,index-1);
  applyCollection(ack.collection);
  message(operation==='add'?'已增加检测框，初始与当前框重合；请调整并保存。':'已删除检测框；请保存。');
 }catch(error){message(error.message);}
 finally{actionBusy=false;updateEnabled();}
}
$('add-roi').onclick=()=>changeCollection('add');
$('delete-roi').onclick=()=>changeCollection('delete');
async function setDetection(enabled){
 detectionBusy=true;updateDetectionButtons();
 $('detection-message').textContent=enabled?'正在开始检测…':'正在停止检测…';
 try{
  const ack=await command('set_detection',{enabled});
  if(!ack.success)throw new Error(ack.message);
  $('detection-message').textContent=ack.message+'（已收到节点状态确认）';
 }catch(error){$('detection-message').textContent=error.message;}
 finally{detectionBusy=false;updateDetectionButtons();}
}
$('start-detection').onclick=()=>setDetection(true);
$('stop-detection').onclick=()=>setDetection(false);
$('apply-config').onclick=async()=>{
 const parameters={};
 for(const [key, , ,min,integer] of algorithm){
  const value=algorithmInputs.get(key).valueAsNumber;
  if(!Number.isFinite(value)||value<min||(integer&&(!Number.isInteger(value)||value>4294967295))||
    (['cluster_distance_threshold','cloud_timeout'].includes(key)&&value<=0)){message('参数数值非法：'+key);return;}
  parameters[key]=value;
 }
 const ack=await action('apply_config',{parameters});
 if(ack){dirty.clear();for(const input of algorithmInputs.values())input.classList.remove('dirty');applyConfig(ack.config);}
};
function connect(){
 socket=new WebSocket(socketUrl('ws'));socket.binaryType='arraybuffer';
 socket.onopen=()=>{connected=true;lastFastVersion=-1;notifyVisibility();$('connection').textContent='已连接板卡';$('connection').className='badge good';updateEnabled();};
 socket.onmessage=event=>{
  let data;try{data=JSON.parse(event.data);}catch{return;}
  if(data.type==='ack'){
   if(data.dynamic&&state){state.dynamic={...data.dynamic,age:-(performance.now()-stateAt)/1000};}
   if(data.roi&&!currentCollection)applyRoi(data.roi);if(data.collection)applyCollection(data.collection);if(data.config)applyConfig(data.config);const request=requests.get(data.id);
   if(request){clearTimeout(request.timer);requests.delete(data.id);request.resolve(data);}
  }else if(data.type==='roi_update'){applyFast(data);
  }else if(data.type==='state'){
   initializeDisplay(data.display_defaults);
   state=data;stateAt=performance.now();const live=dynamicView();if(live&&live!==state.dynamic&&data.rois&&live.config_revision===data.rois.revision)data.rois=live.effective_rois;if(data.rois)applyCollection(data.rois);else if(!currentCollection)applyRoi(data.roi);applyConfig(data.config);updateDetectionButtons();const c=data.cloud;
   $('count').textContent=c?c.points.toLocaleString():'等待点云';
   $('stamp').textContent=c?c.sec+'.'+String(c.nanosec).padStart(9,'0'):'—';
  }
 };
 socket.onclose=()=>{
  connected=false;lastAppliedSelection=-1;fastDynamic=null;lastFastVersion=-1;currentRoi=null;currentCollection=null;currentConfig=null;pending.clear();
  for(const request of requests.values()){clearTimeout(request.timer);request.reject(new Error('连接断开，请重新确认操作结果'));}
  requests.clear();$('connection').textContent='连接断开 · 正在重连';$('connection').className='badge bad';updateEnabled();setTimeout(connect,1500);
 };
 socket.onerror=()=>socket.close();
}
function connectCloud(){
 const ws=new WebSocket(socketUrl('ws/cloud'));
 cloudSocket=ws;ws.binaryType='arraybuffer';
 ws.onopen=()=>{cloudConnected=true;cloudMeta=null;displayStats.reset();configureDisplay();notifyVisibility();};
 ws.onmessage=event=>{
  if(!(event.data instanceof ArrayBuffer)){
   let data;try{data=JSON.parse(event.data);}catch{ws.close();return;}
   if(data.type==='cloud_frame')cloudMeta=data;
   if(data.type==='display')displayAnnounced=data.generation;
   return;
  }
  const meta=cloudMeta;cloudMeta=null;
  if(!meta||event.data.byteLength!==(meta.display_points+(meta.obstacle_display_points||0))*12){message('点云帧元信息或长度错误');ws.close();return;}
  const ack={type:'cloud_ack',sequence:meta.sequence,generation:meta.generation};
  // Discard an already-in-flight old-mode frame, but release its server slot.
  if(meta.generation!==displayGeneration){ws.send(JSON.stringify(ack));return;}
  const xyz=new Float32Array(event.data,0,meta.display_points*3);let attribute=cloudGeometry.getAttribute('position');
  if(!attribute||attribute.array.length<xyz.length){cloudGeometry.dispose();attribute=new THREE.BufferAttribute(new Float32Array(Math.max(3,xyz.length*2)),3);attribute.setUsage(THREE.DynamicDrawUsage);cloudGeometry.setAttribute('position',attribute);}
  attribute.array.set(xyz);attribute.needsUpdate=true;cloudGeometry.setDrawRange(0,xyz.length/3);
  const marked=new Float32Array(event.data,meta.display_points*12,(meta.obstacle_display_points||0)*3);
  let obstacleAttribute=obstacleGeometry.getAttribute('position');
  if(!obstacleAttribute||obstacleAttribute.array.length<marked.length){obstacleGeometry.dispose();obstacleAttribute=new THREE.BufferAttribute(new Float32Array(Math.max(3,marked.length*2)),3);obstacleAttribute.setUsage(THREE.DynamicDrawUsage);obstacleGeometry.setAttribute('position',obstacleAttribute);}
  obstacleAttribute.array.set(marked);obstacleAttribute.needsUpdate=true;obstacleGeometry.setDrawRange(0,marked.length/3);
  displayStats.record(meta,event.data.byteLength,performance.now());invalidateRender();
  // Hidden iframe canvases do not render. Acknowledge the retained latest geometry
  // immediately there, so switching tabs cannot trigger an ACK timeout.
  if(!pageVisible()){ws.send(JSON.stringify(ack));pendingCloudAck=null;}
  else pendingCloudAck={ws,ack}; // Visible canvas ACK follows geometry upload.
 };
 ws.onclose=()=>{cloudConnected=false;cloudMeta=null;pendingCloudAck=null;setTimeout(connectCloud,1500);};
 ws.onerror=()=>ws.close();
}
function acknowledgeCloud(){
 if(!pendingCloudAck)return;
 const {ws,ack}=pendingCloudAck;pendingCloudAck=null;
 if(ws.readyState===WebSocket.OPEN)ws.send(JSON.stringify(ack));
}
setInterval(()=>{
 updateDetectionButtons();
 // Also flush a visible frame whose canvas was hidden before its next render.
 if(!pageVisible())acknowledgeCloud();
 if(!pageVisible())return;
 updateDynamic();
 const elapsed=(performance.now()-stateAt)/1000,view=statusView(state,connected,elapsed);
 for(const [id,display] of Object.entries(view)){
  if(id==='cloudOpacity'){if(cloud.material.opacity!==display){cloud.material.opacity=display;invalidateRender();}continue;}
  $(id).textContent=display.text;if(display.className!==undefined)$(id).className=display.className;
 }
 const metrics=displayStats.view(performance.now()),frame=displayStats.frame;
 const sourceFresh=!!(connected&&state?.cloud&&state.cloud.age+elapsed<=(state?.roi?.cloud_timeout??.5));
 const transport=transportView(cloudConnected,metrics.age,sourceFresh);
 if(displayAnnounced!==displayGeneration&&cloudConnected)transport.text='网页点云通道已连接 · 正在切换显示模式';
 $('cloud-transport').textContent=transport.text;$('cloud-transport').className=transport.className;
 $('roi-count').textContent=frame?.roi_points===null?'ROI 未就绪 · 全量保留':frame?String(frame.roi_points):'—';
 $('background-count').textContent=frame?.background_points==null?'—':`${frame.background_display_points} / ${frame.background_points}`;
 $('display-fps').textContent=metrics.fps.toFixed(1)+' FPS';
 $('display-rate').textContent=metrics.mbps.toFixed(3)+' Mbps';
 $('display-age').textContent=metrics.age===null?'—':metrics.age.toFixed(2)+' s';
 if((!cloudConnected||metrics.age===null||metrics.age>2)&&cloud.material.opacity!==.2){cloud.material.opacity=.2;invalidateRender();}
 const obstaclesVisible=!!(cloudConnected&&sourceFresh&&metrics.age!==null&&metrics.age<=2&&state?.detection?.enabled&&state?.status?.data_valid);
 if(obstacleCloud.visible!==obstaclesVisible){obstacleCloud.visible=obstaclesVisible;invalidateRender();}
 if(performance.now()-lastTopicsAt<1000)return;lastTopicsAt=performance.now();
 for(const [key,entry] of Object.entries(state?.topics??{})){
  if(!topicElements.has(key)){
   const details=document.createElement('details'),summary=document.createElement('summary'),meta=document.createElement('div'),pre=document.createElement('pre');
   details.open=['status','stop_required','detection_enabled'].includes(key);
   summary.textContent=entry.topic;details.append(summary,meta,pre);$('topics').append(details);topicElements.set(key,{meta,pre,details,lastCount:-1});
  }
  const item=topicElements.get(key),{meta,pre,details}=item;if(!details.open)continue;const v=topicView(entry,connected,elapsed,state?.roi?.cloud_timeout??.5);
  meta.className='topic-meta '+v.className;
  meta.textContent=entry.type+' · '+v.label+(v.age===null?'':' · '+v.age.toFixed(2)+' s 前 · 共 '+entry.sample.count+' 条 · '+new Date(entry.sample.received_time*1000).toLocaleString());
  if(item.lastCount!==entry.sample?.count){
   setText(pre,entry.sample?JSON.stringify(entry.sample.message,null,2):'尚未收到消息');item.lastCount=entry.sample?.count;
  }
 }
},100);
let viewportWidth=0,viewportHeight=0,contextLost=false;
function syncViewport(){
 const w=viewport.clientWidth,h=viewport.clientHeight;
 if(!w||!h||contextLost)return;
 if(w!==viewportWidth||h!==viewportHeight){
  renderer.setSize(w,h,false);
  camera.aspect=w/h;
  camera.updateProjectionMatrix();
  viewportWidth=w;viewportHeight=h;
 }
 invalidateRender();
}
new ResizeObserver(()=>{syncViewport();notifyVisibility();}).observe(viewport);
window.addEventListener('resize',syncViewport);
renderer.domElement.addEventListener('webglcontextlost',event=>{
 event.preventDefault();
 contextLost=true;
 $('canvas-status').hidden=false;
 acknowledgeCloud();
});
renderer.domElement.addEventListener('webglcontextrestored',()=>{
 contextLost=false;
 viewportWidth=viewportHeight=0;
 $('canvas-status').hidden=true;
 syncViewport();
 notifyVisibility();
});
let lastRender=-Infinity;
orbit.addEventListener('change',invalidateRender);
for(const {control} of handles.values())control.addEventListener('change',invalidateRender);
renderer.setAnimationLoop(now=>{
 if(contextLost||!pageVisible()||now-lastRender<1000/30||!renderDirty)return;
 lastRender=now;renderDirty=false;orbit.update();renderer.render(scene,camera);
 acknowledgeCloud();
});connect();
