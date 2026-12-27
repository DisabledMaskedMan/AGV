import * as THREE from 'three';
import {OrbitControls} from './suspended143/vendor/OrbitControls.js';
import {TransformControls} from './suspended143/vendor/TransformControls.js';
import {axes,validTranslation,fresh} from './combined-math.mjs';
// Display rotates each sensor about Z by 180°, while offsets use display axes.
function toWorld(value,axis,translation){
 if(!Number.isFinite(value)||!validTranslation(translation)||!axes.includes(axis))throw Error('位置无效');
 return (axis==='z'?value:-value)+translation[axis];
}
function toLocal(value,axis,translation){
 if(!Number.isFinite(value)||!validTranslation(translation)||!axes.includes(axis))throw Error('位置无效');
 return (axis==='z'?1:-1)*(value-translation[axis]);
}

const $ = id => document.getElementById(id);
const keys = ['min_x','max_x','min_y','max_y','min_z','max_z'];
const zero = {x:0,y:0,z:0};
let offset = null, edit = '143', selectedRoi = 0, drag = null, busy = false, running = null;
const queued = new Map(), fields = new Map(), handles = new Map();
const scene = new THREE.Scene(); scene.background = new THREE.Color('#101821');
const view = $('viewport');
const perspective = new THREE.PerspectiveCamera(55,1,.01,2000);
const orthographic = new THREE.OrthographicCamera(-2,2,2,-2,.01,2000);
let camera = perspective, viewMode='3d', viewSpan=4, fitted=false, poseLoaded=false;
perspective.up.set(0,0,1);orthographic.up.set(0,0,1);
const renderer = new THREE.WebGLRenderer({antialias:true}); renderer.setPixelRatio(Math.min(devicePixelRatio,2)); view.prepend(renderer.domElement);
const orbit = new OrbitControls(camera, renderer.domElement);
function resizeCamera(){const w=view.clientWidth,h=view.clientHeight;if(!w||!h)return;
 renderer.setSize(w,h,false);perspective.aspect=w/h;perspective.updateProjectionMatrix();
 orthographic.left=-viewSpan*w/h/2;orthographic.right=viewSpan*w/h/2;orthographic.top=viewSpan/2;orthographic.bottom=-viewSpan/2;orthographic.updateProjectionMatrix();}
function bounds(){const result=new THREE.Box3();let count=0;
 for(const source of Object.values(sources)){if(!translation(source.name))continue;source.group.updateWorldMatrix(true,true);
  for(const box of source.boxes)if(box.visible){result.expandByObject(box);count++;}}
 return count?result:null;}
function fitView(){const box=bounds();if(!box)return;const center=box.getCenter(new THREE.Vector3()),size=box.getSize(new THREE.Vector3());
 const radius=Math.max(size.length()/2,.5),aspect=Math.max(view.clientWidth/Math.max(view.clientHeight,1),.1);
 viewSpan=radius*2.8/Math.min(aspect,1);camera.zoom=1;resizeCamera();orbit.target.copy(center);
 const direction={ '3d':[1,-1,.8],xy:[0,0,1],yz:[1,0,0],xz:[0,-1,0] }[viewMode];
 camera.up.set(0,viewMode==='xy'?1:0,viewMode==='xy'?0:1);
 const distance=viewMode==='3d'?radius*2.8/Math.min(aspect,1):radius*4+2;
 camera.position.copy(center).add(new THREE.Vector3(...direction).normalize().multiplyScalar(distance));
 camera.lookAt(center);camera.updateProjectionMatrix();orbit.update();}
function setView(mode){viewMode=mode;camera=mode==='3d'?perspective:orthographic;orbit.object=camera;
 for(const {control} of handles.values())control.camera=camera;
 document.querySelectorAll('[data-view]').forEach(button=>button.classList.toggle('active',button.dataset.view===mode));fitView();}
$('reset-view').onclick=fitView;document.querySelectorAll('[data-view]').forEach(button=>button.onclick=()=>setView(button.dataset.view));
camera.position.set(4,-4,3);orbit.target.set(1,0,.2);orbit.update();
const grid = new THREE.GridHelper(20,40,'#3f6178','#243746'); grid.rotation.x=Math.PI/2; scene.add(grid,new THREE.AxesHelper(1));
const boxGeometry = new THREE.BoxGeometry(1,1,1);

function label(text, color){
 const canvas=document.createElement('canvas');canvas.width=512;canvas.height=96;
 const context=canvas.getContext('2d');context.font='bold 34px sans-serif';context.fillStyle=color;context.fillText(text,8,56);
 const sprite=new THREE.Sprite(new THREE.SpriteMaterial({map:new THREE.CanvasTexture(canvas),depthTest:false}));
 sprite.scale.set(1.5,.28,1);sprite.position.set(.8,0,.22);return sprite;
}
function createSource(name,color){
 const group=new THREE.Group();group.rotation.z=Math.PI;scene.add(group);
 const origin=new THREE.Mesh(new THREE.SphereGeometry(.06,16,12),new THREE.MeshBasicMaterial({color}));
 group.add(origin,new THREE.AxesHelper(.45),label('MID-360 .'+name,'#'+new THREE.Color(color).getHexString()));
 const geometry=new THREE.BufferGeometry(), points=new THREE.Points(geometry,new THREE.PointsMaterial({color,size:.025}));
 points.frustumCulled=false;group.add(points);
 const obstacles=new THREE.BufferGeometry(), marked=new THREE.Points(obstacles,new THREE.PointsMaterial({color:'#ff5050',size:.05,depthTest:false}));
 marked.frustumCulled=false;marked.renderOrder=10;group.add(marked);
 return {name,color,group,geometry,points,obstacles,marked,boxes:[],socket:null,cloud:null,connected:false,
  cloudConnected:false,state:null,stateAt:0,frameAt:0,meta:null,requests:new Map(),nextId:0,collection:null,detectBusy:false,dirty:false};
}
const sources={'143':createSource('143',0x5be4e5),'110':createSource('110',0xf8b866)};
let parentVisible=true,renderDirty=true,lastRender=-Infinity;
function visiblePage(){return parentVisible&&!document.hidden&&view.clientWidth>0&&view.clientHeight>0;}
function invalidate(){renderDirty=true;}
function notifyVisibility(){
 const visible=visiblePage();
 for(const s of Object.values(sources)){
  if(s.socket?.readyState===WebSocket.OPEN)s.socket.send(JSON.stringify({command:'visibility',visible}));
  if(s.cloud?.readyState===WebSocket.OPEN)s.cloud.send(JSON.stringify({type:'visibility',visible}));
 }
 if(visible)invalidate();
}
document.addEventListener('visibilitychange',notifyVisibility);
window.addEventListener('message',event=>{
 if(event.origin!==location.origin||event.source!==parent||event.data?.type!=='mid360_visibility')return;
 parentVisible=event.data.visible===true;notifyVisibility();
});
orbit.addEventListener('change',invalidate);
function translation(name){return name==='143'?zero:offset;}
function sourceReady(source){const now=performance.now(), elapsed=(now-source.stateAt)/1000, state=source.state;
 return fresh(source.connected,source.stateAt,now) && fresh(source.cloudConnected,source.frameAt,now) && !!state?.cloud && state.cloud.age+elapsed <= 2 &&
  !(state.detection?.enabled && (!state.status?.data_valid || state.status.age+elapsed>1));}
function setBuffer(geometry, values){
 let attr=geometry.getAttribute('position');
 if(!attr||attr.array.length<values.length){geometry.dispose();attr=new THREE.BufferAttribute(new Float32Array(Math.max(3,values.length*2)),3);attr.setUsage(THREE.DynamicDrawUsage);geometry.setAttribute('position',attr);}
 invalidate();attr.array.set(values);attr.needsUpdate=true;geometry.setDrawRange(0,values.length/3);
}
function command(source,name,extra={}){
 if(!source.connected||source.socket?.readyState!==WebSocket.OPEN)return Promise.reject(Error('雷达 .'+source.name+' 连接中断'));
 const id=++source.nextId;
 return new Promise((resolve,reject)=>{const timer=setTimeout(()=>{source.requests.delete(id);reject(Error('操作超时，请检查实际状态'));},7000);
  source.requests.set(id,{resolve,reject,timer});source.socket.send(JSON.stringify({id,command:name,...extra}));});
}
function applyCollection(source,collection){
 if(!collection||!Array.isArray(collection.rois)||!collection.rois.length||
    (source.collection&&collection.revision<source.collection.revision))return;
 if(source===sources[edit] && source.collection && source.collection.rois.length!==collection.rois.length && !busy){
  queued.clear();drag=null;orbit.enabled=true;selectedRoi=0;message('检测框列表已变化，请重新选择。');
 }
 const same=source.collection&&collection.revision===source.collection.revision&&collection.rois.length===source.collection.rois.length&&collection.rois.every((r,i)=>axes.every(a=>r['min_'+a]===source.collection.rois[i]['min_'+a]&&r['max_'+a]===source.collection.rois[i]['max_'+a]));
 if(same){if(source===sources[edit])refreshEditor();return;}
 source.collection=collection;invalidate();
 while(source.boxes.length<collection.rois.length){
  const mesh=new THREE.Mesh(boxGeometry,new THREE.MeshBasicMaterial({color:source.color,transparent:true,opacity:.08,depthWrite:false}));
  const edge=new THREE.LineSegments(new THREE.EdgesGeometry(boxGeometry),new THREE.LineBasicMaterial({color:source.color,transparent:true,depthTest:false}));edge.renderOrder=2;
  mesh.add(edge);source.group.add(mesh);source.boxes.push(mesh);
 }
 source.boxes.forEach((mesh,i)=>{const roi=collection.rois[i];mesh.visible=!!roi;
  if(roi){mesh.position.set(...axes.map(a=>(roi['min_'+a]+roi['max_'+a])/2));mesh.scale.set(...axes.map(a=>roi['max_'+a]-roi['min_'+a]));}});
 if(source===sources[edit])refreshEditor();
 if(!fitted&&poseLoaded&&sources['143'].collection&&sources['110'].collection){fitted=true;fitView();}
}
function message(text){$('message').textContent=text;}
function renderHandles(){
 const source=sources[edit], roi=source.collection?.rois?.[selectedRoi], shift=translation(edit);
 const allowed=!!(roi&&shift&&sourceReady(source)&&!busy&&!source.state?.dynamic?.enabled);
 for(const [key,{mesh,control}] of handles){
  const axis=key.at(-1);mesh.visible=allowed;control.enabled=allowed&&(!drag||drag===key);control.getHelper().visible=allowed;
  if(roi&&shift&&drag!==key){for(const a of axes)mesh.position[a]=toWorld((roi['min_'+a]+roi['max_'+a])/2,a,shift);mesh.position[axis]=toWorld(roi[key],axis,shift);}
  const input=fields.get(key);input.disabled=!allowed||!!drag;
  if(roi&&document.activeElement!==input&&!drag)input.value=Number(roi[key].toFixed(4));
 }
 $('save-roi').disabled=!allowed||!!drag||!!running;
 $('edit-roi').disabled=!allowed||!!running||!!drag;
 $('edit-sensor').disabled=busy||!!running||!!drag;
 $('dimensions').textContent=roi?['x','y','z'].map((a,i)=>['长 X','宽 Y','高 Z'][i]+' '+(roi['max_'+a]-roi['min_'+a]).toFixed(3)+' m').join('　'):'长 X —　宽 Y —　高 Z —';
 $('save-status').textContent=source.dirty?'雷达 .'+edit+' 的修改已生效，尚未保存':'当前雷达无未保存的本页修改';
 $('save-status').classList.toggle('dirty',source.dirty);
 for(const element of $('offset-form').elements)element.disabled=busy||!!running||!!drag;
}
function refreshEditor(){
 const source=sources[edit],collection=source.collection, selector=$('edit-roi');
 const count=collection?.rois?.length||0;selectedRoi=Math.max(0,Math.min(selectedRoi,count-1));
 if(selector.options.length!==count){selector.replaceChildren();for(let i=0;i<count;i++){const option=document.createElement('option');option.value=String(i);option.textContent='检测框 '+(i+1);selector.append(option);}}
 selector.value=String(selectedRoi);renderHandles();
}
function queueBoundary(key,world){
 const sensor=edit, source=sources[sensor], shift=translation(sensor), axis=key.at(-1);
 if(!shift||!sourceReady(source)||busy||!source.collection||source.state?.dynamic?.enabled)return;
 let value;try{value=toLocal(world,axis,shift);}catch{return;}
 queued.set(key,{sensor,index:selectedRoi,value});
 if(running)return;
 running=(async()=>{while(queued.size){
  const [boundary,item]=queued.entries().next().value;queued.delete(boundary);
  if(item.sensor!==edit||item.index!==selectedRoi||!source.connected||!source.collection)throw Error('编辑目标已变化，请重新确认');
  const ack=await command(source,'manage_rois',{action:'set',index:item.index,revision:source.collection.revision,boundary:'roi_'+boundary,value:item.value});
  if(ack.collection)applyCollection(source,ack.collection);
  if(!ack.success)throw Error(ack.message||'设置失败');source.dirty=true;
 }message('检测框已生效，尚未保存。');})();
 renderHandles();running.catch(error=>{queued.clear();message(error.message);}).finally(()=>{running=null;refreshEditor();});
}
for(const key of keys){
 const label=document.createElement('label');label.textContent=key+' · 米';const input=document.createElement('input');input.type='number';input.step='.01';input.disabled=true;label.append(input);$('boundaries').append(label);fields.set(key,input);
 input.onchange=()=>{const shift=translation(edit);if(Number.isFinite(input.valueAsNumber)&&shift)queueBoundary(key,toWorld(input.valueAsNumber,key.at(-1),shift));else message('请输入有效坐标');};
 const axis=key.at(-1),color={x:0xf27777,y:0x79df96,z:0x82aaff}[axis];
 const mesh=new THREE.Mesh(new THREE.SphereGeometry(.05,14,10),new THREE.MeshBasicMaterial({color}));scene.add(mesh);
 const control=new TransformControls(camera,renderer.domElement);control.setMode('translate');control.setSpace('world');control.setSize(.45);
 control.showX=axis==='x';control.showY=axis==='y';control.showZ=axis==='z';control.attach(mesh);scene.add(control.getHelper());
 control.addEventListener('dragging-changed',event=>{const was=drag===key;orbit.enabled=!event.value;drag=event.value?key:null;if(!event.value&&was)queueBoundary(key,mesh.position[axis]);renderHandles();});
 control.addEventListener('objectChange',()=>{if(drag===key)queueBoundary(key,mesh.position[axis]);});handles.set(key,{mesh,control});
}
$('edit-sensor').onchange=event=>{edit=event.target.value;selectedRoi=0;queued.clear();refreshEditor();};
$('edit-roi').onchange=event=>{selectedRoi=Number(event.target.value);refreshEditor();};
$('save-roi').onclick=async()=>{const source=sources[edit];busy=true;renderHandles();try{if(running)await running;const ack=await command(source,'save');if(!ack.success)throw Error(ack.message);source.dirty=false;message(ack.message);}catch(e){message(e.message);}finally{busy=false;renderHandles();}};
async function detection(name,enabled){const source=sources[name];if(source.detectBusy)return;source.detectBusy=true;update();try{const ack=await command(source,'set_detection',{enabled});if(!ack.success)throw Error(ack.message);message('雷达 .'+name+'：'+ack.message);}catch(e){message(e.message);}finally{source.detectBusy=false;update();}}
for(const name of ['143','110']){$('start-'+name).onclick=()=>detection(name,true);$('stop-'+name).onclick=()=>detection(name,false);}
function setOffset(value){offset=validTranslation(value)?value:null;const shift=offset||zero;sources['110'].group.position.set(shift.x,shift.y,shift.z);
 $('offset-status').textContent=offset?'已配置：以 .143 为原点，旋转后坐标系中 .110 位移 '+axes.map(a=>offset[a]).join(' / ')+' 米':'位置待配置：.110 点云和框不显示在合并图中';
 for(const axis of axes)$('offset-form').elements[axis].value=offset?.[axis]??'';poseLoaded=true;refreshEditor();
 if(!fitted&&sources['143'].collection&&sources['110'].collection){fitted=true;fitView();}}
async function loadOffset(){try{const r=await fetch('./api/relative-pose',{cache:'no-store'});if(!r.ok)throw Error('相对位置读取失败');setOffset((await r.json()).translation);}catch(e){setOffset(null);message(e.message);}}
$('offset-form').onsubmit=async event=>{event.preventDefault();const value=Object.fromEntries(axes.map(a=>[a,$('offset-form').elements[a].valueAsNumber]));
 if(!validTranslation(value)){message('请输入完整的有限 XYZ 值');return;}
 try{const r=await fetch('./api/relative-pose',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(value)});const data=await r.json();if(!r.ok)throw Error(data.error||'保存失败');setOffset(data.translation);message('相对位置已保存；未更改检测框或车辆控制。');}catch(e){message(e.message);}};
function connectControl(source){
 const base=new URL('./suspended'+source.name+'/',location.href);base.protocol=location.protocol==='https:'?'wss:':'ws:';
 const ws=new WebSocket(new URL('ws',base));source.socket=ws;
 ws.onopen=()=>{source.connected=true;notifyVisibility();};
 ws.onmessage=event=>{let data;try{data=JSON.parse(event.data);}catch{return;}
  if(data.type==='ack'){const request=source.requests.get(data.id);if(request){clearTimeout(request.timer);source.requests.delete(data.id);request.resolve(data);}if(data.collection)applyCollection(source,data.collection);}
  else if(data.type==='state'){source.state=data;source.stateAt=performance.now();if(data.rois)applyCollection(source,data.rois);}
 };
 ws.onclose=()=>{source.connected=false;source.state=null;source.stateAt=0;source.collection=null;
  for(const request of source.requests.values()){clearTimeout(request.timer);request.reject(Error('连接中断，请核实节点实际状态'));}source.requests.clear();if(source===sources[edit])refreshEditor();setTimeout(()=>connectControl(source),1500);};
 ws.onerror=()=>ws.close();
}
function connectCloud(source){
 const base=new URL('./suspended'+source.name+'/',location.href);base.protocol=location.protocol==='https:'?'wss:':'ws:';
 const cloud=new WebSocket(new URL('ws/cloud',base));source.cloud=cloud;cloud.binaryType='arraybuffer';
 cloud.onopen=()=>{source.cloudConnected=true;source.meta=null;cloud.send(JSON.stringify({type:'configure',public_mode:true,generation:1}));notifyVisibility();};
 cloud.onmessage=event=>{if(!(event.data instanceof ArrayBuffer)){try{const meta=JSON.parse(event.data);if(meta.type==='cloud_frame')source.meta=meta;}catch{cloud.close();}return;}
  const meta=source.meta;source.meta=null;const count=meta?.display_points, marked=meta?.obstacle_display_points||0;
  if(!meta||!Number.isInteger(count)||!Number.isInteger(marked)||count<0||marked<0||count+marked>2000000||event.data.byteLength!==(count+marked)*12){cloud.close();return;}
  if(meta.generation===1){setBuffer(source.geometry,new Float32Array(event.data,0,count*3));setBuffer(source.obstacles,new Float32Array(event.data,count*12,marked*3));source.frameAt=performance.now();}
  if(cloud.readyState===WebSocket.OPEN)cloud.send(JSON.stringify({type:'cloud_ack',sequence:meta.sequence,generation:meta.generation}));
 };
 cloud.onclose=()=>{source.cloudConnected=false;source.frameAt=0;source.meta=null;setTimeout(()=>connectCloud(source),1500);};cloud.onerror=()=>cloud.close();
}
function update(){
 if(!visiblePage())return;
 for(const name of ['143','110']){const s=sources[name], ready=sourceReady(s), aligned=name==='143'||!!offset;
  s.group.visible=aligned;s.points.visible=ready&&$('cloud-'+name).checked;
  s.marked.visible=s.points.visible&&!!(s.state?.detection?.enabled&&s.state?.status?.data_valid);
  if(!ready&&s.geometry.drawRange.count){s.geometry.setDrawRange(0,0);s.obstacles.setDrawRange(0,0);}
  const status=$('status-'+name),elapsed=(performance.now()-s.stateAt)/1000, known=!!(s.connected&&s.state?.detection&&s.state?.status&&s.state.detection.age+elapsed<=1&&s.state.status.age+elapsed<=1);
  const enabled=s.state?.detection?.enabled, obstacle=ready&&known&&enabled&&s.state?.status?.data_valid&&s.state?.status?.obstacle_detected;
  s.boxes.forEach((box,i)=>{const chosen=name===edit&&i===selectedRoi, color=!ready?0x82909b:obstacle?0xff5353:s.color;
   box.material.color.setHex(color);box.material.opacity=ready&&chosen ? .12 : .025;
   box.children[0].material.color.setHex(color);box.children[0].material.opacity=chosen||!ready||obstacle?1:.55;});
  const connection=!s.connected?'连接断开 · 数据失效':!ready?'数据无效或过期':'点云正常';
  const detection=!known?'检测状态未知':enabled?(!ready?'检测结果不可用':obstacle?'检测中 · 有障碍':'检测中 · 未发现障碍'):'检测已停止';
  status.textContent='.'+name+' '+connection+' · '+detection+(!aligned?' · 位置待配置':'');
  status.className='badge '+(ready&&aligned&&known&&!obstacle?'good':'bad');
  $('start-'+name).disabled=s.detectBusy||!known||enabled;$('stop-'+name).disabled=s.detectBusy||!s.connected||(known&&!enabled);
 }renderHandles();
}
const raycaster=new THREE.Raycaster(),pointer=new THREE.Vector2();let down=null;
renderer.domElement.addEventListener('pointerdown',event=>{down={x:event.clientX,y:event.clientY};});
renderer.domElement.addEventListener('pointerup',event=>{if(!down||Math.hypot(event.clientX-down.x,event.clientY-down.y)>4||drag||busy||running){down=null;return;}down=null;
 const rect=renderer.domElement.getBoundingClientRect();pointer.set((event.clientX-rect.left)/rect.width*2-1,1-(event.clientY-rect.top)/rect.height*2);raycaster.setFromCamera(pointer,camera);
 if(raycaster.intersectObjects([...handles.values()].map(item=>item.mesh).filter(mesh=>mesh.visible),false).length)return;
 const candidates=[];for(const source of Object.values(sources))if(source.group.visible)source.boxes.forEach((box,index)=>{if(box.visible)candidates.push({box,source,index});});
 const hit=raycaster.intersectObjects(candidates.map(item=>item.box),false)[0];if(!hit)return;
 const item=candidates.find(candidate=>candidate.box===hit.object);if(!item)return;
 edit=item.source.name;selectedRoi=item.index;$('edit-sensor').value=edit;queued.clear();refreshEditor();});
setInterval(update,100);new ResizeObserver(()=>{resizeCamera();invalidate();notifyVisibility();}).observe(view);
setTimeout(()=>{if(!fitted&&bounds()){fitted=true;fitView();}},3000);
renderer.setAnimationLoop(now=>{if(!visiblePage()||!renderDirty||now-lastRender<1000/30)return;lastRender=now;renderDirty=false;orbit.update();renderer.render(scene,camera);});
loadOffset();for(const source of Object.values(sources)){connectControl(source);connectCloud(source);}
