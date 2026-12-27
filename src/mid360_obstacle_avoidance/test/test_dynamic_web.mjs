import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import vm from 'node:vm';
const source=readFileSync(new URL('../web/app.js',import.meta.url),'utf8');
const controls=new Map();
const $=id=>{if(!controls.has(id))controls.set(id,{previousElementSibling:{}});return controls.get(id);};
const ctx={connected:true,selectedRoi:0,stateAt:1000,performance:{now:()=>1000},
 currentCollection:{revision:5},fastDynamic:null,setText:(e,v)=>e.textContent=v,document:{getElementById:id=>$(id)},dynamicView:()=>ctx.state.dynamic,dynamicBusy:false,dynamicRequested:null,actionBusy:false,running:null,dragging:null,$,
 state:{dynamic:{enabled:false,geometry_verified:false,pose_semantics_verified:false,
  age:0,context_age:.01,pose_age:.01,config_revision:5,mode:'preview',box_index:2,phase:'loading',remaining_distance:.8,
  effective_max_x:1.56229,calculated_max_x:1.931811594,manual_max_x:1.56229,
  lower_bound:1.555,extension:.65,interpolation_distance:1.38}}};
vm.createContext(ctx);
vm.runInContext(source.slice(source.indexOf('function updateDynamic(){'),source.indexOf('function applyCollection(')),ctx);
ctx.updateDynamic();
assert.equal($('dynamic-enabled').disabled,true);
assert.equal($('dynamic-calculated').textContent,'1.932 m');
assert.equal($('dynamic-effective').textContent,'1.562 m');
ctx.state.dynamic.geometry_verified=ctx.state.dynamic.pose_semantics_verified=true;
ctx.updateDynamic();assert.equal($('dynamic-enabled').disabled,false);
ctx.state.dynamic.enabled=true;ctx.state.dynamic.fault=true;ctx.state.dynamic.mode='fault';
ctx.updateDynamic();assert.equal($('dynamic-enabled').disabled,false); // stop remains available
assert.match($('dynamic-health').textContent,/故障/);
ctx.selectedRoi=1;ctx.updateDynamic();assert.equal($('dynamic-panel').hidden,true);
ctx.selectedRoi=0;ctx.state.dynamic.age=2;ctx.updateDynamic();
assert.equal($('dynamic-enabled').disabled,true);
assert.equal($('dynamic-distance').textContent,'—');
ctx.connected=false;ctx.updateDynamic();assert.match($('dynamic-health').textContent,/未知/);
Object.assign(ctx,{connected:true,stateAt:1000});
Object.assign(ctx.state.dynamic,{enabled:false,direct_pose:true,fault:false,age:0});
ctx.updateDynamic();assert.match($('dynamic-health').textContent,/动态关闭/);

// A lightweight coordinate update reuses geometry, keeps cloud/full-state time,
// moves the existing editor handles, and rejects old task/config/frame messages.
const bounds={min_x:0,max_x:2.205,min_y:-1,max_y:1,min_z:0,max_z:1,revision:5};
const vector=()=>({values:null,fromArray(value){this.values=[...value];},set(...value){this.values=value;}});
const mesh={position:vector(),scale:vector()};
const handleMap=new Map(),inputMap=new Map();
const boundKeys=['min_x','max_x','min_y','max_y','min_z','max_z'];
for(const key of boundKeys){handleMap.set(key,{mesh:{position:vector()}});inputMap.set(key,{value:''});}
const fast={state:{dynamic:{session_id:'direct',target_version:1,config_revision:5,effective_sequence:10}},
 stateAt:200,cloudAt:150,performance:{now:()=>1000},fastAt:0,fastDynamic:null,lastFastVersion:-1,keys:boundKeys,
 currentCollection:{revision:5,rois:[bounds]},currentRoi:bounds,selectedRoi:0,box:mesh,otherBoxes:[],
 handles:handleMap,inputs:inputMap,document:{activeElement:null},dragging:null,
 invalidateRender(){},updateDynamic(){}};
vm.createContext(fast);
vm.runInContext(source.slice(source.indexOf('function dynamicView(){'),source.indexOf('let cloudSocket,')),fast);
const packet={update_sequence:1,session_id:'direct',target_version:1,config_revision:5,effective_sequence:11,
 effective_rois:{revision:5,rois:[{...bounds,max_x:1.7}]}};
fast.applyFast(packet);
assert.equal(fast.box,mesh);assert.equal(fast.currentRoi.max_x,1.7);
assert.equal(fast.stateAt,200);assert.equal(fast.cloudAt,150);
assert.equal(inputMap.get('max_x').value,'1.7');
assert.equal(handleMap.get('max_x').mesh.position.x,1.7);
assert.equal(fast.dynamicView().effective_sequence,11);
for(const override of [{target_version:2},{session_id:'old'},{config_revision:4},{effective_sequence:9}]){
 fast.applyFast({...packet,...override,update_sequence:2,effective_rois:{revision:5,rois:[{...bounds,max_x:.9}]}});
 assert.equal(fast.currentRoi.max_x,1.7);
}
fast.applyFast({...packet,effective_rois:{revision:5,rois:[{...bounds,max_x:.8}]}});
assert.equal(fast.currentRoi.max_x,1.7);
fast.state.dynamic.effective_sequence=12;assert.equal(fast.dynamicView(),fast.state.dynamic);
console.log('Dynamic web gating, preview/effective values, stale state and ROI selection OK');
