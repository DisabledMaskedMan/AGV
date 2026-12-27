"""Render current/off/stale input states using the browser's actual update function."""
from pathlib import Path
import shutil
import subprocess

import pytest


def test_dynamic_panel_distinguishes_history_from_active_fault():
    node = shutil.which('node')
    if node is None:
        pytest.skip('node is unavailable')
    app = Path(__file__).resolve().parents[1]/'web/app.js'
    script = """
const fs=require('fs'), vm=require('vm'), assert=require('assert');
const source=fs.readFileSync(process.argv[1],'utf8');
const start=source.indexOf('function updateDynamic(){');
const end=source.indexOf("$('dynamic-enabled').onchange",start);
const elements=new Map();
const $=id=>{if(!elements.has(id))elements.set(id,{previousElementSibling:{}});return elements.get(id)};
const context={$,setText:(e,v)=>e.textContent=v,document:{getElementById:id=>$(id)},dynamicView:()=>context.state.dynamic,fastDynamic:null,performance:{now:()=>1000},stateAt:1000,connected:true,currentCollection:{revision:3},
 selectedRoi:0,dynamicRequested:null,dynamicBusy:false,actionBusy:false,running:null,dragging:null,
 state:{dynamic:{age:.01,config_revision:3,enabled:false,mode:'off',fault:false,box_index:2,phase:'loading',
 context_age:7000,pose_age:.01,geometry_verified:true,pose_semantics_verified:true,
 reason:'Loading task heartbeat missing or stale',manual_max_x:1.56,effective_max_x:1.56}}};
vm.createContext(context);vm.runInContext(source.slice(start,end),context);
context.updateDynamic();
assert($('dynamic-health').textContent.includes('动态关闭'));
assert(!$('dynamic-health').textContent.includes('heartbeat missing'));
assert($('dynamic-task').textContent.startsWith('上次任务'));
assert($('dynamic-enabled').disabled);
assert.strictEqual($('dynamic-distance').textContent,'—');
context.state.dynamic.context_age=.02;
context.state.dynamic.mode='preview';
context.updateDynamic();
assert(!$('dynamic-enabled').disabled);
assert(!$('dynamic-task').textContent.startsWith('上次任务'));
Object.assign(context.state.dynamic,{enabled:true,mode:'fault',fault:true,reason:'Vehicle pose missing'});
context.updateDynamic();
assert($('dynamic-health').textContent.includes('Vehicle pose missing'));
assert(!$('dynamic-enabled').disabled);
Object.assign(context.state.dynamic,{mode:'conservative',fault:false,remaining_valid:false,
 remaining_distance:.2,effective_max_x:2.205,reason:'Motion extrapolation exceeded 0.1 s'});
context.updateDynamic();
assert($('dynamic-health').textContent.includes('保守范围检测'));
assert($('dynamic-distance').textContent.includes('未更新'));
assert.strictEqual($('dynamic-effective').textContent,'2.205 m');
Object.assign(context.state.dynamic,{direct_pose:true,holding_pose:true,evaluation_valid:true,mode:'dynamic',pose_age:10,remaining_valid:true,reason:'保持上次框，等待坐标'});
context.updateDynamic();
assert.strictEqual($('dynamic-distance').textContent,'0.200 m');
assert($('dynamic-health').textContent.includes('保持上次框'));
context.connected=false;
context.updateDynamic();
assert($('dynamic-enabled').disabled);
assert($('dynamic-health').textContent.includes('未知'));
"""
    subprocess.run([node, '-e', script, str(app)], check=True, capture_output=True, text=True)
