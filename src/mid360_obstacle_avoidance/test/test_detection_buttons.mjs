import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import vm from 'node:vm';

const source=readFileSync(new URL('../web/app.js',import.meta.url),'utf8');
const controls=new Map([['start-detection',{}],['stop-detection',{}]]);
const ctx={connected:true,detectionBusy:false,stateAt:1000,performance:{now:()=>1000},
 state:{detection:{enabled:false,age:0},status:{age:0}},$:id=>controls.get(id)};
vm.createContext(ctx);
vm.runInContext(source.slice(source.indexOf('function updateDetectionButtons('),source.indexOf('function applyRoi(')),ctx);
function expect(startDisabled,stopDisabled){
 ctx.updateDetectionButtons();
 assert.equal(controls.get('start-detection').disabled,startDisabled);
 assert.equal(controls.get('stop-detection').disabled,stopDisabled);
}
expect(false,true); // known paused
ctx.state.detection.enabled=true;expect(true,false);
ctx.detectionBusy=true;expect(true,true);
ctx.detectionBusy=false;ctx.state.detection.age=2;expect(true,false); // unknown: stop still available
ctx.connected=false;expect(true,true);
ctx.connected=true;ctx.state=null;expect(true,false);
console.log('Detection buttons respect node state, stale status, connection and pending operation');
