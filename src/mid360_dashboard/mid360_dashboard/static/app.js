'use strict';
const modes = new Set(['3d', '2d', 'split']);
const workspace = document.getElementById('workspace');
let mode = '3d';
const sensors = ['3d', 'suspended143', 'suspended110'];
const suspendedSource = document.getElementById('suspended-source');
const mountForm = document.getElementById('mount-form');
const mountStatus = document.getElementById('mount-status');
const mountName = () => suspendedSource.value;
async function showMount() {
  const combined = suspendedSource.value === 'combined';
  document.getElementById('mount-details').hidden = combined;
  if (combined) return;
  try {
    const response = await fetch('./api/mounts', {cache:'no-store'});
    if (!response.ok) throw new Error('位姿读取失败');
    const record = (await response.json())[mountName()];
    for (const key of ['x','y','z','roll','pitch','yaw']) mountForm.elements[key].value = record?.[key] ?? '';
    mountStatus.textContent = record ? '已保存安装位姿；仅记录，不变换局部检测坐标。' : '待配置；检测框以雷达局部坐标为准。';
  } catch (error) { mountStatus.textContent = error.message; }
}
mountForm.onsubmit = async event => {
  event.preventDefault();
  const pose = Object.fromEntries(['x','y','z','roll','pitch','yaw'].map(key => [key, Number(mountForm.elements[key].value)]));
  try {
    const response = await fetch('./api/mounts', {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify({name:mountName(), pose})});
    const result = await response.json();
    if (!response.ok) throw new Error(result.error || '保存失败');
    await showMount();
  } catch (error) { mountStatus.textContent = error.message; }
};
function notifyFrames() {
  for (const frame of document.querySelectorAll('iframe')) {
    frame.contentWindow?.postMessage({type:'mid360_visibility', visible:!document.hidden && frame.getClientRects().length > 0}, location.origin);
  }
}
document.addEventListener('visibilitychange', notifyFrames);
for (const frame of document.querySelectorAll('iframe')) frame.addEventListener('load', notifyFrames);
function showSuspendedSource() {
  if (!['combined', 'suspended143', 'suspended110'].includes(suspendedSource.value)) suspendedSource.value = 'combined';
  for (const name of ['suspended143', 'suspended110', 'combined']) {
    const frame = document.getElementById('frame-' + name);
    const visible = suspendedSource.value === name;
    frame.hidden = !visible;
    if (visible && !frame.hasAttribute('src')) frame.src = frame.dataset.src;
  }
}
suspendedSource.onchange = () => { showSuspendedSource(); showMount(); notifyFrames(); };
try { const saved = localStorage.getItem('mid360-dashboard-mode'); if (modes.has(saved)) mode = saved; } catch {}

function showMode(value) {
  if (!modes.has(value)) return;
  mode = value;
  workspace.dataset.mode = mode;
  for (const [name, view] of [['lidar3d', '3d'], ['scan2d', '2d']]) {
    const visible = mode === 'split' || mode === view;
    document.getElementById(name).hidden = !visible;
    const frame = document.getElementById('frame-' + name);
    // Retain the same document: camera, forms and stream connections survive mode switches.
    if (frame && visible && !frame.hasAttribute('src')) frame.src = frame.dataset.src;
  }
  if (mode !== '3d') showSuspendedSource();
  for (const button of document.querySelectorAll('button[data-mode]')) {
    button.setAttribute('aria-pressed', String(button.dataset.mode === mode));
  }
  try { localStorage.setItem('mid360-dashboard-mode', mode); } catch {}
  notifyFrames();
}
for (const button of document.querySelectorAll('button[data-mode]')) button.onclick = () => showMode(button.dataset.mode);
for (const button of document.querySelectorAll('[data-focus]')) button.onclick = () => showMode(button.dataset.focus);
for (const button of document.querySelectorAll('[data-reload]')) button.onclick = () => {
  const target = button.dataset.reload === 'scan2d' ? suspendedSource.value : button.dataset.reload;
  const frame = document.getElementById('frame-' + target);
  if (frame.hasAttribute('src')) frame.contentWindow.location.reload();
};

async function checkHealth() {
  try {
    const response = await fetch('./api/health', {cache: 'no-store', signal: AbortSignal.timeout(4000)});
    if (!response.ok) throw new Error('Gateway unavailable');
    const health = await response.json();
    for (const name of ['lidar3d', 'scan2d']) {
      const target = name === 'scan2d' ? suspendedSource.value : name;
      const state = target === 'combined' ? {
        available: health.suspended143.available && health.suspended110.available,
        label: '双雷达 .143 / .110'
      } : health[target];
      const status = document.getElementById('status-' + name);
      status.textContent = state.available ? '服务已连接' : '服务未连接';
      status.className = 'status ' + (state.available ? 'online' : 'offline');
      document.getElementById('warning-' + name).hidden = state.available;
      document.getElementById('source-' + name).textContent = state.label;
    }
  } catch {
    for (const name of ['lidar3d', 'scan2d']) {
      const status = document.getElementById('status-' + name);
      status.textContent = '工作台连接中断'; status.className = 'status offline';
      document.getElementById('warning-' + name).hidden = false;
    }
  } finally { setTimeout(checkHealth, 5000); }  // 优化：从3秒改为5秒，降低轮询频率
}
showMode(mode);
showMount();
checkHealth();

async function checkSoftStop() {
  const badge = document.getElementById('soft-stop-status');
  try {
    const response = await fetch('./api/soft-stop-status', {cache:'no-store', signal:AbortSignal.timeout(3000)});
    if (!response.ok) throw new Error('status unavailable');
    const state = await response.json();
    if (!state.available || typeof state.soft_stop !== 'boolean') throw new Error('status unavailable');
    if (state.soft_stop) {
      badge.textContent = '软急停：已触发'; badge.className = 'safety-indicator stopped';
    } else if (state.emergency === true) {
      badge.textContent = '软急停：未触发 · 其他急停已触发'; badge.className = 'safety-indicator stopped';
    } else {
      badge.textContent = '软急停：未触发'; badge.className = 'safety-indicator normal';
    }
  } catch {
    badge.textContent = '软急停：状态未知'; badge.className = 'safety-indicator unknown';
  } finally { setTimeout(checkSoftStop, 500); }  // 优化：从100ms改为500ms，降低5倍轮询频率，减少服务器压力
}
checkSoftStop();

let guardBusy = false, guardArmed = false, guardError = '', guardErrorUntil = 0;
let testHistory = [], testWasActive = false, testMarker = '';
function drawHitSnapshot(stop) {
  const canvas=document.getElementById('second-box-hit'), ctx=canvas.getContext('2d');
  const entries=Object.entries(stop?.sources||{}).filter(([,value])=>Array.isArray(value.diagnostics?.rois));
  ctx.clearRect(0,0,canvas.width,canvas.height);
  document.getElementById('second-box-hit-description').textContent=entries.length ?
    '停车帧局部 XY 快照：框为实际检测边界，红点为同帧障碍点样本；每个框最多保留 64 点、8 个簇，截断状态见来源详情。' : '暂无同帧命中快照';
  entries.forEach(([name,event],index)=>{
    const x0=index*canvas.width/entries.length, width=canvas.width/entries.length;
    const rois=event.diagnostics.rois.filter(r=>Array.isArray(r.bounds)&&r.bounds.length===6);
    if(!rois.length)return;
    const xMin=Math.min(...rois.map(r=>r.bounds[0])),xMax=Math.max(...rois.map(r=>r.bounds[1]));
    const yMin=Math.min(...rois.map(r=>r.bounds[2])),yMax=Math.max(...rois.map(r=>r.bounds[3]));
    const xx=x=>x0+15+(x-xMin)*(width-30)/Math.max(.01,xMax-xMin);
    const yy=y=>canvas.height-15-(y-yMin)*(canvas.height-40)/Math.max(.01,yMax-yMin);
    ctx.fillStyle='#111';ctx.fillText(`${name} · ${event.frame_stamp?.join('.')||'时间未知'}`,x0+5,14);
    rois.forEach(r=>{ctx.strokeStyle='#1681c4';ctx.strokeRect(xx(r.bounds[0]),yy(r.bounds[3]),xx(r.bounds[1])-xx(r.bounds[0]),yy(r.bounds[2])-yy(r.bounds[3]));
      ctx.fillStyle='#c62828';for(const p of r.accepted_sample||[]){if(p.length===3&&p.every(Number.isFinite))ctx.fillRect(xx(p[0])-1,yy(p[1])-1,3,3);}});
  });
}
function drawSecondBox(state) {
  const flow=state.obstacle_control, dynamic=flow?.dynamic;
  const facadeActive=flow?.active && flow?.task && dynamic;
  const data = facadeActive ? {phase:dynamic.phase,mode:dynamic.mode,map_id:dynamic.map_id,
    target_x:flow.task.point20[0],target_y:flow.task.point20[1],
    remaining:dynamic.remaining_distance,effective_max_x:dynamic.effective_max_x,
    remaining_valid:dynamic.remaining_valid,direct_pose:dynamic.direct_pose,
    holding_pose:dynamic.holding_pose,detection_snapshot:dynamic.detection} : state.test_data;
  const active = !!facadeActive || state.test_active === true;
  const dataAge=facadeActive ? dynamic.age_s : state.test_data_age;
  if (active && !testWasActive) testHistory = [];
  testWasActive = active;
  const line = document.getElementById('second-box-state');
  const sensorLine = document.getElementById('second-box-sensors');
  const stopLine = document.getElementById('second-box-stop');
  const safetySummary = `测试占用${active?'是':'否'} · 监控${state.armed?'开启':'关闭'} · 底盘软急停${state.soft_stop===true?'保持':state.soft_stop===false?'解除':'未知'} · 人工锁定${state.manual_hold?'是':'否'}`;
  if (!active || !data || dataAge === null || dataAge > 1) {
    line.textContent = safetySummary + ' · ' + (active ? '测试数据过期或尚未就绪' : '尚无运行中的测试');
  } else {
    const m = x => Number.isFinite(x) ? x.toFixed(3) : '未知';
    line.textContent = `阶段 ${data.phase} · 地图 ${data.map_id} · 点2 ${JSON.stringify(data.start_pose)} · 目标20 (${m(data.target_x)}, ${m(data.target_y)}) · 当前 (${m(data.x)}, ${m(data.y)}) · 地图X差 ${m(data.x_difference)} m · 剩余 ${m(data.remaining)} m · 实际 max X ${m(data.effective_max_x)} m`;
    line.textContent = safetySummary + ' · ' + line.textContent;
    if (data.mode === 'held') line.textContent += ' · 最小框已锁定';
    else if (data.remaining_valid === false) line.textContent += ' · 保守范围检测，剩余距离未更新';
    if (data.motion) {
      const v=data.motion;
      line.textContent += ` · 运动${v.mode === 'shadow' ? '旁路（预测尚未控制检测范围）' : v.mode} · ${({waiting:'等待直线段',tracking:'补点跟踪',fault:'预测故障'})[v.stage] || '等待输入'} · 预测 max X ${m(v.predicted_max_x)} m · 锚点年龄 ${m(v.anchor_age_s)} s · 窗口位移 ${m(v.window_displacement_m)} m · ${v.input_source === 'native_odom_tf' ? '零速反馈窗口位移' : '停稳漂移'} ${m(v.stopped_displacement_m)} m · 原始剩余 ${m(v.raw_remaining)} m · 估计剩余 ${m(v.estimated_remaining)} m · 补偿 ${m(v.compensation_m)} m · 反馈速度 ${m(v.feedback_speed)} m/s · 输入 ${v.input_source || '未知'} · 地图时间 ${v.map_time_basis || '未校验'} · 轮式时间 ${v.wheel_time_basis || '未校验'} · 对齐误差 ${Number.isFinite(v.timing_error_s) && v.timing_error_s >= 0 ? m(v.timing_error_s) + ' s' : '未知'} · 输入年龄 ${m(v.source_age_s)} s · 误差预算 ${m(v.uncertainty_m)} m · ${v.valid ? (v.qualified ? '已校验' : '待校验') : '估计失效'} ${v.reason || ''}${v.diagnostic_warnings_seen?.length ? ' · 曾出现反馈告警（继续记录，未获主动资格）' : ''}${v.parameters_overridden ? ' · 运动参数被覆盖，本轮不能验收低速配置' : ''}`;
    }
    if (data.direct_pose && data.mode === 'dynamic') line.textContent += data.holding_pose ? ' · 保持上次框，等待坐标' : ' · TABLE 0x100直接坐标缩框';
    const applied = data.detection_snapshot || data.motion?.detection_snapshot;
    const appliedAge = applied?.valid ? (data.detection_snapshot ? Date.now()/1000-applied.cloud_stamp : applied.age_s) : null;
    const appliedFresh = applied?.valid && Number.isFinite(appliedAge) && appliedAge >= -.02 && appliedAge <= .5;
    if (applied?.valid) {
      line.textContent += ` · ${appliedFresh?'检测实用':'历史检测'} max X ${m(applied.max_x)} m · 实际位置来源 ${applied.position_source} · 点云时间 ${m(applied.cloud_stamp)} · 样本 ${applied.motion_sequence} · 帧跨度 ${m(applied.cloud_span_s)} s${applied.remaining_valid===false?' · 保守检测，距离未更新':''}`;
    }
    if (data.motion?.feedback_alignment_valid === false) line.textContent += ' · 反馈时序待核实';
    if (data.motion?.logging_complete === false) line.textContent += ' · 日志不完整';
    const marker = state.soft_stop ? '停车' : '';
    testHistory.push({remaining:data.remaining, effective:data.effective_max_x, predicted:data.motion?.predicted_max_x, applied:appliedFresh?applied.max_x:null, marker:marker !== testMarker ? marker : ''});
    testMarker = marker;
    if (testHistory.length > 600) testHistory.shift();
  }
  sensorLine.textContent = ['3d','suspended143','suspended110'].map(name => {
    const s=state.sensors?.[name], label={'3d':'货箱','suspended143':'悬空 .143','suspended110':'悬空 .110'}[name];
    const enabled=state.detectors?.[name];
    return `${label}：检测${enabled === true?'开启':enabled === false?'关闭':'未知'}，${s?.selected?'参与停车':'未参与停车'}`;
  }).join(' · ');
  const stop=state.test_first_stop || state.last_stop;
  stopLine.textContent=stop ? `最近停车：${stop.reason}；命令${stop.acknowledged?'已确认':'未确认'}；底盘软急停${state.soft_stop===true?'已触发':state.soft_stop===false?'未触发':'未知'}；来源 ${JSON.stringify(stop.sources || {})}` : '尚无停车记录';
  drawHitSnapshot(stop);
  const canvas=document.getElementById('second-box-chart'), ctx=canvas.getContext('2d');
  ctx.clearRect(0,0,canvas.width,canvas.height);
  if (testHistory.length < 2) return;
  const max=Math.max(3,...testHistory.flatMap(v=>[v.remaining,v.effective,v.predicted,v.applied]).filter(Number.isFinite));
  for (const [key,color] of [['effective','#1678ce'],['remaining','#d87c00'],['predicted','#169c4a'],['applied','#8b3cb0']]) {
    ctx.beginPath();ctx.strokeStyle=color;
    testHistory.forEach((v,i)=>{if(!Number.isFinite(v[key]))return;const x=20+i*(canvas.width-40)/(testHistory.length-1), y=canvas.height-15-v[key]*(canvas.height-30)/max; if(i)ctx.lineTo(x,y);else ctx.moveTo(x,y);});ctx.stroke();
  }
  testHistory.forEach((v,i)=>{if(!v.marker)return;const x=20+i*(canvas.width-40)/(testHistory.length-1);ctx.fillStyle='#b42318';ctx.fillText(v.marker,x,15);});
}
let guardLocked = false;
function updateAckButton() {
  const btn = document.getElementById('guard-ack');
  if (!btn) return;
  btn.disabled = guardBusy || !guardLocked;
  btn.style.background = guardLocked ? '#8c3b1b' : '';
  btn.style.borderColor = guardLocked ? '#ff9f68' : '';
  btn.style.color = guardLocked ? '#fff' : '';
}
function setGuardBusy(value) {
  guardBusy = value;
  for (const id of ['guard-start','guard-stop', ...sensors.map(n => 'guard-'+n)]) document.getElementById(id).disabled = value;
  updateAckButton();
}
async function checkGuard() {
  const badge = document.getElementById('guard-status'), detail = document.getElementById('guard-detail');
  try {
    const response = await fetch('./api/global-safety', {cache:'no-store', signal:AbortSignal.timeout(2500)});
    if (!response.ok) throw new Error('监控服务未连接');
    const state = await response.json();
    const flow = state.obstacle_control;
    let flowLabel = document.getElementById('obstacle-flow-status');
    if (!flowLabel) {
      flowLabel = document.createElement('p');
      flowLabel.id = 'obstacle-flow-status';
      detail.after(flowLabel);
    }
    const flowText = flow?.aborted
      ? ['任务已中止', flow.pause_reason, flow.roi_cleanup].filter(Boolean).join(' · ')
      : flow?.active ? `程序控制：${flow.mode} · ${flow.paused ? '网页已暂停，等待程序显式恢复' : '运行中'} · ${flow.task ? '第'+flow.task.box_index+'箱 / '+flow.task.phase : '固定框检测'}` : '控制来源：网页';
    if (flowLabel.textContent !== flowText) flowLabel.textContent = flowText;
    drawSecondBox(state);
    guardArmed = state.armed === true;
    guardLocked = state.manual_hold === true || state.manual_confirmation_required === true;
    updateAckButton();
    const ok = state.armed && state.state === 'clear';
    const labels={off:'未开启',arming:'等待雷达',clear:'监控中',stopping:'停车请求中',stopped:'检测停车中',releasing:'等待解除',manual:'需人工处理',fault:'异常'};
    badge.textContent = '全局避障：' + (labels[state.state] || '状态未知');
    badge.className = 'safety-indicator ' + (ok ? 'normal' : state.state === 'stopped' ? 'stopped' : 'unknown');
    const sensorNames = {'2d':'scan4', '3d':'货箱', 'suspended143':'悬空 .143', 'suspended110':'悬空 .110'};
    const sensor = n => { const s=state.sensors[n]; return `${sensorNames[n]}:${!s.selected?'未选':!s.fresh?'超时':!s.valid?'无效':s.obstacle?'有障碍':'正常'}${s.age===null?'':`(${s.age}s)`}`; };
    const last = state.last_stop ? ` · 最近停车请求：${state.last_stop.reason}${state.last_stop.acknowledged?'（回执成功）':`（未确认${state.last_stop.error?'：'+state.last_stop.error:''}）`}` : '';
    detail.textContent = Date.now() < guardErrorUntil ? guardError : `${state.reason} · ${sensors.map(sensor).join(' · ')} · 底盘状态 ${state.chassis_age===null?'未知':state.chassis_age+'s'} · ${state.automatic_release_available?'自动恢复可用':'自动恢复未启用，需人工处理'}${last}`;
    if (!guardBusy) {
      for (const name of sensors) {
        const actual = state.armed ? state.selected[name] : state.detectors?.[name];
        if (typeof actual === 'boolean') document.getElementById('guard-'+name).checked = actual;
      }
    }
  } catch {
    badge.textContent = '全局避障：未连接'; badge.className = 'safety-indicator unknown';
    detail.textContent = '避障停车未生效，请勿依赖网站检测停车';
    document.getElementById('second-box-state').textContent = '监控服务断开，测试状态未知；曲线与快照为断开前数据';
    document.getElementById('second-box-sensors').textContent = '三路检测状态未知';
  } finally { setTimeout(checkGuard, 500); }  // 优化：从100ms改为500ms，降低5倍轮询频率，减少服务器压力
}
async function setGuard(armed) {
  if (guardBusy) return;
  setGuardBusy(true);
  document.getElementById('guard-detail').textContent = armed ? '正在同步雷达检测并等待数据…' : '正在关闭监控及检测…';
  try {
    const selected = {'2d':false, ...Object.fromEntries(sensors.map(name => [name, document.getElementById('guard-'+name).checked]))};
    const response = await fetch('./api/global-safety', {method:'POST', headers:{'Content-Type':'application/json'},
      body:JSON.stringify({action:'configure', armed, selected}), signal:AbortSignal.timeout(30000)});
    const value = await response.json();
    if (!response.ok) throw new Error(value.error || '操作失败');
  } catch (error) { guardError = '操作失败：' + error.message; guardErrorUntil = Date.now() + 7000; document.getElementById('guard-detail').textContent = guardError; }
  finally { setGuardBusy(false); }
}
async function acknowledgeGuard() {
  if (guardBusy) return;
  setGuardBusy(true);
  document.getElementById('guard-detail').textContent = '正在执行人工确认清锁…';
  try {
    if (guardArmed) {
      const selected = {'2d':false, ...Object.fromEntries(sensors.map(name => [name, document.getElementById('guard-'+name).checked]))};
      const r0 = await fetch('./api/global-safety', {method:'POST', headers:{'Content-Type':'application/json'},
        body:JSON.stringify({action:'configure', armed:false, selected}), signal:AbortSignal.timeout(30000)});
      const v0 = await r0.json();
      if (!r0.ok) throw new Error(v0.error || '关闭监控失败');
    }
    const r1 = await fetch('./api/global-safety', {method:'POST', headers:{'Content-Type':'application/json'},
      body:JSON.stringify({action:'acknowledge'}), signal:AbortSignal.timeout(10000)});
    const v1 = await r1.json();
    if (!r1.ok) throw new Error(v1.error || '人工确认失败');
    guardLocked = false;
    guardError = '人工确认清锁成功（监控已关闭，可重新点击开启全局监控）';
    guardErrorUntil = Date.now() + 5000;
    document.getElementById('guard-detail').textContent = guardError;
  } catch (error) {
    guardError = '人工确认失败：' + error.message;
    guardErrorUntil = Date.now() + 7000;
    document.getElementById('guard-detail').textContent = guardError;
  } finally {
    setGuardBusy(false);
  }
}
document.getElementById('guard-start').onclick = () => setGuard(true);
document.getElementById('guard-stop').onclick = () => setGuard(false);
document.getElementById('guard-ack').onclick = () => acknowledgeGuard();
for (const name of sensors) document.getElementById('guard-'+name).onchange = async event => {
  if (guardBusy) return;
  setGuardBusy(true);
  try {
    const response = await fetch('./api/detector-selection', {method:'POST', headers:{'Content-Type':'application/json'},
      body:JSON.stringify({name, enabled:event.target.checked}), signal:AbortSignal.timeout(30000)});
    const value = await response.json(); if (!response.ok) throw new Error(value.error || '同步失败');
  } catch (error) { guardError = '操作失败：' + error.message; guardErrorUntil = Date.now()+7000; }
  finally { setGuardBusy(false); }
};
checkGuard();
