#pragma once

static const char robotMonitorPage[] PROGMEM = R"MONITOR(
<!doctype html>
<html lang="zh-Hant">
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Robot v13 車體監控</title>
<style>
  :root { color-scheme: dark; font: 16px system-ui, sans-serif; color: #e8edf1; background: #10171c; }
  body { max-width: 920px; padding: 1rem; margin: auto; }
  h1 { font-size: 1.6rem; }
  h2 { font-size: 1.15rem; }
  dl { display: grid; grid-template-columns: repeat(auto-fit, minmax(135px, 1fr)); gap: 8px; }
  dl div { padding: 12px; background: #1a252d; border-radius: 6px; }
  dt, #linkState { color: #b8cbd6; }
  dd { margin: 5px 0 0; font-variant-numeric: tabular-nums; }
  canvas { display: block; width: 100%; height: 155px; background: #1a252d; margin: 8px 0; }
  a { color: #82dfd2; }
  #events { padding-left: 1.6rem; }
  #stepFields { display: grid; grid-template-columns: repeat(3, minmax(0, 1fr)); gap: 12px; min-width: 0; }
  #stepFields label { display: grid; grid-template-columns: 1fr auto; gap: 4px; }
  #stepFields input[type=range] { grid-column: 1 / -1; width: 100%; }
  #stepFields output { font-variant-numeric: tabular-nums; }
</style>
<main>
  <h1>Robot v13 車體監控</h1>
  <p id="linkState" role="status">等待車體資料</p>
  <dl>
    <div><dt>電池</dt><dd id="batteryV">—</dd></div>
    <div><dt>俯仰角</dt><dd id="pitchDeg">—</dd></div>
    <div><dt>Z 軸加速度</dt><dd id="accelZ">—</dd></div>
    <div><dt>合成輪速</dt><dd id="wheelRadPerSec">—</dd></div>
    <div><dt>Xbox 手把</dt><dd id="controllerReady">—</dd></div>
    <div><dt>車體控制</dt><dd id="robotEnabled">—</dd></div>
  </dl>
  <h2>動作測試 Console</h2>
  <p id="consoleState" role="status">站穩、搖桿回中後按住 LS 再按 RT 啟用。</p>
  <p>拉動即套用。持續時間從最後一次調整起算，停頓時維持腿姿、輪部回到原地平衡。-1 使用預設舵機參數。</p>
  <fieldset id="stepFields" disabled aria-label="動作參數"></fieldset>
  <p>舵機 1 / 2 目標 <output id="consoleLegs">—</output>　實測側傾 <output id="consoleRoll">—</output>　<button id="stopStep" disabled>停止動作</button> <button id="resetStep" disabled>Reset（恢復預設）</button></p>
  <h2>平衡與輪馬達</h2>
  <dl>
    <div><dt>俯仰零點</dt><dd id="pitchTargetDeg">—</dd></div>
    <div><dt>俯仰角速度</dt><dd id="pitchRateDegPerSec">—</dd></div>
    <div><dt>輪馬達 1 目標</dt><dd id="motor1TargetV">—</dd></div>
    <div><dt>輪馬達 2 目標</dt><dd id="motor2TargetV">—</dd></div>
  </dl>
  <h2>即時控制狀態</h2>
  <dl>
    <div><dt>坐下／起立</dt><dd id="postureState">—</dd></div>
    <div><dt>姿態保護（輪部）</dt><dd id="attitudeProtection">—</dd></div>
    <div><dt>下墜收腿</dt><dd id="fallDetected">—</dd></div>
    <div><dt>跳躍</dt><dd id="liveJump">—</dd></div>
    <div><dt>越障</dt><dd id="obstacleState">—</dd></div>
    <div><dt>超級平衡模式</dt><dd id="superBalance">—</dd></div>
    <div><dt>預設動作</dt><dd id="actionActive">—</dd></div>
  </dl>
  <h2>最近一次跳躍</h2>
  <p id="jumpState">等待跳躍紀錄</p>
  <a id="download" href="/api/jump.csv?download=1" hidden>下載 CSV</a>
  <ol id="events"></ol>
  <div id="plots" hidden>
    <canvas id="pitch" aria-label="俯仰角變化"></canvas>
    <canvas id="accel" aria-label="Z 軸加速度變化"></canvas>
    <canvas id="speed" aria-label="合成輪速變化"></canvas>
    <canvas id="legs" aria-label="左右舵機目標位置變化"></canvas>
  </div>
</main>
<script>
  const byId = id => document.getElementById(id);
  const stepFields = byId('stepFields');
  const stepParameters = [
    ['joyx', 'JoyX', -100, 100, 1, 0],
    ['leg_height_base', '腿高基準', 5, 45, 0.1, 20],
    ['stepDuration', '持續時間（ms）', 50, 3000, 10, 1000],
    ['joyy', 'JoyY', -100, 100, 1, 0],
    ['roll_adjust', '側傾偏移（°）', -60, 60, 0.5, 0],
    ['pauseDuration', '停頓時間（ms）', 0, 3000, 10, 0],
  ];
  let pending = false;
  let sending = false;
  let stopping = false;
  let consoleMessage = '';
  for (const [name, label, min, max, step, initial] of stepParameters) {
    const field = document.createElement('label');
    field.append(label + ' [' + min + '～' + max + ']');
    const output = document.createElement('output');
    output.value = initial;
    const input = document.createElement('input');
    Object.assign(input, {type: 'range', name, min, max, step, value: initial});
    input.addEventListener('input', () => {
      output.value = input.value;
      pending = true;
    });
    field.append(output, input);
    stepFields.append(field);
  }
  const consoleHeaders = {'X-Robot-Console': '1'};
  function resetMotionInputs(all = false) {
    for (const [name, , , , , initial] of stepParameters) {
      if (!all && name !== 'joyx' && name !== 'joyy') continue;
      const input = stepFields.querySelector('[name=' + name + ']');
      input.value = input.previousElementSibling.value = String(initial);
    }
  }
  async function sendStep() {
    if (!pending || sending || stopping || stepFields.disabled) return;
    pending = false;
    sending = true;
    const body = new URLSearchParams();
    for (const input of stepFields.querySelectorAll('input')) body.set(input.name, input.value);
    try {
      const response = await fetch('/api/action', {method: 'POST', headers: consoleHeaders,
        body, signal: AbortSignal.timeout(900)});
      consoleMessage = response.ok ? '' : '車體未接受這次調整';
    } catch {
      consoleMessage = '傳送失敗';
    } finally {
      sending = false;
    }
  }
  setInterval(sendStep, 60);
  async function stopStep(resetDefaults) {
    if (stopping || stepFields.disabled) return;
    stopping = true;
    pending = false;
    stepFields.disabled = byId('stopStep').disabled = byId('resetStep').disabled = true;
    resetMotionInputs();
    try {
      while (sending) await new Promise(resolve => setTimeout(resolve, 20));
      const response = await fetch('/api/action/stop', {method: 'POST', headers: consoleHeaders,
        signal: AbortSignal.timeout(900)});
      if (response.ok && resetDefaults) resetMotionInputs(true);
      consoleMessage = response.ok
        ? (resetDefaults ? '已送出恢復預設指令' : '')
        : (resetDefaults ? '車體未接受重設' : '車體未接受停止');
    } catch {
      consoleMessage = resetDefaults ? '重設指令傳送失敗' : '停止指令傳送失敗';
    } finally {
      stopping = false;
    }
  }
  byId('stopStep').addEventListener('click', () => stopStep(false));
  byId('resetStep').addEventListener('click', () => stopStep(true));
  async function pollConsole() {
    try {
      const response = await fetch('/api/action', {signal: AbortSignal.timeout(900)});
      if (!response.ok) throw new Error('Console unavailable');
      const state = await response.json();
      stepFields.disabled = !state.enabled || stopping;
      byId('stopStep').disabled = byId('resetStep').disabled = stepFields.disabled;
      if (!state.enabled) {
        pending = false;
        resetMotionInputs();
      }
      byId('consoleState').textContent = state.enabled
        ? consoleMessage || (state.busy ? '動作執行中' : '即時控制已啟用')
        : '站穩、搖桿回中後按住 LS 再按 RT 啟用。';
      byId('consoleLegs').textContent = state.left + ' / ' + state.right;
      byId('consoleRoll').textContent = Number.isFinite(state.rollDeg) ? state.rollDeg.toFixed(1) + '°' : '—';
    } catch {
      stepFields.disabled = byId('stopStep').disabled = byId('resetStep').disabled = true;
      pending = false;
      resetMotionInputs();
      byId('consoleState').textContent = 'Console 連線中斷';
    } finally {
      setTimeout(pollConsole, 250);
    }
  }
  pollConsole();
  const units = {
    batteryV: 'V', pitchDeg: '°', accelZ: 'g', wheelRadPerSec: 'rad/s',
    pitchTargetDeg: '°', pitchRateDegPerSec: '°/s', motor1TargetV: 'V', motor2TargetV: 'V'
  };
  const eventNames = [[1, '蓄能'], [2, '伸腿命令'], [4, '收腿命令'], [8, '控制流程結束'],
    [16, '姿態超限取消'], [32, '紀錄逾時或達容量上限']];
  let shownJump = 0;
  let rows = [];
  let loadingJump = false;

  function plot(id, title, series) {
    const canvas = byId(id);
    const width = canvas.clientWidth;
    const height = canvas.clientHeight;
    const ratio = window.devicePixelRatio || 1;
    canvas.width = width * ratio;
    canvas.height = height * ratio;
    const ctx = canvas.getContext('2d');
    ctx.scale(ratio, ratio);
    const values = series.flatMap(([column]) => rows.map(row => row[column])).filter(Number.isFinite);
    const min = values.length ? Math.min(...values) : 0;
    const max = values.length ? Math.max(...values) : 0;
    const elapsed = rows.at(-1)[0];
    const x = time => 45 + time / (elapsed || 1) * (width - 60);
    const y = value => height - 28 - (value - min) / (max - min || 1) * (height - 66);
    ctx.font = '12px system-ui';
    ctx.fillStyle = '#e8edf1';
    ctx.fillText(title, 10, 17);
    ctx.fillText(max.toFixed(1), 6, 36);
    ctx.fillText(min.toFixed(1), 6, height - 28);
    ctx.fillText('0 ms', 45, height - 9);
    const endLabel = elapsed + ' ms';
    ctx.fillText(endLabel, width - ctx.measureText(endLabel).width - 12, height - 9);
    ctx.strokeStyle = '#536571';
    for (const row of rows) {
      if (!row[8]) continue;
      ctx.beginPath();
      ctx.moveTo(x(row[0]), 27);
      ctx.lineTo(x(row[0]), height - 28);
      ctx.stroke();
    }
    for (const [column, color] of series) {
      ctx.fillStyle = ctx.strokeStyle = color;
      ctx.beginPath();
      let started = false;
      for (const row of rows) {
        if (!Number.isFinite(row[column])) { started = false; continue; }
        if (started) ctx.lineTo(x(row[0]), y(row[column]));
        else ctx.moveTo(x(row[0]), y(row[column]));
        started = true;
      }
      ctx.stroke();
      if (rows.length === 1 && Number.isFinite(rows[0][column])) {
        ctx.fillRect(x(0) - 2, y(rows[0][column]) - 2, 4, 4);
      }
    }
  }

  function draw() {
    if (!rows.length) return;
    plot('pitch', '俯仰角 (°)', [[1, '#82dfd2']]);
    plot('accel', 'Z 軸加速度 (g)', [[2, '#82dfd2']]);
    plot('speed', '合成輪速 (rad/s)', [[3, '#82dfd2']]);
    plot('legs', '舵機目標位置（左：青色　右：橙色）', [[4, '#82dfd2'], [5, '#ffb87e']]);
  }
  window.addEventListener('resize', draw);

  async function readJump() {
    loadingJump = true;
    try {
      const response = await fetch('/api/jump.csv', {signal: AbortSignal.timeout(4500)});
      if (!response.ok) return;
      const data = await response.text();
      rows = data.trim().split(/\r?\n/).slice(1).map(line => line.split(',').map(Number));
      if (!rows.length) return;
      shownJump = Number(response.headers.get('X-Jump-Id'));
      byId('jumpState').textContent = '紀錄 ' + shownJump + ' · ' + rows.length + ' 筆 · ' + rows.at(-1)[0] + ' ms';
      byId('events').replaceChildren();
      for (const row of rows) {
        for (const [bit, name] of eventNames) {
          if (!(row[8] & bit)) continue;
          const item = document.createElement('li');
          item.textContent = row[0] + ' ms · ' + name;
          byId('events').append(item);
        }
      }
      byId('download').hidden = false;
      byId('plots').hidden = false;
      draw();
    } catch {
      byId('jumpState').textContent = '暫時無法讀取紀錄，將重試';
    } finally {
      loadingJump = false;
    }
  }

  async function poll() {
    try {
      const response = await fetch('/api/status', {signal: AbortSignal.timeout(900)});
      if (!response.ok) throw new Error('Status unavailable');
      const status = await response.json();
      if (status.ageMs > 1000) throw new Error('Stale');
      byId('linkState').textContent = '接收中 · ' + new Date().toLocaleTimeString();
      for (const [key, unit] of Object.entries(units)) {
        byId(key).textContent = status[key] == null ? '—' : status[key].toFixed(2) + ' ' + unit;
      }
      byId('controllerReady').textContent = status.controllerReady ? '已連線' : '未就緒';
      byId('robotEnabled').textContent = status.robotEnabled ? '已啟用' : '未啟用';
      byId('postureState').textContent = status.seated ? '坐下模式'
        : status.standingUp ? '起立中' : '—';
      byId('attitudeProtection').textContent = status.attitudeProtection ? '已觸發' : '未觸發';
      byId('fallDetected').textContent = status.fallDetected ? '收腿中' : '未觸發';
      byId('liveJump').textContent = status.jumpCount > 0 ? '執行中（' + status.jumpCount + '）'
        : status.chargeCount > 0 ? '蓄能中（' + status.chargeCount + '）' : '待命';
      byId('obstacleState').textContent = status.obstacleActive ? '執行中'
        : status.obstacleArmed ? '已啟用，待觸發' : '未啟用';
      byId('superBalance').textContent = status.superBalance ? '已啟用' : '未啟用';
      byId('actionActive').textContent = status.actionActive ? '執行中' : '待命';
      if (status.lastJumpId && status.lastJumpId !== shownJump && !loadingJump) readJump();
    } catch {
      byId('linkState').textContent = '資料已過期 · 顯示最後收到的數值';
    } finally {
      setTimeout(poll, 200);
    }
  }
  poll();
</script>
)MONITOR";
