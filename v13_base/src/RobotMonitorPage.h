#pragma once

static const char robotMonitorPage[] PROGMEM = R"MONITOR(
<!doctype html>
<html lang="zh-Hant">
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Robot v13 車體監控</title>
<style>
  dl .balance-correcting { background: #453019; box-shadow: inset 3px 0 #ffbd63; }
  .balance-correcting dd { color: #ffd89b; }
  .balance-correcting dd::after { content: ' · 修正中'; font-size: 0.8em; }
  .delta-positive { color: #68df9b; }
  .delta-negative { color: #ff8c82; }
  .delta-neutral { color: #e8edf1; }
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
  <section aria-labelledby="vehicleStatus">
  <h2 id="vehicleStatus">車體狀態</h2>
  <dl>
    <div><dt>電池</dt><dd id="batteryV">—</dd></div>
    <div><dt>Xbox 手把</dt><dd id="controllerReady">—</dd></div>
    <div><dt>車體控制</dt><dd id="robotEnabled">—</dd></div>
  </dl>
  <h3>俯仰姿態回正</h3>
  <p>偏差＝實測角度－目標角度；正值表示實測角度較大。趨勢比較約 0.6 秒前後的偏差大小，僅供觀察。</p>
  <dl>
    <div><dt>實測俯仰角</dt><dd id="pitchDeg">—</dd></div>
    <div><dt>目標俯仰角</dt><dd id="pitchTargetDeg">—</dd></div>
    <div title="高亮依韌體靜置判定，使用實測角度相對於平衡零點的偏差"><dt>俯仰偏差</dt><dd id="pitchErrorDeg">—</dd></div>
    <div><dt>俯仰角速度</dt><dd id="pitchRateDegPerSec">—</dd></div>
    <div><dt>合成輪速</dt><dd id="wheelRadPerSec">—</dd></div>
    <div><dt>偏差趨勢</dt><dd id="pitchTrend">等待資料</dd></div>
  </dl>
  <h3>平衡與輪馬達</h3>
  <button id="downloadBalance" disabled>下載最近 3000 筆遙測 CSV</button>
  <dl>
    <div><dt>輪馬達 1 目標</dt><dd id="motor1TargetV">—</dd></div>
    <div><dt>輪馬達 2 目標</dt><dd id="motor2TargetV">—</dd></div>
    <div><dt>輪馬達 1 轉角</dt><dd id="motor1AngleRad">—</dd></div>
    <div><dt>輪馬達 2 轉角</dt><dd id="motor2AngleRad">—</dd></div>
    <div><dt>輪馬達 1 轉速</dt><dd id="motor1RadPerSec">—</dd></div>
    <div><dt>輪馬達 2 轉速</dt><dd id="motor2RadPerSec">—</dd></div>
  </dl>
  <h3>腿部舵機</h3>
  <p>站立與移動時輪流更新兩顆舵機的位置與移動回饋；坐下時持續確認到位後解除扭力。「關閉指令成功」表示寫入成功。</p>
  <dl>
    <div><dt>舵機 1（左腿）</dt><dd id="servo1">—</dd></div>
    <div><dt>舵機 2（右腿）</dt><dd id="servo2">—</dd></div>
  </dl>
  <h3>即時控制狀態</h3>
  <dl>
    <div><dt>坐下／起立</dt><dd id="postureState">—</dd></div>
    <div><dt>姿態保護（輪部）</dt><dd id="attitudeProtection">—</dd></div>
    <div><dt>跳躍／下墜收腿</dt><dd id="liveJump">—</dd></div>
    <div><dt>越障</dt><dd id="obstacleState">—</dd></div>
    <div><dt>平衡模式</dt><dd id="balanceMode">—</dd></div>
    <div><dt>預設動作</dt><dd id="actionActive">—</dd></div>
  </dl>
  <details>
    <summary>詳細狀態</summary>
    <dl>
    <div><dt>前後指令</dt><dd id="driveCentered">—</dd></div>
    <div><dt>手動腿高基準</dt><dd id="manualBase">—</dd></div>
    <div><dt>位置參考</dt><dd id="referenceRad">—</dd></div>
    </dl>
  </details>
  </section>
  <h2>動作測試 Console</h2>
  <p id="consoleState" role="status">站穩、搖桿回中後按住 LS 再按 RT 啟用。</p>
  <div id="consoleControls" hidden>
    <p>拉動即套用。持續時間從最後一次調整起算，停頓時維持腿姿、輪部回到原地平衡。-1 使用預設舵機參數。</p>
    <fieldset id="stepFields" disabled aria-label="動作參數"></fieldset>
    <p>實測側傾 <output id="consoleRoll">—</output>　<button id="stopStep" disabled>停止動作</button> <button id="resetStep" disabled>Reset（恢復預設）</button></p>
  </div>
  <h2>非跳躍平衡追蹤</h2>
  <p id="balanceTraceState">等待平衡讀值</p>
  <div id="balancePlots" hidden>
    <canvas id="balancePitch" aria-label="平衡實測與目標俯仰角"></canvas>
    <canvas id="balanceError" aria-label="俯仰角相對目標的偏差"></canvas>
    <canvas id="balanceAccel" aria-label="平衡 Z 軸加速度"></canvas>
  </div>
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
  const deltaMarkup = value => '<span class="' + (value > 0 ? 'delta-positive' : value < 0 ? 'delta-negative' : 'delta-neutral')
    + '">' + (value > 0 ? '+' : '') + value.toFixed(2) + '</span>';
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
  function setConsoleVisibility(enabled) {
    byId('consoleControls').hidden = !enabled;
    stepFields.disabled = !enabled || stopping;
    byId('stopStep').disabled = byId('resetStep').disabled = stepFields.disabled;
    if (!enabled) {
      pending = false;
      resetMotionInputs();
      consoleMessage = '';
    }
  }
  async function pollConsole() {
    try {
      const response = await fetch('/api/action', {signal: AbortSignal.timeout(900)});
      if (!response.ok) throw new Error('Console unavailable');
      const state = await response.json();
      setConsoleVisibility(state.enabled === true);
      byId('consoleState').textContent = state.enabled
        ? consoleMessage || (state.busy ? '動作執行中' : '即時控制已啟用')
        : '站穩、搖桿回中後按住 LS 再按 RT 啟用。';
      byId('consoleRoll').textContent = Number.isFinite(state.rollDeg) ? state.rollDeg.toFixed(1) + '°' : '—';
    } catch {
      setConsoleVisibility(false);
      byId('consoleState').textContent = 'Console 連線中斷';
    } finally {
      setTimeout(pollConsole, 250);
    }
  }
  pollConsole();
  function renderCombinedStatus(status) {
    const jump = status.jumpCount > 0 ? '跳躍中（' + status.jumpCount + '）'
      : status.chargeCount > 0 ? '蓄能中（' + status.chargeCount + '）' : '';
    byId('liveJump').textContent = [jump, status.fallDetected ? '下墜收腿' : '']
      .filter(Boolean).join(' · ') || '待命';
    byId('balanceMode').textContent = (status.balanceMode || '—')
      + (status.pendingMode ? ' · 等待切換至 ' + status.pendingMode : '');
  }
  const units = {
    manualBase: '', referenceRad: 'rad', batteryV: 'V', pitchDeg: '°', wheelRadPerSec: 'rad/s',
    pitchTargetDeg: '°', pitchRateDegPerSec: '°/s', motor1TargetV: 'V', motor2TargetV: 'V',
    motor1AngleRad: 'rad', motor2AngleRad: 'rad', motor1RadPerSec: 'rad/s', motor2RadPerSec: 'rad/s'
  };
  const eventNames = [[1, '蓄能'], [2, '伸腿命令'], [4, '收腿命令'], [8, '控制流程結束'],
    [16, '姿態超限取消'], [32, '紀錄逾時或達容量上限']];
  const balanceRows = [];
  const balanceFields = ['stampMs', 'balanceMode', 'pendingMode', 'batteryV', 'assistOffset', 'manualBase', 'assistRaising', 'turning', 'driveCentered', 'releaseMs',
    'wheelAngleRad', 'referenceRad', 'wheelRadPerSec', 'desiredWheelSpeed', 'pitchDeg', 'pitchTargetDeg', 'pitchErrorDeg',
    'accelZ', 'chargeCount', 'jumpCount', 'pitchRateDegPerSec', 'motor1TargetV', 'motor2TargetV',
    'pitchControl', 'rateControl', 'speedControl', 'positionControl', 'balanceOutput', 'yawOutput',
    'motor1AngleRad', 'motor2AngleRad', 'motor1RadPerSec', 'motor2RadPerSec', 'fallDetected', 'attitudeProtection',
    'servo1Target', 'servo1Position', 'servo1Moving', 'servo1Release',
    'servo2Target', 'servo2Position', 'servo2Moving', 'servo2Release'];
  const servoReleaseLabels = ['—', '等待到位', '關閉指令成功', '關閉指令失敗，等待重試'];
  byId('downloadBalance').onclick = () => {
    const csv = [balanceFields.join(','), ...balanceRows].join('\r\n');
    const url = URL.createObjectURL(new Blob([csv], {type: 'text/csv'}));
    const link = document.createElement('a');
    link.href = url;
    link.download = 'balance.csv';
    link.click();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
  };
  let shownJump = 0;
  let rows = [];
  let loadingJump = false;

  function plot(id, title, series, samples = rows, timeUnit = 'ms') {
    const canvas = byId(id);
    const width = canvas.clientWidth;
    const height = canvas.clientHeight;
    const ratio = window.devicePixelRatio || 1;
    canvas.width = width * ratio;
    canvas.height = height * ratio;
    const ctx = canvas.getContext('2d');
    ctx.scale(ratio, ratio);
    const values = series.flatMap(([column]) => samples.map(row => row[column])).filter(Number.isFinite);
    const min = values.length ? Math.min(...values) : 0;
    const max = values.length ? Math.max(...values) : 0;
    const start = samples[0][0];
    const elapsed = samples.at(-1)[0] - start;
    const x = time => 45 + (time - start) / (elapsed || 1) * (width - 60);
    const y = value => height - 28 - (value - min) / (max - min || 1) * (height - 66);
    ctx.font = '12px system-ui';
    ctx.fillStyle = '#e8edf1';
    ctx.fillText(title, 10, 17);
    ctx.fillText(max.toFixed(1), 6, 36);
    ctx.fillText(min.toFixed(1), 6, height - 28);
    ctx.fillText('0 ' + timeUnit, 45, height - 9);
    const endLabel = (timeUnit === 's' ? (elapsed / 1000).toFixed(1) : elapsed) + ' ' + timeUnit;
    ctx.fillText(endLabel, width - ctx.measureText(endLabel).width - 12, height - 9);
    ctx.strokeStyle = '#536571';
    for (const row of samples) {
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
      for (const row of samples) {
        if (!Number.isFinite(row[column])) { started = false; continue; }
        if (started) ctx.lineTo(x(row[0]), y(row[column]));
        else ctx.moveTo(x(row[0]), y(row[column]));
        started = true;
      }
      ctx.stroke();
      if (samples.length === 1 && Number.isFinite(samples[0][column])) {
        ctx.fillRect(x(start) - 2, y(samples[0][column]) - 2, 4, 4);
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
  const balanceWindowSeconds = 180;
  const balanceTrace = [];
  const pitchTrendSamples = [];
  const balanceChecks = {
    pitchErrorDeg: 'pitchWithinLimit',
    pitchRateDegPerSec: 'rateWithinLimit',
    wheelRadPerSec: 'speedWithinLimit'
  };
  function updateBalanceHighlights(status, observing) {
    for (const [id, check] of Object.entries(balanceChecks)) {
      byId(id).closest('div').classList.toggle('balance-correcting',
        observing && Number.isFinite(status[id]) && status[check] === false);
    }
  }
  let breakTrace = false;
  let previousJump;
  function drawBalance() {
    if (!balanceTrace.length) return;
    plot('balancePitch', '俯仰角 (°)　實測：青色　目標：橙色',
      [[1, '#82dfd2'], [2, '#ffb87e']], balanceTrace, 's');
    plot('balanceError', '俯仰偏差 (°)　實測－目標', [[4, '#82dfd2']], balanceTrace, 's');
    plot('balanceAccel', 'Z 軸加速度 (g)', [[3, '#82dfd2']], balanceTrace, 's');
  }

  function trackBalance(status) {
    const stamp = status.stampMs;
    if (balanceTrace.length && stamp < balanceTrace.at(-1)[0]) balanceTrace.length = 0;
    if (previousJump !== undefined && previousJump !== status.lastJumpId) breakTrace = true;
    previousJump = status.lastJumpId;
    if (status.chargeCount || status.jumpCount || !status.robotEnabled || status.seated) {
      breakTrace = true;
      byId('balanceTraceState').textContent = '追蹤暫停，保留上一段曲線';
      return;
    }
    const last = balanceTrace.at(-1);
    if (last && last[0] === stamp) return;
    if (last && (breakTrace || stamp - last[0] > 1000)) balanceTrace.push([stamp, null, null, null, null]);
    breakTrace = false;
    balanceTrace.push([stamp, status.pitchDeg, status.pitchTargetDeg, status.accelZ, status.pitchErrorDeg]);
    while (stamp - balanceTrace[0][0] > balanceWindowSeconds * 1000) balanceTrace.shift();
    byId('balancePlots').hidden = false;
    byId('balanceTraceState').textContent = '最近 ' + balanceWindowSeconds + ' s · 模式 ' + status.balanceMode;
    drawBalance();
  }
  window.addEventListener('resize', () => { draw(); drawBalance(); });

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
      status.pitchErrorDeg = Number.isFinite(status.pitchDeg) && Number.isFinite(status.pitchTargetDeg)
        ? status.pitchDeg - status.pitchTargetDeg : null;
      byId('linkState').textContent = '接收中 · ' + new Date().toLocaleTimeString();
      for (const [key, unit] of Object.entries(units)) {
        byId(key).textContent = Number.isFinite(status[key])
          ? status[key].toFixed(2) + (unit ? ' ' + unit : '') : '—';
      }
      byId('pitchDeg').textContent = status.pitchDeg.toFixed(2) + ' ° ／角度控制量 ' + status.pitchControl.toFixed(2);
      byId('pitchErrorDeg').innerHTML = status.pitchErrorDeg == null
        ? '—' : deltaMarkup(status.pitchErrorDeg) + ' °';
      byId('motor1TargetV').textContent = status.motor1TargetV.toFixed(2) + ' V ／合成平衡控制量 '
        + status.balanceOutput.toFixed(2) + ' ／偏航控制量 ' + status.yawOutput.toFixed(2);
      const observingPitch = status.robotEnabled && !status.seated && !status.standingUp &&
        !status.actionActive && !status.chargeCount && !status.jumpCount && !status.turning &&
        !status.fallDetected && !status.obstacleActive && !status.attitudeProtection && status.driveCentered &&
        status.pitchErrorDeg != null;
      updateBalanceHighlights(status, observingPitch);
      if (!observingPitch) pitchTrendSamples.length = 0;
      else if (!pitchTrendSamples.length || pitchTrendSamples.at(-1)[0] !== status.stampMs) {
        pitchTrendSamples.push([status.stampMs, Math.abs(status.pitchErrorDeg)]);
        while (status.stampMs - pitchTrendSamples[0][0] > 1200) pitchTrendSamples.shift();
      }
      const older = pitchTrendSamples.find(row => status.stampMs - row[0] >= 500);
      const change = older ? Math.abs(status.pitchErrorDeg) - older[1] : 0;
      byId('pitchTrend').textContent = !observingPitch ? '非靜置平衡觀察中'
        : !older ? '累積資料中'
        : change < -0.2 ? '偏差縮小（朝目標）'
        : change > 0.2 ? '偏差擴大（遠離目標）' : '偏差變化不明顯';
      byId('controllerReady').textContent = status.controllerReady ? '已連線' : '未就緒';
      byId('robotEnabled').textContent = status.robotEnabled ? '已啟用' : '未啟用';
      for (const id of ['servo1', 'servo2']) {
        const moving = status[id + 'Moving'];
        const motion = moving == null ? (status.seated ? '讀不到移動回饋' : '—')
          : moving ? '移動中' : '已停止';
        const release = servoReleaseLabels[status[id + 'Release']] ?? '—';
        byId(id).textContent = '目標 ' + (status[id + 'Target'] ?? '—')
          + ' ／ 實測 ' + (status[id + 'Position'] ?? '—') + ' 刻度'
          + ' ／ ' + motion + ' ／ 扭力：' + release;
      }
      byId('postureState').textContent = status.seated ? '坐下模式'
        : status.standingUp ? '起立中' : '—';
      byId('attitudeProtection').textContent = status.attitudeProtection ? '已觸發' : '未觸發';
      renderCombinedStatus(status);
      byId('obstacleState').textContent = status.obstacleActive ? '執行中'
        : status.obstacleArmed ? '已啟用，待觸發' : '未啟用';
      trackBalance(status);
      balanceRows.push(balanceFields.map(key => status[key] ?? '').join(','));
      if (balanceRows.length > 3000) balanceRows.shift();
      byId('downloadBalance').disabled = false;
      byId('driveCentered').textContent = status.driveCentered ? '回中' : '移動';
      byId('actionActive').textContent = status.actionActive ? '執行中' : '待命';
      if (status.lastJumpId && status.lastJumpId !== shownJump && !loadingJump) readJump();
    } catch {
      breakTrace = true;
      pitchTrendSamples.length = 0;
      updateBalanceHighlights({}, false);
      byId('pitchTrend').textContent = '資料中斷';
      byId('balanceTraceState').textContent = '連線中斷，保留上一段曲線';
      byId('linkState').textContent = '資料已過期 · 顯示最後收到的數值';
    } finally {
      setTimeout(poll, 200);
    }
  }
  poll();
</script>
)MONITOR";
