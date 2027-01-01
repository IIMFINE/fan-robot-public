(() => {
  'use strict';

  const $ = (selector) => document.querySelector(selector);
  const $$ = (selector) => [...document.querySelectorAll(selector)];
  const state = { data: null, paused: false, commandMode: 'normal', series: {}, registerMap: [], connectionDraftDirty: false, targetDraftDirty: false };
  const colors = { position: '#61b8ff', speed: '#42d6a7', load: '#f2c05f', current: '#b998ff', temperature: '#ef7070', voltage: '#5fd6d8' };
  const scales = { position: [0, 4095], speed: [-3400, 3400], load: [-1000, 1000], current: [-1000, 1000], temperature: [0, 100], voltage: [0, 20] };

  function escapeHTML(value) {
    return String(value ?? '').replace(/[&<>'"]/g, (char) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', "'": '&#39;', '"': '&quot;' }[char]));
  }

  async function api(path, options = {}) {
    const response = await fetch(path, { headers: { 'Content-Type': 'application/json', ...(options.headers || {}) }, ...options });
    const result = await response.json().catch(() => ({ ok: false, error: `HTTP ${response.status}` }));
    if (!response.ok || result.ok === false) throw new Error(result.error || `HTTP ${response.status}`);
    return result;
  }

  const post = (path, body = {}) => api(path, { method: 'POST', body: JSON.stringify(body) });

  function toast(message, kind = 'success') {
    const node = document.createElement('div');
    node.className = `toast ${kind}`;
    node.textContent = message;
    $('#toastStack').appendChild(node);
    window.setTimeout(() => node.remove(), 3200);
  }

  function setText(id, value) { const node = $(`#${id}`); if (node) node.textContent = value; }
  function value(id) { return Number($(`#${id}`).value); }
  function selectedId() { return state.data?.selected_id || 1; }

  function formatNumber(number, digits = 0) {
    if (number === undefined || number === null || Number.isNaN(Number(number))) return '--';
    return Number(number).toFixed(digits);
  }

  function renderConnection(data) {
    const live = Boolean(data.connected);
    const pill = $('#connectionPill');
    pill.classList.toggle('offline', !live);
    pill.querySelector('.status-dot').classList.toggle('live', live);
    $('#connectionText').textContent = live ? (data.demo ? '演示模式 · 在线' : `${data.port || '串口'} · 在线`) : '未连接';
    $('#busLed').style.background = live ? 'var(--accent)' : 'var(--red)';
    if (state.connectionDraftDirty) return;
    $('#demoInput').checked = data.demo;
    if (data.port) $('#portInput').value = data.port;
    $('#baudInput').value = String(data.baud || 115200);
    $('#parityInput').value = data.parity || 'NONE';
    $('#timeoutInput').value = String(data.timeout_ms || 50);
  }

  function renderServos(data) {
    const rows = data.servos || [];
    setText('servoCount', String(rows.length).padStart(2, '0'));
    setText('selectedServoLabel', `ID ${data.selected_id}`);
    setText('feedbackId', `ID ${data.selected_id}`);
    const body = $('#servoTableBody');
    $('#servoEmpty').style.display = rows.length ? 'none' : 'block';
    body.innerHTML = rows.map((servo) => `<tr data-servo-id="${servo.id}" class="${servo.id === data.selected_id ? 'selected' : ''}"><td>${servo.id}</td><td>${escapeHTML(servo.model)}</td><td><span class="online-tag">● 在线</span></td></tr>`).join('');
    $$('#servoTableBody tr').forEach((row) => row.addEventListener('click', async () => {
      try {
        state.data = await post('/api/action', { action: 'select', id: Number(row.dataset.servoId) });
        state.targetDraftDirty = false;
        renderAll(state.data);
      } catch (error) { toast(error.message, 'error'); }
    }));
    const registerId = $('#registerId');
    const ids = rows.length ? rows.map((servo) => servo.id) : [data.selected_id || 1];
    registerId.innerHTML = ids.map((id) => `<option value="${id}">ID ${id}</option>`).join('');
  }

  function renderFeedback(data) {
    const feedback = data.feedback || {};
    setText('voltageValue', formatNumber(feedback.voltage, 1));
    setText('loadValue', formatNumber(feedback.load));
    setText('speedValue', formatNumber(feedback.speed));
    setText('temperatureValue', formatNumber(feedback.temperature));
    setText('positionValue', formatNumber(feedback.position));
    setText('targetValue', formatNumber(feedback.target));
    setText('statusValue', feedback.status === 'moving' ? 'MOVING' : feedback.status === 'error' ? 'ERROR' : 'READY');
    $('#feedbackDot').classList.toggle('live', feedback.status !== 'error');
    const torque = $('#torqueOutput');
    if (document.activeElement !== torque) torque.checked = Boolean(feedback.torque);
    if (!state.targetDraftDirty && document.activeElement !== $('#targetInput')) $('#targetInput').value = String(feedback.target ?? feedback.position ?? 2048);
    $('#chartEmpty').classList.toggle('hidden', (data.telemetry || []).length > 0);
    setText('analysisRows', (data.telemetry || []).length);
    setText('analysisStatus', data.connected ? (data.demo ? 'DEMO' : 'LIVE') : 'OFFLINE');
    setText('autoState', data.auto_test?.running ? 'RUNNING' : 'IDLE');
  }

  function renderLogs(data) {
    const logs = data.logs || [];
    setText('eventCount', `${logs.length} events`);
    const list = $('#eventList');
    list.innerHTML = logs.length ? logs.slice(0, 80).map((log) => `<div class="event-item"><span class="event-time">${escapeHTML(log.time)}</span><span class="event-level ${escapeHTML(log.level)}">${escapeHTML(log.level.toUpperCase())}</span><span>${escapeHTML(log.message)}</span></div>`).join('') : '<div class="empty-state">暂无事件</div>';
  }

  function renderAll(data) {
    state.data = data;
    renderConnection(data); renderServos(data); renderFeedback(data); renderLogs(data); drawChart(data.telemetry || []);
  }

  function getCanvasContext() {
    const canvas = $('#telemetryChart');
    const rect = canvas.getBoundingClientRect();
    const ratio = window.devicePixelRatio || 1;
    const width = Math.max(320, rect.width); const height = Math.max(220, rect.height);
    if (canvas.width !== width * ratio || canvas.height !== height * ratio) { canvas.width = width * ratio; canvas.height = height * ratio; }
    const ctx = canvas.getContext('2d'); ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    return { ctx, width, height };
  }

  function drawChart(samples) {
    const { ctx, width, height } = getCanvasContext();
    ctx.clearRect(0, 0, width, height);
    const pad = { top: 18, right: 18, bottom: 24, left: 18 }; const plotWidth = width - pad.left - pad.right; const plotHeight = height - pad.top - pad.bottom;
    ctx.strokeStyle = 'rgba(105,137,151,.16)'; ctx.lineWidth = 1;
    for (let row = 0; row <= 5; row += 1) { const y = pad.top + (plotHeight * row / 5) + .5; ctx.beginPath(); ctx.moveTo(pad.left, y); ctx.lineTo(width - pad.right, y); ctx.stroke(); }
    for (let col = 0; col <= 6; col += 1) { const x = pad.left + (plotWidth * col / 6) + .5; ctx.beginPath(); ctx.moveTo(x, pad.top); ctx.lineTo(x, height - pad.bottom); ctx.stroke(); }
    if (!samples.length) return;
    const maxSamples = 220; const visible = samples.slice(-maxSamples); const selected = $$('#chartOptions input:checked').map((input) => input.dataset.series);
    selected.forEach((series) => {
      const [min, max] = scales[series] || [0, 1];
      ctx.strokeStyle = colors[series]; ctx.lineWidth = 1.6; ctx.beginPath();
      visible.forEach((sample, index) => {
        const raw = Number(sample[series] ?? 0); const normalized = Math.max(0, Math.min(1, (raw - min) / (max - min))); const x = pad.left + (visible.length <= 1 ? plotWidth / 2 : plotWidth * index / (visible.length - 1)); const y = pad.top + plotHeight * (1 - normalized);
        if (index === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
      });
      ctx.stroke();
    });
  }

  function renderRegisterMap() {
    const body = $('#registerTableBody');
    body.innerHTML = state.registerMap.map((item) => `<tr><td>${item.address}</td><td>${escapeHTML(item.name)}</td><td>${item.length}</td><td class="${item.access.includes('W') ? 'register-write-tag' : 'register-read'}">${item.access}</td><td>${escapeHTML(item.unit)}</td><td><button class="button button-quiet register-load" data-address="${item.address}" data-length="${item.length}" type="button">载入</button></td></tr>`).join('');
    $$('.register-load').forEach((button) => button.addEventListener('click', () => { $('#registerAddress').value = button.dataset.address; $('#registerLength').value = button.dataset.length; }));
  }

  async function refresh() {
    if (state.paused) return;
    try { renderAll(await api('/api/state')); } catch (error) { toast(error.message, 'error'); }
  }

  function commandPayload(action) {
    return { action, id: selectedId(), position: value('targetInput'), speed: value('speedInput'), acceleration: value('accelerationInput') };
  }

  async function runCommand(action) {
    $('#commandState').textContent = 'SENDING';
    try { renderAll(await post('/api/action', commandPayload(action))); toast('目标已发送'); } catch (error) { toast(error.message, 'error'); } finally { $('#commandState').textContent = 'READY'; }
  }

  function downloadCSV() {
    const samples = state.data?.telemetry || [];
    if (!samples.length) { toast('当前没有可导出的采样记录', 'warning'); return; }
    const fields = ['t', 'id', 'position', 'speed', 'load', 'current', 'temperature', 'voltage'];
    const csv = [fields.join(','), ...samples.map((sample) => fields.map((field) => sample[field] ?? '').join(','))].join('\n');
    const blob = new Blob([`\ufeff${csv}`], { type: 'text/csv;charset=utf-8' }); const link = document.createElement('a'); link.href = URL.createObjectURL(blob); link.download = `sts3215-id${selectedId()}-${Date.now()}.csv`; link.click(); URL.revokeObjectURL(link.href); toast('CSV 已导出');
  }

  function setupTabs() { $$('.mode-tab').forEach((button) => button.addEventListener('click', () => { $$('.mode-tab').forEach((item) => item.classList.toggle('active', item === button)); $$('.tab-content').forEach((section) => section.classList.toggle('active', section.id === `${button.dataset.tab}Tab`)); if (button.dataset.tab === 'debug') drawChart(state.data?.telemetry || []); })); }

  function setupEvents() {
    $('#connectForm').addEventListener('input', () => { state.connectionDraftDirty = true; });
    $('#connectForm').addEventListener('change', () => { state.connectionDraftDirty = true; });
    $('#connectForm').addEventListener('submit', async (event) => {
      event.preventDefault();
      try {
        const data = await post('/api/connect', { port: $('#portInput').value.trim(), baud: value('baudInput'), parity: $('#parityInput').value, timeout_ms: value('timeoutInput'), demo: $('#demoInput').checked });
        state.connectionDraftDirty = false;
        state.targetDraftDirty = false;
        renderAll(data);
        toast($('#demoInput').checked ? '已进入演示模式' : '串口已打开');
      } catch (error) { toast(error.message, 'error'); }
    });
    $('#disconnectButton').addEventListener('click', async () => {
      try {
        const data = await post('/api/disconnect');
        state.connectionDraftDirty = false;
        state.targetDraftDirty = false;
        renderAll(data);
        toast('串口已关闭', 'warning');
      } catch (error) { toast(error.message, 'error'); }
    });
    $('#scanButton').addEventListener('click', async () => { const button = $('#scanButton'); button.disabled = true; button.textContent = '搜索中…'; try { renderAll(await post('/api/scan', { start: value('scanStart'), end: value('scanEnd') })); toast('搜索完成'); } catch (error) { toast(error.message, 'error'); } finally { button.disabled = false; button.innerHTML = '<svg viewBox="0 0 24 24" aria-hidden="true"><path d="m21 21-4.35-4.35m2.1-5.4a7.5 7.5 0 1 1-15 0 7.5 7.5 0 0 1 15 0Z"/></svg>搜索设备'; } });
    $$('.segment').forEach((segment) => segment.addEventListener('click', () => { $$('.segment').forEach((item) => item.classList.toggle('active', item === segment)); state.commandMode = segment.dataset.commandMode; }));
    $('#executeButton').addEventListener('click', () => runCommand(state.commandMode === 'sync' ? 'sync_move' : state.commandMode === 'async' ? 'async_move' : 'move'));
    $('#targetInput').addEventListener('input', () => { state.targetDraftDirty = true; });
    $('#targetInput').addEventListener('change', () => { state.targetDraftDirty = true; });
    $('#setButton').addEventListener('click', () => { if (state.data?.feedback) { state.targetDraftDirty = true; $('#targetInput').value = state.data.feedback.position; toast(`目标已设置为当前位置 ${state.data.feedback.position}`); } });
    $('#torqueOutput').addEventListener('change', async () => { try { renderAll(await post('/api/action', { action: 'torque', id: selectedId(), enabled: $('#torqueOutput').checked })); toast($('#torqueOutput').checked ? '扭矩已开启' : '扭矩已关闭', $('#torqueOutput').checked ? 'success' : 'warning'); } catch (error) { toast(error.message, 'error'); } });
    $('#pauseButton').addEventListener('click', () => { state.paused = !state.paused; $('#pauseButton').textContent = state.paused ? '继续采样' : '暂停采样'; toast(state.paused ? '采样已暂停' : '采样已继续', 'warning'); });
    $('#clearChartButton').addEventListener('click', () => { if (state.data) { state.data.telemetry = []; drawChart([]); $('#chartEmpty').classList.remove('hidden'); setText('analysisRows', 0); toast('曲线已清除', 'warning'); } });
    $$('#chartOptions input').forEach((input) => input.addEventListener('change', () => drawChart(state.data?.telemetry || [])));
    $('#autoRunButton').addEventListener('click', async () => { try { renderAll(await post('/api/auto-test', { id: selectedId(), start: value('autoStart'), end: value('autoEnd'), step: value('autoStep'), delay_ms: value('autoDelay'), speed: value('speedInput'), acceleration: value('accelerationInput') })); toast('自动测试已开始'); } catch (error) { toast(error.message, 'error'); } });
    $('#autoStopButton').addEventListener('click', async () => { try { renderAll(await post('/api/auto-test/stop')); toast('自动测试已停止', 'warning'); } catch (error) { toast(error.message, 'error'); } });
    $('#exportButton').addEventListener('click', downloadCSV);
    $('#clearLogsButton').addEventListener('click', async () => { try { await post('/api/logs/clear'); await refresh(); toast('日志已清空', 'warning'); } catch (error) { toast(error.message, 'error'); } });
    $('#registerReadButton').addEventListener('click', async () => { try { const result = await post('/api/register', { operation: 'read', id: Number($('#registerId').value), address: value('registerAddress'), length: value('registerLength') }); $('#registerResult').textContent = `读取 ${$('#registerAddress').value} · [${result.values.join(', ')}]`; } catch (error) { toast(error.message, 'error'); } });
    $('#registerWriteButton').addEventListener('click', async () => { try { const values = $('#registerValue').value.split(',').map((item) => Number(item.trim())).filter((item) => !Number.isNaN(item)); const result = await post('/api/register', { operation: 'write', id: Number($('#registerId').value), address: value('registerAddress'), values }); $('#registerResult').textContent = `写入 ${$('#registerAddress').value} · [${result.values.join(', ')}]`; toast('寄存器已写入'); } catch (error) { toast(error.message, 'error'); } });
    $('#pwmInput').addEventListener('input', () => { const pwm = value('pwmInput'); setText('pwmValue', pwm); const fill = $('#pwmGaugeFill'); fill.style.width = `${Math.abs(pwm) / 2}%`; fill.style.left = pwm < 0 ? `${50 + pwm / 2}%` : '50%'; $('.gauge-center').textContent = pwm; });
    $('#pwmSendButton').addEventListener('click', async () => { try { renderAll(await post('/api/action', { action: 'pwm', id: selectedId(), pwm: value('pwmInput') })); toast('PWM 已发送'); } catch (error) { toast(error.message, 'error'); } });
    $('#pwmStopButton').addEventListener('click', async () => { $('#pwmInput').value = 0; $('#pwmInput').dispatchEvent(new Event('input')); try { renderAll(await post('/api/action', { action: 'pwm', id: selectedId(), pwm: 0 })); toast('PWM 已归零', 'warning'); } catch (error) { toast(error.message, 'error'); } });
    $('#firmwareFile').addEventListener('change', () => { setText('firmwareName', $('#firmwareFile').files[0]?.name || '未选择文件'); });
    $('#upgradeButton').addEventListener('click', async () => {
      const file = $('#firmwareFile').files[0];
      if (!file) { toast('请先选择固件文件', 'warning'); return; }
      try {
        const bytes = await file.arrayBuffer();
        const digest = [...new Uint8Array(await crypto.subtle.digest('SHA-256', bytes))].map((byte) => byte.toString(16).padStart(2, '0')).join('');
        const result = await post('/api/firmware/preflight', { id: selectedId(), name: file.name, size: file.size, sha256: digest });
        toast(result.message, 'warning');
      } catch (error) { toast(error.message, 'error'); }
    });
    $('#helpButton').addEventListener('click', () => toast('先打开串口，再搜索设备；演示模式可直接体验界面。'));
    $('#themeButton').addEventListener('click', () => { document.body.classList.toggle('light'); localStorage.setItem('feetech-theme', document.body.classList.contains('light') ? 'light' : 'dark'); drawChart(state.data?.telemetry || []); });
    window.addEventListener('resize', () => drawChart(state.data?.telemetry || []));
  }

  async function init() {
    if (localStorage.getItem('feetech-theme') === 'light') document.body.classList.add('light');
    setupTabs(); setupEvents();
    try { const [data, registerMap] = await Promise.all([api('/api/state'), api('/api/register-map')]); state.registerMap = registerMap.registers || []; renderRegisterMap(); renderAll(data); } catch (error) { toast(error.message, 'error'); }
    window.setInterval(refresh, 250);
  }

  init();
})();
