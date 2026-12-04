(() => {
  'use strict';
  const $ = (id) => document.getElementById(id);
  const fmt = (v, d = 2) => (typeof v === 'number' && isFinite(v)) ? v.toFixed(d) : '--';
  const isNum = (v) => typeof v === 'number' && isFinite(v);
  const pad = (n, w = 2) => String(n).padStart(w, '0');
  const hms = (t) => { const d = new Date(t); return `${pad(d.getHours())}:${pad(d.getMinutes())}:${pad(d.getSeconds())}`; };
  const ymd = (t) => { const d = new Date(t); return `${d.getFullYear()}-${pad(d.getMonth() + 1)}-${pad(d.getDate())}`; };
  const stamp = () => { const d = new Date(); return `${d.getFullYear()}${pad(d.getMonth() + 1)}${pad(d.getDate())}_${pad(d.getHours())}${pad(d.getMinutes())}${pad(d.getSeconds())}`; };
  const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));
  const AXES = ['roll', 'pitch', 'yaw'];
  const SPARK_N = 120;            // số mẫu vẽ trên thẻ nhỏ
  const HIST_MAX = 4000;          // số mẫu giữ lại cho biểu đồ phóng to (~33 phút ở chu kỳ 0.5 s)

  let ws = null, seq = 0, paused = false, relMode = true, calibBusy = false, params = {};
  const pidAxes = { ROLL: 0, PITCH: 0, YAW: 0 };
  const pending = new Map();      // id -> {label, t0}
  const hist = {};                // key -> mảng [thời điểm ms, giá trị]
  const csvRows = [];
  const trail = [];               // quỹ đạo mặt đất

  function download(name, text, type) {
    const a = document.createElement('a');
    a.href = URL.createObjectURL(new Blob(['﻿' + text], { type }));
    a.download = name; document.body.appendChild(a); a.click(); a.remove();
    setTimeout(() => URL.revokeObjectURL(a.href), 1000);
  }

  // =====================================================================
  //  NHẬT KÝ THAO TÁC & LỆNH  (Lệnh gửi · Kết quả · Thao tác · Hệ thống)
  // =====================================================================
  const LOG_MAX = 5000, LOG_VIEW = 500, LS_KEY = 'gs_log_v1';
  const CAT = { cmd: 'LỆNH', res: 'KẾT QUẢ', ui: 'THAO TÁC', sys: 'HỆ THỐNG' };
  const CAT_FILE = { all: 'tat-ca', cmd: 'lenh-gui', res: 'ket-qua', ui: 'thao-tac', sys: 'he-thong' };
  const CAT_NAME = { all: 'Tất cả', cmd: 'Lệnh gửi', res: 'Kết quả', ui: 'Thao tác', sys: 'Hệ thống' };
  const LEVEL_NAME = { info: 'Thông tin', ok: 'Thành công', warn: 'Cảnh báo', error: 'Lỗi', cmd: 'Lệnh' };
  let logs = [], logCat = 'all', saveT = null;
  try { const raw = localStorage.getItem(LS_KEY); if (raw) logs = JSON.parse(raw).filter((e) => e && e.cat && e.t); } catch (e) { logs = []; }
  const seenEids = new Set(logs.filter((e) => e.eid).map((e) => e.eid));

  function saveNow() {
    clearTimeout(saveT); saveT = null;
    try { localStorage.setItem(LS_KEY, JSON.stringify(logs)); }
    catch (e) { try { logs = logs.slice(-1000); localStorage.setItem(LS_KEY, JSON.stringify(logs)); } catch (e2) { /* bộ nhớ trình duyệt không dùng được */ } }
  }
  function saveLogs() { clearTimeout(saveT); saveT = setTimeout(saveNow, 400); }
  window.addEventListener('pagehide', saveNow);
  function logRow(e) {
    const li = document.createElement('li');
    li.innerHTML = `<span class="ts" title="${ymd(e.t)}">${hms(e.t)}</span><span class="ltag ${e.cat}">${CAT[e.cat]}</span><span class="msg ${e.level}">${esc(e.text)}</span>`;
    return li;
  }
  function updateLogCounts() {
    const n = { all: logs.length, cmd: 0, res: 0, ui: 0, sys: 0 };
    logs.forEach((e) => { n[e.cat]++; });
    Object.keys(n).forEach((k) => { $('n-' + k).textContent = n[k]; });
    $('log-count').textContent = n[logCat] + ' dòng';
  }
  function renderLog() {
    const ul = $('log'); ul.innerHTML = '';
    const rows = logCat === 'all' ? logs : logs.filter((e) => e.cat === logCat);
    const frag = document.createDocumentFragment();
    for (let i = rows.length - 1; i >= Math.max(0, rows.length - LOG_VIEW); i--) frag.appendChild(logRow(rows[i]));
    ul.appendChild(frag);
    if (!rows.length) ul.innerHTML = '<li class="empty">Chưa có dòng nào.</li>';
    updateLogCounts();
  }
  function log(cat, text, level = 'info', extra) {
    const e = Object.assign({ t: Date.now(), cat, level, text }, extra || {});
    if (logs.length && e.t < logs[logs.length - 1].t) {        // sự kiện cũ hơn (vd. từ máy chủ khi vừa kết nối): chèn đúng thứ tự
      let i = logs.length; while (i > 0 && logs[i - 1].t > e.t) i--;
      logs.splice(i, 0, e);
      if (logs.length > LOG_MAX) logs.splice(0, logs.length - LOG_MAX);
      renderLog(); saveLogs(); return;
    }
    logs.push(e);
    if (logs.length > LOG_MAX) logs.splice(0, logs.length - LOG_MAX);
    if (logCat === 'all' || logCat === cat) {
      const ul = $('log'); const em = ul.querySelector('.empty'); if (em) em.remove();
      ul.prepend(logRow(e));
      while (ul.children.length > LOG_VIEW) ul.lastChild.remove();
    }
    updateLogCounts(); saveLogs();
  }
  function sysEvent(ev) {        // sự kiện từ trạm mặt đất / vệ tinh
    if (ev.eid) { if (seenEids.has(ev.eid)) return; seenEids.add(ev.eid); }
    const t = ev.t ? Date.parse(ev.t) : Date.now();
    log('sys', ev.text, ev.level || 'info', { t: isFinite(t) ? t : Date.now(), eid: ev.eid });
  }
  function logRowsForExport() {
    return logCat === 'all' ? logs : logs.filter((e) => e.cat === logCat);
  }
  function exportLogCSV() {
    const rows = logRowsForExport();
    if (!rows.length) return toast('Không có dòng nào để xuất', 'err');
    const q = (v) => '"' + String(v ?? '').replace(/"/g, '""') + '"';
    const lines = [['Ngày', 'Giờ', 'Loại', 'Mức', 'Nội dung', 'Độ trễ (ms)'].map(q).join(',')]
      .concat(rows.map((e) => [ymd(e.t), hms(e.t), CAT[e.cat], LEVEL_NAME[e.level] || e.level, e.text, e.ms ?? ''].map(q).join(',')));
    const name = `nhatky_${CAT_FILE[logCat]}_${stamp()}.csv`;
    download(name, lines.join('\r\n'), 'text/csv;charset=utf-8');
    log('ui', `Xuất CSV nhật ký “${CAT_NAME[logCat]}” (${rows.length} dòng) → ${name}`);
  }
  function exportLogTXT() {
    const rows = logRowsForExport();
    if (!rows.length) return toast('Không có dòng nào để xuất', 'err');
    const lines = rows.map((e) => `${ymd(e.t)} ${hms(e.t)}  [${CAT[e.cat]}]  ${e.text}`);
    const name = `nhatky_${CAT_FILE[logCat]}_${stamp()}.txt`;
    download(name, lines.join('\r\n'), 'text/plain;charset=utf-8');
    log('ui', `Xuất .txt nhật ký “${CAT_NAME[logCat]}” (${rows.length} dòng) → ${name}`);
  }
  function clearLog() {
    const n = logRowsForExport().length;
    if (!n) return toast('Mục này đang trống', 'err');
    if (!confirm(`Xóa ${n} dòng nhật ký mục “${CAT_NAME[logCat]}”? Nên xuất CSV trước nếu cần lưu lại.`)) return;
    logs = logCat === 'all' ? [] : logs.filter((e) => e.cat !== logCat);
    renderLog(); saveLogs();
    log('ui', `Đã xóa ${n} dòng nhật ký mục “${CAT_NAME[logCat]}”`, 'warn');
  }
  renderLog();

  // =====================================================================
  //  Thẻ telemetry
  // =====================================================================
  const CARDS = [
    { k: 'temp', label: 'Nhiệt độ môi trường', unit: '°C', d: 2, th: 'temp_high' },
    { k: 'pressure', label: 'Áp suất', unit: 'hPa', d: 2 },
    { k: 'altitude', label: 'Độ cao tương đối', unit: 'm', d: 1 },
    { k: 'voltage', label: 'Điện áp', unit: 'V', d: 2, th: 'voltage_low' },
    { k: 'battery', label: 'Năng lượng pin', unit: '%', d: 2, bar: true, th: 'battery_low' },
    { k: 'gps_lat', label: 'Vĩ độ', unit: '°', d: 4, nospark: true },
    { k: 'gps_lon', label: 'Kinh độ', unit: '°', d: 4, nospark: true },
  ];
  const CARD = Object.fromEntries(CARDS.map((c) => [c.k, c]));
  const warnRules = {
    battery: (v, p) => isNum(v) && v < p.battery_low,
    temp: (v, p) => isNum(v) && v > p.temp_high,
    voltage: (v, p) => isNum(v) && v < p.voltage_low,
  };

  CARDS.forEach((c) => {
    const el = document.createElement('div');
    el.className = 'card';
    el.id = 'card-' + c.k;
    el.dataset.act = 'zoom'; el.dataset.k = c.k;
    el.tabIndex = 0; el.setAttribute('role', 'button');
    el.title = 'Bấm để phóng to biểu đồ ' + c.label;
    el.innerHTML = `<h3><span>${c.label}</span><span class="ic"><span class="tr" id="tr-${c.k}"></span><span class="zi">⤢</span></span></h3>
    <div class="v"><span id="v-${c.k}">--</span><small>${c.unit}</small></div>` +
      (c.bar ? `<div class="bar"><div id="bar-${c.k}"></div></div>` : '') +
      (c.nospark ? '' : `<canvas id="sp-${c.k}" width="130" height="28"></canvas><div class="mm" id="mm-${c.k}"></div>`);
    $('cards').appendChild(el);
    hist[c.k] = [];
  });

  function spark(k) {
    const cv = $('sp-' + k); if (!cv) return;
    const a = hist[k].slice(-SPARK_N), ctx = cv.getContext('2d'), W = cv.width, H = cv.height;
    ctx.clearRect(0, 0, W, H);
    const m = $('mm-' + k);
    if (!a.length) { if (m) m.textContent = ''; return; }
    let mn = Infinity, mx = -Infinity;
    a.forEach(([, v]) => { if (v < mn) mn = v; if (v > mx) mx = v; });
    if (m) m.textContent = `min ${mn.toFixed(2)} · max ${mx.toFixed(2)}`;
    if (a.length < 2) return;
    if (mx - mn < 1e-9) { mn -= 0.5; mx += 0.5; }
    ctx.strokeStyle = '#58a6ff'; ctx.lineWidth = 1.5; ctx.beginPath();
    const off = SPARK_N - a.length;
    a.forEach(([, v], i) => {
      const x = ((i + off) / (SPARK_N - 1)) * W, y = H - 2 - ((v - mn) / (mx - mn)) * (H - 4);
      i ? ctx.lineTo(x, y) : ctx.moveTo(x, y);
    });
    ctx.stroke();
  }

  // =====================================================================
  //  Biểu đồ phóng to
  // =====================================================================
  let zoomK = null, zoomSec = 300, zoomHover = null, zoomPts = [], zoomRaf = 0;
  const zoomGeo = { L: 62, R: 16, T: 14, B: 28 };

  function openZoom(k) {
    const c = CARD[k]; if (!c) return;
    zoomK = k; zoomHover = null;
    $('zoom-title').textContent = `${c.label} (${c.unit})`;
    $('zoom').hidden = false;
    document.body.classList.add('noscroll');
    log('ui', 'Phóng to telemetry: ' + c.label);
    drawZoom();
    $('zoom').querySelector('[data-act=zclose]').focus();
  }
  function closeZoom() {
    if (!zoomK) return;
    log('ui', 'Đóng phóng to: ' + CARD[zoomK].label);
    const k = zoomK; zoomK = null;
    $('zoom').hidden = true; $('zoom-tip').hidden = true;
    document.body.classList.remove('noscroll');
    const card = $('card-' + k); if (card) card.focus();
  }
  const requestZoom = () => { if (zoomK && !zoomRaf) zoomRaf = requestAnimationFrame(() => { zoomRaf = 0; drawZoom(); }); };

  function niceStep(range, n) {
    const raw = range / n, p = Math.pow(10, Math.floor(Math.log10(raw))), f = raw / p;
    return (f < 1.5 ? 1 : f < 3 ? 2 : f < 7 ? 5 : 10) * p;
  }

  function drawZoom() {
    if (!zoomK) return;
    const c = CARD[zoomK], cv = $('zoom-cv'), dpr = window.devicePixelRatio || 1;
    const W = cv.clientWidth, H = cv.clientHeight;
    if (cv.width !== Math.round(W * dpr) || cv.height !== Math.round(H * dpr)) { cv.width = Math.round(W * dpr); cv.height = Math.round(H * dpr); }
    const ctx = cv.getContext('2d'); ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.fillStyle = '#0d1117'; ctx.fillRect(0, 0, W, H);
    const { L, R, T, B } = zoomGeo, pw = W - L - R, ph = H - T - B;

    const all = hist[zoomK];
    const tEnd = paused && all.length ? all[all.length - 1][0] : Date.now();
    // khung thời gian = khoảng đã chọn, nhưng co lại vừa dữ liệu khi lịch sử còn ngắn hơn
    const have = all.length ? tEnd - all[0][0] : 0;
    const span = Math.max(10000, zoomSec ? Math.min(zoomSec * 1000, have) : have);
    const pts = all.filter(([t]) => t >= tEnd - span && t <= tEnd);
    zoomPts = pts;

    // thống kê
    const st = $('zoom-stats');
    if (!pts.length) {
      st.innerHTML = '';
      ctx.fillStyle = '#8b949e'; ctx.font = '14px Segoe UI, sans-serif'; ctx.textAlign = 'center';
      ctx.fillText('Chưa có dữ liệu trong khoảng thời gian này', W / 2, H / 2);
      return;
    }
    let mn = Infinity, mx = -Infinity, sum = 0;
    pts.forEach(([, v]) => { if (v < mn) mn = v; if (v > mx) mx = v; sum += v; });
    const cur = pts[pts.length - 1][1];
    st.innerHTML = [['Hiện tại', cur], ['Nhỏ nhất', mn], ['Lớn nhất', mx], ['Trung bình', sum / pts.length]]
      .map(([n, v]) => `<div><span>${n}</span><b>${fmt(v, c.d)}</b><small>${c.unit}</small></div>`).join('') +
      `<div><span>Số mẫu</span><b>${pts.length}</b></div>`;

    // trục Y
    let lo = mn, hi = mx;
    if (hi - lo < Math.pow(10, -c.d) * 4) { const m = (hi + lo) / 2, h = Math.max(Math.abs(m) * 0.001, Math.pow(10, -c.d) * 2); lo = m - h; hi = m + h; }
    const padY = (hi - lo) * 0.08; lo -= padY; hi += padY;
    const X = (t) => L + ((t - (tEnd - span)) / span) * pw;
    const Y = (v) => T + ph - ((v - lo) / (hi - lo)) * ph;

    ctx.font = '11px Consolas, monospace'; ctx.lineWidth = 1;
    const ys = niceStep(hi - lo, 5), yd = Math.max(0, Math.min(6, -Math.floor(Math.log10(ys)) + (ys / Math.pow(10, Math.floor(Math.log10(ys))) === 2.5 ? 1 : 0)));
    ctx.textAlign = 'right'; ctx.textBaseline = 'middle';
    for (let v = Math.ceil(lo / ys) * ys; v <= hi; v += ys) {
      const y = Math.round(Y(v)) + 0.5;
      ctx.strokeStyle = '#21262d'; ctx.beginPath(); ctx.moveTo(L, y); ctx.lineTo(W - R, y); ctx.stroke();
      ctx.fillStyle = '#8b949e'; ctx.fillText(v.toFixed(yd), L - 6, y);
    }
    // trục X (giờ:phút:giây)
    const steps = [1, 2, 5, 10, 15, 30, 60, 120, 300, 600, 900, 1800, 3600].map((s) => s * 1000);
    const xs = steps.find((s) => span / s <= Math.max(3, Math.floor(pw / 90))) || 3600000;
    ctx.textAlign = 'center'; ctx.textBaseline = 'top';
    for (let t = Math.ceil((tEnd - span) / xs) * xs; t <= tEnd; t += xs) {
      const x = Math.round(X(t)) + 0.5;
      ctx.strokeStyle = '#21262d'; ctx.beginPath(); ctx.moveTo(x, T); ctx.lineTo(x, T + ph); ctx.stroke();
      ctx.fillStyle = '#8b949e'; ctx.fillText(hms(t), x, T + ph + 6);
    }
    ctx.strokeStyle = '#30363d'; ctx.strokeRect(L + 0.5, T + 0.5, pw, ph);

    // ngưỡng cảnh báo
    if (c.th && isNum(params[c.th]) && params[c.th] >= lo && params[c.th] <= hi) {
      const y = Math.round(Y(params[c.th])) + 0.5;
      ctx.save(); ctx.setLineDash([5, 4]); ctx.strokeStyle = '#da3633';
      ctx.beginPath(); ctx.moveTo(L, y); ctx.lineTo(W - R, y); ctx.stroke(); ctx.restore();
      ctx.fillStyle = '#ff7b72'; ctx.textAlign = 'right'; ctx.textBaseline = 'bottom';
      ctx.fillText('ngưỡng ' + params[c.th] + ' ' + c.unit, W - R - 4, y - 2);
    }

    // đường dữ liệu (ngắt nét khi mất dữ liệu)
    const gap = Math.max(3000, (params.tick || 0.5) * 1000 * 6);
    ctx.save(); ctx.beginPath(); ctx.rect(L, T, pw, ph); ctx.clip();
    const grad = ctx.createLinearGradient(0, T, 0, T + ph);
    grad.addColorStop(0, 'rgba(88,166,255,.28)'); grad.addColorStop(1, 'rgba(88,166,255,0)');
    let seg = [];
    const flush = () => {
      if (!seg.length) return;
      ctx.beginPath(); seg.forEach(([t, v], i) => (i ? ctx.lineTo(X(t), Y(v)) : ctx.moveTo(X(t), Y(v))));
      ctx.strokeStyle = '#58a6ff'; ctx.lineWidth = 1.8; ctx.stroke();
      ctx.lineTo(X(seg[seg.length - 1][0]), T + ph); ctx.lineTo(X(seg[0][0]), T + ph); ctx.closePath();
      ctx.fillStyle = grad; ctx.fill();
      if (seg.length === 1) { ctx.fillStyle = '#58a6ff'; ctx.beginPath(); ctx.arc(X(seg[0][0]), Y(seg[0][1]), 2.5, 0, 7); ctx.fill(); }
      seg = [];
    };
    pts.forEach((p, i) => { if (i && p[0] - pts[i - 1][0] > gap) flush(); seg.push(p); });
    flush();
    const last = pts[pts.length - 1];
    ctx.fillStyle = '#ffd33d'; ctx.beginPath(); ctx.arc(X(last[0]), Y(last[1]), 4, 0, 7); ctx.fill();
    ctx.restore();

    // con trỏ chuột
    const tip = $('zoom-tip');
    if (zoomHover !== null && zoomHover >= L && zoomHover <= W - R) {
      const tm = (tEnd - span) + ((zoomHover - L) / pw) * span;
      let best = pts[0];
      for (const p of pts) if (Math.abs(p[0] - tm) < Math.abs(best[0] - tm)) best = p;
      const x = X(best[0]), y = Y(best[1]);
      ctx.strokeStyle = 'rgba(201,209,217,.45)'; ctx.setLineDash([3, 3]);
      ctx.beginPath(); ctx.moveTo(x, T); ctx.lineTo(x, T + ph); ctx.stroke(); ctx.setLineDash([]);
      ctx.fillStyle = '#fff'; ctx.beginPath(); ctx.arc(x, y, 4, 0, 7); ctx.fill();
      tip.innerHTML = `<b>${fmt(best[1], c.d)} ${c.unit}</b><br>${hms(best[0])}`;
      tip.hidden = false;
      const tw = tip.offsetWidth;
      tip.style.left = (x + 12 + tw > W ? x - 12 - tw : x + 12) + 'px';
      tip.style.top = Math.max(0, Math.min(H - tip.offsetHeight, y - 20)) + 'px';
    } else tip.hidden = true;
  }
  $('zoom-cv').addEventListener('mousemove', (e) => { zoomHover = e.offsetX; requestZoom(); });
  $('zoom-cv').addEventListener('mouseleave', () => { zoomHover = null; requestZoom(); });
  $('zoom').addEventListener('click', (e) => { if (e.target === $('zoom')) closeZoom(); });
  window.addEventListener('resize', requestZoom);

  // =====================================================================
  //  Bản đồ quỹ đạo
  // =====================================================================
  function drawMap() {
    const cv = $('map'), ctx = cv.getContext('2d'), W = cv.width, H = cv.height;
    const X = (lon) => ((lon + 180) / 360) * W, Y = (lat) => ((90 - lat) / 180) * H;
    ctx.clearRect(0, 0, W, H);
    ctx.strokeStyle = '#17324f'; ctx.fillStyle = '#4d6a8a'; ctx.font = '10px sans-serif'; ctx.lineWidth = 1;
    for (let lon = -180; lon <= 180; lon += 30) { ctx.beginPath(); ctx.moveTo(X(lon), 0); ctx.lineTo(X(lon), H); ctx.stroke(); ctx.fillText(lon + '°', X(lon) + 2, H - 3); }
    for (let lat = -90; lat <= 90; lat += 30) { ctx.beginPath(); ctx.moveTo(0, Y(lat)); ctx.lineTo(W, Y(lat)); ctx.stroke(); ctx.fillText(lat + '°', 2, Y(lat) - 2); }
    ctx.strokeStyle = '#2f81f7'; ctx.lineWidth = 1.5; ctx.beginPath();
    trail.forEach((p, i) => {
      const x = X(p[1]), y = Y(p[0]);
      if (i === 0 || Math.abs(p[1] - trail[i - 1][1]) > 180) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    });
    ctx.stroke();
    if (trail.length) {
      const p = trail[trail.length - 1];
      ctx.fillStyle = '#ffd33d'; ctx.beginPath(); ctx.arc(X(p[1]), Y(p[0]), 5, 0, 7); ctx.fill();
      $('gps').textContent = `Vĩ độ ${p[0].toFixed(4)}° · Kinh độ ${p[1].toFixed(4)}°`;
    }
  }

  // =====================================================================
  //  Cập nhật giao diện từ telemetry
  // =====================================================================
  function updateUI(d) {
    params = d.params || params;
    const alerts = $('alerts');
    alerts.innerHTML = d.alerts.map((a) => `<div class="a">⚠ ${esc(a)}</div>`).join('');
    alerts.classList.toggle('show', d.alerts.length > 0);
    const now = Date.now();

    CARDS.forEach((c) => {
      const v = d[c.k];
      $('v-' + c.k).textContent = fmt(v, c.d);
      $('card-' + c.k).classList.toggle('warn', !!(warnRules[c.k] && warnRules[c.k](v, params)));
      if (c.bar) {
        const b = $('bar-' + c.k), pv = isNum(v) ? v : 0;
        b.style.width = Math.max(0, Math.min(100, pv)) + '%';
        b.style.background = pv > 50 ? '#2ea043' : pv > params.battery_low ? '#d29922' : '#da3633';
      }
      if (!paused && isNum(v)) {
        const a = hist[c.k]; a.push([now, v]); if (a.length > HIST_MAX) a.shift();
        if (!c.nospark) {
          spark(c.k);
          const old = a[Math.max(0, a.length - 11)][1], diff = v - old, eps = Math.pow(10, -c.d);
          $('tr-' + c.k).innerHTML = Math.abs(diff) < eps ? '<span class="flat">▬</span>'
            : diff > 0 ? '<span class="up">▲</span>' : '<span class="down">▼</span>';
        }
      }
    });
    if (!paused) {
      if (isNum(d.gps_lat) && isNum(d.gps_lon)) { trail.push([d.gps_lat, d.gps_lon]); if (trail.length > 400) trail.shift(); }
      drawMap();
      requestZoom();
    }

    // liên kết UDP
    $('mode-badge').textContent = d.link ? 'UDP ← ' + d.source : 'CHƯA CÓ TELEMETRY';
    $('mode-badge').className = 'badge ' + (d.link ? 'link' : 'nolink');
    $('ping').textContent = d.link ? `${fmt(d.tlm_hz, 1)} Hz` : (isNum(d.tlm_age) ? `gói cuối ${Math.round(d.tlm_age)} s trước` : '-- Hz');
    $('cmd-dest').textContent = `${d.pi_ip}:${d.cmd_port}`;
    const u = d.uptime;
    $('uptime').textContent = 'T+' + [u / 3600, (u % 3600) / 60, u % 60].map((x) => pad(Math.floor(x))).join(':');

    // tư thế
    AXES.forEach((ax) => {
      $('cur-' + ax).textContent = fmt(d[ax], 1);
      $('tgt-' + ax).textContent = fmt(d.target[ax], 1);
    });
    $('cube').style.transform = `rotateX(${-d.pitch}deg) rotateY(${d.yaw}deg) rotateZ(${d.roll}deg)`;
    const os = $('orient-state');
    os.textContent = d.moving ? 'Đang xoay…' : 'Ổn định';
    os.classList.toggle('busy', d.moving);

    // camera
    $('camstat').textContent = d.camera_status;
    if (d.last_cmd) showCmd(d.last_cmd);

    syncParams(params);
    d._t = new Date(now).toISOString();
    csvRows.push(d); if (csvRows.length > 3600) csvRows.shift();
  }

  // =====================================================================
  //  Tham số điều khiển (đồng bộ 2 chiều)
  // =====================================================================
  const PARAM_UI = [
    // key, id, id output (nếu có), định dạng
    ['battery_low', 'th-batt'], ['temp_high', 'th-temp'], ['voltage_low', 'th-volt'],
  ];
  function syncParams(p) {
    PARAM_UI.forEach(([k, id, out, f]) => {
      const el = $(id);
      if (document.activeElement !== el && p[k] !== undefined) el.value = p[k];
      if (out) $(out).textContent = f(el.value);
    });
  }
  PARAM_UI.forEach(([k, id, out, f]) => {
    const el = $(id);
    if (out) el.addEventListener('input', () => { $(out).textContent = f(el.value); });
    el.addEventListener('change', () => {
      if (el.value === '' || !isFinite(Number(el.value))) return toast('Giá trị không hợp lệ', 'err');
      send({ action: 'set_params', params: { [k]: Number(el.value) } }, `Tham số ${k} = ${el.value}`);
    });
  });

  // =====================================================================
  //  WebSocket
  // =====================================================================
  let connState = null;
  function connect() {
    ws = new WebSocket((location.protocol === 'https:' ? 'wss://' : 'ws://') + location.host + '/ws');
    ws.onopen = () => setConn(true);
    ws.onclose = () => { setConn(false); setTimeout(connect, 2000); };
    ws.onerror = () => ws.close();
    ws.onmessage = (ev) => {
      const m = JSON.parse(ev.data);
      switch (m.type) {
        case 'hello':
          (m.events || []).forEach(sysEvent);
          $('gallery').innerHTML = ''; m.captures.slice().reverse().forEach((u) => addCapture(u));
          Object.entries(m.limits).forEach(([k, [lo, hi]]) => {
            const ui = PARAM_UI.find((p) => p[0] === k);
            if (ui && $(ui[1]).type !== 'select-one') { $(ui[1]).min = lo; $(ui[1]).max = hi; }
          });
          updateUI(m.data); break;
        case 'telemetry': updateUI(m.data); break;
        case 'event': sysEvent(m); break;
        case 'capture': addCapture(m.url, true); break;
        case 'pong': break;
        case 'capture_ack': {
          const statusText = {
            RECEIVED: 'Pi đã nhận lệnh chụp ảnh',
            ACCEPTED: 'Pi đã tiếp nhận lệnh',
            SUCCESS: 'Pi đã chụp ảnh thành công',
            FAILED: 'Pi chụp ảnh thất bại',
            REJECTED: 'Pi từ chối lệnh'
          };

          const message = statusText[m.status] || m.status;

          const failed =
            m.status === 'FAILED' || m.status === 'REJECTED';

          log('res', message, failed ? 'error' : 'ok');

          toast(message, failed ? 'err' : 'ok');

          break;
        }
        case 'ack': {
          const p = pending.get(m.id) || { label: 'Lệnh', t0: null }; pending.delete(m.id);
          const ms = p.t0 !== null ? Math.round(performance.now() - p.t0) : null;
          log('res', `${m.ok ? '✓' : '✗'} ${p.label}: ${m.text}` + (ms !== null ? ` (${ms} ms)` : ''), m.ok ? 'ok' : 'error', ms !== null ? { ms } : null);
          if (m.last_cmd) showCmd(m.last_cmd);
          toast(m.text, m.ok ? 'ok' : 'err'); break;
        }
      }
    };
  }
  let lastCmdKey = '';
  function showCmd(c) {       // giống khung COMMAND STATUS của udp_receiver.py
    const key = c.seq + c.ts + c.ok; if (key === lastCmdKey) return; lastCmdKey = key;
    const el = $('cmd-status');
    el.classList.toggle('err', !c.ok);
    el.textContent = !c.ok ? `[${c.ts}] UDP ERROR: ${c.error}`
      : `[${c.ts}] ${c.type} SENT | Seq: ${c.seq}\nChecksum: ${c.checksum}` +
      (c.type === 'TARGET' ? `\nR:${c.roll.toFixed(2)} P:${c.pitch.toFixed(2)} Y:${c.yaw.toFixed(2)}` : '');
  }
  function setConn(on) {
    $('conn').classList.toggle('on', on);
    $('conn-text').textContent = on ? 'Đã kết nối' : 'Mất kết nối – đang thử lại…';
    if (connState !== on) {
      if (on) log('sys', 'Đã kết nối tới trạm', 'ok');
      else if (connState === true) log('sys', 'Mất kết nối tới trạm – đang thử lại…', 'warn');
      else log('sys', 'Không kết nối được tới trạm – đang thử lại…', 'warn');
      connState = on;
    }
    if (!on) {   // lệnh đang chờ sẽ không bao giờ có kết quả
      pending.forEach((p) => log('res', `✗ ${p.label}: mất kết nối trước khi có kết quả`, 'error'));
      pending.clear();
    }
  }
  setInterval(() => { if (ws && ws.readyState === 1) ws.send(JSON.stringify({ action: 'ping', t: performance.now() })); }, 2000);
  setInterval(() => { $('clock').textContent = new Date().toLocaleTimeString(); }, 1000);

  function send(cmd, label) {
    if (!ws || ws.readyState !== 1) {
      log('cmd', `✗ Không gửi được "${label}": chưa kết nối tới trạm`, 'error');
      toast('Chưa kết nối tới trạm', 'err'); return false;
    }
    cmd.id = ++seq; pending.set(cmd.id, { label, t0: performance.now() });
    ws.send(JSON.stringify(cmd));
    log('cmd', '→ ' + label, 'cmd');
    return true;
  }

  // =====================================================================
  //  Thư viện ảnh, toast, xác nhận
  // =====================================================================
  function addCapture(url) {
    const g = $('gallery'); const ph = g.querySelector('p'); if (ph) ph.remove();
    const a = document.createElement('a'); a.href = url; a.target = '_blank';
    a.innerHTML = `<img src="${esc(url)}" alt="Ảnh chụp" loading="lazy">`;
    g.prepend(a);
    while (g.children.length > 12) g.lastChild.remove();
  }
  let toastT = null;
  function toast(text, kind) {
    const t = $('toast'); t.textContent = text; t.className = 'toast show ' + (kind || '');
    clearTimeout(toastT); toastT = setTimeout(() => t.classList.remove('show'), 2800);
  }
  function ask(msg) {
    if (!$('confirm-on').checked) return true;
    const ok = confirm(msg);
    log('ui', (ok ? 'Đã xác nhận: ' : 'Đã hủy: ') + msg, ok ? 'info' : 'warn');
    return ok;
  }
  $('confirm-on').addEventListener('change', (e) => log('ui', (e.target.checked ? 'Bật' : 'Tắt') + ' xác nhận lệnh quan trọng'));

  // =====================================================================
  //  Điều khiển tư thế
  // =====================================================================
  function readAxis(ax) {
    const v = parseFloat($('in-' + ax).value);
    return isFinite(v) ? v : null;
  }
  function orient(payload, label) { return send(Object.assign({ action: 'set_orientation' }, payload), label); }

  function axisCmd(ax, sign) {
    const v = readAxis(ax);
    if (v === null) return toast('Hãy nhập góc ' + ax + ' hợp lệ', 'err');
    if (relMode) { const d = sign * v; orient({ mode: 'delta', [ax]: d }, `${ax} ${d > 0 ? '+' : ''}${d}°`); }
    else orient({ mode: 'absolute', [ax]: v }, `${ax} đặt tới ${v}°`);
  }
  function sendAll() {
    const p = { mode: relMode ? 'delta' : 'absolute' }, parts = [];
    for (const ax of AXES) {
      const v = readAxis(ax);
      if (v === null) return toast('Góc ' + ax + ' không hợp lệ', 'err');
      if (relMode && v === 0) continue;
      p[ax] = v; parts.push(`${ax} ${relMode && v > 0 ? '+' : ''}${v}°`);
    }
    if (!parts.length) return toast('Chưa có góc nào để gửi', 'err');
    orient(p, (relMode ? 'Xoay thêm: ' : 'Đặt tới: ') + parts.join(', '));
  }
  function sendAttitude() {
    const values = {};
    for (const ax of AXES) {
      const value = readAxis(ax);
      if (value === null) return toast('Góc ' + ax + ' không hợp lệ', 'err');
      values[ax] = value;
    }
    const command = `SET_ATTITUDE=${AXES.map((ax) => values[ax].toFixed(2)).join(',')}\\`;
    send({ action: 'set_attitude', ...values }, command);
  }

  const ACTIONS = {
    axis: (d) => axisCmd(d.ax, Number(d.sign)),
    sendall: sendAll,
    setattitude: sendAttitude,
    stop: () => orient({ stop: true }, 'DỪNG xoay'),
    reset: () => ask('Đưa Roll/Pitch/Yaw về 0°?') && orient({ reset: true }, 'Về 0°'),
    seg: (d) => {
      relMode = d.seg === 'delta';
      $('att-ctl').classList.toggle('mode-rel', relMode);
      $('att-ctl').classList.toggle('mode-abs', !relMode);
      document.querySelectorAll('[data-act=seg]').forEach((b) => b.classList.toggle('on', b.dataset.seg === d.seg));
      if (!relMode) AXES.forEach((ax) => { $('in-' + ax).value = 0; });
      else AXES.forEach((ax) => { $('in-' + ax).value = 1; });
      log('ui', 'Kiểu lệnh góc: ' + (relMode ? 'Tương đối (±)' : 'Tuyệt đối'));
    },
    step: (d) => {
      AXES.forEach((ax) => { $('in-' + ax).value = d.step; });
      document.querySelectorAll('.chip').forEach((c) => c.classList.toggle('on', c.dataset.step === d.step));
      log('ui', `Chọn bước nhanh ${d.step}°`);
    },
    calib: (d) => ask(`Hiệu chuẩn ${d.sensor}? Hãy giữ vệ tinh đứng yên.`) && send({ action: 'calibrate', sensor: d.sensor }, 'Calib ' + d.sensor),
    rawcmd: (d) => {
      const command = d.command;
      const important = /^(ESTOP|CAL_ACCEL_START|CAL_ACCEL_CAPTURE|CAL_ACCEL_CANCEL)$/.test(command);
      if (!important || ask(`Thực hiện lệnh ${command}?`)) {
        send({ action: 'raw_command', command }, command);
      }
    },
    pid: (d) => {
      if (d.axis !== 'ALL') {
        if (!Object.prototype.hasOwnProperty.call(pidAxes, d.axis)) return;
        pidAxes[d.axis] = d.enabled === 'ON' ? 1 : 0;
        updatePidAxisButtons();
        log('ui', `Cấu hình PID ${d.axis}: ${pidAxes[d.axis]}`);
        return;
      }

      const enabled = d.enabled === 'ON';
      const label = enabled ? `PID ON (${Object.values(pidAxes).join(',')})` : 'PID OFF';
      if (!enabled && !ask('Tắt PID cả ba trục?')) return;
      send({
        action: 'set_pid',
        enabled,
        axes: [pidAxes.ROLL, pidAxes.PITCH, pidAxes.YAW],
      }, label);
    },
    capture: () => send({ action: 'capture_image' }, 'Chụp ảnh'),
    defaults: () => ask('Khôi phục toàn bộ tham số mặc định?') && send({ action: 'set_params', defaults: true }, 'Khôi phục mặc định'),
    pause: () => {
      paused = !paused;
      $('pause').textContent = paused ? 'Tiếp tục biểu đồ' : 'Tạm dừng biểu đồ';
      $('hint-pause').textContent = paused ? '⏸ biểu đồ đang tạm dừng' : '';
      log('ui', paused ? 'Tạm dừng biểu đồ' : 'Tiếp tục biểu đồ');
    },
    csv: exportCSV,
    fullscreen: () => {
      const c = $('cam');
      log('ui', document.fullscreenElement ? 'Thoát toàn màn hình camera' : 'Xem camera toàn màn hình');
      (document.fullscreenElement ? document.exitFullscreen() : c.requestFullscreen()).catch(() => { });
    },
    zoom: (d) => openZoom(d.k),
    zclose: closeZoom,
    zrange: (d) => {
      zoomSec = Number(d.sec);
      document.querySelectorAll('[data-act=zrange]').forEach((b) => b.classList.toggle('on', b.dataset.sec === d.sec));
      log('ui', `Biểu đồ ${CARD[zoomK].label}: khoảng ${zoomSec ? (zoomSec >= 60 ? zoomSec / 60 + ' phút' : zoomSec + ' s') : 'tất cả'}`);
      drawZoom();
    },
    zpng: () => {
      const name = `bieudo_${zoomK}_${stamp()}.png`;
      const a = document.createElement('a'); a.href = $('zoom-cv').toDataURL('image/png'); a.download = name;
      document.body.appendChild(a); a.click(); a.remove();
      log('ui', `Lưu ảnh biểu đồ ${CARD[zoomK].label} → ${name}`);
    },
    logtab: (d) => {
      logCat = d.cat;
      document.querySelectorAll('[data-act=logtab]').forEach((b) => b.classList.toggle('on', b.dataset.cat === d.cat));
      renderLog();
    },
    logcsv: exportLogCSV,
    logtxt: exportLogTXT,
    logclear: clearLog,
  };
  function updatePidAxisButtons() {
    document.querySelectorAll('.pid-axis-row [data-act="pid"]').forEach((button) => {
      const isOnButton = button.dataset.enabled === 'ON';
      const selected = pidAxes[button.dataset.axis] === (isOnButton ? 1 : 0);
      button.classList.toggle('pid-selected', selected);
      button.setAttribute('aria-pressed', String(selected));
    });
  }
  updatePidAxisButtons();
  document.addEventListener('click', (e) => {
    const b = e.target.closest('[data-act]');
    if (b && ACTIONS[b.dataset.act]) ACTIONS[b.dataset.act](b.dataset);
  });
  AXES.forEach((ax) => $('in-' + ax).addEventListener('keydown', (e) => { if (e.key === 'Enter') axisCmd(ax, 1); }));

  // phím tắt
  document.addEventListener('keydown', (e) => {
    if (zoomK) {                                   // đang xem biểu đồ phóng to: chỉ Esc để đóng
      if (e.key === 'Escape') { closeZoom(); e.preventDefault(); }
      return;
    }
    if ((e.key === 'Enter' || e.key === ' ') && e.target.dataset && e.target.dataset.act === 'zoom') {
      openZoom(e.target.dataset.k); e.preventDefault(); return;
    }
    if (['INPUT', 'SELECT', 'TEXTAREA'].includes(e.target.tagName) || e.ctrlKey || e.metaKey || e.altKey) return;
    const map = { w: ['pitch', 1], s: ['pitch', -1], a: ['roll', -1], d: ['roll', 1], q: ['yaw', -1], e: ['yaw', 1] };
    const k = e.key.toLowerCase();
    if (map[k]) {
      const [ax, sg] = map[k]; const v = Math.abs(readAxis(ax) || 1);
      orient({ mode: 'delta', [ax]: sg * v }, `${ax} ${sg * v > 0 ? '+' : ''}${sg * v}° (phím tắt)`); e.preventDefault();
    } else if (e.key === ' ') { ACTIONS.capture(); e.preventDefault(); }
    else if (e.key === 'Escape') ACTIONS.stop();
  });

  // =====================================================================
  //  Xuất CSV telemetry
  // =====================================================================
  function exportCSV() {
    if (!csvRows.length) return toast('Chưa có dữ liệu', 'err');
    const cols = ['source', 'temp', 'pressure', 'altitude', 'voltage', 'battery', 'gps_lat', 'gps_lon', 'roll', 'pitch', 'yaw', 'uptime'];
    const lines = [['time'].concat(cols).join(',')].concat(csvRows.map((r) => [r._t].concat(cols.map((c) => r[c] ?? '')).join(',')));
    const name = `telemetry_${stamp()}.csv`;
    download(name, lines.join('\r\n'), 'text/csv;charset=utf-8');
    log('ui', `Xuất CSV telemetry (${csvRows.length} mẫu) → ${name}`);
  }

  connect();
})();


/* Tu dong hien thi anh JPEG nhan tu Raspberry Pi */
(function () {

  function startImageViewer() {
    const gallery = document.getElementById("gallery");
    const cameraPanel = document.querySelector(".panel.cam");

    if (!gallery) return;

    let lastSignature = "";

    async function updateReceivedImages() {
      try {
        const response = await fetch(
          "/api/received-images",
          { cache: "no-store" }
        );

        if (!response.ok) return;

        const data = await response.json();
        const images = data.images || [];

        if (images.length === 0) return;

        const signature = images.map(
          image => image.name
        ).join("|");

        if (
          signature === lastSignature &&
          gallery.dataset.receivedSignature === signature
        ) {
          return;
        }

        lastSignature = signature;

        // Hien thi thu vien anh
        gallery.replaceChildren();

        images.forEach(file => {
          const link = document.createElement("a");
          link.href = file.url;
          link.target = "_blank";
          link.rel = "noopener noreferrer";

          const img = document.createElement("img");
          img.src = file.url;
          img.alt = file.name;
          img.loading = "lazy";

          img.style.cssText = `
                        width: 160px;
                        height: 120px;
                        object-fit: cover;
                        border-radius: 8px;
                        cursor: pointer;
                    `;

          link.appendChild(img);
          gallery.appendChild(link);
        });

        gallery.dataset.receivedSignature = signature;

        // Hien thi anh moi nhat tai khu vuc Camera
        if (cameraPanel) {
          let preview = document.getElementById(
            "received-camera-preview"
          );

          if (!preview) {
            preview = document.createElement("img");
            preview.id = "received-camera-preview";

            preview.style.cssText = `
                            display: block;
                            width: 100%;
                            max-height: 420px;
                            object-fit: contain;
                            margin-top: 12px;
                            border-radius: 8px;
                        `;

            cameraPanel.appendChild(preview);
          }

          preview.src = images[0].url;

          // An phan huong dan camera cu
          const placeholder = cameraPanel.querySelector(
            'div[style*="padding: 70px"]'
          );

          if (placeholder) {
            placeholder.style.display = "none";
          }
        }

        console.log(
          "[IMAGE] Latest received:",
          images[0].name
        );

      } catch (error) {
        console.error("[IMAGE] Update failed:", error);
      }
    }

    updateReceivedImages();

    // Kiem tra anh moi moi 2 giay
    setInterval(updateReceivedImages, 2000);
  }

  if (document.readyState === "loading") {
    document.addEventListener(
      "DOMContentLoaded",
      startImageViewer
    );
  } else {
    startImageViewer();
  }

})();
