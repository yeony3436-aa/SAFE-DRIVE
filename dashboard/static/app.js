// SAFE-Drive dashboard: displays stored measurements only; it computes no risk.
const COLORS = { risky: '#D9604C', near: '#F2B84B', safe: '#4E9A85', idle: '#8E9AAB',
  random: '#8E9AAB', adaptive: '#3D6B8E', grid: '#B9A88A' };
const LABEL = { risky: '위험', safe: '안전', invalid: '무효' };
const DILEMMA = { ENTERED_ON_YELLOW: '노란불 통과', STOPPED_BEFORE_LINE: '정지선 앞 정지',
  ENTERED_ON_RED: '빨간불 진입', NO_YELLOW: '노란불 없음' };
const PARAM_LABEL = {
  ego_speed_mps: '자차 속도 (m/s)', trigger_distance_m: '보행자 출발 거리 (m)',
  occluder_gap_m: '정차 차량-횡단보도 간격 (m)', pedestrian_speed_mps: '보행자 속도 (m/s)',
  yellow_trigger_distance_m: '노란불 시작 거리 (m)', yellow_seconds: '노란불 시간 (s)',
};
const state = { experiments: [], current: null, data: null, xKey: null, yKey: null, method: 'random' };
const METHOD_NAME = { random: '무작위 (Random)', adaptive: '적응형 (Adaptive)', all: '두 방법 합산' };
const EXP_NAME = { main_dilemma: '본 실험 · 노란불 딜레마', main_occluded: '본 실험 · 가려진 보행자',
  pilot_dilemma: '시범 · 노란불 딜레마', pilot_occluded: '시범 · 가려진 보행자 (1차)',
  pilot_occluded_v2: '시범 · 가려진 보행자 (2차)' };
const expName = (n) => EXP_NAME[n.split('/').pop()] || n;
const mean = (a) => a.reduce((x, y) => x + y, 0) / a.length;
const sd = (a) => (a.length < 2 ? 0 : Math.sqrt(a.reduce((x, y) => x + (y - mean(a)) ** 2, 0) / (a.length - 1)));
const byMethod = (rows, m) => (m === 'all' ? rows : rows.filter((r) => r.method === m));
const app = document.getElementById('app');
const esc = (v) => String(v ?? '—').replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));
const fmt = (v, d = 2) => (v === '' || v === null || v === undefined || Number.isNaN(Number(v)) ? '—' : Number(v).toFixed(d));

async function getJSON(url, options) {
  const response = await fetch(url, options);
  if (!response.ok) throw new Error((await response.json()).error || response.statusText);
  return response.json();
}

function badge(cls) { return `<span class="badge ${cls}">${LABEL[cls] || cls}</span>`; }

function params(rows) {
  return Object.keys(rows[0] || {}).filter((k) => k.startsWith('param_')).map((k) => k.slice(6));
}

async function loadExperiment(name) {
  state.current = name;
  state.data = await getJSON(`/api/experiment/${name}`);
  const keys = params(state.data.runs);
  state.xKey = state.xKey && keys.includes(state.xKey) ? state.xKey : keys[0];
  state.yKey = state.yKey && keys.includes(state.yKey) ? state.yKey : keys[1];
}

function experimentPicker() {
  return `<select id="exp">${state.experiments.map((n) => `<option value="${esc(n)}" ${n === state.current ? 'selected' : ''}>${esc(expName(n))}</option>`).join('')}</select>`;
}

function bindPicker(render) {
  const select = document.getElementById('exp');
  if (select) select.onchange = async () => { await loadExperiment(select.value); render(); };
}

function methodStats(method) {
  const finals = state.data.summary.final_unique_risky_cells || {};
  const seeds = Object.entries(finals).filter(([k]) => k.startsWith(`${method}/`))
    .map(([k, v]) => ({ seed: k.split('_').pop(), cells: v }));
  const rows = byMethod(state.data.runs, method);
  return { seeds, cells: seeds.map((s) => s.cells), runs: rows.length,
    risky: rows.filter((r) => r.risk_classification === 'risky').length,
    invalid: rows.filter((r) => r.risk_classification === 'invalid').length };
}

function overview() {
  const runs = state.data ? state.data.runs : [];
  const risky = runs.filter((r) => r.risk_classification === 'risky').length;
  const invalid = runs.filter((r) => r.risk_classification === 'invalid').length;
  const collisions = runs.filter((r) => r.collision === 'True').length;
  const methods = ['random', 'adaptive'].filter((m) => runs.some((r) => r.method === m));
  const cards = methods.map((m) => {
    const st = methodStats(m);
    return `<div class="card method-card" style="border-top:4px solid ${COLORS[m]}">
      <div class="label">${METHOD_NAME[m]}</div>
      <div class="value">${st.cells.length ? fmt(mean(st.cells), 1) : '—'}<small> ± ${fmt(sd(st.cells), 1)}</small></div>
      <div class="note">찾은 위험 칸 (시드 ${st.seeds.map((x) => `${esc(x.seed)}: <b>${x.cells}</b>`).join(' · ')})</div>
      <div class="note">위험 실행 ${st.risky}/${st.runs} · 무효 ${st.invalid}</div></div>`;
  }).join('');
  app.innerHTML = `
    <h1>위험 시나리오 탐색 결과</h1>
    <p class="sub">같은 시험 예산에서 무작위(Random)와 적응형(Adaptive) 탐색이 찾은 위험 조건을 비교합니다. 모든 값은 시뮬레이터 독립 판정 기록입니다.</p>
    <div class="toolbar">${experimentPicker()}</div>
    <div class="grid cols-4">
      <div class="card metric"><div class="label">총 실행</div><div class="value">${runs.length}</div></div>
      <div class="card metric"><div class="label">위험 판정 실행</div><div class="value" style="color:${COLORS.risky}">${risky}</div></div>
      <div class="card metric"><div class="label">충돌</div><div class="value">${collisions}</div></div>
      <div class="card metric"><div class="label">무효 실행</div><div class="value">${invalid}</div></div>
    </div>
    <h2 style="margin-top:22px">사전에 정한 지표: 찾은 위험 칸 수 (평균 ± 표준편차)</h2>
    <div class="grid cols-2">${cards || '<div class="card">비교할 방법이 없습니다.</div>'}</div>
    <p class="note">위험 칸: 변수마다 ${esc((state.data?.config_text.match(/cells_per_dimension:\s*(\d+)/) || [])[1] || '?')}칸으로 나눈 평가 격자에서 위험 판정이 한 번 이상 나온 칸. 값은 summary.json에 저장된 시드별 최종 값이며, 평균·표준편차는 표시용으로만 계산합니다. 시뮬레이션 장면 안의 결과이며 실제 사고 확률이 아닙니다.</p>
    <div class="card" style="margin-top:16px"><h2>실험 조건</h2><pre>${esc(state.data ? state.data.config_text : '')}</pre></div>`;
  bindPicker(overview);
}

function methodPicker(id) {
  return `<select id="${id}">${['random', 'adaptive', 'all'].map((m) => `<option value="${m}" ${m === state.method ? 'selected' : ''}>${METHOD_NAME[m]}</option>`).join('')}</select>`;
}

function heatmapSVG(rows, xKey, yKey) {
  const cells = Number((state.data.config_text.match(/cells_per_dimension:\s*(\d+)/) || [])[1] || 5);
  const pts = rows.filter((r) => r.risk_classification !== 'invalid');
  const xs = pts.map((r) => +r[`param_${xKey}`]), ys = pts.map((r) => +r[`param_${yKey}`]);
  const bounds = (name) => {
    const m = state.data.config_text.match(new RegExp(`${name}:\\s*\\[([-\\d.]+),\\s*([-\\d.]+)\\]`));
    return m ? [+m[1], +m[2]] : [Math.min(...(name === xKey ? xs : ys)), Math.max(...(name === xKey ? xs : ys))];
  };
  const [x0, x1] = bounds(xKey), [y0, y1] = bounds(yKey);
  const W = 460, H = 360, L = 56, B = 44, cw = (W - L - 10) / cells, ch = (H - B - 10) / cells;
  const bins = {};
  pts.forEach((r) => {
    const i = Math.min(cells - 1, Math.max(0, Math.floor((+r[`param_${xKey}`] - x0) / (x1 - x0) * cells)));
    const j = Math.min(cells - 1, Math.max(0, Math.floor((+r[`param_${yKey}`] - y0) / (y1 - y0) * cells)));
    const b = bins[`${i},${j}`] || (bins[`${i},${j}`] = { n: 0, risky: 0 });
    b.n += 1; if (r.risk_classification === 'risky') b.risky += 1;
  });
  let svg = `<svg viewBox="0 0 ${W} ${H}" width="100%" role="img" aria-label="위험 지도">`;
  for (let i = 0; i < cells; i++) for (let j = 0; j < cells; j++) {
    const b = bins[`${i},${j}`]; const x = L + i * cw, y = H - B - (j + 1) * ch;
    if (!b) { svg += `<rect x="${x + 1}" y="${y + 1}" width="${cw - 2}" height="${ch - 2}" rx="4" fill="none" stroke="#C9C2B4" stroke-dasharray="4 3"/>`; continue; }
    const rate = b.risky / b.n;
    const color = rate === 0 ? COLORS.safe : rate < 0.5 ? COLORS.near : COLORS.risky;
    svg += `<rect x="${x + 1}" y="${y + 1}" width="${cw - 2}" height="${ch - 2}" rx="4" fill="${color}" opacity="${0.35 + 0.65 * Math.max(rate, 0.15)}"><title>${b.risky}/${b.n} 위험</title></rect>`;
    svg += `<text x="${x + cw / 2}" y="${y + ch / 2 + 4}" text-anchor="middle" font-size="12" fill="#2F3A46">${b.risky}/${b.n}</text>`;
  }
  for (let i = 0; i <= cells; i += 1) {
    svg += `<text x="${L + i * cw}" y="${H - B + 16}" text-anchor="middle" font-size="11" fill="#6B7785">${fmt(x0 + (x1 - x0) * i / cells, 1)}</text>`;
    svg += `<text x="${L - 6}" y="${H - B - i * ch + 4}" text-anchor="end" font-size="11" fill="#6B7785">${fmt(y0 + (y1 - y0) * i / cells, 1)}</text>`;
  }
  svg += `<text x="${L + (W - L) / 2}" y="${H - 6}" text-anchor="middle" font-size="12" fill="#2F3A46">${esc(PARAM_LABEL[xKey] || xKey)}</text>`;
  svg += `<text x="14" y="${(H - B) / 2}" text-anchor="middle" font-size="12" fill="#2F3A46" transform="rotate(-90 14 ${(H - B) / 2})">${esc(PARAM_LABEL[yKey] || yKey)}</text>`;
  return `${svg}</svg>`;
}

function curveSVG(curves) {
  const entries = Object.entries(curves).filter(([k]) => !k.startsWith('grid'));
  const maxX = Math.max(1, ...entries.map(([, c]) => c.length));
  const maxY = Math.max(1, ...entries.map(([, c]) => Math.max(0, ...c)));
  const W = 460, H = 360, L = 44, B = 44;
  const px = (i) => L + (i / maxX) * (W - L - 12), py = (v) => H - B - (v / maxY) * (H - B - 14);
  let svg = `<svg viewBox="0 0 ${W} ${H}" width="100%" role="img" aria-label="예산 대비 위험 셀 발견 곡선">`;
  svg += `<line x1="${L}" y1="${H - B}" x2="${W - 8}" y2="${H - B}" stroke="#C9C2B4"/><line x1="${L}" y1="10" x2="${L}" y2="${H - B}" stroke="#C9C2B4"/>`;
  for (let v = 0; v <= maxY; v += Math.max(1, Math.ceil(maxY / 5))) svg += `<text x="${L - 6}" y="${py(v) + 4}" text-anchor="end" font-size="11" fill="#6B7785">${v}</text>`;
  for (let i = 0; i <= maxX; i += Math.max(1, Math.ceil(maxX / 5))) svg += `<text x="${px(i)}" y="${H - B + 16}" text-anchor="middle" font-size="11" fill="#6B7785">${i}</text>`;
  entries.forEach(([key, curve]) => {
    const method = key.split('/')[0];
    const path = curve.map((v, i) => `${i ? 'L' : 'M'}${px(i + 1)},${py(v)}`).join(' ');
    svg += `<path d="${path}" fill="none" stroke="${COLORS[method]}" stroke-width="1.2" stroke-opacity="0.45" ${method === 'random' ? 'stroke-dasharray="6 4"' : ''}><title>${esc(key)}: ${curve[curve.length - 1]}</title></path>`;
  });
  ['random', 'adaptive'].forEach((method) => {
    const cs = entries.filter(([k]) => k.startsWith(`${method}/`)).map(([, c]) => c);
    if (!cs.length) return;
    const n = Math.min(...cs.map((c) => c.length));
    const avg = Array.from({ length: n }, (_, i) => mean(cs.map((c) => c[i])));
    const path = avg.map((v, i) => `${i ? 'L' : 'M'}${px(i + 1)},${py(v)}`).join(' ');
    svg += `<path d="${path}" fill="none" stroke="${COLORS[method]}" stroke-width="3.2" ${method === 'random' ? 'stroke-dasharray="8 5"' : ''}><title>${METHOD_NAME[method]} 평균 ${fmt(avg[n - 1], 1)}</title></path>`;
  });
  svg += `<text x="${L + (W - L) / 2}" y="${H - 6}" text-anchor="middle" font-size="12" fill="#2F3A46">실행 수 (예산)</text>`;
  svg += `<text x="12" y="${(H - B) / 2}" text-anchor="middle" font-size="12" fill="#2F3A46" transform="rotate(-90 12 ${(H - B) / 2})">찾은 위험 셀 수</text>`;
  return `${svg}</svg>`;
}

function results() {
  if (!state.data) { app.innerHTML = '<p>저장된 실험이 없습니다.</p>'; return; }
  const keys = params(state.data.runs);
  const opt = (sel) => keys.map((k) => `<option value="${k}" ${k === sel ? 'selected' : ''}>${esc(PARAM_LABEL[k] || k)}</option>`).join('');
  app.innerHTML = `
    <h1>결과 비교</h1>
    <p class="sub">위험 지도는 두 변수로 묶은 칸마다 위험 판정 비율을 보여 줍니다. 점선 칸은 실행하지 않은 조건입니다. 무작위 실행은 공간을 고르게 뽑으므로 위험 분포를 볼 때 기본으로 씁니다.</p>
    <div class="toolbar">${experimentPicker()} 지도 데이터 ${methodPicker('mk')} 가로 <select id="xk">${opt(state.xKey)}</select> 세로 <select id="yk">${opt(state.yKey)}</select></div>
    <div class="grid cols-2">
      <div class="card"><h2>위험 지도 · ${METHOD_NAME[state.method]}</h2>${heatmapSVG(byMethod(state.data.runs, state.method), state.xKey, state.yKey)}
        <div class="legend"><span><i style="background:${COLORS.safe}"></i>안전</span><span><i style="background:${COLORS.near}"></i>일부 위험</span><span><i style="background:${COLORS.risky}"></i>대부분 위험</span><span><i style="border:1px dashed #C9C2B4"></i>미실행</span></div></div>
      <div class="card"><h2>예산 대비 위험 셀 발견</h2>${curveSVG(state.data.summary.discovery_curves)}
        <div class="legend"><span><i style="background:${COLORS.adaptive}"></i>Adaptive</span><span><i style="background:${COLORS.random}"></i>Random (점선)</span><span>굵은 선 = 시드 평균, 옅은 선 = 시드 하나</span></div></div>
    </div>`;
  bindPicker(results);
  document.getElementById('mk').onchange = (e) => { state.method = e.target.value; results(); };
  document.getElementById('xk').onchange = (e) => { state.xKey = e.target.value; results(); };
  document.getElementById('yk').onchange = (e) => { state.yKey = e.target.value; results(); };
}

const CONTACT = { impact: '충돌 (주행 중)', stopped_contact: '접촉 (정지 차량)', not_reproduced: '재측정 시 미재현' };

// Ego speed at first contact: recorded directly by newer runs, otherwise taken
// from the post-hoc replay audit of stored collisions.
function contactInfo(r) {
  if (r.collision !== 'True') return null;
  if (r.ego_speed_at_first_contact_mps) {
    const speed = Number(r.ego_speed_at_first_contact_mps);
    return { speed, type: r.contact_type || (speed >= 1 ? 'impact' : 'stopped_contact'), replay: false };
  }
  const audit = state.data.contact_audit;
  const entry = audit && audit.runs[`${r.method}/seed_${r.seed}/run_${String(r.index).padStart(3, '0')}`];
  return entry ? { speed: entry.ego_speed_at_first_contact_mps, type: entry.contact_type, replay: true } : null;
}

function collisionCell(r) {
  if (r.risk_classification === 'invalid') return '—';
  if (r.collision !== 'True') return '아니오';
  const info = contactInfo(r);
  return info ? `<span title="${info.replay ? '저장 실행을 재측정한 값' : '실행 중 측정한 값'}">${esc(CONTACT[info.type] || '예')}</span>` : '예';
}

function runs() {
  if (!state.data) { app.innerHTML = '<p>저장된 실험이 없습니다.</p>'; return; }
  const keys = params(state.data.runs);
  const dilemma = state.data.runs.some((r) => r.dilemma_outcome);
  const rows = [...byMethod(state.data.runs, state.method)].sort((a, b) => (a.risk_classification === 'risky' ? 0 : 1) - (b.risk_classification === 'risky' ? 0 : 1)
    || Number(a.minimum_distance_m || 99) - Number(b.minimum_distance_m || 99));
  app.innerHTML = `
    <h1>위험 장면</h1>
    <p class="sub">위험 판정과 가까운 순서입니다. 행을 누르면 세부 측정값을 보고 Gazebo에서 다시 실행할 수 있습니다. 충돌 열은 첫 접촉 때 차량 속도로 나눕니다: 1 m/s 이상이면 주행 중 충돌, 그보다 느리면 정지 차량 접촉입니다. 본 실험 실행의 접촉 속도는 저장된 충돌을 다시 실행해 잰 값입니다. 위험 판정은 바꾸지 않습니다.</p>
    <div class="toolbar">${experimentPicker()} ${methodPicker('mk')} <span class="note">위 80개만 표시</span></div>
    <div id="detail" style="margin-bottom:16px"></div>
    <div class="card"><table><thead><tr><th>판정</th><th>방법</th><th>시드</th><th>#</th>${keys.map((k) => `<th>${esc(PARAM_LABEL[k] || k)}</th>`).join('')}<th>최소 거리 (m)</th><th>충돌</th><th>접촉 속도 (m/s)</th>${dilemma ? '<th>노란불 결과</th><th>빨간불 진입</th>' : ''}</tr></thead>
    <tbody>${rows.slice(0, 80).map((r) => `<tr class="clickable" data-m="${esc(r.method)}" data-s="seed_${esc(r.seed)}" data-r="run_${String(r.index).padStart(3, '0')}">
      <td>${badge(r.risk_classification)}</td><td>${esc(r.method)}</td><td>${esc(r.seed)}</td><td>${esc(r.index)}</td>
      ${keys.map((k) => `<td>${fmt(r[`param_${k}`])}</td>`).join('')}<td>${fmt(r.minimum_distance_m)}</td><td>${collisionCell(r)}</td><td>${(() => { const info = contactInfo(r); return info && info.speed != null ? fmt(info.speed) : '—'; })()}</td>${dilemma ? `<td>${esc(DILEMMA[r.dilemma_outcome] || r.dilemma_outcome)}</td><td>${r.red_light_violation === 'True' ? '예' : r.red_light_violation === 'False' ? '아니오' : '—'}</td>` : ''}</tr>`).join('')}</tbody></table></div>`;
  bindPicker(runs);
  document.getElementById('mk').onchange = (e) => { state.method = e.target.value; runs(); };
  app.querySelectorAll('tr.clickable').forEach((tr) => { tr.onclick = () => showRun(tr.dataset.m, tr.dataset.s, tr.dataset.r); });
}

async function showRun(method, seed, run) {
  const detail = document.getElementById('detail');
  const data = await getJSON(`/api/run/${state.current}/${method}/${seed}/${run}`);
  const rec = data.record, safety = rec.safety_result || {}, dilemma = rec.dilemma_result;
  detail.innerHTML = `<div class="card"><h2>${esc(method)} · ${esc(seed)} · ${esc(run)}</h2>
    <div class="grid cols-4">
      <div class="metric"><div class="label">최소 중심 거리</div><div class="value">${fmt(safety.min_distance)} m</div></div>
      <div class="metric"><div class="label">최소 TTC (시선 방향)</div><div class="value">${fmt(safety.min_ttc)} s</div></div>
      <div class="metric"><div class="label">충돌</div><div class="value">${rec.safety_result ? (safety.collision ? '예' : '아니오') : '—'}</div></div>
      <div class="metric"><div class="label">${dilemma ? '노란불 결과' : '실행 시간'}</div><div class="value" style="font-size:18px">${dilemma ? esc(DILEMMA[dilemma.outcome] || dilemma.outcome) : fmt(rec.elapsed_wall_seconds, 0) + ' s'}</div></div>
    </div>
    ${rec.error ? `<p class="note">무효 실행: ${esc(rec.error)}</p>` : ''}
    <div class="toolbar" style="margin-top:12px"><button class="primary" id="replay">Gazebo에서 다시 실행</button><span class="note">새 실행입니다. 시뮬레이터 타이밍이 달라 결과가 조금 다를 수 있습니다.</span></div>
    <details><summary>원자료 (record.json)</summary><pre>${esc(JSON.stringify(rec, null, 2))}</pre></details></div>`;
  detail.scrollIntoView({ behavior: 'smooth', block: 'start' });
  document.getElementById('replay').onclick = async () => {
    try { await getJSON('/api/replay', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ experiment: state.current, method, seed, run }) });
      document.getElementById('mode').textContent = 'Gazebo 재실행 중'; } catch (error) { alert(error.message); }
  };
}

function evidence() {
  if (!state.data) { app.innerHTML = '<p>저장된 실험이 없습니다.</p>'; return; }
  app.innerHTML = `<h1>근거</h1><p class="sub">실험 설정과 요약 파일 원문입니다. 그림과 수치는 이 파일들에서만 만듭니다.</p>
    <div class="toolbar">${experimentPicker()}</div>
    <div class="grid cols-2"><div class="card"><h2>config.yaml</h2><pre>${esc(state.data.config_text)}</pre></div>
    <div class="card"><h2>summary.json</h2><pre>${esc(JSON.stringify(state.data.summary, null, 2))}</pre></div></div>`;
  bindPicker(evidence);
}

const PAGES = { overview, results, runs, evidence };
async function route() {
  const page = (location.hash || '#overview').slice(1);
  document.querySelectorAll('nav a').forEach((a) => a.classList.toggle('active', a.dataset.page === page));
  (PAGES[page] || overview)();
}

(async () => {
  try {
    state.experiments = await getJSON('/api/experiments');
    const main = state.experiments.find((n) => n.endsWith('/main_dilemma')) || state.experiments.find((n) => n.includes('/main_'));
    if (state.experiments.length) await loadExperiment(main || state.experiments[state.experiments.length - 1]);
  } catch (error) { app.innerHTML = `<p>${esc(error.message)}</p>`; return; }
  window.onhashchange = route;
  route();
})();
