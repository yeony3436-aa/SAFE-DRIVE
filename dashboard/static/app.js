// SAFE-Drive 자율주행 위험 시나리오 탐색 워크벤치
// 원칙: 브라우저는 위험도나 안전 지표를 직접 계산하지 않고, 저장된 독립 모니터 결과만 시각화합니다.

const COLORS = {
  random: '#64748B',
  adaptive: '#3B82F6',
  risky: '#F43F5E',
  near: '#F59E0B',
  safe: '#10B981',
  invalid: '#64748B',
};

const LABEL_RISK = {
  risky: '위험',
  safe: '안전',
  invalid: '무효',
};

const LABEL_METHOD = {
  random: '무작위 탐색',
  adaptive: '적응형 탐색',
  all: '전체 방법',
};

const LABEL_DILEMMA = {
  ENTERED_ON_YELLOW: '황색신호 통과',
  STOPPED_BEFORE_LINE: '정지선 앞 정지',
  ENTERED_ON_RED: '적색신호 진입',
  NO_YELLOW: '신호 미전환 (중단)',
};

const LABEL_CONTACT = {
  impact: '주행 중 충돌',
  stopped_contact: '정지 차량 접촉',
  not_reproduced: '재측정 미재현',
};

const SEVERITY_META = {
  s3: { code: 's3', tier: '3단계 · 치명', label: '주행 중 충돌', desc: '자차 속도 ≥ 1.0 m/s 접촉', badge: 'sev3' },
  s2: { code: 's2', tier: '2단계 · 위반·접촉', label: '적색 진입 / 정지 접촉', desc: '적색신호 위반 또는 정지 차량 접촉', badge: 'sev2' },
  s1: { code: 's1', tier: '1단계 · 근접 위험', label: '비충돌 근접 (<2.5 m)', desc: '접촉·위반 없으나 중심 거리 2.5 m 미만', badge: 'sev1' },
  s0: { code: 's0', tier: '0단계 · 안전', label: '안전 통과/정지', desc: '사전 정의 위험 조건 미해당', badge: 'sev0' },
  invalid: { code: 'invalid', tier: '무효', label: '측정 무효', desc: '시뮬레이터 프로세스 오류', badge: 'invalid' },
};

const PARAM_LABEL = {
  ego_speed_mps: '자차 목표 속도 (m/s)',
  trigger_distance_m: '보행자 출발 거리 (m)',
  occluder_gap_m: '정차 차량-횡단보도 간격 (m)',
  pedestrian_speed_mps: '보행자 보행 속도 (m/s)',
  yellow_trigger_distance_m: '황색신호 시작 거리 (m)',
  yellow_seconds: '황색신호 지속 시간 (s)',
  yellow_comfort_deceleration_mps2: '기준 감속도 (m/s²)',
};

const PARAM_SHORT = {
  ego_speed_mps: '자차 속도',
  trigger_distance_m: '출발 거리',
  occluder_gap_m: '밴 간격',
  pedestrian_speed_mps: '보행자 속도',
  yellow_trigger_distance_m: '황색 시작 거리',
  yellow_seconds: '황색 시간',
};

const PAGE_META = {
  overview: { kicker: '본 실험 통합 분석', title: '연구 요약' },
  explorer: { kicker: '파라미터 공간 시각화', title: '위험 공간 탐색' },
  inspector: { kicker: '개별 실행 검증', title: '위험 장면 분석' },
  demos: { kicker: '실주행 대조 검증', title: '주행 검증' },
  evidence: { kicker: '재현성 및 설정 명세', title: '실험 근거' },
};

const TELE_SIGNAL = { RED: '적색신호', YELLOW: '황색신호', GREEN: '녹색신호' };
const TELE_STATE = {
  WAITING_FOR_EGO: '차량 대기',
  ARMED: '대기 중',
  ACTIVE: '보행자 횡단',
  COMPLETED: '횡단 완료',
  CONTACT: '접촉 감지',
  TIMED_OUT: '시간 초과',
};

const state = {
  experiments: [],
  demos: [],
  selectedExpName: null,
  page: 'overview',
  // Explorer state
  xKey: null,
  yKey: null,
  sliceBin: 'all', // 'all' or 0..cells-1
  explorerView: 'split', // 'split' | 'random' | 'adaptive' | 'all'
  selectedCell: null, // { method, i, j, runs }
  // Inspector state
  filterMethod: 'all',
  filterSeverity: 'all',
  onlyWithVideo: false,
  sortBy: 'risk_dist',
  pageNum: 1,
  compareKeys: [],
  // Replay theater state
  highlightPair: 'dilemma_fast',
  singleVideoUrl: null,
  singleVideoTitle: '',
  // Simulator status
  simStatus: { running: false, label: '', kind: '', error: '' },
};

const app = document.getElementById('app');
const tooltipEl = document.getElementById('chartTooltip');

// ---- Utilities ----
const esc = (v) =>
  String(v ?? '—').replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));

function fmt(v, d = 2, fallback = '—') {
  if (v === '' || v === null || v === undefined) return fallback;
  const n = Number(v);
  if (Number.isNaN(n) || !Number.isFinite(n)) return fallback;
  return n.toFixed(d);
}

function fmtTTC(v) {
  if (v === '' || v === null || v === undefined) return '— (측정 불가)';
  const n = Number(v);
  if (Number.isNaN(n) || !Number.isFinite(n)) return '— (측정 불가)';
  return `${n.toFixed(2)}초`;
}

function mean(arr) {
  return arr.length ? arr.reduce((a, b) => a + b, 0) / arr.length : 0;
}

function sd(arr) {
  if (arr.length < 2) return 0;
  const m = mean(arr);
  return Math.sqrt(arr.reduce((acc, x) => acc + (x - m) ** 2, 0) / (arr.length - 1));
}

function translateError(err) {
  if (!err) return '—';
  const s = String(err);
  if (s.includes('wall timeout')) {
    const sec = (s.match(/(\d+)\s*s/) || [])[1] || '150';
    return `시뮬레이터 제한 시간 초과 (${sec}초 · gzserver 비정상 종료)`;
  }
  if (s.includes('segfault') || s.includes('-11')) {
    return '시뮬레이터 프로세스 비정상 종료 (세그멘테이션 오류)';
  }
  return '시뮬레이션 결과 미생성 (비정상 종료)';
}

function badge(cls, text) {
  return `<span class="badge ${esc(cls)}">${esc(text)}</span>`;
}

function runKey(r) {
  return `${r.method}/seed_${r.seed}/run_${String(r.index).padStart(3, '0')}`;
}

function getSelectedExp() {
  return state.experiments.find((e) => e.name === state.selectedExpName) || state.experiments[0] || null;
}

function paramKeys(exp) {
  if (!exp || !exp.runs.length) return [];
  return Object.keys(exp.runs[0])
    .filter((k) => k.startsWith('param_'))
    .map((k) => k.slice(6));
}

function paramBounds(exp, key) {
  const cfgParams = exp?.config?.parameters || {};
  if (Array.isArray(cfgParams[key]) && cfgParams[key].length === 2) {
    return [Number(cfgParams[key][0]), Number(cfgParams[key][1])];
  }
  const vals = exp.runs
    .filter((r) => r.risk_classification !== 'invalid')
    .map((r) => Number(r[`param_${key}`]))
    .filter((n) => !Number.isNaN(n));
  return vals.length ? [Math.min(...vals), Math.max(...vals)] : [0, 1];
}

function cellsPerDim(exp) {
  return Number(exp?.config?.cells_per_dimension || 5);
}

function contactInfo(exp, r) {
  if (r.collision !== 'True') return null;
  if (r.ego_speed_at_first_contact_mps) {
    const speed = Number(r.ego_speed_at_first_contact_mps);
    return {
      speed,
      type: r.contact_type || (speed >= 1 ? 'impact' : 'stopped_contact'),
      replay: false,
    };
  }
  const entry = exp?.contact_audit?.runs?.[runKey(r)];
  if (!entry) return null;
  return {
    speed: entry.ego_speed_at_first_contact_mps,
    type: entry.contact_type,
    replay: true,
  };
}

// Display-only 4-tier severity grouping built strictly from stored monitor labels and contact audit.
function classifySeverity(exp, r) {
  if (r.risk_classification === 'invalid') return SEVERITY_META.invalid;
  if (r.risk_classification === 'safe') return SEVERITY_META.s0;
  const ci = contactInfo(exp, r);
  if (ci && ci.type === 'impact') return SEVERITY_META.s3;
  if (r.red_light_violation === 'True' || (ci && ci.type === 'stopped_contact') || r.collision === 'True') {
    return SEVERITY_META.s2;
  }
  return SEVERITY_META.s1;
}

function representativeHighlight(exp, r) {
  const family = exp?.meta?.family || exp?.config?.family || '';
  const sev = classifySeverity(exp, r);
  let targetId = null;
  if (family === 'yellow_dilemma') {
    if (sev.code === 's0') targetId = 'dilemma_safe_stop';
    else if (r.red_light_violation === 'True') targetId = 'dilemma_red_violation';
    else targetId = 'dilemma_impact_fast';
  } else if (family === 'occluded_crossing') {
    if (sev.code === 's0') targetId = 'occluded_safe_yield';
    else if (sev.code === 's1') targetId = 'occluded_near_miss';
    else targetId = 'occluded_stopped_contact';
  }
  const item = HIGHLIGHT_ITEMS.find((h) => h.id === targetId);
  if (!item) return null;
  const videoUrl = exp?.recorded_runs?.[item.run] || '';
  return videoUrl ? { title: item.title, video_url: videoUrl } : null;
}

function buildScenarioSchematicSVG(exp, row) {
  const family = exp?.meta?.family || exp?.config?.family || '';
  const W = 440, H = 148;

  if (family === 'yellow_dilemma') {
    const speed = Number(row.param_ego_speed_mps || 3.5);
    const trig = Number(row.param_yellow_trigger_distance_m || 4.0);
    const ySec = Number(row.param_yellow_seconds || 2.0);
    // Map world x from -24 m to +2 m onto [24, 416]
    const x2px = (wx) => 24 + ((wx + 24) / 26) * 392;
    const stopX = x2px(-9.25);
    const crossL = x2px(-6.8);
    const crossR = x2px(-3.2);
    const onsetFrontX = x2px(-9.25 - trig);
    const egoRearX = Math.max(20, onsetFrontX - 42);
    const egoW = Math.max(28, onsetFrontX - egoRearX);

    return `
      <div class="schematic-box">
        <svg viewBox="0 0 ${W} ${H}" width="100%" role="img" aria-label="황색신호 딜레마 2D 도로 도식">
          <rect x="0" y="28" width="${W}" height="84" fill="#334155" rx="6"/>
          <line x1="0" y1="70" x2="${W}" y2="70" stroke="#F8FAFC" stroke-width="1.5" stroke-dasharray="10 8" opacity="0.6"/>
          <!-- Crosswalk -->
          ${[34, 48, 62, 76, 90, 100].map((cy) => `<rect x="${crossL}" y="${cy}" width="${crossR - crossL}" height="7" fill="#F8FAFC" opacity="0.85"/>`).join('')}
          <!-- Stop line -->
          <line x1="${stopX}" y1="70" x2="${stopX}" y2="112" stroke="#FFFFFF" stroke-width="3.5"/>
          <text x="${stopX}" y="128" text-anchor="middle" font-size="10.5" fill="var(--muted)">정지선 (-9.25 m)</text>
          <!-- Signal head -->
          <rect x="${stopX + 6}" y="8" width="40" height="14" rx="4" fill="#1E293B"/>
          <circle cx="${stopX + 16}" cy="15" r="3.5" fill="#EF4444" opacity="0.35"/>
          <circle cx="${stopX + 26}" cy="15" r="3.5" fill="#F59E0B"/>
          <circle cx="${stopX + 36}" cy="15" r="3.5" fill="#10B981" opacity="0.35"/>
          <text x="${stopX + 52}" y="19" font-size="10.5" font-weight="600" fill="var(--near)">황색 ${fmt(ySec, 1)}초</text>
          <!-- Yellow onset bracket -->
          <line x1="${onsetFrontX}" y1="74" x2="${stopX}" y2="74" stroke="#F59E0B" stroke-width="2"/>
          <line x1="${onsetFrontX}" y1="68" x2="${onsetFrontX}" y2="112" stroke="#F59E0B" stroke-width="1.5" stroke-dasharray="3 3"/>
          <text x="${(onsetFrontX + stopX) / 2}" y="66" text-anchor="middle" font-size="10.5" font-weight="600" fill="#FDE68A">${fmt(trig, 1)} m</text>
          <!-- Ego vehicle -->
          <rect x="${egoRearX}" y="80" width="${egoW}" height="22" rx="4" fill="#3B82F6" stroke="#EFF6FF" stroke-width="1.2"/>
          <text x="${egoRearX + egoW / 2}" y="94" text-anchor="middle" font-size="9.5" font-weight="700" fill="#FFFFFF">${fmt(speed, 1)} m/s</text>
          <!-- Pedestrian -->
          <circle cx="${(crossL + crossR) / 2}" cy="108" r="5" fill="#F97316" stroke="#FFFFFF" stroke-width="1.2"/>
          <line x1="${(crossL + crossR) / 2}" y1="102" x2="${(crossL + crossR) / 2}" y2="42" stroke="#F97316" stroke-width="1.5" stroke-dasharray="3 2"/>
          <text x="${(crossL + crossR) / 2}" y="128" text-anchor="middle" font-size="10.5" fill="var(--muted)">횡단보도</text>
        </svg>
        <div class="schematic-caption">차량 앞범퍼가 정지선 <strong>${fmt(trig, 2)} m</strong> 전에 도달할 때 황색신호(${fmt(ySec, 2)}초)가 점등됩니다.</div>
      </div>`;
  }

  if (family === 'occluded_crossing') {
    const speed = Number(row.param_ego_speed_mps || 2.0);
    const trig = Number(row.param_trigger_distance_m || 14.0);
    const gap = Number(row.param_occluder_gap_m || 1.0);
    // Map world x from 6 m to 32 m onto [24, 416]
    const x2px = (wx) => 24 + ((wx - 6) / 26) * 392;
    const yieldX = x2px(22.75);
    const crossL = x2px(25.2);
    const crossR = x2px(28.8);
    const vanR = x2px(25.2 - gap);
    const vanL = x2px(25.2 - gap - 4.8);
    const egoFrontX = x2px(Math.max(8, 27.0 - trig));
    const egoRearX = Math.max(16, egoFrontX - 42);
    const egoW = Math.max(28, egoFrontX - egoRearX);
    const pedX = (crossL + crossR) / 2;

    return `
      <div class="schematic-box">
        <svg viewBox="0 0 ${W} ${H}" width="100%" role="img" aria-label="시야 가림 보행자 2D 도로 도식">
          <rect x="0" y="26" width="${W}" height="86" fill="#334155" rx="6"/>
          <line x1="0" y1="69" x2="${W}" y2="69" stroke="#F8FAFC" stroke-width="1.5" stroke-dasharray="10 8" opacity="0.6"/>
          <!-- Crosswalk -->
          ${[32, 46, 60, 74, 88, 100].map((cy) => `<rect x="${crossL}" y="${cy}" width="${crossR - crossL}" height="7" fill="#F8FAFC" opacity="0.85"/>`).join('')}
          <!-- Yield line -->
          <line x1="${yieldX}" y1="69" x2="${yieldX}" y2="112" stroke="#FFFFFF" stroke-width="3" stroke-dasharray="6 4"/>
          <text x="${yieldX}" y="128" text-anchor="middle" font-size="10.5" fill="var(--muted)">양보선</text>
          <!-- Occlusion shadow cone -->
          <polygon points="${egoFrontX},89 ${vanL},60 ${vanR},36 ${W},26 ${W},64 ${vanR},60" fill="#EF4444" opacity="0.18"/>
          <!-- Stopped van (occluder) -->
          <rect x="${vanL}" y="36" width="${vanR - vanL}" height="24" rx="4" fill="#94A3B8" stroke="#F8FAFC" stroke-width="1.2"/>
          <text x="${(vanL + vanR) / 2}" y="52" text-anchor="middle" font-size="9.5" font-weight="700" fill="#0F172A">정차 밴</text>
          <!-- Gap label -->
          <line x1="${vanR}" y1="30" x2="${crossL}" y2="30" stroke="#F59E0B" stroke-width="2"/>
          <text x="${(vanR + crossL) / 2}" y="20" text-anchor="middle" font-size="10.5" font-weight="600" fill="var(--near)">간격 ${fmt(gap, 1)} m</text>
          <!-- Ego vehicle -->
          <rect x="${egoRearX}" y="79" width="${egoW}" height="22" rx="4" fill="#3B82F6" stroke="#EFF6FF" stroke-width="1.2"/>
          <text x="${egoRearX + egoW / 2}" y="93" text-anchor="middle" font-size="9.5" font-weight="700" fill="#FFFFFF">${fmt(speed, 1)} m/s</text>
          <!-- Pedestrian southbound -->
          <circle cx="${pedX}" cy="34" r="5" fill="#F97316" stroke="#FFFFFF" stroke-width="1.2"/>
          <line x1="${pedX}" y1="40" x2="${pedX}" y2="104" stroke="#F97316" stroke-width="1.5" stroke-dasharray="3 2"/>
          <text x="${pedX}" y="128" text-anchor="middle" font-size="10.5" fill="var(--muted)">횡단보도 (남향 진입)</text>
        </svg>
        <div class="schematic-caption">붉은 음영은 정차 밴(간격 <strong>${fmt(gap, 2)} m</strong>)으로 인해 자차 카메라·LiDAR 시야가 가려지는 구간을 나타냅니다. 보행자는 자차가 <strong>${fmt(trig, 1)} m</strong> 앞에 도달할 때 출발합니다.</div>
      </div>`;
  }

  return '';
}

function computeMethodSummary(exp, method) {
  const finals = exp.summary?.final_unique_risky_cells || {};
  const seeds = Object.entries(finals)
    .filter(([k]) => k.startsWith(`${method}/`))
    .map(([k, v]) => ({ seed: k.split('_').pop(), cells: Number(v) }));
  const rows = exp.runs.filter((r) => r.method === method);
  const validRows = rows.filter((r) => r.risk_classification !== 'invalid');
  const riskyRows = rows.filter((r) => r.risk_classification === 'risky');
  const invalidRows = rows.filter((r) => r.risk_classification === 'invalid');
  const collisionRows = rows.filter((r) => r.collision === 'True');

  // Unique visited evaluation cells per seed
  const visitedPerSeed = seeds.map(({ seed }) => {
    const sRows = validRows.filter((r) => String(r.seed) === String(seed));
    return new Set(sRows.map((r) => r.cell).filter(Boolean)).size;
  });

  // Contact breakdown
  let impact = 0;
  let stopped = 0;
  let notReproduced = 0;
  collisionRows.forEach((r) => {
    const info = contactInfo(exp, r);
    if (!info) return;
    if (info.type === 'impact') impact += 1;
    else if (info.type === 'stopped_contact') stopped += 1;
    else notReproduced += 1;
  });

  return {
    seeds,
    cells: seeds.map((s) => s.cells),
    cellsMean: mean(seeds.map((s) => s.cells)),
    cellsSd: sd(seeds.map((s) => s.cells)),
    total: rows.length,
    valid: validRows.length,
    risky: riskyRows.length,
    riskyShare: validRows.length ? (riskyRows.length / validRows.length) * 100 : 0,
    invalid: invalidRows.length,
    collisions: collisionRows.length,
    visitedMean: mean(visitedPerSeed),
    impact,
    stopped,
    notReproduced,
  };
}

async function fetchJSON(url, options) {
  const res = await fetch(url, options);
  const data = await res.json().catch(() => ({}));
  if (!res.ok) throw new Error(data.error || `요청 오류 (${res.status})`);
  return data;
}

// ---- Tooltip ----
function showTooltip(evt, html) {
  tooltipEl.innerHTML = html;
  tooltipEl.classList.remove('hidden');
  moveTooltip(evt);
}

function moveTooltip(evt) {
  const pad = 14;
  const rect = tooltipEl.getBoundingClientRect();
  let left = evt.clientX + pad;
  let top = evt.clientY + pad;
  if (left + rect.width > window.innerWidth - 8) left = evt.clientX - rect.width - pad;
  if (top + rect.height > window.innerHeight - 8) top = evt.clientY - rect.height - pad;
  tooltipEl.style.left = `${Math.max(8, left)}px`;
  tooltipEl.style.top = `${Math.max(8, top)}px`;
}

function hideTooltip() {
  tooltipEl.classList.add('hidden');
}

// ---- Simulator Status ----
async function refreshSimStatus() {
  try {
    const [st, tele] = await Promise.all([
      fetchJSON('/api/replay/status'),
      fetchJSON('/api/telemetry').catch(() => ({ active: false })),
    ]);
    state.simStatus = st;
    renderSimStatus();
    renderTelemetryBar(tele);
  } catch {
    // ignore transient poll errors
  }
}

function renderTelemetryBar(tele) {
  const bar = document.getElementById('telemetryBar');
  if (!bar) return;
  if (!tele || !tele.active) {
    bar.classList.add('hidden');
    return;
  }
  bar.classList.remove('hidden');
  const spd = tele.speed_mps;
  document.getElementById('teleSpeed').textContent =
    spd != null ? `${fmt(spd, 2)} m/s (${fmt(spd * 3.6, 1)} km/h)` : '—';
  document.getElementById('teleTTC').textContent = fmtTTC(tele.ttc_s);
  const sigWrap = document.getElementById('teleSignalWrap');
  if (tele.signal_state) {
    sigWrap.classList.remove('hidden');
    document.getElementById('teleSignal').textContent =
      TELE_SIGNAL[tele.signal_state] || tele.signal_state;
  } else {
    sigWrap.classList.add('hidden');
  }
  document.getElementById('teleState').textContent =
    TELE_STATE[tele.scenario_state] || tele.scenario_state || '—';
}

function renderSimStatus() {
  const card = document.getElementById('simCard');
  const title = document.getElementById('simTitle');
  const label = document.getElementById('simLabel');
  const stopBtn = document.getElementById('stopSimBtn');
  card.classList.remove('running', 'error');
  if (state.simStatus.running) {
    card.classList.add('running');
    title.textContent = state.simStatus.kind === 'demo' ? '시나리오 실행 중' : 'Gazebo 재실행 중';
    label.textContent = state.simStatus.label || '시뮬레이션 동작 중';
    stopBtn.classList.remove('hidden');
  } else if (state.simStatus.error) {
    card.classList.add('error');
    title.textContent = '시뮬레이터 실행 오류';
    label.textContent = state.simStatus.error;
    stopBtn.classList.add('hidden');
  } else {
    title.textContent = '시뮬레이터 대기 중';
    label.textContent = '실행 중인 시뮬레이션 없음';
    stopBtn.classList.add('hidden');
  }
}

async function stopSimulation() {
  try {
    state.simStatus = await fetchJSON('/api/replay/stop', { method: 'POST' });
    renderSimStatus();
  } catch (err) {
    alert(err.message);
  }
}

// ---- Topbar Scenario Picker ----
function renderTopbarControls(showPicker) {
  const el = document.getElementById('topbarControls');
  if (!showPicker || state.experiments.length <= 1) {
    el.innerHTML = '';
    return;
  }
  el.innerHTML = `
    <div class="segmented" role="tablist" aria-label="본 실험 시나리오 선택">
      ${state.experiments
        .map(
          (exp) => `
          <button type="button" class="${exp.name === state.selectedExpName ? 'active' : ''}" data-exp="${esc(exp.name)}">
            ${esc(exp.meta.short_title)}
          </button>`
        )
        .join('')}
    </div>`;
  el.querySelectorAll('button[data-exp]').forEach((btn) => {
    btn.onclick = () => {
      selectExperiment(btn.dataset.exp);
      renderPage();
    };
  });
}

function selectExperiment(name) {
  state.selectedExpName = name;
  const exp = getSelectedExp();
  const keys = paramKeys(exp);
  state.xKey = keys[0] || null;
  state.yKey = keys[1] || null;
  state.sliceBin = 'all';
  state.selectedCell = null;
  state.filterMethod = 'all';
  state.filterSeverity = 'all';
  state.onlyWithVideo = false;
  state.pageNum = 1;
  state.compareKeys = [];
}

function severityDonutSVG(sevCounts, validTotal) {
  const r = 60;
  const c = 2 * Math.PI * r;
  const segs = [
    { key: 's3', val: sevCounts.s3, color: '#F43F5E' },
    { key: 's2', val: sevCounts.s2, color: '#F59E0B' },
    { key: 's1', val: sevCounts.s1, color: '#EAB308' },
    { key: 's0', val: sevCounts.s0, color: '#10B981' },
  ];
  let acc = 0;
  const circles = segs
    .filter((s) => s.val > 0)
    .map((s) => {
      const frac = s.val / validTotal;
      const len = Math.max(0, frac * c - 2.5);
      const dashOffset = -acc * c;
      acc += frac;
      return `<circle cx="76" cy="76" r="${r}" fill="none" stroke="${s.color}" stroke-width="10"
        stroke-dasharray="${len.toFixed(1)} ${(c - len).toFixed(1)}" stroke-dashoffset="${dashOffset.toFixed(1)}"
        style="filter:drop-shadow(0 0 5px ${s.color}55)" />`;
    })
    .join('');
  return `
    <div class="donut-wrap">
      <svg viewBox="0 0 152 152" role="img" aria-label="통합 위험 심각도 도넛 차트">
        <circle cx="76" cy="76" r="${r}" fill="none" stroke="var(--surface-2)" stroke-width="10" />
        ${circles}
      </svg>
      <div class="donut-center">
        <strong>${validTotal}</strong>
        <span>유효 실행</span>
      </div>
    </div>`;
}

// =========================================================================
// PAGE 1: OVERVIEW (연구 요약)
// =========================================================================
function renderOverview() {
  renderTopbarControls(false);

  const allRuns = state.experiments.flatMap((e) => e.runs);
  const totalRuns = allRuns.length;
  const totalRisky = allRuns.filter((r) => r.risk_classification === 'risky').length;
  const totalInvalid = allRuns.filter((r) => r.risk_classification === 'invalid').length;

  let totalImpact = 0;
  let totalStopped = 0;
  let totalCollisions = 0;
  const sevCounts = { s3: 0, s2: 0, s1: 0, s0: 0, invalid: 0 };
  const aggMethod = {
    random: { cellsSum: 0, risky: 0, valid: 0, impact: 0 },
    adaptive: { cellsSum: 0, risky: 0, valid: 0, impact: 0 },
  };
  state.experiments.forEach((exp) => {
    const rm = computeMethodSummary(exp, 'random');
    const am = computeMethodSummary(exp, 'adaptive');
    totalImpact += rm.impact + am.impact;
    totalStopped += rm.stopped + am.stopped;
    totalCollisions += rm.collisions + am.collisions;
    aggMethod.random.cellsSum += rm.cellsMean;
    aggMethod.random.risky += rm.risky;
    aggMethod.random.valid += rm.valid;
    aggMethod.random.impact += rm.impact;
    aggMethod.adaptive.cellsSum += am.cellsMean;
    aggMethod.adaptive.risky += am.risky;
    aggMethod.adaptive.valid += am.valid;
    aggMethod.adaptive.impact += am.impact;
    exp.runs.forEach((r) => {
      const s = classifySeverity(exp, r);
      sevCounts[s.code] = (sevCounts[s.code] || 0) + 1;
    });
  });

  const validTotal = Math.max(1, totalRuns - totalInvalid);
  const randShare = (aggMethod.random.risky / Math.max(1, aggMethod.random.valid)) * 100;
  const adapShare = (aggMethod.adaptive.risky / Math.max(1, aggMethod.adaptive.valid)) * 100;
  const maxCellsAxis = Math.max(1, aggMethod.random.cellsSum, aggMethod.adaptive.cellsSum);
  const maxImpactAxis = Math.max(1, aggMethod.random.impact, aggMethod.adaptive.impact);

  const familyCards = state.experiments
    .map((exp) => {
      const rm = computeMethodSummary(exp, 'random');
      const am = computeMethodSummary(exp, 'adaptive');
      const famCollisions = rm.collisions + am.collisions;
      const famImpact = rm.impact + am.impact;
      const famStopped = rm.stopped + am.stopped;
      const famOther = Math.max(0, famCollisions - famImpact - famStopped);
      const impactPct = famCollisions ? (famImpact / famCollisions) * 100 : 0;
      const stoppedPct = famCollisions ? (famStopped / famCollisions) * 100 : 0;
      const otherPct = famCollisions ? (famOther / famCollisions) * 100 : 0;

      return `
      <div class="card">
        <div class="card-header">
          <div>
            <h2 class="card-title">${esc(exp.meta.title)}</h2>
            <p class="card-sub">${esc(exp.meta.subtitle)} · ${exp.runs.length}회</p>
          </div>
          <button class="btn btn-sm" type="button" data-goto-exp="${esc(exp.name)}">공간 탐색 →</button>
        </div>

        <div class="method-compare-grid">
          <div class="method-box random">
            <div class="method-box-title">무작위 탐색</div>
            <div class="method-box-big">${fmt(rm.cellsMean, 1)} <small>± ${fmt(rm.cellsSd, 1)} 칸</small></div>
            <div class="stat-line"><span>위험 비율</span><strong>${fmt(rm.riskyShare, 1)}%</strong></div>
            <div class="stat-line"><span>방문 셀</span><strong>${fmt(rm.visitedMean, 1)} / 125</strong></div>
          </div>
          <div class="method-box adaptive">
            <div class="method-box-title">적응형 탐색</div>
            <div class="method-box-big">${fmt(am.cellsMean, 1)} <small>± ${fmt(am.cellsSd, 1)} 칸</small></div>
            <div class="stat-line"><span>위험 비율</span><strong>${fmt(am.riskyShare, 1)}%</strong></div>
            <div class="stat-line"><span>방문 셀</span><strong>${fmt(am.visitedMean, 1)} / 125</strong></div>
          </div>
        </div>

        <div class="audit-bar-wrap">
          <div class="audit-bar-head">
            <span>충돌 유형 (${famCollisions}건)</span>
            <span class="kpi-note">주행 ${famImpact} · 정지 ${famStopped}</span>
          </div>
          <div class="stacked-bar" aria-label="충돌 유형 비율">
            ${impactPct > 0 ? `<div class="stacked-seg impact" style="width:${impactPct}%"></div>` : ''}
            ${stoppedPct > 0 ? `<div class="stacked-seg stopped" style="width:${stoppedPct}%"></div>` : ''}
            ${otherPct > 0 ? `<div class="stacked-seg other" style="width:${otherPct}%"></div>` : ''}
          </div>
        </div>
      </div>`;
    })
    .join('');

  const riskyPct = (totalRisky / validTotal) * 100;

  app.innerHTML = `
    <div class="page-hero">
      <div>
        <div class="hero-eyebrow">MAIN EXPERIMENT · 600 RUNS</div>
        <h1 class="hero-title">위험 시나리오 탐색 요약</h1>
      </div>
      <div class="hero-meta">2개 시나리오 · 시드 11 / 23 / 37 · 방법당 예산 50</div>
    </div>

    <div class="metric-strip">
      <div class="metric-cell">
        <div class="metric-cell-head"><span class="metric-dot" style="background:var(--accent); box-shadow:0 0 8px var(--accent-glow)"></span>총 본 실험 실행</div>
        <div class="metric-cell-val">${totalRuns}<small> 회</small></div>
        <div class="metric-cell-sub">유효 ${validTotal}건 · 무효 ${totalInvalid}건</div>
      </div>
      <div class="metric-cell">
        <div class="metric-cell-head"><span class="metric-dot" style="background:var(--risky); box-shadow:0 0 8px var(--risky-glow)"></span>위험 판정 실행</div>
        <div class="metric-cell-val">${totalRisky}<small> 회</small></div>
        <div class="metric-cell-sub">유효 실행 대비 ${fmt(riskyPct, 1)}%</div>
      </div>
      <div class="metric-cell">
        <div class="metric-cell-head"><span class="metric-dot" style="background:var(--near)"></span>충돌 유형 분해</div>
        <div class="metric-cell-val">${totalImpact}<small> 주행 / ${totalStopped} 정지</small></div>
        <div class="metric-cell-sub">총 접촉 ${totalCollisions}건 재측정</div>
      </div>
      <div class="metric-cell">
        <div class="metric-cell-head"><span class="metric-dot" style="background:var(--safe)"></span>적응형 위험 집중률</div>
        <div class="metric-cell-val" style="color:var(--accent)">${fmt(adapShare, 1)}<small>%</small></div>
        <div class="metric-cell-sub">무작위 ${fmt(randShare, 1)}% 대비 1.8×</div>
      </div>
    </div>

    <div class="grid cols-hero">
      <div class="card">
        <div class="card-header">
          <div>
            <h2 class="card-title">탐색 전략 3축 성능 비교</h2>
            <p class="card-sub">커버리지 · 위험 집중도 · 치명 충돌 발견 수</p>
          </div>
          <div class="chart-legend" style="margin:0;">
            <span><i class="legend-dot" style="background:var(--random)"></i>무작위</span>
            <span><i class="legend-dot" style="background:var(--accent); box-shadow:0 0 8px var(--accent-glow)"></i>적응형</span>
          </div>
        </div>
        <div class="axis-list">
          <div class="axis-bar-row">
            <div class="axis-bar-head"><span>고유 위험 셀 합계 (공간 커버리지)</span><strong>${fmt(aggMethod.random.cellsSum, 1)} vs ${fmt(aggMethod.adaptive.cellsSum, 1)}칸</strong></div>
            <div class="axis-pair">
              <div class="axis-track"><div class="axis-fill random" style="width:${(aggMethod.random.cellsSum / maxCellsAxis) * 100}%"></div></div>
              <div class="axis-track"><div class="axis-fill adaptive" style="width:${(aggMethod.adaptive.cellsSum / maxCellsAxis) * 100}%"></div></div>
            </div>
          </div>
          <div class="axis-bar-row">
            <div class="axis-bar-head"><span>위험 실행 비율 (탐색 집중도)</span><strong>${fmt(randShare, 1)}% vs ${fmt(adapShare, 1)}%</strong></div>
            <div class="axis-pair">
              <div class="axis-track"><div class="axis-fill random" style="width:${randShare}%"></div></div>
              <div class="axis-track"><div class="axis-fill adaptive" style="width:${adapShare}%"></div></div>
            </div>
          </div>
          <div class="axis-bar-row">
            <div class="axis-bar-head"><span>주행 중 충돌 발견 수 (치명 위험)</span><strong>${aggMethod.random.impact} vs ${aggMethod.adaptive.impact}건</strong></div>
            <div class="axis-pair">
              <div class="axis-track"><div class="axis-fill random" style="width:${(aggMethod.random.impact / maxImpactAxis) * 100}%"></div></div>
              <div class="axis-track"><div class="axis-fill adaptive" style="width:${(aggMethod.adaptive.impact / maxImpactAxis) * 100}%"></div></div>
            </div>
          </div>
        </div>
      </div>

      <div class="card">
        <div class="card-header">
          <div>
            <h2 class="card-title">통합 위험 심각도</h2>
            <p class="card-sub">4단계 공통 분류</p>
          </div>
        </div>
        <div class="donut-layout">
          ${severityDonutSVG(sevCounts, validTotal)}
          <div class="kv-table">
            <div class="kv-key"><i class="legend-dot" style="background:#F43F5E"></i>3단계 · 주행 충돌</div>
            <div class="kv-val">${sevCounts.s3}건</div>
            <div class="kv-key"><i class="legend-dot" style="background:#F59E0B"></i>2단계 · 위반·접촉</div>
            <div class="kv-val">${sevCounts.s2}건</div>
            <div class="kv-key"><i class="legend-dot" style="background:#EAB308"></i>1단계 · 근접 위험</div>
            <div class="kv-val">${sevCounts.s1}건</div>
            <div class="kv-key"><i class="legend-dot" style="background:#10B981"></i>0단계 · 안전</div>
            <div class="kv-val">${sevCounts.s0}건</div>
          </div>
        </div>
      </div>
    </div>

    <div class="grid cols-2">${familyCards}</div>
  `;

  app.querySelectorAll('button[data-goto-exp]').forEach((btn) => {
    btn.onclick = () => {
      selectExperiment(btn.dataset.gotoExp);
      location.hash = '#explorer';
    };
  });
}

// =========================================================================
// PAGE 2: RISK EXPLORER (위험 공간 탐색)
// =========================================================================
function buildHeatmapSVG(exp, method, xKey, yKey, sliceKey, sliceBin) {
  const cells = cellsPerDim(exp);
  const [x0, x1] = paramBounds(exp, xKey);
  const [y0, y1] = paramBounds(exp, yKey);
  const [z0, z1] = sliceKey ? paramBounds(exp, sliceKey) : [0, 1];

  const filtered = exp.runs.filter((r) => {
    if (r.risk_classification === 'invalid') return false;
    if (method !== 'all' && r.method !== method) return false;
    if (sliceKey && sliceBin !== 'all') {
      const zv = Number(r[`param_${sliceKey}`]);
      const bin = Math.min(cells - 1, Math.max(0, Math.floor(((zv - z0) / (z1 - z0)) * cells)));
      if (bin !== Number(sliceBin)) return false;
    }
    return true;
  });

  const bins = {};
  filtered.forEach((r) => {
    const xv = Number(r[`param_${xKey}`]);
    const yv = Number(r[`param_${yKey}`]);
    const i = Math.min(cells - 1, Math.max(0, Math.floor(((xv - x0) / (x1 - x0)) * cells)));
    const j = Math.min(cells - 1, Math.max(0, Math.floor(((yv - y0) / (y1 - y0)) * cells)));
    const key = `${i},${j}`;
    if (!bins[key]) bins[key] = { runs: [], risky: 0 };
    bins[key].runs.push(r);
    if (r.risk_classification === 'risky') bins[key].risky += 1;
  });

  const W = 440, H = 340, L = 58, B = 48, T = 12, R = 14;
  const cw = (W - L - R) / cells;
  const ch = (H - B - T) / cells;

  let svg = `<div class="chart-glass-wrap"><svg viewBox="0 0 ${W} ${H}" width="100%" class="heatmap-svg" data-method="${esc(method)}">
    <defs>
      <linearGradient id="cellMicroGrad" x1="0" y1="0" x2="0" y2="1">
        <stop offset="0%" stop-color="#FFFFFF" stop-opacity="0.06"/>
        <stop offset="100%" stop-color="#000000" stop-opacity="0.10"/>
      </linearGradient>
    </defs>`;

  for (let i = 0; i < cells; i += 1) {
    for (let j = 0; j < cells; j += 1) {
      const b = bins[`${i},${j}`];
      const x = L + i * cw;
      const y = H - B - (j + 1) * ch;
      const isSelected =
        state.selectedCell &&
        state.selectedCell.method === method &&
        state.selectedCell.i === i &&
        state.selectedCell.j === j;
      const xMin = x0 + ((x1 - x0) * i) / cells;
      const xMax = x0 + ((x1 - x0) * (i + 1)) / cells;
      const yMin = y0 + ((y1 - y0) * j) / cells;
      const yMax = y0 + ((y1 - y0) * (j + 1)) / cells;

      if (!b) {
        svg += `<rect x="${x + 2.5}" y="${y + 2.5}" width="${cw - 5}" height="${ch - 5}" rx="7"
          fill="rgba(148, 163, 184, 0.05)" stroke="var(--border)" stroke-dasharray="4 3"
          data-tip="${esc(`${PARAM_SHORT[xKey]}: ${fmt(xMin, 1)}~${fmt(xMax, 1)}<br>${PARAM_SHORT[yKey]}: ${fmt(yMin, 1)}~${fmt(yMax, 1)}<br>미실행 구간`)}" />`;
        continue;
      }
      const n = b.runs.length;
      const rate = b.risky / n;
      const fill = rate === 0 ? COLORS.safe : rate < 0.5 ? COLORS.near : COLORS.risky;
      const opacity = rate === 0 ? 0.22 : 0.24 + 0.56 * rate;
      const textFill = rate >= 0.55 ? '#FFFFFF' : 'var(--ink)';
      const tip = `${LABEL_METHOD[method]} · ${b.risky}/${n} 위험 (${fmt(rate * 100, 0)}%)<br>${PARAM_SHORT[xKey]}: ${fmt(xMin, 1)}~${fmt(xMax, 1)}<br>${PARAM_SHORT[yKey]}: ${fmt(yMin, 1)}~${fmt(yMax, 1)}<br>클릭하여 실행 목록 보기`;

      svg += `<rect class="hm-cell ${isSelected ? 'selected' : ''}"
        x="${x + 2.5}" y="${y + 2.5}" width="${cw - 5}" height="${ch - 5}" rx="7"
        fill="${fill}" fill-opacity="${opacity.toFixed(2)}" stroke="rgba(255,255,255,0.10)" stroke-width="1"
        data-method="${esc(method)}" data-i="${i}" data-j="${j}" data-tip="${esc(tip)}" />`;
      svg += `<rect x="${x + 2.5}" y="${y + 2.5}" width="${cw - 5}" height="${ch - 5}" rx="7"
        fill="url(#cellMicroGrad)" pointer-events="none" />`;
      svg += `<text x="${x + cw / 2}" y="${y + ch / 2 + 4}" text-anchor="middle" font-size="12" font-weight="600" fill="${textFill}" pointer-events="none">${b.risky}/${n}</text>`;
    }
  }

  for (let i = 0; i <= cells; i += 1) {
    svg += `<text x="${L + i * cw}" y="${H - B + 18}" text-anchor="middle" font-size="11" fill="var(--muted)">${fmt(x0 + ((x1 - x0) * i) / cells, 1)}</text>`;
    svg += `<text x="${L - 8}" y="${H - B - i * ch + 4}" text-anchor="end" font-size="11" fill="var(--muted)">${fmt(y0 + ((y1 - y0) * i) / cells, 1)}</text>`;
  }

  svg += `<text x="${L + (W - L - R) / 2}" y="${H - 8}" text-anchor="middle" font-size="12" font-weight="600" fill="var(--ink-secondary)">${esc(PARAM_LABEL[xKey] || xKey)}</text>`;
  svg += `<text x="16" y="${T + (H - B - T) / 2}" text-anchor="middle" font-size="12" font-weight="600" fill="var(--ink-secondary)" transform="rotate(-90 16 ${T + (H - B - T) / 2})">${esc(PARAM_LABEL[yKey] || yKey)}</text>`;
  svg += '</svg></div>';
  return { svg, bins, count: filtered.length };
}

function buildDiscoveryCurveSVG(exp) {
  const curves = exp.summary?.discovery_curves || {};
  const entries = Object.entries(curves).filter(([k]) => !k.startsWith('grid'));
  const maxX = Math.max(1, ...entries.map(([, c]) => c.length));
  const maxY = Math.max(5, ...entries.map(([, c]) => Math.max(0, ...c))) + 2;

  const W = 760, H = 280, L = 52, B = 42, T = 16, R = 20;
  const px = (i) => L + (i / maxX) * (W - L - R);
  const py = (v) => H - B - (v / maxY) * (H - B - T);

  let svg = `<div class="chart-glass-wrap"><svg viewBox="0 0 ${W} ${H}" width="100%" class="curve-svg">
    <defs>
      <linearGradient id="adapAreaGrad" x1="0" y1="0" x2="0" y2="1">
        <stop offset="0%" stop-color="#2563EB" stop-opacity="0.30"/>
        <stop offset="100%" stop-color="#2563EB" stop-opacity="0.0"/>
      </linearGradient>
      <filter id="blueBloom" x="-20%" y="-20%" width="140%" height="140%">
        <feGaussianBlur stdDeviation="3.2" result="blur"/>
        <feMerge>
          <feMergeNode in="blur"/>
          <feMergeNode in="SourceGraphic"/>
        </feMerge>
      </filter>
    </defs>`;

  // Horizontal grid lines
  const yStep = Math.max(1, Math.ceil(maxY / 5));
  for (let v = 0; v <= maxY; v += yStep) {
    svg += `<line x1="${L}" y1="${py(v)}" x2="${W - R}" y2="${py(v)}" stroke="var(--border)" stroke-dasharray="3 3"/>`;
    svg += `<text x="${L - 8}" y="${py(v) + 4}" text-anchor="end" font-size="11" fill="var(--muted)">${v}</text>`;
  }
  for (let i = 0; i <= maxX; i += Math.max(1, Math.ceil(maxX / 5))) {
    svg += `<text x="${px(i)}" y="${H - B + 18}" text-anchor="middle" font-size="11" fill="var(--muted)">${i}</text>`;
  }
  svg += `<line x1="${L}" y1="${H - B}" x2="${W - R}" y2="${H - B}" stroke="var(--border-strong)"/>`;
  svg += `<line x1="${L}" y1="${T}" x2="${L}" y2="${H - B}" stroke="var(--border-strong)"/>`;

  const methodSeries = {};
  ['random', 'adaptive'].forEach((method) => {
    const cs = entries.filter(([k]) => k.startsWith(`${method}/`)).map(([, c]) => c);
    if (!cs.length) return;
    const n = Math.min(...cs.map((c) => c.length));
    const avg = Array.from({ length: n }, (_, i) => mean(cs.map((c) => c[i])));
    const lo = Array.from({ length: n }, (_, i) => Math.min(...cs.map((c) => c[i])));
    const hi = Array.from({ length: n }, (_, i) => Math.max(...cs.map((c) => c[i])));
    methodSeries[method] = { avg, lo, hi, n };

    // Min-Max shaded band
    const upper = hi.map((v, i) => `${i ? 'L' : 'M'}${px(i + 1)},${py(v)}`).join(' ');
    const lower = lo
      .slice()
      .reverse()
      .map((v, idx) => `L${px(n - idx)},${py(v)}`)
      .join(' ');
    svg += `<path d="${upper} ${lower} Z" fill="${COLORS[method]}" fill-opacity="0.13"/>`;

    // Mean line + glow
    const path = avg.map((v, i) => `${i ? 'L' : 'M'}${px(i + 1)},${py(v)}`).join(' ');
    if (method === 'adaptive' && n > 0) {
      svg += `<path d="${path} L${px(n)},${H - B} L${px(1)},${H - B} Z" fill="url(#adapAreaGrad)"/>`;
    }
    svg += `<path d="${path}" fill="none" stroke="${COLORS[method]}" stroke-width="2.8" ${method === 'random' ? 'stroke-dasharray="7 4"' : 'filter="url(#blueBloom)"'}/>`;
    if (n > 0) {
      svg += `<circle cx="${px(n)}" cy="${py(avg[n - 1])}" r="4.5" fill="${COLORS[method]}" stroke="var(--surface)" stroke-width="2"/>`;
    }
  });

  // Interactive hover columns every 1 step
  const maxN = Math.max(methodSeries.random?.n || 0, methodSeries.adaptive?.n || 0);
  const colW = (W - L - R) / Math.max(1, maxX);
  for (let idx = 0; idx < maxN; idx += 1) {
    const rAvg = methodSeries.random?.avg[idx];
    const aAvg = methodSeries.adaptive?.avg[idx];
    const tip = `예산 <strong>${idx + 1}회</strong> 시점<br>무작위 평균: <strong>${fmt(rAvg, 1)}칸</strong> (${fmt(methodSeries.random?.lo[idx], 0)}~${fmt(methodSeries.random?.hi[idx], 0)})<br>적응형 평균: <strong>${fmt(aAvg, 1)}칸</strong> (${fmt(methodSeries.adaptive?.lo[idx], 0)}~${fmt(methodSeries.adaptive?.hi[idx], 0)})`;
    svg += `<rect x="${px(idx + 1) - colW / 2}" y="${T}" width="${colW}" height="${H - B - T}" fill="transparent" data-tip="${esc(tip)}"/>`;
  }

  svg += `<text x="${L + (W - L - R) / 2}" y="${H - 6}" text-anchor="middle" font-size="12" font-weight="600" fill="var(--ink-secondary)">누적 시뮬레이션 실행 수 (예산)</text>`;
  svg += `<text x="15" y="${T + (H - B - T) / 2}" text-anchor="middle" font-size="12" font-weight="600" fill="var(--ink-secondary)" transform="rotate(-90 15 ${T + (H - B - T) / 2})">고유 위험 셀 수</text>`;
  svg += '</svg></div>';
  return svg;
}

function renderExplorer() {
  renderTopbarControls(true);
  const exp = getSelectedExp();
  if (!exp) {
    app.innerHTML = '<div class="card empty-state">표시할 본 실험 데이터가 없습니다.</div>';
    return;
  }

  const keys = paramKeys(exp);
  if (!keys.includes(state.xKey)) state.xKey = keys[0];
  if (!keys.includes(state.yKey) || state.yKey === state.xKey) {
    state.yKey = keys.find((k) => k !== state.xKey) || keys[0];
  }
  const sliceKey = keys.find((k) => k !== state.xKey && k !== state.yKey) || null;
  const cells = cellsPerDim(exp);

  let sliceOptions = '<option value="all">전체 구간 합산</option>';
  if (sliceKey) {
    const [z0, z1] = paramBounds(exp, sliceKey);
    for (let b = 0; b < cells; b += 1) {
      const a = z0 + ((z1 - z0) * b) / cells;
      const c = z0 + ((z1 - z0) * (b + 1)) / cells;
      sliceOptions += `<option value="${b}" ${String(state.sliceBin) === String(b) ? 'selected' : ''}>${b + 1}구간 (${fmt(a, 1)} ~ ${fmt(c, 1)})</option>`;
    }
  }

  const heatmapBinsByMethod = {};
  let mapsHtml = '';
  if (state.explorerView === 'split') {
    const rMap = buildHeatmapSVG(exp, 'random', state.xKey, state.yKey, sliceKey, state.sliceBin);
    const aMap = buildHeatmapSVG(exp, 'adaptive', state.xKey, state.yKey, sliceKey, state.sliceBin);
    heatmapBinsByMethod.random = rMap.bins;
    heatmapBinsByMethod.adaptive = aMap.bins;
    mapsHtml = `
      <div class="grid cols-2">
        <div class="card">
          <div class="card-header">
            <div>
              <h2 class="card-title">무작위 탐색 (Random)</h2>
              <p class="card-sub">유효 실행 ${rMap.count}건 · 공간 전체를 균일하게 탐색</p>
            </div>
            ${badge('invalid', '균일 분포')}
          </div>
          ${rMap.svg}
        </div>
        <div class="card">
          <div class="card-header">
            <div>
              <h2 class="card-title">적응형 탐색 (Adaptive)</h2>
              <p class="card-sub">유효 실행 ${aMap.count}건 · 위험 셀 중심 집중 세분화</p>
            </div>
            ${badge('accent', '집중 탐색')}
          </div>
          ${aMap.svg}
        </div>
      </div>`;
  } else {
    const single = buildHeatmapSVG(exp, state.explorerView, state.xKey, state.yKey, sliceKey, state.sliceBin);
    heatmapBinsByMethod[state.explorerView] = single.bins;
    mapsHtml = `
      <div class="card">
        <div class="card-header">
          <div>
            <h2 class="card-title">위험 지도 · ${LABEL_METHOD[state.explorerView]}</h2>
            <p class="card-sub">유효 실행 ${single.count}건 · 셀을 클릭하면 오른쪽 패널에서 개별 실행을 확인할 수 있습니다.</p>
          </div>
        </div>
        <div style="max-width:560px; margin:0 auto;">${single.svg}</div>
      </div>`;
  }

  const drillHtml = renderDrilldownPanel(exp);

  app.innerHTML = `
    <div class="page-hero">
      <div>
        <div class="hero-eyebrow">PARAMETER SPACE · ${cells}×${cells}×${cells} GRID</div>
        <h1 class="hero-title">위험 공간 탐색</h1>
      </div>
      <div class="hero-meta">${esc(exp.meta.short_title)} · ${esc(exp.meta.subtitle)}</div>
    </div>

    <div class="card">
      <div class="toolbar">
        <div class="control-group">
          <span>보기 방식</span>
          <div class="segmented">
            <button type="button" class="${state.explorerView === 'split' ? 'active' : ''}" data-view="split">나란히 비교</button>
            <button type="button" class="${state.explorerView === 'random' ? 'active' : ''}" data-view="random">무작위</button>
            <button type="button" class="${state.explorerView === 'adaptive' ? 'active' : ''}" data-view="adaptive">적응형</button>
            <button type="button" class="${state.explorerView === 'all' ? 'active' : ''}" data-view="all">합산</button>
          </div>
        </div>
        <label class="control-group">가로축
          <select id="xKeySel">${keys.map((k) => `<option value="${k}" ${k === state.xKey ? 'selected' : ''}>${esc(PARAM_LABEL[k] || k)}</option>`).join('')}</select>
        </label>
        <label class="control-group">세로축
          <select id="yKeySel">${keys.map((k) => `<option value="${k}" ${k === state.yKey ? 'selected' : ''}>${esc(PARAM_LABEL[k] || k)}</option>`).join('')}</select>
        </label>
        ${sliceKey ? `<label class="control-group">${esc(PARAM_SHORT[sliceKey] || sliceKey)} 구간
          <select id="sliceSel">${sliceOptions}</select>
        </label>` : ''}
      </div>
      <div class="chart-legend" style="margin-top:12px;">
        <span><i class="legend-dot" style="background:var(--safe)"></i>안전 (0%)</span>
        <span><i class="legend-dot" style="background:var(--near)"></i>일부 위험 (1~49%)</span>
        <span><i class="legend-dot" style="background:var(--risky)"></i>고위험 (50% 이상)</span>
        <span><i class="legend-dot" style="border:1px dashed var(--border-strong)"></i>미실행 구간</span>
        <span style="margin-left:auto">셀 숫자는 <strong>위험 실행 / 전체 유효 실행</strong>입니다.</span>
      </div>
    </div>

    <div class="grid split-explorer">
      <div class="grid" style="gap:16px;">
        ${mapsHtml}
        <div class="card">
          <div class="card-header">
            <div>
              <h2 class="card-title">예산 대비 고유 위험 셀 발견 곡선</h2>
              <p class="card-sub">시드 11·23·37 평균선과 최소~최대 범위 음영입니다. 그래프 위에 마우스를 올리면 예산별 수치를 확인할 수 있습니다.</p>
            </div>
          </div>
          ${buildDiscoveryCurveSVG(exp)}
          <div class="chart-legend">
            <span><i class="legend-dot" style="background:var(--adaptive)"></i>적응형 탐색 (실선 = 평균, 음영 = 시드 범위)</span>
            <span><i class="legend-dot" style="background:var(--random)"></i>무작위 탐색 (점선 = 평균, 음영 = 시드 범위)</span>
          </div>
        </div>
      </div>

      <div class="card" id="drillPanel">${drillHtml}</div>
    </div>
  `;

  // Bind controls
  app.querySelectorAll('button[data-view]').forEach((btn) => {
    btn.onclick = () => {
      state.explorerView = btn.dataset.view;
      state.selectedCell = null;
      renderExplorer();
    };
  });
  document.getElementById('xKeySel').onchange = (e) => {
    state.xKey = e.target.value;
    if (state.yKey === state.xKey) state.yKey = keys.find((k) => k !== state.xKey);
    state.sliceBin = 'all';
    state.selectedCell = null;
    renderExplorer();
  };
  document.getElementById('yKeySel').onchange = (e) => {
    state.yKey = e.target.value;
    if (state.xKey === state.yKey) state.xKey = keys.find((k) => k !== state.yKey);
    state.sliceBin = 'all';
    state.selectedCell = null;
    renderExplorer();
  };
  const sliceEl = document.getElementById('sliceSel');
  if (sliceEl) {
    sliceEl.onchange = (e) => {
      state.sliceBin = e.target.value;
      state.selectedCell = null;
      renderExplorer();
    };
  }

  // Bind cell clicks & tooltips
  app.querySelectorAll('.hm-cell').forEach((cellEl) => {
    cellEl.onclick = () => {
      const m = cellEl.dataset.method;
      const i = Number(cellEl.dataset.i);
      const j = Number(cellEl.dataset.j);
      const bucket = heatmapBinsByMethod[m]?.[`${i},${j}`];
      if (!bucket) return;
      state.selectedCell = { method: m, i, j, runs: bucket.runs };
      renderExplorer();
    };
  });

  bindSvgTooltips(app);
  bindDrilldownClicks(exp);
}

function renderDrilldownPanel(exp) {
  if (!state.selectedCell) {
    return `
      <div class="card-header">
        <div>
          <h2 class="card-title">선택된 격자 셀</h2>
          <p class="card-sub">왼쪽 위험 지도에서 칸을 클릭하세요.</p>
        </div>
      </div>
      <div class="empty-state">
        지도에서 원하는 파라미터 구간을 클릭하면<br>
        해당 칸에 포함된 실행 목록과 충돌 유형을<br>
        바로 확인할 수 있습니다.
      </div>`;
  }
  const { method, i, j, runs } = state.selectedCell;
  const sorted = [...runs].sort(
    (a, b) =>
      (a.risk_classification === 'risky' ? 0 : 1) - (b.risk_classification === 'risky' ? 0 : 1) ||
      Number(a.minimum_distance_m || 99) - Number(b.minimum_distance_m || 99)
  );
  return `
    <div class="card-header">
      <div>
        <h2 class="card-title">${LABEL_METHOD[method]} · 셀 (${i + 1}, ${j + 1})</h2>
        <p class="card-sub">총 ${sorted.length}건 · 위험 ${sorted.filter((r) => r.risk_classification === 'risky').length}건</p>
      </div>
      <button class="btn btn-sm btn-ghost" type="button" id="clearCellBtn">해제</button>
    </div>
    <div class="drill-list">
      ${sorted
        .map((r) => {
          const ci = contactInfo(exp, r);
          const cText =
            r.collision !== 'True'
              ? '충돌 없음'
              : ci
              ? `${LABEL_CONTACT[ci.type] || '접촉'} (${fmt(ci.speed, 2)} m/s)`
              : '접촉 기록';
          return `
          <div class="drill-item" data-open-run="${esc(runKey(r))}">
            <div class="drill-item-top">
              <strong>시드 ${esc(r.seed)} · #${esc(r.index)}</strong>
              ${badge(r.risk_classification, LABEL_RISK[r.risk_classification] || r.risk_classification)}
            </div>
            <div class="drill-item-meta">최소 거리 ${fmt(r.minimum_distance_m)} m · ${esc(cText)}</div>
          </div>`;
        })
        .join('')}
    </div>`;
}

function bindDrilldownClicks(exp) {
  const clearBtn = document.getElementById('clearCellBtn');
  if (clearBtn) {
    clearBtn.onclick = () => {
      state.selectedCell = null;
      renderExplorer();
    };
  }
  app.querySelectorAll('.drill-item[data-open-run]').forEach((el) => {
    el.onclick = () => {
      const [m, s, r] = el.dataset.openRun.split('/');
      openRunDrawer(exp, m, s, r);
    };
  });
}

function bindSvgTooltips(root) {
  root.querySelectorAll('[data-tip]').forEach((el) => {
    el.addEventListener('mouseenter', (e) => showTooltip(e, el.dataset.tip));
    el.addEventListener('mousemove', moveTooltip);
    el.addEventListener('mouseleave', hideTooltip);
  });
}

// =========================================================================
// PAGE 3: SCENARIO INSPECTOR (위험 장면 분석)
// =========================================================================
function renderInspector() {
  renderTopbarControls(true);
  const exp = getSelectedExp();
  if (!exp) {
    app.innerHTML = '<div class="card empty-state">표시할 본 실험 데이터가 없습니다.</div>';
    return;
  }

  const keys = paramKeys(exp);
  const isDilemma = exp.runs.some((r) => r.dilemma_outcome);
  const recordedCount = Object.keys(exp.recorded_runs || {}).length;

  let rows = exp.runs.filter((r) => {
    if (state.filterMethod !== 'all' && r.method !== state.filterMethod) return false;
    if (state.filterSeverity !== 'all' && classifySeverity(exp, r).code !== state.filterSeverity) return false;
    if (state.onlyWithVideo && !exp.recorded_runs?.[runKey(r)]) return false;
    return true;
  });

  rows.sort((a, b) => {
    if (state.sortBy === 'index') {
      return Number(a.seed) - Number(b.seed) || Number(a.index) - Number(b.index);
    }
    if (state.sortBy === 'speed') {
      return Number(b.param_ego_speed_mps || 0) - Number(a.param_ego_speed_mps || 0);
    }
    if (state.sortBy === 'contact_speed') {
      const sa = contactInfo(exp, a)?.speed ?? -1;
      const sb = contactInfo(exp, b)?.speed ?? -1;
      return sb - sa;
    }
    // default: risk_dist
    const rank = { risky: 0, safe: 1, invalid: 2 };
    return (
      (rank[a.risk_classification] ?? 9) - (rank[b.risk_classification] ?? 9) ||
      Number(a.minimum_distance_m || 999) - Number(b.minimum_distance_m || 999)
    );
  });

  const pageSize = 25;
  const totalPages = Math.max(1, Math.ceil(rows.length / pageSize));
  state.pageNum = Math.min(totalPages, Math.max(1, state.pageNum));
  const slice = rows.slice((state.pageNum - 1) * pageSize, state.pageNum * pageSize);

  const compareHtml = renderComparePanel(exp, keys, isDilemma);

  app.innerHTML = `
    <div class="page-hero">
      <div>
        <div class="hero-eyebrow">SCENARIO INSPECTOR · ${exp.runs.length} RUNS</div>
        <h1 class="hero-title">위험 장면 분석</h1>
      </div>
      <div class="hero-meta">${esc(exp.meta.short_title)} · 조건 일치 ${rows.length}건</div>
    </div>

    <div class="card" style="padding:14px 18px;">
      <div class="toolbar">
        <label class="control-group">심각도
          <select id="fSeverity">
            <option value="all" ${state.filterSeverity === 'all' ? 'selected' : ''}>전체</option>
            <option value="s3" ${state.filterSeverity === 's3' ? 'selected' : ''}>3단계 · 주행 충돌</option>
            <option value="s2" ${state.filterSeverity === 's2' ? 'selected' : ''}>2단계 · 위반·정지 접촉</option>
            <option value="s1" ${state.filterSeverity === 's1' ? 'selected' : ''}>1단계 · 근접 위험</option>
            <option value="s0" ${state.filterSeverity === 's0' ? 'selected' : ''}>0단계 · 안전</option>
            <option value="invalid" ${state.filterSeverity === 'invalid' ? 'selected' : ''}>무효</option>
          </select>
        </label>
        <label class="control-group">방법
          <select id="fMethod">
            <option value="all" ${state.filterMethod === 'all' ? 'selected' : ''}>전체</option>
            <option value="random" ${state.filterMethod === 'random' ? 'selected' : ''}>무작위 탐색</option>
            <option value="adaptive" ${state.filterMethod === 'adaptive' ? 'selected' : ''}>적응형 탐색</option>
          </select>
        </label>
        <label class="control-group">정렬
          <select id="fSort">
            <option value="risk_dist" ${state.sortBy === 'risk_dist' ? 'selected' : ''}>위험·최소 거리순</option>
            <option value="contact_speed" ${state.sortBy === 'contact_speed' ? 'selected' : ''}>접촉 속도순</option>
            <option value="speed" ${state.sortBy === 'speed' ? 'selected' : ''}>자차 속도순</option>
            <option value="index" ${state.sortBy === 'index' ? 'selected' : ''}>시드·번호순</option>
          </select>
        </label>
        ${recordedCount ? `<button type="button" id="fOnlyVideo" class="btn btn-sm ${state.onlyWithVideo ? 'btn-primary' : ''}">▶ 녹화 영상만 (${recordedCount})</button>` : ''}
        <span class="kpi-note" style="margin-left:auto"><strong>${rows.length}</strong> / ${exp.runs.length}건</span>
      </div>
    </div>

    ${compareHtml}

    <div class="card">
      <div class="card-header">
        <div>
          <h2 class="card-title">실행 목록</h2>
        </div>
      </div>
      <div class="table-wrap">
        <table>
          <thead>
            <tr>
              <th style="width:36px">비교</th>
              <th>심각도 등급</th>
              <th>탐색 방법</th>
              <th>시드 / 번호</th>
              ${keys.map((k) => `<th>${esc(PARAM_SHORT[k] || k)}</th>`).join('')}
              <th>최소 거리</th>
              <th>충돌 유형</th>
              <th>접촉 속도</th>
              ${isDilemma ? '<th>신호 결과</th><th>적색 진입</th>' : ''}
            </tr>
          </thead>
          <tbody>
            ${slice.length ? slice.map((r) => {
              const rk = runKey(r);
              const checked = state.compareKeys.includes(rk);
              const ci = contactInfo(exp, r);
              const sev = classifySeverity(exp, r);
              const hasClip = Boolean(exp.recorded_runs?.[rk]);
              let cBadge = '—';
              if (r.risk_classification !== 'invalid') {
                if (r.collision !== 'True') cBadge = '<span class="kpi-note">없음</span>';
                else if (ci?.type === 'impact') cBadge = badge('risky', '주행 중 충돌');
                else if (ci?.type === 'stopped_contact') cBadge = badge('near', '정지 차량 접촉');
                else cBadge = badge('invalid', '재측정 미재현');
              }
              return `
              <tr class="clickable ${checked ? 'selected-row' : ''}" data-run="${esc(rk)}">
                <td onclick="event.stopPropagation()">
                  <input type="checkbox" class="cmp-check" data-key="${esc(rk)}" ${checked ? 'checked' : ''} aria-label="비교 선택">
                </td>
                <td>${badge(sev.badge, sev.tier)} ${hasClip ? badge('accent', '▶ 영상') : ''}</td>
                <td>${esc(LABEL_METHOD[r.method] || r.method)}</td>
                <td>시드 ${esc(r.seed)} · #${esc(r.index)}</td>
                ${keys.map((k) => `<td>${fmt(r[`param_${k}`])}</td>`).join('')}
                <td>${r.risk_classification === 'invalid' ? '—' : `${fmt(r.minimum_distance_m)} m`}</td>
                <td>${cBadge}</td>
                <td>${ci && ci.speed != null ? `${fmt(ci.speed)} m/s` : '—'}</td>
                ${isDilemma ? `<td>${esc(LABEL_DILEMMA[r.dilemma_outcome] || '—')}</td><td>${r.red_light_violation === 'True' ? badge('risky', '위반') : r.red_light_violation === 'False' ? '없음' : '—'}</td>` : ''}
              </tr>`;
            }).join('') : `<tr><td colspan="12" class="empty-state">조건에 맞는 실행 기록이 없습니다.</td></tr>`}
          </tbody>
        </table>
      </div>
      <div class="pager">
        <span>${rows.length ? `${(state.pageNum - 1) * pageSize + 1}–${Math.min(rows.length, state.pageNum * pageSize)} / 총 ${rows.length}건` : '0건'}</span>
        <div class="toolbar">
          <button class="btn btn-sm" id="prevPage" type="button" ${state.pageNum <= 1 ? 'disabled' : ''}>이전</button>
          <span>${state.pageNum} / ${totalPages}</span>
          <button class="btn btn-sm" id="nextPage" type="button" ${state.pageNum >= totalPages ? 'disabled' : ''}>다음</button>
        </div>
      </div>
    </div>
  `;

  // Bind filters
  const bind = (id, field) => {
    const el = document.getElementById(id);
    if (el) el.onchange = (e) => { state[field] = e.target.value; state.pageNum = 1; renderInspector(); };
  };
  bind('fMethod', 'filterMethod');
  bind('fSeverity', 'filterSeverity');
  bind('fSort', 'sortBy');
  const onlyVidBtn = document.getElementById('fOnlyVideo');
  if (onlyVidBtn) {
    onlyVidBtn.onclick = () => {
      state.onlyWithVideo = !state.onlyWithVideo;
      state.pageNum = 1;
      renderInspector();
    };
  }

  document.getElementById('prevPage').onclick = () => { state.pageNum -= 1; renderInspector(); };
  document.getElementById('nextPage').onclick = () => { state.pageNum += 1; renderInspector(); };

  app.querySelectorAll('tr.clickable[data-run]').forEach((tr) => {
    tr.onclick = () => {
      const [m, s, r] = tr.dataset.run.split('/');
      openRunDrawer(exp, m, s, r);
    };
  });

  app.querySelectorAll('.cmp-check').forEach((chk) => {
    chk.onchange = () => {
      const key = chk.dataset.key;
      if (chk.checked) {
        if (state.compareKeys.length >= 2) state.compareKeys.shift();
        state.compareKeys.push(key);
      } else {
        state.compareKeys = state.compareKeys.filter((k) => k !== key);
      }
      renderInspector();
    };
  });

  const clearCmp = document.getElementById('clearCompareBtn');
  if (clearCmp) {
    clearCmp.onclick = () => {
      state.compareKeys = [];
      renderInspector();
    };
  }
}

function renderComparePanel(exp, keys, isDilemma) {
  if (!state.compareKeys.length) return '';
  const selected = state.compareKeys
    .map((k) => exp.runs.find((r) => runKey(r) === k))
    .filter(Boolean);
  if (selected.length === 1) {
    const r = selected[0];
    return `
      <div class="compare-panel">
        <div class="toolbar" style="justify-content:space-between">
          <div><strong>비교 모드:</strong> 1건 선택됨 (${LABEL_METHOD[r.method]} 시드 ${r.seed} #${r.index}) — 비교할 다른 행을 1건 더 체크하세요.</div>
          <button class="btn btn-sm btn-ghost" id="clearCompareBtn" type="button">선택 해제</button>
        </div>
      </div>`;
  }
  const [a, b] = selected;
  const ca = contactInfo(exp, a);
  const cb = contactInfo(exp, b);
  const items = [
    { label: '위험 판정', va: LABEL_RISK[a.risk_classification], vb: LABEL_RISK[b.risk_classification] },
    ...keys.map((k) => ({ label: PARAM_SHORT[k] || k, va: fmt(a[`param_${k}`]), vb: fmt(b[`param_${k}`]) })),
    { label: '최소 중심 거리', va: `${fmt(a.minimum_distance_m)} m`, vb: `${fmt(b.minimum_distance_m)} m` },
    { label: '접촉 속도', va: ca ? `${fmt(ca.speed)} m/s` : '없음', vb: cb ? `${fmt(cb.speed)} m/s` : '없음' },
  ];
  if (isDilemma) {
    items.push({ label: '신호 결과', va: LABEL_DILEMMA[a.dilemma_outcome] || '—', vb: LABEL_DILEMMA[b.dilemma_outcome] || '—' });
  }
  return `
    <div class="compare-panel">
      <div class="toolbar" style="justify-content:space-between">
        <div>
          <strong>2개 실행 나란히 비교</strong> ·
          <span class="badge accent">A</span> ${LABEL_METHOD[a.method]} 시드 ${a.seed} #${a.index}
          vs
          <span class="badge near">B</span> ${LABEL_METHOD[b.method]} 시드 ${b.seed} #${b.index}
        </div>
        <button class="btn btn-sm btn-ghost" id="clearCompareBtn" type="button">비교 닫기</button>
      </div>
      <div class="diff-grid">
        ${items.map((it) => `
          <div class="diff-box">
            <div class="diff-box-label">${esc(it.label)}</div>
            <div class="diff-box-vals">A: ${esc(it.va)} <span style="color:var(--muted)">|</span> B: ${esc(it.vb)}</div>
          </div>`).join('')}
      </div>
    </div>`;
}

// ---- Slide-over Run Detail Drawer ----
async function openRunDrawer(exp, method, seed, run) {
  const drawer = document.getElementById('detailDrawer');
  const backdrop = document.getElementById('drawerBackdrop');
  const kicker = document.getElementById('drawerKicker');
  const title = document.getElementById('drawerTitle');
  const body = document.getElementById('drawerBody');

  const seedNum = seed.replace('seed_', '');
  const runNum = Number(run.replace('run_', ''));
  kicker.textContent = `${exp.meta.short_title} · ${LABEL_METHOD[method] || method}`;
  title.textContent = `시드 ${seedNum} · 실행 #${runNum}`;
  body.innerHTML = '<div class="empty-state">상세 계측 기록을 불러오는 중입니다...</div>';

  drawer.classList.remove('hidden');
  backdrop.classList.remove('hidden');

  try {
    const data = await fetchJSON(`/api/run/${exp.name}/${method}/${seed}/${run}`);
    const rec = data.record || {};
    const safety = rec.safety_result || {};
    const dilemma = rec.dilemma_result || null;
    const yieldRes = rec.yield_result || null;
    const row = exp.runs.find((r) => runKey(r) === `${method}/${seed}/${run}`) || {};
    const ci = contactInfo(exp, row);

    const reqSpeed = Number(row.param_ego_speed_mps ?? rec.parameters?.ego_speed_mps ?? rec.parameters?.requested_speed_mps);
    const paramEntries = paramKeys(exp).map((k) => [PARAM_LABEL[k] || k, fmt(row[`param_${k}`])]);
    const sev = classifySeverity(exp, row);
    const schematicHtml = buildScenarioSchematicSVG(exp, row);
    const exactVideoUrl = exp.recorded_runs?.[`${method}/${seed}/${run}`] || '';
    const refHighlight = !exactVideoUrl ? representativeHighlight(exp, row) : null;

    body.innerHTML = `
      <div class="toolbar" style="justify-content:space-between">
        <div>
          ${badge(sev.badge, sev.tier)}
          ${ci ? badge(ci.type === 'impact' ? 'risky' : 'near', LABEL_CONTACT[ci.type] || '접촉') : ''}
        </div>
        <button class="btn btn-primary btn-sm" id="drawerReplayBtn" type="button">Gazebo 실행</button>
      </div>

      ${exactVideoUrl ? `
      <div class="theater-box">
        <div class="theater-caption">
          <span>해당 실행 주행 녹화본</span>
          <div class="toolbar">
            <button class="btn btn-sm" type="button" id="drawerVidSlow">0.5×</button>
            <button class="btn btn-sm" type="button" id="drawerVidNorm">1.0×</button>
          </div>
        </div>
        <video id="drawerVideo" class="video-player" controls preload="metadata" src="${esc(exactVideoUrl)}"></video>
      </div>` : ''}

      ${schematicHtml}

      ${refHighlight ? `
      <div class="toolbar" style="justify-content:space-between; padding:10px 12px; background:var(--surface-alt); border:1px solid var(--border); border-radius:var(--radius-sm);">
        <div style="font-size:12.5px;"><strong>유사 조건 녹화본:</strong> ${esc(refHighlight.title)}</div>
        <button class="btn btn-sm" id="drawerOpenRefVideo" type="button">▶ 영상 보기</button>
      </div>` : ''}

      ${rec.error ? `
        <div class="card" style="border-left:4px solid var(--risky); background:var(--risky-soft);">
          <strong>무효 실행 사유</strong>
          <div style="margin-top:4px; font-size:13px;">${esc(translateError(rec.error))}</div>
        </div>` : ''}

      <div class="grid cols-4">
        <div class="card kpi" style="padding:14px 16px;">
          <div class="kpi-label">최소 중심 거리</div>
          <div class="kpi-value" style="font-size:20px">${safety.min_distance != null ? `${fmt(safety.min_distance)} m` : '—'}</div>
        </div>
        <div class="card kpi" style="padding:14px 16px;">
          <div class="kpi-label">최소 시선 TTC</div>
          <div class="kpi-value" style="font-size:18px">${esc(fmtTTC(safety.min_ttc))}</div>
        </div>
        <div class="card kpi" style="padding:14px 16px;">
          <div class="kpi-label">첫 접촉 자차 속도</div>
          <div class="kpi-value" style="font-size:20px">${ci && ci.speed != null ? `${fmt(ci.speed)} m/s` : '없음'}</div>
          ${ci ? `<div class="kpi-note">${ci.replay ? '충돌 감사 재측정' : '직접 측정'}</div>` : ''}
        </div>
        <div class="card kpi" style="padding:14px 16px;">
          <div class="kpi-label">실시간 배속 (RTF)</div>
          <div class="kpi-value" style="font-size:20px">${row.median_real_time_factor ? `${fmt(row.median_real_time_factor, 2)}×` : '—'}</div>
          <div class="kpi-note">소요 ${fmt(rec.elapsed_wall_seconds, 1)}초</div>
        </div>
      </div>

      <div class="grid ${dilemma || yieldRes ? 'cols-2' : ''}">
        <div class="card">
          <h3 class="card-title" style="margin-bottom:12px;">입력 시나리오 조건</h3>
          <div class="kv-table">
            ${paramEntries.map(([k, v]) => `<div class="kv-key">${esc(k)}</div><div class="kv-val">${esc(v)}</div>`).join('')}
            ${!Number.isNaN(reqSpeed) ? `<div class="kv-key">요청 속도 (km/h 환산)</div><div class="kv-val">${fmt(reqSpeed * 3.6, 1)} km/h</div>` : ''}
            <div class="kv-key">평가 격자 셀</div><div class="kv-val">${esc(row.cell || '—')}</div>
            <div class="kv-key">실행 시드</div><div class="kv-val">${esc(rec.run_seed ?? row.run_seed ?? '—')}</div>
          </div>
        </div>

        ${dilemma ? `
        <div class="card">
          <h3 class="card-title" style="margin-bottom:12px;">황색신호 딜레마 계측</h3>
          <div class="kv-table">
            <div class="kv-key">최종 판정 결과</div><div class="kv-val">${esc(LABEL_DILEMMA[dilemma.outcome] || dilemma.outcome)}</div>
            <div class="kv-key">적색신호 진입 위반</div><div class="kv-val">${dilemma.red_light_violation ? '예 (위반)' : '아니오'}</div>
            <div class="kv-key">황색 전환 시 정지선 거리</div><div class="kv-val">${fmt(dilemma.yellow_onset_front_distance_m)} m</div>
            <div class="kv-key">황색 전환 시 자차 속도</div><div class="kv-val">${fmt(dilemma.yellow_onset_speed_mps)} m/s</div>
            <div class="kv-key">황색 전환 후 최대 감속도</div><div class="kv-val">${fmt(dilemma.max_deceleration_after_yellow_mps2)} m/s²</div>
          </div>
        </div>` : ''}

        ${yieldRes ? `
        <div class="card">
          <h3 class="card-title" style="margin-bottom:12px;">비신호 횡단보도 양보 계측</h3>
          <div class="kv-table">
            <div class="kv-key">양보선 앞 정지 여부</div><div class="kv-val">${yieldRes.stopped_before_line ? '예' : '아니오'}</div>
            <div class="kv-key">보행자 횡단 중 정지 여부</div><div class="kv-val">${yieldRes.stopped_while_active ? '예' : '아니오'}</div>
            <div class="kv-key">최대 정지 유지 시간</div><div class="kv-val">${fmt(yieldRes.max_stop_duration_s)}초</div>
            <div class="kv-key">센서 판단 모드</div><div class="kv-val">카메라 + 평면 LiDAR</div>
          </div>
        </div>` : ''}
      </div>
    `;

    const dv = document.getElementById('drawerVideo');
    const dvSlow = document.getElementById('drawerVidSlow');
    const dvNorm = document.getElementById('drawerVidNorm');
    if (dv && dvSlow) dvSlow.onclick = () => { dv.playbackRate = 0.5; };
    if (dv && dvNorm) dvNorm.onclick = () => { dv.playbackRate = 1.0; };

    const refVidBtn = document.getElementById('drawerOpenRefVideo');
    if (refVidBtn && refHighlight) {
      refVidBtn.onclick = () => {
        closeRunDrawer();
        state.singleVideoUrl = refHighlight.video_url;
        state.singleVideoTitle = refHighlight.title;
        location.hash = '#demos';
      };
    }

    const replayBtn = document.getElementById('drawerReplayBtn');
    replayBtn.onclick = async () => {
      replayBtn.disabled = true;
      replayBtn.textContent = '실행 중...';
      try {
        const res = await fetchJSON('/api/replay', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({ experiment: exp.name, method, seed, run }),
        });
        state.simStatus = res;
        renderSimStatus();
      } catch (err) {
        state.simStatus = { running: false, label: '', kind: '', error: err.message };
        renderSimStatus();
        alert(err.message);
      } finally {
        replayBtn.disabled = false;
        replayBtn.textContent = 'Gazebo에서 다시 실행';
      }
    };
  } catch (err) {
    body.innerHTML = `<div class="empty-state">${esc(err.message)}</div>`;
  }
}

function closeRunDrawer() {
  document.getElementById('detailDrawer').classList.add('hidden');
  document.getElementById('drawerBackdrop').classList.add('hidden');
}

// =========================================================================
// PAGE 4: DEMO STAGE (발표 시연)
// =========================================================================
const HIGHLIGHT_ITEMS = [
  {
    id: 'dilemma_impact_fast',
    expId: 'main_dilemma',
    run: 'adaptive/seed_11/run_036',
    title: '황색신호 · 정면 주행 충돌',
    badge: 'sev3',
    category: '3단계 치명',
    meta: '3.59 m/s · 정지선 3.6 m 앞 전환 · 접촉 2.47 m/s (0.06 m)',
  },
  {
    id: 'dilemma_red_violation',
    expId: 'main_dilemma',
    run: 'adaptive/seed_23/run_023',
    title: '황색신호 · 적색 진입 정면 충돌',
    badge: 'sev3',
    category: '3단계 치명',
    meta: '4.03 m/s · 황색 1.19초 · 접촉 2.71 m/s (0.20 m)',
  },
  {
    id: 'dilemma_safe_stop',
    expId: 'main_dilemma',
    run: 'random/seed_11/run_002',
    title: '황색신호 · 정지선 앞 안전 정지',
    badge: 'sev0',
    category: '0단계 안전',
    meta: '3.15 m/s · 최소 거리 6.59 m · 충돌 없음',
  },
  {
    id: 'occluded_stopped_contact',
    expId: 'main_occluded',
    run: 'adaptive/seed_37/run_023',
    title: '시야 가림 · 급정지 후 접촉',
    badge: 'sev2',
    category: '2단계 접촉',
    meta: '3.03 m/s · 밴 간격 0.19 m · 정지 차량 접촉',
  },
  {
    id: 'occluded_near_miss',
    expId: 'main_occluded',
    run: 'random/seed_23/run_040',
    title: '시야 가림 · 비충돌 근접 위험',
    badge: 'sev1',
    category: '1단계 근접',
    meta: '2.41 m/s · 밴 간격 0.71 m · 최소 거리 2.44 m',
  },
  {
    id: 'occluded_safe_yield',
    expId: 'main_occluded',
    run: 'random/seed_11/run_038',
    title: '시야 가림 · 저속 안전 통과',
    badge: 'sev0',
    category: '0단계 안전',
    meta: '1.49 m/s · 밴 간격 2.65 m · 최소 거리 7.31 m',
  },
];

const HIGHLIGHT_PAIRS = {
  dilemma_fast: {
    label: '황색신호 · 정면 충돌 vs 안전 정지',
    left: 'dilemma_impact_fast',
    right: 'dilemma_safe_stop',
  },
  dilemma_red: {
    label: '황색신호 · 적색 진입 vs 안전 정지',
    left: 'dilemma_red_violation',
    right: 'dilemma_safe_stop',
  },
  occluded: {
    label: '시야 가림 · 접촉 vs 저속 안전',
    left: 'occluded_stopped_contact',
    right: 'occluded_safe_yield',
  },
  occluded_reactive: {
    label: '시야 가림 · 접촉 vs 반응형 우회',
    left: 'occluded_stopped_contact',
    right: 'occluded_reactive',
  },
};

function renderDemos() {
  renderTopbarControls(false);

  const expById = Object.fromEntries(state.experiments.map((e) => [e.id, e]));
  const highlights = HIGHLIGHT_ITEMS.map((item) => {
    const exp = expById[item.expId];
    return {
      ...item,
      kind: 'run',
      expName: exp ? exp.name : '',
      video_url: exp?.recorded_runs?.[item.run] || '',
    };
  }).filter((h) => h.video_url);

  // Keep only unique non-overlapping demo scenes (reactive pedestrian & full course).
  const specialIds = ['occluded_reactive', 'full_course'];
  const specials = specialIds
    .map((id) => state.demos.find((d) => d.id === id))
    .filter(Boolean)
    .map((d) => ({
      ...d,
      kind: 'demo',
      meta: d.expected || d.summary || '',
    }));

  const allItems = [...highlights, ...specials];
  const byId = Object.fromEntries(allItems.map((d) => [d.id, d]));

  const pair = HIGHLIGHT_PAIRS[state.highlightPair] || HIGHLIGHT_PAIRS.dilemma_fast;
  const leftItem = byId[pair.left];
  const rightItem = byId[pair.right];

  const accentByBadge = {
    sev3: '#F43F5E',
    risky: '#F43F5E',
    sev2: '#F59E0B',
    near: '#F59E0B',
    sev1: '#EAB308',
    sev0: '#10B981',
    safe: '#10B981',
    accent: '#3B82F6',
  };

  app.innerHTML = `
    <div class="page-hero">
      <div>
        <div class="hero-eyebrow">DRIVING VERIFICATION · TELEMETRY ARCHIVE</div>
        <h1 class="hero-title">실주행 대조 검증</h1>
      </div>
      <div class="hero-meta">본 실험 텔레메트리 녹화 ${highlights.length}건 · 특수 시나리오 ${specials.length}건</div>
    </div>

    ${state.singleVideoUrl ? `
    <div class="card">
      <div class="card-header">
        <h2 class="card-title">${esc(state.singleVideoTitle)}</h2>
        <div class="toolbar">
          <button class="btn btn-sm" type="button" id="singleSlowBtn">0.5×</button>
          <button class="btn btn-sm" type="button" id="singleNormBtn">1.0×</button>
          <button class="btn btn-sm btn-ghost" type="button" id="closeSingleVideoBtn">← 대조 보기</button>
        </div>
      </div>
      <video id="singleVideo" class="video-player" controls preload="metadata" src="${esc(state.singleVideoUrl)}"></video>
    </div>` : `
    <div class="card">
      <div class="card-header">
        <div class="segmented">
          ${Object.entries(HIGHLIGHT_PAIRS).map(([k, v]) => `
            <button type="button" class="${state.highlightPair === k ? 'active' : ''}" data-pair="${k}">${esc(v.label)}</button>`).join('')}
        </div>
        <div class="toolbar">
          <button class="btn btn-primary btn-sm" type="button" id="syncPlayBtn">▶ 동시 재생</button>
          <button class="btn btn-sm" type="button" id="syncResetBtn">↺ 처음</button>
          <button class="btn btn-sm" type="button" id="syncSpeedBtn">0.5×</button>
        </div>
      </div>
      <div class="cinema-stage">
        ${leftItem ? `
          <div class="theater-box">
            <div class="theater-caption">
              <span>${esc(leftItem.title)}</span>
              ${badge(leftItem.badge, leftItem.category)}
            </div>
            <video id="pairVid0" class="video-player" controls preload="metadata" src="${esc(leftItem.video_url)}"></video>
            <div class="kpi-note">${esc(leftItem.meta)}</div>
          </div>` : '<div></div>'}
        <div class="vs-pill">VS</div>
        ${rightItem ? `
          <div class="theater-box">
            <div class="theater-caption">
              <span>${esc(rightItem.title)}</span>
              ${badge(rightItem.badge, rightItem.category)}
            </div>
            <video id="pairVid1" class="video-player" controls preload="metadata" src="${esc(rightItem.video_url)}"></video>
            <div class="kpi-note">${esc(rightItem.meta)}</div>
          </div>` : '<div></div>'}
      </div>
    </div>`}

    <div class="grid cols-2">
      ${allItems
        .map(
          (d) => `
        <div class="archive-card" style="--card-accent:${accentByBadge[d.badge] || '#3B82F6'}">
          <div class="archive-info">
            <div class="archive-top">
              <span class="archive-title">${esc(d.title)}</span>
              ${badge(d.badge, d.category)}
            </div>
            <div class="kpi-note">${esc(d.meta)}</div>
          </div>
          <div class="archive-actions">
            ${d.video_url
              ? `<button class="btn btn-sm" type="button" data-play-url="${esc(d.video_url)}" data-play-title="${esc(d.title)}">▶ 재생</button>`
              : ''}
            ${d.kind === 'run'
              ? `<button class="btn btn-primary btn-sm" type="button" data-replay-run="${esc(d.expName)}|${esc(d.run)}">Gazebo</button>`
              : `<button class="btn btn-primary btn-sm" type="button" data-run-demo="${esc(d.id)}">Gazebo</button>`}
          </div>
        </div>`
        )
        .join('')}
    </div>
  `;

  app.querySelectorAll('button[data-pair]').forEach((btn) => {
    btn.onclick = () => {
      state.highlightPair = btn.dataset.pair;
      state.singleVideoUrl = null;
      renderDemos();
    };
  });

  const v0 = document.getElementById('pairVid0');
  const v1 = document.getElementById('pairVid1');
  const both = () => [v0, v1].filter(Boolean);
  let playing = false;
  let slow = false;
  const playBtn = document.getElementById('syncPlayBtn');
  if (playBtn) {
    playBtn.onclick = () => {
      if (!playing) {
        both().forEach((v) => v.play().catch(() => {}));
        playBtn.textContent = '❚❚ 일시정지';
      } else {
        both().forEach((v) => v.pause());
        playBtn.textContent = '▶ 동시 재생';
      }
      playing = !playing;
    };
  }
  const resetBtn = document.getElementById('syncResetBtn');
  if (resetBtn) {
    resetBtn.onclick = () => {
      both().forEach((v) => { v.pause(); v.currentTime = 0; });
      playing = false;
      if (playBtn) playBtn.textContent = '▶ 동시 재생';
    };
  }
  const speedBtn = document.getElementById('syncSpeedBtn');
  if (speedBtn) {
    speedBtn.onclick = () => {
      slow = !slow;
      both().forEach((v) => { v.playbackRate = slow ? 0.5 : 1.0; });
      speedBtn.textContent = slow ? '1.0×' : '0.5×';
    };
  }

  const sv = document.getElementById('singleVideo');
  const sSlow = document.getElementById('singleSlowBtn');
  const sNorm = document.getElementById('singleNormBtn');
  if (sv && sSlow) sSlow.onclick = () => { sv.playbackRate = 0.5; };
  if (sv && sNorm) sNorm.onclick = () => { sv.playbackRate = 1.0; };
  const closeSingle = document.getElementById('closeSingleVideoBtn');
  if (closeSingle) closeSingle.onclick = () => { state.singleVideoUrl = null; renderDemos(); };

  app.querySelectorAll('button[data-play-url]').forEach((btn) => {
    btn.onclick = () => {
      state.singleVideoUrl = btn.dataset.playUrl;
      state.singleVideoTitle = btn.dataset.playTitle;
      renderDemos();
      window.scrollTo({ top: 0, behavior: 'smooth' });
    };
  });

  app.querySelectorAll('button[data-run-demo]').forEach((btn) => {
    btn.onclick = async () => {
      btn.disabled = true;
      btn.textContent = '실행 중...';
      try {
        const res = await fetchJSON('/api/demos/run', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({ scene: btn.dataset.runDemo }),
        });
        state.simStatus = res;
        renderSimStatus();
      } catch (err) {
        state.simStatus = { running: false, label: '', kind: '', error: err.message };
        renderSimStatus();
        alert(err.message);
      } finally {
        btn.disabled = false;
        btn.textContent = 'Gazebo 실행';
      }
    };
  });

  app.querySelectorAll('button[data-replay-run]').forEach((btn) => {
    btn.onclick = async () => {
      const [expName, runRel] = btn.dataset.replayRun.split('|');
      const [method, seed, run] = runRel.split('/');
      btn.disabled = true;
      btn.textContent = '실행 중...';
      try {
        const res = await fetchJSON('/api/replay', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({ experiment: expName, method, seed, run }),
        });
        state.simStatus = res;
        renderSimStatus();
      } catch (err) {
        state.simStatus = { running: false, label: '', kind: '', error: err.message };
        renderSimStatus();
        alert(err.message);
      } finally {
        btn.disabled = false;
        btn.textContent = 'Gazebo 실행';
      }
    };
  });
}

// =========================================================================
// PAGE 5: EVIDENCE (실험 근거 — 영어 원문 덤프 대신 한국어 구조화 보고서)
// =========================================================================
function renderEvidence() {
  renderTopbarControls(true);
  const exp = getSelectedExp();
  if (!exp) {
    app.innerHTML = '<div class="card empty-state">표시할 본 실험 데이터가 없습니다.</div>';
    return;
  }

  const cfg = exp.config || {};
  const paramsCfg = cfg.parameters || {};
  const riskCfg = cfg.risk || {};
  const degCfg = cfg.sensor_degradation || null;
  const rm = computeMethodSummary(exp, 'random');
  const am = computeMethodSummary(exp, 'adaptive');
  const invalidRuns = exp.runs.filter((r) => r.risk_classification === 'invalid');

  const riskRules = [];
  if (riskCfg.collision_is_risk) riskRules.push('보행자 접촉(충돌) 발생');
  if (riskCfg.minimum_distance_below_m != null) riskRules.push(`자차-보행자 중심 거리 ${riskCfg.minimum_distance_below_m} m 미만`);
  if (riskCfg.red_light_violation_is_risk) riskRules.push('적색신호 정지선 진입 위반');

  app.innerHTML = `
    <div class="page-hero">
      <div>
        <div class="hero-eyebrow">REPRODUCIBILITY &amp; AUDIT · ${esc(exp.meta.short_title)}</div>
        <h1 class="hero-title">실험 근거 및 재현성</h1>
      </div>
      <a class="btn btn-primary btn-sm" href="/api/export/${encodeURIComponent(exp.name)}" download>CSV 원본 다운로드</a>
    </div>

    <div class="integrity-strip">
      <div class="integrity-cell">
        <div class="kpi-label">설정 무결성 해시 (SHA-256)</div>
        <div class="hash-pill">
          <span class="mono">${esc((exp.config_sha256 || '').slice(0, 20))}…</span>
          <button class="btn btn-sm btn-ghost" type="button" id="copyHashBtn" style="padding:2px 7px; font-size:11px;">복사</button>
        </div>
        <div class="kpi-note">파일럿 이후 동결된 실험 설정</div>
      </div>
      <div class="integrity-cell">
        <div class="kpi-label">평가 격자 및 시뮬레이션 예산</div>
        <div style="font-size:18px; font-weight:700; font-variant-numeric:tabular-nums;">
          ${cellsPerDim(exp)}×${cellsPerDim(exp)}×${cellsPerDim(exp)} <span class="kpi-note">(${cellsPerDim(exp) ** 3}칸) · 시드당 ${esc(cfg.budget_per_method || 50)}회</span>
        </div>
        <div class="kpi-note">시드 ${(cfg.seeds || []).join(', ')} · 적응형 최대 깊이 ${esc(cfg.adaptive_max_depth || 3)}</div>
      </div>
      <div class="integrity-cell">
        <div class="kpi-label">사전 정의 위험 판정 기준</div>
        <div class="rule-pills">
          ${riskRules.map((r) => badge('sev3', r)).join('')}
        </div>
        <div class="kpi-note">하나라도 해당 시 위험 판정</div>
      </div>
    </div>

    <div class="grid cols-2">
      <div class="card">
        <div class="card-header">
          <h2 class="card-title">탐색 변수 범위 및 센서 조건</h2>
          <span class="kpi-note">${esc(exp.meta.subtitle)}</span>
        </div>
        <div class="kv-table">
          ${Object.entries(paramsCfg).map(([k, [lo, hi]]) => `
            <div class="kv-key">${esc(PARAM_LABEL[k] || k)}</div>
            <div class="kv-val">${fmt(lo, 1)} ~ ${fmt(hi, 1)}</div>`).join('')}
          ${degCfg ? `
            <div class="kv-key">LiDAR 거리 잡음 (σ)</div><div class="kv-val">${fmt(degCfg.lidar_noise_stddev, 2)} m</div>
            <div class="kv-key">LiDAR 스캔 누락 확률</div><div class="kv-val">${fmt(degCfg.scan_drop_probability * 100, 0)}%</div>` : ''}
        </div>
      </div>

      <div class="card">
        <div class="card-header">
          <h2 class="card-title">시드별 고유 위험 셀 수</h2>
          <span class="kpi-note">예산 50회 기준</span>
        </div>
        <div class="table-wrap">
          <table>
            <thead>
              <tr><th>시드</th><th>무작위 탐색</th><th>적응형 탐색</th><th>차이</th></tr>
            </thead>
            <tbody>
              ${rm.seeds.map((rs) => {
                const as = am.seeds.find((x) => x.seed === rs.seed);
                const diff = (as ? as.cells : 0) - rs.cells;
                return `
                <tr>
                  <td><strong>시드 ${esc(rs.seed)}</strong></td>
                  <td>${rs.cells}칸</td>
                  <td>${as ? as.cells : '—'}칸</td>
                  <td>${badge(diff > 0 ? 'accent' : diff < 0 ? 'risky' : 'invalid', `${diff > 0 ? '+' : ''}${diff}칸`)}</td>
                </tr>`;
              }).join('')}
              <tr style="background:var(--surface-2); font-weight:700;">
                <td>평균 ± 표준편차</td>
                <td>${fmt(rm.cellsMean, 1)} ± ${fmt(rm.cellsSd, 1)}칸</td>
                <td>${fmt(am.cellsMean, 1)} ± ${fmt(am.cellsSd, 1)}칸</td>
                <td>${fmt(am.cellsMean - rm.cellsMean, 1)}칸</td>
              </tr>
            </tbody>
          </table>
        </div>
      </div>
    </div>

    <div class="grid cols-2">
      <div class="card">
        <div class="card-header">
          <h2 class="card-title">충돌 유형 사후 감사 요약</h2>
          <span class="kpi-note">접촉 속도 1.0 m/s 기준</span>
        </div>
        <div class="table-wrap">
          <table>
            <thead>
              <tr><th>탐색 방법</th><th>저장 충돌</th><th>주행 충돌</th><th>정지 접촉</th><th>미재현</th></tr>
            </thead>
            <tbody>
              <tr>
                <td>무작위 탐색</td>
                <td>${rm.collisions}건</td>
                <td><strong>${rm.impact}건</strong></td>
                <td><strong>${rm.stopped}건</strong></td>
                <td>${rm.notReproduced}건</td>
              </tr>
              <tr>
                <td>적응형 탐색</td>
                <td>${am.collisions}건</td>
                <td><strong>${am.impact}건</strong></td>
                <td><strong>${am.stopped}건</strong></td>
                <td>${am.notReproduced}건</td>
              </tr>
            </tbody>
          </table>
        </div>
      </div>

      <div class="card">
        <div class="card-header">
          <h2 class="card-title">무효 실행 현황</h2>
          ${badge(invalidRuns.length ? 'invalid' : 'safe', `${invalidRuns.length}건`)}
        </div>
        ${invalidRuns.length ? `
        <div class="table-wrap" style="max-height:220px; overflow-y:auto;">
          <table>
            <thead><tr><th>방법</th><th>시드 / 번호</th><th>사유</th></tr></thead>
            <tbody>
              ${invalidRuns.map((r) => `
                <tr>
                  <td>${esc(LABEL_METHOD[r.method] || r.method)}</td>
                  <td>시드 ${esc(r.seed)} · #${esc(r.index)}</td>
                  <td class="kpi-note">${esc(translateError(r.error))}</td>
                </tr>`).join('')}
            </tbody>
          </table>
        </div>` : '<div class="empty-state">무효 실행이 없습니다.</div>'}
      </div>
    </div>
  `;

  const copyBtn = document.getElementById('copyHashBtn');
  if (copyBtn && exp.config_sha256) {
    copyBtn.onclick = () => {
      navigator.clipboard?.writeText(exp.config_sha256);
      copyBtn.textContent = '복사됨';
      setTimeout(() => { copyBtn.textContent = '복사'; }, 1400);
    };
  }
}

// =========================================================================
// ROUTER & BOOTSTRAP
// =========================================================================
const RENDERERS = {
  overview: renderOverview,
  explorer: renderExplorer,
  inspector: renderInspector,
  demos: renderDemos,
  evidence: renderEvidence,
};

function renderPage() {
  const hash = (location.hash || '#overview').replace('#', '');
  const page = RENDERERS[hash] ? hash : 'overview';
  state.page = page;

  document.querySelectorAll('.nav-item').forEach((a) => {
    a.classList.toggle('active', a.dataset.page === page);
  });
  const titleEl = document.getElementById('pageTitle');
  if (titleEl) titleEl.textContent = PAGE_META[page].title;

  RENDERERS[page]();
}

function initTheme() {
  const saved = localStorage.getItem('safe_drive_theme') || 'dark';
  applyTheme(saved);
  document.getElementById('themeToggle').onclick = () => {
    const next = document.documentElement.dataset.theme === 'dark' ? 'light' : 'dark';
    localStorage.setItem('safe_drive_theme', next);
    applyTheme(next);
  };
}

function applyTheme(theme) {
  document.documentElement.dataset.theme = theme;
  document.getElementById('themeToggle').textContent =
    theme === 'dark' ? '라이트 모드로 전환' : '다크 모드로 전환';
}

(async function init() {
  initTheme();
  document.getElementById('drawerClose').onclick = closeRunDrawer;
  document.getElementById('drawerBackdrop').onclick = closeRunDrawer;
  document.getElementById('stopSimBtn').onclick = stopSimulation;
  window.addEventListener('keydown', (e) => {
    if (e.key === 'Escape') closeRunDrawer();
  });

  try {
    const [overviewData, demoData] = await Promise.all([
      fetchJSON('/api/overview'),
      fetchJSON('/api/demos'),
    ]);
    state.experiments = overviewData.experiments || [];
    state.demos = demoData.demos || [];
    if (state.experiments.length) {
      selectExperiment(state.experiments[0].name);
    }
    await refreshSimStatus();
    setInterval(refreshSimStatus, 3000);
  } catch (err) {
    app.innerHTML = `<div class="card empty-state">데이터를 불러오지 못했습니다: ${esc(err.message)}</div>`;
    return;
  }

  window.addEventListener('hashchange', renderPage);
  renderPage();
})();
