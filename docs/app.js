'use strict';

const SCENARIOS = {
  nominal: 'Ordinary drive, no fault.',
  noisy_link: 'No fault, but 1% of CAN frames are lost and 1% corrupted.',
  over_voltage: 'A charger that does not stop; one cell starts ahead of the others.',
  under_voltage: 'A nearly empty pack keeps discharging; one cell starts behind.',
  over_temperature: 'A heater on one cell stands in for a cooling failure.',
  stuck_sensor: 'One voltage sensor freezes at its last value.',
  internal_short: 'One cell develops a 0.2 ohm internal short.',
  lost_message: 'One CAN message stops arriving.',
  corrupt_message: 'Every copy of one CAN message arrives damaged.',
};
const STATES = ['init', 'standby', 'drive', 'charge', 'fault'];
const FAULTS = ['over voltage', 'under voltage', 'over temperature', 'stuck sensor', 'low cell',
  'comm timeout'];
// Column numbers in one sample, as written by exportLog() in src/tools/main.cpp.
const T = 0, AMPS = 1, TRUE = 2, EKF = 3, CC = 4, STATE = 5, MASK = 6, VOLTS = 7, TEMPS = 8;

const REASONS = {
  over_voltage: 'a cell went over its voltage limit',
  under_voltage: 'a cell fell below its voltage limit',
  over_temperature: 'a cell got too hot',
  stuck_sensor: 'a voltage sensor stopped changing',
  low_cell: 'one cell fell behind the others',
  comm_timeout: 'cell data stopped arriving',
};
const PLAY_RATE = 30;  // simulated seconds per real second

const $ = (id) => document.getElementById(id);
const css = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
const clockText = (s) => `${Math.floor(s / 60)}:${String(Math.floor(s % 60)).padStart(2, '0')}`;
const label = (name) => name.replaceAll('_', ' ');

let log = null;     // the loaded scenario
let index = 0;      // current sample
let playing = false;
let lastFrame = 0;
let playhead = 0;   // simulated seconds

// Size a canvas for the screen's pixel density and return its drawing context.
function prepare(canvas) {
  const width = canvas.clientWidth;
  const height = Number(canvas.dataset.height);
  const ratio = window.devicePixelRatio || 1;
  canvas.width = width * ratio;
  canvas.height = height * ratio;
  canvas.style.height = `${height}px`;
  const g = canvas.getContext('2d');
  g.scale(ratio, ratio);
  g.font = '11px "Helvetica Neue", Helvetica, Arial, sans-serif';
  return { g, width, height };
}

const LEFT = 34;  // room for axis labels, the same on every trace so times line up
const xAtTime = (t, width) => {
  const first = log.samples[0][T];
  return LEFT + (width - LEFT - 2) * (t - first) / (log.samples.at(-1)[T] - first);
};

// A round step that gives about `count` grid lines.
function gridStep(span, count) {
  const raw = span / count;
  const power = 10 ** Math.floor(Math.log10(raw));
  return [1, 2, 5, 10].map((m) => m * power).find((step) => step >= raw);
}

function vertical(g, x, height, colour, dash = []) {
  g.save();
  g.strokeStyle = colour;
  g.setLineDash(dash);
  g.beginPath(); g.moveTo(x, 0); g.lineTo(x, height); g.stroke();
  g.restore();
}

// Lines for when the fault began, when the monitor opened the contactors, and the playhead.
function markers(g, width, height) {
  if (log.onset >= 0) vertical(g, xAtTime(log.onset, width), height, css('--fault'), [3, 3]);
  if (log.events.length) vertical(g, xAtTime(log.events[0].t, width), height, css('--fault'));
  vertical(g, xAtTime(log.samples[index][T], width), height, css('--ink'));
}

function trace(id, series, lines) {
  const { g, width, height } = prepare($(id));
  let low = Infinity, high = -Infinity;
  for (const s of series) for (const v of s.values) { low = Math.min(low, v); high = Math.max(high, v); }
  const pad = Math.max((high - low) * 0.06, 1e-3);
  low -= pad; high += pad;
  const yAt = (v) => 4 + (height - 8) * (high - v) / (high - low);

  const step = gridStep(high - low, lines);
  const digits = Math.max(0, -Math.floor(Math.log10(step)));
  g.lineWidth = 1;
  g.strokeStyle = css('--rule');
  g.fillStyle = css('--soft');
  for (let v = Math.ceil(low / step) * step; v <= high; v += step) {
    const y = Math.round(yAt(v)) + 0.5;
    g.beginPath(); g.moveTo(LEFT, y); g.lineTo(width, y); g.stroke();
    if (y > 8 && y < height - 3) g.fillText((v + 0).toFixed(digits).replace(/^-(0\.?0*)$/, '$1'), 0, y + 4);
  }
  for (const s of series) {
    g.strokeStyle = css(s.colour);
    g.lineWidth = s.width ?? 1;
    g.setLineDash(s.dash ?? []);
    g.beginPath();
    s.values.forEach((v, i) => g[i ? 'lineTo' : 'moveTo'](xAtTime(log.samples[i][T], width), yAt(v)));
    g.stroke();
  }
  g.setLineDash([]);
  g.lineWidth = 1;
  markers(g, width, height);
}

// All twelve cells in grey, with the faulty one on top in red.
function cellTrace(id, column, lines) {
  const series = [];
  for (let cell = 0; cell < 12; cell++) {
    if (cell !== log.faultCell) series.push({ colour: '--cell', values: log.samples.map((r) => r[column][cell]) });
  }
  if (log.faultCell >= 0) {
    series.push({ colour: '--fault', width: 2, values: log.samples.map((r) => r[column][log.faultCell]) });
  }
  trace(id, series, lines);
}

function drawStates() {
  const { g, width, height } = prepare($('states'));
  const samples = log.samples;
  let start = 0;
  for (let i = 1; i <= samples.length; i++) {
    if (i < samples.length && samples[i][STATE] === samples[start][STATE]) continue;
    const from = xAtTime(samples[start][T], width);
    const to = xAtTime(samples[Math.min(i, samples.length - 1)][T], width);
    const name = STATES[samples[start][STATE]];
    g.fillStyle = css(name === 'fault' ? '--fault' : '--rule');
    g.fillRect(from, 2, to - from, 18);
    if (g.measureText(name).width < to - from - 10) {
      g.fillStyle = name === 'fault' ? '#fff' : css('--ink');
      g.fillText(name === 'fault' ? 'fault, contactors open' : name, from + 5, 15, to - from - 8);
    }
    start = i;
  }
  g.fillStyle = css('--soft');
  const first = samples[0][T], last = samples.at(-1)[T];
  const step = [30, 60, 120, 300, 600].find((s) => (last - first) / s <= width / 60) ?? 1200;
  for (let t = Math.ceil(first / step) * step; t <= last; t += step) {
    const x = xAtTime(t, width), text = clockText(t);
    g.fillRect(x, 22, 1, 5);
    g.fillText(text, Math.min(x, width - g.measureText(text).width), height - 4);
  }
  vertical(g, xAtTime(samples[index][T], width), 24, css('--ink'));
}

function readout(id, rows) {
  $(id).replaceChildren(...rows.map(([name, value, kind = '']) => {
    const row = document.createElement('div');
    row.className = kind;
    const text = document.createElement('span');
    text.textContent = name;
    row.append(text, value);
    return row;
  }));
}

function cellReadout(id, values, digits) {
  const rows = [['highest', Math.max(...values).toFixed(digits)], ['lowest', Math.min(...values).toFixed(digits)]];
  if (log.faultCell >= 0) rows.unshift([`cell ${log.faultCell + 1}`, values[log.faultCell].toFixed(digits), 'fault']);
  readout(id, rows);
}

function render() {
  const s = log.samples[index];
  $('scrub').value = index;
  $('scrub').setAttribute('aria-valuetext', clockText(s[T]));
  $('clock').textContent = `${clockText(s[T])} / ${clockText(log.samples.at(-1)[T])}`;
  cellTrace('volts', VOLTS, 5);
  cellTrace('temps', TEMPS, 3);
  trace('amps', [{ colour: '--ink', values: log.samples.map((r) => r[AMPS]) }], 3);
  trace('soc', [
    { colour: '--cell', width: 5, values: log.samples.map((r) => 100 * r[TRUE]) },
    { colour: '--estimate', width: 1.5, values: log.samples.map((r) => 100 * r[EKF]) },
    { colour: '--estimate', width: 1.5, dash: [5, 4], values: log.samples.map((r) => 100 * r[CC]) },
  ], 4);
  drawStates();
  cellReadout('voltsNow', s[VOLTS], 3);
  cellReadout('tempsNow', s[TEMPS], 1);
  readout('ampsNow', [['now', s[AMPS].toFixed(1)]]);
  readout('socNow', [
    ['true (grey)', (100 * s[TRUE]).toFixed(1)],
    ['Kalman filter', (100 * s[EKF]).toFixed(1), 'estimate'],
    ['counting (dashed)', (100 * s[CC]).toFixed(1), 'estimate'],
  ]);
  const faults = FAULTS.filter((_, bit) => s[MASK] & (1 << bit));
  readout('stateNow', faults.length ? faults.map((f) => [f, '', 'fault']) : [[STATES[s[STATE]], '']]);
}

function setPlaying(on) {
  playing = on;
  $('play').textContent = on ? 'Pause' : 'Play';
  if (!on) return;
  if (index === log.samples.length - 1) index = 0;
  playhead = log.samples[index][T];
  lastFrame = performance.now();
  requestAnimationFrame(tick);
}

function tick(now) {
  if (!playing) return;
  playhead += (now - lastFrame) / 1000 * PLAY_RATE;
  lastFrame = now;
  let next = index;
  while (next < log.samples.length - 1 && log.samples[next + 1][T] <= playhead) next++;
  if (next !== index) { index = next; render(); }
  if (index === log.samples.length - 1) setPlaying(false);
  else requestAnimationFrame(tick);
}

function seek(i) {
  index = Math.min(log.samples.length - 1, Math.max(0, i));
  playhead = log.samples[index][T];
  render();
}

function outcome() {
  if (!log.events.length) return 'No fault reported.';
  const [first, second] = log.events;
  const wait = first.t - log.onset;
  const took = log.onset < 0 ? '' : `, ${wait < 10 ? wait.toFixed(1) : Math.round(wait)} s after the fault began`;
  const then = second ? ` At ${clockText(second.t)}, ${REASONS[second.fault]}.` : '';
  return `Pack disconnected at ${clockText(first.t)}: ${REASONS[first.fault]}${took}.${then}`;
}

async function load(name) {
  setPlaying(false);
  $('error').textContent = '';
  $('scenario').value = name;
  for (const b of $('scenarios').querySelectorAll('button')) b.setAttribute('aria-pressed', b.value === name);
  try {
    const response = await fetch(`data/${name}.json`);  // relative, so subpaths work
    if (!response.ok) throw new Error(`HTTP ${response.status}`);
    const loaded = await response.json();
    if ($('scenario').value !== name) return;  // the user has moved on
    log = loaded;
  } catch (error) {
    $('error').textContent = `Could not load the log (${error.message}). If you opened the file ` +
      'directly, serve the folder instead: python3 -m http.server -d docs';
    return;
  }
  log.events.sort((a, b) => a.t - b.t);
  $('about').textContent = SCENARIOS[name];
  $('outcome').textContent = outcome();
  $('scrub').max = log.samples.length - 1;
  // Start where something happens.
  const at = log.events.length ? log.samples.findIndex((s) => s[T] >= log.events[0].t) : 0;
  seek(at);
}

for (const name of Object.keys(SCENARIOS)) {
  $('scenario').add(new Option(label(name), name));
  const item = document.createElement('li');
  const button = document.createElement('button');
  button.type = 'button';
  button.value = name;
  button.textContent = label(name);
  button.onclick = () => load(name);
  item.append(button);
  $('scenarios').append(item);
}
$('scenario').onchange = () => load($('scenario').value);
$('play').onclick = () => log && setPlaying(!playing);
$('scrub').oninput = () => log && seek(Number($('scrub').value));
for (const canvas of document.querySelectorAll('canvas')) {
  const move = (e) => {
    if (!log || (e.type === 'pointermove' && !e.buttons)) return;
    const box = canvas.getBoundingClientRect();
    const fraction = (e.clientX - box.left - LEFT) / (box.width - LEFT - 2);
    seek(Math.round(fraction * (log.samples.length - 1)));
  };
  canvas.onpointerdown = move;
  canvas.onpointermove = move;
}
window.addEventListener('resize', () => log && render());
load('internal_short');
