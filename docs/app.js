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

const $ = (id) => document.getElementById(id);
const css = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
const clockText = (s) => `${Math.floor(s / 60)}:${String(Math.round(s % 60)).padStart(2, '0')}`;

let log = null;     // the loaded scenario
let index = 0;      // current sample
let playing = false;
let lastFrame = 0;
let playhead = 0;   // simulated seconds

function makeGrid(id) {
  for (let i = 0; i < 12; i++) {
    const cell = document.createElement('div');
    cell.className = 'cell';
    cell.append(`cell ${i + 1}`, document.createElement('b'));
    $(id).append(cell);
  }
}

// Mix a colour into the neutral midpoint; amount runs from 0 to 1.
function tint(element, colour, amount) {
  const pct = Math.round(100 * Math.min(1, Math.max(0, amount)));
  element.style.background = `color-mix(in oklab, var(${colour}) ${pct}%, var(--mid))`;
  element.style.color = pct > 60 ? '#fff' : 'var(--text)';
}

function drawCells(sample) {
  const sorted = [...sample[VOLTS]].sort((a, b) => a - b);
  const median = (sorted[5] + sorted[6]) / 2;
  [...$('voltGrid').children].forEach((el, i) => {
    const volts = sample[VOLTS][i];
    const gap = volts - median;
    el.lastChild.textContent = `${volts.toFixed(3)} V`;
    tint(el, gap < 0 ? '--below' : '--above', Math.abs(gap) / 0.06);
    el.classList.toggle('faulted', i === log.faultCell);
  });
  [...$('tempGrid').children].forEach((el, i) => {
    const temp = sample[TEMPS][i];
    el.lastChild.textContent = `${temp.toFixed(1)} °C`;
    tint(el, '--hot', (temp - 20) / 45);
    el.classList.toggle('faulted', i === log.faultCell);
  });
}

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
  g.font = '12px system-ui, sans-serif';
  return { g, width, height };
}

const LEFT = 40;  // room for axis labels
const xAt = (i, width) => LEFT + (width - LEFT - 4) * i / (log.samples.length - 1);

function lineChart(id, series, digits) {
  const { g, width, height } = prepare($(id));
  const all = series.flatMap((s) => s.values);
  let low = Math.min(...all), high = Math.max(...all);
  if (high - low < 1) { high += 0.5; low -= 0.5; }
  const yAt = (v) => 8 + (height - 26) * (high - v) / (high - low);

  g.strokeStyle = css('--grid');
  g.fillStyle = css('--muted');
  g.lineWidth = 1;
  for (const v of [low, (low + high) / 2, high]) {
    g.beginPath(); g.moveTo(LEFT, yAt(v)); g.lineTo(width, yAt(v)); g.stroke();
    g.fillText(v.toFixed(0), 2, yAt(v) + 4);
  }
  g.fillText('0:00', LEFT, height - 3);
  const end = clockText(log.samples.at(-1)[T]);
  g.fillText(end, width - g.measureText(end).width - 2, height - 3);

  g.lineWidth = 2;
  g.lineJoin = 'round';
  for (const s of series) {
    g.strokeStyle = css(s.colour);
    g.beginPath();
    s.values.forEach((v, i) => g[i ? 'lineTo' : 'moveTo'](xAt(i, width), yAt(v)));
    g.stroke();
  }
  // Cursor, markers and the values under it.
  const x = xAt(index, width);
  g.strokeStyle = css('--muted');
  g.lineWidth = 1;
  g.beginPath(); g.moveTo(x, 8); g.lineTo(x, height - 18); g.stroke();
  for (const s of series) {
    g.fillStyle = css(s.colour);
    g.beginPath(); g.arc(x, yAt(s.values[index]), 4, 0, 2 * Math.PI); g.fill();
  }
  const label = series.map((s) => s.values[index].toFixed(digits)).join('  /  ');
  const labelWidth = g.measureText(label).width;
  const labelX = x + 8 + labelWidth < width ? x + 8 : x - 8 - labelWidth;
  g.fillStyle = css('--surface');
  g.fillRect(labelX - 3, 8, labelWidth + 6, 16);
  g.fillStyle = css('--text');
  g.fillText(label, labelX, 20);
}

function drawTimeline() {
  const { g, width } = prepare($('timeline'));
  const fills = ['--grid', '--mid', '--s1', '--s3', '--below'];
  const samples = log.samples;
  let start = 0;
  for (let i = 1; i <= samples.length; i++) {
    if (i < samples.length && samples[i][STATE] === samples[start][STATE]) continue;
    const from = xAt(start, width), to = xAt(Math.min(i, samples.length - 1), width);
    g.fillStyle = css(fills[samples[start][STATE]]);
    g.fillRect(from, 4, to - from, 22);
    const name = STATES[samples[start][STATE]];
    if (g.measureText(name).width < to - from - 8) {
      g.fillStyle = css('--text');
      g.fillText(name, from + 4, 19);
    }
    start = i;
  }
  // Triangles mark when each fault latched.
  const duration = samples.at(-1)[T] - samples[0][T];
  g.fillStyle = css('--text');
  for (const event of log.events) {
    const x = LEFT + (width - LEFT - 4) * (event.t - samples[0][T]) / duration;
    g.beginPath(); g.moveTo(x, 30); g.lineTo(x - 5, 39); g.lineTo(x + 5, 39); g.fill();
  }
  g.fillRect(xAt(index, width), 2, 1.5, 28);
  g.fillText('state', 2, 19);
  g.fillText('faults', 2, 40);
}

function render() {
  const s = log.samples[index];
  $('scrub').value = index;
  $('clock').textContent = `${clockText(s[T])} / ${clockText(log.samples.at(-1)[T])}`;
  $('state').textContent = STATES[s[STATE]];
  const faults = FAULTS.filter((_, bit) => s[MASK] & (1 << bit));
  $('faults').textContent = faults.length ? `⚠ ${faults.join(', ')}` : 'none';
  $('amps').textContent = `${s[AMPS].toFixed(1)} A`;
  $('socTrue').textContent = `${(100 * s[TRUE]).toFixed(1)} %`;
  $('errEkf').textContent = `${(100 * (s[EKF] - s[TRUE])).toFixed(1)} points`;
  $('errCc').textContent = `${(100 * (s[CC] - s[TRUE])).toFixed(1)} points`;
  drawCells(s);
  const column = (f) => log.samples.map(f);
  lineChart('socChart', [
    { colour: '--s1', values: column((r) => 100 * r[TRUE]) },
    { colour: '--s2', values: column((r) => 100 * r[EKF]) },
    { colour: '--s3', values: column((r) => 100 * r[CC]) },
  ], 1);
  lineChart('ampChart', [{ colour: '--s1', values: column((r) => r[AMPS]) }], 1);
  lineChart('tempChart', [{ colour: '--s2', values: column((r) => Math.max(...r[TEMPS])) }], 1);
  drawTimeline();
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
  playhead += (now - lastFrame) / 1000 * Number($('speed').value);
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

async function load(name) {
  setPlaying(false);
  $('error').textContent = '';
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
  $('about').textContent = SCENARIOS[name];
  $('scrub').max = log.samples.length - 1;
  $('events').replaceChildren(...log.events.sort((a, b) => a.t - b.t).map((event) => {
    const item = document.createElement('li');
    const after = log.onset >= 0 ? `, ${(event.t - log.onset).toFixed(1)} s after onset` : '';
    item.textContent = `${clockText(event.t)} ${event.fault.replaceAll('_', ' ')}${after}`;
    return item;
  }));
  seek(0);
}

makeGrid('voltGrid');
makeGrid('tempGrid');
for (const name of Object.keys(SCENARIOS)) $('scenario').add(new Option(name.replaceAll('_', ' '), name));
$('scenario').value = 'internal_short';
$('scenario').onchange = () => load($('scenario').value);
$('play').onclick = () => log && setPlaying(!playing);
$('scrub').oninput = () => log && seek(Number($('scrub').value));
for (const id of ['socChart', 'ampChart', 'tempChart', 'timeline']) {
  const move = (e) => {
    if (!log || (e.type === 'pointermove' && !e.buttons)) return;
    const box = $(id).getBoundingClientRect();
    const fraction = (e.clientX - box.left - LEFT) / (box.width - LEFT - 4);
    seek(Math.round(fraction * (log.samples.length - 1)));
  };
  $(id).onpointerdown = move;
  $(id).onpointermove = move;
}
window.addEventListener('resize', () => log && render());
load($('scenario').value);
