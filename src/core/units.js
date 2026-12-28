// Speed unit conversion utilities.
// Internal physics / planning / road limits always stay in SI (m/s).
// Only the presentation and input layers convert to/from display units.

export const SPEED_UNIT_KEY = 'human-drive-2d.speedUnit';
export const DEFAULT_SPEED_UNIT = 'kmh';
export const SPEED_UNIT_ORDER = Object.freeze(['kmh', 'mph', 'ms']);

export const SPEED_UNITS = Object.freeze({
  kmh: Object.freeze({
    id: 'kmh',
    label: 'km/h',
    factor: 3.6, // m/s -> km/h
    decimals: 1,
    sliderStep: 1,
    sliderDecimals: 0,
  }),
  mph: Object.freeze({
    id: 'mph',
    label: 'mph',
    factor: 2.236936,
    decimals: 1,
    sliderStep: 1,
    sliderDecimals: 0,
  }),
  ms: Object.freeze({
    id: 'ms',
    label: 'm/s',
    factor: 1.0,
    decimals: 1,
    sliderStep: 0.2,
    sliderDecimals: 1,
  }),
});

export function normalizeSpeedUnit(unit) {
  if (typeof unit !== 'string') return DEFAULT_SPEED_UNIT;
  const key = unit.toLowerCase().trim();
  if (key === 'km/h' || key === 'kph' || key === 'kmh') return 'kmh';
  if (key === 'mi/h' || key === 'mph') return 'mph';
  if (key === 'm/s' || key === 'ms') return 'ms';
  return DEFAULT_SPEED_UNIT;
}

export function getSpeedUnit(unit) {
  return SPEED_UNITS[normalizeSpeedUnit(unit)];
}

export function mpsToDisplay(mps, unit = DEFAULT_SPEED_UNIT) {
  const info = SPEED_UNITS[normalizeSpeedUnit(unit)];
  return Number(mps || 0) * info.factor;
}

export function displayToMps(displayValue, unit = DEFAULT_SPEED_UNIT) {
  const info = SPEED_UNITS[normalizeSpeedUnit(unit)];
  return Number(displayValue || 0) / info.factor;
}

export function formatSpeed(mps, unit = DEFAULT_SPEED_UNIT, digits = null) {
  const u = normalizeSpeedUnit(unit);
  const info = SPEED_UNITS[u];
  const d = digits === null || digits === undefined ? info.decimals : digits;
  return mpsToDisplay(mps, u).toFixed(d);
}

export function formatSpeedWithUnit(mps, unit = DEFAULT_SPEED_UNIT, digits = null) {
  const u = normalizeSpeedUnit(unit);
  return `${formatSpeed(mps, u, digits)} ${SPEED_UNITS[u].label}`;
}

export function cycleSpeedUnit(current) {
  const u = normalizeSpeedUnit(current);
  const idx = SPEED_UNIT_ORDER.indexOf(u);
  return SPEED_UNIT_ORDER[(idx + 1) % SPEED_UNIT_ORDER.length];
}

function roundTo(value, decimals) {
  const p = Math.pow(10, decimals);
  return Math.round(value * p) / p;
}

// Display range/step spec for a slider whose internal value is in m/s.
// Non-speed sliders pass through unchanged.
export function getSliderDisplaySpec(meta, unit = DEFAULT_SPEED_UNIT) {
  const u = normalizeSpeedUnit(unit);
  const info = SPEED_UNITS[u];
  if (!meta) return null;
  if (meta.valueKind !== 'speed') {
    const pass = (v) => v;
    return {
      key: meta.key,
      isSpeed: false,
      unitId: u,
      unitLabel: meta.unit || '',
      min: meta.min,
      max: meta.max,
      step: meta.step,
      decimals: meta.step < 0.1 ? 2 : 1,
      factor: 1,
      toDisplay: pass,
      fromDisplay: pass,
      formatDisplay: (d) => `${Number(d).toFixed(meta.step < 0.1 ? 2 : 1)}${meta.unit || ''}`,
      formatInternal: (v) => `${Number(v).toFixed(meta.step < 0.1 ? 2 : 1)}${meta.unit || ''}`,
    };
  }
  const eps = 1e-9;
  const min = roundTo(Math.floor(meta.min * info.factor + eps), info.sliderDecimals);
  const max = roundTo(Math.ceil(meta.max * info.factor - eps), info.sliderDecimals);
  const toDisplay = (mps) => mpsToDisplay(mps, u);
  const fromDisplay = (d) => {
    const mps = displayToMps(d, u);
    return mps < meta.min ? meta.min : mps > meta.max ? meta.max : mps;
  };
  return {
    key: meta.key,
    isSpeed: true,
    internalMin: meta.min,
    internalMax: meta.max,
    internalStep: meta.step,
    unitId: u,
    unitLabel: info.label,
    factor: info.factor,
    min,
    max,
    step: info.sliderStep,
    decimals: info.sliderDecimals,
    toDisplay,
    fromDisplay,
    formatDisplay: (d) => `${Number(d).toFixed(info.sliderDecimals)} ${info.label}`,
    formatInternal: (mps) => `${formatSpeed(mps, u, info.sliderDecimals)} ${info.label}`,
  };
}

export function loadSpeedUnit() {
  try {
    if (typeof localStorage === 'undefined') return DEFAULT_SPEED_UNIT;
    const stored = localStorage.getItem(SPEED_UNIT_KEY);
    return stored ? normalizeSpeedUnit(stored) : DEFAULT_SPEED_UNIT;
  } catch {
    return DEFAULT_SPEED_UNIT;
  }
}

export function saveSpeedUnit(unit) {
  const u = normalizeSpeedUnit(unit);
  try {
    if (typeof localStorage !== 'undefined') localStorage.setItem(SPEED_UNIT_KEY, u);
  } catch {
    // Storage unavailable: the in-memory selection still applies.
  }
  return u;
}
