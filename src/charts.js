// ============================================================================
// SPImulaDOR — Real-Time 2D Canvas Telemetry, Gait Phase & Trajectory Plotter
// ============================================================================

import { GAIT_TYPES } from './kinematics.js';

export class TelemetryCharts {
  constructor(phaseCanvas, waveCanvas, engine) {
    this.phaseCanvas = phaseCanvas;
    this.waveCanvas = waveCanvas;
    this.engine = engine;
    this.activeMetric = 'phiDeg'; // 'phiDeg' | 'alphaDeg' | 'betaDeg' | 'slipMm' | 'liftMm' | 'detJ'
  }

  draw() {
    this._drawGaitPhaseBars();
    this._drawWaveforms();
  }

  _syncCanvasSize(canvas) {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const w = canvas.clientWidth || 300;
    const h = canvas.clientHeight || 120;
    if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
      canvas.width = Math.round(w * dpr);
      canvas.height = Math.round(h * dpr);
    }
    const ctx = canvas.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    return { ctx, w, h };
  }

  _drawGaitPhaseBars() {
    const { ctx, w, h } = this._syncCanvasSize(this.phaseCanvas);
    const eng = this.engine;
    ctx.clearRect(0, 0, w, h);

    const padL = 56;
    const padR = 12;
    const barW = w - padL - padR;
    const rowH = (h - 16) / 4;

    // Draw background grid for 0, 0.25, 0.5, 0.75, 1.0
    ctx.strokeStyle = '#1e293b';
    ctx.lineWidth = 1;
    for (const f of [0, 0.25, 0.5, 0.75, 1.0]) {
      const x = padL + f * barW;
      ctx.beginPath();
      ctx.moveTo(x, 4);
      ctx.lineTo(x, h - 10);
      ctx.stroke();
    }

    const r = eng.swingRatio;
    const isPush = eng.gaitType === GAIT_TYPES.PUSH;
    const slotIntervals = [
      [0.32, 0.47],
      [0.47, 0.62],
      [0.66, 0.81],
      [0.81, 0.96],
    ];

    for (let i = 0; i < 4; i++) {
      const cfg = eng.legs[i];
      const tel = eng.legTelemetry[i];
      const yTop = 6 + i * rowH;
      const bh = Math.max(10, rowH - 5);

      // Label
      ctx.fillStyle = cfg.color;
      ctx.font = '600 11px Inter, system-ui, sans-serif';
      ctx.fillText(cfg.ruCode, 6, yTop + bh * 0.74);

      // Stance background bar
      ctx.fillStyle = '#172033';
      ctx.fillRect(padL, yTop, barW, bh);

      if (isPush) {
        // [0.00..0.28]: Synchronous 4-foot PUSH propulsion
        ctx.fillStyle = 'rgba(56, 189, 248, 0.28)';
        ctx.fillRect(padL, yTop, 0.28 * barW, bh);

        // CoM shift intervals [0.28..0.32], [0.62..0.66], [0.96..1.00]
        ctx.fillStyle = 'rgba(251, 191, 36, 0.20)';
        ctx.fillRect(padL + 0.28 * barW, yTop, 0.04 * barW, bh);
        ctx.fillRect(padL + 0.62 * barW, yTop, 0.04 * barW, bh);
        ctx.fillRect(padL + 0.96 * barW, yTop, 0.04 * barW, bh);

        // Individual leg's sequential swing window
        const slotIdx = eng.pushState ? eng.pushState.order.indexOf(i) : -1;
        if (slotIdx >= 0) {
          const [s0, s1] = slotIntervals[slotIdx];
          ctx.fillStyle = 'rgba(244, 63, 94, 0.34)';
          ctx.fillRect(padL + s0 * barW, yTop, (s1 - s0) * barW, bh);
        }

        // Global cycle playhead
        const curX = padL + eng.phase * barW;
        ctx.strokeStyle = cfg.color;
        ctx.lineWidth = 2.2;
        ctx.beginPath();
        ctx.moveTo(curX, yTop - 1);
        ctx.lineTo(curX, yTop + bh + 1);
        ctx.stroke();
      } else {
        const swingPx = r * barW;
        ctx.fillStyle = 'rgba(244, 63, 94, 0.28)';
        ctx.fillRect(padL, yTop, swingPx, bh);

        if (eng.ablations.trapezoidSwing) {
          ctx.fillStyle = 'rgba(251, 191, 36, 0.25)';
          ctx.fillRect(padL + 0.18 * swingPx, yTop, 0.62 * swingPx, bh);
        }

        ctx.fillStyle = 'rgba(56, 189, 248, 0.16)';
        ctx.fillRect(padL + swingPx, yTop, barW - swingPx, bh);

        const curX = padL + tel.legPhase * barW;
        ctx.strokeStyle = cfg.color;
        ctx.lineWidth = 2.2;
        ctx.beginPath();
        ctx.moveTo(curX, yTop - 1);
        ctx.lineTo(curX, yTop + bh + 1);
        ctx.stroke();
      }

      // Status dot (Swing vs Stance)
      ctx.fillStyle = tel.inSwing ? '#fb7185' : '#34d399';
      ctx.beginPath();
      ctx.arc(padL - 8, yTop + bh * 0.5, 3.2, 0, Math.PI * 2);
      ctx.fill();
    }
  }

  _drawWaveforms() {
    const { ctx, w, h } = this._syncCanvasSize(this.waveCanvas);
    const eng = this.engine;
    const hist = eng.history;
    ctx.clearRect(0, 0, w, h);

    const seriesList = hist[this.activeMetric];
    if (!seriesList || hist.t.length < 2) return;

    const padL = 42;
    const padR = 10;
    const padT = 10;
    const padB = 16;
    const plotW = w - padL - padR;
    const plotH = h - padT - padB;

    const ranges = {
      phiDeg:   { min: -55, max: 55, unit: '°' },
      alphaDeg: { min: -75, max: 45, unit: '°' },
      betaDeg:  { min: 40,  max: 140, unit: '°' },
      slipMm:   { min: 0,   max: 15, unit: ' мм' },
      liftMm:   { min: -5,  max: 40, unit: ' мм' },
      detJ:     { min: 0,   max: 450, unit: 'k' },
    };

    let { min, max, unit } = ranges[this.activeMetric] || { min: -50, max: 50, unit: '' };
    // Auto-expand max if slip exceeds 15 mm (e.g. in incompatible vector test!)
    for (let i = 0; i < 4; i++) {
      for (const v of seriesList[i]) {
        if (v > max) max = Math.ceil(v * 1.1);
        if (v < min) min = Math.floor(v * 1.1);
      }
    }
    const span = Math.max(1e-3, max - min);

    // Horizontal reference lines (min, mid/zero, max)
    ctx.strokeStyle = '#1e293b';
    ctx.lineWidth = 1;
    const refVals = min < 0 && max > 0 ? [min, 0, max] : [min, 0.5 * (min + max), max];
    ctx.fillStyle = '#64748b';
    ctx.font = '10px JetBrains Mono, monospace';
    for (const rv of refVals) {
      const y = padT + plotH * (1 - (rv - min) / span);
      ctx.beginPath();
      ctx.moveTo(padL, y);
      ctx.lineTo(w - padR, y);
      ctx.stroke();
      ctx.fillText(`${Math.round(rv)}${unit}`, 4, y + 3);
    }

    // Draw LF asymmetric limit lines [-51, +37] when viewing phiDeg!
    if (this.activeMetric === 'phiDeg') {
      ctx.save();
      ctx.setLineDash([4, 4]);
      ctx.strokeStyle = 'rgba(251, 191, 36, 0.45)';
      for (const lim of [-51, 37]) {
        const y = padT + plotH * (1 - (lim - min) / span);
        ctx.beginPath();
        ctx.moveTo(padL, y);
        ctx.lineTo(w - padR, y);
        ctx.stroke();
      }
      ctx.restore();
    }

    // Plot 4 leg curves
    const n = hist.t.length;
    for (let i = 0; i < 4; i++) {
      const arr = seriesList[i];
      ctx.strokeStyle = eng.legs[i].color;
      ctx.lineWidth = 1.7;
      ctx.beginPath();
      for (let k = 0; k < n; k++) {
        const x = padL + (k / (hist.maxPoints - 1)) * plotW;
        const y = padT + plotH * (1 - (arr[k] - min) / span);
        if (k === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      }
      ctx.stroke();
    }
  }
}
