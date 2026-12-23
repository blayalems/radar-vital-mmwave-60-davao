import { ChangeDetectionStrategy, Component, inject, ElementRef, ViewChild, AfterViewInit, OnDestroy, effect } from '@angular/core';
import { MAT_DIALOG_DATA, MatDialogModule, MatDialogRef } from '@angular/material/dialog';
import { MatButtonModule } from '@angular/material/button';
import { MatIconModule } from '@angular/material/icon';
import { StateService } from '../../services/state.service';
import { ChartRenderSchedulerService } from '../../services/chart-render-scheduler.service';
import { ThemeTokenCacheService } from '../../services/theme-token-cache.service';

export interface KpiZoomDialogData {
  metric: 'hr' | 'rr' | 'fps' | 'dist';
  title: string;
  unit: string;
  color: string;
}

@Component({
  selector: 'app-kpi-zoom-dialog',
  standalone: true,
  imports: [MatButtonModule, MatDialogModule, MatIconModule],
  template: `
    <h2 mat-dialog-title class="dialog-title-row">
      <mat-icon [style.color]="data.color" class="dialog-title-icon">{{ getIcon() }}</mat-icon>
      <span>{{ data.title }} Detailed Trend</span>
    </h2>
    
    <mat-dialog-content class="zoom-dialog-content">
      <div class="zoom-metric-hero">
        <div class="hero-value-group">
          <span class="hero-value">{{ getCurrentValue() }}</span>
          <span class="hero-unit">{{ data.unit }}</span>
        </div>
        @if (data.metric === 'hr' || data.metric === 'rr') {
          <div class="hero-meta-group">
            <span class="meta-label">Oximeter Reference:</span>
            <span class="meta-value">{{ getReferenceValue() }}</span>
          </div>
        } @else {
          <div class="hero-meta-group">
            <span class="meta-label">System Source:</span>
            <span class="meta-value">{{ data.metric === 'fps' ? 'DSP Processing Loop' : 'Spatial Radar Sensor' }}</span>
          </div>
        }
      </div>

      <div class="zoom-canvas-container">
        <canvas #zoomCanvas class="zoom-chart-canvas" role="img" [attr.aria-label]="canvasAriaLabel()"></canvas>
        @if (!hasChartPoints()) {
          <div class="zoom-empty-state" aria-hidden="true">
            <mat-icon>show_chart</mat-icon>
            <strong>Waiting for trend samples</strong>
            <span>At least two valid readings are required to plot this curve.</span>
          </div>
        }
      </div>

      @if (hasThresholds()) {
        <div class="thresholds-info-box">
          <mat-icon class="info-icon">tune</mat-icon>
          <div class="info-text">
            <strong>Active Safety Threshold Limits:</strong>
            <span class="threshold-vals">
              Low: {{ getThresholdLow() }} {{ data.unit }} | High: {{ getThresholdHigh() }} {{ data.unit }}
            </span>
          </div>
        </div>
      }
    </mat-dialog-content>
    
    <mat-dialog-actions align="end">
      <button mat-flat-button type="button" (click)="dialogRef.close()" class="mat-tonal-button">Dismiss</button>
    </mat-dialog-actions>
  `,
  styles: [`
    .dialog-title-row {
      display: flex;
      align-items: center;
      gap: 12px;
      margin: 0;
      padding: 16px 24px;
      font-size: 20px;
      font-weight: 600;
    }
    .dialog-title-icon {
      flex: 0 0 28px;
      font-size: 28px;
      width: 28px;
      height: 28px;
    }
    .zoom-dialog-content {
      box-sizing: border-box;
      display: flex;
      flex-direction: column;
      gap: 20px;
      min-width: 0;
      max-width: 580px;
      width: 100%;
      padding: 8px 24px 20px 24px;
    }
    .zoom-metric-hero {
      display: flex;
      align-items: baseline;
      justify-content: space-between;
      flex-wrap: wrap;
      gap: 12px;
      padding: 16px;
      background: var(--md-sys-color-surface-container-low);
      border-radius: var(--rv-r1, 12px);
    }
    .hero-value-group {
      display: flex;
      align-items: baseline;
      gap: 4px;
    }
    .hero-value {
      font-size: 36px;
      font-weight: 700;
      font-variant-numeric: tabular-nums;
      color: var(--md-sys-color-on-surface);
    }
    .hero-unit {
      font-size: 14px;
      color: var(--md-sys-color-on-surface-variant);
      font-weight: 500;
    }
    .hero-meta-group {
      display: flex;
      flex-direction: column;
      align-items: flex-end;
      font-size: 12px;
    }
    .meta-label {
      color: var(--md-sys-color-on-surface-variant);
    }
    .meta-value {
      font-weight: 600;
      font-variant-numeric: tabular-nums;
      color: var(--md-sys-color-primary);
    }
    .zoom-canvas-container {
      position: relative;
      width: 100%;
      height: 180px;
      background: var(--md-sys-color-surface-container-lowest);
      border: 1px solid var(--md-sys-color-outline-variant);
      border-radius: var(--rv-r1, 12px);
      overflow: hidden;
    }
    .zoom-chart-canvas {
      width: 100%;
      height: 100%;
      display: block;
    }
    .zoom-empty-state {
      position: absolute;
      inset: 12px;
      display: grid;
      place-content: center;
      justify-items: start;
      gap: 4px;
      padding: 12px 16px;
      color: var(--md-sys-color-on-surface-variant);
      pointer-events: none;
    }
    .zoom-empty-state mat-icon {
      width: 24px;
      height: 24px;
      font-size: 24px;
      color: var(--md-sys-color-primary);
    }
    .zoom-empty-state strong {
      font-size: 0.9rem;
      color: var(--md-sys-color-on-surface);
    }
    .zoom-empty-state span {
      max-width: 65ch;
      font-size: 0.78rem;
      line-height: 1.4;
    }
    .thresholds-info-box {
      display: flex;
      align-items: center;
      gap: 12px;
      padding: 12px 16px;
      background: var(--md-sys-color-secondary-container);
      color: var(--md-sys-color-on-secondary-container);
      border-radius: var(--rv-r2, 8px);
      font-size: 13px;
    }
    .info-icon {
      flex-shrink: 0;
      color: var(--md-sys-color-primary);
    }
    .info-text {
      display: flex;
      flex-direction: column;
      gap: 2px;
    }
    .threshold-vals {
      font-variant-numeric: tabular-nums;
    }
    :host-context(html[data-theme='hc']) .zoom-metric-hero,
    :host-context(html[data-theme='hc']) .zoom-canvas-container,
    :host-context(html[data-theme='hc']) .thresholds-info-box {
      background: #000000;
      color: #ffffff;
      border: 1px solid #ffffff;
    }
    :host-context(html[data-theme='hc']) .info-icon {
      color: #ffffff;
    }
  `],
  changeDetection: ChangeDetectionStrategy.OnPush
})
export class KpiZoomDialogComponent implements AfterViewInit, OnDestroy {
  readonly data = inject<KpiZoomDialogData>(MAT_DIALOG_DATA);
  readonly dialogRef = inject(MatDialogRef<KpiZoomDialogComponent>);
  private readonly state = inject(StateService);
  private readonly renderScheduler = inject(ChartRenderSchedulerService);
  private readonly themeTokens = inject(ThemeTokenCacheService, { optional: true });

  @ViewChild('zoomCanvas', { static: false }) zoomCanvas!: ElementRef<HTMLCanvasElement>;
  private resizeObserver: ResizeObserver | null = null;
  private viewReady = false;

  constructor() {
    effect(() => {
      // Re-trigger draw on new payload, theme/palette change, or threshold updates
      this.state.lastPayload();
      this.state.spark();
      this.state.theme();
      this.state.palette();
      this.state.kpiThresholds();
      this.requestDraw();
    });
  }

  ngAfterViewInit() {
    this.viewReady = true;
    if (typeof ResizeObserver !== 'undefined' && this.zoomCanvas) {
      this.resizeObserver = new ResizeObserver(() => this.requestDraw());
      this.resizeObserver.observe(this.zoomCanvas.nativeElement);
    }
    this.requestDraw();
  }

  ngOnDestroy() {
    this.renderScheduler.cancel(this);
    this.resizeObserver?.disconnect();
  }

  getIcon(): string {
    switch (this.data.metric) {
      case 'hr': return 'ecg_heart';
      case 'rr': return 'air';
      case 'fps': return 'speed';
      case 'dist': return 'radar';
    }
  }

  private getMetricSeries(): number[] {
    const spark = this.state.spark();
    switch (this.data.metric) {
      case 'hr': return spark.hr;
      case 'rr': return spark.rr;
      case 'fps': return spark.fps;
      case 'dist': return spark.dist;
    }
  }

  hasChartPoints(): boolean {
    const data = this.getMetricSeries();
    const isPositiveMetric = this.data.metric === 'hr' || this.data.metric === 'rr';
    return data.length >= 2 && data.filter(val => Number.isFinite(val) && (!isPositiveMetric || val > 0)).length >= 2;
  }

  canvasAriaLabel(): string {
    const base = `${this.data.title} detailed real-time trend chart`;
    return this.hasChartPoints() ? base : `${base}. Waiting for trend samples.`;
  }

  getCurrentValue(): string {
    const payload = this.state.lastPayload() as any;
    if (!payload) return '--';
    switch (this.data.metric) {
      case 'hr': return payload.radar?.reported_hr ? Math.round(payload.radar.reported_hr).toString() : '--';
      case 'rr': return payload.radar?.reported_rr ? Math.round(payload.radar.reported_rr).toString() : '--';
      case 'fps': {
        const direct = payload.radar?.fps_hz ?? payload.radar?.fps;
        if (direct !== undefined && direct !== null) return Number(direct).toFixed(1);
        const series = payload?.series as Record<string, unknown> | undefined;
        const timestamps = (series?.['ts'] ?? series?.['t']) as number[] | undefined;
        if (timestamps && Array.isArray(timestamps) && timestamps.length >= 3) {
          const numTimestamps = timestamps.map(t => Number(t)).filter(Number.isFinite);
          const deltas = numTimestamps.slice(1).map((val, idx) => val - numTimestamps[idx]).filter(val => val > 0);
          if (deltas.length > 0) {
            deltas.sort((a, b) => a - b);
            const median = deltas[Math.floor(deltas.length / 2)];
            if (median > 0) return (1 / median).toFixed(1);
          }
        }
        return '--';
      }
      case 'dist': return payload.radar?.distance_cm ? Math.round(payload.radar.distance_cm).toString() : '--';
    }
  }

  getReferenceValue(): string {
    const payload = this.state.lastPayload() as any;
    if (!payload) return 'no reference';
    switch (this.data.metric) {
      case 'hr': return payload.ble?.hr ? `${Math.round(payload.ble.hr)} bpm` : 'no reference';
      case 'rr': return payload.ble?.rr ? `${Math.round(payload.ble.rr)} br/min` : 'no reference';
      default: return 'no reference';
    }
  }

  hasThresholds(): boolean {
    return this.data.metric === 'hr' || this.data.metric === 'rr';
  }

  getThresholdLow(): number {
    const t = this.state.kpiThresholds();
    return this.data.metric === 'hr' ? t.hrLow : t.rrLow;
  }

  getThresholdHigh(): number {
    const t = this.state.kpiThresholds();
    return this.data.metric === 'hr' ? t.hrHigh : t.rrHigh;
  }

  private requestDraw() {
    if (!this.viewReady) return;
    this.renderScheduler.request(
      this,
      () => this.drawChart(),
      () => this.renderScheduler.canvasVisible(this.zoomCanvas?.nativeElement),
      100
    );
  }

  private drawChart() {
    if (!this.zoomCanvas) return;
    const canvas = this.zoomCanvas.nativeElement;
    const w = canvas.clientWidth;
    const h = canvas.clientHeight;
    if (w <= 0 || h <= 0) return;

    const dpr = window.devicePixelRatio || 1;

    if (canvas.width !== w * dpr || canvas.height !== h * dpr) {
      canvas.width = w * dpr;
      canvas.height = h * dpr;
    }
    const ctx = canvas.getContext('2d');
    if (!ctx) return;
    ctx.resetTransform();
    ctx.scale(dpr, dpr);
    ctx.clearRect(0, 0, w, h);

    const pad = 20;
    const innerW = w - pad * 2;
    const innerH = h - pad * 2;
    if (innerW <= 0 || innerH <= 0) return;

    const data = this.getMetricSeries();
    const isPositiveMetric = this.data.metric === 'hr' || this.data.metric === 'rr';
    const validPoints = data.filter(val => Number.isFinite(val) && (!isPositiveMetric || val > 0));
    if (data.length < 2 || validPoints.length < 2) return;

    const thresholds = this.state.kpiThresholds();
    let minV = Math.min(...validPoints);
    let maxV = Math.max(...validPoints);

    if (this.data.metric === 'hr') {
      minV = Math.min(minV, thresholds.hrLow - 10);
      maxV = Math.max(maxV, thresholds.hrHigh + 10);
    } else if (this.data.metric === 'rr') {
      minV = Math.min(minV, thresholds.rrLow - 3);
      maxV = Math.max(maxV, thresholds.rrHigh + 3);
    }

    const diff = Math.max(1, maxV - minV);

    // Draw Grid Lines
    const readToken = (token: string, fallback: string): string =>
      this.themeTokens
        ? this.themeTokens.getToken(token, fallback)
        : (getComputedStyle(canvas).getPropertyValue(token).trim() || fallback);
    const outlineColor = readToken('--md-sys-color-outline-variant', '#d3dfec');
    const labelColor = readToken('--md-sys-color-on-surface-variant', '#4d5e74');
    const errorColor = readToken('--md-sys-color-error', '#ba1a1a');
    const uiFont = readToken('--rvt-ui-font', 'system-ui, sans-serif');
    ctx.strokeStyle = outlineColor;
    ctx.fillStyle = labelColor;
    ctx.font = `10px ${uiFont}`;
    ctx.lineWidth = 1;
    for (let i = 0; i <= 4; i++) {
      const y = pad + (innerH * i / 4);
      ctx.beginPath();
      ctx.moveTo(pad, y);
      ctx.lineTo(w - pad, y);
      ctx.stroke();

      // Draw horizontal value labels
      const gridVal = maxV - (diff * i / 4);
      ctx.fillText(Math.round(gridVal).toString(), 4, y + 3);
    }

    // Draw safety thresholds as dotted lines using semantic error token
    if (this.hasThresholds()) {
      const low = this.getThresholdLow();
      const high = this.getThresholdHigh();
      ctx.save();
      ctx.strokeStyle = errorColor;
      ctx.globalAlpha = 0.45;
      ctx.lineWidth = 1.5;
      ctx.setLineDash([4, 4]);

      const yLow = pad + innerH - ((low - minV) / diff) * innerH;
      ctx.beginPath();
      ctx.moveTo(pad, yLow);
      ctx.lineTo(w - pad, yLow);
      ctx.stroke();

      const yHigh = pad + innerH - ((high - minV) / diff) * innerH;
      ctx.beginPath();
      ctx.moveTo(pad, yHigh);
      ctx.lineTo(w - pad, yHigh);
      ctx.stroke();

      ctx.restore();
    }

    // Draw Main Trend Curve (breaking cleanly across NaN / <=0 dropouts)
    ctx.strokeStyle = this.resolveColor(this.data.color, canvas);
    ctx.lineWidth = 3.5;
    ctx.beginPath();

    const count = data.length;
    let inSegment = false;
    data.forEach((val, idx) => {
      if (!Number.isFinite(val) || (isPositiveMetric && val <= 0)) {
        inSegment = false;
        return;
      }
      const x = pad + (idx / (count - 1)) * innerW;
      const y = pad + innerH - ((val - minV) / diff) * innerH;

      if (!inSegment) {
        ctx.moveTo(x, y);
        inSegment = true;
      } else {
        ctx.lineTo(x, y);
      }
    });
    ctx.stroke();
  }

  private resolveColor(raw: string, canvas: HTMLCanvasElement): string {
    const match = /^var\((--[\w-]+)(?:,\s*(.+))?\)$/.exec(raw.trim());
    if (!match) return raw;
    const fallback = match[2] || '#36618e';
    if (this.themeTokens) {
      return this.themeTokens.getToken(match[1], fallback);
    }
    const resolved = getComputedStyle(canvas).getPropertyValue(match[1]).trim();
    return resolved || fallback;
  }
}
