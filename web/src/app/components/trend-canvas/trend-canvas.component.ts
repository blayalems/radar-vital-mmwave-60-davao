import { ChangeDetectionStrategy, Component, ElementRef, ViewChild, AfterViewInit, OnDestroy, HostListener, signal, computed, effect, inject, input } from '@angular/core';
import { MatButtonModule } from '@angular/material/button';
import { MatIconModule } from '@angular/material/icon';
import { StateService } from '../../services/state.service';
import { ChartAnnotation } from '../../models/rvt.models';
import { ChartRenderSchedulerService } from '../../services/chart-render-scheduler.service';
import { ThemeTokenCacheService } from '../../services/theme-token-cache.service';

export type TrendSampleState = 'empty' | 'warming' | 'ready';

export interface TrendSampleStatus {
  state: TrendSampleState;
  title: string;
  detail: string;
}

export function countValidTrendSamples(samples: readonly number[]): number {
  return samples.filter(value => Number.isFinite(value) && value > 0).length;
}

export function describeTrendSamples(sampleCount: number, minimumReadySamples = 10): TrendSampleStatus {
  const count = Math.max(0, Math.floor(Number.isFinite(sampleCount) ? sampleCount : 0));
  const minimum = Math.max(2, Math.floor(Number.isFinite(minimumReadySamples) ? minimumReadySamples : 10));
  if (count === 0) {
    return {
      state: 'empty',
      title: 'No trend samples yet',
      detail: 'Waiting for the first valid published reading.'
    };
  }
  if (count < minimum) {
    return {
      state: 'warming',
      title: 'Trend warming up',
      detail: `${count} of ${minimum} valid samples collected.`
    };
  }
  return {
    state: 'ready',
    title: 'Trend ready',
    detail: `${count} samples available.`
  };
}

@Component({
  selector: 'trend-canvas',
  standalone: true,
  imports: [MatButtonModule, MatIconModule],
  template: `
    <div class="trend-canvas-container" [attr.data-sample-state]="sampleStatus().state">
      <canvas #canvas class="large-trend-canvas"
              role="img"
              [attr.aria-label]="accessibleLabel()"
              (wheel)="onWheel($event)"
              (touchstart)="onTouchStart($event)"
              (touchmove)="onTouchMove($event)"
              (touchend)="onTouchEnd($event)">
      </canvas>
      @if (isZoomed()) {
        <div class="zoom-indicator-overlay">
          Zoomed (showing {{ visiblePointsCount() }} / {{ totalPointsCount() }} samples)
        </div>
        <button mat-icon-button type="button" class="reset-zoom-btn" (click)="$event.stopPropagation(); resetZoom()" aria-label="Reset zoom" title="Reset zoom">
          <mat-icon class="reset-zoom-icon">zoom_out_map</mat-icon>
        </button>
      }
      @if (sampleStatus().state !== 'ready') {
        <div class="trend-sample-state" aria-hidden="true">
          <mat-icon>{{ sampleStatus().state === 'empty' ? 'monitor_heart' : 'hourglass_top' }}</mat-icon>
          <strong>{{ sampleStatus().title }}</strong>
          <span>{{ sampleStatus().detail }}</span>
        </div>
      }
    </div>
  `,
  styles: [`
    :host {
      display: block;
      width: 100%;
      height: 100%;
    }

    .trend-canvas-container {
      position: relative;
      width: 100%;
      height: 100%;
    }

    .large-trend-canvas {
      display: block;
      width: 100%;
      height: 100%;
    }

    .zoom-indicator-overlay {
      position: absolute;
      bottom: 8px;
      left: 8px;
      z-index: 10;
      padding: 4px 8px;
      border: 1px solid var(--md-sys-color-outline-variant);
      border-radius: var(--rv-r2, 8px);
      background: var(--md-sys-color-surface-container-highest, var(--md-sys-color-surface-container-high));
      color: var(--md-sys-color-on-surface);
      font-family: var(--rvt-mono-font, "JetBrains Mono", ui-monospace, monospace);
      font-size: 0.72rem;
      font-variant-numeric: tabular-nums;
      pointer-events: none;
    }

    .reset-zoom-btn {
      position: absolute;
      top: 8px;
      right: 8px;
      z-index: 10;
      width: 40px;
      height: 40px;
      border: 1px solid var(--md-sys-color-outline-variant);
      background: var(--md-sys-color-surface-container-highest, var(--md-sys-color-surface-container-high));
      color: var(--md-sys-color-on-surface);
    }

    .reset-zoom-icon {
      width: 20px;
      height: 20px;
      font-size: 20px;
    }

    .trend-sample-state {
      position: absolute;
      inset: 16px;
      display: grid;
      place-content: center;
      justify-items: start;
      gap: 6px;
      padding: 18px;
      border: none;
      border-radius: var(--rv-r1, 12px);
      color: var(--md-sys-color-on-surface-variant);
      background: transparent;
      text-align: left;
      pointer-events: none;
    }

    .trend-sample-state mat-icon {
      width: 28px;
      height: 28px;
      color: var(--md-sys-color-primary);
      font-size: 28px;
    }

    .trend-sample-state strong {
      color: var(--md-sys-color-on-surface);
      font-size: 0.95rem;
    }

    .trend-sample-state span {
      max-width: 65ch;
      font-size: 0.8rem;
      line-height: 1.4;
    }

    :host-context(html[data-theme='hc']) .zoom-indicator-overlay,
    :host-context(html[data-theme='hc']) .reset-zoom-btn {
      background: #000000;
      color: #ffffff;
      border: 1px solid #ffffff;
    }

    @media (max-width: 760px), (pointer: coarse) {
      .reset-zoom-btn {
        width: 44px;
        height: 44px;
        min-width: 44px;
        min-height: 44px;
      }
    }
  `],
  changeDetection: ChangeDetectionStrategy.OnPush
})
export class TrendCanvasComponent implements AfterViewInit, OnDestroy {
  protected readonly state = inject(StateService);
  private readonly renderScheduler = inject(ChartRenderSchedulerService);
  private readonly themeTokens = inject(ThemeTokenCacheService, { optional: true });

  // Inputs
  data = input<number[]>([]);
  color = input<string>('rgba(0,164,150,0.95)');
  minV = input<number>(0);
  maxV = input<number>(100);
  type = input<'hr' | 'rr'>();
  ariaLabel = input<string>('');
  ghostData = input<number[]>([]);
  ghostSessionLabel = input<string | null>(null);
  ghostSessionActive = input<boolean>(false);
  annotations = input<ChartAnnotation[]>([]);
  minimumReadySamples = input<number>(10);

  @ViewChild('canvas', { static: true }) canvasRef!: ElementRef<HTMLCanvasElement>;

  get nativeCanvas(): HTMLCanvasElement {
    return this.canvasRef.nativeElement;
  }

  // Zoom range fractions
  zoomStartFraction = signal<number>(0);
  zoomEndFraction = signal<number>(1);

  isZoomed = computed(() => this.zoomStartFraction() > 0 || this.zoomEndFraction() < 1);
  totalPointsCount = computed(() => this.data().length);
  protected readonly sampleStatus = computed(() => (
    describeTrendSamples(countValidTrendSamples(this.data()), this.minimumReadySamples())
  ));
  protected readonly accessibleLabel = computed(() => {
    const base = this.ariaLabel().trim();
    const status = this.sampleStatus();
    if (status.state === 'ready') return base;
    const separator = base && !base.endsWith('.') ? '.' : '';
    return `${base}${separator} ${status.title}. ${status.detail}`.trim();
  });
  visiblePointsCount = computed(() => {
    const N = this.data().length;
    if (N < 10) return N;
    let startIdx = Math.round(this.zoomStartFraction() * (N - 1));
    let endIdx = Math.round(this.zoomEndFraction() * (N - 1));
    if (endIdx - startIdx + 1 < 10) {
      const diff = 10 - (endIdx - startIdx + 1);
      startIdx = Math.max(0, startIdx - Math.floor(diff / 2));
      endIdx = Math.min(N - 1, startIdx + 9);
      startIdx = Math.max(0, endIdx - 9);
    }
    return endIdx - startIdx + 1;
  });

  private resizeObserver: ResizeObserver | null = null;

  // Touch gesture state
  private lastTouchDistance = 0;
  private lastTouchCenterPct = 0.5;

  constructor() {
    effect(() => {
      // Bind reactivity to signals
      this.data();
      this.color();
      this.minV();
      this.maxV();
      this.type();
      this.annotations();
      this.ghostData();
      this.ghostSessionLabel();
      this.ghostSessionActive();
      this.zoomStartFraction();
      this.zoomEndFraction();
      this.state.theme();
      this.state.palette();

      this.requestDraw();
    });
  }

  ngAfterViewInit() {
    if (typeof ResizeObserver !== 'undefined') {
      this.resizeObserver = new ResizeObserver(() => this.requestDraw());
      this.resizeObserver.observe(this.canvasRef.nativeElement);
    }
    this.requestDraw();
  }

  ngOnDestroy() {
    this.renderScheduler.cancel(this);
    this.resizeObserver?.disconnect();
  }

  @HostListener('document:keydown', ['$event'])
  onKeydown(event: KeyboardEvent): void {
    if (!this.isZoomed()) return;
    if (!this.renderScheduler.canvasVisible(this.canvasRef?.nativeElement)) return;
    const target = event.target instanceof Element ? event.target : null;
    if (target?.closest('input, textarea, select, [contenteditable], [role="textbox"]')) return;

    if (event.key.toLowerCase() === 'z') {
      this.resetZoom();
    }
  }

  resetZoom(): void {
    this.zoomStartFraction.set(0);
    this.zoomEndFraction.set(1);
    this.requestDraw();
  }

  onWheel(event: WheelEvent): void {
    const N = this.data().length;
    if (N < 10) return;

    event.preventDefault();
    const rect = this.canvasRef.nativeElement.getBoundingClientRect();
    const clickX = event.clientX - rect.left;
    const w = rect.width;
    const pad = 16;
    const innerW = w - pad * 2;
    if (innerW <= 0) return;

    const xPct = Math.max(0, Math.min(1, (clickX - pad) / innerW));
    const zoomFactor = event.deltaY < 0 ? 0.9 : 1.1;
    this.zoom(zoomFactor, xPct);
  }

  onTouchStart(event: TouchEvent): void {
    if (event.touches.length === 2) {
      event.preventDefault();
      this.lastTouchDistance = this.getTouchDistance(event.touches);
      this.lastTouchCenterPct = this.getTouchCenterPct(event.touches);
    }
  }

  onTouchMove(event: TouchEvent): void {
    if (event.touches.length === 2) {
      event.preventDefault();
      const dist = this.getTouchDistance(event.touches);
      const centerPct = this.getTouchCenterPct(event.touches);

      if (this.lastTouchDistance > 0 && Math.abs(dist - this.lastTouchDistance) > 2) {
        const zoomFactor = this.lastTouchDistance / dist;
        this.zoom(zoomFactor, centerPct);
        this.lastTouchDistance = dist;
        this.lastTouchCenterPct = centerPct;
      }
    }
  }

  onTouchEnd(event: TouchEvent): void {
    if (event.touches.length < 2) {
      this.lastTouchDistance = 0;
    }
  }

  private getTouchDistance(touches: TouchList): number {
    const dx = touches[0].clientX - touches[1].clientX;
    const dy = touches[0].clientY - touches[1].clientY;
    return Math.sqrt(dx * dx + dy * dy);
  }

  private getTouchCenterPct(touches: TouchList): number {
    const rect = this.canvasRef.nativeElement.getBoundingClientRect();
    const pad = 16;
    const innerW = rect.width - pad * 2;
    if (innerW <= 0) return 0.5;

    const midX = (touches[0].clientX + touches[1].clientX) / 2;
    const relativeX = midX - rect.left;
    return Math.max(0, Math.min(1, (relativeX - pad) / innerW));
  }

  zoom(factor: number, centerPct: number): void {
    const N = this.data().length;
    if (N < 10) return;

    const currentStart = this.zoomStartFraction();
    const currentEnd = this.zoomEndFraction();
    const currentSpan = currentEnd - currentStart;

    let newSpan = currentSpan * factor;
    const minSpan = 9 / (N - 1);
    if (newSpan < minSpan) {
      newSpan = minSpan;
    }
    if (newSpan > 1.0) {
      newSpan = 1.0;
    }

    const centerVal = currentStart + centerPct * currentSpan;
    let newStart = centerVal - centerPct * newSpan;
    let newEnd = newStart + newSpan;

    if (newStart < 0) {
      newStart = 0;
      newEnd = newSpan;
    }
    if (newEnd > 1.0) {
      newEnd = 1.0;
      newStart = 1.0 - newSpan;
    }

    if (newSpan >= 0.99) {
      this.resetZoom();
    } else {
      this.zoomStartFraction.set(newStart);
      this.zoomEndFraction.set(newEnd);
    }
    this.requestDraw();
  }

  mapZoomedXPctToFull(zoomedXPct: number): number {
    if (!this.isZoomed()) return zoomedXPct;
    const N = this.data().length;
    if (N < 10) return zoomedXPct;
    let startIdx = Math.round(this.zoomStartFraction() * (N - 1));
    let endIdx = Math.round(this.zoomEndFraction() * (N - 1));
    if (endIdx - startIdx + 1 < 10) {
      const diff = 10 - (endIdx - startIdx + 1);
      startIdx = Math.max(0, startIdx - Math.floor(diff / 2));
      endIdx = Math.min(N - 1, startIdx + 9);
      startIdx = Math.max(0, endIdx - 9);
    }
    const clickIdx = startIdx + zoomedXPct * (endIdx - startIdx);
    return clickIdx / (N - 1);
  }

  requestDraw(): void {
    this.renderScheduler.request(
      this,
      () => this.draw(),
      () => this.renderScheduler.canvasVisible(this.canvasRef?.nativeElement),
      100
    );
  }

  private draw() {
    const canvas = this.canvasRef.nativeElement;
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

    const pad = 16;
    const innerW = w - pad * 2;
    const innerH = h - pad * 2;
    if (innerW <= 0 || innerH <= 0) return;
    const rawData = this.data();
    const N = rawData.length;

    let startIdx = 0;
    let endIdx = Math.max(0, N - 1);
    if (N >= 10) {
      startIdx = Math.round(this.zoomStartFraction() * (N - 1));
      endIdx = Math.round(this.zoomEndFraction() * (N - 1));
      if (endIdx - startIdx + 1 < 10) {
        const diff = 10 - (endIdx - startIdx + 1);
        startIdx = Math.max(0, startIdx - Math.floor(diff / 2));
        endIdx = Math.min(N - 1, startIdx + 9);
        startIdx = Math.max(0, endIdx - 9);
      }
    }

    const visibleData = rawData.slice(startIdx, endIdx + 1);
    const count = visibleData.length;
    const minV = this.minV();
    const maxV = this.maxV();
    const diff = Math.max(1, maxV - minV);
    const type = this.type();

    const errorColor = this.canvasToken(canvas, '--md-sys-color-error', '#ba1a1a');

    // Render threshold breach warning bands
    if (type) {
      const thresholds = this.state.kpiThresholds();
      const lowLimit = type === 'hr' ? thresholds.hrLow : thresholds.rrLow;
      const highLimit = type === 'hr' ? thresholds.hrHigh : thresholds.rrHigh;

      const yLow = pad + innerH - ((lowLimit - minV) / diff) * innerH;
      const yHigh = pad + innerH - ((highLimit - minV) / diff) * innerH;

      ctx.save();
      ctx.fillStyle = errorColor;
      ctx.globalAlpha = 0.06;
      if (yLow < pad + innerH) {
        ctx.fillRect(pad, yLow, innerW, (pad + innerH) - yLow);
      }
      if (yHigh > pad) {
        ctx.fillRect(pad, pad, innerW, yHigh - pad);
      }

      ctx.strokeStyle = errorColor;
      ctx.globalAlpha = 0.42;
      ctx.lineWidth = 1.5;
      ctx.setLineDash([4, 4]);

      if (lowLimit >= minV && lowLimit <= maxV) {
        ctx.beginPath();
        ctx.moveTo(pad, yLow);
        ctx.lineTo(w - pad, yLow);
        ctx.stroke();
      }
      if (highLimit >= minV && highLimit <= maxV) {
        ctx.beginPath();
        ctx.moveTo(pad, yHigh);
        ctx.lineTo(w - pad, yHigh);
        ctx.stroke();
      }
      ctx.restore();
    }

    // Draw gridlines
    const outlineColor = this.canvasToken(canvas, '--md-sys-color-outline-variant', '#d3dfec');
    ctx.strokeStyle = outlineColor;
    ctx.lineWidth = 1;
    for (let i = 0; i <= 4; i++) {
      const y = pad + (innerH * i / 4);
      ctx.beginPath();
      ctx.moveTo(pad, y);
      ctx.lineTo(w - pad, y);
      ctx.stroke();
    }

    // Draw ghost session overlay if active
    if (this.ghostSessionActive() && type) {
      const ghostData = this.ghostData();
      const ghostCountFull = ghostData.length;
      if (ghostData && ghostCountFull > 1) {
        let gStart = 0;
        let gEnd = ghostCountFull - 1;
        if (ghostCountFull >= 10) {
          gStart = Math.round(this.zoomStartFraction() * (ghostCountFull - 1));
          gEnd = Math.round(this.zoomEndFraction() * (ghostCountFull - 1));
          if (gEnd - gStart + 1 < 10) {
            const gSpan = 10 - (gEnd - gStart + 1);
            gStart = Math.max(0, gStart - Math.floor(gSpan / 2));
            gEnd = Math.min(ghostCountFull - 1, gStart + 9);
            gStart = Math.max(0, gEnd - 9);
          }
        }
        const visibleGhost = ghostData.slice(gStart, gEnd + 1);
        const ghostCount = visibleGhost.length;

        if (ghostCount >= 2) {
          const ghostColor = this.canvasToken(canvas, '--md-sys-color-outline', '#72777f');
          ctx.save();
          ctx.strokeStyle = ghostColor;
          ctx.globalAlpha = 0.65;
          ctx.lineWidth = 1.5;
          ctx.setLineDash([5, 5]);
          ctx.beginPath();
          let ghostSegmentOpen = false;
          let ghostValidCount = 0;
          visibleGhost.forEach((val, idx) => {
            if (!Number.isFinite(val) || val <= 0) {
              ghostSegmentOpen = false;
              return;
            }
            const x = pad + (idx / (ghostCount - 1)) * innerW;
            const y = pad + innerH - ((val - minV) / diff) * innerH;
            if (!ghostSegmentOpen) {
              ctx.moveTo(x, y);
            } else {
              ctx.lineTo(x, y);
            }
            ghostSegmentOpen = true;
            ghostValidCount += 1;
          });
          if (ghostValidCount >= 2) ctx.stroke();
          ctx.restore();
        }
      }
    }

    if (count < 2) return;

    ctx.strokeStyle = this.resolveCanvasColor(canvas, this.color());
    ctx.lineWidth = 3;
    ctx.beginPath();
    let segmentOpen = false;
    let validPointCount = 0;
    visibleData.forEach((val, idx) => {
      if (!Number.isFinite(val) || val <= 0) {
        segmentOpen = false;
        return;
      }
      const x = pad + (idx / (count - 1)) * innerW;
      const y = pad + innerH - ((val - minV) / diff) * innerH;

      if (!segmentOpen) {
        ctx.moveTo(x, y);
      } else {
        ctx.lineTo(x, y);
      }
      segmentOpen = true;
      validPointCount += 1;
    });
    if (validPointCount >= 2) ctx.stroke();

    // Draw annotations
    const anns = this.annotations();
    anns.forEach(ann => {
      const annIdx = ann.xPct * (N - 1);
      if (annIdx >= startIdx && annIdx <= endIdx) {
        const denom = (endIdx === startIdx) ? 1 : (endIdx - startIdx);
        const relativePct = (annIdx - startIdx) / denom;
        const x = pad + relativePct * innerW;

        ctx.strokeStyle = errorColor;
        ctx.lineWidth = 1;
        ctx.setLineDash([4, 4]);
        ctx.beginPath();
        ctx.moveTo(x, pad);
        ctx.lineTo(x, pad + innerH);
        ctx.stroke();
        ctx.setLineDash([]);

        const uiFont = this.canvasToken(canvas, '--rvt-ui-font', 'system-ui, sans-serif');
        ctx.fillStyle = errorColor;
        ctx.font = `10px ${uiFont}`;
        ctx.fillText(ann.label || '', x + 4, pad + 10);
      }
    });
  }

  private canvasToken(canvas: HTMLCanvasElement, token: string, fallback: string): string {
    if (this.themeTokens) return this.themeTokens.getToken(token, fallback);
    if (typeof getComputedStyle === 'undefined') return fallback;
    return getComputedStyle(canvas).getPropertyValue(token).trim() || fallback;
  }

  private resolveCanvasColor(canvas: HTMLCanvasElement, raw: string): string {
    const match = /^var\((--[\w-]+)(?:,\s*(.+))?\)$/.exec(raw.trim());
    if (!match) return raw;
    return this.canvasToken(canvas, match[1], match[2] || '#36618e');
  }
}
