import { ChangeDetectionStrategy, Component, ElementRef, ViewChild, AfterViewInit, OnDestroy, computed, effect, inject, input } from '@angular/core';
import { MatIconModule } from '@angular/material/icon';
import { ChartAnnotation } from '../../models/rvt.models';
import { ChartRenderSchedulerService } from '../../services/chart-render-scheduler.service';
import { StateService } from '../../services/state.service';
import { ThemeTokenCacheService } from '../../services/theme-token-cache.service';

@Component({
  selector: 'wave-canvas',
  standalone: true,
  imports: [MatIconModule],
  template: `
    <div class="wave-canvas-container">
      <canvas #canvas class="waveform-canvas"
              role="img"
              [attr.aria-label]="accessibleLabel()">
      </canvas>
      @if (!hasSamples()) {
        <div class="wave-empty-state" aria-hidden="true">
          <mat-icon>waves</mat-icon>
          <strong>Waiting for waveform samples</strong>
          <span>Phase waveform data will appear once telemetry samples arrive.</span>
        </div>
      }
    </div>
  `,
  styles: [`
    :host { display: block; width: 100%; height: 100%; }
    .wave-canvas-container { position: relative; width: 100%; height: 100%; }
    .waveform-canvas { display: block; width: 100%; height: 100%; }
    .wave-empty-state {
      position: absolute;
      inset: 12px;
      display: grid;
      place-content: center;
      justify-items: start;
      gap: 4px;
      padding: 12px 16px;
      border: none;
      border-radius: var(--rv-r2, 8px);
      color: var(--md-sys-color-on-surface-variant);
      background: transparent;
      text-align: left;
      pointer-events: none;
    }
    .wave-empty-state mat-icon { width: 24px; height: 24px; font-size: 24px; color: var(--md-sys-color-primary); }
    .wave-empty-state strong { font-size: 0.88rem; color: var(--md-sys-color-on-surface); }
    .wave-empty-state span { font-size: 0.76rem; line-height: 1.4; max-width: 65ch; }
  `],
  changeDetection: ChangeDetectionStrategy.OnPush
})
export class WaveCanvasComponent implements AfterViewInit, OnDestroy {
  private readonly state = inject(StateService);
  private readonly renderScheduler = inject(ChartRenderSchedulerService);
  private readonly themeTokens = inject(ThemeTokenCacheService, { optional: true });

  // Inputs
  data = input<number[]>([]);
  color = input<string>('var(--rv-rr, #0e7c72)');
  chartKey = input<string>('');
  ariaLabel = input<string>('');
  annotations = input<ChartAnnotation[]>([]);
  protected readonly hasSamples = computed(() => this.data().filter(Number.isFinite).length >= 2);
  protected readonly accessibleLabel = computed(() => {
    const base = this.ariaLabel().trim();
    if (this.hasSamples()) return base;
    const separator = base && !base.endsWith('.') ? '.' : '';
    return `${base}${separator} Waiting for waveform samples.`.trim();
  });

  @ViewChild('canvas', { static: true }) canvasRef!: ElementRef<HTMLCanvasElement>;

  get nativeCanvas(): HTMLCanvasElement {
    return this.canvasRef.nativeElement;
  }

  private resizeObserver: ResizeObserver | null = null;

  constructor() {
    effect(() => {
      // Bind reactivity to inputs and theme/palette tokens
      this.data();
      this.color();
      this.chartKey();
      this.annotations();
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

    const pad = 8;
    const innerW = w - pad * 2;
    const innerH = h - pad * 2;
    if (innerW <= 0 || innerH <= 0) return;

    const points = this.data();
    if (points.length < 2) return;

    ctx.strokeStyle = this.resolveColor(canvas, this.color());
    ctx.lineWidth = 2;
    ctx.beginPath();

    const count = points.length;
    let inSegment = false;
    points.forEach((val, idx) => {
      if (!Number.isFinite(val)) {
        inSegment = false;
        return;
      }
      const x = pad + (idx / (count - 1)) * innerW;
      const y = pad + innerH / 2 - (val / 1.5) * (innerH / 2);

      if (!inSegment) {
        ctx.moveTo(x, y);
        inSegment = true;
      } else {
        ctx.lineTo(x, y);
      }
    });
    ctx.stroke();

    // Render annotations
    const annotationColor = this.resolveColor(canvas, 'var(--md-sys-color-error, #ba1a1a)');
    const uiFont = this.resolveToken(canvas, '--rvt-ui-font', 'system-ui, sans-serif');
    const anns = this.annotations();
    anns.forEach(ann => {
      const x = pad + ann.xPct * innerW;
      ctx.strokeStyle = annotationColor;
      ctx.lineWidth = 1;
      ctx.setLineDash([4, 4]);
      ctx.beginPath();
      ctx.moveTo(x, pad);
      ctx.lineTo(x, pad + innerH);
      ctx.stroke();
      ctx.setLineDash([]);

      ctx.fillStyle = annotationColor;
      ctx.font = `10px ${uiFont}`;
      ctx.fillText(ann.label || '', x + 4, pad + 10);
    });
  }

  private resolveToken(canvas: HTMLCanvasElement, token: string, fallback: string): string {
    if (this.themeTokens) return this.themeTokens.getToken(token, fallback);
    if (typeof getComputedStyle === 'undefined') return fallback;
    return getComputedStyle(canvas).getPropertyValue(token).trim() || fallback;
  }

  private resolveColor(canvas: HTMLCanvasElement, raw: string): string {
    const match = /^var\((--[\w-]+)(?:,\s*(.+))?\)$/.exec(raw.trim());
    if (!match) return raw;
    return this.resolveToken(canvas, match[1], match[2] || '#0e7c72');
  }
}
