import { ChangeDetectionStrategy, Component, ElementRef, ViewChild, AfterViewInit, OnDestroy, effect, inject, input } from '@angular/core';
import { ChartRenderSchedulerService } from '../../services/chart-render-scheduler.service';
import { StateService } from '../../services/state.service';
import { ThemeTokenCacheService } from '../../services/theme-token-cache.service';

@Component({
  selector: 'overview-sparkline',
  standalone: true,
  template: `
    <canvas #canvas class="sparkline-canvas" style="display: block; width: 100%; height: 100%;"
            role="img" [attr.aria-label]="ariaLabel()">
    </canvas>
  `,
  styles: [':host { display: block; width: 100%; height: 100%; }'],
  changeDetection: ChangeDetectionStrategy.OnPush
})
export class OverviewSparklineComponent implements AfterViewInit, OnDestroy {
  private readonly renderScheduler = inject(ChartRenderSchedulerService);
  private readonly state = inject(StateService, { optional: true });
  private readonly themeTokens = inject(ThemeTokenCacheService, { optional: true });

  // Inputs
  data = input<number[]>([]);
  color = input<string>('var(--rv-brand, #36618e)');
  ariaLabel = input<string>('');

  @ViewChild('canvas', { static: true }) canvasRef!: ElementRef<HTMLCanvasElement>;

  get nativeCanvas(): HTMLCanvasElement {
    return this.canvasRef.nativeElement;
  }

  private resizeObserver: ResizeObserver | null = null;

  constructor() {
    effect(() => {
      // Bind reactivity to inputs and theme/palette changes
      this.data();
      this.color();
      this.state?.theme?.();
      this.state?.palette?.();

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

    // v17 drawSpark: last-60 window, 2px rounded stroke in the vital accent,
    // then contiguous segments closed to the baseline with a 12% area fill.
    const points = this.data().slice(-60);
    const finitePoints = points.filter(Number.isFinite);
    if (points.length < 2 || finitePoints.length < 2) return;

    let minV = Math.min(...finitePoints);
    let maxV = Math.max(...finitePoints);
    if (maxV - minV < 1) {
      maxV += 1;
      minV -= 1;
    }

    const color = this.resolveColor(this.color());
    const count = points.length;
    const padY = Math.min(4, Math.max(0, (h - 2) / 2));
    const innerH = Math.max(1, h - padY * 2);

    const segments: Array<Array<{ x: number; y: number }>> = [];
    let currentSegment: Array<{ x: number; y: number }> = [];
    points.forEach((val, idx) => {
      if (!Number.isFinite(val)) {
        if (currentSegment.length > 0) {
          segments.push(currentSegment);
          currentSegment = [];
        }
        return;
      }
      const x = (idx / (count - 1)) * w;
      const y = h - padY - ((val - minV) / (maxV - minV)) * innerH;
      currentSegment.push({ x, y });
    });
    if (currentSegment.length > 0) {
      segments.push(currentSegment);
    }

    ctx.strokeStyle = color;
    ctx.lineWidth = 2;
    ctx.lineJoin = 'round';
    ctx.lineCap = 'round';
    ctx.fillStyle = color;

    for (const seg of segments) {
      if (seg.length < 2) continue;
      ctx.beginPath();
      seg.forEach((pt, idx) => {
        if (idx === 0) ctx.moveTo(pt.x, pt.y);
        else ctx.lineTo(pt.x, pt.y);
      });
      ctx.stroke();

      ctx.lineTo(seg[seg.length - 1].x, h);
      ctx.lineTo(seg[0].x, h);
      ctx.closePath();
      ctx.globalAlpha = 0.12;
      ctx.fill();
      ctx.globalAlpha = 1;
    }
  }

  /** Canvas cannot consume `var(--…)` directly — resolve it against :root. */
  private resolveColor(raw: string): string {
    const match = /^var\((--[\w-]+)(?:,\s*(.+))?\)$/.exec(raw.trim());
    if (!match) return raw;
    const fallback = match[2] || '#36618e';
    if (this.themeTokens) {
      return this.themeTokens.getToken(match[1], fallback);
    }
    const resolved = getComputedStyle(document.documentElement).getPropertyValue(match[1]).trim();
    return resolved || fallback;
  }
}
