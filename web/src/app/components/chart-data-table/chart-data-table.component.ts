import { ChangeDetectionStrategy, Component, computed, inject, input } from '@angular/core';

import { TranslatePipe } from '../../i18n/translate.pipe';
import { TelemetrySeries } from '../../models/rvt.models';
import { I18nService } from '../../services/i18n.service';

interface ChartRow {
  index: number;
  timestamp: string;
  hr: string;
  rr: string;
  distance: string;
  breathPhase: string;
  heartPhase: string;
}

@Component({
  selector: 'rvt-chart-data-table',
  imports: [TranslatePipe],
  templateUrl: './chart-data-table.component.html',
  styleUrl: './chart-data-table.component.css',
  changeDetection: ChangeDetectionStrategy.OnPush
})
export class ChartDataTableComponent {
  protected readonly i18n = inject(I18nService);
  readonly series = input<TelemetrySeries | null | undefined>(null);
  readonly limit = input(120);
  readonly label = input('Recent chart samples');
  readonly mode = input<'trend' | 'waves'>('trend');

  readonly rows = computed<ChartRow[]>(() => {
    const series = this.series();
    const timestamps = this.numbers(series, 'ts', 't');
    const hr = this.numbers(series, 'reported_hr', 'hr', 'raw_hr');
    const rr = this.numbers(series, 'reported_rr', 'rr');
    const distance = this.numbers(series, 'distance_cm', 'target_distance_cm');
    const breathPhase = this.numbers(series, 'breath_phase', 'breath_wave', 'phase_breath');
    const heartPhase = this.numbers(series, 'heart_phase', 'heart_wave', 'phase_heart');
    const isWaves = this.mode() === 'waves';
    const count = isWaves
      ? Math.max(timestamps.length, breathPhase.length, heartPhase.length, hr.length, rr.length, distance.length)
      : Math.max(timestamps.length, hr.length, rr.length, distance.length);
    const start = Math.max(0, count - this.limit());
    const rows: ChartRow[] = [];
    for (let index = start; index < count; index += 1) {
      rows.push({
        index,
        timestamp: this.formatTime(timestamps[index]),
        hr: this.format(hr[index], 'bpm'),
        rr: this.format(rr[index], 'br/min'),
        distance: this.format(distance[index], 'cm'),
        breathPhase: this.formatPhase(breathPhase[index]),
        heartPhase: this.formatPhase(heartPhase[index])
      });
    }
    return rows.reverse();
  });

  private numbers(series: TelemetrySeries | null | undefined, ...keys: string[]): number[] {
    for (const key of keys) {
      const value = series?.[key];
      if (Array.isArray(value)) {
        return value.map(item => {
          if (item === null || item === undefined || item === '') return Number.NaN;
          const n = Number(item);
          return Number.isFinite(n) ? n : Number.NaN;
        });
      }
    }
    return [];
  }

  private format(value: number | undefined, unit: string): string {
    return Number.isFinite(value) ? `${Number(value).toFixed(1)} ${unit}` : '--';
  }

  private formatPhase(value: number | undefined): string {
    return Number.isFinite(value) ? `${Number(value).toFixed(3)} rad` : '--';
  }

  private formatTime(value: number | undefined): string {
    if (!Number.isFinite(value)) return '--';
    const n = Number(value);
    if (n >= 1_000_000_000_000) return new Date(n).toLocaleTimeString();
    if (n >= 1_000_000_000 && n < 100_000_000_000) return new Date(n * 1000).toLocaleTimeString();
    return `${n.toFixed(1)}s`;
  }
}
