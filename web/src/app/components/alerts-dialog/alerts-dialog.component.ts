import { DatePipe } from '@angular/common';
import { ChangeDetectionStrategy, Component, DestroyRef, ElementRef, HostListener, computed, inject, signal } from '@angular/core';
import { MatButtonModule } from '@angular/material/button';
import { MatButtonToggleModule } from '@angular/material/button-toggle';
import { MatDialogModule } from '@angular/material/dialog';
import { MatIconModule } from '@angular/material/icon';
import { MatMenuModule } from '@angular/material/menu';
import { MatDialogRef } from '@angular/material/dialog';
import { Router } from '@angular/router';

import { AlertEvent } from '../../models/rvt.models';
import { StateService } from '../../services/state.service';

@Component({
  selector: 'app-alerts-dialog',
  imports: [DatePipe, MatButtonModule, MatButtonToggleModule, MatDialogModule, MatIconModule, MatMenuModule],
  templateUrl: './alerts-dialog.component.html',
  styleUrl: './alerts-dialog.component.css',
  changeDetection: ChangeDetectionStrategy.OnPush
})
export class AlertsDialogComponent {
  protected readonly state = inject(StateService);
  private readonly router = inject(Router);
  private readonly dialogRef = inject(MatDialogRef<AlertsDialogComponent>);
  private readonly destroyRef = inject(DestroyRef);
  private readonly hostEl: ElementRef<HTMLElement> = inject(ElementRef);

  protected readonly filter = signal<'active' | 'all' | 'info' | 'warn' | 'critical' | 'pinned'>('active');
  protected readonly exportMenuOpen = signal(false);
  private readonly nowMs = signal(Date.now());
  private snoozeRefreshTimer: ReturnType<typeof setInterval> | null = null;

  constructor() {
    if (typeof window !== 'undefined') {
      this.snoozeRefreshTimer = window.setInterval(() => {
        this.nowMs.set(Date.now());
      }, 10_000);
    }
    this.destroyRef.onDestroy(() => {
      if (this.snoozeRefreshTimer !== null) {
        clearInterval(this.snoozeRefreshTimer);
        this.snoozeRefreshTimer = null;
      }
    });
  }

  protected readonly alerts = computed(() => {
    const now = this.nowMs();
    const selectedFilter = this.filter();
    return [...this.state.alertHistory()].filter(alert => {
      if (selectedFilter === 'all') return true;
      if (selectedFilter === 'critical') return alert.severity === 'critical' && !alert.dismissed;
      if (selectedFilter === 'warn') return alert.severity === 'warn' && !alert.dismissed;
      if (selectedFilter === 'info') return alert.severity === 'info' && !alert.dismissed;
      if (selectedFilter === 'pinned') return this.state.alertPins().includes(alert.id);
      return !alert.dismissed && (!alert.snoozedUntil || alert.snoozedUntil <= now);
    }).sort((a, b) => {
      const aPinned = this.state.alertPins().includes(a.id) ? 1 : 0;
      const bPinned = this.state.alertPins().includes(b.id) ? 1 : 0;
      return bPinned - aPinned || b.ts - a.ts;
    });
  });

  @HostListener('keydown', ['$event'])
  onHostKeydown(event: KeyboardEvent): void {
    if (!this.exportMenuOpen()) return;
    if (event.key === 'Escape') {
      event.preventDefault();
      event.stopPropagation();
      this.exportMenuOpen.set(false);
      const trigger = this.hostEl.nativeElement.querySelector<HTMLButtonElement>('.alerts-export-trigger');
      trigger?.focus();
      return;
    }
    if (event.key === 'ArrowDown' || event.key === 'ArrowUp') {
      const items = Array.from(
        this.hostEl.nativeElement.querySelectorAll<HTMLButtonElement>('.alerts-export-menu [role="menuitem"]')
      );
      if (!items.length) return;
      event.preventDefault();
      const idx = items.indexOf(document.activeElement as HTMLButtonElement);
      const delta = event.key === 'ArrowDown' ? 1 : -1;
      const nextIdx = idx === -1 ? (delta > 0 ? 0 : items.length - 1) : (idx + delta + items.length) % items.length;
      items[nextIdx]?.focus();
    }
  }

  @HostListener('document:click', ['$event'])
  onDocumentClick(event: MouseEvent): void {
    if (!this.exportMenuOpen()) return;
    const target = event.target as Node | null;
    const container = this.hostEl.nativeElement.querySelector('.alerts-export-inline');
    if (container && target && !container.contains(target)) {
      this.exportMenuOpen.set(false);
    }
  }

  testAlert(): void {
    this.state.pushAlert('Test alert: verify notifications, tone, and operator response.', 'warn');
  }

  toggleExportMenu(): void {
    this.exportMenuOpen.update(open => !open);
  }

  snooze(alert: AlertEvent, minutes: number): void {
    this.nowMs.set(Date.now());
    this.state.snoozeAlert(alert.id, minutes);
  }

  jumpToWaveform(alert: AlertEvent): void {
    this.state.waveformSeekAt.set(alert.seekTimestamp || alert.ts);
    this.state.activeTab.set('tab-waves');
    void this.router.navigate(['/live']);
    this.dialogRef.close();
  }

  dismiss(alert: AlertEvent): void {
    this.state.dismissAlert(alert.id);
  }

  acknowledgeVisible(): void {
    this.alerts().filter(alert => !alert.dismissed).forEach(alert => this.state.dismissAlert(alert.id));
  }

  exportHistory(format: 'json' | 'csv'): void {
    this.exportMenuOpen.set(false);
    const alerts = this.state.alertHistory();
    const content = format === 'json'
      ? JSON.stringify(alerts, null, 2)
      : [
          'timestamp,severity,message,pinned,dismissed,snoozed_until',
          ...alerts.map(alert => [
            new Date(alert.ts).toISOString(),
            alert.severity,
            alert.msg,
            this.state.alertPins().includes(alert.id),
            !!alert.dismissed,
            alert.snoozedUntil ? new Date(alert.snoozedUntil).toISOString() : ''
          ].map(value => this.csvValue(value)).join(','))
        ].join('\n');
    this.downloadText(
      content,
      `radar-vital-alert-history.${format}`,
      format === 'json' ? 'application/json' : 'text/csv'
    );
  }

  private csvValue(value: unknown): string {
    return `"${String(value ?? '').replaceAll('"', '""')}"`;
  }

  private downloadText(content: string, filename: string, type: string): void {
    const href = URL.createObjectURL(new Blob([content], { type }));
    const anchor = document.createElement('a');
    anchor.href = href;
    anchor.download = filename;
    anchor.click();
    window.setTimeout(() => URL.revokeObjectURL(href), 1000);
  }
}
