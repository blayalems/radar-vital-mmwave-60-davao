import { ChangeDetectionStrategy, Component, inject } from '@angular/core';
import { MatButtonModule } from '@angular/material/button';
import { MatDialogModule, MatDialogRef } from '@angular/material/dialog';
import { MatListModule } from '@angular/material/list';
import { MatIconModule } from '@angular/material/icon';

@Component({
  selector: 'app-keyboard-shortcuts-dialog',
  imports: [MatButtonModule, MatDialogModule, MatListModule, MatIconModule],
  template: `
    <h2 mat-dialog-title class="shortcuts-title">
      Keyboard Shortcuts
    </h2>
    <mat-dialog-content class="shortcuts-content">
      <mat-list>
        @for (shortcut of shortcuts; track shortcut.description) {
        <mat-list-item>
          <span class="shortcut-key"><kbd>{{ shortcut.keys }}</kbd></span>
          <span class="shortcut-desc">
            {{ shortcut.description }}
            @if (shortcut.context) { <small>{{ shortcut.context }}</small> }
          </span>
        </mat-list-item>
        }
      </mat-list>
    </mat-dialog-content>
    <mat-dialog-actions align="end">
      <button mat-flat-button type="button" cdkFocusInitial (click)="dialogRef.close()">Dismiss</button>
    </mat-dialog-actions>
  `,
  styles: [`
    :host {
      display: block;
      width: min(600px, calc(100vw - 32px));
      max-width: 100%;
    }
    .shortcuts-title {
      margin: 0;
      padding: 16px 24px;
      font-family: var(--rvt-ui-font, 'Inter', sans-serif);
    }
    .shortcuts-content {
      max-height: min(70vh, 660px);
      padding: 8px 24px 24px !important;
      overflow-y: auto;
    }
    mat-list-item {
      height: auto !important;
      padding: 10px 0;
      border-bottom: 1px solid var(--md-sys-color-outline-variant, #cbd5e1);
    }
    mat-list-item:last-child {
      border-bottom: none;
    }
    :host ::ng-deep .mdc-list-item__primary-text {
      display: flex;
      align-items: flex-start;
      gap: 12px;
      white-space: normal;
      overflow-wrap: anywhere;
      width: 100%;
    }
    .shortcut-key {
      display: inline-flex;
      flex-wrap: wrap;
      gap: 4px;
      font-weight: bold;
      flex: 0 0 164px;
      min-width: 0;
    }
    .shortcut-desc {
      display: inline-flex;
      flex-direction: column;
      flex: 1 1 auto;
      min-width: 0;
      overflow-wrap: anywhere;
      font-family: var(--rvt-ui-font, 'Inter', sans-serif);
      color: var(--md-sys-color-on-surface-variant, #64748b);
    }
    .shortcut-desc small {
      font-size: 0.72rem;
      line-height: 1.4;
      color: var(--md-sys-color-on-surface-variant);
    }
    kbd {
      background-color: var(--md-sys-color-surface-container-high, #f1f5f9);
      border: 1px solid var(--md-sys-color-outline-variant, #cbd5e1);
      border-radius: 4px;
      padding: 2px 6px;
      font-family: var(--rvt-mono-font, monospace);
      font-variant-numeric: tabular-nums;
      font-size: 13px;
      color: var(--md-sys-color-on-surface, #0f172a);
      overflow-wrap: anywhere;
    }
    @media (max-width: 520px) {
      .shortcuts-title {
        padding: 16px 16px 10px;
      }
      .shortcuts-content {
        padding: 8px 16px 16px !important;
      }
      :host ::ng-deep .mdc-list-item__primary-text {
        flex-direction: column;
        gap: 6px;
      }
      .shortcut-key {
        flex: 0 0 auto;
        width: 100%;
      }
    }
  `],
  changeDetection: ChangeDetectionStrategy.OnPush
})
export class KeyboardShortcutsDialogComponent {
  readonly dialogRef = inject(MatDialogRef<KeyboardShortcutsDialogComponent>);
  readonly shortcuts = [
    { keys: 'Ctrl+K or /', description: 'Open command palette' },
    { keys: '?', description: 'Show keyboard shortcuts' },
    { keys: 'Ctrl+Z', description: 'Undo the last undoable action', context: 'Snapshot deletes, alert dismissals and similar list edits.' },
    { keys: 'Ctrl+H', description: 'Open the operator handoff brief' },
    { keys: 'Ctrl+L', description: 'Lock the station now' },
    { keys: 'Ctrl+Shift+C', description: 'Copy operator summary' },
    { keys: 'D', description: 'Toggle demo mode (simulated vitals)' },
    { keys: '1 - 5', description: 'Go to Home, Live, Report, Help or Settings' },
    { keys: 'H / L / R / W / S / ,', description: 'View shortcuts', context: 'S opens Settings outside Live; , opens Settings anywhere.' },
    { keys: 'Alt+1 - Alt+6', description: 'Switch Live tabs' },
    { keys: 'Alt+7 / 8 / 9 / 0', description: 'Select 30s / 60s / 120s / Max trend window', context: 'Live only.' },
    { keys: '[ / Alt+\\ / M', description: 'Collapse or expand desktop sidebar', context: 'M works outside Live (Live reserves M for Motion tag).' },
    { keys: 'T', description: 'Cycle light, dark, night and high contrast themes' },
    { keys: 'Shift+F', description: 'Toggle Simple and Advanced live presentation' },
    { keys: 'Space', description: 'Pause or resume the telemetry display', context: 'Live only.' },
    { keys: 'A', description: 'Open alerts review' },
    { keys: 'E / X', description: 'Export current payload JSON' },
    { keys: 'Q / N', description: 'Run preflight / start a session', context: 'Home only.' },
    { keys: 'M / C / S / B', description: 'Tag motion, cough, speaking or baseline', context: 'Live only; tags include timestamps.' },
    { keys: 'P / I', description: 'Pin a snapshot / annotate the latest snapshot', context: 'Live only.' },
    { keys: 'O / V / Z', description: 'Overview / Waves / reset trend window', context: 'Live only.' },
    { keys: 'B / V', description: 'Toggle audio / voice alerts', context: 'Outside Live; Live reserves these keys for observations and Waves.' },
    { keys: 'Esc', description: 'Close dialogs and overlays' }
  ];
}
