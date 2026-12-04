/**
 * ReportIssueCardComponent — settings-style card for one-tap GitHub issue reporting.
 *
 * This component is STANDALONE and intentionally NOT mounted in any route or
 * settings layout yet.  Wave 2 owns settings.component and will insert
 * <app-report-issue-card> there.
 *
 * Features:
 *  - Short description textarea (pre-filled into the GitHub `description` field).
 *  - "Include diagnostics in issue reports" slide-toggle (persisted under DIAGNOSTICS_OPTIN_KEY).
 *  - "Preview report" button — opens a dialog (panelClass 'm3-dialog-panel') showing
 *    exactly what will be sent.
 *  - "Open GitHub issue" button — calls IssueReportService.openReport().
 */

import {
  ChangeDetectionStrategy,
  Component,
  inject,
  signal,
} from '@angular/core';
import { FormsModule } from '@angular/forms';
import { MatButtonModule } from '@angular/material/button';
import { MatCardModule } from '@angular/material/card';
import { MatDialog, MatDialogModule } from '@angular/material/dialog';
import { MatFormFieldModule } from '@angular/material/form-field';
import { MatIconModule } from '@angular/material/icon';
import { MatInputModule } from '@angular/material/input';
import { MatProgressSpinnerModule } from '@angular/material/progress-spinner';
import { MatSlideToggleModule } from '@angular/material/slide-toggle';
import { MatSnackBar, MatSnackBarModule } from '@angular/material/snack-bar';

import { IssueReportService } from '../../services/issue-report.service';
import {
  ReportPreviewDialogComponent,
  ReportPreviewDialogData,
} from './report-preview-dialog.component';

@Component({
  selector: 'app-report-issue-card',
  standalone: true,
  imports: [
    FormsModule,
    MatButtonModule,
    MatCardModule,
    MatDialogModule,
    MatFormFieldModule,
    MatIconModule,
    MatInputModule,
    MatProgressSpinnerModule,
    MatSlideToggleModule,
    MatSnackBarModule,
  ],
  templateUrl: './report-issue-card.component.html',
  styleUrl: './report-issue-card.component.css',
  changeDetection: ChangeDetectionStrategy.OnPush,
})
export class ReportIssueCardComponent {
  protected readonly issueReport = inject(IssueReportService);
  private readonly dialog = inject(MatDialog);
  private readonly snackBar = inject(MatSnackBar);

  protected readonly userText = signal('');
  protected readonly busy = signal(false);

  protected get diagnosticsEnabled(): boolean {
    return this.issueReport.diagnosticsEnabled();
  }

  protected onToggleChange(checked: boolean): void {
    this.issueReport.setDiagnosticsEnabled(checked);
  }

  protected async previewReport(): Promise<void> {
    if (this.busy()) return;
    this.busy.set(true);
    try {
      const report = await this.issueReport.buildReport();
      this.dialog.open<ReportPreviewDialogComponent, ReportPreviewDialogData>(
        ReportPreviewDialogComponent,
        {
          panelClass: 'm3-dialog-panel',
          data: {
            report,
            diagnosticsEnabled: this.issueReport.diagnosticsEnabled(),
          } satisfies ReportPreviewDialogData,
        },
      );
    } catch (error: unknown) {
      this.snackBar.open(
        error instanceof Error ? error.message : 'Unable to build report preview.',
        'Dismiss',
        { duration: 4000 },
      );
    } finally {
      this.busy.set(false);
    }
  }

  protected async openIssue(): Promise<void> {
    if (this.busy()) return;
    this.busy.set(true);
    try {
      const report = await this.issueReport.buildReport();
      const url = this.issueReport.buildIssueUrl(report, this.userText() || undefined);
      await this.issueReport.openReport(url);
    } catch (error: unknown) {
      this.snackBar.open(
        error instanceof Error ? error.message : 'Unable to open GitHub issue report.',
        'Dismiss',
        { duration: 4000 },
      );
    } finally {
      this.busy.set(false);
    }
  }
}
