import { ComponentFixture, TestBed } from '@angular/core/testing';
import { MatDialog } from '@angular/material/dialog';
import { MatSnackBar } from '@angular/material/snack-bar';
import { NoopAnimationsModule } from '@angular/platform-browser/animations';
import { signal } from '@angular/core';
import { describe, expect, it, vi } from 'vitest';

import { IssueReportService } from '../../services/issue-report.service';
import { ReportIssueCardComponent } from './report-issue-card.component';

describe('ReportIssueCardComponent', () => {
  let fixture: ComponentFixture<ReportIssueCardComponent>;
  let buildReport: ReturnType<typeof vi.fn>;
  let openReport: ReturnType<typeof vi.fn>;
  let dialogOpen: ReturnType<typeof vi.fn>;
  let snackOpen: ReturnType<typeof vi.fn>;

  beforeEach(async () => {
    buildReport = vi.fn();
    openReport = vi.fn();
    dialogOpen = vi.fn();
    snackOpen = vi.fn();

    await TestBed.configureTestingModule({
      imports: [ReportIssueCardComponent, NoopAnimationsModule],
      providers: [
        {
          provide: IssueReportService,
          useValue: {
            diagnosticsEnabled: signal(true),
            setDiagnosticsEnabled: vi.fn(),
            buildReport,
            buildIssueUrl: vi.fn().mockReturnValue('https://github.com/example/issues/new'),
            openReport,
          },
        },
      ],
    })
      .overrideProvider(MatDialog, { useValue: { open: dialogOpen } })
      .overrideProvider(MatSnackBar, { useValue: { open: snackOpen } })
      .compileComponents();

    fixture = TestBed.createComponent(ReportIssueCardComponent);
    fixture.detectChanges();
  });

  it('shows snackbar error feedback and clears busy when previewReport fails', async () => {
    buildReport.mockRejectedValue(new Error('Trainer log fetch timed out'));
    const card = fixture.componentInstance as unknown as {
      previewReport(): Promise<void>;
      busy(): boolean;
    };

    await card.previewReport();

    expect(card.busy()).toBe(false);
    expect(dialogOpen).not.toHaveBeenCalled();
    expect(snackOpen).toHaveBeenCalledWith('Trainer log fetch timed out', 'Dismiss', { duration: 4000 });
  });

  it('shows snackbar error feedback and clears busy when openIssue fails', async () => {
    buildReport.mockResolvedValue({ schema_version: '1' });
    openReport.mockRejectedValue(new Error('Popup blocked'));
    const card = fixture.componentInstance as unknown as {
      openIssue(): Promise<void>;
      busy(): boolean;
    };

    await card.openIssue();

    expect(card.busy()).toBe(false);
    expect(snackOpen).toHaveBeenCalledWith('Popup blocked', 'Dismiss', { duration: 4000 });
  });
});
