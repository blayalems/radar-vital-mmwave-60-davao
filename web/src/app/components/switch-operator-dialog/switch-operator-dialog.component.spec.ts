import { signal } from '@angular/core';
import { TestBed } from '@angular/core/testing';
import { MatDialog, MatDialogRef } from '@angular/material/dialog';
import { beforeEach, describe, expect, it, vi } from 'vitest';

import { AuthService } from '../../services/auth.service';
import { RecoveryCodeDialogComponent } from '../recovery-code-dialog/recovery-code-dialog.component';
import { SwitchOperatorDialogComponent } from './switch-operator-dialog.component';

describe('SwitchOperatorDialogComponent', () => {
  const createProfile = vi.fn();
  const loadProfiles = vi.fn();
  const dialogOpen = vi.fn();
  const dialogClose = vi.fn();

  beforeEach(async () => {
    createProfile.mockReset();
    loadProfiles.mockReset();
    dialogOpen.mockReset();
    dialogClose.mockReset();

    await TestBed.configureTestingModule({
      imports: [SwitchOperatorDialogComponent],
      providers: [
        {
          provide: AuthService,
          useValue: {
            loading: signal(false),
            loginError: signal<string | null>(null),
            profiles: signal([]),
            createProfile,
            loadProfiles,
            login: vi.fn(),
            lockoutForOperator: vi.fn().mockReturnValue(0)
          }
        },
        {
          provide: MatDialog,
          useValue: { open: dialogOpen }
        },
        {
          provide: MatDialogRef,
          useValue: { close: dialogClose }
        }
      ]
    })
      .overrideProvider(MatDialog, { useValue: { open: dialogOpen } })
      .compileComponents();
  });

  it('enforces maxlength attributes and TS length validation bounds', async () => {
    const fixture = TestBed.createComponent(SwitchOperatorDialogComponent);
    const component = fixture.componentInstance;
    component.startAddProfile();
    fixture.detectChanges();
    await fixture.whenStable();

    const inputs = fixture.nativeElement.querySelectorAll('.add-profile-form input') as NodeListOf<HTMLInputElement>;
    expect(inputs[0].maxLength).toBe(64);
    expect(inputs[1].maxLength).toBe(5);
    expect(inputs[2].maxLength).toBe(6);

    component.displayName = 'A'.repeat(65);
    component.initials = 'SC';
    component.pin = '123456';
    expect(component.canCreateProfile()).toBe(false);
    await component.createProfile();
    expect(createProfile).not.toHaveBeenCalled();

    component.displayName = 'Dr. Sarah Connor';
    component.initials = 'TOOLONG';
    expect(component.canCreateProfile()).toBe(false);

    component.initials = 'SC';
    component.pin = '1234567';
    expect(component.canCreateProfile()).toBe(false);
  });

  it('keeps dialog open when createProfile returns { success: false } without recoveryCode', async () => {
    createProfile.mockResolvedValue({ success: false });

    const fixture = TestBed.createComponent(SwitchOperatorDialogComponent);
    const component = fixture.componentInstance;
    component.displayName = 'John Connor';
    component.initials = 'JC';
    component.pin = '567890';

    await component.createProfile();

    expect(createProfile).toHaveBeenCalledWith('John Connor', 'JC', '567890');
    expect(dialogClose).not.toHaveBeenCalled();
    expect(dialogOpen).not.toHaveBeenCalled();
  });

  it('closes dialog and opens RecoveryCodeDialogComponent when createProfile returns success and recoveryCode', async () => {
    createProfile.mockResolvedValue({ success: true, recoveryCode: 'ABCD-EFGH-IJKL' });

    const fixture = TestBed.createComponent(SwitchOperatorDialogComponent);
    const component = fixture.componentInstance;
    component.displayName = 'John Connor';
    component.initials = 'JC';
    component.pin = '567890';

    await component.createProfile();

    expect(dialogClose).toHaveBeenCalledWith(true);
    expect(dialogOpen).toHaveBeenCalledWith(
      RecoveryCodeDialogComponent,
      expect.objectContaining({
        data: { recoveryCode: 'ABCD-EFGH-IJKL' },
        disableClose: true
      })
    );
  });

  it('still opens RecoveryCodeDialogComponent when profile created with recoveryCode but auto-login failed', async () => {
    createProfile.mockResolvedValue({ success: false, recoveryCode: 'WXYZ-2345-6789' });

    const fixture = TestBed.createComponent(SwitchOperatorDialogComponent);
    const component = fixture.componentInstance;
    component.displayName = 'John Connor';
    component.initials = 'JC';
    component.pin = '567890';

    await component.createProfile();

    expect(dialogClose).not.toHaveBeenCalled();
    expect(dialogOpen).toHaveBeenCalledWith(
      RecoveryCodeDialogComponent,
      expect.objectContaining({
        data: { recoveryCode: 'WXYZ-2345-6789' }
      })
    );
  });
});
