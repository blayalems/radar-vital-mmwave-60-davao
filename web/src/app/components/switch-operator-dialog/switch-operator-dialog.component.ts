import { ChangeDetectionStrategy, Component, inject, signal, OnInit, ViewChild } from '@angular/core';
import { CommonModule } from '@angular/common';
import { MatDialog, MatDialogModule, MatDialogRef } from '@angular/material/dialog';
import { MatButtonModule } from '@angular/material/button';
import { MatIconModule } from '@angular/material/icon';
import { MatProgressSpinnerModule } from '@angular/material/progress-spinner';
import { MatFormFieldModule } from '@angular/material/form-field';
import { MatInputModule } from '@angular/material/input';

import { AuthService } from '../../services/auth.service';
import { OperatorProfile } from '../../models/rvt.models';
import { PinKeyboardComponent } from '../pin-keyboard/pin-keyboard.component';
import { RecoveryCodeDialogComponent } from '../recovery-code-dialog/recovery-code-dialog.component';

const DISPLAY_NAME_MAX_LENGTH = 64;
const INITIALS_MAX_LENGTH = 5;
const PIN_LENGTH = 6;

@Component({
  selector: 'app-switch-operator-dialog',
  standalone: true,
  imports: [
    CommonModule,
    MatDialogModule,
    MatButtonModule,
    MatIconModule,
    MatProgressSpinnerModule,
    MatFormFieldModule,
    MatInputModule,
    PinKeyboardComponent
  ],
  templateUrl: './switch-operator-dialog.component.html',
  styleUrl: './switch-operator-dialog.component.css',
  changeDetection: ChangeDetectionStrategy.OnPush
})
export class SwitchOperatorDialogComponent implements OnInit {
  protected readonly displayNameMaxLength = DISPLAY_NAME_MAX_LENGTH;
  protected readonly initialsMaxLength = INITIALS_MAX_LENGTH;
  protected readonly pinMaxLength = PIN_LENGTH;

  protected readonly auth = inject(AuthService);
  private readonly dialog = inject(MatDialog);
  private readonly dialogRef = inject(MatDialogRef<SwitchOperatorDialogComponent>);

  selectedOperator = signal<OperatorProfile | null>(null);
  addingProfile = signal(false);
  displayName = '';
  initials = '';
  pin = '';

  @ViewChild('pinKeyboard') pinKeyboard?: PinKeyboardComponent;

  ngOnInit(): void {
    this.auth.loginError.set(null);
    void this.auth.loadProfiles();
  }

  selectOperator(op: OperatorProfile): void {
    this.addingProfile.set(false);
    this.selectedOperator.set(op);
    this.auth.loginError.set(null);
    this.pinKeyboard?.reset();
  }

  goBack(): void {
    this.selectedOperator.set(null);
    this.addingProfile.set(false);
    this.auth.loginError.set(null);
  }

  startAddProfile(): void {
    this.selectedOperator.set(null);
    this.addingProfile.set(true);
    this.displayName = '';
    this.initials = '';
    this.pin = '';
    this.auth.loginError.set(null);
  }

  inputValue(event: Event): string {
    return event.target instanceof HTMLInputElement ? event.target.value : '';
  }

  updateDisplayName(event: Event): void {
    const input = event.target;
    if (!(input instanceof HTMLInputElement)) return;
    this.displayName = input.value.slice(0, DISPLAY_NAME_MAX_LENGTH);
    if (input.value !== this.displayName) {
      input.value = this.displayName;
    }
  }

  updateInitials(event: Event): void {
    const input = event.target;
    if (!(input instanceof HTMLInputElement)) return;
    this.initials = input.value.slice(0, INITIALS_MAX_LENGTH);
    if (input.value !== this.initials) {
      input.value = this.initials;
    }
  }

  updatePin(event: Event): void {
    const input = event.target;
    if (!(input instanceof HTMLInputElement)) return;
    this.pin = input.value.slice(0, PIN_LENGTH);
    if (input.value !== this.pin) {
      input.value = this.pin;
    }
  }

  canCreateProfile(): boolean {
    const nameLen = this.displayName.trim().length;
    return nameLen >= 3
      && nameLen <= DISPLAY_NAME_MAX_LENGTH
      && /^[A-Za-z]{2,5}$/.test(this.initials.trim())
      && /^\d{6}$/.test(this.pin.trim());
  }

  async createProfile(): Promise<void> {
    if (!this.canCreateProfile()) return;
    const result = await this.auth.createProfile(
      this.displayName.trim(),
      this.initials.trim().toUpperCase(),
      this.pin.trim()
    );
    if (result.success) {
      this.dialogRef.close(true);
      if (result.recoveryCode) {
        this.openRecoveryCodeDialog(result.recoveryCode);
      }
    } else if (result.recoveryCode) {
      this.openRecoveryCodeDialog(result.recoveryCode);
    }
  }

  private openRecoveryCodeDialog(recoveryCode: string): void {
    this.dialog.open(RecoveryCodeDialogComponent, {
      data: { recoveryCode },
      disableClose: true,
      panelClass: 'm3-dialog-panel',
      width: '440px',
      maxWidth: 'calc(100vw - 24px)'
    });
  }

  async handlePinSubmit(pin: string): Promise<void> {
    const op = this.selectedOperator();
    if (!op) return;

    const success = await this.auth.login(op.operator_id, pin);
    if (success) {
      this.dialogRef.close(true);
    } else {
      this.pinKeyboard?.reset();
    }
  }

  close(): void {
    this.dialogRef.close(false);
  }
}
