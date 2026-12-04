import { ChangeDetectionStrategy, Component, inject } from '@angular/core';
import { MatButtonModule } from '@angular/material/button';
import { MAT_DIALOG_DATA, MatDialogModule, MatDialogRef } from '@angular/material/dialog';

export interface ConfirmDialogData {
  title: string;
  message: string;
  confirmLabel: string;
  cancelLabel?: string;
  color?: 'primary' | 'warn';
  destructive?: boolean;
}

@Component({
  selector: 'app-confirm-dialog',
  imports: [MatButtonModule, MatDialogModule],
  template: `
    <h2 mat-dialog-title>{{ data.title }}</h2>
    <mat-dialog-content class="confirm-body">{{ data.message }}</mat-dialog-content>
    <mat-dialog-actions align="end">
      @if (isWarnAction) {
        <button mat-button type="button" cdkFocusInitial (click)="dialogRef.close(false)">{{ data.cancelLabel || 'Cancel' }}</button>
        <button mat-flat-button type="button" color="warn" (click)="dialogRef.close(true)">{{ data.confirmLabel }}</button>
      } @else {
        <button mat-button type="button" (click)="dialogRef.close(false)">{{ data.cancelLabel || 'Cancel' }}</button>
        <button mat-flat-button type="button" [color]="data.color || 'primary'" cdkFocusInitial (click)="dialogRef.close(true)">{{ data.confirmLabel }}</button>
      }
    </mat-dialog-actions>
  `,
  styles: [`
    .confirm-body {
      max-width: 65ch;
      text-align: left;
      line-height: 1.5;
    }
  `],
  changeDetection: ChangeDetectionStrategy.OnPush
})
export class ConfirmDialogComponent {
  readonly data = inject<ConfirmDialogData>(MAT_DIALOG_DATA);
  readonly dialogRef = inject(MatDialogRef<ConfirmDialogComponent>);
  protected readonly isWarnAction = Boolean(this.data.destructive || this.data.color === 'warn');
}
