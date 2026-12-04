import { ChangeDetectionStrategy, ChangeDetectorRef, Component, Input, Output, EventEmitter, HostListener, inject } from '@angular/core';
import { CommonModule } from '@angular/common';
import { MatButtonModule } from '@angular/material/button';
import { MatIconModule } from '@angular/material/icon';
import { MatProgressSpinnerModule } from '@angular/material/progress-spinner';
import { OperatorProfile } from '../../models/rvt.models';
import { StateService } from '../../services/state.service';

@Component({
  selector: 'app-pin-keyboard',
  standalone: true,
  imports: [CommonModule, MatButtonModule, MatIconModule, MatProgressSpinnerModule],
  templateUrl: './pin-keyboard.component.html',
  styleUrl: './pin-keyboard.component.css',
  changeDetection: ChangeDetectionStrategy.OnPush
})
export class PinKeyboardComponent {
  @Input() operator: OperatorProfile | null = null;
  @Input() showCancel = false;
  @Input() error: string | null = null;
  @Input() loading = false;
  @Input() lockoutSeconds = 0;
  @Input() autoSubmit = true;
  @Input() keyboardEnabled = true;

  @Output() submitPin = new EventEmitter<string>();
  @Output() pinChange = new EventEmitter<string>();
  @Output() cancel = new EventEmitter<void>();

  private readonly state = inject(StateService);
  private readonly cdr = inject(ChangeDetectorRef);
  pin = '';

  pressKey(key: string): void {
    if (this.loading || this.lockoutSeconds > 0) return;
    this.state.triggerHaptic('tap');

    if (key === 'clear') {
      this.pin = '';
    } else if (key === 'backspace') {
      this.pin = this.pin.slice(0, -1);
    } else if (this.pin.length < 6) {
      this.pin += key;
      if (this.autoSubmit && this.pin.length === 6) {
        this.submitPin.emit(this.pin);
      }
    }
    this.pinChange.emit(this.pin);
    this.cdr.markForCheck();
  }

  reset(): void {
    this.pin = '';
    this.pinChange.emit(this.pin);
    this.cdr.markForCheck();
  }

  @HostListener('window:keydown', ['$event'])
  handleKeyDown(event: KeyboardEvent): void {
    if (
      !this.keyboardEnabled
      || this.loading
      || this.lockoutSeconds > 0
      || event.defaultPrevented
      || event.ctrlKey
      || event.metaKey
      || event.altKey
    ) {
      return;
    }
    const target = event.target instanceof Element ? event.target : null;
    if (target?.closest('input, textarea, select, [contenteditable]')) {
      return;
    }
    const key = event.key;
    if (key >= '0' && key <= '9') {
      event.preventDefault();
      this.pressKey(key);
    } else if (key === 'Backspace') {
      event.preventDefault();
      this.pressKey('backspace');
    } else if (key === 'Escape') {
      event.preventDefault();
      if (this.showCancel) {
        event.stopPropagation();
        this.cancel.emit();
      } else {
        this.pressKey('clear');
      }
    }
  }
}
