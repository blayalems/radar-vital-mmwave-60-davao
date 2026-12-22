import { ChangeDetectionStrategy, Component, ElementRef, ViewChild, signal, inject, OnDestroy } from '@angular/core';
import { CommonModule } from '@angular/common';
import { FormsModule } from '@angular/forms';
import { Router } from '@angular/router';
import { MatCardModule } from '@angular/material/card';
import { MatButtonModule } from '@angular/material/button';
import { MatIconModule } from '@angular/material/icon';
import { MatInputModule } from '@angular/material/input';
import { MatFormFieldModule } from '@angular/material/form-field';
import { MatProgressSpinnerModule } from '@angular/material/progress-spinner';
import { MatExpansionModule } from '@angular/material/expansion';

import { StateService } from '../../services/state.service';
import { ApiService } from '../../services/api.service';
import { ServerLifecycleService } from '../../services/server-lifecycle.service';
import { SourceModeService } from '../../services/source-mode.service';

@Component({
  selector: 'app-connect-wizard',
  standalone: true,
  imports: [
    CommonModule,
    FormsModule,
    MatCardModule,
    MatButtonModule,
    MatIconModule,
    MatInputModule,
    MatFormFieldModule,
    MatProgressSpinnerModule,
    MatExpansionModule
  ],
  template: `
    <div class="connect-wizard-container">
      <mat-card class="connect-card">
        <mat-card-header class="connect-header">
          <mat-card-title class="connect-title">Welcome to Radar Vital</mat-card-title>
          <mat-card-subtitle class="connect-subtitle">Configure your connection to the 60 GHz mmWave trainer</mat-card-subtitle>
        </mat-card-header>

        <mat-card-content class="connect-content">
          @if (error()) {
            <div class="error-banner" role="alert">
              {{ error() }}
            </div>
          }

          @if (loading()) {
            <div class="loading-state" role="status">
              <mat-spinner diameter="40"></mat-spinner>
              <p>Connecting and pairing...</p>
            </div>
          } @else if (scanning()) {
            <div class="camera-preview-container">
              <video #videoElement class="camera-video" autoplay playsinline muted></video>
              <div class="camera-reticle" aria-hidden="true"></div>
              <button mat-flat-button color="warn" class="cancel-scan-btn" type="button" (click)="stopScanner()">
                Cancel Scan
              </button>
            </div>
          } @else {
            <div class="connect-options">
              <!-- Demo Mode Option -->
              <button mat-flat-button color="primary" class="primary-action-btn" type="button" (click)="demoNow()">
                <mat-icon aria-hidden="true">science</mat-icon>
                Demo Now (Sandbox Mode)
              </button>

              <div class="connect-divider">
                <hr>
                <span>or connect to a trainer</span>
                <hr>
              </div>

              <!-- Scan QR Option -->
              <button mat-stroked-button class="primary-action-btn" type="button" (click)="startScanner()">
                <mat-icon aria-hidden="true">crop_free</mat-icon>
                Scan Pairing QR Code
              </button>

              <!-- Manual Connect Form -->
              <mat-expansion-panel class="manual-panel" [expanded]="manualExpanded()" (opened)="manualExpanded.set(true)" (closed)="manualExpanded.set(false)">
                <mat-expansion-panel-header>
                  <mat-panel-title>Enter Address & PIN Manually</mat-panel-title>
                </mat-expansion-panel-header>

                <div class="manual-form">
                  <mat-form-field appearance="outline" subscriptSizing="dynamic" class="full-field">
                    <mat-label>Trainer Address</mat-label>
                    <input matInput class="mono-input" [(ngModel)]="manualAddress" placeholder="http://192.168.1.100:8765" autocomplete="off">
                  </mat-form-field>

                  <mat-form-field appearance="outline" subscriptSizing="dynamic" class="full-field">
                    <mat-label>6-Digit Pairing PIN</mat-label>
                    <input matInput class="mono-input" [(ngModel)]="manualPin" type="text" maxlength="6" pattern="[0-9]*" inputmode="numeric" placeholder="123456" autocomplete="off">
                  </mat-form-field>

                  <button mat-flat-button color="primary" class="connect-submit-btn" type="button" [disabled]="!canConnectManual()" (click)="connectManual()">
                    Connect & Pair
                  </button>
                </div>
              </mat-expansion-panel>
            </div>
          }
        </mat-card-content>
      </mat-card>
    </div>
  `,
  styles: [`
    .connect-wizard-container {
      display: flex;
      justify-content: center;
      align-items: center;
      min-height: 100dvh;
      padding: 16px;
      box-sizing: border-box;
      background: var(--rv-bg, var(--md-sys-color-background));
    }

    .connect-card {
      max-width: 480px;
      width: 100%;
      padding: 24px;
      box-sizing: border-box;
      border-radius: var(--rv-r1, 12px);
    }

    .connect-header {
      display: block;
      text-align: left;
      padding: 0 0 16px 0;
    }

    .connect-title {
      font-size: 1.45rem;
      font-weight: 700;
      margin-bottom: 6px;
    }

    .connect-subtitle {
      max-width: 65ch;
      text-align: left;
      line-height: 1.45;
    }

    .connect-content {
      padding: 0;
    }

    .error-banner {
      background: var(--md-sys-color-error-container);
      color: var(--md-sys-color-on-error-container);
      padding: 12px;
      border-radius: var(--rv-r2, 8px);
      margin-bottom: 16px;
      font-size: 0.875rem;
      max-width: 65ch;
      overflow-wrap: anywhere;
    }

    .loading-state {
      display: flex;
      flex-direction: column;
      align-items: center;
      justify-content: center;
      padding: 32px 0;
    }

    .loading-state p {
      margin-top: 16px;
      color: var(--md-sys-color-on-surface-variant);
    }

    .camera-preview-container {
      position: relative;
      width: 100%;
      border-radius: var(--rv-r2, 8px);
      overflow: hidden;
      background: #000000;
      aspect-ratio: 4 / 3;
    }

    .camera-video {
      width: 100%;
      height: 100%;
      object-fit: cover;
    }

    .camera-reticle {
      position: absolute;
      inset: 0;
      border: 2px dashed rgba(255, 255, 255, 0.65);
      margin: 40px;
      pointer-events: none;
    }

    .cancel-scan-btn {
      position: absolute;
      bottom: 16px;
      left: 50%;
      transform: translateX(-50%);
    }

    .connect-options {
      display: flex;
      flex-direction: column;
      gap: 14px;
    }

    .primary-action-btn {
      min-height: 52px;
      font-size: 0.98rem;
    }

    .connect-divider {
      display: flex;
      align-items: center;
      margin: 4px 0;
    }

    .connect-divider hr {
      flex-grow: 1;
      border: none;
      border-top: 1px solid var(--md-sys-color-outline-variant);
    }

    .connect-divider span {
      padding: 0 14px;
      color: var(--md-sys-color-on-surface-variant);
      font-size: 0.85rem;
    }

    .manual-panel {
      box-shadow: none !important;
      border: 1px solid var(--md-sys-color-outline-variant);
      border-radius: var(--rv-r2, 8px) !important;
      background: var(--md-sys-color-surface-container-low);
    }

    .manual-form {
      display: flex;
      flex-direction: column;
      gap: 14px;
      padding-top: 8px;
    }

    .full-field {
      width: 100%;
    }

    .mono-input {
      font-family: var(--rvt-mono-font, monospace);
      font-variant-numeric: tabular-nums;
    }

    .connect-submit-btn {
      min-height: 48px;
    }
  `],
  changeDetection: ChangeDetectionStrategy.OnPush
})
export class ConnectWizardComponent implements OnDestroy {
  private readonly state = inject(StateService);
  private readonly api = inject(ApiService);
  private readonly serverLifecycle = inject(ServerLifecycleService);
  private readonly sourceMode = inject(SourceModeService);
  private readonly router = inject(Router);

  loading = signal(false);
  scanning = signal(false);
  error = signal<string | null>(null);
  manualExpanded = signal(false);

  manualAddress = '';
  manualPin = '';

  private videoRef?: ElementRef<HTMLVideoElement>;
  @ViewChild('videoElement')
  set videoElement(el: ElementRef<HTMLVideoElement> | undefined) {
    this.videoRef = el;
    if (el && this.scanning() && this.scannerStream && !this.destroyed) {
      this.attachVideoStream(el.nativeElement, this.scannerStream);
    }
  }

  private scannerStream?: MediaStream;
  private scanTimer?: number;
  private scanCanvas?: HTMLCanvasElement;
  private scanCtx?: CanvasRenderingContext2D | null;
  private scannerRunId = 0;
  private destroyed = false;
  private jsQrPromise: Promise<void> | null = null;

  ngOnDestroy() {
    this.destroyed = true;
    this.stopScanner();
  }

  demoNow() {
    if (!this.sourceMode.setManualDemo(true)) {
      this.error.set('Stop the live session before switching to simulated data.');
      return;
    }
    this.serverLifecycle.setServerAddress('http://127.0.0.1:8765');
    this.state.triggerHaptic('tap');
    void this.router.navigate(['/live']);
  }

  async startScanner() {
    this.error.set(null);
    const runId = ++this.scannerRunId;
    try {
      await this.loadJsQR();
      if (this.destroyed || runId !== this.scannerRunId) return;

      if (!navigator.mediaDevices?.getUserMedia) {
        throw new Error('Camera access is not supported in this browser.');
      }
      const stream = await navigator.mediaDevices.getUserMedia({
        video: { facingMode: 'environment' }
      });
      if (this.destroyed || runId !== this.scannerRunId) {
        stream.getTracks().forEach(track => track.stop());
        return;
      }

      this.scannerStream = stream;
      this.scanning.set(true);

      if (this.videoRef) {
        this.attachVideoStream(this.videoRef.nativeElement, stream);
      }
    } catch (e: any) {
      if (this.destroyed || runId !== this.scannerRunId) return;
      this.error.set(e?.message || 'Could not access camera.');
      this.stopScanner();
    }
  }

  private attachVideoStream(video: HTMLVideoElement, stream: MediaStream): void {
    if (video.srcObject !== stream) {
      video.srcObject = stream;
      void video.play().catch(() => {});
    }
    if (!this.scanTimer) {
      this.startScanLoop();
    }
  }

  stopScanner() {
    this.scannerRunId += 1;
    this.scanning.set(false);
    if (this.scanTimer) {
      cancelAnimationFrame(this.scanTimer);
      this.scanTimer = undefined;
    }
    if (this.videoRef?.nativeElement) {
      this.videoRef.nativeElement.srcObject = null;
    }
    if (this.scannerStream) {
      this.scannerStream.getTracks().forEach(track => track.stop());
      this.scannerStream = undefined;
    }
    this.scanCanvas = undefined;
    this.scanCtx = undefined;
  }

  private startScanLoop() {
    const video = this.videoRef?.nativeElement;
    if (!video) return;

    if (!this.scanCanvas) {
      this.scanCanvas = document.createElement('canvas');
      this.scanCtx = this.scanCanvas.getContext('2d', { willReadFrequently: true });
    }
    const canvas = this.scanCanvas;
    const ctx = this.scanCtx;

    const scan = () => {
      if (!this.scanning() || this.destroyed) return;

      if (video.readyState === video.HAVE_ENOUGH_DATA && ctx && video.videoWidth > 0 && video.videoHeight > 0) {
        canvas.width = video.videoWidth;
        canvas.height = video.videoHeight;
        ctx.drawImage(video, 0, 0, canvas.width, canvas.height);
        const imageData = ctx.getImageData(0, 0, canvas.width, canvas.height);

        const code = (window as any).jsQR(imageData.data, imageData.width, imageData.height, {
          inversionAttempts: 'dontInvert'
        });

        if (code && code.data) {
          if (this.handleScannedQR(code.data)) {
            return;
          }
        }
      }
      this.scanTimer = requestAnimationFrame(scan);
    };

    this.scanTimer = requestAnimationFrame(scan);
  }

  private handleScannedQR(qrText: string): boolean {
    try {
      const url = new URL(qrText);
      const pin = url.searchParams.get('pair');
      if (pin && /^\d{6}$/.test(pin)) {
        const serverAddress = url.origin;
        this.stopScanner();
        void this.pairAndConnect(serverAddress, pin);
        return true;
      }
    } catch (_) {
      // Non-URL QR payload — keep scanning on the existing animation loop.
    }
    return false;
  }

  canConnectManual(): boolean {
    return this.manualAddress.trim().length > 0 && /^\d{6}$/.test(this.manualPin.trim());
  }

  async connectManual() {
    const address = this.manualAddress.trim();
    const pin = this.manualPin.trim();
    if (!address || !pin) {
      this.error.set('Please fill in both fields.');
      return;
    }
    await this.pairAndConnect(address, pin);
  }

  async pairAndConnect(address: string, pin: string) {
    const cleanAddress = address.trim();
    const cleanPin = pin.trim();
    let parsedOrigin: string;
    try {
      const parsed = new URL(cleanAddress);
      if (parsed.protocol !== 'http:' && parsed.protocol !== 'https:') {
        throw new Error('Trainer address must start with http:// or https://.');
      }
      parsedOrigin = parsed.origin;
    } catch (err) {
      this.error.set(err instanceof Error && err.message.startsWith('Trainer')
        ? err.message
        : 'Enter a valid trainer URL (for example, http://192.168.1.100:8765).');
      return;
    }
    if (!/^\d{6}$/.test(cleanPin)) {
      this.error.set('Enter the 6-digit pairing PIN.');
      return;
    }

    this.loading.set(true);
    this.error.set(null);
    const previousAddress = this.api.currentApiBase();
    try {
      this.serverLifecycle.setServerAddress(parsedOrigin);
      await this.api.exchangePairPin(cleanPin);

      this.sourceMode.setManualDemo(false);
      try {
        localStorage.removeItem('rvt-demo-mode');
      } catch (_) {}

      // Opening /connect with no stored trainer URL can leave the app in
      // auto-demo/sandbox control mode after the initial same-origin /api/status
      // probe failed. Clear it and re-detect against the freshly paired trainer
      // so /live serves real /api/* calls instead of the sandbox mock.
      this.sourceMode.setAutomaticDemoActive(false);
      await this.api.detectControlMode();

      this.state.triggerHaptic('success');
      await this.router.navigate(['/live']);
    } catch (e: any) {
      this.serverLifecycle.setServerAddress(previousAddress);
      this.error.set(e?.message || 'Pairing failed.');
    } finally {
      this.loading.set(false);
    }
  }

  private loadJsQR(): Promise<void> {
    if ((window as any).jsQR) {
      return Promise.resolve();
    }
    if (this.jsQrPromise) {
      return this.jsQrPromise;
    }
    this.jsQrPromise = new Promise<void>((resolve, reject) => {
      const script = document.createElement('script');
      script.src = './lib/jsqr.min.js';
      script.onload = () => {
        if ((window as any).jsQR) {
          resolve();
        } else {
          this.jsQrPromise = null;
          reject(new Error('jsQR loaded but not found on window object.'));
        }
      };
      script.onerror = () => {
        this.jsQrPromise = null;
        reject(new Error('Failed to load jsQR library from assets.'));
      };
      document.body.appendChild(script);
    });
    return this.jsQrPromise;
  }
}
