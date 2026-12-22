import { ChangeDetectionStrategy, Component, ViewEncapsulation } from '@angular/core';

@Component({
  selector: 'a[mat-navigation-tab], button[mat-navigation-tab], mat-navigation-tab',
  standalone: true,
  template: `
    <div class="mat-navigation-tab-wrapper">
      <div class="mat-navigation-tab-icon-container">
        <div class="mat-navigation-tab-pill"></div>
        <ng-content select="[icon], .material-symbols-rounded, mat-icon"></ng-content>
      </div>
      <span class="mat-navigation-tab-label">
        <ng-content select="[label], span:not([icon]):not(.material-symbols-rounded):not(mat-icon)"></ng-content>
      </span>
    </div>
  `,
  styles: [`
    a[mat-navigation-tab], button[mat-navigation-tab], mat-navigation-tab {
      display: flex;
      flex-direction: column;
      align-items: center;
      justify-content: center;
      flex: 1;
      min-width: 0;
      height: 100%;
      cursor: pointer;
      text-decoration: none;
      box-sizing: border-box;
      position: relative;
      background: transparent;
      border: none;
      outline: none;
      padding: 0;
      -webkit-tap-highlight-color: transparent;
    }

    a[mat-navigation-tab]:focus-visible,
    button[mat-navigation-tab]:focus-visible,
    mat-navigation-tab:focus-visible {
      outline: 2px solid var(--md-sys-color-primary);
      outline-offset: -2px;
    }

    .mat-navigation-tab-wrapper {
      display: flex;
      flex-direction: column;
      align-items: center;
      justify-content: center;
      width: 100%;
      height: 100%;
      gap: 4px;
    }

    .mat-navigation-tab-icon-container {
      position: relative;
      display: inline-flex;
      align-items: center;
      justify-content: center;
      height: 32px;
      width: 64px;
      border-radius: var(--rv-r-pill, 999px);
      color: var(--md-sys-color-on-surface-variant);
      transition: color 150ms ease-out;
    }

    .mat-navigation-tab-pill {
      position: absolute;
      inset: 0;
      border-radius: var(--rv-r-pill, 999px);
      background-color: var(--md-sys-color-secondary-container);
      opacity: 0;
      transform: scaleX(0.7);
      z-index: 0;
      transition: opacity 150ms ease-out,
                  transform 150ms ease-out;
    }

    .mat-navigation-tab-icon-container .material-symbols-rounded,
    .mat-navigation-tab-icon-container mat-icon {
      position: relative;
      z-index: 1;
      font-size: 24px;
      font-variation-settings: 'FILL' 0, 'wght' 400, 'GRAD' 0, 'opsz' 24;
      transition: font-variation-settings 150ms ease-out;
    }

    .mat-navigation-tab-label {
      font-family: var(--md-sys-typescale-label-medium-font-family, inherit);
      font-size: var(--md-sys-typescale-label-medium-font-size, 12px);
      font-weight: var(--md-sys-typescale-label-medium-font-weight, 500);
      line-height: var(--md-sys-typescale-label-medium-line-height, 16px);
      letter-spacing: var(--md-sys-typescale-label-medium-letter-spacing, 0.5px);
      color: var(--md-sys-color-on-surface-variant);
      transition: color 150ms ease-out;
      text-align: center;
      /* Allow a second localized line before deliberately truncating labels
         that cannot fit the fixed-height bottom navigation. */
      white-space: normal;
      overflow-wrap: anywhere;
      hyphens: auto;
      display: -webkit-box;
      -webkit-box-orient: vertical;
      -webkit-line-clamp: 2;
      line-clamp: 2;
      overflow: hidden;
      width: 100%;
      box-sizing: border-box;
      padding: 0 2px;
    }

    a[mat-navigation-tab].active .mat-navigation-tab-pill,
    button[mat-navigation-tab].active .mat-navigation-tab-pill,
    mat-navigation-tab.active .mat-navigation-tab-pill {
      opacity: 1;
      transform: scaleX(1);
    }

    a[mat-navigation-tab].active .mat-navigation-tab-icon-container,
    button[mat-navigation-tab].active .mat-navigation-tab-icon-container,
    mat-navigation-tab.active .mat-navigation-tab-icon-container {
      color: var(--md-sys-color-on-secondary-container);
    }

    a[mat-navigation-tab].active .mat-navigation-tab-icon-container .material-symbols-rounded,
    button[mat-navigation-tab].active .mat-navigation-tab-icon-container .material-symbols-rounded,
    mat-navigation-tab.active .mat-navigation-tab-icon-container .material-symbols-rounded {
      font-variation-settings: 'FILL' 1, 'wght' 400, 'GRAD' 0, 'opsz' 24;
    }

    a[mat-navigation-tab].active .mat-navigation-tab-label,
    button[mat-navigation-tab].active .mat-navigation-tab-label,
    mat-navigation-tab.active .mat-navigation-tab-label {
      color: var(--md-sys-color-on-surface);
      font-weight: 700;
    }

    @media (prefers-reduced-motion: reduce) {
      .mat-navigation-tab-icon-container,
      .mat-navigation-tab-pill,
      .mat-navigation-tab-icon-container .material-symbols-rounded,
      .mat-navigation-tab-icon-container mat-icon,
      .mat-navigation-tab-label {
        transition-duration: 0.001ms !important;
      }
    }
  `],
  encapsulation: ViewEncapsulation.None,
  changeDetection: ChangeDetectionStrategy.OnPush
})
export class MatNavigationTab {}
