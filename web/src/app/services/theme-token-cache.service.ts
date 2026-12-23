import { Injectable } from '@angular/core';

/**
 * Caches computed CSS custom property lookups on `document.documentElement`
 * keyed by active theme/palette/dynamic-color attributes and inline overrides.
 * Avoids repeated forced style recalculations during canvas/chart redraws.
 */
@Injectable({ providedIn: 'root' })
export class ThemeTokenCacheService {
  private cachedKey = '';
  private cachedTokens = new Map<string, string>();
  private computedStyles: CSSStyleDeclaration | null = null;

  getToken(name: string, fallback = ''): string {
    if (typeof document === 'undefined' || typeof getComputedStyle === 'undefined') {
      return fallback;
    }
    const el = document.documentElement;
    const key = `${el.dataset['theme'] ?? ''}|${el.dataset['palette'] ?? ''}|${el.dataset['dynamicColor'] ?? ''}|${el.style.cssText}`;
    if (key !== this.cachedKey) {
      this.cachedKey = key;
      this.cachedTokens.clear();
      this.computedStyles = getComputedStyle(el);
    }
    const hit = this.cachedTokens.get(name);
    if (hit !== undefined) {
      return hit || fallback;
    }
    const value = (this.computedStyles ?? getComputedStyle(el)).getPropertyValue(name).trim();
    this.cachedTokens.set(name, value);
    return value || fallback;
  }

  invalidate(): void {
    this.cachedKey = '';
    this.cachedTokens.clear();
    this.computedStyles = null;
  }
}
