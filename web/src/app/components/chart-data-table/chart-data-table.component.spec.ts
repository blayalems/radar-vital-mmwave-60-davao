import { ComponentFixture, TestBed } from '@angular/core/testing';
import { describe, expect, it } from 'vitest';

import { ChartDataTableComponent } from './chart-data-table.component';

describe('ChartDataTableComponent', () => {
  let fixture: ComponentFixture<ChartDataTableComponent>;
  let component: ChartDataTableComponent;

  beforeEach(async () => {
    await TestBed.configureTestingModule({
      imports: [ChartDataTableComponent],
    }).compileComponents();

    fixture = TestBed.createComponent(ChartDataTableComponent);
    component = fixture.componentInstance;
  });

  it('formats Unix epoch seconds as local time instead of raw epoch seconds', () => {
    const epochSeconds = 1_700_000_000;
    const expectedTime = new Date(epochSeconds * 1000).toLocaleTimeString();

    fixture.componentRef.setInput('series', {
      ts: [epochSeconds, epochSeconds * 1000, 12.5],
      reported_hr: [72, 74, 75],
      reported_rr: [14, 15, 16],
      distance_cm: [60, 61, 62],
    });
    fixture.detectChanges();

    const rows = component.rows();
    expect(rows.map(r => r.timestamp)).toEqual(['12.5s', expectedTime, expectedTime]);
    expect(rows.every(r => !r.timestamp.includes('1700000000'))).toBe(true);
  });

  it('exposes breath_phase and heart_phase columns when mode is waves', () => {
    fixture.componentRef.setInput('mode', 'waves');
    fixture.componentRef.setInput('series', {
      ts: [10.0, 10.5],
      breath_phase: [0.1234, -0.4567],
      heart_phase: [1.2345, -1.5],
    });
    fixture.detectChanges();

    const rows = component.rows();
    expect(rows[0].breathPhase).toBe('-0.457 rad');
    expect(rows[0].heartPhase).toBe('-1.500 rad');
    const headers = Array.from(fixture.nativeElement.querySelectorAll('thead th')).map(
      el => (el as HTMLElement).textContent?.trim(),
    );
    expect(headers).toEqual(['Sample', 'Time', 'Breath phase', 'Heart phase']);
  });
});
