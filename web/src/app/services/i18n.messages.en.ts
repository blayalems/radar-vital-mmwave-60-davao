/** English source catalog for the operator console. */
export const EN_MESSAGES = {
  "nav.home": "Home",
  "nav.live": "Live",
  "nav.report": "Report",
  "nav.help": "Help",
  "nav.settings": "Settings",
  "topbar.pausePolling": "Pause live polling",
  "topbar.resumePolling": "Resume live polling",
  "home.recordingDuration": "Recording duration",
  "home.radarPort": "Radar port",
  "home.bleAddress": "BLE oximeter",
  "home.scanPorts": "Scan for radar serial ports",
  "home.rerunCheck": "Re-run check: {label}",
  "home.checksNeedReview.one": "{count} check needs review",
  "home.checksNeedReview.other": "{count} checks need review",
  "live.pauseAction": "Pause",
  "live.resumeAction": "Resume",
  "live.snapshotAction": "Snapshot",
  "live.stopAction": "Stop",
  "chart.noSamples": "No samples available for this chart yet.",
  "report.downloadSummaryJson": "Download Summary JSON",
  "report.exportRecordedCsv": "Export Recorded CSV",
  "report.recordSignoff": "Record sign-off",
  "settings.searchPlaceholder": "Search settings: PIN, theme, threshold, server",
  "help.reconnectTrainer": "Reconnect trainer",
  "issue.previewReport": "Preview report",
  "issue.openGithubIssue": "Open GitHub issue",
} as const

export type MessageKey = keyof typeof EN_MESSAGES
export type LocaleCatalog = Partial<Record<MessageKey, string>>
