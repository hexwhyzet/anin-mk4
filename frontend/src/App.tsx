import { useEffect, useState } from 'react'
import { AxesPage } from './components/AxesPage'
import { CalibrationPage } from './components/CalibrationPage'
import { ControlPage } from './components/ControlPage'
import { LaunchPage } from './components/LaunchPage'
import { LogPage } from './components/LogPage'
import { PhonePage } from './components/PhonePage'
import { RecordPage } from './components/RecordPage'
import { AppHeader, Button, EStop, NavTabs, Notice, Shell } from './ds'
import type { Tone } from '../../design-system/components/index'
import { useRobot } from './robot'

const PAGES = [
  { id: 'control', label: 'Control' },
  { id: 'calibration', label: 'Calibration' },
  { id: 'axes', label: 'Axes' },
  { id: 'phone', label: 'Phone' },
  { id: 'record', label: 'Record' },
  { id: 'launch', label: 'Launch' },
  { id: 'log', label: 'Log' },
]

// page lives in the URL hash so a reload keeps it
const fromHash = () => (PAGES.some((p) => p.id === location.hash.slice(1)) ? location.hash.slice(1) : 'control')
const typing = (t: EventTarget | null) => t instanceof HTMLElement && t.matches('input:not([type=range]), select, textarea') // Space must still stop after a slider drag

export default function App() {
  const { state: s, online, send } = useRobot()
  const [page, setPage] = useState(fromHash)
  const stopped = !!s?.stopped

  useEffect(() => {
    const onHash = () => setPage(fromHash())
    window.addEventListener('hashchange', onHash)
    return () => window.removeEventListener('hashchange', onHash)
  }, [])

  // keys 1–7 switch pages, Space engages the stop (never releases it)
  useEffect(() => {
    const onKey = (e: KeyboardEvent) => {
      if (e.metaKey || e.ctrlKey || e.altKey || typing(e.target)) return
      const n = Number(e.key)
      if (n >= 1 && n <= PAGES.length) location.hash = PAGES[n - 1].id
      if (e.code === 'Space' && !stopped) {
        e.preventDefault()
        send({ op: 'estop', on: true })
      }
    }
    window.addEventListener('keydown', onKey)
    return () => window.removeEventListener('keydown', onKey)
  }, [stopped, send])

  const nCal = s?.cal.slice(0, 6).filter(Boolean).length ?? 0
  const statuses: { tone: Tone; label: string; detail?: string }[] = [
    { tone: online ? 'ok' : 'danger', label: 'Server', detail: online ? undefined : 'offline' },
    { tone: s?.teensy ? 'ok' : 'danger', label: 'Teensy', detail: s?.teensy ? s.teensy.replace('/dev/cu.', '') : 'offline' },
    { tone: s?.nano ? 'ok' : 'danger', label: 'Nano', detail: s?.nano ? s.nano.replace('/dev/cu.', '') : 'offline' },
    s?.calibrated
      ? { tone: 'ok', label: 'Calibrated' }
      : { tone: 'warn', label: 'Not calibrated', detail: nCal ? `${nCal} of 6` : undefined },
  ]

  const banner = !online ? (
    <Notice tone="danger" bar title="Server offline">
      Start backend/server.py; this page reconnects on its own.
    </Notice>
  ) : stopped ? (
    <Notice tone="danger" bar title="Stop engaged" action={<Button variant="primary" size="sm" onClick={() => send({ op: 'estop', on: false })}>Release stop</Button>}>
      New motion commands are blocked. A move already under way is not interrupted; use the hardware E-stop for that.
    </Notice>
  ) : !s?.teensy ? (
    <Notice tone="danger" bar title="Teensy not connected" action={<Button variant="primary" size="sm" icon="link" onClick={() => send({ op: 'reconnect' })}>Connect</Button>}>
      Axis motion and calibration are unavailable.
    </Notice>
  ) : !s.nano ? (
    <Notice tone="warn" bar title="Nano not connected" action={<Button variant="primary" size="sm" icon="link" onClick={() => send({ op: 'reconnect' })}>Connect</Button>}>
      The gripper is unavailable.
    </Notice>
  ) : null

  return (
    <Shell
      header={
        <AppHeader
          nav={
            <NavTabs
              items={PAGES.map((p) => (p.id === 'calibration' && s?.teensy && !s.calibrated ? { ...p, warn: 'not calibrated' } : p))}
              value={page}
              onChange={(id) => (location.hash = id)}
            />
          }
          statuses={statuses}
          actions={<EStop engaged={stopped} onClick={() => send({ op: 'estop', on: !stopped })} />}
        />
      }
      banner={banner}
    >
      {page === 'control' && <ControlPage s={s} send={send} />}
      {page === 'calibration' && <CalibrationPage s={s} send={send} />}
      {page === 'axes' && <AxesPage s={s} send={send} />}
      {page === 'phone' && <PhonePage s={s} send={send} />}
      {page === 'record' && <RecordPage s={s} send={send} />}
      {page === 'launch' && <LaunchPage s={s} send={send} />}
      {page === 'log' && <LogPage log={s?.log ?? []} />}
    </Shell>
  )
}
