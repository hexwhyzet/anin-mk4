import { useLayoutEffect, useRef, useState } from 'react'
import { Button, LogView, PageHead, Panel, Segmented } from '../ds'
import type { LogEntry } from '../robot'

const FILTERS = [
  { value: 'all', label: 'All' },
  { value: 'warn', label: 'Warnings' },
  { value: 'error', label: 'Errors' },
]
const lines = (n: number) => `${n} ${n === 1 ? 'line' : 'lines'}`

export function LogPage({ log }: { log: LogEntry[] }) {
  const [filter, setFilter] = useState('all')
  const [frozen, setFrozen] = useState<LogEntry[] | null>(null) // snapshot while paused
  const [clearedAt, setClearedAt] = useState<string | null>(null) // last entry seen when "Clear" was pressed
  const box = useRef<HTMLDivElement>(null)

  // the server keeps the last 60 entries; "clear" hides everything up to the entry that was last at that moment
  const src = frozen ?? log
  const cut = clearedAt ? src.findLastIndex((e) => JSON.stringify(e) === clearedAt) : -1
  const shown = src.slice(cut + 1).filter((e) => filter === 'all' || e.level === filter || (filter === 'warn' && e.level === 'error'))

  useLayoutEffect(() => {
    const el = box.current?.querySelector('.ar-log')
    if (el) el.scrollTop = el.scrollHeight
  }, [shown.length, log])

  const download = () => {
    const text = src.map((e) => `${e.t} ${e.level.toUpperCase()} ${e.msg}`).join('\n')
    const a = document.createElement('a')
    a.href = URL.createObjectURL(new Blob([text], { type: 'text/plain' }))
    a.download = `ar4-log-${new Date().toISOString().slice(0, 19).replace(/:/g, '-')}.txt`
    a.click()
    URL.revokeObjectURL(a.href)
  }

  return (
    <>
      <PageHead title="Log" subtitle="Server events and controller traffic" />
      <Panel
        className="logpanel"
        title="Events"
        meta={lines(shown.length)}
        flush
        actions={
          <>
            <Segmented label="Level" hideLabel options={FILTERS} value={filter} onChange={setFilter} />
            <Button size="sm" variant="ghost" icon={frozen ? 'play' : 'pause'} onClick={() => setFrozen(frozen ? null : log)}>
              {frozen ? 'Resume' : 'Pause'}
            </Button>
            <Button size="sm" variant="ghost" icon="download" onClick={download}>Download</Button>
            <Button size="sm" variant="ghost" icon="trash" disabled={!src.length} onClick={() => setClearedAt(src.length ? JSON.stringify(src[src.length - 1]) : null)}>
              Clear
            </Button>
          </>
        }
      >
        <div ref={box} style={{ display: 'contents' }}>
          <LogView lines={shown.map((e) => ({ t: e.t, level: e.level, text: e.msg }))} />
        </div>
      </Panel>
    </>
  )
}
