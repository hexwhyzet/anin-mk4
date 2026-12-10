import { useCallback, useEffect, useState } from 'react'
import { Button, Input, Notice, PageHead, Panel, Readout, Readouts, Segmented, StatusChip, Table } from '../ds'
import type { Command, EpisodeSummary, RobotState } from '../robot'
import { CameraPanel } from './CameraPanel'

const NAME = /^[\p{L}\p{N}_-]{1,64}$/u // backend/recorder.py: NAME
const MIN_FREE = 2 * 1024 ** 3
const ROLES = ['cam1', 'cam2']

type Props = { s: RobotState | null; send: (c: Command) => void }
type Cam = { name: string; live: boolean }

function remembered(key: string, fallback: string) {
  try {
    return localStorage.getItem(key) ?? fallback
  } catch {
    return fallback
  }
}

function remember(key: string, value: string) {
  try {
    localStorage.setItem(key, value)
  } catch {
    // storage blocked: the value lasts until reload
  }
}

const clock = (s: number) => `${Math.floor(s / 60)}:${String(Math.floor(s % 60)).padStart(2, '0')}`
const verdict = (v: boolean | null) => (v === true ? 'ok' : v === false ? 'bad' : 'none')

export function RecordPage({ s, send }: Props) {
  const [dataset, setDataset] = useState(() => remembered('ar4.rec.dataset', 'demo'))
  const [task, setTask] = useState(() => remembered('ar4.rec.task', ''))
  const [cams, setCams] = useState<Record<string, Cam>>({})
  const [episodes, setEpisodes] = useState<Record<string, EpisodeSummary>>({})
  const [free, setFree] = useState<number | null>(null)
  const rec = s?.recording ?? null
  const valid = NAME.test(dataset)

  const onCam1 = useCallback((name: string, live: boolean) => setCams((c) => ({ ...c, cam1: { name, live } })), [])
  const onCam2 = useCallback((name: string, live: boolean) => setCams((c) => ({ ...c, cam2: { name, live } })), [])

  // small files on the server; polling also catches marks and deletes from another page
  useEffect(() => {
    const load = () => {
      fetch('/datasets').then((r) => r.json()).then((d) => setFree(d.free)).catch(() => setFree(null))
      if (valid) fetch(`/datasets/${encodeURIComponent(dataset)}`).then((r) => r.json()).then(setEpisodes).catch(() => setEpisodes({}))
      else setEpisodes({})
    }
    load()
    const timer = setInterval(load, 2000)
    return () => clearInterval(timer)
  }, [dataset, valid])

  const c1 = cams.cam1, c2 = cams.cam2
  const checks: { ok: boolean; label: string }[] = [
    { ok: !!s?.teensy && !!s.calibrated, label: s?.teensy ? (s.calibrated ? 'Arm calibrated' : 'Arm not calibrated') : 'Teensy not connected' },
    { ok: !!c1?.live, label: c1?.live ? 'Camera 1 · signal OK' : 'Camera 1 · no signal' },
    { ok: !!c2?.live, label: c2?.live ? 'Camera 2 · signal OK' : 'Camera 2 · no signal' },
    { ok: !!c1 && !!c2 && c1.name !== c2.name, label: c1 && c2 && c1.name === c2.name ? 'Same camera selected twice' : 'Cameras are different' },
    { ok: free != null && free >= MIN_FREE, label: free == null ? 'Disk space · unknown' : `${(free / 1024 ** 3).toFixed(0)} GB free` },
    { ok: valid, label: valid ? 'Dataset name is valid' : 'Name: letters, digits, _ and -, up to 64' },
  ]
  const ready = !!s && checks.every((c) => c.ok)

  const list = Object.entries(episodes)
  const good = list.filter(([, e]) => e.success === true).length
  const total = list.reduce((sum, [, e]) => sum + e.duration, 0)

  return (
    <>
      <PageHead title="Record" subtitle="Demonstrations for ACT training: cameras, joint angles and gripper, one MCAP file per episode" />
      <div className="pair">
        <CameraPanel title="Camera 1" storageKey="ar4.rec.cam1" fallback="Global Shutter Camera" onCamera={onCam1} />
        <CameraPanel title="Camera 2" storageKey="ar4.rec.cam2" fallback="not selected" onCamera={onCam2} />
      </div>

      <div className="pair">
        <Panel title="Dataset" meta={valid ? `datasets/${dataset}` : undefined}>
          <div className="ctrl">
            <span className="ar-label">Name</span>
            <Input
              value={dataset}
              invalid={!valid}
              disabled={!!rec}
              onChange={(e) => {
                setDataset(e.target.value)
                remember('ar4.rec.dataset', e.target.value)
              }}
            />
            <span className="ar-label">Task</span>
            <Input
              value={task}
              placeholder="e.g. move the cube into the box"
              disabled={!!rec}
              onChange={(e) => {
                setTask(e.target.value)
                remember('ar4.rec.task', e.target.value)
              }}
            />
          </div>
          <Readouts>
            <Readout label="Episodes" value={list.length} size="sm" />
            <Readout label="Successful" value={good} size="sm" />
            <Readout label="Total time" value={clock(total)} size="sm" />
          </Readouts>
        </Panel>

        <Panel title="Record" meta={rec ? `${rec.dataset}/${rec.episode}` : undefined}>
          {rec ? (
            <>
              <Readouts>
                <Readout label="Time" value={clock(rec.t)} />
                <Readout label="Joint samples" value={rec.joints} />
                {ROLES.map((r, i) => (
                  <Readout key={r} label={`Frames ${i + 1}`} value={rec.frames[r] ?? 0} />
                ))}
              </Readouts>
              {rec.error && <Notice tone="danger" title="Recording stopped">{rec.error}</Notice>}
              <div className="ar-row">
                <Button variant="primary" icon="stop" onClick={() => send({ op: 'rec_stop' })}>
                  Stop recording
                </Button>
              </div>
            </>
          ) : (
            <>
              <div className="ar-row">
                {checks.map((c) => (
                  <StatusChip key={c.label} tone={c.ok ? 'ok' : 'danger'} label={c.label} />
                ))}
              </div>
              <p>Joint angles arrive while the phone drives the arm, about 20 times a second. While the arm is idle, the file holds its last position.</p>
              <div className="ar-row">
                <Button
                  variant="primary"
                  icon="play"
                  disabled={!ready}
                  onClick={() => send({ op: 'rec_start', dataset, task, cams: [c1.name, c2.name] })}
                >
                  Start recording
                </Button>
              </div>
            </>
          )}
        </Panel>
      </div>

      <Panel title="Episodes" meta={valid ? dataset : undefined}>
        {list.length ? (
          <Table
            columns={[
              { key: 'ep', label: 'Episode' },
              { key: 'started', label: 'Started' },
              { key: 'duration', label: 'Duration', align: 'num' },
              { key: 'joints', label: 'Joint samples', align: 'num' },
              { key: 'frames', label: 'Frames', align: 'num', hint: 'camera 1 / camera 2' },
              { key: 'gap', label: 'Max gap', align: 'num', hint: 'longest gap between frames' },
              { key: 'verdict', label: 'Result' },
              { key: 'del', label: '', align: 'end' },
            ]}
            rows={list.map(([ep, e]) => {
              const cams = ROLES.map((r) => e.cameras[r]).filter(Boolean)
              const gap = Math.max(0, ...cams.map((c) => c.max_gap))
              const lost = cams.reduce((sum, c) => sum + c.dropped, 0)
              return {
                ep: <span className="ar-num">{ep.replace('episode_', '')}</span>,
                started: <span className="ar-num">{e.started.slice(11, 16)}</span>,
                duration: clock(e.duration),
                joints: e.joint_events,
                frames: (
                  <>
                    {cams.map((c) => c.frames).join(' / ')}
                    {lost > 0 && <span className="err-text"> {lost} lost</span>}
                  </>
                ),
                gap: <span className={gap > 0.2 ? 'err-text' : undefined}>{gap.toFixed(2)} s</span>,
                verdict: e.error ? (
                  <span className="err-text">{e.error}</span>
                ) : (
                  <Segmented
                    label={`${ep} result`}
                    hideLabel
                    value={verdict(e.success)}
                    options={[
                      { value: 'ok', label: 'Success' },
                      { value: 'bad', label: 'Reject' },
                      { value: 'none', label: '—' },
                    ]}
                    onChange={(v) => send({ op: 'rec_mark', dataset, episode: ep, success: v === 'ok' ? true : v === 'bad' ? false : null })}
                  />
                ),
                del: (
                  <Button
                    size="sm"
                    variant="danger-outline"
                    icon="trash"
                    iconOnly
                    aria-label={`Delete ${ep}`}
                    disabled={rec?.episode === ep && rec.dataset === dataset}
                    onClick={() => confirm(`Delete ${ep} permanently? This cannot be undone.`) && send({ op: 'rec_delete', dataset, episode: ep })}
                  />
                ),
              }
            })}
          />
        ) : (
          <p className="panel-text faint">{valid ? 'No episodes yet' : 'Invalid dataset name'}</p>
        )}
      </Panel>
    </>
  )
}
