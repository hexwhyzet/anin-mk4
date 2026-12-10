import { useState } from 'react'
import { useDraft } from '../draft'
import { Button, Checkbox, Input, Notice, PageHead, Panel, SaveBar, Segmented, Select, Stages, StatusChip, Table, format } from '../ds'
import type { Command, RobotState } from '../robot'
import { GripperCalPanel } from './GripperCalPanel'

const AXES = [1, 2, 3, 4, 5, 6, 7, 8, 9]
// ARconfig.json codes: CalDir "1"/"0", as in the design system's calibration screen
const DIR = [{ value: '1', label: 'Forward' }, { value: '0', label: 'Reverse' }]
const validDeg = (v: string | number) => v !== '' && Number.isFinite(Number(v)) && Math.abs(Number(v)) <= 360

export function CalibrationPage({ s, send }: { s: RobotState | null; send: (c: Command) => void }) {
  const cfg = s?.config ?? null
  const d = useDraft(cfg)
  const extUsed = [7, 8, 9].some((j) => cfg?.[`J${j}CalStatVal`] || cfg?.[`J${j}CalStatVal2`] || cfg?.[`J${j}CalStatVal3`])
  const [showExt, setShowExt] = useState(false)
  const axes = AXES.filter((j) => j <= 6 || showExt || extUsed)
  const invalid = axes.filter((j) => !validDeg(d.get(`J${j}calOff`)))
  // calibration runs with the saved config, so block it while the form has unsaved edits
  const canRun = !!s?.teensy && !s.busy && !s.stopped && !d.dirty
  const homing = s?.homing?.joints ?? []
  const angle = (j: number) => (j <= 6 ? s?.joints?.[j - 1] : s?.pose?.[j - 1]) // pose[6..8] = J7–J9
  const ask = (text: string, cmd: Command) => confirm(text) && send(cmd)

  const stageJoints = (key: string) => AXES.filter((j) => cfg?.[`J${j}${key}`])
  const stage = (n: number, title: string, joints: number[]) => {
    const active = s?.homing?.stage === n && s.busy === 'Calibration'
    const done = joints.length > 0 && joints.every((j) => s?.cal[j - 1])
    return {
      title,
      joints: joints.map((j) => `J${j}`).join(' ') || '—',
      state: active ? ('active' as const) : done ? ('done' as const) : undefined,
      status: active ? <StatusChip tone="warn" label="Running" /> : done ? <StatusChip tone="ok" label="Done" /> : undefined,
    }
  }
  const stage1 = stageJoints('CalStatVal')
  const stage2 = stageJoints('CalStatVal2')
  const stage3 = stageJoints('CalStatVal3')

  const stageOf = (j: number) => (Number(d.get(`J${j}CalStatVal`)) ? 1 : Number(d.get(`J${j}CalStatVal2`)) ? 2 : Number(d.get(`J${j}CalStatVal3`)) ? 3 : 0)
  const setStage = (j: number, n: number) => {
    d.set(`J${j}CalStatVal`, n === 1 ? 1 : 0)
    d.set(`J${j}CalStatVal2`, n === 2 ? 1 : 0)
    d.set(`J${j}CalStatVal3`, n === 3 ? 1 : 0)
  }

  const rows = axes.map((j) => {
    const k = (name: string) => `J${j}${name}`
    const a = angle(j)
    return {
      key: `J${j}`,
      j: <b className="ar-num">J{j}</b>,
      a: a == null ? <span className="faint">—</span> : `${format(a)}°`,
      s: homing.includes(j) ? (
        <StatusChip tone="warn" label="Homing" />
      ) : s?.cal[j - 1] ? (
        <StatusChip tone="ok" label="Done" />
      ) : (
        <StatusChip tone="idle" label="Waiting" />
      ),
      st: (
        <Segmented
          label={`J${j} stage`}
          hideLabel
          mono
          options={[...(j > 6 ? [{ value: 0, label: '—' }] : []), { value: 1, label: '1' }, { value: 2, label: '2' }, { value: 3, label: '3' }]}
          value={stageOf(j)}
          onChange={(n) => setStage(j, n)}
        />
      ),
      o: (
        <Input
          size="sm"
          suffix="°"
          width={96}
          aria-label={`J${j} offset`}
          value={String(d.get(k('calOff')))}
          dirty={d.isChanged(k('calOff'))}
          invalid={!validDeg(d.get(k('calOff')))}
          onChange={(e) => d.set(k('calOff'), e.target.value.replace('−', '-'))}
        />
      ),
      d: (
        <Select size="sm" width={124} aria-label={`J${j} direction`} options={DIR} value={String(d.get(k('CalDir')))} dirty={d.isChanged(k('CalDir'))} onChange={(e) => d.set(k('CalDir'), e.target.value)} />
      ),
      l: (
        <Select size="sm" width={92} aria-label={`J${j} limit switch`} options={['HIGH', 'LOW']} value={String(d.get(k('CalSwitch')))} dirty={d.isChanged(k('CalSwitch'))} onChange={(e) => d.set(k('CalSwitch'), e.target.value)} />
      ),
      e:
        j <= 6 ? (
          <Checkbox aria-label={`J${j} encoder`} checked={!Number(d.get(k('OpenLoopVal')))} onChange={(e) => d.set(k('OpenLoopVal'), e.target.checked ? 0 : 1)} />
        ) : (
          <span className="faint">—</span>
        ),
      b: (
        <div className="ar-row">
          {j > 6 && (
            <Button size="sm" variant="ghost" disabled={!canRun} onClick={() => ask(`The current J${j} position becomes zero, with no motion. For setup only. Continue?`, { op: 'zero_axis', joint: j })}>
              Zero
            </Button>
          )}
          <Button size="sm" disabled={!canRun} onClick={() => ask(`J${j} will drive to its limit switch. Continue?`, { op: 'calibrate_joint', joint: j })}>
            Calibrate
          </Button>
        </div>
      ),
    }
  })

  return (
    <>
      <PageHead title="Calibration" subtitle="Referencing the axes to their limit switches" />
      <Panel
        title="Auto-calibration"
        meta="Shoulder, wrist, stage 3"
        actions={s?.homing ? (
          <Button variant="danger-outline" size="sm" onClick={() => send({ op: 'calibrate_cancel' })}>
            Cancel calibration
          </Button>
        ) : (
          <Button
            variant="primary"
            size="sm"
            icon="play"
            disabled={!canRun || !stage1.length}
            onClick={() => ask(`Stage 1: ${stage1.map((j) => `J${j}`).join(', ')}, stage 2: ${stage2.map((j) => `J${j}`).join(', ') || '—'}, stage 3: ${stage3.map((j) => `J${j}`).join(', ') || '—'}. The robot will drive to its limit switches. Is the workspace clear?`, { op: 'calibrate' })}
          >
            Run
          </Button>
        )}
      >
        <Stages stages={[stage(1, 'Stage 1 · shoulder', stage1), stage(2, 'Stage 2 · wrist', stage2), stage(3, 'Stage 3', stage3)]} />
        <p>Each axis drives to its limit switch, then takes the switch angle plus its offset. Assign axes to stages in the table below. Cancelling stops the wait and reconnects the Teensy, but does not stop the motors; use the hardware E-stop for that.</p>
        {d.dirty && <Notice tone="warn" title="Unsaved changes">Calibration uses the saved settings. Save or discard your changes first.</Notice>}
      </Panel>

      <Panel
        title="Axes"
        meta={axes.length > 6 ? 'J1–J9' : 'J1–J6'}
        flush
        actions={!extUsed && <Checkbox label="External axes J7–J9" checked={showExt} onChange={(e) => setShowExt(e.target.checked)} />}
        footer={
          <SaveBar
            dirty={Object.keys(d.changes).length}
            note={invalid.length ? `fix the offset for ${invalid.map((j) => `J${j}`).join(', ')}` : undefined}
            onCancel={d.reset}
            onSave={() => !invalid.length && send({ op: 'save_config', changes: d.changes })}
          />
        }
      >
        <Table
          columns={[
            { key: 'j', label: 'Axis', width: 56 },
            { key: 'a', label: 'Angle', align: 'num', width: 90 },
            { key: 's', label: 'Status' },
            { key: 'st', label: 'Stage', hint: 'Auto-calibration stage this axis belongs to' },
            { key: 'o', label: 'Offset', hint: 'Added to the switch angle once the switch trips' },
            { key: 'd', label: 'Direction', hint: 'Which way the axis drives to its limit switch' },
            { key: 'l', label: 'Limit switch', hint: 'Signal level when the switch trips' },
            { key: 'e', label: 'Encoder', align: 'center' },
            { key: 'b', label: '', align: 'end' },
          ]}
          rows={rows}
        />
      </Panel>

      <Panel
        title="Limit switch test"
        actions={<Checkbox label="Monitor" disabled={!s?.teensy} checked={!!s?.watch_switches} onChange={(e) => send({ op: 'watch_switches', on: e.target.checked })} />}
      >
        <p>The robot does not move. Press a switch by hand and its level should change. “Pressed” means the level matches the saved “Limit switch” setting.</p>
        <div className="ar-row">
          {s?.switches?.map((v, i) => {
            const level = v ? 'HIGH' : 'LOW'
            const hit = level === cfg?.[`J${i + 1}CalSwitch`]
            return <StatusChip key={i} tone={hit ? 'warn' : 'idle'} label={`J${i + 1} ${level}${hit ? ' · pressed' : ''}`} />
          })}
        </div>
      </Panel>

      <GripperCalPanel s={s} send={send} />

      <Panel tone="danger" title="Setup: force position">
        <p>Declares the current position to be a known pose, with no motion. If the robot is not exactly in that pose, every coordinate will be wrong and the limits no longer protect it. For commissioning and testing only.</p>
        <div className="ar-row">
          <Button variant="danger-outline" disabled={!canRun} onClick={() => ask('Set the current position as zero for all axes? The robot must be exactly in this pose.', { op: 'force_position', which: 'home' })}>
            <span>Set as zero <span className="ar-num" style={{ fontWeight: 400 }}>(0, 0, 0, 0, 0, 0)</span></span>
          </Button>
          <Button variant="danger-outline" disabled={!canRun} onClick={() => ask('Set the current position as the rest pose (J3 = −89°, all others 0°)? The robot must be exactly in this pose.', { op: 'force_position', which: 'rest' })}>
            <span>Set as Rest <span className="ar-num" style={{ fontWeight: 400 }}>(0, 0, −89, 0, 0, 0)</span></span>
          </Button>
        </div>
      </Panel>
    </>
  )
}
