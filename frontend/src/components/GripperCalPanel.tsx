import { useDraft } from '../draft'
import { Button, Input, Panel, Readout, SaveBar, Table } from '../ds'
import type { Command, RobotState } from '../robot'

const GRIP_MAX = 45 // Nano firmware clamps the servo to 0–45°
const AMPS_LIMIT = 0.8 // firmware backs the servo off above this current
const valid = (v: string | number) => v !== '' && Number.isInteger(Number(v)) && Number(v) >= 0 && Number(v) <= GRIP_MAX

export function GripperCalPanel({ s, send }: { s: RobotState | null; send: (c: Command) => void }) {
  const d = useDraft(s?.config ?? null)
  const can = !!s?.nano && !s.busy && !s.stopped
  const closed = d.get('GripperClosed')
  const open = d.get('GripperOpen')
  const problem = !valid(closed) || !valid(open) ? `angles must be whole numbers from 0 to ${GRIP_MAX}°` : Number(closed) === Number(open) ? 'the closed and open angles are the same' : null
  const amps = s?.gripper_amps ?? null

  const row = (key: 'GripperClosed' | 'GripperOpen', label: string, hint: string) => ({
    key,
    n: <b>{label}</b>,
    v: (
      <Input
        size="sm"
        suffix="°"
        width={96}
        aria-label={`${label} angle`}
        value={String(d.get(key))}
        dirty={d.isChanged(key)}
        invalid={!valid(d.get(key))}
        onChange={(e) => d.set(key, e.target.value)}
      />
    ),
    h: <span className="faint">{hint}</span>,
    b: (
      <Button size="sm" disabled={!can || !valid(d.get(key))} onClick={() => send({ op: 'gripper', angle: Number(d.get(key)) })}>
        Test
      </Button>
    ),
  })

  return (
    <Panel
      title="Gripper"
      meta="Nano · servo, channel 0"
      flush
      footer={
        <SaveBar
          dirty={Object.keys(d.changes).length}
          note={problem ? `fix: ${problem}` : 'the Open / Close buttons on the Control page use these angles'}
          onCancel={d.reset}
          onSave={() => !problem && send({ op: 'save_config', changes: d.changes })}
        />
      }
    >
      <div className="panel-text">
        <p>
          Find the angles with Test: closed should grip the part without overloading the servo, open should clear it freely. The firmware
          limits the servo to 0–{GRIP_MAX}° and backs it off above {AMPS_LIMIT} A.
        </p>
      </div>
      <Table
        columns={[
          { key: 'n', label: 'Position', width: 120 },
          { key: 'v', label: 'Angle', width: 120 },
          { key: 'h', label: '' },
          { key: 'b', label: '', align: 'end' },
        ]}
        rows={[row('GripperClosed', 'Closed', 'grips the part'), row('GripperOpen', 'Open', 'clears the part')]}
      />
      <div className="panel-text gripper-tools">
        <Readout size="sm" label={`Current (backs off at ${AMPS_LIMIT} A)`} unit="A" value={amps} digits={2} />
        <div className="ar-row">
          <Button size="sm" disabled={!can} onClick={() => send({ op: 'gripper_amps' })}>Measure current</Button>
          <Button
            size="sm"
            variant="ghost"
            disabled={!can}
            onClick={() => confirm('Turn off servo holding? The gripper will go slack and may drop the part.') && send({ op: 'gripper_detach' })}
          >
            Release servo
          </Button>
        </div>
      </div>
    </Panel>
  )
}
