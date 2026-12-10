import { Button, Checkbox, Notice, PageHead, Panel, Readout, Readouts, StatusChip } from '../ds'
import type { Command, RobotState } from '../robot'

export function PhonePage({ s, send }: { s: RobotState | null; send: (c: Command) => void }) {
  const r = s?.remote
  const login = s?.remote_login
  const status = !r?.enabled ? 'Off' : r.active ? 'Sync active' : r.connected ? 'Connected' : 'Waiting for phone'

  return (
    <>
      <PageHead title="Phone" subtitle="Control the arm from an iPhone" />
      <Panel
        title="Access"
        actions={<Checkbox label="Phone enabled" disabled={!s} checked={!!r?.enabled} onChange={(e) => send({ op: 'remote_enable', on: e.target.checked })} />}
      >
        <div className="ar-row">
          <StatusChip tone={r?.active ? 'warn' : r?.connected ? 'ok' : 'idle'} label={status} />
          {r?.enabled && <StatusChip tone={r.dry ? 'idle' : 'danger'} label={r.dry ? 'Dry run' : 'Moves the arm'} />}
        </div>
        {login && (
          <Readouts>
            <Readout label="Address" value={login.host ?? 'no network'} size="sm" />
            <Readout label="Code" value={login.code} size="sm" />
          </Readouts>
        )}
        {r?.reason && <Notice tone="warn" title="Last reason">{r.reason}</Notice>}
        <p>The port is visible to the whole home network; access requires the code, and traffic is not encrypted. Phone access is off after a console restart. The gripper and STOP work whenever the phone is connected.</p>
      </Panel>

      <Panel title="Motion" tone="danger">
        <p>In a dry run the arm stays put and you only see where it would go. Only the hardware E-stop interrupts a step or a move to Home once it has started.</p>
        <Checkbox
          label="Let the phone move the arm"
          disabled={!r?.enabled}
          checked={!!r?.enabled && !r.dry}
          onChange={(e) => {
            const on = e.target.checked
            if (!on || confirm('The phone will be able to move the arm. Is the area clear and your hand on the E-stop?')) send({ op: 'remote_move', on })
          }}
        />
      </Panel>

      <Panel title="Floor">
        <p>Jog the gripper down to a safe height above the table and save it. The phone will not lower the arm below that. Until a floor is saved, the phone can lower the arm to the table and beyond, down to the axis limits. Jogging from the console is not restricted.</p>
        <div className="ar-row">
          <Button size="sm" disabled={!s?.teensy || !!s.busy} onClick={() => confirm('The current height becomes the floor for the phone. Continue?') && send({ op: 'teleop_floor' })}>
            Set floor here
          </Button>
        </div>
      </Panel>
    </>
  )
}
