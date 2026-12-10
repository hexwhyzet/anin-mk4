import { useDraft } from '../draft'
import { Input, PageHead, Panel, RangeBar, SaveBar, Table, format } from '../ds'
import type { Command, RobotState } from '../robot'

const JOINTS = [1, 2, 3, 4, 5, 6]
// ARconfig.json keeps the negative limit as a magnitude (J2NegLim 42 means −42°); the form shows the signed value
const neg = (k: string, v: string | number) => (k.endsWith('NegLim') && v !== '' ? String(-Number(v)) : v)

export function AxesPage({ s, send }: { s: RobotState | null; send: (c: Command) => void }) {
  const d = useDraft(s?.config ?? null, neg, neg)
  const rows = JOINTS.map((j) => {
    const lo = Number(d.get(`J${j}SoftNegLim`))
    const hi = Number(d.get(`J${j}SoftPosLim`))
    const ok = d.get(`J${j}SoftNegLim`) !== '' && d.get(`J${j}SoftPosLim`) !== '' && lo < hi && Math.abs(lo) <= 360 && Math.abs(hi) <= 360
    return { j, lo, hi, ok, v: s?.joints?.[j - 1] ?? null }
  })
  const bad = rows.filter((r) => !r.ok)
  const valid = rows.filter((r) => r.ok)
  // one shared scale so the ranges of different axes compare at a glance
  const domain: [number, number] = [Math.min(-180, ...valid.map((r) => r.lo)), Math.max(180, ...valid.map((r) => r.hi))]

  const limitInput = (k: string, ok: boolean, label: string) => (
    <Input size="sm" suffix="°" width={96} aria-label={label} value={String(d.get(k))} dirty={d.isChanged(k)} invalid={!ok} onChange={(e) => d.set(k, e.target.value.replace('−', '-'))} />
  )

  return (
    <>
      <PageHead title="Axes" subtitle="Console working limits, measured from axis zero" />
      <Panel
        title="Axis limits"
        meta="degrees"
        flush
        footer={
          <SaveBar
            dirty={Object.keys(d.changes).length}
            note={bad.length ? `fix ${bad.map((r) => `J${r.j}`).join(', ')}: min must be below max, both within ±360°` : 'apply in this console only; zero and calibration stay as they are'}
            onCancel={d.reset}
            onSave={() => !bad.length && !s?.busy && send({ op: 'save_config', changes: d.changes })}
          />
        }
      >
        <div className="panel-text">
          <p>Jog and Home keep each axis within its limits. Calibration ignores them and drives the axis to its limit switch. The old HMI does not know about them.</p>
        </div>
        <Table
          columns={[
            { key: 'j', label: 'Axis', width: 56 },
            { key: 'now', label: 'Now', align: 'num', width: 100 },
            { key: 'mn', label: 'Min', width: 120 },
            { key: 'mx', label: 'Max', width: 120 },
            { key: 'r', label: `Range on a ${format(domain[0], 0)}° to ${format(domain[1], 0)}° scale` },
          ]}
          rows={rows.map(({ j, lo, hi, ok, v }) => ({
            key: `J${j}`,
            j: <b className="ar-num">J{j}</b>,
            now: v == null ? <span className="faint">—</span> : `${format(v)}°`,
            mn: limitInput(`J${j}SoftNegLim`, ok, `J${j} minimum`),
            mx: limitInput(`J${j}SoftPosLim`, ok, `J${j} maximum`),
            r: ok ? (
              <>
                <RangeBar min={lo} max={hi} value={v} domain={domain} />
                {v != null && (v < lo || v > hi) && <span className="err-text">Current angle is outside the new limits</span>}
              </>
            ) : (
              <span className="err-text">Min must be below max</span>
            ),
          }))}
        />
      </Panel>
    </>
  )
}
