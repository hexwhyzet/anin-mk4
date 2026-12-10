import { useCallback, useEffect, useState } from 'react'
import { Button, Notice, PageHead, Panel, Readout, Readouts, Select, StatusChip } from '../ds'
import type { Command, RobotState } from '../robot'
import { CameraPanel } from './CameraPanel'

type Props = { s: RobotState | null; send: (c: Command) => void }
type Cam = { name: string; live: boolean }

// the same cameras, in the same places, as the recordings the model learned from (RecordPage: cam2 top, cam1 wrist)
export function LaunchPage({ s, send }: Props) {
  const [top, setTop] = useState<Cam | null>(null)
  const [wrist, setWrist] = useState<Cam | null>(null)
  const onTop = useCallback((name: string, live: boolean) => setTop({ name, live }), [])
  const onWrist = useCallback((name: string, live: boolean) => setWrist({ name, live }), [])
  const pol = s?.policy
  const running = !!pol?.running
  const [models, setModels] = useState<string[]>([])
  const [goalModels, setGoalModels] = useState<string[]>([])
  const [model, setModel] = useState(() => {
    try {
      return localStorage.getItem('ar4.launch.model') ?? ''
    } catch {
      return ''
    }
  })
  useEffect(() => {
    fetch('/models')
      .then((r) => r.json())
      .then((m: { models: string[]; goal: string[]; default: string }) => {
        setModels(m.models)
        setGoalModels(m.goal)
        setModel((cur) => (m.models.includes(cur) ? cur : m.default)) // a deleted model falls back to the console's default
      })
      .catch(() => setModels([]))
  }, [])
  const pickModel = (name: string) => {
    setModel(name)
    try {
      localStorage.setItem('ar4.launch.model', name)
    } catch {
      // storage blocked: the choice lasts until reload
    }
  }

  // a goal model (train/to_lerobot.py --goal) sees only the wrist camera: its target is clicked there, the arm at Home
  const isGoal = goalModels.includes(model)
  const pickCam = isGoal ? wrist : top
  const target = pol?.target && pol.target.cam === pickCam?.name && !!pol.target.goal === isGoal ? pol.target : null
  const pick = (goal: boolean) => (running || goal !== isGoal ? undefined : (cam: string, x: number, y: number) => send({ op: 'policy_pick', cam, x, y, goal }))

  const checks: { ok: boolean; label: string }[] = [
    { ok: !!s?.teensy && !!s.calibrated, label: s?.teensy ? (s.calibrated ? 'Arm calibrated' : 'Arm not calibrated') : 'Teensy not connected' },
    { ok: !!s?.nano, label: s?.nano ? 'Gripper connected' : 'Nano not connected' },
    ...(isGoal ? [] : [{ ok: !!top?.live, label: top?.live ? 'Top camera · signal OK' : 'Top camera · no signal' }]),
    { ok: !!wrist?.live, label: wrist?.live ? 'Wrist camera · signal OK' : 'Wrist camera · no signal' },
    ...(isGoal ? [] : [{ ok: !!top && !!wrist && top.name !== wrist.name, label: top?.name === wrist?.name ? 'Same camera selected twice' : 'Cameras are different' }]),
    { ok: !!target, label: target ? 'Cube selected' : isGoal ? 'No cube selected: with the arm at Home, click it in the wrist camera' : 'No cube selected' },
    { ok: models.includes(model), label: models.length ? 'Model found' : 'No trained models in train/' },
  ]
  const ready = !!s && !s.stopped && !s.busy && !s.remote.active && checks.every((c) => c.ok)

  return (
    <>
      <PageHead title="Launch" subtitle="The trained ACT policy picks up the selected cube and places it in the box" />
      <div className="pair">
        <CameraPanel
          title={isGoal ? 'Top camera · not used by this model' : 'Top camera · click the cube'}
          storageKey="ar4.rec.cam2"
          fallback="not selected"
          onCamera={onTop}
          onPick={pick(false)}
          outline={isGoal ? null : target?.outline}
        />
        <CameraPanel
          title={isGoal ? 'Wrist camera · at Home, click the cube' : 'Wrist camera'}
          storageKey="ar4.rec.cam1"
          fallback="Global Shutter Camera"
          onCamera={onWrist}
          onPick={pick(true)}
          outline={isGoal && !running ? target?.outline : null}
        />
      </div>

      {isGoal && (
        <Panel title="Goal photo" meta={target ? 'wrist camera at Home' : 'not selected'}>
          {target ? (
            <div className="goal-shot">
              {/* the frame the model gets as its goal all episode; the key reloads it after a new click */}
              <img src={`/policy/goal?k=${encodeURIComponent(target.outline[0].join())}`} alt="Wrist camera frame at Home with the selected cube" />
              <svg className="cam-pick__outline" viewBox="0 0 1 1" preserveAspectRatio="none" aria-hidden>
                <polygon points={target.outline.map(([x, y]) => `${x},${y}`).join(' ')} />
              </svg>
            </div>
          ) : (
            <p>Send the arm Home and click the cube in the wrist camera. That frame, with the cube outlined, becomes the model's goal.</p>
          )}
        </Panel>
      )}

      <Panel title="Policy" meta={`train/${model}`} tone={running ? 'danger' : undefined}>
        {running ? (
          <>
            <Readouts>
              <Readout label="Phase" value={pol.phase ?? '—'} />
              <Readout label="Time" value={`${pol.t.toFixed(0)} s`} />
            </Readouts>
            <div className="ar-row">
              <Button variant="primary" icon="stop" onClick={() => send({ op: 'policy_stop' })}>
                Stop
              </Button>
            </div>
            <p>Stop halts the arm at once, with no deceleration. If anything goes wrong, hit the hardware E-stop.</p>
          </>
        ) : (
          <>
            <Select
              label="Model"
              width={260}
              options={models}
              value={model}
              disabled={!models.length}
              onChange={(e) => pickModel(e.target.value)}
            />
            <div className="ar-row">
              {checks.map((c) => (
                <StatusChip key={c.label} tone={c.ok ? 'ok' : 'danger'} label={c.label} />
              ))}
            </div>
            {pol?.reason && <Notice tone="warn" title="Last run">{pol.reason}</Notice>}
            <p>
              The arm first goes Home and opens the gripper, because every demonstration started there. The cameras must be placed
              as they were during recording. Two touching cubes are selected as one, so move them apart.
            </p>
            <div className="ar-row">
              <Button
                variant="primary"
                icon="play"
                disabled={!ready}
                onClick={() => confirm('The arm will move on its own. Is the area clear and the E-stop within reach?') && send({ op: 'policy_run', top: top!.name, wrist: wrist!.name, model })}
              >
                Pick up cube
              </Button>
            </div>
          </>
        )}
      </Panel>
    </>
  )
}
