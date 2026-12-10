import { useEffect, useRef, useState, type CSSProperties } from 'react'
import { Button, Checkbox, Input, Notice, Panel, Readout, Readouts, Segmented, Slider, format } from '../ds'
import type { Command, RobotState } from '../robot'
import { CameraPanel } from './CameraPanel'

const STEPS = [0.5, 1, 5, 10, 30]
const POSE: [string, string][] = [['X', 'mm'], ['Y', 'mm'], ['Z', 'mm'], ['Rz', '°'], ['Ry', '°'], ['Rx', '°']]

type Props = { s: RobotState | null; send: (c: Command) => void }

function Gripper({ s, send }: Props) {
  const [drag, setDrag] = useState<number | null>(null)
  const timer = useRef<number | undefined>(undefined)
  const gripper = s?.gripper ?? null
  const disabled = !s?.nano || !!s.busy || s.stopped
  const grip = (angle: number) => send({ op: 'gripper', angle })
  // angles set on the Calibration page (ARconfig.json GripperClosed / GripperOpen)
  const GRIP_CLOSED = Number(s?.config?.GripperClosed ?? 0)
  const GRIP_OPEN = Number(s?.config?.GripperOpen ?? 36)
  const preset = gripper === GRIP_OPEN ? 'open' : gripper === GRIP_CLOSED ? 'close' : null

  return (
    <Panel title="Gripper" meta="Nano · servo">
      <div className="ctrl">
        <Segmented
          label="Gripper"
          hideLabel
          disabled={disabled}
          options={[{ value: 'open', label: 'Open' }, { value: 'close', label: 'Close' }]}
          value={preset as string} // null = neither pressed (keeps the control controlled)
          onChange={(v) => {
            setDrag(null)
            grip(v === 'open' ? GRIP_OPEN : GRIP_CLOSED)
          }}
        />
        <Slider
          label="Opening"
          labelWidth={84}
          unit="°"
          min={Math.min(GRIP_CLOSED, GRIP_OPEN)}
          max={Math.max(GRIP_CLOSED, GRIP_OPEN)}
          value={drag ?? gripper ?? GRIP_CLOSED}
          unknown={drag == null && gripper == null}
          disabled={disabled}
          onChange={(v) => {
            setDrag(v)
            clearTimeout(timer.current) // send once the slider settles, not on every pixel
            timer.current = window.setTimeout(() => grip(v), 300)
          }}
        />
      </div>
    </Panel>
  )
}

type JointProps = {
  joint: string; value: number | null; min: number; max: number; step: number; disabled: boolean; locked?: boolean
  onJog: (delta: number) => void
}

function Joint({ joint, value, min, max, step, disabled, locked, onJog }: JointProps) {
  const [text, setText] = useState<string | null>(null) // typed, not sent yet
  const [drag, setDrag] = useState<number | null>(null)
  const slider = useRef<HTMLInputElement>(null)
  const off = disabled || value == null
  const target = Number((text ?? '').replace(',', '.').replace('−', '-'))
  const valid = !!text?.trim() && target >= min && target <= max // NaN fails the comparisons
  const shown = drag ?? value ?? Math.max(min, Math.min(max, 0))

  // a target set before a stop or another move must not come back afterwards
  if (off && (text != null || drag != null)) {
    setText(null)
    setDrag(null)
  }

  // native 'change' fires once on release; React's onChange fires on every pixel
  useEffect(() => {
    const el = slider.current
    const release = () => {
      setDrag(null)
      if (!off && Number(el!.value) !== value) onJog(Number(el!.value) - value)
    }
    el?.addEventListener('change', release)
    return () => el?.removeEventListener('change', release)
  })

  return (
    <div
      className={['ar-joint', disabled && 'ar-joint--disabled', locked && 'joint-locked'].filter(Boolean).join(' ')}
      title={locked ? `${joint} is locked: the phone will not turn it. Jogging still works.` : undefined}
    >
      <span className="ar-joint__name">
        {joint}
        {locked && <small className="joint-locked__tag">locked</small>}
      </span>
      <Input
        size="sm"
        suffix="°"
        width="100%"
        aria-label={`${joint} target angle`}
        title={`Type an angle from ${min}° to ${max}° and press Enter`}
        disabled={off}
        value={text ?? (drag != null ? format(drag) : format(value))}
        invalid={text != null && !valid}
        onFocus={(e) => e.target.select()}
        onChange={(e) => setText(e.target.value)}
        onBlur={() => setText(null)}
        onKeyDown={(e) => {
          if (e.key === 'Escape') e.currentTarget.blur()
          if (e.key !== 'Enter' || !valid || off) return
          onJog(target - value)
          e.currentTarget.blur()
        }}
      />
      <div className="ar-slider joint-slider">
        <input
          ref={slider}
          type="range"
          aria-label={`${joint} slider`}
          min={min}
          max={max}
          step={0.1}
          disabled={off}
          value={shown}
          style={{ '--p': `${((shown - min) / (max - min)) * 100}%` } as CSSProperties}
          onChange={(e) => setDrag(Number(e.target.value))}
        />
        <div className="joint-slider__ends faint"><span>{format(min, 0)}</span><span>{format(max, 0)}</span></div>
      </div>
      <div className="ar-joint__btns">
        <Button variant="secondary" size="lg" iconOnly icon="minus" disabled={off || value <= min} aria-label={`${joint} −${step}`} onClick={() => onJog(-step)} />
        <Button variant="secondary" size="lg" iconOnly icon="plus" disabled={off || value >= max} aria-label={`${joint} +${step}`} onClick={() => onJog(step)} />
      </div>
    </div>
  )
}

function Position({ s, send }: Props) {
  const [step, setStep] = useState(5)
  const [speed, setSpeed] = useState(25)
  const canMove = !!s?.teensy && !s.busy && !s.stopped

  return (
    <Panel
      title="Position and control"
      actions={
        <>
        <Checkbox
          label="Position from encoders"
          title="While the robot is idle, axis angles are read from the encoders every 0.5 s. Turn off if an encoder misbehaves."
          checked={!!s?.encoder_sync}
          disabled={!s}
          onChange={(e) => send({ op: 'encoder_sync', on: e.target.checked })}
        />
        <Button
          size="sm"
          icon="home"
          disabled={!canMove}
          onClick={() => confirm(`All axes will move to Home (0, 0, 0, 0, 45, 0) at ${speed}% speed. Continue?`) && send({ op: 'home', speed })}
        >
          Go Home
        </Button>
        </>
      }
    >
      {s?.teensy && !s.calibrated && (
        <Notice tone="warn" title="Not calibrated">
          Angles and limits do not match the real position.
        </Notice>
      )}
      <div>
        {[0, 1, 2, 3, 4, 5].map((i) => {
          const [min, max] = s?.limits?.[i] ?? [-180, 180]
          return (
            <Joint
              key={i}
              joint={`J${i + 1}`}
              value={s?.joints?.[i] ?? null}
              min={min}
              max={max}
              step={step}
              disabled={!canMove}
              locked={i >= 3 && !!s?.teleop_lock?.[i - 3]}
              onJog={(delta) => send({ op: 'jog', joint: i + 1, delta, speed })}
            />
          )
        })}
      </div>
      <Readouts>
        {POSE.map(([label, unit], i) => (
          <Readout key={label} label={label} unit={unit} value={s?.pose?.[i] ?? null} />
        ))}
      </Readouts>
      <div className="ctrl">
        <span className="ar-label">Step</span>
        <Segmented label="Step" hideLabel mono value={step} onChange={setStep} options={STEPS.map((v) => ({ value: v, label: `${v}°` }))} />
        <span className="ar-label">Speed</span>
        <Slider ariaLabel="Speed" unit="%" min={1} max={100} value={speed} onChange={setSpeed} />
        <span className="ar-label" title="Under phone control, the checked axes hold their angle and the others set the gripper orientation. Takes effect immediately, even during sync.">
          Lock axis
        </span>
        <div className="ar-row">
          {[4, 5, 6].map((j) => (
            <Checkbox
              key={j}
              label={`J${j}`}
              checked={!!s?.teleop_lock?.[j - 4]}
              disabled={!s}
              onChange={(e) => send({ op: 'teleop_lock', joint: j, on: e.target.checked })}
            />
          ))}
        </div>
      </div>
    </Panel>
  )
}

export function ControlPage(props: Props) {
  return (
    <div className="control">
      <div className="col">
        <CameraPanel title="Camera" storageKey="ar4.camera" fallback="Global Shutter Camera" />
        <Gripper {...props} />
      </div>
      <Position {...props} />
    </div>
  )
}
