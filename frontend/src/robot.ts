import { useCallback, useEffect, useRef, useState } from 'react'

export type LogEntry = { t: string; level: 'info' | 'warn' | 'error'; msg: string }

// Snapshot the backend broadcasts every 200 ms (see backend/server.py: broadcast)
export type RobotState = {
  teensy: string | null
  nano: string | null
  firmware: string | null
  joints: number[] | null // J1–J6, degrees
  pose: number[] | null // X Y Z Rz Ry Rx J7 J8 J9
  busy: string | null
  calibrated: boolean
  cal: boolean[] // J1–J9, calibrated during this connection
  gripper: number | null // last commanded angle; null after detach
  gripper_amps: number | null // last measured gripper current, A
  limits: [number, number][] | null
  homing: { stage: number; joints: number[] } | null // axes driving to their switches right now
  stopped: boolean // software stop: backend rejects motion commands
  watch_switches: boolean // backend polls the limit switches while idle
  switches: number[] | null // J1–J6 raw switch levels, 1 = HIGH
  remote: { enabled: boolean; connected: boolean; active: boolean; dry: boolean; reason: string | null } // phone
  remote_login: { host: string | null; code: string } | null // only while the phone port is open
  encoder_sync: boolean // backend keeps joint angles synced to the encoders while idle
  teleop_lock: boolean[] // J4-J6 the phone must not turn
  config: Record<string, string | number | null> | null // editable ARconfig.json keys (EDITABLE in server.py)
  log: LogEntry[]
  recording: Recording | null
  policy: Policy
}

// the trained ACT run from the Launch page (backend/server.py: policy_run)
export type Policy = {
  target: { cam: string; outline: number[][]; pixel: number[]; goal: boolean } | null // the cube to take, 0..1 of the frame; goal: on the wrist camera from Home
  running: boolean
  phase: string | null
  t: number // s the policy has been driving
  reason: string | null // how the last run ended, or why it did not start
}

// the episode being recorded (backend/recorder.py: Episode.status)
export type Recording = {
  dataset: string
  episode: string
  t: number // s since the start
  frames: Record<string, number> // per camera role
  joints: number // joint angle events
  error: string | null // writing failed, the episode no longer records
}

// one finished episode (backend/recorder.py: index.json)
export type EpisodeSummary = {
  task: string
  started: string
  duration: number
  joint_events: number
  cameras: Record<string, { name: string; frames: number; dropped: number; max_gap: number }>
  success: boolean | null
  error: string | null
}

export type Command =
  | { op: 'jog'; joint: number; delta: number; speed: number }
  | { op: 'calibrate' }
  | { op: 'calibrate_cancel' }
  | { op: 'calibrate_joint'; joint: number }
  | { op: 'gripper'; angle: number }
  | { op: 'force_position'; which: 'home' | 'rest' }
  | { op: 'zero_axis'; joint: number }
  | { op: 'save_config'; changes: Record<string, string | number> }
  | { op: 'home'; speed: number }
  | { op: 'estop'; on: boolean }
  | { op: 'reconnect' }
  | { op: 'gripper_amps' }
  | { op: 'gripper_detach' }
  | { op: 'correct_position' }
  | { op: 'watch_switches'; on: boolean }
  | { op: 'remote_enable'; on: boolean }
  | { op: 'remote_move'; on: boolean }
  | { op: 'teleop_floor' }
  | { op: 'encoder_sync'; on: boolean }
  | { op: 'teleop_lock'; joint: number; on: boolean }
  | { op: 'rec_start'; dataset: string; task: string; cams: string[] }
  | { op: 'rec_stop' }
  | { op: 'rec_mark'; dataset: string; episode: string; success: boolean | null }
  | { op: 'rec_delete'; dataset: string; episode: string }
  | { op: 'policy_pick'; cam: string; x: number; y: number; goal?: boolean }
  | { op: 'policy_run'; top: string; wrist: string; model: string }
  | { op: 'policy_stop' }

export function useRobot() {
  const [state, setState] = useState<RobotState | null>(null)
  const [online, setOnline] = useState(false)
  const ws = useRef<WebSocket | null>(null)

  useEffect(() => {
    let timer: number | undefined
    let closed = false
    const connect = () => {
      const sock = new WebSocket(`${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/ws`)
      ws.current = sock
      sock.onopen = () => setOnline(true)
      sock.onmessage = (e) => setState(JSON.parse(e.data))
      sock.onclose = () => {
        setOnline(false)
        setState(null)
        if (!closed) timer = window.setTimeout(connect, 1000)
      }
    }
    connect()
    return () => {
      closed = true
      clearTimeout(timer)
      ws.current?.close()
    }
  }, [])

  const send = useCallback((cmd: Command) => {
    if (ws.current?.readyState === WebSocket.OPEN) ws.current.send(JSON.stringify(cmd))
  }, [])

  return { state, online, send }
}
