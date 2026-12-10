import { useState } from 'react'
import type { RobotState } from './robot'

type Value = string | number
type Config = RobotState['config']

const same = (a: Value, b: Value | null | undefined) =>
  String(a) === String(b) || (a !== '' && b != null && b !== '' && Number(a) === Number(b))

// Unsaved edits of ARconfig.json values. `view` maps a stored value to what the form shows, `store` maps back.
export function useDraft(
  config: Config,
  view: (k: string, v: Value) => Value = (_, v) => v,
  store: (k: string, v: Value) => Value = (_, v) => v,
) {
  const [draft, setDraft] = useState<Record<string, Value>>({})
  const get = (k: string): Value => {
    if (k in draft) return draft[k]
    const v = config?.[k]
    return v == null ? '' : view(k, v)
  }
  const set = (k: string, v: Value) => setDraft((d) => ({ ...d, [k]: v }))
  const changes = Object.fromEntries(
    Object.entries(draft)
      .map(([k, v]) => [k, store(k, v)] as const)
      .filter(([k, v]) => !same(v, config?.[k])),
  )
  const isChanged = (k: string) => k in changes
  return { get, set, changes, isChanged, dirty: Object.keys(changes).length > 0, reset: () => setDraft({}) }
}
