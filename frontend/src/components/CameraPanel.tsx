import { type MouseEvent, useEffect, useRef, useState } from 'react'
import { CameraView, Panel } from '../ds'

type Props = {
  title: string
  storageKey: string // the choice is remembered per browser
  fallback: string
  onCamera?: (name: string, live: boolean) => void
  onPick?: (name: string, x: number, y: number) => void // a click on the picture, 0..1 of the frame
  outline?: number[][] | null // drawn over the picture, 0..1 of the frame
}

export function CameraPanel({ title, storageKey, fallback, onCamera, onPick, outline }: Props) {
  const [cam, setCam] = useState(() => {
    try {
      return localStorage.getItem(storageKey) ?? fallback
    } catch {
      return fallback
    }
  })
  const [dead, setDead] = useState(false)
  const [found, setFound] = useState<string[]>([])
  const names = found.includes(cam) ? found : [cam, ...found] // a missing camera stays selected, no silent switch to the webcam
  const live = found.includes(cam) && !dead
  const [nonce, setNonce] = useState(0)
  const box = useRef<HTMLDivElement>(null)
  const [aspect, setAspect] = useState(4 / 3) // of the frame, for the outline: the picture is letterboxed (object-fit: contain)

  useEffect(() => {
    const load = () => fetch('/cams').then((r) => r.json()).then(setFound).catch(() => setFound([]))
    load()
    const timer = setInterval(load, 5000) // notices plugging and unplugging
    return () => clearInterval(timer)
  }, [])

  useEffect(() => {
    if (!dead) return
    const timer = setTimeout(() => {
      setDead(false)
      setNonce((n) => n + 1)
    }, 3000)
    return () => clearTimeout(timer)
  }, [dead])

  // CameraView has no error callback; img 'error' and 'load' don't bubble but are seen in the capture phase
  useEffect(() => {
    const el = box.current
    const onError = () => setDead(true)
    const onLoad = (e: Event) => {
      const img = e.target
      if (img instanceof HTMLImageElement && img.naturalHeight) setAspect(img.naturalWidth / img.naturalHeight)
    }
    el?.addEventListener('error', onError, true)
    el?.addEventListener('load', onLoad, true)
    return () => {
      el?.removeEventListener('error', onError, true)
      el?.removeEventListener('load', onLoad, true)
    }
  }, [])

  const pick = (e: MouseEvent) => {
    const img = box.current?.querySelector('img')
    if (!onPick || !live || !img?.naturalWidth || (e.target as HTMLElement).closest('.ar-cam__bar')) return
    const r = img.getBoundingClientRect()
    const k = Math.min(r.width / img.naturalWidth, r.height / img.naturalHeight)
    const w = img.naturalWidth * k, h = img.naturalHeight * k
    const x = (e.clientX - r.left - (r.width - w) / 2) / w, y = (e.clientY - r.top - (r.height - h) / 2) / h
    if (x >= 0 && x <= 1 && y >= 0 && y <= 1) onPick(cam, x, y)
  }

  useEffect(() => onCamera?.(cam, live), [cam, live, onCamera])

  return (
    <Panel title={title} meta={live ? cam : found.includes(cam) ? 'no signal' : 'not connected'}>
      <div ref={box} className={onPick ? 'cam-pick' : undefined} onClick={pick}>
        <CameraView
          key={nonce} // remount reconnects the MJPEG stream
          cameras={names}
          camera={names.indexOf(cam)}
          src={live ? `/cam/${encodeURIComponent(cam)}?n=${nonce}` : undefined}
          emptyDetail="reconnects on its own when the camera is back"
          onCameraChange={(i) => {
            setCam(names[i])
            try {
              localStorage.setItem(storageKey, names[i])
            } catch {
              // storage blocked: the choice lasts until reload
            }
            setDead(false)
            setNonce((n) => n + 1)
          }}
          onFullscreen={() => box.current?.requestFullscreen()}
        />
        {outline && live && (
          <svg className="cam-pick__outline" viewBox={`0 0 ${aspect} 1`} preserveAspectRatio="xMidYMid meet" aria-hidden>
            <polygon points={outline.map(([x, y]) => `${x * aspect},${y}`).join(' ')} />
          </svg>
        )}
      </div>
    </Panel>
  )
}
