import { useEffect, useRef, useState } from 'react'
import { createScene } from './mapScene.js'

const FLIGHT_SECONDS = 16 // time in which the flight is replayed
const FILL_SECONDS = 3
const HOLD_SECONDS = 1.5 // pause between the end of the flight and the enhanced map
const clock = (s) => `${Math.floor(s / 60)}:${String(Math.floor(s % 60)).padStart(2, '0')}`

export default function MapView() {
  const canvas = useRef(null)
  const state = useRef(null)
  const [ready, setReady] = useState(null) // null while loading, then true or false
  const [playing, setPlaying] = useState(true)
  const [enhanced, setEnhanced] = useState(false)
  const [second, setSecond] = useState(0)
  const [duration, setDuration] = useState(1)

  useEffect(() => {
    const still = matchMedia('(prefers-reduced-motion: reduce)').matches
    const s = { yaw: -0.42, pitch: 0.92, flown: 0, filled: 0, enhanced: false, playing: !still, held: 0, dirty: true }
    state.current = s
    if (still) {
      Object.assign(s, { flown: 1, filled: 1.01, enhanced: true })
      setPlaying(false)
      setEnhanced(true)
    }
    let scene, frame, last, inView = true, gone = false

    const step = (now) => {
      frame = requestAnimationFrame(step)
      const dt = Math.min(0.1, (now - (last ?? now)) / 1000)
      last = now
      if (!inView) return
      if (s.playing) {
        s.yaw += dt * 0.05
        if (s.flown < 1) {
          s.flown = Math.min(1, s.flown + dt / FLIGHT_SECONDS)
          s.held = 0
        } else if (!s.enhanced && !s.chosen && (s.held += dt) > HOLD_SECONDS) {
          s.enhanced = true
          setEnhanced(true)
        }
        s.dirty = true
      }
      const target = s.enhanced ? 1.01 : 0
      if (s.filled !== target) {
        const move = dt / FILL_SECONDS
        s.filled = still ? target : s.filled < target ? Math.min(target, s.filled + move) : Math.max(target, s.filled - 2 * move)
        s.dirty = true
      }
      if (!s.dirty) return
      s.dirty = false
      scene.render(s)
      setSecond(Math.round(s.flown * scene.duration))
    }

    fetch(`${import.meta.env.BASE_URL}data/map.bin`)
      .then((r) => (r.ok ? r.arrayBuffer() : Promise.reject(new Error(`Map data: ${r.status}`))))
      .then((data) => {
        if (gone) return
        scene = createScene(canvas.current, data)
        if (!scene) return setReady(false)
        setDuration(scene.duration)
        setSecond(Math.round(s.flown * scene.duration))
        setReady(true)
        frame = requestAnimationFrame(step)
      })
      .catch((error) => {
        console.error(error)
        if (!gone) setReady(false)
      })

    const visible = new IntersectionObserver(([entry]) => { inView = entry.isIntersecting })
    visible.observe(canvas.current)
    const resized = new ResizeObserver(() => { s.dirty = true })
    resized.observe(canvas.current)
    return () => {
      gone = true
      cancelAnimationFrame(frame)
      visible.disconnect()
      resized.disconnect()
      scene?.dispose()
    }
  }, [])

  const turn = (dx, dy) => {
    const s = state.current
    s.yaw += dx
    s.pitch = Math.min(1.5, Math.max(0.3, s.pitch + dy))
    s.dirty = true
  }
  const onPointerMove = (e) => {
    if (e.buttons & 1) turn(-e.movementX * 0.006, e.movementY * 0.004)
  }
  const onKeyDown = (e) => {
    const move = { ArrowLeft: [0.1, 0], ArrowRight: [-0.1, 0], ArrowUp: [0, 0.08], ArrowDown: [0, -0.08] }[e.key]
    if (!move) return
    e.preventDefault()
    turn(...move)
  }
  const choose = (value) => {
    Object.assign(state.current, { enhanced: value, chosen: true, dirty: true })
    setEnhanced(value)
  }
  const seek = (value) => {
    Object.assign(state.current, { flown: value / duration, dirty: true })
    setSecond(value)
  }
  const toggle = () => {
    const s = state.current
    if (!s.playing && s.flown >= 1) {
      Object.assign(s, { flown: 0, filled: 0, enhanced: false, chosen: false })
      setEnhanced(false)
    }
    s.playing = !s.playing
    setPlaying(s.playing)
  }

  if (ready === false) {
    return (
      <div className="map-view">
        <img className="map-still" src={`${import.meta.env.BASE_URL}figures/step-enhance.jpg`} width="1200" height="900" alt="The enhanced map from above, with the flight path" />
      </div>
    )
  }
  return (
    <div className="map-view" data-ready={ready === true}>
      <canvas
        ref={canvas} tabIndex={0} role="img" onPointerDown={(e) => e.currentTarget.setPointerCapture(e.pointerId)}
        onPointerMove={onPointerMove} onKeyDown={onKeyDown}
        aria-label="3D view of the laboratory map growing along the flight path. Drag or use the arrow keys to turn it."
      />
      <div className="map-controls">
        <div className="switch" role="group" aria-label="Map shown">
          <button type="button" aria-pressed={!enhanced} onClick={() => choose(false)}>SLAM map</button>
          <button type="button" aria-pressed={enhanced} onClick={() => choose(true)}>Enhanced map</button>
        </div>
        <div className="flight">
          <button type="button" className="play" aria-label={playing ? 'Pause' : 'Play the flight'} onClick={toggle}>
            <svg viewBox="0 0 16 16" aria-hidden="true"><path d={playing ? 'M3 2h4v12H3zM9 2h4v12H9z' : 'M3 1.5v13L14 8z'} /></svg>
          </button>
          <input type="range" min="0" max={Math.round(duration)} value={second} aria-label="Flight time in seconds" onChange={(e) => seek(Number(e.target.value))} />
          <span>{clock(second)}&thinsp;/&thinsp;{clock(Math.round(duration))}</span>
        </div>
      </div>
    </div>
  )
}
