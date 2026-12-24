import MapView from './MapView.jsx'
import Paper from './Paper.jsx'
import { paper, video } from './meta.js'

const figure = (name) => `${import.meta.env.BASE_URL}figures/${name}`

// Scores at a tolerance of 10 cm, from the enhancement report of the map.
const scores = [
  ['Coverage of the visible surfaces', 19.5, 85.5],
  ['Points that lie on a real surface', 93.2, 99.2],
  ['F-score of the two', 32.3, 91.8],
]

const steps = [
  ['lab-overview.jpg', 'system', 'Simulate', 'Five furnished rooms in Gazebo Harmonic, built with difficult light, plain walls and repeated posters.', 'Cutaway view of the simulated laboratory'],
  ['step-fly.jpg', 'mapping', 'Fly', 'PX4 flies a 2 kg quadcopter through every room. A stereo camera records 30 image pairs per second.', 'View of the left camera from the landing pad'],
  ['step-map.jpg', 'diagnostics', 'Map', 'ORB-SLAM3 estimates the trajectory from the images and saves 14,637 points.', 'The sparse SLAM map from above with the flight path in yellow'],
  ['step-enhance.jpg', 'enhancement', 'Enhance', 'A learned filter and a plane model close walls and floors, and keep doorways open.', 'The enhanced map from above with closed white walls and orange objects'],
]

export default function Site() {
  return (
    <>
      <nav className="bar" aria-label="Main">
        <a className="mark" href="#top">UAV Visual SLAM</a>
        <a href="#results-summary">Results</a>
        <a href="#video">Video</a>
        <a href="#paper">Paper</a>
        <a href={paper.codeUrl}>Code</a>
      </nav>

      <header className="hero" id="top">
        <div className="hero-text">
          <h1>{paper.title}</h1>
          <p className="subtitle">
            {paper.subtitle.split(/(ORB-SLAM3)/).map((part, i) => <span key={i} className={i % 2 ? 'nowrap' : undefined}>{part}</span>)}
          </p>
          <p className="actions">
            <a className="button primary" href="#video">Watch the flight</a>
            <a className="button" href="#paper">Read the paper</a>
          </p>
          <p className="byline">
            <a href={paper.authorUrl}>{paper.author}</a>, {paper.date}<br />
            Project paper, not peer reviewed
          </p>
        </div>
        <MapView />
      </header>

      <main>
        <section className="results band" id="results-summary">
          <div>
            <h2>Four times the surface, from the same flight</h2>
            <p>
              The map above comes from the project’s mapping flight. Points appear where the drone passes closest to them, and the enhanced
              map then fills in the building. Scored against the exact geometry of the laboratory, within 10&nbsp;cm:
            </p>
          </div>
          <dl>
            {scores.map(([name, before, after]) => (
              <div key={name}>
                <dt>{name}</dt>
                <dd><span className="track"><i style={{ width: `${before}%` }} /></span><b>{before}%</b><small>SLAM map</small></dd>
                <dd className="after"><span className="track"><i style={{ width: `${after}%` }} /></span><b>{after}%</b><small>Enhanced</small></dd>
              </div>
            ))}
          </dl>
          <p className="caveat">
            About 72% of the filled surface is inferred, not measured, and 48% of the furniture is covered.
            All results come from simulation. <a href="#limitations">Read the limitations</a>
          </p>
        </section>

        <section className="video" id="video">
          <div className="band">
            <h2>{video.title}</h2>
            <div className="player">
              <iframe
                src={`https://www.youtube-nocookie.com/embed/${video.id}?rel=0`} title={video.title} loading="lazy"
                allow="accelerometer; autoplay; clipboard-write; encrypted-media; gyroscope; picture-in-picture; web-share; fullscreen"
                referrerPolicy="strict-origin-when-cross-origin" allowFullScreen
              />
            </div>
            <p><a href={`https://youtu.be/${video.id}`}>Open on YouTube</a></p>
          </div>
        </section>

        <section className="method band">
          <h2>From simulated flight to finished map</h2>
          <ol>
            {steps.map(([image, target, name, text, alt]) => (
              <li key={name}>
                <img src={figure(image)} alt={alt} loading="lazy" />
                <h3><a href={`#${target}`}>{name}</a></h3>
                <p>{text}</p>
              </li>
            ))}
          </ol>
        </section>

        <Paper />
      </main>

      <footer>
        <div className="band">
          <p className="mark">UAV Visual SLAM</p>
          <p>
            <a href={paper.codeUrl}>Source code</a>
            <a href="#citation">Cite this work</a>
            <a href={paper.authorUrl}>{paper.author}</a>
          </p>
          <p>Code under Apache 2.0, SLAM package under GPLv3.</p>
        </div>
      </footer>
    </>
  )
}
